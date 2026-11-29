#!/usr/bin/env python3
"""Run the real launcher against a fake executable, without camera/FCU access."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile


def main():
    repo = Path(__file__).resolve().parents[3]
    with tempfile.TemporaryDirectory(prefix="pure-vio-flags-") as name:
        root = Path(name)
        (root / "scripts").mkdir()
        (root / "bin").mkdir()
        launcher = root / "scripts/run_vio_live.sh"
        shutil.copyfile(repo / "scripts/run_vio_live.sh", launcher)
        spy = root / "bin/vio_live"
        spy.write_text("""#!/usr/bin/env python3
import json, os, sys
from pathlib import Path
keys = ('PURE_VIO_OPENCL_KLT', 'PURE_VIO_OPENCL_CLAHE', 'OPENCV_OPENCL_RUNTIME', 'OPENCV_OPENCL_DEVICE', 'LD_LIBRARY_PATH')
Path(os.environ['VIO_TEST_CAPTURE']).write_text(json.dumps({'env': {k: os.environ.get(k) for k in keys}, 'argv': sys.argv[1:]}))
print('fake VIO completed')
""")
        spy.chmod(0o755)
        # A path with spaces exercises quoting of the runtime and its directory.
        runtime = root / "driver with spaces/libPVROCL.so"
        runtime.parent.mkdir()
        runtime.touch()
        base = dict(os.environ, OPENCV_OPENCL_RUNTIME=str(runtime),
                    PURE_VIO_OPENCL_KLT="1", PURE_VIO_OPENCL_CLAHE="1")
        cases = [([], "0", "0"), (["--cpu"], "0", "0"),
                 (["--gpu"], "1", "0"), (["--gpu-clahe"], "1", "1"),
                 (["--gpu", "--cpu"], "0", "0"),
                 (["--cpu", "--gpu"], "1", "0")]
        for i, (flags, klt, clahe) in enumerate(cases):
            output = root / f"case{i}.json"
            env = dict(base, VIO_TEST_CAPTURE=str(output))
            result = subprocess.run(["bash", str(launcher), "--no-pin", "--demo",
                                     "--out", f"result{i}", *flags, "--", "--duration", "1"],
                                    env=env, text=True, stdout=subprocess.PIPE,
                                    stderr=subprocess.STDOUT, timeout=15)
            assert result.returncode == 0, result.stdout
            captured = json.loads(output.read_text())
            assert captured["env"]["PURE_VIO_OPENCL_KLT"] == klt, captured
            assert captured["env"]["PURE_VIO_OPENCL_CLAHE"] == clahe, captured
            if klt == "0":
                assert captured["env"]["OPENCV_OPENCL_RUNTIME"] == "disabled", captured
            else:
                assert captured["env"]["OPENCV_OPENCL_RUNTIME"] == str(runtime), captured
                assert captured["env"]["OPENCV_OPENCL_DEVICE"] == ":GPU:", captured
                assert captured["env"]["LD_LIBRARY_PATH"].split(":")[0] == str(runtime.parent), captured
            assert "--no-send" in captured["argv"], captured
            assert captured["argv"][-2:] == ["--duration", "1"], captured
            metadata = (root / f"result{i}/run_meta.txt").read_text()
            assert f"opencl_klt: {klt}" in metadata, metadata
            assert f"opencl_clahe: {clahe}" in metadata, metadata
    print("PASS: CPU/GPU/CLAHE flags, inherited environment overrides, runtime path, passthrough and metadata")


if __name__ == "__main__":
    main()
