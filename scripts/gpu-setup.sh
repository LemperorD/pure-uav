#!/usr/bin/env bash
set -euo pipefail

# Optional env: EXPECTED_KERNEL, HEADERS_DEB, JOBS, WORK

EXPECTED_KERNEL="${EXPECTED_KERNEL:-6.6.98-sun60iw2}"
HEADERS_DEB="${HEADERS_DEB:-/opt/linux-headers-current-sun60iw2_1.0.0_arm64.deb}"
JOBS="${JOBS:-2}"
WORK="${WORK:-/tmp/powervr-gpu-setup}"

SOURCE_SHA="f29cb8e89f6080418a010595273cb4eae2252308627b5c95f4c505013c29620e"
DONOR_SHA="1d0a2aca718901574d3c925abd72975df0e9435f70564c2fc355bb419656f3b0"

SOURCE_URL="https://cdn.jsdelivr.net/gh/kotXio/Perideck@main/binaries/powervr/6.6.98-vendor-sun60iw2-arm64/source.tar.xz"
SOURCE_URL_FALLBACK="https://raw.githubusercontent.com/kotXio/Perideck/main/binaries/powervr/6.6.98-vendor-sun60iw2-arm64/source.tar.xz"
DONOR_URL="https://gh-proxy.com/https://github.com/cuihuir/radxa-a7z-debian12/releases/download/v0.3.3-a733-touchscreen-recovery/a733-pvr-gpu_24.2.6603887%2Bgpu8_arm64.deb"
DONOR_URL_FALLBACK="https://github.com/cuihuir/radxa-a7z-debian12/releases/download/v0.3.3-a733-touchscreen-recovery/a733-pvr-gpu_24.2.6603887%2Bgpu8_arm64.deb"

say() { printf '\n==> %s\n' "$*"; }
die() { printf 'ERROR: %s\n' "$*" >&2; exit 1; }

if [ "$(id -u)" -eq 0 ]; then
  SUDO=()
else
  SUDO=(sudo)
  "${SUDO[@]}" -v
fi

root() { "${SUDO[@]}" "$@"; }

download() {
  local url="$1" out="$2"
  curl -fL --retry 3 --retry-delay 2 -o "$out" "$url"
}

ensure_file() {
  local out="$1" sha="$2" url1="$3" url2="$4"
  if [ -f "$out" ] && printf '%s  %s\n' "$sha" "$out" | sha256sum -c - >/dev/null 2>&1; then
    say "Using cached $out"
    return
  fi
  rm -f "$out"
  say "Downloading $out"
  if ! download "$url1" "$out"; then
    rm -f "$out"
    say "Primary download failed, trying fallback"
    download "$url2" "$out"
  fi
  printf '%s  %s\n' "$sha" "$out" | sha256sum -c - >/dev/null \
    || die "Checksum mismatch for $out"
}

say "Installing build dependencies"
root apt-get update -qq
root apt-get install -y --no-install-recommends \
  build-essential curl file kmod libxcb-randr0 vulkan-tools

say "Checking board and kernel"
KERNEL_RELEASE="$(uname -r)"
[ "$KERNEL_RELEASE" = "$EXPECTED_KERNEL" ] \
  || die "Kernel is $KERNEL_RELEASE, expected $EXPECTED_KERNEL. Edit EXPECTED_KERNEL/HEADERS_DEB only if you know the driver matches."
grep -R -a -q 'img,gpu' /proc/device-tree 2>/dev/null \
  || die "No img,gpu node found in device tree."
[ -f "$HEADERS_DEB" ] || die "Kernel headers package not found: $HEADERS_DEB"

mkdir -p "$WORK"
rm -rf "$WORK/hdr" "$WORK/src" "$WORK/modout" "$WORK/donor"

ensure_file "$WORK/source.tar.xz" "$SOURCE_SHA" "$SOURCE_URL" "$SOURCE_URL_FALLBACK"
ensure_file "$WORK/a733-pvr-gpu.deb" "$DONOR_SHA" "$DONOR_URL" "$DONOR_URL_FALLBACK"

say "Extracting userspace package"
mkdir -p "$WORK/donor"
dpkg-deb -x "$WORK/a733-pvr-gpu.deb" "$WORK/donor"

say "Preparing kernel headers"
mkdir -p "$WORK/hdr"
dpkg-deb -x "$HEADERS_DEB" "$WORK/hdr"
H="$(find "$WORK/hdr/usr/src" -maxdepth 1 -type d -name 'linux-headers-*' | head -n1)"
[ -n "$H" ] || die "linux-headers directory not found in $WORK/hdr"
grep -q 'sunxi_get_module_param_from_sid' "$H/Module.symvers" \
  || die "Kernel headers lack sunxi_get_module_param_from_sid symbol."

find "$H/scripts" -type f -print0 \
  | xargs -0 file 2>/dev/null \
  | grep 'x86-64' \
  | cut -d: -f1 \
  | xargs -r rm -f

make -C "$H" ARCH=arm64 HOSTCC=gcc scripts/basic/fixdep scripts/kconfig/conf
(
  cd "$H/scripts/mod"
  gcc -O2 -Wall -std=gnu11 -o modpost \
    modpost.c file2alias.c sumversion.c symsearch.c
)

printf '%s' "$KERNEL_RELEASE" > "$H/include/config/kernel.release"
printf '#define UTS_RELEASE "%s"\n' "$KERNEL_RELEASE" > "$H/include/generated/utsrelease.h"

say "Building pvrsrvkm.ko"
mkdir -p "$WORK/src" "$WORK/modout"
tar xf "$WORK/source.tar.xz" -C "$WORK/src"

D="$WORK/src/bsp/modules/gpu/img-bxm/linux/rogue_km"
mkdir -p "$WORK/src/vendor-include"
cp "$WORK/src/bsp/include/sunxi-sid.h" "$WORK/src/vendor-include/"

sed -i -E '/^[[:space:]]*\.SECONDARY[[:space:]]*:[[:space:]]*$/d' \
  "$D/build/linux/kbuild/Makefile.template" \
  "$D/build/linux/toplevel.mk" \
  "$D/build/linux/defs.mk"

printf 'ALL_KBUILD_CFLAGS += -I%s\n' "$WORK/src/vendor-include" \
  >> "$D/build/linux/buildvars.mk"

make -j"$JOBS" -C "$D/build/linux/sunxi_linux" \
  ARCH=arm64 \
  KERNELDIR="$H" \
  BUILD=release \
  OUT="$WORK/modout" \
  LICHEE_TOOLCHAIN_PATH=/usr/bin/

MOD="$WORK/modout/target_aarch64/pvrsrvkm.ko"
[ -f "$MOD" ] || die "Module build failed: $MOD not found."

MODINFO="$(command -v modinfo || true)"
[ -n "$MODINFO" ] || MODINFO=/usr/sbin/modinfo
VERMAGIC="$("$MODINFO" -F vermagic "$MOD" | head -n1)"
[[ "$VERMAGIC" == "$KERNEL_RELEASE "* ]] \
  || die "Module vermagic mismatch: $VERMAGIC"
grep -a -q '24.2@6603887' "$MOD" || die "Module DDK string mismatch."

say "Installing userspace, firmware and kernel module"
root mkdir -p \
  /opt/a733-pvr/24.2.6603887 \
  /lib/firmware \
  "/lib/modules/$KERNEL_RELEASE/extra" \
  /etc/modules-load.d \
  /usr/local/bin

root cp -a "$WORK/donor/opt/a733-pvr/24.2.6603887/." /opt/a733-pvr/24.2.6603887/
root chown -R root:root /opt/a733-pvr/24.2.6603887
root install -m 0644 "$WORK/donor/lib/firmware/rgx.fw.36.56.104.183" /lib/firmware/
root install -m 0644 "$WORK/donor/lib/firmware/rgx.sh.36.56.104.183" /lib/firmware/
root install -m 0644 "$MOD" "/lib/modules/$KERNEL_RELEASE/extra/pvrsrvkm.ko"
root install -m 0755 "$WORK/donor/usr/local/bin/a733-pvr-run" /usr/local/bin/a733-pvr-run

printf 'pvrsrvkm\n' | root tee /etc/modules-load.d/a733-pvr.conf >/dev/null

root depmod -a "$KERNEL_RELEASE"
root udevadm control --reload-rules || true
root udevadm trigger || true
if ! root modprobe pvrsrvkm; then
  printf 'WARNING: modprobe pvrsrvkm failed; inspect dmesg.\n' >&2
fi

sleep 2

say "Verifying"
lsmod | grep pvrsrvkm || true
ls -l /dev/dri

VULKAN_SUMMARY="$(/usr/local/bin/a733-pvr-run vulkaninfo --summary 2>/dev/null || true)"
printf '%s\n' "$VULKAN_SUMMARY" \
  | grep -E 'deviceName|driverInfo|apiVersion|deviceType' || true

if printf '%s\n' "$VULKAN_SUMMARY" | grep -q 'PowerVR'; then
  say "SUCCESS: PowerVR GPU is available"
else
  die "Vulkan did not detect a PowerVR GPU; inspect dmesg and the output above."
fi

printf 'Work directory kept at: %s\n' "$WORK"
