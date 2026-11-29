#!/usr/bin/env python3
"""Orange Pi bridge for mocap UDP JSON and PX4 MAVLink 2. See assets/docs/app/mocap-to-px4.md."""

import argparse
import base64
import ipaddress
import json
import logging
import math
import re
import socket
import time
from contextlib import ExitStack
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path


LOG = logging.getLogger("mocap_to_px4")
RECORD_DIR = Path(__file__).resolve().parents[1] / "out"
HEARTBEAT_TIMEOUT_S = 2.0  # config/driver.yaml
NAN = float("nan")
UNKNOWN_COVARIANCE = (NAN,) * 21
FLU_TO_FRD = (0.0, 1.0, 0.0, 0.0)
ENU_TO_NED = (0.0, math.sqrt(0.5), math.sqrt(0.5), 0.0)
IDENTITY = (1.0, 0.0, 0.0, 0.0)


@dataclass(frozen=True)
class MocapPose:
    timestamp_ms: int
    frame_no: int
    position_m: tuple
    q_wxyz: tuple


def quat_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def read_numbers(body, fields):
    values = tuple(body[field] for field in fields)
    if any(type(v) not in (int, float) or not math.isfinite(v) for v in values):
        raise ValueError("位置或四元数字段必须为有限数值")
    return values


def decode_pose(data, matches_name, world_frame, body_frame):
    packet = json.loads(data.decode("utf-8"))
    if not isinstance(packet, dict) or not isinstance(packet.get("rigid_bodies"), list):
        raise ValueError("需要包含 rigid_bodies 数组的 JSON 对象")
    matches = [
        body for body in packet["rigid_bodies"]
        if isinstance(body, dict) and isinstance(body.get("name"), str)
        and matches_name(body["name"])
    ]
    if not matches:
        return None
    if len(matches) != 1:
        raise ValueError("同一帧有多个匹配的刚体，请用 --rigid-body 指定完整名称")
    if "frame_no" not in packet and "timestamp" not in packet:
        raise ValueError("需要 frame_no 或 timestamp 来识别重复帧")
    frame_no = packet.get("frame_no", 0)
    timestamp_ms = packet.get("timestamp", 0)
    if any(type(v) is not int or v < 0 for v in (frame_no, timestamp_ms)):
        raise ValueError("frame_no 和 timestamp 必须为非负整数")

    body = matches[0]
    x, y, z = (value / 1000.0 for value in read_numbers(body, ("x", "y", "z")))
    if max(abs(x), abs(y), abs(z)) > 3.4e38:
        raise ValueError("位置超出 MAVLink float 范围")
    q = read_numbers(body, ("qw", "qx", "qy", "qz"))
    norm = math.hypot(*q)
    if not math.isfinite(norm) or norm < 1e-6:
        raise ValueError("四元数模长无效")
    q = tuple(component / norm for component in q)

    if world_frame == "enu":
        position, world_rotation = (y, x, -z), ENU_TO_NED
    elif world_frame == "flu":
        position, world_rotation = (x, -y, -z), FLU_TO_FRD
    else:
        position, world_rotation = (x, y, z), IDENTITY
    # R(local <- input_world) · R(input_world <- input_body) · R(input_body <- body_frd).
    # A 180-degree rotation about X maps FLU to FRD in either direction.
    body_rotation = FLU_TO_FRD if body_frame == "flu" else IDENTITY
    orientation = quat_mul(quat_mul(world_rotation, q), body_rotation)
    return MocapPose(timestamp_ms, frame_no, position, orientation)


def sample_time_us(pose, received_ns, timestamp_source, max_age_ms, unix_ns=None):
    if timestamp_source == "receive":
        return received_ns // 1000
    # Convert synchronized Unix capture time to the same monotonic clock as TIMESYNC.
    age_ns = unix_ns - pose.timestamp_ms * 1_000_000
    if pose.timestamp_ms == 0 or not 0 <= age_ns <= max_age_ms * 1_000_000:
        return None
    capture_ns = received_ns - age_ns
    return capture_ns // 1000 if capture_ns > 0 else None


def match_drone_id(name, drone_id):
    match = re.search(r"[0-9]+$", name)
    return bool(match and (match.group().lstrip("0") or "0") == str(drone_id))


class Px4Serial:
    def __init__(self, port, mavlink, args):
        self.port = port
        self.mavlink = mavlink
        self.tx = mavlink.MAVLink(port, srcSystem=args.sysid, srcComponent=args.compid)
        self.rx = mavlink.MAVLink(None)
        self.rx.robust_parsing = True
        self.target_id = args.fcu_sysid
        self.id = None
        self.last_heartbeat = -math.inf
        self.next_heartbeat = 0.0

    def connected(self, now):
        return now - self.last_heartbeat < HEARTBEAT_TIMEOUT_S

    def poll(self, now):
        mavlink = self.mavlink
        if now >= self.next_heartbeat:
            self.tx.heartbeat_send(
                mavlink.MAV_TYPE_ONBOARD_CONTROLLER, mavlink.MAV_AUTOPILOT_INVALID,
                0, 0, mavlink.MAV_STATE_ACTIVE,
            )
            self.next_heartbeat = now + 1.0

        messages = self.rx.parse_buffer(self.port.read(min(self.port.in_waiting, 4096)))
        for msg in messages or ():
            if msg.get_srcComponent() != mavlink.MAV_COMP_ID_AUTOPILOT1:
                continue
            sysid = msg.get_srcSystem()
            if sysid == 0 or (self.target_id is not None and sysid != self.target_id):
                continue
            if self.id is not None and sysid != self.id:
                continue
            if msg.get_type() == "HEARTBEAT" and msg.autopilot == mavlink.MAV_AUTOPILOT_PX4:
                if not self.connected(now):
                    LOG.info("收到 PX4 心跳，sysid=%d compid=%d", sysid, msg.get_srcComponent())
                self.id = sysid
                self.last_heartbeat = now
            elif msg.get_type() == "TIMESYNC" and msg.tc1 == 0 and self.connected(now):
                self.tx.timesync_send(time.monotonic_ns(), msg.ts1)

    def send_pose(self, pose, timestamp_us):
        mavlink = self.mavlink
        self.tx.odometry_send(
            timestamp_us, mavlink.MAV_FRAME_LOCAL_FRD, mavlink.MAV_FRAME_BODY_FRD,
            *pose.position_m, pose.q_wxyz,
            NAN, NAN, NAN, NAN, NAN, NAN,
            UNKNOWN_COVARIANCE, UNKNOWN_COVARIANCE,
            reset_counter=0, estimator_type=mavlink.MAV_ESTIMATOR_TYPE_VISION, quality=0,
        )


def write_udp_record(recording, data, addr, received_ns, unix_ns):
    record = {
        "received_unix_ns": unix_ns,
        "received_monotonic_ns": received_ns,
        "source_ip": addr[0],
        "source_port": addr[1],
    }
    try:
        record["payload"] = data.decode("utf-8")
    except UnicodeDecodeError:
        record["payload_base64"] = base64.b64encode(data).decode("ascii")
    recording.write(json.dumps(record, ensure_ascii=False, separators=(",", ":")) + "\n")


def open_udp_recording(args):
    body_name = args.rigid_body if args.rigid_body is not None else f"drone{args.drone_id}"
    safe_name = re.sub(r"[^a-zA-Z0-9_-]+", "_", body_name).strip("_")[:80] or "rigid_body"
    started_at = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    RECORD_DIR.mkdir(parents=True, exist_ok=True)
    path = RECORD_DIR / f"mocap_{safe_name}_{started_at}.jsonl"
    return path.open("x", encoding="utf-8", buffering=1)


def run_bridge(sock, link, args, recording=None):
    def matches_name(name):
        if args.rigid_body is not None:
            return name == args.rigid_body
        return match_drone_id(name, args.drone_id)

    last_frame = None
    last_pose = None
    next_report = time.monotonic() + 5.0
    valid = sent = out_of_order = expired = invalid = 0
    last_error = ""
    while True:
        now = time.monotonic()
        if link:
            link.poll(now)
        if now >= next_report:
            status = "预览" if link is None else ("PX4 在线" if link.connected(now) else "等待 PX4 心跳")
            sample = "无新位置"
            if last_pose is not None:
                sample = f"最新位置(m)={last_pose.position_m}"
                if link is None:
                    q = tuple(round(component, 5) for component in last_pose.q_wxyz)
                    sample += f" q(wxyz)={q}"
            LOG.info(
                "%s | 近 5 秒 有效=%d 发送=%d 乱序/重复=%d 过期=%d 无效=%d | %s",
                status, valid, sent, out_of_order, expired, invalid, sample,
            )
            if invalid:
                LOG.warning("最近一个无效包：%s", last_error)
            valid = sent = out_of_order = expired = invalid = 0
            last_pose = None
            next_report = now + 5.0

        try:
            data, addr = sock.recvfrom(65535)
        except socket.timeout:
            continue
        received_ns = time.monotonic_ns()
        if args.source_ip is not None and addr[0] != args.source_ip:
            continue
        unix_ns = time.time_ns() if recording is not None or args.timestamp_source == "unix-ms" else None
        if recording is not None:
            try:
                write_udp_record(recording, data, addr, received_ns, unix_ns)
            except OSError as exc:
                LOG.error("写入录制文件失败，已停止录制，桥接继续运行 (%s)", exc)
                recording = None
        try:
            pose = decode_pose(data, matches_name, args.world_frame, args.body_frame)
        except (ValueError, KeyError, OverflowError, RecursionError) as exc:
            invalid += 1
            last_error = str(exc)
            continue
        if pose is None:
            continue
        frame = (pose.timestamp_ms, pose.frame_no)
        if last_frame is not None and frame <= last_frame:
            out_of_order += 1
            continue
        timestamp_us = sample_time_us(pose, received_ns, args.timestamp_source, args.max_age_ms, unix_ns)
        if timestamp_us is None:
            expired += 1
            continue
        last_frame = frame
        last_pose = pose
        valid += 1
        if link and link.connected(time.monotonic()):
            link.send_pose(pose, timestamp_us)
            sent += 1


def parse_args():
    parser = argparse.ArgumentParser(description="动捕 UDP JSON → PX4 MAVLink 2 ODOMETRY")
    parser.add_argument("-p", "--port", type=int, required=True, help="Orange Pi UDP 监听端口")
    parser.add_argument("-b", "--bind", default="0.0.0.0", help="本机 UDP 监听地址")
    parser.add_argument("--source-ip", type=ipaddress.IPv4Address, help="只接收该动捕服务器 IPv4 地址")
    selection = parser.add_mutually_exclusive_group(required=True)
    selection.add_argument("--drone-id", type=int, choices=range(11), help="匹配刚体名称末尾编号 0～10")
    selection.add_argument("--rigid-body", help="精确匹配动捕刚体名称")
    parser.add_argument("--world-frame", choices=("flu", "frd", "enu"), required=True, help="动捕世界坐标轴")
    parser.add_argument("--body-frame", choices=("flu", "frd"), required=True, help="刚体四元数的机体坐标轴")
    parser.add_argument("--serial", default="/dev/ttyS2", help="连接 PX4 的串口（默认 /dev/ttyS2）")
    parser.add_argument("--baud", type=int, default=1_500_000, help="串口波特率（默认 1500000）")
    parser.add_argument("--sysid", type=int, default=2, help="桥接端 MAVLink system ID（默认 2）")
    parser.add_argument("--compid", type=int, default=1, help="桥接端 MAVLink component ID（默认 1）")
    parser.add_argument("--fcu-sysid", type=int, help="指定 PX4 system ID（默认随首个 PX4 心跳）")
    parser.add_argument("--timestamp-source", choices=("receive", "unix-ms"), default="receive",
                        help="用板端接收时刻或同步的 Unix 毫秒采样时刻（默认 receive）")
    parser.add_argument("--max-age-ms", type=int, default=200, help="unix-ms 模式允许的最大包龄（默认 200）")
    parser.add_argument("--record", action="store_true", help="将原始 UDP 包录到项目根目录的 out/")
    parser.add_argument("--dry-run", action="store_true", help="接收并显示坐标，仅用 UDP")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535 or args.baud <= 0 or args.max_age_ms <= 0:
        parser.error("UDP 端口必须为 1～65535，波特率和最大包龄必须大于 0")
    ids = (args.sysid, args.compid, args.fcu_sysid)
    if any(value is not None and not 1 <= value <= 255 for value in ids):
        parser.error("MAVLink sysid 和 compid 必须为 1～255")
    if args.source_ip is not None:
        args.source_ip = str(args.source_ip)
    return args


def main():
    args = parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    if not args.dry_run:
        try:
            import serial
            from pymavlink.dialects.v20 import common as mavlink
        except ImportError:
            LOG.error("请在运行脚本的 Python 环境安装 pymavlink 与 pyserial")
            return 1
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock, ExitStack() as stack:
            sock.settimeout(0.02)
            sock.bind((args.bind, args.port))
            link = None
            if not args.dry_run:
                port = stack.enter_context(serial.Serial(
                    args.serial, args.baud, timeout=0, write_timeout=0.05, exclusive=True,
                ))
                link = Px4Serial(port, mavlink, args)

            recording = None
            if args.record:
                recording = stack.enter_context(open_udp_recording(args))
                LOG.info("正在录制原始动捕 UDP 包到 %s", recording.name)

            LOG.info("监听 UDP %s:%d，世界轴=%s，机体轴=%s",
                     args.bind, args.port, args.world_frame, args.body_frame)
            if link:
                LOG.info("MAVLink 2 串口 %s @ %d，等待 PX4 心跳", args.serial, args.baud)
            run_bridge(sock, link, args, recording)
    except KeyboardInterrupt:
        return 0
    except OSError as exc:
        LOG.error("UDP、串口或录制文件故障 (%s)", exc)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
