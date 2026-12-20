"""模式 14 赛后读取。默认不连接硬件，--swd 才通过逐飞下载器读取冻结的 DTCM。"""
import argparse
import csv
import ctypes as ct
import math
import os
import re
import struct
import tempfile
from datetime import datetime
from pathlib import Path


# 与 project/code/mission_log.h v1 一致，不使用主机指针或枚举宽度。
U8, U16, I16, U32 = ct.c_uint8, ct.c_uint16, ct.c_int16, ct.c_uint32
ANCHOR, MISSED, BRAKE, READY, FIRST, PUMP, RELEASE, SKIP = (1 << i for i in range(8))
TURN_START, TURN_END, FIFTH_STOP, FIRST_MOVING = 256, 512, 1024, 2048
DONE, FAULT = 2, 3
SIZE = 9248
MAP = Path(__file__).resolve().parents[1] / "project/iar/program/nor_sdram_zf_dtcm/List/RT106X.map"


def fields(kind, names):
    return [(name, kind) for name in names.split()]


class Pose(ct.LittleEndianStructure):
    _fields_ = [("ms", U32)] + fields(I16, "x_dmm y_dmm yaw_cd arm_cd")


class Frame(ct.LittleEndianStructure):
    _fields_ = [("pose", Pose)] + fields(I16, "ex_dmm ey_dmm") + fields(U8, "seq age_ms conf area_div8")


class Move(ct.LittleEndianStructure):
    _fields_ = [("frame", Frame)] + fields(I16, "vx_mmps vy_mmps")


class Station(ct.LittleEndianStructure):
    _fields_ = (fields(U16, "events count dropped starts invalid seq_gaps")
                + [("moving", U8), ("reserved", U8 * 3), ("release_ms", U32)]
                + fields(Pose, "cross_in anchor brake ready") + fields(Frame, "first pump")
                + [("moves", Move * 40)])


class Bend(ct.LittleEndianStructure):
    _fields_ = ([("ms", U32)] + fields(I16, "x_dmm y_dmm yaw_cd offset_dmm cmd_vx cmd_vy fb_vx fb_vy")
                + [("wheel", I16 * 4)] + fields(U8, "raw sensor_ok command track_state"))


class Log(ct.LittleEndianStructure):
    _fields_ = ([("magic", U32)] + fields(U16, "version size") + fields(U32, "time_ms run_ms")
                + fields(U8, "status station state line_fault") + fields(U16, "bend_count bend_dropped")
                + fields(I16, "bar_dmm advance5_dmm") + fields(U8, "cross_done cross_missed skipped clipped")
                + fields(Pose, "turn_start turn_end fifth_stop")
                + [("stations", Station * 5), ("bend", Bend * 120)])


def check_header(data):
    if len(data) < 32 or data[:8] != struct.pack("<4sHH", b"14LG", 1, SIZE):
        raise ValueError("记录标识、版本或长度不匹配。请核对烧录的模式 14 和对应 .map。")
    if data[16] not in (DONE, FAULT):
        raise ValueError("记录尚未冻结，请等车辆完成或停止于故障状态，保持主控供电。")


def decode(data):
    check_header(data)
    if len(data) != SIZE or ct.sizeof(Log) != SIZE:
        raise ValueError(f"应读取恰好 {SIZE} 字节的 g_mission_log。")
    log = Log.from_buffer_copy(data)
    if not 1 <= log.station <= 5 or log.bend_count > len(log.bend):
        raise ValueError("站号或首段样本数越界。")
    for s in log.stations:
        if s.count > len(s.moves) or (s.events & ANCHOR and s.events & MISSED):
            raise ValueError("微调记录数或横线标志异常。")
    return log


def log_address(path):
    matches = re.findall(r"^g_mission_log\s+0x([0-9a-fA-F']+)\s+0x([0-9a-fA-F']+)\s+Data\s",
                         path.read_text(encoding="utf-8", errors="replace"), re.MULTILINE)
    if len(matches) != 1:
        raise ValueError("找不到唯一的 g_mission_log，请指定本次烧录对应的 IAR .map。")
    address, size = (int(x.replace("'", ""), 16) for x in matches[0])
    if size != SIZE or address % 4 or not 0x20000000 <= address <= 0x20070000 - SIZE:
        raise ValueError("符号地址不在本工程 DTCM 数据区或大小不符，停止读取。")
    return address


def snapshot(read, address):
    header = read(address, 32)
    check_header(header)
    data = read(address, SIZE)
    if data[:32] != header or read(address, 32) != header:
        raise ValueError("读取过程中记录发生变化，请保持供电并重试。")
    return data


def read_swd(address):
    # 仅显式 --swd 时加载。隔离本地 pyOCD 项目设置和初始化脚本。
    try:
        from pyocd.core.session import Session
        from pyocd.probe.cmsis_dap_probe import CMSISDAPProbe
        from pyocd.probe.pydapaccess import DAPAccess
    except ImportError as exc:
        raise RuntimeError("需要 pyOCD 0.47.0，请使用随测试版提供的读数环境。") from exc
    cwd = Path.cwd()
    with tempfile.TemporaryDirectory() as empty:
        try:
            os.chdir(empty)
            devices = [d for d in DAPAccess.get_connected_devices() if d.vidpid == (0x5A46, 0x4101)]
            if len(devices) != 1:
                raise RuntimeError(f"找到 {len(devices)} 个逐飞 ZF-WLFS 下载器，请只接本车并确认 IAR 已释放探针。")
            options = dict(project_dir=empty, no_config=True, connect_mode="attach", auto_unlock=False,
                           resume_on_disconnect=False, target_override="cortex_m", dap_protocol="swd",
                           frequency=1000000)
            with Session(CMSISDAPProbe(devices[0]), options=options) as session:
                def read(addr, n):
                    return bytes(session.target.read_memory_block8(addr, n))
                return snapshot(read, address)
        finally:
            os.chdir(cwd)


def delta_mm(start, end):
    return (end.x_dmm - start.x_dmm) / 10, (end.y_dmm - start.y_dmm) / 10


def error_mm(frame, field):
    # 车体到场地的旋转与 chassis_ctrl_get_odom_velocity_global_mps 一致。
    # 记录的是舵机指令角。第 5 站不可假定实测航向恰好抵消了臂角。
    a = math.radians((frame.pose.arm_cd + (frame.pose.yaw_cd if field else 0)) / 100)
    sn, cs = math.sin(a), math.cos(a)
    x, y = frame.ex_dmm / 10, frame.ey_dmm / 10
    return round(x * sn + y * cs, 2), round(x * cs - y * sn, 2)


def summary(s, log):
    marks = s.events
    missing = (None, None)
    first = error_mm(s.first, True) if marks & FIRST else missing
    last = error_mm(s.pump, True) if marks & PUMP and s.pump.area_div8 else missing
    move = check = missing
    if marks & FIRST and marks & PUMP:
        move = delta_mm(s.first.pose, s.pump.pose)
        if s.pump.area_div8:
            check = tuple(round(delta + end - start, 2) for delta, end, start in zip(move, last, first))
    notes = [note for condition, note in (
        (log.status == FAULT, "故障"), (log.clipped, "数值超量程"), (marks & MISSED, "漏线"),
        (marks & SKIP, "跳站"), (not marks & READY, "未到观察位"), (not marks & FIRST, "无有效首帧"),
        (marks & FIRST_MOVING, "首帧车未停"), (not marks & PUMP, "未开泵"),
        (marks & PUMP and not s.pump.area_div8, "开泵时无有效视觉帧"),
        (not marks & RELEASE, "未放块"), (s.dropped, "明细截断"), (s.seq_gaps, "帧号跳变"),
        (s.invalid, "含无效帧")) if condition]
    return {"备注": "、".join(notes) or "待实车确认", "微调启动次数": s.starts,
            "首帧场地X_mm": first[0], "首帧场地Y_mm": first[1],
            "净移X_mm": move[0], "净移Y_mm": move[1], "开泵残差X_mm": last[0], "开泵残差Y_mm": last[1],
            "核对差X_mm": check[0], "核对差Y_mm": check[1], "微调指令条数": s.count,
            "截断条数": s.dropped, "无效帧": s.invalid, "跳号次数": s.seq_gaps,
            "开泵_ms": s.pump.pose.ms if marks & PUMP else None,
            "放块指令_ms": s.release_ms if marks & RELEASE else None}


def event_row(index, event, pose, frame=None):
    values = [index, event, pose.ms, pose.x_dmm / 10, pose.y_dmm / 10, pose.yaw_cd / 100, pose.arm_cd / 100]
    if frame is None:
        return values + [None] * 10
    values += [frame.seq, frame.age_ms, frame.conf, frame.area_div8]
    if not frame.area_div8:
        return values + [None] * 6
    return values + [frame.ex_dmm / 10, frame.ey_dmm / 10, *error_mm(frame, False), *error_mm(frame, True)]


def write_csv(path, header, rows):
    with path.open("x", newline="", encoding="utf-8-sig") as stream:
        writer = csv.writer(stream)
        writer.writerow(header)
        writer.writerows(rows)


def export(data, out):
    log = decode(data)
    out.mkdir(parents=True, exist_ok=False)
    (out / "log.bin").write_bytes(data)
    lines = [f"模式 14 {'完成' if log.status == DONE else '故障'}，行驶起计 {log.run_ms / 1000:.3f} s，"
             f"横线命中 {log.cross_done}，漏线 {log.cross_missed}，跳站 {log.skipped}，巡线故障码 {log.line_fault}",
             "场地坐标 +X 向左，+Y 向前。开泵、放块均为主控指令，实际吸放需目视确认。"]
    header = ("站号 事件 任务时钟_ms X_mm Y_mm 航向_deg 相对臂角指令_deg 帧号 接收后_ms 置信度 面积除8 "
              "臂EX_mm 臂EY_mm 车X误差_mm 车Y误差_mm 场地X误差_mm 场地Y误差_mm").split()
    stations, events, moves = [], [], []
    for i, s in enumerate(log.stations, 1):
        row = {"站号": i, **summary(s, log)}
        stations.append(row)
        initial = "无有效帧"
        if s.events & FIRST:
            x, y = error_mm(s.first, True)
            initial = f"首帧 X {x:+.1f} mm，Y {y:+.1f} mm"
        lines.append(f"第 {i} 站  {initial}，微调启动 {s.starts} 次，{row['备注']}")
        for flag, name, pose in [(ANCHOR | MISSED, "横线判定前", s.cross_in), (ANCHOR, "横线重定位", s.anchor),
                                 (BRAKE, "巡线制动", s.brake), (TURN_START, "转车前", log.turn_start),
                                 (TURN_END, "转车后", log.turn_end), (FIFTH_STOP, "前移制动", log.fifth_stop),
                                 (READY, "停稳观察", s.ready)]:
            if s.events & flag:
                events.append(event_row(i, name, pose))
        for flag, name, frame in [(FIRST, "首个有效帧", s.first), (PUMP, "开泵", s.pump)]:
            if s.events & flag:
                events.append(event_row(i, name, frame.pose, frame))
        for move in s.moves[:s.count]:
            name = "微调" if move.vx_mmps or move.vy_mmps else "停车"
            moves.append(event_row(i, name, move.frame.pose, move.frame) + [move.vx_mmps, move.vy_mmps])
    write_csv(out / "stations.csv", stations[0].keys(), [row.values() for row in stations])
    write_csv(out / "events.csv", header, events)
    write_csv(out / "moves.csv", header + ["车系指令VX_mmps", "车系指令VY_mmps"], moves)
    bend = []
    for b in log.bend[:log.bend_count]:
        bend.append([b.ms, b.x_dmm / 10, b.y_dmm / 10, (b.y_dmm + log.bar_dmm) / 10,
                     b.yaw_cd / 100, b.offset_dmm / 10, b.raw, b.sensor_ok, b.command, b.track_state,
                     b.cmd_vx, b.cmd_vy, b.fb_vx, b.fb_vy, *b.wheel,
                     round(math.hypot(b.cmd_vx, b.cmd_vy), 1) if b.command == 3 else None,
                     round(math.hypot(b.fb_vx, b.fb_vy), 1)])
    write_csv(out / "bend.csv",
              ("任务时钟_ms X_mm Y_mm 探头Y_mm 航向_deg 滤波偏差_mm 红外原码 读数有效 指令类型 巡线状态 "
               "车系指令VX_mmps 车系指令VY_mmps 场地反馈VX_mmps 场地反馈VY_mmps LF_mmps RF_mmps LB_mmps RB_mmps "
               "指令合速_mmps 反馈合速_mmps").split(),
              bend)
    lines.append(f"首段 {log.bend_count} 点，截断 {log.bend_dropped} 点。速度为轮速推算，滑移时与实际车速有差异。")
    stages = TURN_START | TURN_END | FIFTH_STOP | READY
    if log.stations[4].events & stages == stages:
        for name, p, q in [("转车", log.turn_start, log.turn_end), ("前移至制动", log.turn_end, log.fifth_stop),
                           ("制动至观察", log.fifth_stop, log.stations[4].ready)]:
            x, y = delta_mm(p, q)
            lines.append(f"第 5 站{name}  里程 ΔX {x:+.1f} mm，ΔY {y:+.1f} mm，航向 {p.yaw_cd/100:.2f}° → {q.yaw_cd/100:.2f}°")
    report = "\n".join(lines)
    (out / "report.txt").write_text(report + "\n", encoding="utf-8-sig")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--swd", action="store_true", help="实车已完成且未断电，通过 ZF-WLFS 读取")
    group.add_argument("--bin", type=Path, help="离线解码 g_mission_log 二进制文件")
    parser.add_argument("--map", type=Path, default=MAP, help="与固件匹配的 IAR .map 文件")
    parser.add_argument("--out", type=Path, help="新建的输出目录，默认 captures/年月日-时分秒")
    args = parser.parse_args()
    out = args.out or Path("captures") / datetime.now().strftime("%Y%m%d-%H%M%S")
    try:
        data = read_swd(log_address(args.map)) if args.swd else args.bin.read_bytes()
        print(export(data, out))
        print(f"已保存到 {out.resolve()}")
    except Exception as exc:
        parser.exit(1, f"读取失败，实车请保持供电，不要复位。{exc}\n")


if __name__ == "__main__":
    main()
