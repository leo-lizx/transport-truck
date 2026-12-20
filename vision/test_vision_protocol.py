# -*- coding: utf-8 -*-
"""PC 端测试 vision/main.py 的协议打包、CRC8 一致性、LAB 阈值和单应矩阵求解。"""
import re
import struct
import sys
import types
from pathlib import Path

# 为纯 PC Python 注入 OpenMV 桩模块，仅测试算法与协议函数
for mod_name in ("sensor", "image", "machine"):
    if mod_name not in sys.modules:
        m = types.ModuleType(mod_name)
        if mod_name == "machine":
            m.UART = object
        sys.modules[mod_name] = m

VISION_DIR = Path(__file__).resolve().parent
REPO_ROOT = VISION_DIR.parent
sys.path.insert(0, str(VISION_DIR))

import main as vm
import calib_homography as ch


def test_crc8_matches_c_table():
    app_link_c = (REPO_ROOT / "project" / "code" / "app_link.c").read_text(encoding="utf-8", errors="ignore")
    m = re.search(r"k_crc8_table\[256\]\s*=\s*\{([^}]+)\}", app_link_c)
    assert m is not None, "未找到 app_link.c 中的 k_crc8_table"
    c_vals = [int(x, 16) for x in re.findall(r"0x[0-9A-Fa-f]{2}", m.group(1))]
    assert len(c_vals) == 256
    for i, expected in enumerate(c_vals):
        got = vm.crc8_smbus(bytes([i]))
        assert got == expected, f"CRC8 不一致 index={i}: py={got:#x} c={expected:#x}"
    print("PASS: CRC8 256-entry exact match with app_link.c")


def test_frame_pack_format():
    frame = vm.pack_block_frame(
        seq=0x2A,
        flags=vm.FLAG_FOUND | vm.FLAG_MM_VALID | vm.FLAG_IN_PICK_ROI,
        ex_0p1=-125,   # -12.5 mm
        ey_0p1=340,    # +34.0 mm
        conf=92,
        area_px=800,
    )
    assert len(frame) == 13
    sof1, sof2, ftype, flen, seq, flags, ex, ey, conf, area_d8, crc = struct.unpack("<BBBBBBhhBBB", frame)
    assert (sof1, sof2, ftype, flen) == (0xAA, 0x55, 0x12, 8)
    assert (seq, flags, ex, ey, conf, area_d8) == (0x2A, 0x07, -125, 340, 92, 100)
    assert crc == vm.crc8_smbus(frame[2:12])
    print("PASS: 0x12 binary frame pack & CRC8 verified")


def test_pick_center_and_axes():
    # 实物对中时，十字中心与发给底盘的毫米零点必须一致。
    u, v = vm.TARGET_U0, vm.TARGET_V0
    ex, ey, mm_ok = vm.pixel_to_arm_error(u, v)
    assert mm_ok and abs(ex) < 0.01 and abs(ey) < 0.01, (ex, ey)
    assert vm.pixel_to_arm_error(u - 10, v)[0] > 0 > vm.pixel_to_arm_error(u + 10, v)[0]
    assert vm.pixel_to_arm_error(u, v + 10)[1] > 0 > vm.pixel_to_arm_error(u, v - 10)[1]
    print("PASS: Pick center maps to zero with correct arm axes")


def test_measured_pick_point():
    # 130 mm 观察位使用棋盘格上的吸盘标记，十字和串口零点必须一致。
    u, v = 96.65, 106.37
    assert (vm.TARGET_U0, vm.TARGET_V0) == (u, v)
    x0, y0, ok = vm.pixel_to_arm_error(u, v)
    assert ok and abs(x0) < 0.001 and abs(y0) < 0.001
    frame = vm.pack_block_frame(0, 7, round(x0 * 10), round(y0 * 10), 60, 800)
    assert struct.unpack_from("<hh", frame, 6) == (0, 0)
    # 12 月 18 日黄块质心在恢复前一次标定后应重新出现当时记录的偏差。
    ex, ey, ok = vm.pixel_to_arm_error(99.0, 110.0)
    assert ok and abs(ex + 2.1791) < 0.001 and abs(ey - 4.0704) < 0.001
    # 在同一组棋盘格坐标检查相对位移，约束平移零点时保留尺度和交叉项。
    for du, dv, x, y in ((-10, 0, 10.4583, -0.5507), (0, 10, 0.7672, 10.8688)):
        dx, dy, ok = vm.pixel_to_arm_error(u + du, v + dv)
        assert ok and abs(dx - x0 - x) < 0.001 and abs(dy - y0 - y) < 0.001
    print("PASS: 130 mm pick point transmits zero and preserves checkerboard displacements")


def test_field_colors():
    # LAB 代表色只检查筛选边界，光照和印刷偏色仍由相机实测。
    thresholds = vm.COLOR_THRESHOLDS or vm.BROAD_THRESHOLDS

    def matches(lightness, a, b):
        return any(lo <= lightness <= hi and amin <= a <= amax and bmin <= b <= bmax
                   for lo, hi, amin, amax, bmin, bmax in thresholds)

    for lab in ((60, 56, 25), (70, 38, -22), (80, 4, 0), (8, 0, 0)):
        assert not matches(*lab), ("unexpected field target", lab)
    for lab in ((76, 4, -32), (55, -38, 15), (75, 3, 56)):
        assert matches(*lab), ("missing block color", lab)
    print("PASS: Legacy block colors accepted, field reference colors rejected")


def test_measured_lab_ranges():
    # 2026-12-18，每色 18 帧。整个取色范围需落在同一组阈值内，避免将方块切成碎片。
    thresholds = vm.COLOR_THRESHOLDS or vm.BROAD_THRESHOLDS
    blocks = {
        "purple": (47, 63, 34, 59, -65, -39),
        "green":  (66, 84, -56, -42, 48, 69),
        "yellow": (77, 96, -19, 7, 78, 93),
        "orange": (63, 72, 32, 54, 62, 74),
        "blue":   (61, 80, 1, 19, -45, -24),
        "pink":   (68, 80, 35, 55, -12, 7),
    }
    for name, sample in blocks.items():
        assert any(all(t[i] <= sample[i] and sample[i + 1] <= t[i + 1]
                       for i in (0, 2, 4)) for t in thresholds), ("uncovered block", name)

    # 六色初筛保持原有边界；偏红候选交给下方形状测试。
    marker = (19, 59, 40, 80, 19, 49)
    for t in thresholds:
        assert any(t[i + 1] < marker[i] or t[i] > marker[i + 1]
                   for i in (0, 2, 4)), ("red marker overlap", t)
    print("PASS: Six primary LAB ranges covered, marker colors left to shape checks")


def test_shape_recovery():
    # 用单色矩形模拟一个连通块，初筛和补检均按传入的 LAB 阈值决定是否可见。
    def detect(lab, rect=(80, 90, 34, 32), pixels=850):
        x, y, w, h = rect
        blob = types.SimpleNamespace(
            x=lambda: x, y=lambda: y, w=lambda: w, h=lambda: h,
            cx=lambda: x + w // 2, cy=lambda: y + h // 2,
            rect=lambda: rect, pixels=lambda: pixels,
        )

        scans = []

        def find_blobs(thresholds, **kwargs):
            scans.append(thresholds)
            lo, hi, amin, amax, bmin, bmax = thresholds[0]
            lightness, a, b = lab
            if lo <= lightness <= hi and amin <= a <= amax and bmin <= b <= bmax:
                return [blob]
            return []

        def statistics(roi):
            assert roi == (91, 100, 12, 12)
            return types.SimpleNamespace(a_mean=lambda: lab[1], b_mean=lambda: lab[2])

        img = types.SimpleNamespace(find_blobs=find_blobs, get_statistics=statistics)
        hit, source = vm.detect_block(img, vm.TARGET_U0, vm.TARGET_V0)
        assert scans.count(vm.SHAPE_THRESHOLDS) == (0 if hit and source == "6C" else 1)
        return hit, source

    for lab in ((72, 9, -34), (67, 43, 68), (55, 44, -52), (74, 43, -3)):
        hit, source = detect(lab)
        assert hit and source == "6C"
    # 偏色地面会进入粉色阈值，仍需排除狭长的局部纹理和过大的色斑。
    assert detect((89, 28, -16), (64, 92, 18, 28), 329)[0] is None
    assert detect((73, 38, -10), (44, 56, 100, 96), 4321)[0] is None
    for lab in ((31, 43, -49), (47, 44, 60), (53, 39, -4)):
        hit, source = detect(lab)
        assert source == "6C-S" and hit[:3] == (97, 106, 850)
    # 现场偏红块和地面标记色域重叠，同色时用投影面积区分。
    for lab in ((60, 68, 16), (59, 69, 15), (55, 75, 31), (55, 40, 19), (58, 54, 49)):
        hit, source = detect(lab, pixels=1020)
        assert hit and source == "6C-S", ("missed reddish block", lab)
        assert detect(lab, (81, 92, 36, 33), 689)[0] is None, ("small patch", lab)
    for lab in ((70, 38, -22), (76, 15, -12)):
        assert detect(lab)[0] is None, ("unexpected square", lab)
    for rect, px in (((80, 90, 21, 21), 400), ((65, 74, 56, 56), 1600),
                     ((80, 90, 44, 26), 980), ((80, 90, 34, 32), 400),
                     ((10, 90, 34, 32), 900)):
        assert detect((47, 44, 60), rect, px)[0] is None, ("unexpected shape", rect)
    print("PASS: Reddish blocks, small-patch rejection and direct detection priority")


def test_homography_and_pixel_mapping():
    # 模拟带轻微透视倾斜的 35 mm 顶面映射
    pts = [
        (160.0, 120.0,   0.0,   0.0),
        (210.0, 118.0,  60.0,   2.0),
        (110.0, 122.0, -60.0,  -2.0),
        (158.0,  70.0,   2.0,  60.0),
        (162.0, 170.0,  -2.0, -60.0),
        (205.0,  72.0,  55.0,  58.0),
        (115.0, 168.0, -55.0, -58.0),
    ]
    H = ch.solve_homography(pts)
    max_err, mean_err, _ = ch.evaluate_homography(H, pts)
    assert max_err < 1.5, f"残差超标: {max_err}"

    original = vm.HOMOGRAPHY
    try:
        vm.HOMOGRAPHY = tuple(H)
        ex, ey, mm_ok = vm.pixel_to_arm_error(160.0, 120.0)
        assert mm_ok and abs(ex) < 1.0 and abs(ey) < 1.0
    finally:
        vm.HOMOGRAPHY = original
    print(f"PASS: Homography solver verified (mean={mean_err:.3f}mm, max={max_err:.3f}mm)")


if __name__ == "__main__":
    test_crc8_matches_c_table()
    test_frame_pack_format()
    test_pick_center_and_axes()
    test_measured_pick_point()
    test_field_colors()
    test_measured_lab_ranges()
    test_shape_recovery()
    test_homography_and_pixel_mapping()
    print("ALL VISION HOST TESTS PASSED")
