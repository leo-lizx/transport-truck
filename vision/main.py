# OpenART Plus (MicroPython / OpenMV) 方块视觉精对准与空吸复检脚本
#
# 硬件连接：OpenART Plus UART12 (XH2.54) <-> RT1064 P5 (LPUART4: C16 TX / C17 RX), 115200 8N1
# SD 卡根目录必备文件：cmm_cfg.csv、cmm_load.py、本脚本(改名 main.py)
#
# 二进制帧格式 (复用 RT1064 app_link，共 13 字节，CRC8 poly=0x07 init=0x00)：
#   [0]    0xAA  SOF1
#   [1]    0x55  SOF2
#   [2]    0x12  TYPE (APP_LINK_TYPE_BLOCK_OFFSET)
#   [3]    0x08  LEN  (8 字节载荷)
#   [4]    seq       uint8 (0..255 自增)
#   [5]    flags     uint8: bit0=FOUND, bit1=MM_VALID(1=0.1mm,0=0.1px), bit2=IN_PICK_ROI
#   [6..7] ex_0p1    int16 LE: 臂系 +X_arm (沿小臂向外) 误差, 单位 0.1 mm (或 0.1 px)
#   [8..9] ey_0p1    int16 LE: 臂系 +Y_arm (垂直小臂向左) 误差, 单位 0.1 mm (或 0.1 px)
#   [10]   conf      uint8 (0..100)
#   [11]   area_div8 uint8 (像素面积/8, 上限 255)
#   [12]   crc8      uint8 (覆盖 Byte 2..11)

import sensor, image, time, math, struct
from machine import UART

# ========================= 1. 运行开关与标定参数 =========================
RUN_MODE = "RUN"            # RUN 持续发帧，CALIB 只统计已检出目标的质心和 LAB 均值
ENABLE_UART = True          # RUN 模式下通过 UART12 发送 0x12 二进制帧
DEBUG_PRINT = True          # IDE 调试时置 True 输出 ASCII CSV; 比赛置 False 保帧率

UART_ID = 12
UART_BAUD = 115200

# 图像与固定曝光（实车在场地光照下测好后填入，防止车体阴影造成色漂）
FRAME_W = 320
FRAME_H = 240
LOCK_EXPOSURE = False       # 实测好 EXPOSURE_US 后改 True
EXPOSURE_US = 8000
LOCK_AWB = False            # 实测好 AWB_GAIN_DB 后改 True
AWB_GAIN_DB = (0.0, 0.0, 0.0)

# 搜索区域避开右侧车体绿板和黄双仓，130 mm 观察位需用空场复核。
SEARCH_ROI = (10, 15, 150, 200)

# QVGA，胶唇离地 130 mm。采用 2026-12-15 棋盘格上的吸盘标记点。
TARGET_U0 = 96.65
TARGET_V0 = 106.37

# 保留 80 角点棋盘格的尺度和透视，离线扣除原矩阵在标记点的输出 (+0.02215, +0.15730) mm。
# 重新标定吸点时，H 的前两行分别减去该点的 ex、ey 乘第三行，保证发给主控的误差归零。
#   x_arm_mm = (H0*u + H1*v + H2) / (H6*u + H7*v + H8)  (+X_arm 沿小臂向外 = 画面向左 -u)
#   y_arm_mm = (H3*u + H4*v + H5) / (H6*u + H7*v + H8)  (+Y_arm 垂直小臂向左 = 画面向下 +v)
# 当 HOMOGRAPHY 为 None 时，退回线性当量模式。
HOMOGRAPHY = (
    -1.03446306, 0.07581377, 91.91654457,
    0.05446791, 1.07407408, -119.51358348,
    0.00005787, -0.00014929, 1.00000000,
)

# 线性初调参数（仅 HOMOGRAPHY is None 时生效，取棋盘格吸点附近的近似比例）
MM_PER_PX_X = 1.05          # 沿臂方向 (+X_arm) 毫米/像素
MM_PER_PX_Y = 1.10          # 垂直臂方向 (+Y_arm) 毫米/像素
# 图像 (du=cx-u0, dv=cy-v0) 到臂系 (ex_arm, ey_arm) 的方向映射：
#   ex_arm = (du * MAP_DU_TO_EX + dv * MAP_DV_TO_EX) * scale_x
#   ey_arm = (du * MAP_DU_TO_EY + dv * MAP_DV_TO_EY) * scale_y
MAP_DU_TO_EX = -1.0
MAP_DV_TO_EX = 0.0
MAP_DU_TO_EY = 0.0
MAP_DV_TO_EY = 1.0

# 候选形状过滤（胶唇离地 130 mm 时，35 mm 方块顶面边长约 33 px）
AREA_MIN = 180
AREA_MAX = 6000
DENSITY_MIN = 0.45
ASPECT_MIN = 0.50
ASPECT_MAX = 2.00

# 仅模式 12、13 在 185 mm 复检。模式 14、15 吸取后直接转仓。
VERIFY_RADIUS_PX = 25.0

# 质心一阶低通与丢失防抖
EMA_ALPHA = 0.45            # 0.45 兼顾响应速度与抑制 1px 量化抖动
LOST_HOLD_FRAMES = 2        # 连续 2 帧未见即上报 FOUND=0（约 80 ms，响应快不拖尾）

# 130 mm 观察位六色预设，顺序为 (Lmin, Lmax, Amin, Amax, Bmin, Bmax)。
# 六色初筛保留原范围，粉色和橙色之间的偏红物块交给下方形状补检。
COLOR_THRESHOLDS = [
    (35,  76,  26,  70, -80, -29),  # 紫
    (45,  96, -74, -27,  10,  85),  # 绿
    (63, 100, -26,  17,  50, 106),  # 黄
    (52,  84,  23,  61,  55,  86),  # 橙
    (45,  95, -20,  24, -66, -21),  # 浅蓝
    (60,  90,  28,  62, -17,  12),  # 粉
]

# 仅当 COLOR_THRESHOLDS 为空时启用原三色配置。
BROAD_THRESHOLDS = [
    (15, 95, -128, -18, -128, 127),  # 绿
    (15, 95, -128,  17,   18, 127),  # 黄
    (15, 95, -128,  17, -128, -18),  # 蓝
]

# 六色未命中时只多扫一次。允许高 A 的偏红物块，按 130 mm 观察位的大小筛选。
SHAPE_THRESHOLDS = [(25, 100, 27, 127, -95, 105)]
SHAPE_SIDE_MIN = 25
SHAPE_SIDE_MAX = 52         # 约 33 px 的方块旋转 45° 后外接框可达 47 px
SHAPE_PIXELS_MIN = 800      # 35 mm 块顶约 33×33 px，较小的地面色斑不参与补检
SHAPE_PIXELS_MAX = 1800
SHAPE_MIN_RATIO = 0.72

# ========================= 2. 协议与工具函数 =========================
SOF1 = 0xAA
SOF2 = 0x55
FRAME_TYPE_BLOCK = 0x12
FRAME_LEN_BLOCK = 8

FLAG_FOUND = 0x01
FLAG_MM_VALID = 0x02
FLAG_IN_PICK_ROI = 0x04


def crc8_smbus(data):
    """CRC-8 poly=0x07, init=0x00，与 RT1064 app_link.c k_crc8_table 逐字节一致。"""
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def clamp_int16(val):
    v = int(round(val))
    if v < -32768:
        return -32768
    if v > 32767:
        return 32767
    return v


def pack_block_frame(seq, flags, ex_0p1, ey_0p1, conf, area_px):
    """打包 13 字节 0x12 二进制帧。"""
    area_d8 = min(255, max(0, int(area_px // 8)))
    conf_u8 = min(100, max(0, int(conf)))
    body = struct.pack(
        "<BBBBhhBB",
        FRAME_TYPE_BLOCK,
        FRAME_LEN_BLOCK,
        seq & 0xFF,
        flags & 0xFF,
        clamp_int16(ex_0p1),
        clamp_int16(ey_0p1),
        conf_u8,
        area_d8,
    )
    crc = crc8_smbus(body)
    return bytes((SOF1, SOF2)) + body + bytes((crc,))


def pixel_to_arm_error(cx, cy):
    """返回 (ex_val, ey_val, mm_valid)：已标定则返回毫米，否则返回像素。"""
    if HOMOGRAPHY is not None:
        h = HOMOGRAPHY
        denom = h[6] * cx + h[7] * cy + h[8]
        if abs(denom) > 1e-6:
            ex = (h[0] * cx + h[1] * cy + h[2]) / denom
            ey = (h[3] * cx + h[4] * cy + h[5]) / denom
            return ex, ey, True

    du = cx - TARGET_U0
    dv = cy - TARGET_V0
    raw_x = du * MAP_DU_TO_EX + dv * MAP_DV_TO_EX
    raw_y = du * MAP_DU_TO_EY + dv * MAP_DV_TO_EY
    if MM_PER_PX_X > 0.0 and MM_PER_PX_Y > 0.0:
        return raw_x * MM_PER_PX_X, raw_y * MM_PER_PX_Y, True
    return raw_x, raw_y, False


def blob_center(b):
    """亚像素质心，退回整数质心。"""
    try:
        m = b.moments()
        if m[0] > 0:
            return (m[1] / m[0], m[2] / m[0])
    except Exception:
        pass
    return (float(b.cx()), float(b.cy()))


def confirm_block_shape(img, blob):
    """仅在补检时限制最小尺寸并检查中心，常规检测仍允许高位复检的小块。"""
    w, h = blob.w(), blob.h()
    if min(w, h) < SHAPE_SIDE_MIN:
        return False
    if not SHAPE_PIXELS_MIN <= blob.pixels() <= SHAPE_PIXELS_MAX:
        return False

    # 只取中心 12×12 排除偏紫的背景，不按红色范围否决物块。
    u, v = blob.x() + w // 2, blob.y() + h // 2
    st = img.get_statistics(roi=(u - 6, v - 6, 12, 12))
    a, b = st.a_mean(), st.b_mean()
    return a >= 27 and (b <= -26 or b >= -17)


def find_best_block(img, thresholds, ref_u, ref_v, check_shape=False):
    """筛选符合形状约束且离参考点最近的方块，返回 (cx, cy, pixels, conf, rect) 或 None。"""
    best = None
    best_d2 = None
    for th in thresholds:
        blobs = img.find_blobs(
            [th],
            roi=SEARCH_ROI,
            x_stride=2,
            y_stride=2,
            area_threshold=AREA_MIN,
            pixels_threshold=AREA_MIN,
            merge=True,
            margin=6,
        )
        for b in blobs:
            px = b.pixels()
            if px < AREA_MIN or px > AREA_MAX:
                continue
            bw = b.w()
            bh = b.h()
            if bw <= 0 or bh <= 0:
                continue
            aspect = bw / bh
            density = px / (bw * bh)
            if not (ASPECT_MIN <= aspect <= ASPECT_MAX) or density < DENSITY_MIN:
                continue
            # 过滤贴 SEARCH_ROI 边界的残缺块
            rx, ry, rw, rh = SEARCH_ROI
            if b.x() <= rx + 1 or b.y() <= ry + 1 or (b.x() + bw) >= (rx + rw - 1) or (b.y() + bh) >= (ry + rh - 1):
                continue
            # 紫、橙、粉及补检的 A 下限为正。排除偏色地面的长条纹和大色斑。
            if th[2] > 0:
                long_side = max(bw, bh)
                if long_side > SHAPE_SIDE_MAX or min(bw, bh) < SHAPE_MIN_RATIO * long_side:
                    continue
            if check_shape and not confirm_block_shape(img, b):
                continue
            cx, cy = blob_center(b)
            d2 = (cx - ref_u) * (cx - ref_u) + (cy - ref_v) * (cy - ref_v)
            if best_d2 is None or d2 < best_d2:
                conf = min(100, int(density * 100))
                best = (cx, cy, px, conf, b.rect())
                best_d2 = d2
    return best


def detect_block(img, ref_u, ref_v):
    """优先沿用六色质心。清空预设时只跑原三色流程。"""
    if not COLOR_THRESHOLDS:
        return find_best_block(img, BROAD_THRESHOLDS, ref_u, ref_v), "3C"
    hit = find_best_block(img, COLOR_THRESHOLDS, ref_u, ref_v)
    if hit is not None:
        return hit, "6C"
    hit = find_best_block(img, SHAPE_THRESHOLDS, ref_u, ref_v, check_shape=True)
    return hit, "6C-S" if hit is not None else "6C"


def init_camera():
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)
    sensor.skip_frames(time=1500)
    if LOCK_EXPOSURE:
        try:
            sensor.set_auto_exposure(False, exposure_us=EXPOSURE_US)
        except Exception:
            pass
    if LOCK_AWB:
        try:
            sensor.set_auto_whitebal(False, rgb_gain_db=AWB_GAIN_DB)
        except Exception:
            pass


def draw_debug(img, found, cx, cy, ex, ey, mm_ok, in_pick, fps, source):
    tx = int(round(TARGET_U0))
    ty = int(round(TARGET_V0))
    img.draw_rectangle(SEARCH_ROI, color=(120, 120, 120))
    img.draw_circle(tx, ty, int(VERIFY_RADIUS_PX), color=(0, 180, 255))
    img.draw_cross(tx, ty, size=8, color=(255, 255, 255))
    img.draw_string(4, FRAME_H - 16, "V2 " + source, color=(255, 255, 0), scale=1)
    if found:
        icx = int(round(cx))
        icy = int(round(cy))
        img.draw_cross(icx, icy, size=6, color=(0, 255, 0))
        img.draw_line(tx, ty, icx, icy, color=(0, 255, 0))
        unit = "mm" if mm_ok else "px"
        img.draw_string(4, 4, "ex=%.1f ey=%.1f%s P=%d %.0ffps" % (ex, ey, unit, int(in_pick), fps),
                        color=(255, 255, 0), scale=1)
    else:
        img.draw_string(4, 4, "LOST %.0ffps" % fps, color=(255, 0, 0), scale=1)


# ========================= 3. 主循环 =========================
def main():
    init_camera()
    uart = UART(UART_ID, baudrate=UART_BAUD) if (ENABLE_UART and RUN_MODE == "RUN") else None
    clock = time.clock()

    seq = 0
    lost_cnt = LOST_HOLD_FRAMES
    filt_u = TARGET_U0
    filt_v = TARGET_V0
    calib_samples = []

    while True:
        clock.tick()
        img = sensor.snapshot()
        fps = clock.fps()

        ref_u = filt_u if lost_cnt == 0 else TARGET_U0
        ref_v = filt_v if lost_cnt == 0 else TARGET_V0
        hit, source = detect_block(img, ref_u, ref_v)

        if hit is not None:
            cx, cy, area_px, conf, rect = hit
            if lost_cnt > 0:
                filt_u, filt_v = cx, cy
            else:
                filt_u = EMA_ALPHA * cx + (1.0 - EMA_ALPHA) * filt_u
                filt_v = EMA_ALPHA * cy + (1.0 - EMA_ALPHA) * filt_v
            lost_cnt = 0
            found = True
        else:
            lost_cnt += 1
            area_px = 0
            conf = 0
            found = (lost_cnt < LOST_HOLD_FRAMES)

        if RUN_MODE == "CALIB":
            if hit is not None:
                calib_samples.append((hit[0], hit[1]))
                if len(calib_samples) >= 20:
                    avg_u = sum(p[0] for p in calib_samples) / len(calib_samples)
                    avg_v = sum(p[1] for p in calib_samples) / len(calib_samples)
                    st = img.get_statistics(roi=hit[4])
                    print("CALIB u0=%.2f v0=%.2f area=%d LAB_mean=(%d,%d,%d)" % (
                        avg_u, avg_v, hit[2], st.l_mean(), st.a_mean(), st.b_mean()))
                    calib_samples = []
            ex, ey, mm_ok = pixel_to_arm_error(filt_u, filt_v)
            draw_debug(img, hit is not None, filt_u, filt_v, ex, ey, mm_ok, True, fps, source)
            continue

        # RUN 模式：计算误差并打包发送 0x12 帧
        flags = 0
        ex_0p1 = 0
        ey_0p1 = 0
        in_pick = False
        ex = 0.0
        ey = 0.0
        mm_ok = False

        if found:
            ex, ey, mm_ok = pixel_to_arm_error(filt_u, filt_v)
            dist_to_target = math.sqrt((filt_u - TARGET_U0) ** 2 + (filt_v - TARGET_V0) ** 2)
            in_pick = (dist_to_target <= VERIFY_RADIUS_PX)
            flags |= FLAG_FOUND
            if mm_ok:
                flags |= FLAG_MM_VALID
            if in_pick:
                flags |= FLAG_IN_PICK_ROI
            ex_0p1 = int(round(ex * 10.0))
            ey_0p1 = int(round(ey * 10.0))

        if uart is not None:
            uart.write(pack_block_frame(seq, flags, ex_0p1, ey_0p1, conf, area_px))
        seq = (seq + 1) & 0xFF

        if DEBUG_PRINT:
            print("%d,%d,%.2f,%.2f,%.2f,%.2f,%d,%d,%.1f" % (
                seq, flags, filt_u, filt_v, ex, ey, conf, area_px, fps))
            draw_debug(img, found, filt_u, filt_v, ex, ey, mm_ok, in_pick, fps, source)


if __name__ == "__main__":
    main()
