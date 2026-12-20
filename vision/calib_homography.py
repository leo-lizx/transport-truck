# -*- coding: utf-8 -*-
"""PC 端像素到臂系毫米的单应矩阵 H 标定工具。B07C 已有实测矩阵，按需重算。

1. 观察 35 mm 方块顶面时，胶唇离地 130 mm。复现原棋盘格时，在 35 mm
   方块上垫 3.3 mm 厚的棋盘格，胶唇离地 133 mm。
2. 记录同一平面上的像素与臂系坐标。吸盘落点为 (0, 0)，沿臂向外为 +X，
   朝臂左为 +Y。main.py 的 CALIB 读彩块质心，棋盘格角点需从原图提取。
3. 用实测数据替换 POINTS，检查残差及吸点零位后再更新 main.py。请勿写入示例矩阵。
"""
import numpy as np

# 仅演示坐标方向。至少 4 点，推荐 9 点以上，覆盖吸点附近的工作区域。
# (像素 u, 像素 v, 相对吸盘的臂系 x_arm_mm, y_arm_mm)
POINTS = [
    (100.0, 110.0,   0.0,   0.0),
    (120.0, 110.0, -21.0,   0.0),
    ( 80.0, 110.0,  21.0,   0.0),
    (100.0,  90.0,   0.0, -22.0),
    (100.0, 130.0,   0.0,  22.0),
]


def solve_homography(points):
    """DLT 最小二乘求解 3x3 平面单应矩阵 H（pixel -> arm_mm），返回归一化后的 9 元素列表。"""
    if len(points) < 4:
        raise ValueError("至少需要 4 组对应点")
    rows = []
    for u, v, x, y in points:
        rows.append([u, v, 1.0, 0.0, 0.0, 0.0, -x * u, -x * v, -x])
        rows.append([0.0, 0.0, 0.0, u, v, 1.0, -y * u, -y * v, -y])
    A = np.asarray(rows, dtype=np.float64)
    _, _, vh = np.linalg.svd(A)
    h = vh[-1]
    if abs(h[8]) < 1e-12:
        raise ValueError("标定点共线或奇异")
    h = h / h[8]
    return h.tolist()


def evaluate_homography(h, points):
    """计算每点重投影误差 (mm)，返回 (max_err_mm, mean_err_mm, per_point)。"""
    errs = []
    for u, v, x, y in points:
        denom = h[6] * u + h[7] * v + h[8]
        px = (h[0] * u + h[1] * v + h[2]) / denom
        py = (h[3] * u + h[4] * v + h[5]) / denom
        err = float(np.hypot(px - x, py - y))
        errs.append((u, v, x, y, px, py, err))
    max_e = max(e[6] for e in errs)
    mean_e = sum(e[6] for e in errs) / len(errs)
    return max_e, mean_e, errs


if __name__ == "__main__":
    H = solve_homography(POINTS)
    max_err, mean_err, detail = evaluate_homography(H, POINTS)
    print("HOMOGRAPHY = (")
    for r in range(3):
        print("    %.8f, %.8f, %.8f," % (H[3 * r], H[3 * r + 1], H[3 * r + 2]))
    print(")")
    print("重投影残差: mean=%.3f mm, max=%.3f mm" % (mean_err, max_err))
    for u, v, x, y, px, py, err in detail:
        print("  (%6.1f,%6.1f) -> true(%+6.1f,%+6.1f) pred(%+6.1f,%+6.1f) err=%.3fmm" % (
            u, v, x, y, px, py, err))
