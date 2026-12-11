# Tools/gen_sphere_lut.py
"""
2026-544 椭球（橄榄球）灯阵几何建模与 Flash 查表 (LUT) 离线生成脚本

[DESIGN / 架构溯源]
1. 零三角函数开销：灯珠与 10 个压感片在椭球壳上的物理位置固定不动，
   因此由本脚本在 PC 端离线建好 3D 竖立椭球模型并求解表面真实测地距离 (mm)，
   导出纯 const uint8_t 数组烧录进 APM32F103C8T6 Flash（合计仅 3KB），
   单片机运行时纯查表，核心渲染引擎 (app_light_engine.c) 一行代码无需改动。
2. 真实弧长布点：10 行灯珠严格按灯带纵向中心距沿椭球经线弧长积分排布，
   15 列按赤道处横向中心距首尾闭合，避免在橄榄球两极产生拉伸/挤压畸变。
3. 列优先逻辑编号：严格遵循规格书 2.1 节，logic_idx = col * 10 + row
   (col = 0..14 沿经度均分 360° 无缝绕回；row = 0 为球顶，row = 9 为球底)。
4. 协议兼容：g_zone_coords_deg 保持地心经纬度 (theta_deg, phi_deg) 定义，
   与蓝牙 0x21 / 0x22 指令格式完全兼容。
"""

import sys
from pathlib import Path
import numpy as np


# ==============================================================================
#                     一、物理几何参数区（实物装配后按需校准）
# ==============================================================================

NUM_COLS = 15
NUM_ROWS = 10
NUM_LEDS = NUM_COLS * NUM_ROWS  # 150，严格列优先: logic_idx = col * 10 + row

# ---------- 1.1 椭球与灯珠标准参数（竖立橄榄球/长旋转椭球，单位 mm） ----------
SHELL_HEIGHT_MM      = 110.0  # 长轴总高度（上下极点距离）
SHELL_WIDTH_MM       = 88.5   # 短轴最大直径（赤道直径）
LED_PITCH_VERT_MM    = 10.5   # 同列灯珠纵向中心距：从赤道对称向南北极排 10 行，横向直接 15 等分纬线
ROW_CENTER_OFFSET_MM = 0.0    # 整体上下偏移微调 (mm)：0.0 = 上下对称居中；>0 下移，<0 上移

ELLIPSOID_A_MM = SHELL_WIDTH_MM * 0.5   # 赤道半轴 (44.25 mm)
ELLIPSOID_C_MM = SHELL_HEIGHT_MM * 0.5  # 极半轴   (55.00 mm)

# ---------- 1.3 10 个光区中心坐标: (地心极角 theta_deg [0~180], 经度 phi_deg [0~360)) ----------
# 当前按《集成电路软件需求v2.txt》“西瓜正交2刀4瓣 + 横切分3层 + 底部合并”排布（上4 + 中4 + 下2）
# 顺序必须与单片机 ZoneConfig[0..9] 的光区编号保持一致。
# 实物贴好压感片后，可直接用下方 grid_to_deg(col, row) 替换为实测坐标。
ZONE_COORDS_DEG = [
    # 上层 4 区 (Z0~Z3)
    (42.0,  45.0), (42.0, 135.0), (42.0, 225.0), (42.0, 315.0),
    # 中层 4 区 (Z4~Z7)
    (90.0,  45.0), (90.0, 135.0), (90.0, 225.0), (90.0, 315.0),
    # 下层合并 2 区 (Z8~Z9)
    (138.0, 90.0), (138.0, 270.0),
]
NUM_ZONES = len(ZONE_COORDS_DEG)

# ==============================================================================
#                     二、泛白权重表模式与参数区（物理距离 mm）
# ==============================================================================
# [DESIGN / PITFALL] 为什么默认推荐 "radial" 而不是 "voronoi"？
# - "radial" 严格按椭球表面真实测地距离 (mm) 衰减，按压光斑在橄榄球表面呈等物理半径真圆，
#   不会因长短轴比例被拉扁，波速在纵向/横向也完全一致。
WEIGHT_MODE = "radial"  # "radial" (推荐) / "voronoi" (传统切西瓜分区)

# radial 模式参数（按表面物理半径 mm 标定，等效原圆球 8° / 52°）：
SPOT_CORE_MM  = 7.0     # 中心满亮核心半径 (mm，模拟指腹接触半径 ~7mm)
SPOT_OUTER_MM = 45.0    # 泛白衰减归零的外缘半径 (mm，直径 ~90mm)
SPOT_GAMMA    = 1.2     # 衰减曲线软硬（1.0 = 标准余弦；>1 更聚焦中心；<1 更饱满柔和）

# voronoi 模式参数（仅 WEIGHT_MODE == "voronoi" 时生效，单位 mm）：
TRANSITION_HALF_WIDTH_MM = 15.5


# ==============================================================================
#                     三、椭球几何与表面测地距离求解（纯 NumPy）
# ==============================================================================

def _build_meridian_arc_table(a: float, c: float, n_samples: int = 20001) -> tuple[np.ndarray, np.ndarray]:
    """构建椭球参数角 beta ∈ [0, pi] 与经线表面弧长 s(mm) 的高精度对照表"""
    betas = np.linspace(0.0, np.pi, n_samples)
    ds_db = np.hypot(a * np.cos(betas), c * np.sin(betas))
    # 梯形积分，20000 段精度优于 1e-6 mm
    seg_s = 0.5 * (ds_db[:-1] + ds_db[1:]) * (betas[1] - betas[0])
    arcs = np.concatenate([[0.0], np.cumsum(seg_s)])
    return betas, arcs


def compute_row_geometry(a: float, c: float) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    """按灯带真实纵向中心距沿椭球经线布点，返回 (row_s_mm, row_beta_rad, row_theta_geo_deg, L_meridian_mm)"""
    betas, arcs = _build_meridian_arc_table(a, c)
    l_meridian = float(arcs[-1])

    led_span = (NUM_ROWS - 1) * LED_PITCH_VERT_MM
    if led_span > l_meridian:
        raise ValueError(f"10 颗灯珠跨度 ({led_span:.2f}mm) 超过椭球经线总长 ({l_meridian:.2f}mm)")

    s0 = 0.5 * (l_meridian - led_span) + ROW_CENTER_OFFSET_MM
    row_s = s0 + np.arange(NUM_ROWS, dtype=np.float64) * LED_PITCH_VERT_MM
    row_s = np.clip(row_s, 1e-3, l_meridian - 1e-3)

    row_beta = np.interp(row_s, arcs, betas)
    row_r = a * np.sin(row_beta)
    row_z = c * np.cos(row_beta)
    row_theta_geo_deg = np.rad2deg(np.arctan2(row_r, row_z))
    return row_s, row_beta, row_theta_geo_deg, l_meridian


def grid_to_deg(col: float, row: float) -> tuple[float, float]:
    """辅助换算：根据实物压感所在 (列号 0~14, 行号 0~9) 换算为椭球地心 (极角°, 经度°)，支持小数"""
    _, _, row_thetas, _ = compute_row_geometry(ELLIPSOID_A_MM, ELLIPSOID_C_MM)
    row_clamped = float(np.clip(row, 0.0, NUM_ROWS - 1.0))
    theta = float(np.interp(row_clamped, np.arange(NUM_ROWS, dtype=np.float64), row_thetas))
    phi = float((col % NUM_COLS) * (360.0 / NUM_COLS))
    return (theta, phi)


def geocentric_to_ellipsoid_xyz(theta_deg: np.ndarray, phi_deg: np.ndarray, a: float, c: float) -> np.ndarray:
    """将地心经纬角 (theta_deg, phi_deg) 沿径向射线投射到旋转椭球 (x^2+y^2)/a^2 + z^2/c^2 = 1 上"""
    t = np.deg2rad(theta_deg)
    p = np.deg2rad(phi_deg)
    d = np.stack([np.sin(t) * np.cos(p), np.sin(t) * np.sin(p), np.cos(t)], axis=-1)
    scale = np.sqrt((d[..., 0] ** 2 + d[..., 1] ** 2) / (a * a) + (d[..., 2] ** 2) / (c * c))
    return d / np.maximum(scale[..., None], 1e-12)


def _project_ellipsoid(p: np.ndarray, a: float, c: float) -> np.ndarray:
    """将 3D 点沿径向投影回椭球表面"""
    scale = np.sqrt((p[..., 0] ** 2 + p[..., 1] ** 2) / (a * a) + (p[..., 2] ** 2) / (c * c))
    return p / np.maximum(scale[..., None], 1e-12)


def _relax_geodesic_curves(pts: np.ndarray, a: float, c: float, iters: int = 180) -> np.ndarray:
    """黎曼流形离散曲线松弛：沿椭球切平面迭代拉直曲线，收敛到精确测地线并返回长度 (mm)"""
    inv_sq = np.array([1.0 / (a * a), 1.0 / (a * a), 1.0 / (c * c)], dtype=np.float64)
    for _ in range(iters):
        mid = 0.5 * (pts[..., :-2, :] + pts[..., 2:, :])
        cur = pts[..., 1:-1, :]
        step = mid - cur
        n = cur * inv_sq
        n /= np.maximum(np.linalg.norm(n, axis=-1, keepdims=True), 1e-12)
        step_tan = step - np.sum(step * n, axis=-1, keepdims=True) * n
        pts[..., 1:-1, :] = _project_ellipsoid(cur + 0.9 * step_tan, a, c)
    segs = np.linalg.norm(pts[..., 1:, :] - pts[..., :-1, :], axis=-1)
    return np.sum(segs, axis=-1)


def ellipsoid_geodesic_matrix_mm(
    p0_arr: np.ndarray, p1_arr: np.ndarray, a: float, c: float, segments: int = 40, iters: int = 180
) -> np.ndarray:
    """
    批量计算椭球表面两点组之间的全局最短测地距离矩阵 (mm)。
    对大夹角(>0.65*pi)额外评估绕腰左右两条候选路径取最小值，防止在长椭球赤道对跖处卡在过极点鞍点。
    """
    z_cnt, n_cnt = p0_arr.shape[0], p1_arr.shape[0]
    p0 = np.broadcast_to(p0_arr[:, None, :], (z_cnt, n_cnt, 3)).copy()
    p1 = np.broadcast_to(p1_arr[None, :, :], (z_cnt, n_cnt, 3)).copy()

    axes = np.array([a, a, c], dtype=np.float64)
    u0 = p0 / axes
    u1 = p1 / axes
    dot = np.clip(np.sum(u0 * u1, axis=-1), -1.0, 1.0)
    omega = np.arccos(dot)
    sin_om = np.sin(omega)

    t = np.linspace(0.0, 1.0, segments + 1).reshape(1, 1, segments + 1, 1)
    u0_e, u1_e = u0[..., None, :], u1[..., None, :]
    om_e, sin_e = omega[..., None, None], sin_om[..., None, None]

    # 赤道切向正交向量，用于对跖点与绕腰候选路径初始化
    eq_ortho = np.stack([-u0[..., 1], u0[..., 0], np.zeros_like(u0[..., 2])], axis=-1)
    eq_norm = np.linalg.norm(eq_ortho, axis=-1, keepdims=True)
    fallback = np.zeros_like(u0)
    fallback[..., 0] = 1.0
    eq_ortho = np.where(eq_norm > 1e-6, eq_ortho / np.maximum(eq_norm, 1e-12), fallback)
    eq_e = eq_ortho[..., None, :]

    slerp = (np.sin((1.0 - t) * om_e) * u0_e + np.sin(t * om_e) * u1_e) / np.where(sin_e > 1e-6, sin_e, 1.0)
    lin = (1.0 - t) * u0_e + t * u1_e
    anti = np.cos(t * np.pi) * u0_e + np.sin(t * np.pi) * eq_e

    u_init = np.where(
        (omega < 1e-4)[..., None, None],
        lin,
        np.where((omega > np.pi - 1e-4)[..., None, None], anti, slerp),
    )
    pts = _project_ellipsoid(u_init * axes, a, c)
    pts[..., 0, :] = p0
    pts[..., -1, :] = p1
    d_best = _relax_geodesic_curves(pts, a, c, iters=iters)

    # 大跨度对点额外比选绕腰正/反方向路径，确保长椭球全局最短
    mask_far = omega > 0.65 * np.pi
    if np.any(mask_far):
        p0_f, p1_f = p0[mask_far], p1[mask_far]
        u0_f, u1_f = u0[mask_far], u1[mask_far]
        eq_f = eq_ortho[mask_far]
        t_f = np.linspace(0.0, 1.0, segments + 1).reshape(1, segments + 1, 1)
        for sign in (+1.0, -1.0):
            mid_u = 0.5 * (u0_f + u1_f) + sign * 0.6 * eq_f
            mid_u /= np.maximum(np.linalg.norm(mid_u, axis=-1, keepdims=True), 1e-12)
            u_c = (
                ((1.0 - t_f) ** 2) * u0_f[:, None, :]
                + 2.0 * (1.0 - t_f) * t_f * mid_u[:, None, :]
                + (t_f ** 2) * u1_f[:, None, :]
            )
            pts_c = _project_ellipsoid(u_c * axes, a, c)
            pts_c[:, 0, :] = p0_f
            pts_c[:, -1, :] = p1_f
            d_c = _relax_geodesic_curves(pts_c, a, c, iters=iters)
            d_best[mask_far] = np.minimum(d_best[mask_far], d_c)

    return d_best


def build_model_and_luts():
    """构建 150 灯珠与 10 光区的 3D 竖立椭球模型，并离线计算两张 uint8 查表"""
    row_s, row_beta, row_theta_geo_deg, l_meridian = compute_row_geometry(ELLIPSOID_A_MM, ELLIPSOID_C_MM)

    # 1. 列优先生成 150 颗灯珠真实 3D 坐标 (mm)：indexing="ij" 展平即 idx = col * 10 + row
    col_phis_rad = np.deg2rad(np.arange(NUM_COLS, dtype=np.float64) * (360.0 / NUM_COLS))
    phi_grid, beta_grid = np.meshgrid(col_phis_rad, row_beta, indexing="ij")
    led_xyz_mm = np.stack(
        [
            ELLIPSOID_A_MM * np.sin(beta_grid.ravel()) * np.cos(phi_grid.ravel()),
            ELLIPSOID_A_MM * np.sin(beta_grid.ravel()) * np.sin(phi_grid.ravel()),
            ELLIPSOID_C_MM * np.cos(beta_grid.ravel()),
        ],
        axis=-1,
    )  # (150, 3)

    # 2. 生成 10 个光区中心在椭球表面上的 3D 坐标 (mm)
    zone_thetas = np.array([z[0] for z in ZONE_COORDS_DEG], dtype=np.float64)
    zone_phis = np.array([z[1] for z in ZONE_COORDS_DEG], dtype=np.float64)
    zone_xyz_mm = geocentric_to_ellipsoid_xyz(zone_thetas, zone_phis, ELLIPSOID_A_MM, ELLIPSOID_C_MM)  # (10, 3)

    # 3. 求解椭球表面真实最短测地距离矩阵 (mm)，天然跨第 14 列 -> 第 0 列无缝绕回
    dist_mm = ellipsoid_geodesic_matrix_mm(zone_xyz_mm, led_xyz_mm, ELLIPSOID_A_MM, ELLIPSOID_C_MM)  # (10, 150)

    # 自动找出每个光区距离最近的中心灯珠逻辑编号 center_led（仅作 PC 端模拟器预览标注）
    center_leds = np.argmin(dist_mm, axis=1).astype(np.uint8)

    # 4. 表 1: 归一化表面测地距离 LUT (0=圆心重合, 255=极到极最大经线弧长 L_meridian)
    dist_lut = np.clip(np.rint(dist_mm / l_meridian * 255.0), 0, 255).astype(np.uint8)

    # 5. 表 2: 光区泛白/余光权重 LUT (0=无影响, 255=100% 满权重)
    if WEIGHT_MODE == "radial":
        u = np.clip((dist_mm - SPOT_CORE_MM) / max(1e-6, SPOT_OUTER_MM - SPOT_CORE_MM), 0.0, 1.0)
        weight_float = (0.5 * (1.0 + np.cos(np.pi * u))) ** SPOT_GAMMA
    else:
        half_w = TRANSITION_HALF_WIDTH_MM
        weight_float = np.zeros_like(dist_mm)
        for z in range(NUM_ZONES):
            d_self = dist_mm[z]
            d_other = np.min(np.delete(dist_mm, z, axis=0), axis=0)
            delta = d_self - d_other
            u = np.clip((delta + half_w) / (2.0 * half_w), 0.0, 1.0)
            weight_float[z] = 0.5 * (1.0 + np.cos(np.pi * u))

    weight_lut = np.clip(np.rint(weight_float * 255.0), 0, 255).astype(np.uint8)

    # 供 3D 模拟器使用的归一化坐标（长半轴归一化至 1.0，严格保留橄榄球真实长宽比）
    norm_scale = max(ELLIPSOID_A_MM, ELLIPSOID_C_MM)
    led_xyz_norm = led_xyz_mm / norm_scale
    zone_xyz_norm = zone_xyz_mm / norm_scale
    semi_axes_norm = np.array(
        [ELLIPSOID_A_MM / norm_scale, ELLIPSOID_A_MM / norm_scale, ELLIPSOID_C_MM / norm_scale],
        dtype=np.float64,
    )
    semi_axes_mm = np.array([ELLIPSOID_A_MM, ELLIPSOID_A_MM, ELLIPSOID_C_MM], dtype=np.float64)

    meta = {
        "row_s_mm": row_s,
        "row_theta_geo_deg": row_theta_geo_deg,
        "l_meridian_mm": l_meridian,
        "dist_mm": dist_mm,
        "semi_axes_norm": semi_axes_norm,
        "semi_axes_mm": semi_axes_mm,
    }
    return led_xyz_norm, zone_xyz_norm, dist_lut, weight_lut, center_leds, meta


def format_c_array(name: str, arr: np.ndarray) -> str:
    """将二维 uint8 数组格式化为整齐易读的 C 常量数组声明"""
    rows_str = []
    for z in range(arr.shape[0]):
        vals = ", ".join(f"{v:3d}" for v in arr[z])
        rows_str.append(f"    /* Zone {z} */ {{ {vals} }}")
    return f"const uint8_t {name}[{arr.shape[0]}][{arr.shape[1]}] = {{\n" + ",\n".join(rows_str) + "\n};\n"


def export_files(out_dir: Path) -> None:
    """导出单片机 C/H 查表源码与 PC 模拟器共用的 .npz 量化数据包"""
    try:
        out_dir.mkdir(parents=True, exist_ok=True)
        led_xyz, zone_xyz, dist_lut, weight_lut, center_leds, meta = build_model_and_luts()

        # 导出 C 头文件
        (out_dir / "app_sphere_lut.h").write_text(
            "#ifndef APP_SPHERE_LUT_H\n#define APP_SPHERE_LUT_H\n\n"
            "#include <stdint.h>\n\n"
            f"#define SPHERE_COLS   ({NUM_COLS}U)\n"
            f"#define SPHERE_ROWS   ({NUM_ROWS}U)\n"
            f"#define SPHERE_LEDS   ({NUM_LEDS}U)\n"
            f"#define SPHERE_ZONES  ({NUM_ZONES}U)\n\n"
            "typedef struct {\n"
            "    uint8_t  theta_deg; /* 极角 (0 ~ 180°, 0=球顶, 90=赤道, 180=球底) */\n"
            "    uint16_t phi_deg;   /* 经度 (0 ~ 359°) */\n"
            "} APP_SphereCoord_t;\n\n"
            "extern const APP_SphereCoord_t g_zone_coords_deg[SPHERE_ZONES];\n"
            "extern const uint8_t g_zone_dist_lut[SPHERE_ZONES][SPHERE_LEDS];\n"
            "extern const uint8_t g_zone_weight_lut[SPHERE_ZONES][SPHERE_LEDS];\n\n"
            "#endif /* APP_SPHERE_LUT_H */\n",
            encoding="utf-8",
        )

        # 导出 C 源文件
        coord_entries = ", ".join(
            f"{{ {int(round(th)):3d}U, {int(round(ph)) % 360:3d}U }}"
            for th, ph in ZONE_COORDS_DEG
        )
        c_content = (
            "/* Auto-generated by Tools/gen_sphere_lut.py (Column-major: col * 10 + row) */\n"
            f"/* Prolate Ellipsoid: {SHELL_HEIGHT_MM:.1f}x{SHELL_WIDTH_MM:.1f}mm "
            f"(a={ELLIPSOID_A_MM:.2f}, c={ELLIPSOID_C_MM:.2f}mm), "
            f"pitch_v={LED_PITCH_VERT_MM:.1f}mm, cols={NUM_COLS}(equal), "
            f"L_meridian={meta['l_meridian_mm']:.2f}mm */\n"
            f"/* WEIGHT_MODE={WEIGHT_MODE}, CORE={SPOT_CORE_MM}mm, OUTER={SPOT_OUTER_MM}mm, GAMMA={SPOT_GAMMA} */\n"
            '#include "app_sphere_lut.h"\n\n'
            f"const APP_SphereCoord_t g_zone_coords_deg[{NUM_ZONES}] = {{\n"
            f"    {coord_entries}\n"
            "};\n\n"
            + format_c_array("g_zone_dist_lut", dist_lut)
            + "\n"
            + format_c_array("g_zone_weight_lut", weight_lut)
        )
        (out_dir / "app_sphere_lut.c").write_text(c_content, encoding="utf-8")

        # 导出供 sim_sphere.py 读取的二进制数据（与 MCU 查表逐字节一致）
        np.savez(
            out_dir / "sphere_lut_data.npz",
            led_xyz=led_xyz,
            zone_xyz=zone_xyz,
            dist_lut=dist_lut,
            weight_lut=weight_lut,
            center_leds=center_leds,
            semi_axes_norm=meta["semi_axes_norm"],
            semi_axes_mm=meta["semi_axes_mm"],
            row_theta_geo_deg=meta["row_theta_geo_deg"],
        )

        print(f"生成完成 -> {out_dir.resolve()}")
        print(
            f"椭球尺寸: 高 {SHELL_HEIGHT_MM:.1f} × 宽 {SHELL_WIDTH_MM:.1f} mm "
            f"(半轴 a={ELLIPSOID_A_MM:.2f} mm, c={ELLIPSOID_C_MM:.2f} mm)"
        )
        print(
            f"布点方式: 纵向中心距 {LED_PITCH_VERT_MM:.1f} mm (从赤道对称排 10 行，跨度 {(NUM_ROWS-1)*LED_PITCH_VERT_MM:.1f} mm) | "
            f"横向 15 等分纬线 (每列 24°)"
        )
        print(f"经线总弧长: {meta['l_meridian_mm']:.2f} mm")
        print(
            "10行地心极角(°): "
            + ", ".join(f"R{r}={th:.1f}°" for r, th in enumerate(meta["row_theta_geo_deg"]))
        )
        print(f"权重模式: {WEIGHT_MODE} (core={SPOT_CORE_MM}mm, outer={SPOT_OUTER_MM}mm, gamma={SPOT_GAMMA})")
        print(f"各光区 center_led (col*10+row): {center_leds.tolist()}")
        print(f"Flash 占用: dist({dist_lut.nbytes}B) + weight({weight_lut.nbytes}B) = {dist_lut.nbytes + weight_lut.nbytes} 字节")
    except OSError as exc:
        print(f"[ERROR] 导出查表文件失败: {exc}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    export_files(Path(__file__).resolve().parent / "generated")
