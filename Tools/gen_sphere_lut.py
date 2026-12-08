# Tools/gen_sphere_lut.py
"""
2026-544 球面灯阵几何建模与 Flash 查表 (LUT) 离线生成脚本

[DESIGN / 架构溯源]
1. 零三角函数开销：灯珠与 10 个压感片在球壳上的物理位置固定不动，
   因此由本脚本在 PC 端离线建好 3D 球面模型，导出纯 const uint8_t 数组烧录进
   APM32F103C8T6 Flash（合计仅 3KB），单片机运行时纯查表，零 sin/cos/acos 开销。
2. 列优先逻辑编号：严格遵循规格书 2.1 节，logic_idx = col * 10 + row
   (col = 0..14 沿经度均分 360° 无缝绕回；row = 0..9 沿极角 15°~165° 分布，两极留空防重合)。
3. 硬件解耦：后续换灯珠数量、修改外壳椭圆度、按实物弧长校准行极角、或重贴压感片时，
   只需修改下方“物理几何参数区”并重跑本脚本替换 app_sphere_lut.c/.h，
   核心渲染引擎 (app_light_engine.c) 一行代码无需改动。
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

# 行极角分布（0° = 正北极顶点，90° = 赤道，180° = 正南极底部）
# 实测 H 型灯带贴球后，可用软尺量各行到顶点的表面弧长 s_r 与赤道周长 C，
# 按 theta_r = (s_r / C) * 360° 替换为实测 10 个角度数组。
ROW_THETAS_DEG = np.linspace(15.0, 165.0, NUM_ROWS)

# 10 个光区中心坐标: (极角 theta_deg [0~180], 经度 phi_deg [0~360))
# 当前按《集成电路软件需求v2.txt》“西瓜正交2刀4瓣 + 横切分3层 + 底部合并”排布（上4 + 中4 + 下2）
# 顺序必须与单片机 ZoneConfig[0..9] 的光区编号保持一致。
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
#                     二、泛白权重表模式与参数区
# ==============================================================================
# [DESIGN / PITFALL] 为什么默认推荐 "radial" 而不是 "voronoi"？
# - "voronoi"（切地盘）在球顶无邻居遮挡处会向北极拉长，且大圆中垂线在赤道交界处弯曲，
#   会导致 2D 展开图出现“斜角紫耳朵”与平顶方块感，不像手指按压皮肤的圆润泛白压痕。
# - "radial"（圆形径向光斑）严格按球面测地距离从圆心向四周余弦衰减，3D 球面上呈对称正圆。
WEIGHT_MODE = "radial"  # "radial" (推荐) / "voronoi" (传统切西瓜分区)

# radial 模式参数：
SPOT_CORE_DEG  = 8.0    # 中心满亮核心半径（0° = 纯点渐变最柔和；8°~12° = 模拟指腹面积）
SPOT_OUTER_DEG = 52.0   # 泛白衰减归零的外缘半径（42° 偏精致，52°~58° 偏饱满大面积）
SPOT_GAMMA     = 1.2    # 衰减曲线软硬（1.0 = 标准余弦；>1 更聚焦中心；<1 更饱满柔和）

# voronoi 模式参数（仅 WEIGHT_MODE == "voronoi" 时生效）：
TRANSITION_HALF_WIDTH_DEG = 18.0


def grid_to_deg(col: float, row: float) -> tuple[float, float]:
    """辅助换算：直接根据实物压感所在 (列号, 行号) 换算为 (极角°, 经度°)，支持小数"""
    theta = 15.0 + row * (150.0 / max(1, NUM_ROWS - 1))
    phi = (col % NUM_COLS) * (360.0 / NUM_COLS)
    return (theta, phi)


def sph_to_xyz(theta_deg: np.ndarray, phi_deg: np.ndarray) -> np.ndarray:
    """球面坐标 (极角°, 经度°) 转单位球 3D 笛卡尔坐标 (x, y, z)"""
    t = np.deg2rad(theta_deg)
    p = np.deg2rad(phi_deg)
    return np.stack([np.sin(t) * np.cos(p), np.sin(t) * np.sin(p), np.cos(t)], axis=-1)


def build_model_and_luts():
    """构建 150 灯珠与 10 光区的 3D 球面模型，并离线计算两张 uint8 查表"""
    # 1. 列优先生成 150 颗灯珠坐标：indexing="ij" 对 (col, row) 展平即 idx = col * 10 + row
    col_phis = np.arange(NUM_COLS) * (360.0 / NUM_COLS)
    phi_grid, theta_grid = np.meshgrid(col_phis, ROW_THETAS_DEG, indexing="ij")
    led_xyz = sph_to_xyz(theta_grid.ravel(), phi_grid.ravel())  # (150, 3)

    # 2. 生成 10 个光区中心单位向量
    zone_thetas = np.array([z[0] for z in ZONE_COORDS_DEG], dtype=np.float64)
    zone_phis = np.array([z[1] for z in ZONE_COORDS_DEG], dtype=np.float64)
    zone_xyz = sph_to_xyz(zone_thetas, zone_phis)  # (10, 3)

    # 3. 向量点积求球面测地夹角矩阵 [0, pi]（天然跨第 14 列 -> 第 0 列无缝绕回）
    dots = np.clip(zone_xyz @ led_xyz.T, -1.0, 1.0)
    angles_rad = np.arccos(dots)  # (10, 150)

    # 自动找出每个光区距离最近的中心灯珠逻辑编号 center_led（仅作 PC 端模拟器预览标注）
    center_leds = np.argmin(angles_rad, axis=1).astype(np.uint8)

    # 4. 表 1: 归一化球面测地距离 LUT (0=圆心重合, 128=90°, 255=180°正对侧)
    dist_lut = np.clip(np.rint(angles_rad / np.pi * 255.0), 0, 255).astype(np.uint8)

    # 5. 表 2: 光区泛白/余光权重 LUT (0=无影响, 255=100% 满权重)
    if WEIGHT_MODE == "radial":
        core_rad = np.deg2rad(SPOT_CORE_DEG)
        outer_rad = np.deg2rad(SPOT_OUTER_DEG)
        u = np.clip((angles_rad - core_rad) / max(1e-6, outer_rad - core_rad), 0.0, 1.0)
        weight_float = (0.5 * (1.0 + np.cos(np.pi * u))) ** SPOT_GAMMA
    else:
        half_w = np.deg2rad(TRANSITION_HALF_WIDTH_DEG)
        weight_float = np.zeros_like(angles_rad)
        for z in range(NUM_ZONES):
            d_self = angles_rad[z]
            d_other = np.min(np.delete(angles_rad, z, axis=0), axis=0)
            delta = d_self - d_other
            u = np.clip((delta + half_w) / (2.0 * half_w), 0.0, 1.0)
            weight_float[z] = 0.5 * (1.0 + np.cos(np.pi * u))

    weight_lut = np.clip(np.rint(weight_float * 255.0), 0, 255).astype(np.uint8)

    return led_xyz, zone_xyz, dist_lut, weight_lut, center_leds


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
        led_xyz, zone_xyz, dist_lut, weight_lut, center_leds = build_model_and_luts()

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
            f"/* WEIGHT_MODE={WEIGHT_MODE}, CORE={SPOT_CORE_DEG}deg, OUTER={SPOT_OUTER_DEG}deg, GAMMA={SPOT_GAMMA} */\n"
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
        )

        print(f"生成完成 -> {out_dir.resolve()}")
        print(f"权重模式: {WEIGHT_MODE} (core={SPOT_CORE_DEG}°, outer={SPOT_OUTER_DEG}°, gamma={SPOT_GAMMA})")
        print(f"各光区 center_led (col*10+row): {center_leds.tolist()}")
        print(f"Flash 占用: dist({dist_lut.nbytes}B) + weight({weight_lut.nbytes}B) = {dist_lut.nbytes + weight_lut.nbytes} 字节")
    except OSError as exc:
        print(f"[ERROR] 导出查表文件失败: {exc}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    export_files(Path(__file__).resolve().parent / "generated")