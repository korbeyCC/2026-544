# Tools/sim_sphere.py
import math
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Rectangle
from matplotlib.widgets import Slider, Button
import time

# ==============================================================================
#                     一、全局参数配置区（对齐规格书 V1.0，集中调参）
# ==============================================================================

# ---------- 0. 模拟器默认视图开关 ----------
SIM_DEFAULT_VIEW_MODE = "render"   # 启动视图: "render"(4层合成) / "dist"(距离LUT) / "weight"(权重LUT)
SIM_DEFAULT_SOLID_CORE = 1         # 实体球芯开关: 1 = 默认开启(遮挡背面灯珠), 0 = 透明点云
SIM_DEFAULT_ROW_CAP    = 0         # 行亮度硬上限开关: 0 = 暂时默认关闭, 1 = 默认开启

# ---------- 1. 10 颗样带“窥视窗口”位置标记 (col: 0~14, row: 0~9) ----------
# 顺序对应物理 LED0 ~ LED9；示例为沿第 4 行横贴，跨第 14 列绕回第 0 列
PEEK_STRIP_COORDS = [
    (11, 4), (12, 4), (13, 4), (14, 4), (0, 4),
    (1,  4), (2,  4), (3,  4), (4,  4), (5, 4),
]

# ---------- 2. 系统节拍与压感规则（对齐规格书 3.3 / 需求 4.b） ----------
RENDER_DT_MS          = 20      # 渲染帧间隔 (ms)，20ms = 50Hz
FSR_STEP_DIV          = 5       # 压感逻辑分频 (每 5 帧 = 100ms 跑一次)
PRESS_ACTIVE_TH       = 20.0    # P_TRIG_MIN: 0.02 = 20‰
RIPPLE_DELTA_TH       = 20.0    # DELTA_TRIG: 0.02 = 20‰
UNLOCK_REMAIN_RATIO   = 0.30    # 减少 70% (<= 0.30 * deep) 时解除单向锁并刷新基线
RIPPLE_GUARD_MS       = 200     # 全局保护窗 (ms)
RIPPLE_BOOST_DECAY    = 1.50    # 保护窗内追加时旧涟漪衰减加强 50% (速度不变)
RIPPLE_MAX_SLOTS      = 8       # 最大并发涟漪槽位数

# ---------- 3. 第 1 层：待机白呼吸 & 文档 HSL 压感底色 ----------
STANDBY_PERIOD_MS     = 4000    # 默认白呼吸周期 (ms)
STANDBY_BRI_MIN       = 0.15    # 待机最低亮度 (15%)
STANDBY_BRI_MAX       = 0.55    # 待机最高亮度 (55%)

BASE_FOLLOW_ALPHA_Q8  = 20      # 底色一阶阻尼追随系数 (Q8: 46/256 ≈ 18%/帧)
BASE_BG_SCALE_MIN     = 0.60    # 轻压背景亮度系数 (给白波峰留对比余量)
BASE_BG_SCALE_MAX     = 0.78    # 满压背景亮度系数

AFTERGLOW_BASE_MS     = 2000    # 余光基础时长 (ms)
AFTERGLOW_EXTRA_MS    = 3000    # 余光额外时长 (ms)，t = 2 + 3 * deep (2~5秒)

# ---------- 4. 第 2 层：10 光区局部泛白（需求 4.b.viii） ----------
ZONE_WHITEN_COEFF     = 0.80    # v' = v + (ZONE_WHITE_TARGET - v) * p * 0.8
ZONE_WHITE_TARGET     = 220.0   # 255=严格全白；220 便于强压泛白上继续看清纯白涟漪
ZONE_FOLLOW_ALPHA_Q8  = 64      # 局部泛白一阶阻尼追随系数 (Q8: 64/256 = 25%/帧)

# ---------- 5. 第 3 层：球面涟漪动力学（手感调参区） ----------
RIPPLE_RADIUS_MIN     = 55.0    # 轻压最大扩散距离 (LUT 单位, 0~255)
RIPPLE_RADIUS_MAX     = 255.0   # 满压最大扩散距离 (255 = 球面正对侧 180°)
RIPPLE_SPEED_MIN      = 2.8     # 轻压波速 (LUT 距离 / 20ms)
RIPPLE_SPEED_MAX      = 6.0     # 满压波速 (LUT 距离 / 20ms)
RIPPLE_WIDTH_MIN      = 24.0    # 轻压波峰半宽 (LUT 距离)
RIPPLE_WIDTH_MAX      = 34.0    # 满压波峰半宽 (LUT 距离)
RIPPLE_ENV_MIN        = 0.85    # 轻压波峰初始峰值强度 (0~1)
RIPPLE_ENV_MAX        = 1.00    # 满压波峰初始峰值强度 (0~1)
RIPPLE_FADE_TAIL      = 0.40    # 尾段 S 曲线缓出占比 (消除中途戛然而止)
RIPPLE_LIFE_EPS       = 0.005   # 寿命低于该值回收槽位

# ---------- 6. 第 4 层：行亮度硬上限 & 仿真交互 ----------
ROW_BRI_LIMIT_PCT     = [90, 100, 100, 90, 85, 70, 55, 40, 25, 15]
SIM_DEFAULT_PRESSURE  = 500.0   # 启动默认压力 (‰)
# ==============================================================================


def load_lut_data():
    script_dir = Path(__file__).resolve().parent
    candidates = [
        script_dir / "generated/sphere_lut_data.npz",
        Path("generated/sphere_lut_data.npz"),
        script_dir.parent / "generated/sphere_lut_data.npz",
    ]
    for p in candidates:
        if p.exists():
            return np.load(p)
    raise FileNotFoundError("未找到 sphere_lut_data.npz，请先运行 Tools/gen_sphere_lut.py！")


data = load_lut_data()
LED_XYZ     = data["led_xyz"]       # (150, 3), 列优先: idx = col * 10 + row
ZONE_XYZ    = data["zone_xyz"]      # (10, 3)
DIST_LUT    = data["dist_lut"]      # uint8 (10, 150)
WEIGHT_LUT  = data["weight_lut"]    # uint8 (10, 150)
CENTER_LEDS = data["center_leds"] if "center_leds" in data else np.argmin(DIST_LUT, axis=1)

NUM_COLS, NUM_ROWS = 15, 10
NUM_LEDS  = DIST_LUT.shape[1]
NUM_ZONES = DIST_LUT.shape[0]
ROW_BRI_LIMIT  = np.array(ROW_BRI_LIMIT_PCT, dtype=np.float32) / 100.0
LED_ROW_IDX    = np.arange(NUM_LEDS) % NUM_ROWS
PEEK_LOGIC_IDX = [c * NUM_ROWS + r for c, r in PEEK_STRIP_COORDS]


def lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def pressure_to_base_color(p_permille: float) -> np.ndarray:
    """严格实现《集成电路软件需求v2.txt》4.a 的 pressureColor + hslToRgb"""
    t = float(np.clip(p_permille / 1000.0, 0.0, 1.0))
    rise = min(1.0, t / 0.10)
    u = max(0.0, (t - 0.10) / 0.90)
    hue = 60.0 + 300.0 * u
    s = rise
    l = 1.0 - 0.5 * rise

    c = (1.0 - abs(2.0 * l - 1.0)) * s
    hp = ((hue % 360.0) + 360.0) % 360.0 / 60.0
    x = c * (1.0 - abs((hp % 2.0) - 1.0))
    if hp < 1.0:   r, g, b = c, x, 0.0
    elif hp < 2.0: r, g, b = x, c, 0.0
    elif hp < 3.0: r, g, b = 0.0, c, x
    elif hp < 4.0: r, g, b = 0.0, x, c
    elif hp < 5.0: r, g, b = x, 0.0, c
    else:          r, g, b = c, 0.0, x

    m = l - c / 2.0
    rgb = np.array([r + m, g + m, b + m], dtype=np.float32) * 255.0
    bg_scale = lerp(BASE_BG_SCALE_MIN, BASE_BG_SCALE_MAX, t)
    return rgb * bg_scale


def map_dist_lut_rgb(zone: int) -> np.ndarray:
    """距离表 LUT 可视化：0(圆心)=亮黄白 -> 128(90°)=橙红紫 -> 255(180°对侧)=深黑紫"""
    t = np.clip(DIST_LUT[zone].astype(np.float32) / 255.0, 0.0, 1.0)
    return plt.cm.inferno(1.0 - t)[:, :3].astype(np.float32)


def map_weight_lut_rgb(zone: int) -> np.ndarray:
    """权重表 LUT 可视化：255(腹地)=亮黄绿 -> 过渡带=青蓝 -> 0(区外)=深暗灰"""
    w = WEIGHT_LUT[zone]
    t = np.clip(w.astype(np.float32) / 255.0, 0.0, 1.0)
    rgb = plt.cm.viridis(t)[:, :3].astype(np.float32)
    rgb[w == 0] = np.array([0.07, 0.09, 0.14], dtype=np.float32)
    return rgb


class SphereLightEngine:
    def __init__(self):
        self.tick_ms = 0
        self.frame_idx = 0

        # 视图与开关状态
        self.view_mode = SIM_DEFAULT_VIEW_MODE
        self.solid_core = bool(SIM_DEFAULT_SOLID_CORE)
        self.enable_row_cap = bool(SIM_DEFAULT_ROW_CAP)
        self.selected_zone = 0

        # 第 1 层：全局底色 (Q8 定点)
        self.global_state = "STANDBY"   # "STANDBY" / "ACTIVE" / "RECOVERING"
        self.curr_base_q8 = np.array([90, 90, 90], dtype=np.int32) * 256
        self.global_recovering = False
        self.recover_start_color = np.zeros(3, dtype=np.float32)
        self.recover_elapsed_ms = 0
        self.recover_total_ms = AFTERGLOW_BASE_MS
        self._was_any_active = False
        self._session_deep_max = 0.0

        # 第 2 层：10 路光区独立三状态闭环
        self.zone_pressure = np.zeros(NUM_ZONES, dtype=np.float32)
        self.zone_deep = np.zeros(NUM_ZONES, dtype=np.float32)
        self.zone_state = ["IDLE"] * NUM_ZONES
        self.zone_color = np.zeros((NUM_ZONES, 3), dtype=np.float32)
        self.zone_release_color = np.zeros((NUM_ZONES, 3), dtype=np.float32)
        self.zone_elapsed_ms = np.zeros(NUM_ZONES, dtype=np.int32)
        self.zone_total_ms = np.full(NUM_ZONES, AFTERGLOW_BASE_MS, dtype=np.int32)

        # 第 3 层：8 槽涟漪池
        self.ripples = []
        self.guard_ms = 0
        self.guard_delta = 0.0

        # 外部交互输入（键盘长按 / 鼠标左键按住 / 鼠标右键锁定 / 快点防漏锁存）
        self.key_held = np.zeros(NUM_ZONES, dtype=bool)
        self.mouse_held = np.zeros(NUM_ZONES, dtype=bool)
        self.mouse_locked = np.zeros(NUM_ZONES, dtype=bool)
        self.press_latched = np.zeros(NUM_ZONES, dtype=bool)
        self.slider_pressure = SIM_DEFAULT_PRESSURE

    def _standby_color(self) -> np.ndarray:
        phase = 0.5 * (1.0 - math.cos(2.0 * math.pi * (self.tick_ms % STANDBY_PERIOD_MS) / STANDBY_PERIOD_MS))
        bri = lerp(STANDBY_BRI_MIN, STANDBY_BRI_MAX, phase) * 255.0
        return np.array([bri, bri, bri], dtype=np.float32)

    def _spawn_ripple(self, zone: int, pressure: float, delta: float):
        if self.guard_ms > 0:
            if delta <= self.guard_delta:
                return
            for r in self.ripples:
                r["decay"] *= RIPPLE_BOOST_DECAY

        self.guard_ms = RIPPLE_GUARD_MS
        self.guard_delta = delta

        norm_p = float(np.clip(pressure / 1000.0, 0.0, 1.0))
        max_radius = lerp(RIPPLE_RADIUS_MIN, RIPPLE_RADIUS_MAX, norm_p)
        speed      = lerp(RIPPLE_SPEED_MIN,  RIPPLE_SPEED_MAX,  norm_p)
        width      = lerp(RIPPLE_WIDTH_MIN,  RIPPLE_WIDTH_MAX,  norm_p)
        init_env   = lerp(RIPPLE_ENV_MIN,    RIPPLE_ENV_MAX,    norm_p)

        total_frames = max(1.0, (max_radius + width) / speed)
        new_rip = {
            "origin": zone,
            "radius": 0.0,
            "speed": speed,
            "width": width,
            "init_env": init_env,
            "life": 1.0,
            "decay": 1.0 / total_frames,
        }
        if len(self.ripples) >= RIPPLE_MAX_SLOTS:
            self.ripples.pop(0)
        self.ripples.append(new_rip)

    def _step_fsr_100ms(self):
        # 1. 仅在 100ms 压感节拍统一采样输入，确保与状态机严格同帧同步
        for z in range(NUM_ZONES):
            if self.key_held[z] or self.mouse_held[z] or self.mouse_locked[z] or self.press_latched[z]:
                self.zone_pressure[z] = self.slider_pressure
            else:
                self.zone_pressure[z] = 0.0
        self.press_latched[:] = False

        curr_base = (self.curr_base_q8 / 256.0).astype(np.float32)

        # 2. 更新 10 路光区三状态机
        any_active_now = False
        for z in range(NUM_ZONES):
            p = float(self.zone_pressure[z])
            if p > PRESS_ACTIVE_TH:
                any_active_now = True
                if self.zone_state[z] != "ACTIVE":
                    if self.zone_state[z] == "IDLE":
                        # 从空闲初次按下：从当前底色起步平滑泛白
                        self.zone_color[z] = curr_base.copy()
                    self.zone_state[z] = "ACTIVE"
                    self.zone_deep[z] = p
                    self._spawn_ripple(z, p, p)
                else:
                    if p <= self.zone_deep[z] * UNLOCK_REMAIN_RATIO:
                        self.zone_deep[z] = p
                    elif (p - self.zone_deep[z]) >= RIPPLE_DELTA_TH:
                        delta = p - self.zone_deep[z]
                        self.zone_deep[z] = p
                        self._spawn_ripple(z, p, delta)
                self._session_deep_max = max(self._session_deep_max, self.zone_deep[z])
            else:
                if self.zone_state[z] == "ACTIVE":
                    self.zone_state[z] = "RECOVERING"
                    # 此时 zone_color[z] 仍是完整的泛白色，不会被提前清零
                    self.zone_release_color[z] = self.zone_color[z].copy()
                    self.zone_elapsed_ms[z] = 0
                    self.zone_total_ms[z] = int(
                        AFTERGLOW_BASE_MS + (AFTERGLOW_EXTRA_MS / 1000.0) * self.zone_deep[z]
                    )
                    self.zone_deep[z] = 0.0

        # 3. 更新全局三状态机
        if any_active_now:
            self.global_state = "ACTIVE"
            self.global_recovering = False
        elif self.global_state == "ACTIVE":
            self.global_state = "RECOVERING"
            self.global_recovering = True
            # 此时 curr_base 仍是松手前真实的压感底色，未被待机分支提前拉偏
            self.recover_start_color = curr_base.copy()
            self.recover_elapsed_ms = 0
            self.recover_total_ms = int(
                AFTERGLOW_BASE_MS + (AFTERGLOW_EXTRA_MS / 1000.0) * self._session_deep_max
            )
            self._session_deep_max = 0.0

    def step_20ms(self) -> np.ndarray:
        self.tick_ms += RENDER_DT_MS
        self.frame_idx += 1
        if self.guard_ms > 0:
            self.guard_ms = max(0, self.guard_ms - RENDER_DT_MS)

        # 每 5 帧 (100ms) 跑一次压感采样 + 状态机推进
        if self.frame_idx % FSR_STEP_DIV == 0:
            self._step_fsr_100ms()

        # ---------- 第 1 层：全局底色（严格按 global_state 执行） ----------
        standby_rgb = self._standby_color()
        if self.global_state == "ACTIVE":
            max_p = float(np.max(self.zone_pressure))
            target_q8 = (pressure_to_base_color(max_p) * 256.0).astype(np.int32)
            self.curr_base_q8 += ((target_q8 - self.curr_base_q8) * BASE_FOLLOW_ALPHA_Q8) >> 8
            curr_base = (self.curr_base_q8 / 256.0).astype(np.float32)
        elif self.global_state == "RECOVERING":
            self.recover_elapsed_ms += RENDER_DT_MS
            prog = min(1.0, self.recover_elapsed_ms / max(1, self.recover_total_ms))
            curr_base = self.recover_start_color * (1.0 - prog) + standby_rgb * prog
            self.curr_base_q8 = (curr_base * 256.0).astype(np.int32)
            if prog >= 1.0:
                self.global_state = "STANDBY"
                self.global_recovering = False
        else:
            target_q8 = (standby_rgb * 256.0).astype(np.int32)
            self.curr_base_q8 += ((target_q8 - self.curr_base_q8) * BASE_FOLLOW_ALPHA_Q8) >> 8
            curr_base = (self.curr_base_q8 / 256.0).astype(np.float32)

        canvas = np.tile(curr_base, (NUM_LEDS, 1))

        # ---------- 第 2 层：10 光区局部泛白与独立余光 ----------
        zone_alpha = ZONE_FOLLOW_ALPHA_Q8 / 256.0
        for z in range(NUM_ZONES):
            if self.zone_state[z] == "IDLE":
                continue
            if self.zone_state[z] == "ACTIVE":
                p_norm = float(np.clip(self.zone_pressure[z] / 1000.0, 0.0, 1.0))
                target_z = curr_base + (ZONE_WHITE_TARGET - curr_base) * (p_norm * ZONE_WHITEN_COEFF)
                self.zone_color[z] += (target_z - self.zone_color[z]) * zone_alpha
            elif self.zone_state[z] == "RECOVERING":
                self.zone_elapsed_ms[z] += RENDER_DT_MS
                prog = min(1.0, self.zone_elapsed_ms[z] / max(1, self.zone_total_ms[z]))
                self.zone_color[z] = self.zone_release_color[z] * (1.0 - prog) + curr_base * prog
                if prog >= 1.0:
                    self.zone_state[z] = "IDLE"
                    continue

            w = (WEIGHT_LUT[z].astype(np.float32) / 255.0)[:, None]
            canvas = canvas * (1.0 - w) + self.zone_color[z][None, :] * w

        # ---------- 第 3 层：8 路球面涟漪波 ----------
        w_rip_sum = np.zeros(NUM_LEDS, dtype=np.float32)
        alive = []
        for r in self.ripples:
            r["radius"] += r["speed"]
            r["life"] -= r["decay"]
            if r["life"] > RIPPLE_LIFE_EPS:
                fade = min(1.0, r["life"] / max(0.01, RIPPLE_FADE_TAIL))
                smooth_fade = fade * fade * (3.0 - 2.0 * fade)
                cur_env = r["init_env"] * smooth_fade

                d = DIST_LUT[r["origin"]].astype(np.float32)
                diff = np.abs(d - r["radius"])
                mask = diff < r["width"]
                if np.any(mask):
                    u = diff[mask] / r["width"]
                    w_rip_sum[mask] += (1.0 - u * u) * cur_env
                alive.append(r)
        self.ripples = alive
        w_rip_sum = np.clip(w_rip_sum, 0.0, 1.0)[:, None]
        canvas = canvas + (255.0 - canvas) * w_rip_sum

        # ---------- 第 4 层：行亮度硬上限兜底 ----------
        if self.enable_row_cap:
            canvas *= ROW_BRI_LIMIT[LED_ROW_IDX][:, None]

        return np.clip(canvas / 255.0, 0.0, 1.0)


def main():
    engine = SphereLightEngine()
    plt.style.use("dark_background")
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "Noto Sans CJK SC"]
    plt.rcParams["axes.unicode_minus"] = False

    fig = plt.figure(figsize=(13.4, 8.2))
    fig.canvas.manager.set_window_title("2026-544 球面压感引擎仿真（4层渲染 / 双LUT预览 / 实体球芯）")

    # computed_zorder=False 确保实体球芯永远画在前半球灯珠底层，绝不误盖前景点
    ax3d = fig.add_subplot(121, projection="3d", computed_zorder=False)
    ax2d = fig.add_subplot(122)
    plt.subplots_adjust(bottom=0.31, top=0.84, left=0.03, right=0.97, wspace=0.14)

    # ---------- 3D 球面 + 可选实体球芯 ----------
    u_sph = np.linspace(0.0, 2.0 * np.pi, 36)
    v_sph = np.linspace(0.0, np.pi, 24)
    core_r = 0.94
    sx = core_r * np.outer(np.cos(u_sph), np.sin(v_sph))
    sy = core_r * np.outer(np.sin(u_sph), np.sin(v_sph))
    sz = core_r * np.outer(np.ones_like(u_sph), np.cos(v_sph))
    core_surf = ax3d.plot_surface(
        sx, sy, sz,
        color="#0f172a", alpha=0.98, shade=True,
        linewidth=0, antialiased=True, zorder=1
    )
    core_surf.set_visible(engine.solid_core)

    ax3d.set_title("3D 球面视角（拖拽旋转 / 左键按住或右键锁定 Z0~Z9）", fontsize=10, pad=8)
    sc3d = ax3d.scatter(
        LED_XYZ[:, 0], LED_XYZ[:, 1], LED_XYZ[:, 2],
        s=90, c=np.zeros((NUM_LEDS, 3)), depthshade=False, zorder=5
    )
    sc_peek = ax3d.scatter(
        LED_XYZ[PEEK_LOGIC_IDX, 0], LED_XYZ[PEEK_LOGIC_IDX, 1], LED_XYZ[PEEK_LOGIC_IDX, 2],
        s=155, facecolors="none", edgecolors="#facc15", linewidths=1.6, depthshade=False, zorder=6
    )

    zone_texts = []
    for z in range(NUM_ZONES):
        zx, zy, zz = ZONE_XYZ[z] * 1.15
        txt = ax3d.text(
            zx, zy, zz, f"Z{z}",
            color="#38bdf8", fontsize=9, fontweight="bold",
            ha="center", va="center", zorder=10
        )
        zone_texts.append(txt)

    ax3d.set_xlim(-1.15, 1.15)
    ax3d.set_ylim(-1.15, 1.15)
    ax3d.set_zlim(-1.15, 1.15)
    ax3d.set_box_aspect([1, 1, 1])
    ax3d.set_axis_off()

    # ---------- 2D 逻辑展开图 ----------
    ax2d_title = ax2d.set_title("2D 展开图（列优先 idx=col*10+row，黄框 = 窥视灯带 0~9）", fontsize=10, pad=8)
    im2d = ax2d.imshow(np.zeros((NUM_ROWS, NUM_COLS, 3)), interpolation="nearest", aspect="auto")
    ax2d.set_xticks(np.arange(NUM_COLS))
    ax2d.set_yticks(np.arange(NUM_ROWS))
    ax2d.set_xticks(np.arange(-0.5, NUM_COLS, 1), minor=True)
    ax2d.set_yticks(np.arange(-0.5, NUM_ROWS, 1), minor=True)
    ax2d.grid(which="minor", color="#0f172a", linestyle="-", linewidth=1.2)
    ax2d.tick_params(which="minor", bottom=False, left=False)
    ax2d.set_xlabel("列 Col (0~14)")
    ax2d.set_ylabel("行 Row (0顶 ~ 9底)")

    for i, (c, r) in enumerate(PEEK_STRIP_COORDS):
        ax2d.add_patch(Rectangle((c - 0.48, r - 0.48), 0.96, 0.96, fill=False, edgecolor="#facc15", linewidth=1.6))
        ax2d.text(c, r, str(i), color="#facc15", fontsize=8, fontweight="bold", ha="center", va="center")

    # LUT 预览时在 2D 图上用青框标出当前光区 center_led
    center_rect = Rectangle((-10, -10), 0.96, 0.96, fill=False, edgecolor="#38bdf8", linewidth=2.2, linestyle="--")
    center_rect.set_visible(False)
    ax2d.add_patch(center_rect)

    # ---------- 中部 10 灯窥视条 ----------
    ax_peek = fig.add_axes([0.04, 0.175, 0.92, 0.055])
    ax_peek.set_title("手头 10 颗测试灯带实时“窥视”画面（对应黄框标出的 10 个位置）", fontsize=9.5, pad=4, color="#fde047")
    im_peek = ax_peek.imshow(np.zeros((1, len(PEEK_LOGIC_IDX), 3)), interpolation="nearest", aspect="auto")
    ax_peek.set_yticks([])
    ax_peek.set_xticks(np.arange(len(PEEK_LOGIC_IDX)))
    ax_peek.set_xticklabels([f"P{i}\n({c},{r})" for i, (c, r) in enumerate(PEEK_STRIP_COORDS)], fontsize=8)
    ax_peek.set_xticks(np.arange(-0.5, len(PEEK_LOGIC_IDX), 1), minor=True)
    ax_peek.grid(which="minor", color="#0f172a", linestyle="-", linewidth=2.0)
    ax_peek.tick_params(which="minor", bottom=False)

    status_txt = fig.text(0.03, 0.962, "", color="#e2e8f0", fontsize=10)

    # ---------- 顶部控制栏：3 种视图模式 + 实体球芯开关 + 行亮度上限开关 ----------
    mode_specs = [
        ("render", "4 层合成渲染",    [0.030, 0.900, 0.145, 0.044]),
        ("dist",   "距离表 LUT 预览", [0.185, 0.900, 0.155, 0.044]),
        ("weight", "权重表 LUT 预览", [0.350, 0.900, 0.155, 0.044]),
    ]
    mode_btns = {}

    def refresh_top_bar():
        for key, b in mode_btns.items():
            active = (engine.view_mode == key)
            col = "#2563eb" if active else "#1e293b"
            hcol = "#3b82f6" if active else "#334155"
            b.color, b.hovercolor = col, hcol
            b.ax.set_facecolor(col)

        btn_core.label.set_text(f"实体球芯: {'开' if engine.solid_core else '关'}")
        ccol = "#0f766e" if engine.solid_core else "#475569"
        chcol = "#115e59" if engine.solid_core else "#64748b"
        btn_core.color, btn_core.hovercolor = ccol, chcol
        btn_core.ax.set_facecolor(ccol)

        btn_cap.label.set_text(f"行亮度上限(90%~15%): {'开' if engine.enable_row_cap else '关'}")
        rcol = "#0f766e" if engine.enable_row_cap else "#475569"
        rhcol = "#115e59" if engine.enable_row_cap else "#64748b"
        btn_cap.color, btn_cap.hovercolor = rcol, rhcol
        btn_cap.ax.set_facecolor(rcol)

        if engine.view_mode == "render":
            ax2d_title.set_text("2D 展开图（列优先 idx=col*10+row，黄框 = 窥视灯带 0~9）")
            center_rect.set_visible(False)
        elif engine.view_mode == "dist":
            c_idx = int(CENTER_LEDS[engine.selected_zone])
            ax2d_title.set_text(f"距离表 LUT 预览：Z{engine.selected_zone} (亮黄=0近 -> 暗紫=255正对侧，青虚框=center_led {c_idx})")
            center_rect.set_xy((c_idx // NUM_ROWS - 0.48, c_idx % NUM_ROWS - 0.48))
            center_rect.set_visible(True)
        else:
            c_idx = int(CENTER_LEDS[engine.selected_zone])
            ax2d_title.set_text(f"权重表 LUT 预览：Z{engine.selected_zone} (亮黄绿=255腹地 -> 青蓝过渡 -> 暗灰=0区外)")
            center_rect.set_xy((c_idx // NUM_ROWS - 0.48, c_idx % NUM_ROWS - 0.48))
            center_rect.set_visible(True)
        fig.canvas.draw_idle()

    for key, label, rect in mode_specs:
        b = Button(fig.add_axes(rect), label, color="#1e293b", hovercolor="#334155")
        def _set_mode(_, k=key):
            engine.view_mode = k
            refresh_top_bar()
        b.on_clicked(_set_mode)
        mode_btns[key] = b

    btn_core = Button(fig.add_axes([0.555, 0.900, 0.145, 0.044]), "", color="#0f766e", hovercolor="#115e59")
    def toggle_solid_core(_):
        engine.solid_core = not engine.solid_core
        core_surf.set_visible(engine.solid_core)
        refresh_top_bar()
    btn_core.on_clicked(toggle_solid_core)

    btn_cap = Button(fig.add_axes([0.715, 0.900, 0.255, 0.044]), "", color="#475569", hovercolor="#64748b")
    def toggle_row_cap(_):
        engine.enable_row_cap = not engine.enable_row_cap
        refresh_top_bar()
    btn_cap.on_clicked(toggle_row_cap)

    # ---------- 底部滑块 & 10 个光区按钮 ----------
    ax_slider = fig.add_axes([0.11, 0.095, 0.84, 0.032])
    sl_p = Slider(ax_slider, "按压力度(‰)", 20, 1000, valinit=SIM_DEFAULT_PRESSURE, valstep=10, color="#38bdf8")
    sl_p.on_changed(lambda v: setattr(engine, "slider_pressure", float(v)))

    btns = []
    ax_to_zone = {}
    for z in range(NUM_ZONES):
        ax_b = fig.add_axes([0.04 + z * 0.092, 0.02, 0.082, 0.048])
        b = Button(ax_b, f"按 Z{z}", color="#1e293b", hovercolor="#334155")
        btns.append(b)
        ax_to_zone[ax_b] = z

    def refresh_btn_style():
        for z, b in enumerate(btns):
            if engine.view_mode != "render" and z == engine.selected_zone:
                col, hcol = "#2563eb", "#3b82f6"      # LUT 预览当前选中光区：亮蓝
            elif engine.mouse_held[z] or engine.key_held[z]:
                col, hcol = "#0284c7", "#0284c7"      # 左键/键盘按住中：青蓝
            elif engine.mouse_locked[z]:
                col, hcol = "#b45309", "#d97706"      # 右键锁定按住：琥珀橙
            else:
                col, hcol = "#1e293b", "#334155"      # 空闲
            b.color, b.hovercolor = col, hcol
            b.ax.set_facecolor(col)
        fig.canvas.draw_idle()

    def on_mouse_press(e):
        if e.inaxes not in ax_to_zone:
            return
        z = ax_to_zone[e.inaxes]
        engine.selected_zone = z
        if engine.view_mode != "render":
            refresh_top_bar()
            refresh_btn_style()
            return
        if e.button == 1:
            engine.mouse_held[z] = True
            engine.press_latched[z] = True
            refresh_btn_style()
        elif e.button == 3:
            engine.mouse_locked[z] = not engine.mouse_locked[z]
            if engine.mouse_locked[z]:
                engine.press_latched[z] = True
            refresh_btn_style()

    def on_mouse_release(e):
        if e.button == 1 and np.any(engine.mouse_held):
            engine.mouse_held[:] = False
            refresh_btn_style()

    def on_key_press(e):
        if e.key in "0123456789":
            z = int(e.key)
            engine.selected_zone = z
            if engine.view_mode != "render":
                refresh_top_bar()
                refresh_btn_style()
                return
            engine.key_held[z] = True
            engine.press_latched[z] = True
            refresh_btn_style()

    def on_key_release(e):
        if e.key in "0123456789":
            engine.key_held[int(e.key)] = False
            refresh_btn_style()

    fig.canvas.mpl_connect("button_press_event", on_mouse_press)
    fig.canvas.mpl_connect("button_release_event", on_mouse_release)
    fig.canvas.mpl_connect("key_press_event", on_key_press)
    fig.canvas.mpl_connect("key_release_event", on_key_release)

    refresh_top_bar()
    refresh_btn_style()

    # ---------- 真实时钟追帧循环（严格 1:1 现实时间，不因绘图掉帧变慢） ----------
    last_t = time.perf_counter()
    acc_ms = float(RENDER_DT_MS)
    peek_edge_base = np.array([250 / 255.0, 204 / 255.0, 21 / 255.0, 1.0], dtype=np.float32)

    def update(_):
        nonlocal last_t, acc_ms
        now = time.perf_counter()
        dt_ms = min(200.0, (now - last_t) * 1000.0)
        last_t = now
        acc_ms += dt_ms

        rgb_render = None
        while acc_ms >= RENDER_DT_MS:
            rgb_render = engine.step_20ms()
            acc_ms -= RENDER_DT_MS

        if rgb_render is None:
            return sc3d, sc_peek, im2d, im_peek, status_txt

        # 根据当前视图模式决定显示画面（LUT 预览始终显示原始查表值）
        if engine.view_mode == "render":
            rgb = rgb_render
        elif engine.view_mode == "dist":
            rgb = map_dist_lut_rgb(engine.selected_zone)
        else:
            rgb = map_weight_lut_rgb(engine.selected_zone)

        # 实体球芯开启时，按当前 3D 旋转视角动态隐藏被球芯挡住的背面灯珠与标签
        rgba = np.ones((NUM_LEDS, 4), dtype=np.float32)
        rgba[:, :3] = rgb
        if engine.solid_core:
            elev_r = math.radians(ax3d.elev)
            azim_r = math.radians(ax3d.azim)
            cam_vec = np.array([
                math.cos(elev_r) * math.cos(azim_r),
                math.cos(elev_r) * math.sin(azim_r),
                math.sin(elev_r),
            ], dtype=np.float32)

            led_vis = (LED_XYZ @ cam_vec) >= -0.22
            rgba[~led_vis, 3] = 0.0
            sc3d.set_color(rgba)
            sc3d.set_sizes(np.where(led_vis, 95.0, 0.0))

            peek_vis = led_vis[PEEK_LOGIC_IDX]
            peek_ec = np.tile(peek_edge_base, (len(PEEK_LOGIC_IDX), 1))
            peek_ec[~peek_vis, 3] = 0.0
            sc_peek.set_edgecolors(peek_ec)
            sc_peek.set_sizes(np.where(peek_vis, 160.0, 0.0))

            zone_vis = (ZONE_XYZ @ cam_vec) >= -0.05
            for z, txt in enumerate(zone_texts):
                txt.set_visible(bool(zone_vis[z]))
                txt.set_color("#fde047" if (engine.view_mode != "render" and z == engine.selected_zone) else "#38bdf8")
        else:
            sc3d.set_color(rgba)
            sc3d.set_sizes(np.full(NUM_LEDS, 85.0))
            sc_peek.set_edgecolors(np.tile(peek_edge_base, (len(PEEK_LOGIC_IDX), 1)))
            sc_peek.set_sizes(np.full(len(PEEK_LOGIC_IDX), 155.0))
            for z, txt in enumerate(zone_texts):
                txt.set_visible(True)
                txt.set_color("#fde047" if (engine.view_mode != "render" and z == engine.selected_zone) else "#38bdf8")

        im2d.set_data(rgb.reshape(NUM_COLS, NUM_ROWS, 3).transpose(1, 0, 2))
        im_peek.set_data(rgb[PEEK_LOGIC_IDX][None, :, :])

        fps = 1000.0 / max(1.0, dt_ms)
        if engine.view_mode == "render":
            status_txt.set_text(
                f"模式: 4层合成   |   活跃涟漪: {len(engine.ripples)}/{RIPPLE_MAX_SLOTS}   |   "
                f"保护窗剩余: {engine.guard_ms:3d}ms   |   余光恢复: {'是' if engine.global_recovering else '否'}   |   "
                f"刷新: {fps:2.0f}fps"
            )
        else:
            z = engine.selected_zone
            c_idx = int(CENTER_LEDS[z])
            mode_name = "距离表 LUT" if engine.view_mode == "dist" else "权重表 LUT"
            status_txt.set_text(
                f"模式: {mode_name}   |   当前光区: Z{z} (center_led={c_idx}, col={c_idx // NUM_ROWS}, row={c_idx % NUM_ROWS})   |   "
                f"点击下方 Z0~Z9 或按数字键 0~9 切换检查其他光区   |   刷新: {fps:2.0f}fps"
            )
        return sc3d, sc_peek, im2d, im_peek, status_txt

    anim = FuncAnimation(fig, update, interval=RENDER_DT_MS, blit=False, cache_frame_data=False)
    plt.show()


if __name__ == "__main__":
    main()