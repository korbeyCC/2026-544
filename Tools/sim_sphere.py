# Tools/sim_sphere.py
import math
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import Slider, Button


# ==============================================================================
#                     一、全局参数配置区（类似 C 头文件宏，集中调参）
# ==============================================================================

# ---------- 1. 系统节拍与压感触发 ----------
RENDER_DT_MS          = 20      # 渲染帧间隔 (ms)，20ms = 50Hz
FSR_STEP_DIV          = 5       # 压感逻辑分频 (每 5 帧 = 100ms 跑一次)
PRESS_ACTIVE_TH       = 50.0    # 判定为“按下”的最低压力阈值 (‰)
RIPPLE_DELTA_TH       = 120.0   # 触发新涟漪所需的单次压力增量 (‰)
UNLOCK_RETREAT_RATIO  = 0.70    # 单路回退到峰值 70% 以下时重新解锁触发
RIPPLE_GUARD_MS       = 200     # 全局涟漪保护窗时长 (ms)
RIPPLE_BOOST_DECAY    = 1.50    # 保护窗内更强追加时，旧涟漪衰减加快倍率 (3/2)
RIPPLE_MAX_SLOTS      = 8       # 最大并发涟漪槽位数

# ---------- 2. 第 1 层：待机呼吸 & 全局压感底色 ----------
STANDBY_PERIOD_MS     = 4000    # 待机呼吸完整周期 (ms)
STANDBY_BRI_MIN       = 0.15    # 待机呼吸最低亮度 (0~1)
STANDBY_BRI_MAX       = 0.55    # 待机呼吸最高亮度 (0~1)
STANDBY_WHITE_TINT    = (1.00, 0.98, 0.94)  # 待机白光微暖色温系数 (R, G, B)

BASE_FOLLOW_ALPHA_Q8  = 46      # 底色一阶阻尼追随系数 (Q8: 46/256 ≈ 18%/帧)
HUE_START_DEG         = 195.0   # 轻压起始色相 (°): 195° = 冰蓝
HUE_SPAN_DEG          = 150.0   # 随压力扫过的色相跨度 (°): 195°->345° 玫红
BASE_SAT_MIN          = 0.25    # 轻压饱和度
BASE_SAT_MAX          = 0.90    # 满压饱和度
BASE_VAL_MIN          = 0.45    # 轻压底色亮度 (给白波峰留对比余量)
BASE_VAL_MAX          = 0.75    # 满压底色亮度

AFTERGLOW_BASE_MS     = 2000    # 余光基础恢复时间 (ms)
AFTERGLOW_EXTRA_MS    = 3000    # 满压额外增加的余光时间 (ms)，总计 2~5 秒

# ---------- 3. 第 2 层：10 光区局部泛白 ----------
ZONE_WHITE_CAP_VAL    = 191.0   # 局部泛白上限 (191/255 ≈ 75% 亮度)
ZONE_WHITEN_MIN       = 0.35    # 轻压时局部泛白混合比例
ZONE_WHITEN_MAX       = 0.90    # 满压时局部泛白混合比例

# ---------- 4. 第 3 层：球面涟漪动力学（重点手感调参区） ----------
RIPPLE_RADIUS_MIN     = 55.0    # 轻压最大扩散距离 (LUT 单位, 0~255)
RIPPLE_RADIUS_MAX     = 255.0   # 满压最大扩散距离 (255 = 球面正对侧 180°)

RIPPLE_SPEED_MIN      = 2.8     # 轻压波速 (LUT 距离 / 20ms 帧) —— 调小更柔和
RIPPLE_SPEED_MAX      = 6.0     # 满压波速 (LUT 距离 / 20ms 帧) —— 调大更有冲击感

RIPPLE_WIDTH_MIN      = 24.0    # 轻压波峰半宽 (LUT 距离)
RIPPLE_WIDTH_MAX      = 34.0    # 满压波峰半宽 (LUT 距离)

RIPPLE_ENV_MIN        = 0.85    # 轻压波峰初始峰值强度 (0~1)
RIPPLE_ENV_MAX        = 1.00    # 满压波峰初始峰值强度 (0~1)

RIPPLE_FADE_TAIL      = 0.40    # 尾段 S 曲线缓出占比 (最后 40% 寿命柔和淡灭)
RIPPLE_LIFE_EPS       = 0.005   # 寿命低于该值时回收槽位

# ---------- 5. 第 4 层：行亮度上限 & 仿真器交互默认值 ----------
ROW_BRI_LIMIT_PCT     = [90, 100, 100, 90, 85, 70, 55, 40, 25, 15]
SIM_DEFAULT_PRESSURE  = 650.0   # 启动时滑块默认压力 (‰)
SIM_CLICK_PULSE_MS    = 360     # 点击“按 Zx”按钮模拟按住的持续时间 (ms)
# ==============================================================================


def load_lut_data():
    """自动兼容在根目录或 Tools 目录运行"""
    script_dir = Path(__file__).resolve().parent
    candidates = [
        Path("generated/sphere_lut_data.npz"),
        script_dir / "generated/sphere_lut_data.npz",
        script_dir.parent / "generated/sphere_lut_data.npz",
    ]
    for p in candidates:
        if p.exists():
            return np.load(p)
    raise FileNotFoundError("未找到 generated/sphere_lut_data.npz，请先运行 gen_sphere_lut.py！")


data = load_lut_data()
LED_XYZ    = data["led_xyz"]       # (150, 3)
ZONE_XYZ   = data["zone_xyz"]      # (10, 3)
DIST_LUT   = data["dist_lut"]      # uint8 (10, 150)
WEIGHT_LUT = data["weight_lut"]    # uint8 (10, 150)

NUM_COLS, NUM_ROWS = 15, 10
NUM_LEDS  = DIST_LUT.shape[1]
NUM_ZONES = DIST_LUT.shape[0]
ROW_BRI_LIMIT = np.array(ROW_BRI_LIMIT_PCT, dtype=np.float32) / 100.0
LED_ROW_IDX   = np.repeat(np.arange(NUM_ROWS), NUM_COLS)


def lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def pressure_to_base_color(p_permille: float) -> np.ndarray:
    t = float(np.clip(p_permille / 1000.0, 0.0, 1.0))
    hue = (HUE_START_DEG + t * HUE_SPAN_DEG) % 360.0
    sat = lerp(BASE_SAT_MIN, BASE_SAT_MAX, t)
    val = lerp(BASE_VAL_MIN, BASE_VAL_MAX, t)
    c = val * sat
    x = c * (1.0 - abs((hue / 60.0) % 2.0 - 1.0))
    m = val - c
    if hue < 60:    rgb = (c, x, 0)
    elif hue < 120: rgb = (x, c, 0)
    elif hue < 180: rgb = (0, c, x)
    elif hue < 240: rgb = (0, x, c)
    elif hue < 300: rgb = (x, 0, c)
    else:           rgb = (c, 0, x)
    return np.array([rgb[0] + m, rgb[1] + m, rgb[2] + m], dtype=np.float32) * 255.0


class SphereLightEngine:
    """50Hz 四层画布合成 + 100ms 压感逻辑节拍"""
    def __init__(self):
        self.tick_ms = 0
        self.frame_idx = 0
        self.enable_row_cap = True

        # 第 1 层：全局底色 (内部 Q8 定点)
        self.curr_base_q8 = np.array([80, 80, 80], dtype=np.int32) * 256
        self.global_recovering = False
        self.recover_start_color = np.zeros(3, dtype=np.float32)
        self.recover_elapsed_ms = 0
        self.recover_total_ms = AFTERGLOW_BASE_MS
        self._was_any_active = False
        self._last_max_p = 0.0

        # 第 2 层：10 光区状态
        self.zone_pressure = np.zeros(NUM_ZONES, dtype=np.float32)
        self.zone_prev_p = np.zeros(NUM_ZONES, dtype=np.float32)
        self.zone_peak_p = np.zeros(NUM_ZONES, dtype=np.float32)
        self.zone_unlocked = np.ones(NUM_ZONES, dtype=bool)
        self.zone_state = ["IDLE"] * NUM_ZONES
        self.zone_color = np.zeros((NUM_ZONES, 3), dtype=np.float32)
        self.zone_release_color = np.zeros((NUM_ZONES, 3), dtype=np.float32)
        self.zone_elapsed_ms = np.zeros(NUM_ZONES, dtype=np.int32)
        self.zone_total_ms = np.full(NUM_ZONES, AFTERGLOW_BASE_MS, dtype=np.int32)

        # 第 3 层：8 槽涟漪池
        self.ripples = []
        self.guard_ms = 0
        self.guard_delta = 0.0

        # 外部交互输入
        self.key_held = np.zeros(NUM_ZONES, dtype=bool)
        self.pulse_ms = np.zeros(NUM_ZONES, dtype=np.int32)
        self.pulse_target_p = np.zeros(NUM_ZONES, dtype=np.float32)
        self.slider_pressure = SIM_DEFAULT_PRESSURE

    def trigger_pulse(self, zone: int, pressure: float, duration_ms: int = SIM_CLICK_PULSE_MS):
        self.pulse_ms[zone] = duration_ms
        self.pulse_target_p[zone] = pressure

    def _standby_color(self) -> np.ndarray:
        phase = 0.5 * (1.0 - math.cos(2.0 * math.pi * (self.tick_ms % STANDBY_PERIOD_MS) / STANDBY_PERIOD_MS))
        bri = lerp(STANDBY_BRI_MIN, STANDBY_BRI_MAX, phase) * 255.0
        return np.array([
            bri * STANDBY_WHITE_TINT[0],
            bri * STANDBY_WHITE_TINT[1],
            bri * STANDBY_WHITE_TINT[2],
        ], dtype=np.float32)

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
        any_active_now = False
        max_p = 0.0
        for z in range(NUM_ZONES):
            p = self.zone_pressure[z]
            delta = p - self.zone_prev_p[z]

            if p > self.zone_peak_p[z]:
                self.zone_peak_p[z] = p
            if not self.zone_unlocked[z] and p <= self.zone_peak_p[z] * UNLOCK_RETREAT_RATIO:
                self.zone_unlocked[z] = True
                self.zone_peak_p[z] = p

            if delta >= RIPPLE_DELTA_TH and self.zone_unlocked[z]:
                self._spawn_ripple(z, p, delta)
                self.zone_unlocked[z] = False

            if p >= PRESS_ACTIVE_TH:
                any_active_now = True
                max_p = max(max_p, p)
                self.zone_state[z] = "ACTIVE"
            else:
                if self.zone_state[z] == "ACTIVE":
                    self.zone_state[z] = "RECOVERING"
                    self.zone_release_color[z] = self.zone_color[z].copy()
                    self.zone_elapsed_ms[z] = 0
                    self.zone_total_ms[z] = int(AFTERGLOW_BASE_MS + (AFTERGLOW_EXTRA_MS / 1000.0) * self.zone_peak_p[z])
                self.zone_peak_p[z] = 0.0
                self.zone_unlocked[z] = True

            self.zone_prev_p[z] = p

        if any_active_now:
            self.global_recovering = False
            self._last_max_p = max_p
        elif self._was_any_active:
            self.global_recovering = True
            self.recover_start_color = (self.curr_base_q8 / 256.0).astype(np.float32)
            self.recover_elapsed_ms = 0
            self.recover_total_ms = int(AFTERGLOW_BASE_MS + (AFTERGLOW_EXTRA_MS / 1000.0) * self._last_max_p)
        self._was_any_active = any_active_now

    def step_20ms(self) -> np.ndarray:
        self.tick_ms += RENDER_DT_MS
        self.frame_idx += 1
        if self.guard_ms > 0:
            self.guard_ms = max(0, self.guard_ms - RENDER_DT_MS)

        for z in range(NUM_ZONES):
            if self.key_held[z]:
                self.zone_pressure[z] = self.slider_pressure
            elif self.pulse_ms[z] > 0:
                self.pulse_ms[z] -= RENDER_DT_MS
                self.zone_pressure[z] = self.pulse_target_p[z]
            else:
                self.zone_pressure[z] = 0.0

        if self.frame_idx % FSR_STEP_DIV == 0:
            self._step_fsr_100ms()

        # ---------- 第 1 层：全局底色 ----------
        standby_rgb = self._standby_color()
        max_p = float(np.max(self.zone_pressure))
        if max_p >= PRESS_ACTIVE_TH:
            target_q8 = (pressure_to_base_color(max_p) * 256.0).astype(np.int32)
            self.curr_base_q8 += ((target_q8 - self.curr_base_q8) * BASE_FOLLOW_ALPHA_Q8) >> 8
            curr_base = (self.curr_base_q8 / 256.0).astype(np.float32)
        elif self.global_recovering:
            self.recover_elapsed_ms += RENDER_DT_MS
            prog = min(1.0, self.recover_elapsed_ms / max(1, self.recover_total_ms))
            curr_base = self.recover_start_color * (1.0 - prog) + standby_rgb * prog
            self.curr_base_q8 = (curr_base * 256.0).astype(np.int32)
            if prog >= 1.0:
                self.global_recovering = False
        else:
            target_q8 = (standby_rgb * 256.0).astype(np.int32)
            self.curr_base_q8 += ((target_q8 - self.curr_base_q8) * BASE_FOLLOW_ALPHA_Q8) >> 8
            curr_base = (self.curr_base_q8 / 256.0).astype(np.float32)

        canvas = np.tile(curr_base, (NUM_LEDS, 1))

        # ---------- 第 2 层：10 光区局部泛白与余光 ----------
        white_cap = np.full(3, ZONE_WHITE_CAP_VAL, dtype=np.float32)
        for z in range(NUM_ZONES):
            if self.zone_state[z] == "IDLE":
                continue
            if self.zone_state[z] == "ACTIVE":
                t = float(np.clip(self.zone_pressure[z] / 1000.0, 0.0, 1.0))
                whiten_mix = lerp(ZONE_WHITEN_MIN, ZONE_WHITEN_MAX, t)
                self.zone_color[z] = curr_base * (1.0 - whiten_mix) + white_cap * whiten_mix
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

    fig = plt.figure(figsize=(12.8, 7.2))
    fig.canvas.manager.set_window_title("15x10 球面压感灯光引擎仿真（基于生成 LUT）")

    ax3d = fig.add_subplot(121, projection="3d")
    ax2d = fig.add_subplot(122)
    plt.subplots_adjust(bottom=0.23, top=0.86, left=0.03, right=0.97, wspace=0.14)

    ax3d.set_title("3D 球面视角（拖拽旋转 / 键盘 0~9 长按光区）", fontsize=10.5, pad=10)
    sc3d = ax3d.scatter(
        LED_XYZ[:, 0], LED_XYZ[:, 1], LED_XYZ[:, 2],
        s=95, c=np.zeros((NUM_LEDS, 3)), depthshade=False
    )
    for z in range(NUM_ZONES):
        zx, zy, zz = ZONE_XYZ[z] * 1.15
        ax3d.text(zx, zy, zz, f"Z{z}", color="#38bdf8", fontsize=9, fontweight="bold", ha="center", va="center")
    ax3d.set_box_aspect([1, 1, 1])
    ax3d.set_axis_off()

    ax2d.set_title("2D 逻辑展开图（10行 × 15列，第14列绕回第0列）", fontsize=10.5, pad=10)
    im2d = ax2d.imshow(np.zeros((NUM_ROWS, NUM_COLS, 3)), interpolation="nearest", aspect="auto")
    ax2d.set_xticks(np.arange(NUM_COLS))
    ax2d.set_yticks(np.arange(NUM_ROWS))
    ax2d.set_xticks(np.arange(-0.5, NUM_COLS, 1), minor=True)
    ax2d.set_yticks(np.arange(-0.5, NUM_ROWS, 1), minor=True)
    ax2d.grid(which="minor", color="#0f172a", linestyle="-", linewidth=1.2)
    ax2d.tick_params(which="minor", bottom=False, left=False)
    ax2d.set_xlabel("列 Col (0~14)")
    ax2d.set_ylabel("行 Row (0顶 ~ 9底)")

    status_txt = fig.text(0.03, 0.94, "", color="#e2e8f0", fontsize=10)

    ax_slider = fig.add_axes([0.11, 0.13, 0.56, 0.035])
    sl_p = Slider(ax_slider, "按压力度(‰)", 150, 1000, valinit=SIM_DEFAULT_PRESSURE, valstep=10, color="#38bdf8")
    sl_p.on_changed(lambda v: setattr(engine, "slider_pressure", float(v)))

    ax_cap = fig.add_axes([0.75, 0.12, 0.21, 0.055])
    btn_cap = Button(ax_cap, "行亮度上限(90%~15%): 开", color="#0f766e", hovercolor="#115e59")

    def toggle_row_cap(_):
        engine.enable_row_cap = not engine.enable_row_cap
        btn_cap.label.set_text(f"行亮度上限(90%~15%): {'开' if engine.enable_row_cap else '关'}")
        btn_cap.color = "#0f766e" if engine.enable_row_cap else "#475569"
        btn_cap.hovercolor = "#115e59" if engine.enable_row_cap else "#64748b"

    btn_cap.on_clicked(toggle_row_cap)

    btns = []
    for z in range(NUM_ZONES):
        ax_b = fig.add_axes([0.04 + z * 0.092, 0.03, 0.082, 0.055])
        b = Button(ax_b, f"按 Z{z}", color="#1e293b", hovercolor="#334155")
        b.on_clicked(lambda _, idx=z: engine.trigger_pulse(idx, engine.slider_pressure))
        btns.append(b)

    def on_key_press(e):
        if e.key in "0123456789":
            engine.key_held[int(e.key)] = True

    def on_key_release(e):
        if e.key in "0123456789":
            engine.key_held[int(e.key)] = False

    fig.canvas.mpl_connect("key_press_event", on_key_press)
    fig.canvas.mpl_connect("key_release_event", on_key_release)

    def update(_):
        rgb = engine.step_20ms()
        sc3d.set_color(rgb)
        im2d.set_data(rgb.reshape(NUM_ROWS, NUM_COLS, 3))
        status_txt.set_text(
            f"活跃涟漪: {len(engine.ripples)}/{RIPPLE_MAX_SLOTS}   |   "
            f"保护窗剩余: {engine.guard_ms:3d}ms   |   "
            f"全局余光恢复: {'是' if engine.global_recovering else '否'}"
        )
        return sc3d, im2d, status_txt

    anim = FuncAnimation(fig, update, interval=RENDER_DT_MS, blit=False, cache_frame_data=False)
    plt.show()


if __name__ == "__main__":
    main()