# tools/sim_sphere.py
import math
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import Slider, Button, CheckButtons
from pathlib import Path

# ================= 1. 读取离线生成的 uint8 查表 =================
DATA_PATH = Path("generated/sphere_lut_data.npz")
if not DATA_PATH.exists():
    raise FileNotFoundError("请先运行 python tools/gen_sphere_lut.py 生成查表文件！")

data = np.load(DATA_PATH)
LED_XYZ = data["led_xyz"]           # (150, 3)
ZONE_XYZ = data["zone_xyz"]         # (10, 3)
DIST_LUT = data["dist_lut"]         # uint8 (10, 150)
WEIGHT_LUT = data["weight_lut"]     # uint8 (10, 150)

NUM_COLS, NUM_ROWS, NUM_LEDS, NUM_ZONES = 15, 10, 150, 10
ROW_BRI_LIMIT = np.array([90, 100, 100, 90, 85, 70, 55, 40, 25, 15], dtype=np.float32) / 100.0
LED_ROW_IDX = np.repeat(np.arange(NUM_ROWS), NUM_COLS)

# 压感色环 (0~1000‰ -> 柔和冰蓝 -> 青绿 -> 暖金 -> 珊瑚红 -> 紫红)
def pressure_to_base_color(p_permille: float) -> np.ndarray:
    t = np.clip(p_permille / 1000.0, 0.0, 1.0)
    # 色相随压力从 195° (冰蓝) 渐变到 345° (玫红)，亮度限制在 45%~75%
    hue = (195.0 + t * 150.0) % 360.0
    sat = 0.25 + 0.65 * t
    val = 0.45 + 0.30 * t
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
    """严格对齐单片机 50Hz 四层画布合成 + 100ms 压感节拍"""
    def __init__(self):
        self.tick_ms = 0
        self.frame_idx = 0
        self.enable_row_cap = True

        # 第 1 层：全局底色 (内部 Q8 定点: 0 ~ 65280)
        self.curr_base_q8 = np.array([80, 80, 80], dtype=np.int32) * 256
        self.global_recovering = False
        self.recover_start_color = np.zeros(3, dtype=np.float32)
        self.recover_elapsed_ms = 0
        self.recover_total_ms = 2000

        # 第 2 层：10 个光区状态
        self.zone_pressure = np.zeros(NUM_ZONES, dtype=np.float32)
        self.zone_prev_p = np.zeros(NUM_ZONES, dtype=np.float32)
        self.zone_peak_p = np.zeros(NUM_ZONES, dtype=np.float32)
        self.zone_unlocked = np.ones(NUM_ZONES, dtype=bool)
        self.zone_state = ["IDLE"] * NUM_ZONES  # IDLE / ACTIVE / RECOVERING
        self.zone_color = np.zeros((NUM_ZONES, 3), dtype=np.float32)
        self.zone_release_color = np.zeros((NUM_ZONES, 3), dtype=np.float32)
        self.zone_elapsed_ms = np.zeros(NUM_ZONES, dtype=np.int32)
        self.zone_total_ms = np.full(NUM_ZONES, 2000, dtype=np.int32)

        # 第 3 层：8 槽涟漪池 + 200ms 保护窗
        self.ripples = []  # max 8 dicts
        self.guard_ms = 0
        self.guard_delta = 0.0

        # 外部输入控制（按钮脉冲倒计时 + 键盘长按状态）
        self.key_held = np.zeros(NUM_ZONES, dtype=bool)
        self.pulse_ms = np.zeros(NUM_ZONES, dtype=np.int32)
        self.pulse_target_p = np.zeros(NUM_ZONES, dtype=np.float32)
        self.slider_pressure = 650.0

    def trigger_pulse(self, zone: int, pressure: float, duration_ms: int = 360):
        self.pulse_ms[zone] = duration_ms
        self.pulse_target_p[zone] = pressure

    def _standby_color(self) -> np.ndarray:
        # 4 秒周期待机白呼吸：15% ~ 55%
        phase = 0.5 * (1.0 - math.cos(2.0 * math.pi * (self.tick_ms % 4000) / 4000.0))
        bri = (0.15 + 0.40 * phase) * 255.0
        return np.array([bri, bri * 0.98, bri * 0.94], dtype=np.float32)

    def _spawn_ripple(self, zone: int, pressure: float, delta: float):
        # 保护窗判定
        if self.guard_ms > 0:
            if delta <= self.guard_delta:
                return  # 丢弃弱触发
            # 更强追加：旧涟漪寿命消耗加快 50%，速度不变，依然平滑淡出
            for r in self.ripples:
                r["decay"] = r["decay"] * 1.5

        self.guard_ms = 200
        self.guard_delta = delta

        norm_p = np.clip(pressure / 1000.0, 0.0, 1.0)
        max_radius = 55.0 + 200.0 * norm_p     # 55 ~ 255
        speed = 4.2 + 1.8 * norm_p             # 每 20ms 推进的 LUT 距离
        width = 24.0 + 10.0 * norm_p           # 波峰半宽

        # 关键修复：按目标总行程反推每帧寿命衰减率，走到终点刚好归零
        travel_dist = max_radius + width
        total_frames = max(1.0, travel_dist / speed)

        new_rip = {
            "origin": zone,
            "radius": 0.0,
            "speed": speed,
            "width": width,
            "init_env": 0.85 + 0.15 * norm_p,  # 初始峰值强度
            "life": 1.0,                       # 剩余寿命 1.0 -> 0.0
            "decay": 1.0 / total_frames,       # 行程与衰减严格绑定
        }
        if len(self.ripples) >= 8:
            self.ripples.pop(0)
        self.ripples.append(new_rip)

    def _step_fsr_100ms(self):
        """100ms 压感逻辑节拍：增量触发、70% 回退解锁、状态切换"""
        any_active_now = False
        max_p = 0.0
        for z in range(NUM_ZONES):
            p = self.zone_pressure[z]
            delta = p - self.zone_prev_p[z]

            # 70% 回退解锁逻辑
            if p > self.zone_peak_p[z]:
                self.zone_peak_p[z] = p
            if not self.zone_unlocked[z] and p <= self.zone_peak_p[z] * 0.70:
                self.zone_unlocked[z] = True
                self.zone_peak_p[z] = p

            # 压力增量触发涟漪
            if delta >= 120.0 and self.zone_unlocked[z]:
                self._spawn_ripple(z, p, delta)
                self.zone_unlocked[z] = False

            # 单光区状态切换
            if p >= 50.0:
                any_active_now = True
                max_p = max(max_p, p)
                self.zone_state[z] = "ACTIVE"
            else:
                if self.zone_state[z] == "ACTIVE":
                    self.zone_state[z] = "RECOVERING"
                    self.zone_release_color[z] = self.zone_color[z].copy()
                    self.zone_elapsed_ms[z] = 0
                    self.zone_total_ms[z] = int(2000 + 3.0 * self.zone_peak_p[z])
                self.zone_peak_p[z] = 0.0
                self.zone_unlocked[z] = True

            self.zone_prev_p[z] = p

        # 全局余光切换
        if any_active_now:
            self.global_recovering = False
            self._last_max_p = max_p
        else:
            if getattr(self, "_was_any_active", False):
                self.global_recovering = True
                self.recover_start_color = (self.curr_base_q8 / 256.0).astype(np.float32)
                self.recover_elapsed_ms = 0
                self.recover_total_ms = int(2000 + 3.0 * getattr(self, "_last_max_p", 0.0))
        self._was_any_active = any_active_now

    def step_20ms(self) -> np.ndarray:
        """20ms (50fps) 渲染节拍，返回 (150, 3) 归一化 RGB [0~1]"""
        self.tick_ms += 20
        self.frame_idx += 1
        if self.guard_ms > 0:
            self.guard_ms = max(0, self.guard_ms - 20)

        # 更新模拟输入压力（键盘长按或点击脉冲）
        for z in range(NUM_ZONES):
            if self.key_held[z]:
                self.zone_pressure[z] = self.slider_pressure
            elif self.pulse_ms[z] > 0:
                self.pulse_ms[z] -= 20
                self.zone_pressure[z] = self.pulse_target_p[z]
            else:
                self.zone_pressure[z] = 0.0

        # 每 5 帧 (100ms) 跑一次压感逻辑
        if self.frame_idx % 5 == 0:
            self._step_fsr_100ms()

        # ---------- 第 1 层：全局底色 ----------
        standby_rgb = self._standby_color()
        max_p = float(np.max(self.zone_pressure))
        if max_p >= 50.0:
            target_q8 = (pressure_to_base_color(max_p) * 256.0).astype(np.int32)
            # Q8 一阶阻尼平滑 (alpha ≈ 46/256 ≈ 18%)
            self.curr_base_q8 += ((target_q8 - self.curr_base_q8) * 46) >> 8
            curr_base = (self.curr_base_q8 / 256.0).astype(np.float32)
        elif self.global_recovering:
            self.recover_elapsed_ms += 20
            prog = min(1.0, self.recover_elapsed_ms / max(1, self.recover_total_ms))
            curr_base = self.recover_start_color * (1.0 - prog) + standby_rgb * prog
            self.curr_base_q8 = (curr_base * 256.0).astype(np.int32)
            if prog >= 1.0:
                self.global_recovering = False
        else:
            target_q8 = (standby_rgb * 256.0).astype(np.int32)
            self.curr_base_q8 += ((target_q8 - self.curr_base_q8) * 46) >> 8
            curr_base = (self.curr_base_q8 / 256.0).astype(np.float32)

        canvas = np.tile(curr_base, (NUM_LEDS, 1))

        # ---------- 第 2 层：10 光区局部压痕与余光 ----------
        for z in range(NUM_ZONES):
            if self.zone_state[z] == "IDLE":
                continue
            if self.zone_state[z] == "ACTIVE":
                t = np.clip(self.zone_pressure[z] / 1000.0, 0.0, 1.0)
                # 局部按压泛白（上限控制在 75% 亮度，给白色涟漪留足对比度）
                white_cap = np.array([191.0, 191.0, 191.0], dtype=np.float32)
                whiten_mix = 0.35 + 0.55 * t
                self.zone_color[z] = curr_base * (1.0 - whiten_mix) + white_cap * whiten_mix
            elif self.zone_state[z] == "RECOVERING":
                self.zone_elapsed_ms[z] += 20
                prog = min(1.0, self.zone_elapsed_ms[z] / max(1, self.zone_total_ms[z]))
                self.zone_color[z] = self.zone_release_color[z] * (1.0 - prog) + curr_base * prog
                if prog >= 1.0:
                    self.zone_state[z] = "IDLE"
                    continue

            # 查软 Voronoi 权重表叠加
            w = (WEIGHT_LUT[z].astype(np.float32) / 255.0)[:, None]
            canvas = canvas * (1.0 - w) + self.zone_color[z][None, :] * w

        # ---------- 第 3 层：8 路球面涟漪波 ----------
        w_rip_sum = np.zeros(NUM_LEDS, dtype=np.float32)
        alive = []
        for r in self.ripples:
            r["radius"] += r["speed"]
            r["life"] -= r["decay"]
            if r["life"] > 0.005:
                # 最后 40% 寿命段做 S 曲线平滑缓出，彻底消除戛然而止感
                fade = min(1.0, r["life"] / 0.40)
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


# ================= 2. 双视图交互仿真窗口 =================
def main():
    engine = SphereLightEngine()
    plt.style.use("dark_background")
    # 必须写在 style.use 之后，防止被主题重置回 DejaVu Sans
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "Noto Sans CJK SC"]
    plt.rcParams["axes.unicode_minus"] = False

    fig = plt.figure(figsize=(12.8, 7.2))
    fig.canvas.manager.set_window_title("15x10 球面压感灯光引擎仿真（基于生成 LUT）")

    ax3d = fig.add_subplot(121, projection="3d")
    ax2d = fig.add_subplot(122)
    plt.subplots_adjust(bottom=0.23, top=0.86, left=0.03, right=0.97, wspace=0.14)

    # 3D 球面散点（关掉 depthshade，避免真实亮度被暗化干扰）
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

    # 2D 展开矩阵视图（加细网格线，清晰分辨每颗灯珠）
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

    # 底部控件：压力滑块 + 明确带状态的开关按钮（替代易隐身的 CheckButtons）
    ax_slider = fig.add_axes([0.11, 0.13, 0.56, 0.035])
    sl_p = Slider(ax_slider, "按压力度(‰)", 150, 1000, valinit=650, valstep=10, color="#38bdf8")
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
            f"活跃涟漪: {len(engine.ripples)}/8   |   200ms 保护窗剩余: {engine.guard_ms:3d}ms   |   "
            f"全局余光恢复: {'是' if engine.global_recovering else '否'}"
        )
        return sc3d, im2d, status_txt

    anim = FuncAnimation(fig, update, interval=20, blit=False, cache_frame_data=False)
    plt.show()

if __name__ == "__main__":
    main()