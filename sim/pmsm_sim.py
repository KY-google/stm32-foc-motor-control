#!/usr/bin/env python3
"""Host simulation of the STM32 FOC drive.

A dq-frame PMSM plant (with inverter voltage limiting and a
one-PWM-period actuation delay) is driven by a controller that
mirrors the firmware algorithms in firmware/src: id = 0 control,
decoupled d/q current PIs at 20 kHz, speed PI at 1 kHz with
conditional-integration anti-windup, and vector voltage limiting.

Scenarios in one continuous run:
  t = 0.10 s  speed step 0 -> 1500 rpm
  t = 1.00 s  load torque step 0 -> 0.15 N*m (rated torque ~0.31)
  t = 1.80 s  speed step 1500 -> 2200 rpm
  t = 2.60 s  end

Outputs: results/metrics.json, results/simulation.csv,
results/waveforms.svg and tools/dashboard.html.
Standard library only.
"""
import csv
import json
import math
import os
import random

# --- Motor / drive parameters (mirror firmware/include/motor_params.h)
POLE_PAIRS = 4
RS = 0.35
LD = LQ = 0.00045
FLUX = 0.0085
INERTIA = 0.00025
FRICTION = 0.00010
KT = 1.5 * POLE_PAIRS * FLUX          # 0.051 N*m/A
VDC = 24.0
V_LIMIT = VDC / math.sqrt(3.0)
IQ_LIMIT = 7.5   # speed-loop iq command cap (hardware limit 8 A)

# --- Controller gains (mirror firmware/src/foc_controller.c)
CURRENT_BW = 2.0 * math.pi * 800.0
KP_I = LD * CURRENT_BW
KI_I = RS * CURRENT_BW
SPEED_BW = 2.0 * math.pi * 30.0
KP_S = INERTIA * SPEED_BW / KT
KI_S = KP_S * SPEED_BW * 0.25

DT_PLANT = 10e-6        # plant integration step
DT_CURRENT = 50e-6      # 20 kHz current loop
DT_SPEED = 1e-3         # 1 kHz speed loop
DURATION = 2.6


class PI:
    """PI with conditional-integration anti-windup (as in firmware)."""

    def __init__(self, kp, ki, out_min, out_max):
        self.kp, self.ki = kp, ki
        self.out_min, self.out_max = out_min, out_max
        self.integral = 0.0
        self.integral_max = (out_max - out_min) / ki if ki > 0 else 0.0

    def step(self, ref, feedback, dt):
        error = ref - feedback
        p_term = self.kp * error
        unsat = p_term + self.ki * self.integral
        out = min(max(unsat, self.out_min), self.out_max)
        sat_high = unsat >= self.out_max and error > 0
        sat_low = unsat <= self.out_min and error < 0
        if not sat_high and not sat_low:
            self.integral += error * dt
            self.integral = min(max(self.integral, -self.integral_max),
                                self.integral_max)
            unsat = p_term + self.ki * self.integral
            out = min(max(unsat, self.out_min), self.out_max)
        return out


def speed_ref_rpm(t):
    if t < 0.10:
        return 0.0
    if t < 1.80:
        return 1500.0
    return 2200.0


def load_torque(t):
    return 0.15 if t >= 1.00 else 0.0


def run_simulation():
    pi_d = PI(KP_I, KI_I, -V_LIMIT, V_LIMIT)
    pi_q = PI(KP_I, KI_I, -V_LIMIT, V_LIMIT)
    pi_speed = PI(KP_S, KI_S, -IQ_LIMIT, IQ_LIMIT)

    rng = random.Random(20261226)   # deterministic sensing noise
    id_a = iq_a = 0.0          # plant dq currents
    omega_m = 0.0              # mechanical speed [rad/s]
    theta_m = 0.0              # mechanical angle [rad]
    encoder_counts = 0         # quantised encoder position
    last_counts = 0
    speed_filt_rpm = 0.0       # filtered speed feedback [rpm]
    iq_ref = 0.0
    vd_cmd = vq_cmd = 0.0      # applied voltage (after 1-period delay)
    vd_next = vq_next = 0.0

    rows = []
    steps = int(DURATION / DT_PLANT)
    current_every = int(DT_CURRENT / DT_PLANT)
    speed_every = int(DT_SPEED / DT_PLANT)
    record_every = int(0.001 / DT_PLANT)

    for k in range(steps + 1):
        t = k * DT_PLANT
        rpm = omega_m * 60.0 / (2.0 * math.pi)

        if k % speed_every == 0:
            # Encoder feedback: 1024-line encoder, quadrature x4,
            # speed from count delta over 1 ms + low-pass filter
            # (mirrors update_rotor_state() in the application).
            delta = encoder_counts - last_counts
            last_counts = encoder_counts
            rpm_meas = delta / (1024 * 4) / DT_SPEED * 60.0
            speed_filt_rpm += 0.4 * (rpm_meas - speed_filt_rpm)
            iq_ref = pi_speed.step(speed_ref_rpm(t) * math.pi / 30.0,
                                   speed_filt_rpm * math.pi / 30.0,
                                   DT_SPEED)
        if k % current_every == 0:
            vd_cmd, vq_cmd = vd_next, vq_next   # actuation delay
            omega_e = omega_m * POLE_PAIRS
            # Current feedback with shunt+amplifier sensing noise.
            id_meas = id_a + rng.gauss(0.0, 0.02)
            iq_meas = iq_a + rng.gauss(0.0, 0.02)
            vd_ff = -omega_e * LQ * iq_meas
            vq_ff = omega_e * (LD * id_meas + FLUX)
            vd = pi_d.step(0.0, id_meas, DT_CURRENT) + vd_ff
            vq = pi_q.step(iq_ref, iq_meas, DT_CURRENT) + vq_ff
            mag = math.hypot(vd, vq)
            if mag > V_LIMIT:
                vd *= V_LIMIT / mag
                vq *= V_LIMIT / mag
            vd_next, vq_next = vd, vq

        if k % record_every == 0:
            rows.append({
                "t": round(t, 4),
                "speed_ref_rpm": speed_ref_rpm(t),
                "speed_rpm": rpm,
                "id_a": id_a,
                "iq_a": iq_a,
                "iq_ref_a": iq_ref,
                "load_torque_nm": load_torque(t),
            })

        # Plant integration (forward Euler at 10 us; electrical time
        # constant L/R = 1.3 ms, so this is well resolved).
        omega_e = omega_m * POLE_PAIRS
        did = (vd_cmd - RS * id_a + omega_e * LQ * iq_a) / LD
        diq = (vq_cmd - RS * iq_a - omega_e * (LD * id_a + FLUX)) / LQ
        id_a += did * DT_PLANT
        iq_a += diq * DT_PLANT
        torque = 1.5 * POLE_PAIRS * (FLUX * iq_a
                                     + (LD - LQ) * id_a * iq_a)
        domega = (torque - load_torque(t)
                  - FRICTION * omega_m) / INERTIA
        omega_m += domega * DT_PLANT
        theta_m += omega_m * DT_PLANT
        encoder_counts = int(theta_m / (2.0 * math.pi) * 1024 * 4)

    return rows


def _segment(rows, t0, t1):
    return [r for r in rows if t0 <= r["t"] < t1]


def compute_metrics(rows):
    m = {}

    # --- Speed step 0 -> 1500 rpm at t = 0.10 s
    seg = _segment(rows, 0.10, 1.00)
    target = 1500.0
    t10 = next(r["t"] for r in seg if r["speed_rpm"] >= 0.1 * target)
    t90 = next(r["t"] for r in seg if r["speed_rpm"] >= 0.9 * target)
    m["step_rise_time_s"] = round(t90 - t10, 4)
    peak = max(r["speed_rpm"] for r in seg)
    m["step_overshoot_pct"] = round(max(0.0, peak - target)
                                    / target * 100.0, 3)
    settle_band = 0.02 * target
    outside = [r["t"] for r in seg
               if abs(r["speed_rpm"] - target) > settle_band]
    m["step_settling_time_s"] = round((max(outside) - 0.10)
                                      if outside else 0.0, 4)
    steady = _segment(rows, 0.80, 1.00)
    m["steady_state_error_rpm"] = round(
        abs(sum(r["speed_rpm"] for r in steady) / len(steady)
            - target), 4)
    m["peak_current_a"] = round(
        max(math.hypot(r["id_a"], r["iq_a"]) for r in rows), 3)
    m["peak_iq_a"] = round(max(abs(r["iq_a"]) for r in rows), 3)

    # --- Load disturbance 0.15 N*m at t = 1.00 s
    seg = _segment(rows, 1.00, 1.80)
    m["disturbance_max_dip_rpm"] = round(
        target - min(r["speed_rpm"] for r in seg), 2)
    outside = [r["t"] for r in seg
               if abs(r["speed_rpm"] - target) > 0.005 * target]
    m["disturbance_recovery_time_s"] = round(
        (max(outside) - 1.00) if outside else 0.0, 4)
    loaded = _segment(rows, 1.60, 1.80)
    m["loaded_steady_error_rpm"] = round(
        abs(sum(r["speed_rpm"] for r in loaded) / len(loaded)
            - target), 4)
    m["loaded_iq_a"] = round(
        sum(r["iq_a"] for r in loaded) / len(loaded), 3)

    # --- Second step 1500 -> 2200 rpm at t = 1.80 s
    seg = _segment(rows, 1.80, 2.60)
    target2 = 2200.0
    peak2 = max(r["speed_rpm"] for r in seg)
    m["step2_overshoot_pct"] = round(max(0.0, peak2 - target2)
                                     / target2 * 100.0, 3)
    outside = [r["t"] for r in seg
               if abs(r["speed_rpm"] - target2) > 0.02 * target2]
    m["step2_settling_time_s"] = round((max(outside) - 1.80)
                                       if outside else 0.0, 4)
    final = _segment(rows, 2.40, 2.60)
    m["final_speed_rpm"] = round(
        sum(r["speed_rpm"] for r in final) / len(final), 2)
    m["max_id_a"] = round(max(abs(r["id_a"]) for r in rows), 3)
    return m


def write_csv(rows, path):
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        for r in rows:
            writer.writerow({k: (round(v, 4) if isinstance(v, float)
                                 else v) for k, v in r.items()})


def write_svg(rows, path):
    """Two-panel waveform chart (speed, iq) as a standalone SVG."""
    width, height = 960, 560
    margin_l, margin_r, margin_t = 70, 20, 36
    panel_h = 205
    gap = 55
    plot_w = width - margin_l - margin_r
    t_max = DURATION

    def panel(y0, title, series, y_min, y_max, unit):
        parts = [f'<text x="{margin_l}" y="{y0 - 10}" '
                 f'font-size="15" font-weight="bold" fill="#1f2937">'
                 f'{title}</text>']
        # gridlines + y labels
        for i in range(5):
            val = y_min + (y_max - y_min) * i / 4.0
            y = y0 + panel_h - panel_h * i / 4.0
            parts.append(
                f'<line x1="{margin_l}" y1="{y:.1f}" '
                f'x2="{margin_l + plot_w}" y2="{y:.1f}" '
                f'stroke="#e5e7eb"/>'
                f'<text x="{margin_l - 8}" y="{y + 4:.1f}" '
                f'font-size="11" text-anchor="end" fill="#6b7280">'
                f'{val:.0f}</text>')
        parts.append(
            f'<text x="{margin_l - 52}" y="{y0 + panel_h / 2}" '
            f'font-size="11" fill="#6b7280" '
            f'transform="rotate(-90 {margin_l - 52} '
            f'{y0 + panel_h / 2})" text-anchor="middle">{unit}</text>')
        for key, color, dash in series:
            pts = []
            for r in rows[::2]:
                x = margin_l + plot_w * r["t"] / t_max
                frac = (r[key] - y_min) / (y_max - y_min)
                frac = min(max(frac, 0.0), 1.0)
                y = y0 + panel_h - panel_h * frac
                pts.append(f"{x:.1f},{y:.1f}")
            dash_attr = f' stroke-dasharray="{dash}"' if dash else ""
            parts.append(
                f'<polyline fill="none" stroke="{color}" '
                f'stroke-width="1.8"{dash_attr} '
                f'points="{" ".join(pts)}"/>')
        return parts

    parts = [f'<svg xmlns="http://www.w3.org/2000/svg" '
             f'width="{width}" height="{height}" '
             f'viewBox="0 0 {width} {height}">',
             f'<rect width="{width}" height="{height}" fill="white"/>',
             f'<text x="{margin_l}" y="22" font-size="17" '
             f'font-weight="bold" fill="#111827">FOC drive host '
             f'simulation: speed steps and load disturbance</text>']
    parts += panel(margin_t + 14, "Speed", [
        ("speed_ref_rpm", "#9ca3af", "5,4"),
        ("speed_rpm", "#2563eb", "")], 0, 2500, "rpm")
    y2 = margin_t + 14 + panel_h + gap
    parts += panel(y2, "q-axis current", [
        ("iq_ref_a", "#9ca3af", "5,4"),
        ("iq_a", "#dc2626", "")], -2, 10, "A")
    # x axis
    for i in range(14):
        t = i * 0.2
        x = margin_l + plot_w * t / t_max
        parts.append(
            f'<text x="{x:.1f}" y="{y2 + panel_h + 20}" '
            f'font-size="11" text-anchor="middle" fill="#6b7280">'
            f'{t:.1f}</text>')
    parts.append(f'<text x="{margin_l + plot_w / 2}" '
                 f'y="{y2 + panel_h + 40}" font-size="12" '
                 f'text-anchor="middle" fill="#374151">'
                 f'time [s]  (0.10 s: step to 1500 rpm; 1.00 s: '
                 f'0.15 N*m load; 1.80 s: step to 2200 rpm)</text>')
    parts.append("</svg>")
    with open(path, "w") as f:
        f.write("\n".join(parts))


def write_dashboard(rows, metrics, path):
    data = [[r["t"], round(r["speed_rpm"], 1),
             round(r["speed_ref_rpm"], 1), round(r["iq_a"], 3),
             round(r["id_a"], 3)] for r in rows[::5]]
    html = DASHBOARD_TEMPLATE.replace(
        "__DATA__", json.dumps(data)).replace(
        "__METRICS__", json.dumps(metrics))
    with open(path, "w") as f:
        f.write(html)


DASHBOARD_TEMPLATE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>STM32 FOC 驱动仿真波形</title>
<style>
  body { font-family: system-ui, sans-serif; margin: 24px;
         background: #f8fafc; color: #111827; }
  h1 { font-size: 20px; }
  .card { background: #fff; border: 1px solid #e5e7eb;
          border-radius: 10px; padding: 16px; margin-bottom: 16px; }
  canvas { width: 100%; height: 260px; display: block; }
  .controls { display: flex; gap: 12px; align-items: center;
              flex-wrap: wrap; }
  input[type=range] { flex: 1; min-width: 200px; }
  button { padding: 6px 16px; border-radius: 6px; border: 1px solid
           #d1d5db; background: #2563eb; color: #fff; cursor: pointer; }
  .readout { font-variant-numeric: tabular-nums; font-size: 14px; }
  table { border-collapse: collapse; font-size: 14px; }
  td, th { border: 1px solid #e5e7eb; padding: 5px 12px;
           text-align: left; }
</style>
</head>
<body>
<h1>STM32F103 + FreeRTOS 永磁同步电机 FOC 驱动 — 主机仿真波形</h1>
<p>场景：0.10 s 转速阶跃至 1500 rpm；1.00 s 施加 0.15 N·m 负载；
1.80 s 阶跃至 2200 rpm。数据来自 sim/pmsm_sim.py。</p>
<div class="card">
  <canvas id="speedChart" width="1100" height="260"></canvas>
  <canvas id="currentChart" width="1100" height="260"></canvas>
  <div class="controls">
    <button id="playBtn">播放</button>
    <input type="range" id="scrub" min="0" max="1000" value="1000">
    <span class="readout" id="readout"></span>
  </div>
</div>
<div class="card"><h2>仿真指标</h2><div id="metrics"></div></div>
<script>
"use strict";
const DATA = __DATA__;      // [t, rpm, refRpm, iq, id]
const METRICS = __METRICS__;
const T_MAX = DATA[DATA.length - 1][0];
let cursor = T_MAX, playing = false, lastTs = null;

function draw(canvas, series, yMin, yMax, title) {
  const ctx = canvas.getContext("2d");
  const W = canvas.width, H = canvas.height;
  const L = 64, R = 16, T = 28, B = 30;
  ctx.clearRect(0, 0, W, H);
  ctx.fillStyle = "#111827"; ctx.font = "bold 15px system-ui";
  ctx.fillText(title, L, 18);
  ctx.font = "11px system-ui";
  for (let i = 0; i <= 4; i++) {
    const v = yMin + (yMax - yMin) * i / 4;
    const y = T + (H - T - B) * (1 - i / 4);
    ctx.strokeStyle = "#e5e7eb";
    ctx.beginPath(); ctx.moveTo(L, y); ctx.lineTo(W - R, y); ctx.stroke();
    ctx.fillStyle = "#6b7280"; ctx.textAlign = "right";
    ctx.fillText(v.toFixed(0), L - 6, y + 4);
  }
  for (let t = 0; t <= T_MAX + 0.01; t += 0.4) {
    const x = L + (W - L - R) * t / T_MAX;
    ctx.fillStyle = "#6b7280"; ctx.textAlign = "center";
    ctx.fillText(t.toFixed(1), x, H - 8);
  }
  series.forEach(function (s) {
    ctx.strokeStyle = s.color; ctx.lineWidth = 1.8;
    ctx.setLineDash(s.dash || []);
    ctx.beginPath();
    let started = false;
    DATA.forEach(function (row) {
      if (row[0] > cursor) return;
      const x = L + (W - L - R) * row[0] / T_MAX;
      const frac = Math.min(Math.max((row[s.idx] - yMin) /
                                     (yMax - yMin), 0), 1);
      const y = T + (H - T - B) * (1 - frac);
      if (!started) { ctx.moveTo(x, y); started = true; }
      else ctx.lineTo(x, y);
    });
    ctx.stroke(); ctx.setLineDash([]);
  });
  const cx = L + (W - L - R) * cursor / T_MAX;
  ctx.strokeStyle = "#f59e0b"; ctx.lineWidth = 1.2;
  ctx.beginPath(); ctx.moveTo(cx, T); ctx.lineTo(cx, H - B); ctx.stroke();
}

function nearestRow(t) {
  let best = DATA[0];
  for (const row of DATA) {
    if (Math.abs(row[0] - t) < Math.abs(best[0] - t)) best = row;
  }
  return best;
}

function render() {
  draw(document.getElementById("speedChart"),
       [{idx: 2, color: "#9ca3af", dash: [5, 4]},
        {idx: 1, color: "#2563eb"}], 0, 2500, "转速 [rpm]");
  draw(document.getElementById("currentChart"),
       [{idx: 3, color: "#dc2626"},
        {idx: 4, color: "#059669"}], -2, 10, "iq / id 电流 [A]");
  const r = nearestRow(cursor);
  document.getElementById("readout").textContent =
    "t=" + r[0].toFixed(2) + " s  转速=" + r[1].toFixed(0) +
    " rpm  iq=" + r[3].toFixed(2) + " A  id=" + r[4].toFixed(2) + " A";
  document.getElementById("scrub").value =
    Math.round(cursor / T_MAX * 1000);
}

function tick(ts) {
  if (!playing) return;
  if (lastTs !== null) {
    cursor += (ts - lastTs) / 1000 * 0.5;   // 0.5x real time
    if (cursor >= T_MAX) { cursor = T_MAX; playing = false;
      document.getElementById("playBtn").textContent = "播放"; }
  }
  lastTs = ts; render();
  if (playing) requestAnimationFrame(tick);
}

document.getElementById("playBtn").addEventListener("click", function () {
  if (!playing && cursor >= T_MAX) cursor = 0;
  playing = !playing; lastTs = null;
  this.textContent = playing ? "暂停" : "播放";
  if (playing) requestAnimationFrame(tick);
});
document.getElementById("scrub").addEventListener("input", function () {
  cursor = this.value / 1000 * T_MAX; render();
});

const labels = {
  step_rise_time_s: "0→1500 rpm 上升时间 [s]",
  step_overshoot_pct: "转速超调 [%]",
  step_settling_time_s: "调节时间 (±2%) [s]",
  steady_state_error_rpm: "稳态转速误差 [rpm]",
  peak_current_a: "峰值相电流 [A]",
  disturbance_max_dip_rpm: "负载扰动最大跌落 [rpm]",
  disturbance_recovery_time_s: "扰动恢复时间 [s]",
  step2_overshoot_pct: "1500→2200 rpm 超调 [%]",
  step2_settling_time_s: "1500→2200 rpm 调节时间 [s]"
};
let table = "<table>";
for (const key of Object.keys(labels)) {
  if (key in METRICS) {
    table += "<tr><td>" + labels[key] + "</td><td>" +
             METRICS[key] + "</td></tr>";
  }
}
document.getElementById("metrics").innerHTML = table + "</table>";
render();
</script>
</body>
</html>
"""


def main():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    rows = run_simulation()
    metrics = compute_metrics(rows)
    os.makedirs(os.path.join(root, "results"), exist_ok=True)
    with open(os.path.join(root, "results", "metrics.json"), "w") as f:
        json.dump(metrics, f, indent=2)
    write_csv(rows, os.path.join(root, "results", "simulation.csv"))
    write_svg(rows, os.path.join(root, "results", "waveforms.svg"))
    write_dashboard(rows, metrics,
                    os.path.join(root, "tools", "dashboard.html"))
    print(json.dumps(metrics, indent=2))


if __name__ == "__main__":
    main()
