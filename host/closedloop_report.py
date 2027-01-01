"""Zero-CDN offline HTML+SVG trajectory & PID tuning report renderer.

Produces a single self-contained UTF-8 HTML document with inline SVG charts:
  1. 2D competition track blueprint + overlaid vehicle trajectories
  2. Lateral tracking error curves e_lat(t) across PID candidates
  3. Wheel speed & steering velocity profiles (curvature slowdown, 90 deg corner, voltage sag)
  4. Batch PID parameter comparison matrix
  5. SafetyGate fault injection verification matrix
"""

from __future__ import annotations

import html
from typing import Any

from closedloop_sim import CompetitionTrack, SimulationResult


PALETTE = [
    "#0f766e",  # teal (winner / rank 1)
    "#2563eb",  # royal blue (rank 2)
    "#7c3aed",  # violet (rank 3)
    "#d97706",  # amber (rank 4)
    "#dc2626",  # crimson (rank 5 / oscillatory)
    "#0891b2",  # cyan
]


def _esc(text: Any) -> str:
    return html.escape(str(text), quote=True)


def _render_track_svg(track: CompetitionTrack, sweep: list[SimulationResult]) -> str:
    width, height = 920, 420
    pad_l, pad_r, pad_t, pad_b = 58, 42, 40, 46

    xs = [p.x for p in track.points]
    ys = [p.y for p in track.points]
    for cb in track.crossbars:
        xs.extend([cb.x1, cb.x2])
        ys.extend([cb.y1, cb.y2])
    for res in sweep:
        for s in res.samples:
            xs.append(s.x_m)
            ys.append(s.y_m)

    min_x, max_x = min(xs) - 0.12, max(xs) + 0.14
    min_y, max_y = min(ys) - 0.15, max(ys) + 0.15

    span_x = max(max_x - min_x, 1e-3)
    span_y = max(max_y - min_y, 1e-3)
    scale = min((width - pad_l - pad_r) / span_x, (height - pad_t - pad_b) / span_y)

    # Center viewport
    draw_w = span_x * scale
    draw_h = span_y * scale
    off_x = pad_l + (width - pad_l - pad_r - draw_w) * 0.5
    off_y = pad_t + (height - pad_t - pad_b - draw_h) * 0.5

    def sx(x: float) -> float:
        return off_x + (x - min_x) * scale

    def sy(y: float) -> float:
        return off_y + (max_y - y) * scale

    parts: list[str] = [
        f'<svg viewBox="0 0 {width} {height}" class="chart-svg" role="img" '
        f'aria-label="2D Track Blueprint and Vehicle Trajectories">',
        f'<rect x="0" y="0" width="{width}" height="{height}" rx="10" fill="#f8fafc" stroke="#cbd5e1"/>',
    ]

    # Blueprint grid (0.5m spacing)
    gx = math.floor(min_x * 2) / 2.0
    while gx <= max_x:
        px = sx(gx)
        parts.append(f'<line x1="{px:.1f}" y1="{pad_t}" x2="{px:.1f}" y2="{height - pad_b}" stroke="#e2e8f0" stroke-width="1"/>')
        parts.append(f'<text x="{px:.1f}" y="{height - 18}" text-anchor="middle" class="axis-tick">{gx:.1f}m</text>')
        gx += 0.5
    gy = math.floor(min_y * 2) / 2.0
    while gy <= max_y:
        py = sy(gy)
        parts.append(f'<line x1="{pad_l}" y1="{py:.1f}" x2="{width - pad_r}" y2="{py:.1f}" stroke="#e2e8f0" stroke-width="1"/>')
        parts.append(f'<text x="{pad_l - 8}" y="{py + 4:.1f}" text-anchor="end" class="axis-tick">{gy:.1f}m</text>')
        gy += 0.5

    # Track tape segments (visible = dark slate thick tape; invisible gap = dashed amber highlight)
    vis_run: list[str] = []
    gap_run: list[str] = []
    for pt in track.points:
        coord = f"{sx(pt.x):.1f},{sy(pt.y):.1f}"
        if pt.tape_visible:
            if gap_run:
                gap_run.append(coord)
                parts.append(
                    f'<polyline points="{" ".join(gap_run)}" fill="none" '
                    f'stroke="#f59e0b" stroke-width="6" stroke-dasharray="5,4"/>'
                )
                gap_run = []
            vis_run.append(coord)
        else:
            if vis_run:
                parts.append(
                    f'<polyline points="{" ".join(vis_run)}" fill="none" '
                    f'stroke="#334155" stroke-width="7" stroke-linecap="round" stroke-linejoin="round" opacity="0.32"/>'
                )
                gap_run.append(vis_run[-1])
                vis_run = []
            gap_run.append(coord)
    if vis_run:
        parts.append(
            f'<polyline points="{" ".join(vis_run)}" fill="none" '
            f'stroke="#334155" stroke-width="7" stroke-linecap="round" stroke-linejoin="round" opacity="0.32"/>'
        )
    if gap_run:
        parts.append(
            f'<polyline points="{" ".join(gap_run)}" fill="none" '
            f'stroke="#f59e0b" stroke-width="6" stroke-dasharray="5,4"/>'
        )

    # Crossbars
    for cb in track.crossbars:
        parts.append(
            f'<line x1="{sx(cb.x1):.1f}" y1="{sy(cb.y1):.1f}" '
            f'x2="{sx(cb.x2):.1f}" y2="{sy(cb.y2):.1f}" '
            f'stroke="#334155" stroke-width="6" opacity="0.32"/>'
        )

    # Voltage sag zone highlight along track
    for z in track.sag_zones:
        sag_pts = [f"{sx(p.x):.1f},{sy(p.y):.1f}" for p in track.points if z.s_start <= p.s <= z.s_end]
        if len(sag_pts) >= 2:
            parts.append(
                f'<polyline points="{" ".join(sag_pts)}" fill="none" '
                f'stroke="#ef4444" stroke-width="14" opacity="0.14" stroke-linecap="round"/>'
            )

    # Vehicle trajectories (draw worst first so rank 1 sits cleanly on top)
    for rank in range(len(sweep) - 1, -1, -1):
        res = sweep[rank]
        color = PALETTE[rank % len(PALETTE)]
        stroke_w = "2.6" if rank == 0 else "1.6"
        dash = "" if rank == 0 else ' stroke-dasharray="6,3"' if rank >= 3 else ""
        pts = " ".join(f"{sx(s.x_m):.1f},{sy(s.y_m):.1f}" for s in res.samples)
        if pts:
            parts.append(
                f'<polyline points="{pts}" fill="none" stroke="{color}" '
                f'stroke-width="{stroke_w}"{dash} opacity="0.92"/>'
            )

    # Element annotations
    annotations = [
        (0.42, 0.14, "① 直线加速"),
        (1.72, 0.25, "② 连续 S 弯"),
        (3.15, -0.32, "③ 十字交叉 (0xFFF)"),
        (3.50, 0.16, "④ 90° 直角弯"),
        (3.20, 0.85, "⑤ 短时丢线 + 压降扰动"),
    ]
    for ax, ay, text in annotations:
        px, py = sx(ax), sy(ay)
        parts.append(
            f'<g><rect x="{px - 62:.1f}" y="{py - 12:.1f}" width="124" height="20" rx="4" '
            f'fill="#ffffff" stroke="#94a3b8" opacity="0.92"/>'
            f'<text x="{px:.1f}" y="{py + 2:.1f}" text-anchor="middle" class="annot">{_esc(text)}</text></g>'
        )

    # Start & Finish markers
    p_start = track.points[0]
    p_end = track.points[-1]
    parts.append(
        f'<circle cx="{sx(p_start.x):.1f}" cy="{sy(p_start.y):.1f}" r="5.5" fill="#16a34a" stroke="#fff" stroke-width="1.5"/>'
        f'<text x="{sx(p_start.x) + 10:.1f}" y="{sy(p_start.y) - 10:.1f}" class="annot">START</text>'
    )
    parts.append(
        f'<circle cx="{sx(p_end.x):.1f}" cy="{sy(p_end.y):.1f}" r="5.5" fill="#dc2626" stroke="#fff" stroke-width="1.5"/>'
        f'<text x="{sx(p_end.x) - 48:.1f}" y="{sy(p_end.y) + 4:.1f}" class="annot">FINISH</text>'
    )

    # Legend bar
    lx = pad_l
    ly = 18
    for idx, res in enumerate(sweep):
        color = PALETTE[idx % len(PALETTE)]
        tag = f"#{idx + 1} {res.metrics.label}"
        parts.append(f'<line x1="{lx}" y1="{ly}" x2="{lx + 16}" y2="{ly}" stroke="{color}" stroke-width="3"/>')
        parts.append(f'<text x="{lx + 21}" y="{ly + 4}" class="legend-text">{_esc(tag)}</text>')
        lx += 165

    parts.append("</svg>")
    return "\n".join(parts)


def _render_error_curve_svg(sweep: list[SimulationResult]) -> str:
    width, height = 920, 270
    pad_l, pad_r, pad_t, pad_b = 58, 28, 34, 38

    max_t = max((r.samples[-1].t_s for r in sweep if r.samples), default=10.0)
    max_e = max(
        25.0,
        min(
            120.0,
            max((abs(s.lateral_err_mm) for r in sweep for s in r.samples), default=25.0) * 1.12,
        ),
    )

    def sx(t: float) -> float:
        return pad_l + (t / max(max_t, 1e-3)) * (width - pad_l - pad_r)

    def sy(e: float) -> float:
        clamped = max(-max_e, min(max_e, e))
        return pad_t + ((max_e - clamped) / (2.0 * max_e)) * (height - pad_t - pad_b)

    parts = [
        f'<svg viewBox="0 0 {width} {height}" class="chart-svg" role="img" '
        f'aria-label="Lateral Tracking Error Over Time">',
        f'<rect x="0" y="0" width="{width}" height="{height}" rx="10" fill="#f8fafc" stroke="#cbd5e1"/>',
    ]

    # Horizontal ticks & zero line
    for frac in (-1.0, -0.5, 0.0, 0.5, 1.0):
        val = frac * max_e
        py = sy(val)
        stroke = "#64748b" if frac == 0.0 else "#e2e8f0"
        sw = "1.3" if frac == 0.0 else "1"
        parts.append(f'<line x1="{pad_l}" y1="{py:.1f}" x2="{width - pad_r}" y2="{py:.1f}" stroke="{stroke}" stroke-width="{sw}"/>')
        parts.append(f'<text x="{pad_l - 8}" y="{py + 4:.1f}" text-anchor="end" class="axis-tick">{val:+.0f}mm</text>')

    # Time ticks
    t_step = 2.0 if max_t <= 22 else 4.0
    t_val = 0.0
    while t_val <= max_t + 0.01:
        px = sx(t_val)
        parts.append(f'<line x1="{px:.1f}" y1="{pad_t}" x2="{px:.1f}" y2="{height - pad_b}" stroke="#e2e8f0" stroke-width="1"/>')
        parts.append(f'<text x="{px:.1f}" y="{height - 14}" text-anchor="middle" class="axis-tick">{t_val:.0f}s</text>')
        t_val += t_step

    for rank in range(len(sweep) - 1, -1, -1):
        res = sweep[rank]
        color = PALETTE[rank % len(PALETTE)]
        sw = "2.2" if rank == 0 else "1.4"
        pts = " ".join(f"{sx(s.t_s):.1f},{sy(s.lateral_err_mm):.1f}" for s in res.samples)
        if pts:
            parts.append(f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="{sw}" opacity="0.9"/>')

    parts.append(f'<text x="{pad_l}" y="20" class="chart-title">横向跟踪误差曲线 e_lat(t) [mm]（越接近 0 越稳）</text>')
    parts.append("</svg>")
    return "\n".join(parts)


def _render_speed_curve_svg(best: SimulationResult) -> str:
    width, height = 920, 260
    pad_l, pad_r, pad_t, pad_b = 58, 28, 34, 38

    samples = best.samples
    max_t = samples[-1].t_s if samples else 10.0
    max_v = max(0.40, max((max(abs(s.left_vel_mps), abs(s.right_vel_mps)) for s in samples), default=0.40) * 1.15)
    min_v = min(-0.15, min((min(s.left_vel_mps, s.right_vel_mps) for s in samples), default=0.0) * 1.15)

    def sx(t: float) -> float:
        return pad_l + (t / max(max_t, 1e-3)) * (width - pad_l - pad_r)

    def sy(v: float) -> float:
        return pad_t + ((max_v - v) / max(max_v - min_v, 1e-3)) * (height - pad_t - pad_b)

    parts = [
        f'<svg viewBox="0 0 {width} {height}" class="chart-svg" role="img" '
        f'aria-label="Wheel Speed Profile and Voltage Sag Band">',
        f'<rect x="0" y="0" width="{width}" height="{height}" rx="10" fill="#f8fafc" stroke="#cbd5e1"/>',
    ]

    # Shade voltage sag intervals and 90 deg corner interval
    sag_ts = [s.t_s for s in samples if s.voltage_ratio < 0.95]
    if sag_ts:
        x1, x2 = sx(min(sag_ts)), sx(max(sag_ts))
        parts.append(
            f'<rect x="{x1:.1f}" y="{pad_t}" width="{max(2.0, x2 - x1):.1f}" '
            f'height="{height - pad_t - pad_b}" fill="#fee2e2" opacity="0.55"/>'
            f'<text x="{(x1 + x2) * 0.5:.1f}" y="{pad_t + 14}" text-anchor="middle" class="annot">压降扰动区</text>'
        )

    ra_ts = [s.t_s for s in samples if s.track_state == "RA"]
    if ra_ts:
        x1, x2 = sx(min(ra_ts)), sx(max(ra_ts))
        parts.append(
            f'<rect x="{x1:.1f}" y="{pad_t}" width="{max(2.0, x2 - x1):.1f}" '
            f'height="{height - pad_t - pad_b}" fill="#dbeafe" opacity="0.6"/>'
            f'<text x="{(x1 + x2) * 0.5:.1f}" y="{pad_t + 14}" text-anchor="middle" class="annot">90°直角弯状态机</text>'
        )

    # Y ticks
    for v_tick in (-0.1, 0.0, 0.1, 0.2, 0.3, 0.4):
        if min_v <= v_tick <= max_v:
            py = sy(v_tick)
            stroke = "#64748b" if v_tick == 0.0 else "#e2e8f0"
            parts.append(f'<line x1="{pad_l}" y1="{py:.1f}" x2="{width - pad_r}" y2="{py:.1f}" stroke="{stroke}" stroke-width="1"/>')
            parts.append(f'<text x="{pad_l - 8}" y="{py + 4:.1f}" text-anchor="end" class="axis-tick">{v_tick:.2f}m/s</text>')

    # X ticks
    t_step = 2.0 if max_t <= 22 else 4.0
    t_val = 0.0
    while t_val <= max_t + 0.01:
        px = sx(t_val)
        parts.append(f'<text x="{px:.1f}" y="{height - 14}" text-anchor="middle" class="axis-tick">{t_val:.0f}s</text>')
        t_val += t_step

    left_pts = " ".join(f"{sx(s.t_s):.1f},{sy(s.left_vel_mps):.1f}" for s in samples)
    right_pts = " ".join(f"{sx(s.t_s):.1f},{sy(s.right_vel_mps):.1f}" for s in samples)
    if left_pts:
        parts.append(f'<polyline points="{left_pts}" fill="none" stroke="#0f766e" stroke-width="2.0"/>')
    if right_pts:
        parts.append(f'<polyline points="{right_pts}" fill="none" stroke="#2563eb" stroke-width="1.8" stroke-dasharray="5,3"/>')

    parts.append(
        f'<text x="{pad_l}" y="20" class="chart-title">'
        f'最优参数（{_esc(best.metrics.label)}）左右轮速曲线 — 实线左轮 / 虚线右轮</text>'
    )
    parts.append("</svg>")
    return "\n".join(parts)


import math  # noqa: E402


def render_closedloop_html(
    track: CompetitionTrack,
    sweep: list[SimulationResult],
    fault_matrix: list[dict[str, Any]],
) -> str:
    """Render a zero-CDN standalone offline HTML+SVG evaluation report."""
    best = sweep[0]
    fw_default = next((r for r in sweep if r.metrics.label == "firmware_default"), sweep[0])
    fault_pass = sum(1 for row in fault_matrix if row["passed"])

    rmse_delta_pct = 0.0
    if fw_default.metrics.lateral_rmse_mm > 0:
        rmse_delta_pct = (
            (fw_default.metrics.lateral_rmse_mm - best.metrics.lateral_rmse_mm)
            / fw_default.metrics.lateral_rmse_mm
            * 100.0
        )

    sweep_rows_html = []
    for idx, res in enumerate(sweep):
        m = res.metrics
        p = m.params
        badge = '<span class="badge ok">PASS</span>' if m.completed else f'<span class="badge fail">{_esc(m.abort_reason or "FAIL")}</span>'
        c90 = f"{m.corner_90_time_s:.2f} s" if m.corner_90_time_s is not None else "N/A"
        row_cls = ' class="winner-row"' if idx == 0 else ""
        sweep_rows_html.append(
            f"<tr{row_cls}>"
            f"<td>#{idx + 1}</td>"
            f"<td><strong>{_esc(m.label)}</strong></td>"
            f"<td>{p['KP']:.1f} / {p['KD']:.1f} / {p['GDAMP']:.2f}</td>"
            f"<td>{int(p['VSTR'])} / {int(p['VCUR'])}</td>"
            f"<td>{m.lateral_rmse_mm:.2f}</td>"
            f"<td>{m.max_deviation_mm:.2f}</td>"
            f"<td>{m.lap_time_s:.2f}</td>"
            f"<td>{c90}</td>"
            f"<td>{m.line_loss_recovery_rate * 100:.0f}% ({m.line_loss_recovered}/{m.line_loss_events})</td>"
            f"<td>{m.steering_chatter:.2f}</td>"
            f"<td>{m.voltage_sag_speed_drop_pct:.1f}%</td>"
            f"<td>{badge}</td>"
            f"<td><strong>{m.composite_score:.2f}</strong></td>"
            f"</tr>"
        )

    fault_rows_html = []
    for row in fault_matrix:
        badge = '<span class="badge ok">PASS</span>' if row["passed"] else '<span class="badge fail">FAIL</span>'
        lat = f"{row['brake_latency_ms']} ms" if row["brake_latency_ms"] is not None else "-"
        fault_rows_html.append(
            "<tr>"
            f"<td><code>{_esc(row['scenario'])}</code></td>"
            f"<td>{_esc(row['description'])}</td>"
            f"<td><code>{_esc(row['safety_state'])}</code> / <code>{_esc(row['safety_fault'])}</code></td>"
            f"<td>{lat}</td>"
            f"<td><code>{row['final_pwm'][0]}, {row['final_pwm'][1]}</code></td>"
            f"<td>{badge}</td>"
            "</tr>"
        )

    track_svg = _render_track_svg(track, sweep)
    error_svg = _render_error_curve_svg(sweep)
    speed_svg = _render_speed_curve_svg(best)

    return f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width, initial-scale=1"/>
<title>Mspm0_Track_Car · 2D 闭环动力学仿真与 PID 离线调参报告</title>
<style>
  :root {{
    --bg: #f1f5f9;
    --card: #ffffff;
    --ink: #0f172a;
    --muted: #475569;
    --border: #cbd5e1;
    --accent: #0f766e;
    --ok-bg: #dcfce7;
    --ok-fg: #166534;
    --fail-bg: #fee2e2;
    --fail-fg: #991b1b;
  }}
  * {{ box-sizing: border-box; }}
  body {{
    margin: 0;
    padding: 24px;
    background: var(--bg);
    color: var(--ink);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", "PingFang SC", "Microsoft YaHei", sans-serif;
    line-height: 1.5;
  }}
  .wrap {{ max-width: 1040px; margin: 0 auto; }}
  header {{
    background: #0f172a;
    color: #f8fafc;
    padding: 22px 26px;
    border-radius: 12px;
    margin-bottom: 18px;
  }}
  header h1 {{ margin: 0 0 6px 0; font-size: 21px; }}
  header p {{ margin: 0; color: #cbd5e1; font-size: 13px; }}
  .kpi-grid {{
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(180px, 1fr));
    gap: 12px;
    margin-bottom: 18px;
  }}
  .kpi {{
    background: var(--card);
    border: 1px solid var(--border);
    border-radius: 10px;
    padding: 14px 16px;
  }}
  .kpi .label {{ font-size: 12px; color: var(--muted); }}
  .kpi .val {{ font-size: 22px; font-weight: 700; color: var(--accent); margin-top: 4px; }}
  .kpi .sub {{ font-size: 11px; color: var(--muted); margin-top: 2px; }}
  section {{
    background: var(--card);
    border: 1px solid var(--border);
    border-radius: 12px;
    padding: 18px 20px;
    margin-bottom: 18px;
  }}
  section h2 {{ margin: 0 0 12px 0; font-size: 16px; }}
  .chart-svg {{ width: 100%; height: auto; display: block; }}
  .axis-tick {{ font-size: 10.5px; fill: #475569; }}
  .legend-text {{ font-size: 11px; fill: #0f172a; font-weight: 600; }}
  .annot {{ font-size: 10.5px; fill: #1e293b; font-weight: 600; }}
  .chart-title {{ font-size: 12.5px; fill: #0f172a; font-weight: 700; }}
  table {{ width: 100%; border-collapse: collapse; font-size: 12.5px; }}
  th, td {{ border-bottom: 1px solid #e2e8f0; padding: 8px 10px; text-align: left; }}
  th {{ background: #f8fafc; color: #334155; font-weight: 600; }}
  .winner-row {{ background: #f0fdfa; }}
  .badge {{
    display: inline-block;
    padding: 2px 8px;
    border-radius: 999px;
    font-size: 11px;
    font-weight: 700;
  }}
  .badge.ok {{ background: var(--ok-bg); color: var(--ok-fg); }}
  .badge.fail {{ background: var(--fail-bg); color: var(--fail-fg); }}
  code {{
    background: #f1f5f9;
    padding: 1px 5px;
    border-radius: 4px;
    font-family: Consolas, "Courier New", monospace;
    font-size: 11.5px;
  }}
  footer {{ text-align: center; font-size: 11.5px; color: var(--muted); margin-top: 12px; }}
</style>
</head>
<body>
<div class="wrap">
  <header>
    <h1>Mspm0_Track_Car · 2D 闭环动力学仿真与 PID 离线调参报告</h1>
    <p>5 ms 控制节拍 · 12 路数字灰度 10 ms 帧率 · 差速双轮动力学 · 固件安全状态机对齐（零 CDN 离线版）</p>
  </header>

  <div class="kpi-grid">
    <div class="kpi">
      <div class="label">最优参数档位</div>
      <div class="val">{_esc(best.metrics.label)}</div>
      <div class="sub">KP={best.metrics.params['KP']:.1f}, KD={best.metrics.params['KD']:.1f}, GDAMP={best.metrics.params['GDAMP']:.2f}</div>
    </div>
    <div class="kpi">
      <div class="label">横向误差 RMSE</div>
      <div class="val">{best.metrics.lateral_rmse_mm:.2f} mm</div>
      <div class="sub">较固件默认变化 {rmse_delta_pct:+.1f}% · 最大偏离 {best.metrics.max_deviation_mm:.1f} mm</div>
    </div>
    <div class="kpi">
      <div class="label">90° 直角弯过弯耗时</div>
      <div class="val">{f"{best.metrics.corner_90_time_s:.2f} s" if best.metrics.corner_90_time_s is not None else "N/A"}</div>
      <div class="sub">APPROACH → STOP → PIVOT → CAPTURE</div>
    </div>
    <div class="kpi">
      <div class="label">丢线恢复率 &amp; 十字抗扰</div>
      <div class="val">{best.metrics.line_loss_recovery_rate * 100:.0f}%</div>
      <div class="sub">十字全黑免疫：{'通过' if best.metrics.cross_passed_cleanly else '未触发'}</div>
    </div>
    <div class="kpi">
      <div class="label">安全闸门故障注入</div>
      <div class="val">{fault_pass} / {len(fault_matrix)}</div>
      <div class="sub">未授权锁死 / 断帧 / 丢线超时 / IMU / 偏航保护</div>
    </div>
  </div>

  <section>
    <h2>1. 2D 赛道蓝图与多组 PID 真实闭环轨迹叠加</h2>
    {track_svg}
  </section>

  <section>
    <h2>2. 横向跟踪误差曲线 e_lat(t)</h2>
    {error_svg}
  </section>

  <section>
    <h2>3. 最优参数左右轮速与压降补偿剖面</h2>
    {speed_svg}
  </section>

  <section>
    <h2>4. 多组 PID 参数批量扫参对比表</h2>
    <table>
      <thead>
        <tr>
          <th>排名</th>
          <th>候选档位</th>
          <th>KP / KD / GDAMP</th>
          <th>VSTR / VCUR</th>
          <th>RMSE (mm)</th>
          <th>最大偏离 (mm)</th>
          <th>完赛 (s)</th>
          <th>90°弯 (s)</th>
          <th>丢线恢复</th>
          <th>转向抖动</th>
          <th>压降速降</th>
          <th>结论</th>
          <th>综合分</th>
        </tr>
      </thead>
      <tbody>
        {"".join(sweep_rows_html)}
      </tbody>
    </table>
  </section>

  <section>
    <h2>5. 固件安全闸门与故障注入闭环验证</h2>
    <table>
      <thead>
        <tr>
          <th>故障注入场景</th>
          <th>注入条件说明</th>
          <th>最终安全状态 / 故障码</th>
          <th>制动响应时延</th>
          <th>终态 PWM (L, R)</th>
          <th>判定</th>
        </tr>
      </thead>
      <tbody>
        {"".join(fault_rows_html)}
      </tbody>
    </table>
  </section>

  <footer>
    Mspm0_Track_Car Offline Closed-Loop Verification Suite · Pure Python + Inline SVG · Zero External CDN
  </footer>
</div>
</body>
</html>
"""
