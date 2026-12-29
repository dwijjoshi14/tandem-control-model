"""Stage 5: draw the figures in docs/figures from the model, with no libraries.

Three panels, one file:

1. The 0.2 rad position step, design gains and the twin's own gains, with the
   Xcos diagram's own samples on top of the Python curve it is compared with.
2. What the transport delay costs, in whole control windows, for both gain sets:
   the time to settle, and where the step stops settling at all.
3. The current loop's bandwidth at 3 windows of delay, with the speed and
   position gains unchanged, which is the check on which loop turns first.

The SVG is written by hand because this project is standard library only and the
figure has to be regenerable on a machine with nothing installed. The numbers in
the panels are computed here, not typed in, so the picture cannot disagree with
the model. CI regenerates the file and fails if it differs from the commit.

Nothing here is a measurement of a motor. The figure says so on its face.

usage:
    python3 tools/make_figures.py [--out docs/figures/step_response.svg]
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from model.control import CascadeGains, CascadeLoop, Sample  # noqa: E402
from model.plant import load_params  # noqa: E402

STEP_RAD = 0.2
DURATION_S = 0.6
LOG_S = 2e-4
WINDOW_S = 5e-5
# Settled means inside the 2 percent band for the last 100 ms, so a limit cycle
# that crosses the band on its last sample does not count.
HOLD_S = 0.1
DEFAULT_OUT = ROOT / "docs" / "figures" / "step_response.svg"

INK = "#1b1b1b"
MUTED = "#5d5d5d"
GRID = "#dcdcdc"
BLUE = "#1f4e79"
ORANGE = "#c55a11"
RED = "#a1121b"
FONT = "DejaVu Sans, Helvetica, Arial, sans-serif"


def esc(text: str) -> str:
    return text.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def measure(trace: list[Sample]) -> dict[str, float]:
    peak = max(s.theta_rad for s in trace)
    band = 0.02 * STEP_RAD
    outside = [s.time_s for s in trace if abs(s.theta_rad - STEP_RAD) > band]
    settled = max(outside) if outside else 0.0
    return {
        "overshoot_pct": (peak - STEP_RAD) / STEP_RAD * 100.0,
        "settled_ms": settled * 1e3,
        "settled": settled <= DURATION_S - HOLD_S,
        "peak_iq_a": max(abs(s.iq_a) for s in trace),
        "peak_voltage_v": max(math.hypot(s.voltage_d_v, s.voltage_q_v) for s in trace),
    }


class Panel:
    """One plot area, in data units, with its own ticks."""

    def __init__(self, px0: float, py0: float, px1: float, py1: float) -> None:
        self.px0, self.py0, self.px1, self.py1 = px0, py0, px1, py1

    def scale(self, x0: float, x1: float, y0: float, y1: float) -> None:
        self.x0, self.x1, self.y0, self.y1 = x0, x1, y0, y1

    def x(self, value: float) -> float:
        return self.px0 + (value - self.x0) / (self.x1 - self.x0) * (self.px1 - self.px0)

    def y(self, value: float) -> float:
        return self.py1 - (value - self.y0) / (self.y1 - self.y0) * (self.py1 - self.py0)


class Canvas:
    def __init__(self, width: int, height: int) -> None:
        self.width, self.height = width, height
        self.parts: list[str] = []

    def text(self, x: float, y: float, body: str, size: float = 12,
             anchor: str = "start", fill: str = INK, weight: str = "normal",
             rotate: float | None = None) -> None:
        extra = f' transform="rotate({rotate:.0f} {x:.1f} {y:.1f})"' if rotate else ""
        self.parts.append(
            f'<text x="{x:.1f}" y="{y:.1f}" font-family="{FONT}" font-size="{size:.1f}" '
            f'fill="{fill}" text-anchor="{anchor}" font-weight="{weight}"{extra}>{esc(body)}</text>')

    def line(self, x0: float, y0: float, x1: float, y1: float,
             stroke: str = INK, width: float = 1.0, dash: str | None = None) -> None:
        extra = f' stroke-dasharray="{dash}"' if dash else ""
        self.parts.append(
            f'<line x1="{x0:.1f}" y1="{y0:.1f}" x2="{x1:.1f}" y2="{y1:.1f}" '
            f'stroke="{stroke}" stroke-width="{width:.1f}"{extra}/>')

    def path(self, points: list[tuple[float, float]], stroke: str, width: float = 1.8,
             dash: str | None = None, fill: str = "none") -> None:
        if len(points) < 2:
            return
        # Whole pixels: the file is read by a browser that draws at 1x, and
        # rounding halves its size for nothing anyone can see.
        body = " ".join(f"{'M' if i == 0 else 'L'}{x:.0f} {y:.0f}"
                        for i, (x, y) in enumerate(points))
        extra = f' stroke-dasharray="{dash}"' if dash else ""
        self.parts.append(f'<path d="{body}" fill="{fill}" stroke="{stroke}" '
                          f'stroke-width="{width:.1f}" stroke-linejoin="round"{extra}/>')

    def dot(self, x: float, y: float, r: float = 2.0, fill: str = INK) -> None:
        self.parts.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r:.1f}" fill="{fill}"/>')

    def bar(self, x: float, y: float, w: float, h: float, fill: str,
            stroke: str = "none") -> None:
        self.parts.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" '
                          f'height="{h:.1f}" fill="{fill}" stroke="{stroke}"/>')

    def cross(self, x: float, y: float, size: float, colour: str) -> None:
        self.line(x - size, y - size, x + size, y + size, colour, 1.7)
        self.line(x - size, y + size, x + size, y - size, colour, 1.7)

    def frame(self) -> None:
        self.parts.append(
            f'<rect x="0.5" y="0.5" width="{self.width - 1}" height="{self.height - 1}" '
            f'fill="#ffffff" stroke="{GRID}"/>')

    def svg(self) -> str:
        return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{self.width}" '
                f'height="{self.height}" viewBox="0 0 {self.width} {self.height}">\n'
                + "\n".join(self.parts) + "\n</svg>\n")


def axes(canvas: Canvas, panel: Panel, xticks: list[float], yticks: list[float],
         xtick_labels: list[str], ytick_labels: list[str],
         xlabel: str, ylabel: str) -> None:
    canvas.line(panel.px0, panel.py0, panel.px0, panel.py1, INK, 1.2)
    canvas.line(panel.px0, panel.py1, panel.px1, panel.py1, INK, 1.2)
    for value, label in zip(xticks, xtick_labels):
        x = panel.x(value)
        canvas.line(x, panel.py1, x, panel.py1 + 4, INK, 1.0)
        canvas.line(x, panel.py0, x, panel.py1, GRID, 0.8)
        canvas.text(x, panel.py1 + 16, label, 11, "middle", MUTED)
    for value, label in zip(yticks, ytick_labels):
        y = panel.y(value)
        canvas.line(panel.px0 - 4, y, panel.px0, y, INK, 1.0)
        canvas.line(panel.px0, y, panel.px1, y, GRID, 0.8)
        canvas.text(panel.px0 - 8, y + 4, label, 11, "end", MUTED)
    canvas.text((panel.px0 + panel.px1) / 2, panel.py1 + 36, xlabel, 11.5, "middle", INK)
    canvas.text(panel.px0 - 50, (panel.py0 + panel.py1) / 2, ylabel, 11.5, "middle", INK,
                rotate=-90)


def design_trace(params, gains, delay_s: float = WINDOW_S) -> list[Sample]:
    return CascadeLoop(params, gains, transport_delay_s=delay_s).run(
        STEP_RAD, DURATION_S, LOG_S)


def xcos_rows(path: Path) -> list[dict[str, float]]:
    with path.open(newline="", encoding="utf-8") as handle:
        return [{key: float(value) for key, value in row.items()}
                for row in csv.DictReader(handle)]


def build_svg(params) -> tuple[str, dict[str, float]]:
    design = CascadeGains.from_design(params)
    twin = CascadeGains.from_twin(params)
    design_trace_rows = design_trace(params, design)
    twin_trace_rows = design_trace(params, twin)
    diagram = xcos_rows(ROOT / "data" / "xcos_step.csv")
    diagram_twin = xcos_rows(ROOT / "data" / "xcos_step_twin.csv")

    canvas = Canvas(980, 720)
    canvas.frame()
    canvas.text(40, 40, "Tandem joint control model: the 0.2 rad position step, stage 5", 17, "start", INK, "bold")
    canvas.text(40, 60, "Same four equations in Python and in Xcos. Simulation of a model, not a measurement of a motor.",
                11.5, "start", MUTED)

    # ---------------------------------------------------------- panel 1: step
    p1 = Panel(90, 110, 600, 330)
    p1.scale(0.0, 0.15, 0.0, 0.21)
    canvas.text(90, 100, "position (rad) against time", 12, "start", INK, "bold")
    axes(canvas, p1, [0.0, 0.025, 0.05, 0.075, 0.1, 0.125, 0.15],
         [0.0, 0.05, 0.1, 0.15, 0.2],
         ["0", "25", "50", "75", "100", "125", "150"],
         ["0", "0.05", "0.10", "0.15", "0.20"], "time (ms)", "position (rad)")
    canvas.line(p1.px0, p1.y(STEP_RAD), p1.px1, p1.y(STEP_RAD), MUTED, 1.0, "4 4")
    canvas.line(p1.px0, p1.y(STEP_RAD * 0.98), p1.px1, p1.y(STEP_RAD * 0.98), GRID, 1.0, "2 4")
    canvas.line(p1.px0, p1.y(STEP_RAD * 1.02), p1.px1, p1.y(STEP_RAD * 1.02), GRID, 1.0, "2 4")
    canvas.text(p1.px1 - 4, p1.y(STEP_RAD) - 6, "reference, and the 2 percent band",
                10, "end", MUTED)

    def curve(trace: list[Sample], colour: str, width: float) -> None:
        # Every fifth 0.2 ms sample: one point per millisecond, smooth at this
        # scale, and the SVG stays small enough to read.
        canvas.path([(p1.x(s.time_s), p1.y(s.theta_rad)) for s in trace[::5]
                     if s.time_s <= 0.15], colour, width)

    curve(design_trace_rows, BLUE, 2.0)
    curve(twin_trace_rows, ORANGE, 1.6)
    for row in diagram:
        if row["time_s"] <= 0.15:
            canvas.dot(p1.x(row["time_s"]), p1.y(row["theta_rad"]), 2.4, BLUE)
    for row in diagram_twin:
        if row["time_s"] <= 0.15:
            canvas.dot(p1.x(row["time_s"]), p1.y(row["theta_rad"]), 2.4, ORANGE)

    # Legend in the empty corner of the panel, under the settled part of the step.
    legend_x = p1.x(0.085)
    canvas.bar(legend_x - 8, p1.y(0.122), p1.px1 - 6 - (legend_x - 8),
               p1.y(0.030) - p1.y(0.122), "#ffffff", GRID)
    for row, (colour, width, label) in enumerate(((BLUE, 2.0, "design gains, Python"),
                                                 (ORANGE, 1.8, "twin gains, Python"),
                                                 (MUTED, None, "Xcos diagram, one dot per 5 ms"))):
        y = p1.y(0.104) + row * 26
        if width is None:
            canvas.dot(legend_x + 12, y, 2.4, colour)
        else:
            canvas.line(legend_x, y, legend_x + 24, y, colour, width)
        canvas.text(legend_x + 32, y + 4, label, 10.5, "start", INK)

    design_m = measure(design_trace_rows)
    twin_m = measure(twin_trace_rows)
    canvas.text(620, 128, "both curves from `python3 tools/run_closed_loop.py`", 10.5, "start", MUTED)
    canvas.text(620, 156, "design gains", 11.5, "start", BLUE, "bold")
    canvas.text(620, 176, f"overshoot {design_m['overshoot_pct']:.2f} pct", 11, "start", INK)
    canvas.text(620, 194, f"settled {design_m['settled_ms']:.1f} ms", 11, "start", INK)
    canvas.text(620, 212, f"peak iq {design_m['peak_iq_a']:.3f} A", 11, "start", INK)
    canvas.text(620, 230, f"peak v {design_m['peak_voltage_v']:.3f} V", 11, "start", INK)
    canvas.text(620, 258, "twin gains", 11.5, "start", ORANGE, "bold")
    canvas.text(620, 278, f"overshoot {twin_m['overshoot_pct']:.2f} pct", 11, "start", INK)
    canvas.text(620, 296, f"settled {twin_m['settled_ms']:.1f} ms", 11, "start", INK)
    canvas.text(620, 314, f"peak iq {twin_m['peak_iq_a']:.3f} A", 11, "start", INK)
    canvas.text(620, 332, f"peak v {twin_m['peak_voltage_v']:.3f} V", 11, "start", INK)

    # -------------------------------------------------------- panel 2: delay
    windows = [0, 1, 2, 3, 4, 5, 6]
    design_settle = []
    twin_settle = []
    for count in windows:
        design_m_w = measure(design_trace(params, design, count * WINDOW_S))
        twin_m_w = measure(design_trace(params, twin, count * WINDOW_S))
        design_settle.append(design_m_w["settled_ms"] if design_m_w["settled"] else None)
        twin_settle.append(twin_m_w["settled_ms"] if twin_m_w["settled"] else None)

    p2 = Panel(90, 410, 470, 610)
    top = 45.0
    p2.scale(-0.3, 6.3, 0.0, top)
    canvas.text(90, 400, "what the delay costs: time to settle", 12, "start", INK, "bold")
    axes(canvas, p2, [0, 1, 2, 3, 4, 5, 6], [0, 10, 20, 30, 40],
         ["0", "1", "2", "3", "4", "5", "6"], ["0", "10", "20", "30", "40"],
         "delay (control windows of 50 us)", "settled to 2 percent (ms)")

    for values, colour in ((design_settle, BLUE), (twin_settle, ORANGE)):
        canvas.path([(p2.x(w), p2.y(v)) for w, v in zip(windows, values) if v is not None],
                    colour, 1.8)
        for w, v in zip(windows, values):
            if v is None:
                canvas.cross(p2.x(w), p2.py1 - 1, 4.0, colour)
            else:
                canvas.dot(p2.x(w), p2.y(v), 2.6, colour)
    design_held = max(w for w, v in zip(windows, design_settle) if v is not None)
    twin_held = max(w for w, v in zip(windows, twin_settle) if v is not None)
    legend_y = p2.py0 + 14
    canvas.line(p2.px0 + 6, legend_y, p2.px0 + 26, legend_y, BLUE, 1.8)
    canvas.text(p2.px0 + 31, legend_y + 4, "design", 10, "start", INK)
    canvas.line(p2.px0 + 82, legend_y, p2.px0 + 102, legend_y, ORANGE, 1.8)
    canvas.text(p2.px0 + 107, legend_y + 4, "twin", 10, "start", INK)
    canvas.cross(p2.px0 + 150, legend_y, 3.6, MUTED)
    canvas.text(p2.px0 + 159, legend_y + 4, "never settles", 10, "start", MUTED)
    canvas.text(p2.px0 + 6, p2.py0 + 32,
                f"design holds {design_held} windows, twin holds {twin_held}",
                10, "start", MUTED)

    # ---------------------------------------------------- panel 3: bandwidth
    bandwidths = [300, 600, 900, 1200, 1500]
    settle_bw = []
    for hz in bandwidths:
        gains = CascadeGains.from_design(params, current_bandwidth_hz=float(hz))
        m = measure(design_trace(params, gains, 3 * WINDOW_S))
        settle_bw.append(m["settled_ms"] if m["settled"] else None)

    p3 = Panel(575, 410, 930, 610)
    p3.scale(0.0, 5.0, 0.0, top)
    canvas.text(575, 400, "which loop turns: current bandwidth at 3 windows", 12, "start", INK, "bold")
    axes(canvas, p3, [0.5, 1.5, 2.5, 3.5, 4.5], [0, 10, 20, 30, 40],
         ["300", "600", "900", "1200", "1500"], ["0", "10", "20", "30", "40"],
         "current loop crossover (Hz), speed and position unchanged",
         "settled to 2 percent (ms)")
    for index, (hz, value) in enumerate(zip(bandwidths, settle_bw)):
        left = p3.x(index + 0.55)
        right = p3.x(index + 1.45)
        if value is None:
            canvas.bar(left, p3.y(top) + 2, right - left, p3.py1 - p3.y(top) - 2, "#f2c9c9")
            canvas.text((left + right) / 2, p3.y(top) + 18, "never", 10.5, "middle", RED)
        else:
            canvas.bar(left, p3.y(value), right - left, p3.py1 - p3.y(value), BLUE)
            canvas.text((left + right) / 2, p3.y(value) - 6, f"{value:.1f}", 10, "middle", INK)
    canvas.text(p3.px0 + 6, p3.py0 + 12, "delay 150 us, speed and position gains at design",
                10, "start", MUTED)

    canvas.text(40, 668, "Sources: model/control.py, xcos/build_tandem_joint.sce, data/xcos_step.csv, "
                         "data/xcos_step_twin.csv.", 10.5, "start", MUTED)
    canvas.text(40, 686, "Gains: design formula and firmware/src/firmware.c. Limits: 6 A, bus/sqrt(3) = 20.78 V. "
                         "Nothing here has touched a motor.", 10.5, "start", MUTED)
    canvas.text(40, 704, "Regenerate with `python3 tools/make_figures.py`. The SVG is stdlib output, not a screenshot.",
                10.5, "start", MUTED)

    summary = {
        "design_overshoot_pct": design_m["overshoot_pct"],
        "design_settled_ms": design_m["settled_ms"],
        "twin_overshoot_pct": twin_m["overshoot_pct"],
        "twin_settled_ms": twin_m["settled_ms"],
        "design_windows_held": float(design_held),
        "twin_windows_held": float(twin_held),
    }
    return canvas.svg(), summary


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = parser.parse_args(argv)

    svg, summary = build_svg(load_params())
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(svg, encoding="utf-8")
    print(f"wrote {args.out.relative_to(ROOT)} ({len(svg)} bytes)")
    for key, value in summary.items():
        print(f"  {key:<22} {value:.3f}" if isinstance(value, float) else f"  {key} {value}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
