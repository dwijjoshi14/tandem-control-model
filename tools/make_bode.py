"""Bode plot of the current loop, standard library only like make_figures.py.

Open loop for one axis, from model/control.py and params/joint.json:

    L(s) = (kp + ki/s) / (R + sL) * exp(-s * 50 us)

The PI zero sits on the winding pole for both gain sets, so without the delay
this is wc/s and the phase is -90 degrees everywhere. The 50 us transport
delay is what eats the margin at crossover, which is the point of the plot:
design gains cross at 1.5 kHz with about 63 degrees left, the twin's at
1.0 kHz with about 72 degrees left (tools/delay_margin.py checks the same
numbers in the time domain). Simulation of a model, not a motor measurement.

usage:
    python3 tools/make_bode.py [--out docs/figures/current_loop_bode.svg]
"""
from __future__ import annotations

import argparse
import cmath
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from model.control import TRANSPORT_DELAY_S, CascadeGains  # noqa: E402
from model.plant import load_params  # noqa: E402

DEFAULT_OUT = ROOT / "docs" / "figures" / "current_loop_bode.svg"
INK, MUTED, GRID = "#1b1b1b", "#5d5d5d", "#dcdcdc"
BLUE, ORANGE = "#1f4e79", "#c55a11"
FONT = "DejaVu Sans, Helvetica, Arial, sans-serif"


def open_loop(params, gains, freq_hz: float, delay_s: float = TRANSPORT_DELAY_S) -> complex:
    s = 2j * math.pi * freq_hz
    pi = gains.current_kp_v_per_a + gains.current_ki_v_per_a_s / s
    winding = params.resistance_phase_ohm + s * params.inductance_phase_h
    return pi / winding * cmath.exp(-s * delay_s)


def crossover(params, gains) -> tuple[float, float]:
    """Frequency where |L| = 1 (bisection on log f) and the phase margin there."""
    lo, hi = 1.0, 20000.0
    for _ in range(80):
        mid = math.sqrt(lo * hi)
        if abs(open_loop(params, gains, mid)) > 1.0:
            lo = mid
        else:
            hi = mid
    f = math.sqrt(lo * hi)
    phase_deg = math.degrees(cmath.phase(open_loop(params, gains, f)))
    return f, 180.0 + phase_deg


def build_svg(params) -> tuple[str, dict[str, float]]:
    sets = [("design gains", CascadeGains.from_design(params), BLUE),
            ("twin gains", CascadeGains.from_twin(params), ORANGE)]
    freqs = [10 ** (1.0 + 3.3 * i / 240) for i in range(241)]  # 10 Hz to ~20 kHz
    parts = [f'<svg xmlns="http://www.w3.org/2000/svg" width="980" height="560" '
             f'viewBox="0 0 980 560">',
             f'<rect x="0.5" y="0.5" width="979" height="559" fill="#ffffff" stroke="{GRID}"/>']

    def text(x, y, body, size=11, anchor="start", fill=INK, weight="normal"):
        parts.append(f'<text x="{x:.0f}" y="{y:.0f}" font-family="{FONT}" font-size="{size}" '
                     f'fill="{fill}" text-anchor="{anchor}" font-weight="{weight}">{body}</text>')

    text(40, 36, "Current loop open loop: (kp + ki/s) / (R + sL), with the 50 us delay",
         16, weight="bold")
    text(40, 56, "Gains and winding values from model/control.py and params/joint.json. "
                 "Simulation, not a measurement.", 11.5, fill=MUTED)

    # panel geometry: x is log10(f), two stacked panels
    px0, px1 = 90, 700
    panels = [(90, 250, 60, -60, "magnitude (dB)"), (310, 470, 0, -180, "phase (deg)")]

    def x_of(f):
        return px0 + (math.log10(f) - 1.0) / 3.3 * (px1 - px0)

    summary = {}
    for py0, py1, top, bottom, ylabel in panels:
        def y_of(v, py0=py0, py1=py1, top=top, bottom=bottom):
            return py0 + (top - v) / (top - bottom) * (py1 - py0)
        for f in (10, 100, 1000, 10000):
            parts.append(f'<line x1="{x_of(f):.0f}" y1="{py0}" x2="{x_of(f):.0f}" y2="{py1}" '
                         f'stroke="{GRID}"/>')
            if py1 == 470:
                text(x_of(f), py1 + 18, f"{f:g}", 11, "middle", MUTED)
        step = 20 if top == 60 else 45
        v = bottom
        while v <= top:
            parts.append(f'<line x1="{px0}" y1="{y_of(v):.0f}" x2="{px1}" y2="{y_of(v):.0f}" '
                         f'stroke="{GRID}"/>')
            text(px0 - 8, y_of(v) + 4, f"{v:g}", 11, "end", MUTED)
            v += step
        parts.append(f'<line x1="{px0}" y1="{py0}" x2="{px0}" y2="{py1}" stroke="{INK}"/>')
        parts.append(f'<line x1="{px0}" y1="{py1}" x2="{px1}" y2="{py1}" stroke="{INK}"/>')
        text(28, (py0 + py1) / 2, ylabel, 11.5, "middle")
        if top == 60:
            parts.append(f'<line x1="{px0}" y1="{y_of(0):.0f}" x2="{px1}" y2="{y_of(0):.0f}" '
                         f'stroke="{MUTED}" stroke-dasharray="4 4"/>')

    for name, gains, colour in sets:
        fc, margin = crossover(params, gains)
        summary[name.split()[0] + "_crossover_hz"] = fc
        summary[name.split()[0] + "_phase_margin_deg"] = margin
        for py0, py1, top, bottom, _ in panels:
            def y_of(v, py0=py0, py1=py1, top=top, bottom=bottom):
                return py0 + (top - v) / (top - bottom) * (py1 - py0)
            pts = []
            for f in freqs:
                val = open_loop(params, gains, f)
                yv = 20 * math.log10(abs(val)) if top == 60 else math.degrees(cmath.phase(val))
                yv = max(bottom, min(top, yv))
                pts.append(f"{x_of(f):.0f} {y_of(yv):.0f}")
            parts.append(f'<polyline points="{" ".join(pts)}" fill="none" '
                         f'stroke="{colour}" stroke-width="1.8"/>')
            parts.append(f'<line x1="{x_of(fc):.0f}" y1="{py0}" x2="{x_of(fc):.0f}" y2="{py1}" '
                         f'stroke="{colour}" stroke-dasharray="3 4"/>')

    text((px0 + px1) / 2, 512, "frequency (Hz, log scale)", 11.5, "middle")
    ly = 120
    for name, gains, colour in sets:
        key = name.split()[0]
        text(730, ly, name, 12, fill=colour, weight="bold")
        text(730, ly + 20, f"crossover {summary[key + '_crossover_hz']:.0f} Hz", 11)
        text(730, ly + 38, f"phase margin {summary[key + '_phase_margin_deg']:.0f} deg", 11)
        text(730, ly + 56, f"kp {gains.current_kp_v_per_a:.3f} V/A", 11, fill=MUTED)
        text(730, ly + 74, f"ki {gains.current_ki_v_per_a_s:.0f} V/(A s)", 11, fill=MUTED)
        ly += 110
    text(730, ly + 10, "Without the delay both", 11, fill=MUTED)
    text(730, ly + 28, "phases sit at -90 deg;", 11, fill=MUTED)
    text(730, ly + 46, "the slope past crossover", 11, fill=MUTED)
    text(730, ly + 64, "is the 50 us delay.", 11, fill=MUTED)
    text(40, 540, "Regenerate with `python3 tools/make_bode.py`. Standard library only, "
                  "like tools/make_figures.py.", 10.5, fill=MUTED)
    parts.append("</svg>")
    return "\n".join(parts) + "\n", summary


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = parser.parse_args(argv)
    svg, summary = build_svg(load_params())
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(svg, encoding="utf-8")
    print(f"wrote {args.out} ({len(svg)} bytes)")
    for key, value in summary.items():
        print(f"  {key:<28} {value:.2f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
