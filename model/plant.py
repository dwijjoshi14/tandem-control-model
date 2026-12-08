"""Reference plant for the TANDEM-SIM joint: three phase currents, 1 us step.

This is the model the block diagram is checked against, not a second simulator.
It is short enough to read in one sitting and every constant comes from
params/joint.json, which cites the source project.

Conventions are the ones written down in Tandem-Sim docs/spec.md: amplitude
invariant Clarke, Park with iq = -i_alpha sin + i_beta cos, torque
T = 1.5 p lambda iq, back EMF E = p lambda omega, per phase inductance and
resistance, forward Euler at 1 us.

Nothing here has been measured on hardware. Every number it produces is a
prediction about a model, not about a motor.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path

PARAMS_PATH = Path(__file__).resolve().parent.parent / "params" / "joint.json"


@dataclass(frozen=True)
class JointParams:
    pole_pairs: int
    resistance_phase_ohm: float
    inductance_phase_h: float
    flux_linkage_wb: float
    inertia_kg_m2: float
    viscous_nm_s_per_rad: float
    bus_v: float

    @property
    def torque_constant_nm_per_a(self) -> float:
        return 1.5 * self.pole_pairs * self.flux_linkage_wb

    @property
    def electrical_time_constant_s(self) -> float:
        return self.inductance_phase_h / self.resistance_phase_ohm


def load_params(path: Path = PARAMS_PATH) -> JointParams:
    raw = json.loads(path.read_text())["values"]
    return JointParams(
        pole_pairs=int(raw["pole_pairs"]["value"]),
        resistance_phase_ohm=float(raw["resistance_phase_ohm"]["value"]),
        inductance_phase_h=float(raw["inductance_phase_h"]["value"]),
        flux_linkage_wb=float(raw["flux_linkage_wb"]["value"]),
        inertia_kg_m2=float(raw["inertia_kg_m2"]["value"]),
        viscous_nm_s_per_rad=float(raw["viscous_nm_s_per_rad"]["value"]),
        bus_v=float(raw["bus_v"]["value"]),
    )


@dataclass
class JointState:
    ia_a: float = 0.0
    ib_a: float = 0.0
    ic_a: float = 0.0
    omega_rad_s: float = 0.0
    theta_rad: float = 0.0
    torque_nm: float = 0.0
    time_s: float = 0.0

    @property
    def i_alpha_a(self) -> float:
        return (2.0 / 3.0) * (self.ia_a - 0.5 * self.ib_a - 0.5 * self.ic_a)

    @property
    def i_beta_a(self) -> float:
        return (2.0 / 3.0) * (math.sqrt(3.0) / 2.0) * (self.ib_a - self.ic_a)


@dataclass
class JointPlant:
    """Phase plant with a rigid rotor and viscous drag, no Coulomb friction."""

    params: JointParams
    state: JointState = field(default_factory=JointState)

    def step(self, voltage_a: float, voltage_b: float, voltage_c: float, dt: float = 1e-6) -> None:
        p = self.params
        s = self.state
        theta_e = p.pole_pairs * s.theta_rad
        back_emf_peak = p.flux_linkage_wb * p.pole_pairs * s.omega_rad_s
        e_a = -back_emf_peak * math.sin(theta_e)
        e_b = -back_emf_peak * math.sin(theta_e - 2.0 * math.pi / 3.0)
        e_c = -back_emf_peak * math.sin(theta_e + 2.0 * math.pi / 3.0)

        di_a = (voltage_a - p.resistance_phase_ohm * s.ia_a - e_a) / p.inductance_phase_h
        di_b = (voltage_b - p.resistance_phase_ohm * s.ib_a - e_b) / p.inductance_phase_h
        di_c = (voltage_c - p.resistance_phase_ohm * s.ic_a - e_c) / p.inductance_phase_h
        s.ia_a += di_a * dt
        s.ib_a += di_b * dt
        s.ic_a += di_c * dt

        iq = -s.i_alpha_a * math.sin(theta_e) + s.i_beta_a * math.cos(theta_e)
        s.torque_nm = p.torque_constant_nm_per_a * iq
        s.omega_rad_s += (s.torque_nm - p.viscous_nm_s_per_rad * s.omega_rad_s) / p.inertia_kg_m2 * dt
        s.theta_rad += s.omega_rad_s * dt
        s.time_s += dt

    def step_window(self, voltage_a: float, voltage_b: float, voltage_c: float,
                    window_s: float = 5e-5, dt: float = 1e-6) -> None:
        """Hold one voltage vector for a control window, integrating at the plant step."""
        for _ in range(int(round(window_s / dt))):
            self.step(voltage_a, voltage_b, voltage_c, dt)


def phase_voltages(params: JointParams, duty_a: float, duty_b: float,
                   duty_c: float) -> tuple[float, float, float]:
    """Average inverter with the common mode removed by a floating wye neutral."""
    mean = (duty_a + duty_b + duty_c) / 3.0
    return (
        params.bus_v * (duty_a - mean),
        params.bus_v * (duty_b - mean),
        params.bus_v * (duty_c - mean),
    )
