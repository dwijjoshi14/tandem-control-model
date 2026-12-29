"""dq average plant: the same motor as model/plant.py, written in the rotor frame.

model/plant.py integrates three phase currents at the 1 us plant step. This
module integrates the d and q currents instead, so the cross coupling and the
back EMF appear as explicit terms and the controller can be designed in the
frame it runs in.

Both files describe one motor and one parameter set. They are not two opinions:
tools/replay_dq.py feeds the same fixture to both and reports the difference,
and the test suite fails if the two drift apart.

Average, not switched: the input is one voltage vector held for a control
window. That is what a duty vector means to the twin's IdealPlant, which applies
the average of the bridge and not its switching, and it is why the two plants
can be compared at all.

Model based validation; values are computed, with sources in params.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from model.frames import clarke, inverse_clarke, inverse_park, park
from model.plant import JointParams, phase_voltages


@dataclass
class DqState:
    id_a: float = 0.0
    iq_a: float = 0.0
    omega_rad_s: float = 0.0
    theta_rad: float = 0.0
    torque_nm: float = 0.0
    time_s: float = 0.0

    @property
    def current_magnitude_a(self) -> float:
        return math.hypot(self.id_a, self.iq_a)


@dataclass
class DqAveragePlant:
    """Currents in the rotor frame, rigid rotor, viscous drag, no Coulomb term."""

    params: JointParams
    state: DqState = field(default_factory=DqState)

    def step(self, voltage_d: float, voltage_q: float, dt: float = 1e-6) -> None:
        p = self.params
        s = self.state
        omega_e = p.pole_pairs * s.omega_rad_s
        # v = R i + L di/dt + j omega_e L i + j omega_e lambda, q axis lagging d.
        # The lambda term is the back EMF seen in the rotor frame.
        di_d = (voltage_d - p.resistance_phase_ohm * s.id_a
                + omega_e * p.inductance_phase_h * s.iq_a) / p.inductance_phase_h
        di_q = (voltage_q - p.resistance_phase_ohm * s.iq_a
                - omega_e * p.inductance_phase_h * s.id_a
                - omega_e * p.flux_linkage_wb) / p.inductance_phase_h
        s.id_a += di_d * dt
        s.iq_a += di_q * dt

        s.torque_nm = p.torque_constant_nm_per_a * s.iq_a
        s.omega_rad_s += (s.torque_nm - p.viscous_nm_s_per_rad * s.omega_rad_s) / p.inertia_kg_m2 * dt
        s.theta_rad += s.omega_rad_s * dt
        s.time_s += dt

    def step_window(self, voltage_d: float, voltage_q: float,
                    window_s: float = 5e-5, dt: float = 1e-6) -> None:
        for _ in range(int(round(window_s / dt))):
            self.step(voltage_d, voltage_q, dt)

    def step_duties(self, duty_a: float, duty_b: float, duty_c: float, dt: float = 1e-6) -> None:
        """Apply one duty vector as an average voltage, the input the phase plant takes."""
        v_a, v_b, v_c = phase_voltages(self.params, duty_a, duty_b, duty_c)
        alpha, beta = clarke(v_a, v_b, v_c)
        vd, vq = park(alpha, beta, self.params.pole_pairs * self.state.theta_rad)
        self.step(vd, vq, dt)

    def phase_currents(self) -> tuple[float, float, float]:
        """The three phase currents this dq vector corresponds to right now."""
        alpha, beta = inverse_park(self.state.id_a, self.state.iq_a,
                                   self.params.pole_pairs * self.state.theta_rad)
        return inverse_clarke(alpha, beta)


def rotate_to_dq(voltage_a: float, voltage_b: float, voltage_c: float,
                 theta_e: float) -> tuple[float, float]:
    """Phase voltages to the rotor frame, the inverse of the duty output path."""
    alpha, beta = clarke(voltage_a, voltage_b, voltage_c)
    return park(alpha, beta, theta_e)
