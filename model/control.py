"""The cascade controller, written as blocks.

Three loops, each one a block with an input, an output and a rate:

- position, 1 kHz, proportional: error in radians gives a speed reference.
- velocity, 2 kHz, PI: speed error gives a q axis current reference.
- current, 20 kHz, PI on d and q: current error gives a voltage vector.

The rates come from params/joint.json. The plant runs at 1 us and the voltage
vector is held between current loop updates, which is the zero order hold a
real bridge has.

Gains are designed from the plant values, not tuned by eye:

    current   kp = L wc,  ki = R wc          cancels the winding pole, gives wc/s
    velocity  kp = J wv / Kt, ki = b wv / Kt  cancels the mechanical pole
    position  kp = wv / (4 zeta^2)            places the closed loop damping

What this file does not have: back EMF feed forward, a delay block, current
sensing noise, or a sampling model beyond the zero order hold. Those are later
days and the README says so. Nothing here has been run on a motor.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from model.dq_plant import DqAveragePlant
from model.frames import limit_vector
from model.plant import JointParams, load_params


@dataclass
class PIController:
    """One PI block. Conditional integration keeps the integral from winding up."""

    kp: float
    ki: float
    out_min: float = float("-inf")
    out_max: float = float("inf")
    integral: float = 0.0

    def reset(self) -> None:
        self.integral = 0.0

    def update(self, error: float, dt: float) -> float:
        candidate = self.integral + self.ki * error * dt
        out = self.kp * error + candidate
        if out > self.out_max:
            out = self.out_max
            if error > 0.0:
                candidate = self.integral  # hold: the error pushes further into the limit
        elif out < self.out_min:
            out = self.out_min
            if error < 0.0:
                candidate = self.integral
        self.integral = candidate
        return out


@dataclass(frozen=True)
class LoopRates:
    plant_dt_s: float = 1e-6
    current_window_s: float = 5e-5
    velocity_window_s: float = 5e-4
    position_window_s: float = 1e-3


@dataclass(frozen=True)
class CascadeGains:
    current_kp_v_per_a: float
    current_ki_v_per_a_s: float
    velocity_kp_a_per_rad_s: float
    velocity_ki_a_per_rad: float
    position_kp_1_per_s: float
    current_limit_a: float
    voltage_limit_v: float
    id_reference_a: float = 0.0

    @classmethod
    def from_design(cls, params: JointParams, current_bandwidth_hz: float = 1500.0,
                    velocity_bandwidth_hz: float = 40.0,
                    position_damping: float = 0.8) -> "CascadeGains":
        wc = 2.0 * math.pi * current_bandwidth_hz
        wv = 2.0 * math.pi * velocity_bandwidth_hz
        kt = params.torque_constant_nm_per_a
        return cls(
            current_kp_v_per_a=params.inductance_phase_h * wc,
            current_ki_v_per_a_s=params.resistance_phase_ohm * wc,
            velocity_kp_a_per_rad_s=params.inertia_kg_m2 * wv / kt,
            velocity_ki_a_per_rad=params.viscous_nm_s_per_rad * wv / kt,
            position_kp_1_per_s=wv / (4.0 * position_damping**2),
            current_limit_a=6.0,
            # Amplitude invariant dq with a min-max duty injection reaches
            # bus / sqrt(3) on the phase before the bridge clips.
            voltage_limit_v=params.bus_v / math.sqrt(3.0),
        )


@dataclass
class Sample:
    time_s: float
    position_reference_rad: float
    theta_rad: float
    omega_rad_s: float
    id_a: float
    iq_a: float
    voltage_d_v: float
    voltage_q_v: float
    velocity_reference_rad_s: float
    iq_reference_a: float
    ia_a: float


class CascadeLoop:
    """The three loops over the dq average plant, driven at their own rates."""

    def __init__(self, params: JointParams | None = None, gains: CascadeGains | None = None,
                 rates: LoopRates | None = None) -> None:
        self.params = params if params is not None else load_params()
        self.gains = gains if gains is not None else CascadeGains.from_design(self.params)
        self.rates = rates if rates is not None else LoopRates()
        self.plant = DqAveragePlant(self.params)
        self.current_d = PIController(self.gains.current_kp_v_per_a, self.gains.current_ki_v_per_a_s,
                                      -self.gains.voltage_limit_v, self.gains.voltage_limit_v)
        self.current_q = PIController(self.gains.current_kp_v_per_a, self.gains.current_ki_v_per_a_s,
                                      -self.gains.voltage_limit_v, self.gains.voltage_limit_v)
        self.velocity = PIController(self.gains.velocity_kp_a_per_rad_s, self.gains.velocity_ki_a_per_rad,
                                     -self.gains.current_limit_a, self.gains.current_limit_a)
        self.velocity_reference_rad_s = 0.0
        self.iq_reference_a = 0.0
        self.voltage_d_v = 0.0
        self.voltage_q_v = 0.0

    def reset(self) -> None:
        self.__init__(self.params, self.gains, self.rates)

    def run(self, position_reference: float | object = 0.0, duration_s: float = 2e-2,
            log_every_s: float = 1e-4, duties_of_time=None) -> list[Sample]:
        """Run the loop. With duties_of_time set the controller is bypassed.

        duties_of_time(t) -> (duty_a, duty_b, duty_c) applies one fixed duty
        vector at time t and nothing else. That path exists so the loop code can
        be checked against the twin's fixture with the controller out of the way.
        """
        rates = self.rates
        dt = rates.plant_dt_s
        current_div = int(round(rates.current_window_s / dt))
        velocity_div = int(round(rates.velocity_window_s / dt))
        position_div = int(round(rates.position_window_s / dt))
        log_div = max(1, int(round(log_every_s / dt)))
        if position_div % velocity_div or velocity_div % current_div:
            raise ValueError("loop rates must be whole multiples of the plant step")
        steps = int(round(duration_s / dt))
        trace: list[Sample] = []

        for k in range(steps):
            t = k * dt
            state = self.plant.state
            if duties_of_time is not None:
                duty_a, duty_b, duty_c = duties_of_time(t)
                reference = 0.0
                if k % log_div == 0:
                    ia, _, _ = self.plant.phase_currents()
                    trace.append(Sample(t, reference, state.theta_rad, state.omega_rad_s,
                                        state.id_a, state.iq_a, 0.0, 0.0, 0.0, 0.0, ia))
                self.plant.step_duties(duty_a, duty_b, duty_c, dt)
                continue

            reference = position_reference(t) if callable(position_reference) else position_reference
            if k % position_div == 0:
                self.velocity_reference_rad_s = (self.gains.position_kp_1_per_s
                                                 * (reference - state.theta_rad))
            if k % velocity_div == 0:
                self.iq_reference_a = self.velocity.update(
                    self.velocity_reference_rad_s - state.omega_rad_s, rates.velocity_window_s)
            if k % current_div == 0:
                voltage_d = self.current_d.update(self.gains.id_reference_a - state.id_a,
                                                  rates.current_window_s)
                voltage_q = self.current_q.update(self.iq_reference_a - state.iq_a,
                                                  rates.current_window_s)
                self.voltage_d_v, self.voltage_q_v = limit_vector(
                    voltage_d, voltage_q, self.gains.voltage_limit_v)

            if k % log_div == 0:
                ia, _, _ = self.plant.phase_currents()
                trace.append(Sample(t, reference, state.theta_rad, state.omega_rad_s,
                                    state.id_a, state.iq_a, self.voltage_d_v, self.voltage_q_v,
                                    self.velocity_reference_rad_s, self.iq_reference_a, ia))
            self.plant.step(self.voltage_d_v, self.voltage_q_v, dt)

        return trace
