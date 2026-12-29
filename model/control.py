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

Or they are the twin's own gains, in `CascadeGains.from_twin`, so the two
controllers can be run against the same plant.

Two things the loop now carries that stage 2 and stage 3 did not:

- A transport delay. The twin timestamps its own chain: the duty from the
  previous tick applies at the window start, the converter latches current at
  the window centre and the firmware tick runs at the window end, so a sample is
  acted on 25 to 75 us later, mean 50 us, one switching period. That is modelled
  as one control window of delay on the commanded voltage, not as a filter, so
  the loop sees the phase lag it would see on the bench.
- Back EMF and cross coupling feed forward, the same three terms the firmware
  adds, so the PI only has to make the resistive drop and the transient.

What this file still does not have: current sensor noise, quantisation, a
velocity observer, field weakening, overmodulation, or an inverter that clips.
Those are not later days here; they are simply not in this model, and the README
says so. Nothing here has been run on a motor.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path

from model.dq_plant import DqAveragePlant
from model.frames import limit_vector
from model.plant import JointParams, load_params

PARAMS_PATH = Path(__file__).resolve().parent.parent / "params" / "joint.json"

# Twin docs/spec.md, timing: sample to actuation is 25 to 75 us, mean 50 us,
# which is one control window. params/joint.json timing holds the same number
# and tests/test_control.py fails if the two drift.
TRANSPORT_DELAY_S = 5e-5

# The twin's own gains, firmware/src/firmware.c. Quoted, not derived, so the
# comparison runs the controller that was commissioned in the twin and not a
# formula that looks like it.
TWIN_CURRENT_KP_V_PER_A = 1.61
TWIN_CURRENT_KI_V_PER_A_S = 1830.0
TWIN_VELOCITY_KP_A_PER_RAD_S = 0.0313
TWIN_VELOCITY_KI_A_PER_RAD = 2.95
TWIN_POSITION_KP_PER_S = 157.0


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


@dataclass
class TransportDelay:
    """A queue of commanded dq vectors, one entry per control window.

    With one window the voltage computed at tick k is applied at tick k+1, which
    is what a drive does: the bridge keeps the previous duty until the next tick
    writes a new one. The queue starts full of zeros, so the bridge is at 50
    percent on all three legs until the first command is due, like a timer that
    was cleared at reset.
    """

    windows: int
    pending: list[tuple[float, float]] = field(default_factory=list)

    def __post_init__(self) -> None:
        if self.windows < 0:
            raise ValueError("a delay cannot be negative")
        self.reset()

    def reset(self) -> None:
        self.pending = [(0.0, 0.0)] * self.windows

    def step(self, voltage_d: float, voltage_q: float) -> tuple[float, float]:
        """Take the new command in and give the one that is due out."""
        self.pending.append((voltage_d, voltage_q))
        return self.pending.pop(0)


def back_emf_feed_forward(params: JointParams, omega_rad_s: float,
                          id_a: float, iq_a: float) -> tuple[float, float]:
    """The voltage that holds the current still against the rotor's own terms.

    The plant has

        L did = vd - R id + we L iq
        L diq = vq - R iq - we L id - we lambda

    so the controller adds the negatives of the coupling and back EMF terms and
    leaves the PI the resistive drop and whatever the transient needs.
    """
    omega_e = params.pole_pairs * omega_rad_s
    return (-omega_e * params.inductance_phase_h * iq_a,
            omega_e * (params.inductance_phase_h * id_a + params.flux_linkage_wb))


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

    @classmethod
    def from_twin(cls, params: JointParams) -> "CascadeGains":
        """The twin's commissioned gains, from firmware/src/firmware.c.

        Current kp 1.61 V/A and ki 1830 V/(A s) at 20 kHz put the crossover at
        kp / L = 6290 rad/s, 1.0 kHz, with the zero on the winding pole. Speed kp
        0.0313 A/(rad/s) and ki 2.95 A/rad put that crossover at kp Kt / J = 627
        rad/s. Position is P at 157 1/s on a 1 kHz tick.

        The firmware multiplies the speed gains by an inertia ratio and a
        crossover ratio; both are exactly 1.0 for a bare rotor, which is the
        plant this model has, so what runs here is what runs there.

        The limits are this model's, not the twin's. The twin clamps the speed
        output at 2.74 A and reaches 95 percent of bus / sqrt(3); copying those
        as well would make a comparison that changed two things at once. Neither
        limit acts in the 0.2 rad step either way.
        """
        return cls(
            current_kp_v_per_a=TWIN_CURRENT_KP_V_PER_A,
            current_ki_v_per_a_s=TWIN_CURRENT_KI_V_PER_A_S,
            velocity_kp_a_per_rad_s=TWIN_VELOCITY_KP_A_PER_RAD_S,
            velocity_ki_a_per_rad=TWIN_VELOCITY_KI_A_PER_RAD,
            position_kp_1_per_s=TWIN_POSITION_KP_PER_S,
            current_limit_a=6.0,
            voltage_limit_v=params.bus_v / math.sqrt(3.0),
        )


def delay_from_params(path: Path = PARAMS_PATH) -> float:
    """The transport delay the parameter set records, in seconds."""
    return float(json.loads(path.read_text())["timing"]["transport_delay_s"])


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
                 rates: LoopRates | None = None,
                 transport_delay_s: float = TRANSPORT_DELAY_S,
                 feed_forward: bool = True) -> None:
        self.params = params if params is not None else load_params()
        self.gains = gains if gains is not None else CascadeGains.from_design(self.params)
        self.rates = rates if rates is not None else LoopRates()
        self.feed_forward = feed_forward
        if transport_delay_s < 0.0:
            raise ValueError("a transport delay cannot be negative")
        windows = transport_delay_s / self.rates.current_window_s
        if abs(windows - round(windows)) > 1e-9:
            raise ValueError("the transport delay must be a whole number of control windows")
        self.transport_delay_s = transport_delay_s
        self.plant = DqAveragePlant(self.params)
        self.current_d = PIController(self.gains.current_kp_v_per_a, self.gains.current_ki_v_per_a_s,
                                      -self.gains.voltage_limit_v, self.gains.voltage_limit_v)
        self.current_q = PIController(self.gains.current_kp_v_per_a, self.gains.current_ki_v_per_a_s,
                                      -self.gains.voltage_limit_v, self.gains.voltage_limit_v)
        self.velocity = PIController(self.gains.velocity_kp_a_per_rad_s, self.gains.velocity_ki_a_per_rad,
                                     -self.gains.current_limit_a, self.gains.current_limit_a)
        self.delay = TransportDelay(int(round(windows)))
        self.velocity_reference_rad_s = 0.0
        self.iq_reference_a = 0.0
        self.voltage_d_v = 0.0
        self.voltage_q_v = 0.0
        self.feed_forward_d_v = 0.0
        self.feed_forward_q_v = 0.0

    def reset(self) -> None:
        self.__init__(self.params, self.gains, self.rates,
                      self.transport_delay_s, self.feed_forward)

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
        budget = self.gains.voltage_limit_v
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
                if self.feed_forward:
                    self.feed_forward_d_v, self.feed_forward_q_v = back_emf_feed_forward(
                        self.params, state.omega_rad_s, state.id_a, state.iq_a)
                else:
                    self.feed_forward_d_v = self.feed_forward_q_v = 0.0
                # The feed forward spends part of the voltage budget before the
                # PI sees it, so the PI's own share is what is left. Without
                # this the integral winds up against a limit it cannot reach.
                limit_d = max(0.0, budget - abs(self.feed_forward_d_v))
                limit_q = max(0.0, budget - abs(self.feed_forward_q_v))
                self.current_d.out_min, self.current_d.out_max = -limit_d, limit_d
                self.current_q.out_min, self.current_q.out_max = -limit_q, limit_q
                voltage_d = self.current_d.update(self.gains.id_reference_a - state.id_a,
                                                  rates.current_window_s) + self.feed_forward_d_v
                voltage_q = self.current_q.update(self.iq_reference_a - state.iq_a,
                                                  rates.current_window_s) + self.feed_forward_q_v
                # The commanded vector, then the delay, then the plant. The
                # limit is a circle on the sum, so what leaves is what the
                # bridge can make.
                self.voltage_d_v, self.voltage_q_v = self.delay.step(
                    *limit_vector(voltage_d, voltage_q, budget))

            if k % log_div == 0:
                ia, _, _ = self.plant.phase_currents()
                trace.append(Sample(t, reference, state.theta_rad, state.omega_rad_s,
                                    state.id_a, state.iq_a, self.voltage_d_v, self.voltage_q_v,
                                    self.velocity_reference_rad_s, self.iq_reference_a, ia))
            self.plant.step(self.voltage_d_v, self.voltage_q_v, dt)

        return trace
