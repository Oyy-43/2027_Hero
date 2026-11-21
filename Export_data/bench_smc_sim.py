"""Offline position-loop check for the standalone motor bench."""

from itertools import product
from math import copysign, exp, expm1, pi, sqrt
from typing import NamedTuple


PERIOD = 0.001
INERTIA = 0.00019869
TORQUE_LIMIT = 20.0
ANGLE_RANGE = 3.14
SPEED_RANGE = 20.0
MIT_TORQUE_RANGE = 45.0
ERROR_TOLERANCE = 0.01
NOMINAL_PLANT = (177.7, 350.8, 5449.0)
BASELINE = (9.93, 4100.0, 2050.0, 2.0)
CANDIDATE = (45.0, 17250.0, 14375.0, 2.5)
MOVE_TIME = 0.175


class Metrics(NamedTuple):
    settle_ms: float
    final_error: float
    overshoot: float
    peak_speed: float
    peak_torque: float
    clipping_samples: int


def clamp(value, limit):
    return min(limit, max(-limit, value))


def quantize(value, full_scale, levels, *, truncate=False):
    scaled = (clamp(value, full_scale) + full_scale) * levels / (2.0 * full_scale)
    code = int(scaled) if truncate else round(scaled)
    return code * (2.0 * full_scale) / levels - full_scale


def simulate(
    gains,
    *,
    move=pi / 2,
    move_time=0.0,
    plant=NOMINAL_PLANT,
    delay=0,
    load=0.0,
    quantized=False,
):
    surface_gain, reaching_gain, switching_gain, layer = gains
    damping, stiffness, input_gain = plant
    pole_gap = sqrt(damping * damping - 4.0 * stiffness)
    slow_pole = (-damping + pole_gap) / 2.0
    fast_pole = (-damping - pole_gap) / 2.0
    slow_decay, fast_decay = exp(slow_pole * PERIOD), exp(fast_pole * PERIOD)
    slow_integral = expm1(slow_pole * PERIOD) / slow_pole
    fast_integral = expm1(fast_pole * PERIOD) / fast_pole

    angle = speed = accel = previous_error = previous_ref = previous_ref_rate = 0.0
    measurements = [0.0] * delay
    direction = copysign(1.0, move)
    last_outside = -1
    final_error = overshoot = peak_speed = peak_torque = 0.0
    clipped = 0
    samples = 1001

    for tick in range(samples):
        measurements.append(angle)
        angle_feedback = measurements.pop(0)
        if quantized:
            angle_feedback = quantize(angle_feedback, ANGLE_RANGE, 65535)

        fraction = min(1.0, tick * PERIOD / move_time) if move_time else 1.0
        ref = move * fraction**3 * (10.0 + fraction * (-15.0 + 6.0 * fraction))
        error = ref - angle_feedback
        error_rate = (error - previous_error) / PERIOD
        ref_rate = (ref - previous_ref) / PERIOD
        ref_accel = (ref_rate - previous_ref_rate) / PERIOD
        surface = surface_gain * error + error_rate
        raw_torque = INERTIA * (
            surface_gain * error_rate + ref_accel + reaching_gain * surface
            + switching_gain * clamp(surface / layer, 1.0)
        )
        torque = clamp(raw_torque, TORQUE_LIMIT)
        if abs(raw_torque) > TORQUE_LIMIT:
            clipped += 1

        previous_error, previous_ref, previous_ref_rate = error, ref, ref_rate
        distance = abs(move - angle)
        if distance > ERROR_TOLERANCE:
            last_outside = tick
        if tick >= samples - 200:
            final_error = max(final_error, distance)
        overshoot = max(overshoot, direction * (angle - move))
        peak_speed = max(peak_speed, abs(speed))
        peak_torque = max(peak_torque, abs(torque))

        applied_torque = quantize(torque, MIT_TORQUE_RANGE, 4095, truncate=True) if quantized else torque
        steady_speed = input_gain * (applied_torque - load) / stiffness
        shifted_speed = speed - steady_speed
        slow_weight = (accel - fast_pole * shifted_speed) / pole_gap
        fast_weight = (slow_pole * shifted_speed - accel) / pole_gap
        angle += steady_speed * PERIOD + slow_weight * slow_integral + fast_weight * fast_integral
        speed = steady_speed + slow_weight * slow_decay + fast_weight * fast_decay
        accel = slow_pole * slow_weight * slow_decay + fast_pole * fast_weight * fast_decay

    settle_ms = float('inf') if last_outside == samples - 1 else (last_outside + 1) * PERIOD * 1000.0
    return Metrics(settle_ms, final_error, overshoot, peak_speed, peak_torque, clipped)


if __name__ == '__main__':
    baseline = simulate(BASELINE)
    candidate_step = simulate(CANDIDATE)
    nominal = simulate(CANDIDATE, move_time=MOVE_TIME)
    stressed = [
        simulate(CANDIDATE, move=move, move_time=MOVE_TIME, plant=plant,
                 delay=delay, load=load, quantized=True)
        for scales in product((0.9, 1.1), repeat=3)
        for plant in [tuple(value * scale for value, scale in zip(NOMINAL_PLANT, scales))]
        for move, delay, load in product((-pi / 2, pi / 2), (0, 1, 2), (-0.15, 0.15))
    ]
    worst = Metrics(*(max(values) for values in zip(nominal, *stressed)))
    print('baseline, direct step:', baseline)
    print('candidate, direct step:', candidate_step)
    print('candidate, 175 ms quintic:', nominal)
    print(f'worst of nominal and {len(stressed)} illustrative cases:', worst)
    assert worst.settle_ms <= 200.0, worst
    assert worst.final_error <= ERROR_TOLERANCE, worst
    assert worst.overshoot <= 0.1, worst
    assert worst.peak_speed < SPEED_RANGE, worst
    assert worst.clipping_samples == 0, worst