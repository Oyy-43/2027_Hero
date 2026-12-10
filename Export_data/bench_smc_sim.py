"""Offline position-loop check for the standalone motor bench."""

from itertools import product
from math import copysign, exp, expm1, pi, sin, sqrt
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
GIMBAL_PLANT = (1.631205, -0.655702, 0.005822)
GIMBAL_SETTLE_LIMIT_MS = 800
GIMBAL_GAINS = (20.0, 1.0, 20.0, 1.0, 1.0)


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


def simulate_gimbal(gains, *, command, duration, torque_limit=20.0, quantized=False,
                    velocity_filter_hz=0.0):
    """Simulate the discrete 8009 torque-to-speed model and current SMC law."""
    surface_gain, reaching_gain, switching_gain, inertia, layer = gains
    a1, a2, input_gain = GIMBAL_PLANT
    angle = speed_1 = speed_2 = 0.0
    previous_target = previous_target_dot = previous_error = 0.0
    peak_torque = peak_speed = max_error = 0.0
    errors = []
    torque_history = []
    velocity_history = [0.0] * 11
    if velocity_filter_hz > 0.0:
        cutoff = 2.0 * pi * velocity_filter_hz / 1000.0
        velocity_taps = [cutoff / pi * (1.0 if i == 5 else
                         sin((i - 5) * cutoff) / ((i - 5) * cutoff))
                         for i in range(11)]
        tap_sum = sum(velocity_taps)
        velocity_taps = [tap / tap_sum for tap in velocity_taps]
    samples = round(duration / PERIOD)

    for tick in range(samples):
        target = command(tick * PERIOD)
        feedback = quantize(angle, ANGLE_RANGE, 65535) if quantized else angle
        error = target - feedback
        target_dot = target - previous_target
        target_ddot = target_dot - previous_target_dot
        speed_feedback = quantize(speed_1, 20.0, 4095) if quantized else speed_1
        if velocity_filter_hz > 0.0:
            velocity_history.pop(0)
            velocity_history.append(speed_feedback)
            speed_feedback = sum(tap * sample for tap, sample in zip(velocity_taps, velocity_history))
        error_dot = target_dot - speed_feedback
        surface = surface_gain * error + error_dot
        boundary = clamp(surface / layer, 1.0) if layer > 0.0 else copysign(1.0, surface)
        torque = inertia * (
            surface_gain * error_dot + target_ddot
            + reaching_gain * boundary + switching_gain * surface
        )
        torque = clamp(torque, torque_limit)
        speed = a1 * speed_1 + a2 * speed_2 + input_gain * torque
        angle += speed * PERIOD

        peak_torque = max(peak_torque, abs(torque))
        peak_speed = max(peak_speed, abs(speed))
        max_error = max(max_error, abs(error))
        errors.append(error)
        torque_history.append(torque)
        previous_target = target
        previous_target_dot = target_dot
        speed_2, speed_1 = speed_1, speed

    return angle, peak_torque, peak_speed, errors, torque_history


def gimbal_step_metrics(gains, *, move_time=0.0, quantized=False, velocity_filter_hz=0.0):
    target = pi / 2.0
    def reference(time):
        if move_time == 0.0:
            return target
        fraction = min(1.0, time / move_time)
        return target * fraction**3 * (10.0 + fraction * (-15.0 + 6.0 * fraction))

    angle, peak_torque, peak_speed, errors, _torque_history = simulate_gimbal(
        gains,
        command=reference,
        duration=1.5,
        quantized=quantized,
        velocity_filter_hz=velocity_filter_hz,
    )
    outside = [index for index, error in enumerate(errors)
               if index * PERIOD >= move_time and abs(error) > 0.01]
    settle_ms = (outside[-1] + 1) if outside else 0
    return settle_ms, abs(target - angle), peak_torque, peak_speed


def gimbal_sine_metrics(gains, *, quantized=False, velocity_filter_hz=0.0):
    amplitude = 0.45 * pi / 180.0
    angle, peak_torque, peak_speed, errors, _torque_history = simulate_gimbal(
        gains,
        command=lambda time: amplitude * sin(pi * time),
        duration=4.0,
        quantized=quantized,
        velocity_filter_hz=velocity_filter_hz,
    )
    steady_errors = errors[2000:]
    return max(map(abs, steady_errors)), peak_torque, peak_speed


def search_gimbal_parameters():
    candidates = []
    for surface_gain in (20.0, 40.0, 60.0, 80.0, 100.0):
        for reaching_gain in (5.0, 10.0, 20.0, 40.0):
            for switching_gain in (5.0, 10.0, 20.0, 40.0):
                for inertia in (0.17176, 0.25, 0.5, 1.0):
                    for layer in (0.05, 0.1, 0.2, 0.5):
                        gains = (surface_gain, reaching_gain, switching_gain, inertia, layer)
                        step = gimbal_step_metrics(gains)
                        sine = gimbal_sine_metrics(gains)
                        if (step[0] <= GIMBAL_SETTLE_LIMIT_MS and step[1] <= 0.01 and step[2] <= TORQUE_LIMIT
                                and sine[0] <= 0.45 * pi / 180.0 and sine[1] < 20.0):
                            robust_step = simulate_gimbal(
                                gains,
                                command=lambda _time: pi / 2.0,
                                duration=1.5,
                                quantized=True,
                            )
                            robust_sine = simulate_gimbal(
                                gains,
                                command=lambda time: 0.45 * pi / 180.0 * sin(pi * time),
                                duration=4.0,
                                quantized=True,
                            )
                            quantized_step_error = max(map(abs, robust_step[3][-200:]))
                            quantized_sine_error = max(map(abs, robust_sine[3][2000:]))
                            if (quantized_step_error <= 0.01
                                    and quantized_sine_error <= 0.45 * pi / 180.0):
                                candidates.append((-layer, reaching_gain, step[0],
                                                   quantized_sine_error, gains, step, sine))
    return sorted(candidates)


if __name__ == '__main__':
    print('8009 discrete transfer function:')
    print('selected gains (C, Eta, K, J, Sta):', GIMBAL_GAINS)
    print('selected parameters, direct step:', gimbal_step_metrics(GIMBAL_GAINS))
    print('selected parameters, 800 ms quintic:', gimbal_step_metrics(GIMBAL_GAINS, move_time=0.8))
    print('selected parameters, sine:', gimbal_sine_metrics(GIMBAL_GAINS))
    gimbal_candidates = search_gimbal_parameters()
    print('passing 8009 parameter sets:', len(gimbal_candidates))
    for candidate in gimbal_candidates[:10]:
        print(candidate)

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