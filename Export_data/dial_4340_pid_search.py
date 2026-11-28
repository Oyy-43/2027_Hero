"""Grid-search cascaded PID gains for the 4340P torque-to-speed model."""

from itertools import product
from math import exp, expm1, sqrt
from typing import NamedTuple


DT = 0.001
MOVE = 1.04719755
SPEED_LIMIT = 5.7
TORQUE_LIMIT = 27.0
ANGLE_OUTPUT_LIMIT = SPEED_LIMIT
ANGLE_INTEGRAL_LIMIT = 2.9
SPEED_INTEGRAL_LIMIT = 6.0
ANGLE_TOLERANCE = 0.005
SPEED_TOLERANCE = 0.02
PLANT_NUMERATOR = 9.334e4
PLANT_DAMPING = 8827.0
PLANT_STIFFNESS = 2.71e4
SIM_SECONDS = 1.5


class Result(NamedTuple):
    settle_ms: float
    final_error: float
    overshoot: float
    peak_speed: float
    peak_torque: float
    clipped_samples: int


def clamp(value, limit):
    return min(limit, max(-limit, value))


def simulate(angle_gains, speed_gains, *, move=MOVE, load_torque=0.0, sim_seconds=SIM_SECONDS):
    angle_kp, angle_ki = angle_gains
    speed_kp, speed_ki = speed_gains

    pole_gap = sqrt(PLANT_DAMPING**2 - 4.0 * PLANT_STIFFNESS)
    slow_pole = (-PLANT_DAMPING + pole_gap) / 2.0
    fast_pole = (-PLANT_DAMPING - pole_gap) / 2.0
    slow_decay = exp(slow_pole * DT)
    fast_decay = exp(fast_pole * DT)
    angle = speed = speed_rate = 0.0
    angle_integral = speed_integral = 0.0
    last_outside = -1
    peak_speed = peak_torque = overshoot = 0.0
    final_error = 0.0
    clipped_samples = 0
    samples = round(sim_seconds / DT)

    for tick in range(samples):
        angle_error = move - angle
        angle_integral = clamp(
            angle_integral + angle_ki * angle_error * DT,
            ANGLE_INTEGRAL_LIMIT,
        )
        target_speed = clamp(
            angle_kp * angle_error + angle_integral,
            ANGLE_OUTPUT_LIMIT,
        )

        speed_error = target_speed - speed
        speed_integral = clamp(
            speed_integral + speed_ki * speed_error * DT,
            SPEED_INTEGRAL_LIMIT,
        )
        raw_torque = speed_kp * speed_error + speed_integral
        torque = clamp(raw_torque, TORQUE_LIMIT)
        if abs(raw_torque) > TORQUE_LIMIT:
            clipped_samples += 1

        steady_speed = PLANT_NUMERATOR * (torque - load_torque) / PLANT_STIFFNESS
        shifted_speed = speed - steady_speed
        slow_weight = (speed_rate - fast_pole * shifted_speed) / pole_gap
        fast_weight = (slow_pole * shifted_speed - speed_rate) / pole_gap
        next_speed = (
            steady_speed
            + slow_weight * slow_decay
            + fast_weight * fast_decay
        )
        speed_rate = (
            slow_pole * slow_weight * slow_decay
            + fast_pole * fast_weight * fast_decay
        )
        angle += 0.5 * (speed + next_speed) * DT
        speed = next_speed

        distance = abs(move - angle)
        if distance > ANGLE_TOLERANCE:
            last_outside = tick
        if tick >= samples - 200:
            final_error = max(final_error, distance)
        overshoot = max(overshoot, angle - move)
        peak_speed = max(peak_speed, abs(speed))
        peak_torque = max(peak_torque, abs(torque))
    settle_ms = float('inf') if last_outside == samples - 1 else (last_outside + 1) * DT * 1000.0
    return Result(settle_ms, final_error, overshoot, peak_speed, peak_torque, clipped_samples)


def main():
    angle_candidates = product((30.0, 40.0, 50.0, 60.0, 75.0, 90.0, 110.0),
                               (0.0, 0.5, 1.0, 2.0, 4.0))
    speed_candidates = tuple(product((2.0, 3.0, 4.0, 5.0, 6.5, 8.0, 10.0),
                                     (2.0, 5.0, 10.0, 20.0, 35.0, 50.0, 70.0)))
    feasible = []
    best_score = None
    best_case = None
    for angle_gains in angle_candidates:
        for speed_gains in speed_candidates:
            result = simulate(angle_gains, speed_gains)
            loaded = simulate(angle_gains, speed_gains, load_torque=1.0)
            score = (loaded.final_error, loaded.overshoot, loaded.clipped_samples,
                     result.final_error, result.overshoot)
            if best_score is None or score < best_score:
                best_score = score
                best_case = (angle_gains, speed_gains, result, loaded)
            if (result.final_error <= ANGLE_TOLERANCE
                    and result.overshoot <= 0.05
                    and result.peak_speed <= SPEED_LIMIT
                    and result.clipped_samples == 0
                    and loaded.final_error <= ANGLE_TOLERANCE
                    and loaded.overshoot <= 0.05
                    and loaded.peak_speed <= SPEED_LIMIT
                    and loaded.clipped_samples == 0):
                feasible.append((max(result.settle_ms, loaded.settle_ms), angle_gains, speed_gains, result, loaded))

    feasible.sort(key=lambda item: item[0])
    if not feasible:
        print(f'No candidates met the constraints; best error-first candidate: {best_case}')
        return

    print(f'plant: {PLANT_NUMERATOR:g} / (s^2 + {PLANT_DAMPING:g} s + {PLANT_STIFFNESS:g})')
    print(f'move={MOVE:.8f} rad, dt={DT:.3f} s, speed_limit={SPEED_LIMIT:.1f} rad/s, torque_limit={TORQUE_LIMIT:.1f} Nm')
    print('criterion: nominal and 1 Nm opposing load; error <= 0.005 rad, overshoot <= 0.05 rad, no torque clipping')
    print(f'speed integral output limit: {SPEED_INTEGRAL_LIMIT:.1f} Nm')
    print(f'{len(feasible)} feasible candidates; top 10 by settling time:')
    for settle_ms, angle_gains, speed_gains, result, loaded in feasible[:10]:
        print(f'  angle Kp/Ki={angle_gains}, speed Kp/Ki={speed_gains}, '
              f'nominal={result}, loaded={loaded}')


if __name__ == '__main__':
    main()