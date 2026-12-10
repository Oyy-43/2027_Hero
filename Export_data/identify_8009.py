"""Time-aware chirp FRF extraction for the DM-8009 yaw data."""

from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.optimize import least_squares


ROOT = Path(__file__).resolve().parent
RAW_FILE = ROOT / "Yaw8009t_1.5raw.csv"
CLEAN_FILE = ROOT / "Yaw8009t_1.5_clean_1ms.csv"
FRF_FILE = ROOT / "Yaw8009t_1.5_frf.csv"
FIGURE_FILE = ROOT / "Yaw8009t_1.5_frf.png"

DT = 0.001
START_FREQ_HZ = 0.1
END_FREQ_HZ = 50.0
SWEEP_RATE_HZ_S = 0.415
AMPLITUDE = 1.5


def load_raw():
    data = np.genfromtxt(RAW_FILE, delimiter=",", names=True)
    columns = np.asarray(data.tolist(), dtype=float).T
    time, torque, speed = columns[1:4]
    return time, torque, speed


def sweep_phase(time, start_time):
    elapsed = np.maximum(time - start_time, 0.0)
    frequency = np.minimum(START_FREQ_HZ + SWEEP_RATE_HZ_S * elapsed, END_FREQ_HZ)
    phase = 2.0 * np.pi * (START_FREQ_HZ * elapsed + 0.5 * SWEEP_RATE_HZ_S * elapsed ** 2)
    return frequency, phase


def interpolate_uniform(time, torque, speed):
    grid = np.arange(time[0], time[-1] + 0.5 * DT, DT)
    torque_uniform = PchipInterpolator(time, torque)(grid)
    speed_uniform = PchipInterpolator(time, speed)(grid)
    return grid, torque_uniform, speed_uniform


def fit_complex(time, values, phase, frequency):
    """Fit DC, local trend, and the chirp fundamental in one local window."""
    center = time.mean()
    scale = max(time[-1] - time[0], DT)
    local = (time - center) / scale
    design = np.column_stack((
        np.ones_like(time), local,
        np.cos(phase), np.sin(phase),
    ))
    weights = np.hanning(len(time))
    weighted_design = design * weights[:, None]
    coefficients = np.linalg.lstsq(weighted_design, values * weights, rcond=None)[0]
    # a*cos(phi) + b*sin(phi) = Re((a - j*b) exp(j*phi))
    phasor = coefficients[2] - 1j * coefficients[3]
    residual = values - design @ coefficients
    return phasor, np.sqrt(np.average(residual ** 2, weights=np.maximum(weights, 1e-6)))


def extract_frf(time, torque, speed, phase_start_time):
    frequency, phase = sweep_phase(time, phase_start_time)
    rows = []
    # Keep at least eight cycles at low frequencies and cap the window at 2 s.
    for target_frequency in np.geomspace(0.15, 45.0, 100):
        cycles = 8.0 if target_frequency < 2.0 else 12.0
        window = min(2.0, cycles / target_frequency)
        center = phase_start_time + (target_frequency - START_FREQ_HZ) / SWEEP_RATE_HZ_S
        keep = (time >= center - window / 2.0) & (time <= center + window / 2.0)
        if keep.sum() < 100:
            continue
        input_phasor, input_residual = fit_complex(time[keep], torque[keep], phase[keep], target_frequency)
        output_phasor, output_residual = fit_complex(time[keep], speed[keep], phase[keep], target_frequency)
        input_amplitude = abs(input_phasor)
        if input_amplitude < 0.05:
            continue
        transfer = output_phasor / input_phasor
        output_rms = max(abs(output_phasor) / np.sqrt(2.0), 1e-9)
        residual_ratio = output_residual / output_rms
        # A second, adjacent window estimates repeatability and rejects transitions.
        half = (time[keep] < center)
        if half.sum() < 30 or (~half).sum() < 30:
            continue
        first = fit_complex(time[keep][half], speed[keep][half], phase[keep][half], target_frequency)[0]
        second = fit_complex(time[keep][~half], speed[keep][~half], phase[keep][~half], target_frequency)[0]
        repeat_error = abs(first - second) / max(abs(output_phasor), 1e-9)
        rows.append((target_frequency, abs(transfer), np.angle(transfer, deg=True),
                     input_amplitude, output_residual, residual_ratio, repeat_error,
                     transfer.real, transfer.imag))
    return np.asarray(rows)


def response(parameters, frequency, order):
    laplace = 2j * np.pi * frequency
    result = parameters[0] / (laplace + parameters[1]) * np.exp(-parameters[2] * laplace)
    if order == 2:
        result /= 1.0 + parameters[3] * laplace
    elif order == 3:
        natural_frequency, damping = parameters[3:5]
        result *= natural_frequency ** 2 / (
            laplace ** 2 + 2.0 * damping * natural_frequency * laplace + natural_frequency ** 2
        )
    return result


def main():
    time, torque, speed = load_raw()
    if not (np.all(np.diff(time) > 0) and np.all(np.isfinite(torque)) and np.all(np.isfinite(speed))):
        raise ValueError("time must increase strictly and all signals must be finite")

    first_active = np.flatnonzero(np.abs(torque) > 0.01)
    if len(first_active) == 0:
        raise ValueError("no sweep input was found")
    start_time = time[first_active[0]]
    # The first two seconds contain the sweep start transient and too few cycles.
    analysis_start = start_time + 2.0
    grid, torque_uniform, speed_uniform = interpolate_uniform(time, torque, speed)
    active = (grid >= time[0]) & (grid <= time[-1])
    np.savetxt(CLEAN_FILE, np.column_stack((grid[active], torque_uniform[active], speed_uniform[active])),
               delimiter=",", header="Time,Torque,Omega_detrended", comments="")

    rows = extract_frf(grid, torque_uniform, speed_uniform, start_time)
    quality = ((rows[:, 0] >= 0.5) & (rows[:, 0] <= 35.0) &
               (rows[:, 5] < 0.5) & (rows[:, 6] < 0.5))
    rows = np.column_stack((rows, quality.astype(int)))
    np.savetxt(FRF_FILE, rows, delimiter=",", comments="",
               header="frequency_hz,gain,phase_deg,input_amplitude,output_residual_rms,"
                      "residual_ratio,half_repeat_error,real,imag,reliable")

    frequency = rows[:, 0]
    measured = rows[:, 7] + 1j * rows[:, 8]
    fit_frequency = frequency[quality]
    fit_measured = measured[quality]
    for order in (1, 2, 3):
        initial = [1.0, 20.0, 0.001] + ([0.01] if order == 2 else [30.0, 0.7] if order == 3 else [])
        lower = [1e-5, 1e-3, 0.0] + ([0.0] if order == 2 else [1.0, 0.05] if order == 3 else [])
        upper = [1e4, 2e3, 0.05] + ([0.2] if order == 2 else [200.0, 3.0] if order == 3 else [])

        def residual(parameters):
            error = (response(parameters, fit_frequency, order) - fit_measured) / np.maximum(abs(fit_measured), 1e-8)
            return np.concatenate((error.real, error.imag))

        fit = least_squares(residual, initial, bounds=(lower, upper), max_nfev=5000)
        error = residual(fit.x)
        print(f"model order {order}: parameters={fit.x}, reliable_band_relative_rms={np.sqrt(np.mean(error ** 2)):.4f}")
    print(f"reliable FRF points: {int(quality.sum())}/{len(rows)}")
    figure, axes = plt.subplots(3, 1, figsize=(10, 10), sharex=True)
    axes[0].semilogx(frequency, 20.0 * np.log10(np.abs(measured)), "o", alpha=0.35, label="all")
    axes[0].semilogx(frequency[quality], 20.0 * np.log10(np.abs(measured[quality])), "o", label="reliable")
    axes[0].set_ylabel("Gain (dB)")
    axes[1].semilogx(frequency, np.unwrap(np.angle(measured)) * 180.0 / np.pi, "o", alpha=0.35)
    axes[1].semilogx(frequency[quality], np.unwrap(np.angle(measured[quality])) * 180.0 / np.pi, "o")
    axes[1].set_ylabel("Phase (deg)")
    axes[2].semilogx(frequency, rows[:, 5], label="residual / output")
    axes[2].semilogx(frequency, rows[:, 6], label="half-window repeat")
    axes[2].set_ylabel("Quality metric")
    axes[2].set_xlabel("Frequency (Hz)")
    for axis in axes:
        axis.grid(True, which="both", alpha=0.3)
    axes[2].legend()
    axes[0].legend()
    figure.tight_layout()
    figure.savefig(FIGURE_FILE, dpi=160)
    print(f"raw samples: {len(time)}, duration: {time[-1] - time[0]:.3f} s")
    print(f"analysis start: {analysis_start:.3f} s, FRF points: {len(rows)}")
    print(f"clean data: {CLEAN_FILE.name}")
    print(f"FRF data: {FRF_FILE.name}")
    print(f"plot: {FIGURE_FILE.name}")


if __name__ == "__main__":
    main()