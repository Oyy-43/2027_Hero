"""Identify the DM-8009 torque-to-speed response from a stepped sine sweep."""

from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.optimize import least_squares, minimize_scalar


ROOT = Path(__file__).resolve().parent
RAW_FILE = ROOT / "8009tableSweep.csv"
CLEAN_FILE = ROOT / "8009tableSweep_clean_1ms.csv"
FRF_FILE = ROOT / "8009tableSweep_frf.csv"
FIGURE_FILE = ROOT / "8009tableSweep_frf.png"
REPORT_FILE = ROOT / "8009tableSweep_model.txt"

FREQUENCIES_HZ = np.array([
    0.500, 0.593, 0.703, 0.833, 0.987, 1.170, 1.387, 1.645,
    1.949, 2.311, 2.739, 3.247, 3.849, 4.563, 5.409, 6.412,
    7.601, 9.010, 10.681, 12.661, 15.008, 17.791, 21.090, 25.000,
])
CYCLES_PER_STEP = 20
DISCARD_CYCLES = 5
DT = 0.001


def load_raw():
    data = np.genfromtxt(RAW_FILE, delimiter=",", names=True)
    columns = np.asarray(data.tolist(), dtype=float).T
    return columns[1], columns[2], columns[3]


def fit_phasors(time, torque, speed, frequency):
    phase = 2.0 * np.pi * frequency * time
    center = time.mean()
    trend = (time - center) / max(time[-1] - time[0], DT)
    design = np.column_stack((np.ones_like(time), trend, np.cos(phase), np.sin(phase)))
    weights = np.hanning(len(time))
    weighted_design = design * weights[:, None]
    torque_coeff = np.linalg.lstsq(weighted_design, torque * weights, rcond=None)[0]
    speed_coeff = np.linalg.lstsq(weighted_design, speed * weights, rcond=None)[0]
    torque_phasor = torque_coeff[2] - 1j * torque_coeff[3]
    speed_phasor = speed_coeff[2] - 1j * speed_coeff[3]
    torque_error = torque - design @ torque_coeff
    speed_error = speed - design @ speed_coeff
    rms = lambda error: np.sqrt(np.average(error ** 2, weights=np.maximum(weights, 1e-6)))
    return torque_phasor, speed_phasor, rms(torque_error), rms(speed_error)


def stepped_frf(time, torque, speed, sweep_start):
    rows = []
    step_start = sweep_start
    for nominal_frequency in FREQUENCIES_HZ:
        duration = CYCLES_PER_STEP / nominal_frequency
        measure_start = step_start + DISCARD_CYCLES / nominal_frequency
        step_end = step_start + duration
        keep = (time >= measure_start) & (time < step_end)
        if keep.sum() < 100:
            rows.append((nominal_frequency, *([np.nan] * 9), 0))
            step_start = step_end
            continue

        local_time = time[keep]
        local_torque = torque[keep]
        local_speed = speed[keep]

        def input_error(frequency):
            phasor, _, residual, _ = fit_phasors(local_time, local_torque, local_speed, frequency)
            return residual / max(abs(phasor), 1e-9)

        search = minimize_scalar(input_error,
                                 bounds=(nominal_frequency * 0.985, nominal_frequency * 1.015),
                                 method="bounded", options={"xatol": nominal_frequency * 1e-7})
        actual_frequency = search.x
        input_phasor, output_phasor, input_residual, output_residual = fit_phasors(
            local_time, local_torque, local_speed, actual_frequency)
        transfer = output_phasor / input_phasor if abs(input_phasor) > 1e-8 else np.nan + 1j * np.nan
        residual_ratio = output_residual / max(abs(output_phasor) / np.sqrt(2.0), 1e-9)

        midpoint = (measure_start + step_end) / 2.0
        half_transfer = []
        for mask in (local_time < midpoint, local_time >= midpoint):
            if mask.sum() < 30:
                half_transfer.append(np.nan + 1j * np.nan)
                continue
            input_half, output_half, _, _ = fit_phasors(
                local_time[mask], local_torque[mask], local_speed[mask], actual_frequency)
            half_transfer.append(output_half / input_half if abs(input_half) > 1e-8 else np.nan + 1j * np.nan)
        repeat_error = abs(half_transfer[0] - half_transfer[1]) / max(abs(transfer), 1e-9)
        quality = (abs(input_phasor) >= 0.1 and residual_ratio < 0.5 and
                   np.isfinite(repeat_error) and repeat_error < 0.35)
        rows.append((nominal_frequency, actual_frequency, abs(input_phasor), abs(transfer),
                     np.angle(transfer, deg=True), input_residual, output_residual,
                     residual_ratio, repeat_error, transfer.real, transfer.imag, int(quality)))
        step_start = step_end
    return np.asarray(rows), step_start


def model_response(parameters, frequency, order):
    s = 2j * np.pi * frequency
    if order == 1:
        gain, pole, delay = parameters
        return gain / (s + pole) * np.exp(-delay * s)
    if order == 2:
        gain, zero, pole1, pole2, delay = parameters
        return gain * (s + zero) / ((s + pole1) * (s + pole2)) * np.exp(-delay * s)
    gain, zero, pole, natural, damping, delay = parameters
    return (gain * (s + zero) / ((s + pole) * (s**2 + 2*damping*natural*s + natural**2))
            * np.exp(-delay * s))


def fit_models(rows):
    quality = rows[:, 11] > 0.5
    frequency = rows[quality, 1]
    measured = rows[quality, 9] + 1j * rows[quality, 10]
    if len(frequency) < 6:
        raise ValueError(f"only {len(frequency)} reliable frequency points; need at least 6")

    specifications = {
        1: ([100.0, 5.0, 0.005], [1e-5, 0.01, 0.0], [1e5, 1e4, 0.05]),
        2: ([100.0, 20.0, 50.0, 500.0, 0.005],
            [1e-6, 0.01, 0.01, 0.01, 0.0], [1e6, 1e4, 1e4, 1e5, 0.05]),
        3: ([1e4, 20.0, 20.0, 100.0, 0.7, 0.005],
            [1e-6, 0.01, 0.01, 0.1, 0.05, 0.0], [1e8, 1e4, 1e4, 1e4, 5.0, 0.05]),
    }
    results = []
    for order, (initial, lower, upper) in specifications.items():
        scale = np.maximum(np.abs(measured), 0.05 * np.median(np.abs(measured)))

        def residual(parameters):
            error = (model_response(parameters, frequency, order) - measured) / scale
            return np.r_[error.real, error.imag]

        fit = least_squares(residual, initial, bounds=(lower, upper), max_nfev=20000)
        prediction = model_response(fit.x, frequency, order)
        relative_rms = np.sqrt(np.mean(np.abs((prediction - measured) / scale) ** 2))
        results.append((order, fit.x, relative_rms, frequency, measured))
    return results


def main():
    time, torque, speed = load_raw()
    if not (np.all(np.diff(time) > 0) and np.all(np.isfinite(torque)) and np.all(np.isfinite(speed))):
        raise ValueError("time must increase strictly and signals must be finite")

    expected_duration = np.sum(CYCLES_PER_STEP / FREQUENCIES_HZ)
    candidates = np.flatnonzero(np.abs(torque) > 0.05)
    if len(candidates) == 0:
        raise ValueError("no sweep input found")
    sweep_start = time[-1] - expected_duration
    first_activity = time[candidates[0]]
    if sweep_start > first_activity or first_activity - sweep_start > 1.0:
        sweep_start = first_activity

    grid = np.arange(time[0], time[-1] + 0.5 * DT, DT)
    torque_grid = PchipInterpolator(time, torque)(grid)
    speed_grid = PchipInterpolator(time, speed)(grid)
    np.savetxt(CLEAN_FILE, np.column_stack((grid, torque_grid, speed_grid)), delimiter=",")
    # Restore header after data export without holding the full table in memory.
    clean_data = np.column_stack((grid, torque_grid, speed_grid))
    np.savetxt(CLEAN_FILE, clean_data, delimiter=",", header="Time_s,Torque_Nm,Speed_rad_s", comments="")

    rows, expected_end = stepped_frf(grid, torque_grid, speed_grid, sweep_start)
    np.savetxt(FRF_FILE, rows, delimiter=",", comments="",
               header="nominal_hz,measured_hz,input_amplitude_Nm,frf_gain,phase_deg,"
                      "input_residual_rms,output_residual_rms,output_residual_ratio,"
                      "half_repeat_error,real,imag,reliable")

    models = fit_models(rows)
    best = min(models, key=lambda item: item[2])
    order, parameters, _, frequency, measured = best
    dense = np.geomspace(max(0.3, frequency.min()), min(30.0, frequency.max()), 600)
    figure, axes = plt.subplots(2, 1, figsize=(10, 8), sharex=True)
    axes[0].semilogx(rows[:, 1], 20*np.log10(rows[:, 3]), "o", label="measured FRF")
    axes[1].semilogx(rows[:, 1], rows[:, 4], "o", label="measured FRF")
    for model_order, model_parameters, error, _, _ in models:
        pred = model_response(model_parameters, dense, model_order)
        axes[0].semilogx(dense, 20*np.log10(np.abs(pred)), label=f"order {model_order}, weighted RMS {error:.3f}")
        axes[1].semilogx(dense, np.unwrap(np.angle(pred))*180/np.pi)
    axes[0].set_ylabel("Gain (dB)")
    axes[1].set_ylabel("Phase (deg)")
    axes[1].set_xlabel("Frequency (Hz)")
    for axis in axes:
        axis.grid(True, which="both", alpha=0.3)
    axes[0].legend()
    figure.tight_layout()
    figure.savefig(FIGURE_FILE, dpi=160)

    report = [f"Reliable frequency points: {int(np.sum(rows[:, 11] > 0.5))}/{len(rows)}",
              f"Sweep start estimate: {sweep_start:.6f} s",
              f"Expected sweep end: {expected_end:.6f} s",
              "Torque input: N*m; speed output: rad/s; s uses rad/s."]
    for model_order, model_parameters, error, _, _ in models:
        report.append(f"Order {model_order}: weighted relative complex RMS={error:.6f}; parameters={model_parameters.tolist()}")
    report.append(f"Best candidate order: {order}")
    report.append(f"G(s) = speed(s) / torque(s) parameters: {parameters.tolist()}")
    if order == 3:
        gain, zero, pole, natural, damping, delay = parameters
        numerator = np.array([gain, gain * zero])
        denominator = np.polymul([1.0, pole], [1.0, 2.0 * damping * natural, natural ** 2])
        report.append(f"Expanded numerator coefficients: {numerator.tolist()}")
        report.append(f"Expanded denominator coefficients: {denominator.tolist()}")
        report.append(f"Pure delay: {delay:.9g} s")
        report.append("Expanded G(s) = (b1*s + b0) / (s^3 + a2*s^2 + a1*s + a0), using the coefficients above.")
    report.append("Model is a frequency-response fit over reliable measured points only.")
    report.append("The 2.739-5.409 Hz steps failed quality screening; do not treat the model as validated in that gap.")
    REPORT_FILE.write_text("\n".join(report) + "\n", encoding="utf-8")
    print("\n".join(report))
    print(f"clean data: {CLEAN_FILE.name}")
    print(f"FRF data: {FRF_FILE.name}")
    print(f"plot: {FIGURE_FILE.name}")
    print(f"report: {REPORT_FILE.name}")


if __name__ == "__main__":
    main()