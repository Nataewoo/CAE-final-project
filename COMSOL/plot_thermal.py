from pathlib import Path
import csv
import argparse
import json
import math

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.integrate import cumulative_trapezoid, trapezoid


ROOT = Path(__file__).resolve().parent
FIELDS = (
    "time_s power_both_W clamp_N omega_radps disc_max_rise_K pad_max_rise_K "
    "disc_avg_rise_K pad_avg_rise_K energy_input_J energy_exterior_J energy_stored_J "
    "one_face_area_m2"
).split()
COLORS = {"A": "#245bac", "B": "#c04c11"}


def read_comsol(path):
    try:
        data = np.loadtxt(path, comments="%")
    except ValueError:
        data = np.loadtxt(path, comments="%", delimiter=",")
    if data.shape[1] == len(FIELDS) + 1:
        np.testing.assert_allclose(data[:, 0], data[:, 1])
        data = data[:, 1:]
    if data.shape[1] != len(FIELDS):
        raise ValueError(f"Unexpected table dimensions {data.shape}")
    time_steps = np.diff(data[:, 0])
    if not np.all(np.isfinite(data)) or np.any(time_steps < -1e-10):
        raise ValueError("COMSOL export must have finite values and ordered time.")
    repeat = np.abs(time_steps) <= 1e-10
    if np.any(repeat):
        np.testing.assert_allclose(data[1:][repeat], data[:-1][repeat], rtol=1e-8, atol=1e-9)
        data = data[np.r_[True, ~repeat]]
    return dict(zip(FIELDS, data.T))


def report(root):
    metadata = json.loads((root / "Run_Metadata.json").read_text(encoding="utf-8"))
    plt.rcParams.update({
        "font.size": 10, "axes.spines.top": False, "axes.spines.right": False,
        "text.color": "#233044", "axes.labelcolor": "#263247",
        "xtick.color": "#455269", "ytick.color": "#455269",
        "figure.facecolor": "white",
    })
    fig, axes = plt.subplots(2, 2, figsize=(10.4, 7.0), layout="constrained")
    summary = []
    for case in "AB":
        load = np.loadtxt(root / f"{case}_FL_import.csv", comments="%", delimiter=",")
        native = root / f"{case}_FL_thermal.txt"
        if native.exists():
            d = read_comsol(native)
        else:
            data = np.loadtxt(root / f"{case}_FL_thermal.csv", delimiter=",", skiprows=1)
            d = dict(zip(FIELDS, data.T))
        t = d["time_s"]
        reference_energy = trapezoid(load[:, 1], load[:, 0])
        energy_error = 100 * (d["energy_input_J"][-1] - reference_energy) / reference_energy
        np.testing.assert_allclose(t[[0, -1]], load[[0, -1], 0], atol=1e-8)
        balance = d["energy_input_J"] - d["energy_stored_J"] - d["energy_exterior_J"]
        disc_peak = int(np.argmax(d["disc_max_rise_K"]))
        pad_peak = int(np.argmax(d["pad_max_rise_K"]))
        case_meta = metadata["cases"][case]
        summary.append({
            "system": case, "case": case_meta.get("case", case), "source_run": metadata["source_run"], "speed_kmh": metadata["speed_kmh"],
            "road_mu": metadata["road_mu"], "ABS_active_s": case_meta["ABS_active_s"], "stop_time_from_pedal_s": t[-1],
            "peak_friction_kW": np.max(load[:, 1]) / 1000,
            "simulink_input_kJ": reference_energy / 1000,
            "comsol_input_kJ": d["energy_input_J"][-1] / 1000,
            "input_difference_percent": energy_error,
            "final_balance_residual_percent": 100 * balance[-1] / reference_energy,
            "disc_peak_C": d["disc_max_rise_K"][disc_peak] + 20,
            "disc_peak_time_s": t[disc_peak],
            "pad_peak_C": d["pad_max_rise_K"][pad_peak] + 20,
            "pad_peak_time_s": t[pad_peak],
            "disc_stop_max_C": d["disc_max_rise_K"][-1] + 20,
            "pad_stop_max_C": d["pad_max_rise_K"][-1] + 20,
            "one_face_area_mm2": d["one_face_area_m2"][-1] * 1e6,
        })
        rgb = COLORS[case]
        style = "-" if case == "A" else "--"
        axes[0, 0].plot(load[:, 0], load[:, 1] / 1000, color=rgb, linestyle=style, label=f"System {case}", lw=1.1)
        axes[0, 1].plot(load[:, 0], cumulative_trapezoid(load[:, 1], load[:, 0], initial=0) / 1000,
                        color=rgb, linestyle=style, label=f"System {case}", lw=2.0)
        axes[1, 0].plot(t, d["disc_max_rise_K"] + 20, color=rgb, linestyle=style, lw=2.0)
        axes[1, 0].scatter(t[disc_peak], d["disc_max_rise_K"][disc_peak] + 20, color=rgb, s=22, zorder=5)
        axes[1, 1].plot(t, d["pad_max_rise_K"] + 20, color=rgb, linestyle=style, lw=2.0)
        axes[1, 1].scatter(t[pad_peak], d["pad_max_rise_K"][pad_peak] + 20, color=rgb, s=22, zorder=5)
        np.savetxt(root / f"{case}_FL_thermal.csv", np.column_stack(tuple(d.values())),
                   delimiter=",", header=",".join(FIELDS), comments="", fmt="%.10g")
    titles = [
        ("Friction power · Simulink", "Power (kW)"),
        ("Cumulative friction energy · Simulink", "Energy (kJ)"),
        ("Maximum disc temperature · COMSOL", "Temperature (°C)"),
        ("Maximum pad temperature · COMSOL", "Temperature (°C)"),
    ]
    for ax, (title, ylabel) in zip(axes.flat, titles):
        ax.set_title(title, loc="left", fontsize=11, fontweight="bold")
        ax.set_xlabel("Time after brake-pedal input (s)")
        ax.set_ylabel(ylabel)
        ax.set_xlim(0, math.ceil(max(x["stop_time_from_pedal_s"] for x in summary)))
        ax.grid(axis="y", alpha=0.22)
    fig.suptitle(f"Test2 | Front-left brake · {metadata['speed_kmh']:g} km/h · road μ {metadata['road_mu']:g}", fontsize=16, fontweight="bold", x=0.012, ha="left")
    axes[0, 1].legend(loc="lower right", frameon=False)
    fig.savefig(root / "Test2_FL_Thermal_Comparison.png", dpi=180)
    plt.close(fig)
    with (root / "Test2_FL_Summary.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(summary[0]))
        writer.writeheader()
        writer.writerows(summary)
    for row in summary:
        print(row)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Plot a COMSOL Test2 result folder.")
    parser.add_argument("result_folder", type=Path, nargs="?", default=ROOT)
    report(parser.parse_args().result_folder)
