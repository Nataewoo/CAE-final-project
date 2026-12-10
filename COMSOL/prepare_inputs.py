from pathlib import Path
import argparse
import csv
import json
import math

import numpy as np
from scipy.integrate import trapezoid
from scipy.io import loadmat


def integrate(rows):
    return sum((b[0] - a[0]) * (a[1] + b[1]) * 0.5 for a, b in zip(rows, rows[1:]))


def whole_braking(source):
    by_system = {}
    with (source / "AB_transition_summary.csv").open(newline="", encoding="utf-8-sig") as stream:
        for row in csv.DictReader(stream):
            if row["Window"] == "Whole_braking":
                by_system[row["Model"][0]] = row
    if set(by_system) != {"A", "B"}:
        raise ValueError("Whole_braking rows for both systems are required")
    return by_system


def prepare(source, output):
    config = loadmat(source / "raw_histories.mat", variable_names=["P"], simplify_cells=True)["P"]
    if config["test"] != 2:
        raise ValueError("This setup uses Test2")
    event = whole_braking(source)
    t_pedal = float(config["input_time"])
    speed_kmh = round(3.6 * float(config["v0"]), 10)
    road_mu = float(config["road_mu"])
    stride = max(1, round(0.001 / float(config["export_dt"])))
    cases = {}
    for case in "AB":
        summary = event[case]
        if not math.isclose(float(summary["Start_s"]), t_pedal, abs_tol=1e-8):
            raise ValueError(f"Pedal time mismatch in case {case}")
        if not math.isclose(float(summary["StartVehicle_kmh"]), speed_kmh, abs_tol=1e-7):
            raise ValueError(f"Initial speed mismatch in case {case}")
        t_stop = float(summary["End_s"])
        duration = round(t_stop - t_pedal, 10)
        rows = []
        with (source / f"{case}_FL_loads.csv").open(newline="", encoding="utf-8-sig") as stream:
            for row in csv.DictReader(stream):
                t = round(float(row["time_s"]), 10)
                if t_pedal <= t <= t_stop:
                    power = float(row["Pfriction_both_faces_W"])
                    force = float(row["Fclamp_one_face_N"])
                    omega = float(row["omega_radps"])
                    torque = float(row["Tfriction_Nm"])
                    if not math.isclose(power, abs(torque * omega), abs_tol=1e-10, rel_tol=1e-10):
                        raise ValueError(f"Power mismatch in case {case} at t={t}")
                    rows.append((round(t - t_pedal, 10), power, omega, force))
        if not rows or rows[0][0] != 0 or rows[-1][0] != duration:
            raise ValueError(f"Incomplete input time range for case {case}")
        peak = max(range(len(rows)), key=lambda i: rows[i][1])
        row_indices = sorted(set(range(0, len(rows), stride)) | {len(rows) - 1, peak})
        reduced = [rows[i] for i in row_indices]
        source_energy = integrate(rows)
        input_energy = integrate(reduced)
        if not math.isclose(source_energy, input_energy, rel_tol=5e-5, abs_tol=1e-8):
            raise ValueError(f"Excessive energy change from resampling case {case}")
        cases[case] = {
            "stop_from_pedal_s": duration,
            "source_FL_energy_J": source_energy,
            "comsol_FL_input_energy_J": input_energy,
            "FL_peak_power_W": rows[peak][1],
            "ABS_active_s": float(summary["ABSactive_s"]),
        }
        with (output / f"{case}_FL_import.csv").open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("% time_from_pedal_s", "friction_power_both_faces_W", "omega_radps", "clamp_one_face_N"))
            writer.writerows(reduced)

    metadata = {
        "source_run": source.name, "speed_kmh": speed_kmh, "road_mu": road_mu,
        "pedal_time_s": t_pedal, "emb_blend_active": bool(config["emb_blend_active"]),
        "cases": cases,
    }
    (output / "Run_Metadata.json").write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
    parameters = [
        f"run_speed_kmh {speed_kmh:g}",
        f"road_mu {road_mu:g}",
        *(f"t_end_{case} {data['stop_from_pedal_s']:g}[s]" for case, data in cases.items()),
    ]
    (output / "run_parameters.txt").write_text("\n".join(parameters) + "\n", encoding="ascii")
    print(json.dumps(metadata))


def read_columns(path, names):
    with path.open(newline="", encoding="utf-8-sig") as stream:
        header = next(csv.reader(stream))
        return np.loadtxt(stream, delimiter=",", usecols=[header.index(name) for name in names], ndmin=2)


def prepare_strong(source, output, pedal_time):
    """Use the exported wheel histories and raw standstill flags directly."""
    with (source / "AB_metrics.csv").open(newline="", encoding="utf-8-sig") as stream:
        records = list(csv.DictReader(stream))
    groups = {}
    for record in records:
        case = record["Case"]
        road = float(record["RoadMu"])
        system = case.split("-", maxsplit=1)[0]
        systems = groups.setdefault(road, {})
        if system in systems or system not in ("A", "B"):
            raise ValueError(f"Unexpected or duplicate system for case {case}")
        systems[system] = record

    for road, systems in sorted(groups.items(), reverse=True):
        if set(systems) != {"A", "B"}:
            raise ValueError(f"Missing system for road mu={road:g}")
        subfolder = output / ("mu_" + f"{road:g}".replace(".", ""))
        subfolder.mkdir(parents=True, exist_ok=True)
        metadata = {"source_run": source.name, "road_mu": road, "pedal_time_s": pedal_time, "cases": {}}
        energy_rows = []
        for system in "AB":
            record = systems[system]
            case = record["Case"]
            raw = read_columns(source / "raw" / f"{case}_raw_history.csv",
                ("time_s", "v_mps", "standstill", "dref_mps2"))
            time = raw[:, 0]
            start = int(np.searchsorted(time, pedal_time))
            stopped = np.flatnonzero((time >= pedal_time) & (raw[:, 2] > 0.5))
            if start >= len(time) or abs(time[start] - pedal_time) > 1e-8 or stopped.size == 0:
                raise ValueError(f"Pedal time or standstill not recorded in {case}")
            stop = int(stopped[0])
            if stop <= start:
                raise ValueError(f"Braking interval has no samples in {case}")
            speed = round(float(raw[start, 1] * 3.6), 10)
            peak_ref = round(float(np.max(raw[start:stop+1, 3])), 10)
            for name, value in (("speed_kmh", speed), ("peak_ref_decel_mps2", peak_ref)):
                if name in metadata and not math.isclose(metadata[name], value, abs_tol=1e-8):
                    raise ValueError(f"A/B {name} differ at mu={road:g}")
                metadata[name] = value

            interval = slice(start, stop+1)
            brake_time = np.round(time[interval] - pedal_time, 10)
            if not np.all(np.diff(brake_time) > 0):
                raise ValueError(f"Braking timestamps must increase in {case}")
            active_columns = ("Time_s", "WheelAngularVelocity_radps", "FrictionBrakeTorque_Nm",
                "ClampingForce_N", "CumulativeFrictionEnergy_J")
            wheel_series = {}
            stats = {}
            for wheel in ("FL", "FR", "RL", "RR"):
                log = read_columns(source / "comsol" / f"{case}_{wheel}_comsol.csv", active_columns)
                if not np.array_equal(log[:, 0], time) or not np.all(np.isfinite(log[interval])):
                    raise ValueError(f"Wheel history does not match raw time in {case} {wheel}")
                block = log[interval]
                power = np.abs(block[:, 1] * block[:, 2])
                source_energy = float(trapezoid(power, brake_time))
                export_energy = float(block[-1, 4] - block[0, 4])
                if not math.isclose(source_energy, export_energy, rel_tol=1e-8, abs_tol=1e-7):
                    raise ValueError(f"Wheel energy differs from recorded energy in {case} {wheel}")
                wheel_series[wheel] = block[:, 1:4]
                stats[wheel] = source_energy
                energy_rows.append({
                    "case": case, "system": system, "wheel": wheel, "energy_J": source_energy,
                    "peak_power_W": float(np.max(power)), "stop_from_pedal_s": float(brake_time[-1]),
                })

                if wheel == "FL":
                    stride = max(1, round(0.001 / float(np.median(np.diff(brake_time)))))
                    peak = int(np.argmax(power))
                    keep = np.unique(np.r_[np.arange(0, len(brake_time), stride), peak, len(brake_time)-1])
                    input_energy = float(trapezoid(power[keep], brake_time[keep]))
                    if not math.isclose(source_energy, input_energy, rel_tol=5e-5, abs_tol=1e-8):
                        raise ValueError(f"Excessive energy change from resampling {case}")
                    np.savetxt(subfolder / f"{system}_FL_import.csv",
                        np.column_stack((brake_time, power, block[:, 1], block[:, 3]))[keep],
                        header="time_from_pedal_s,friction_power_both_faces_W,omega_radps,clamp_one_face_N",
                        comments="% ", fmt="%.15g", delimiter=",")
                    metadata["cases"][system] = {
                        "case": case, "stop_from_pedal_s": float(brake_time[-1]),
                        "source_FL_energy_J": source_energy, "comsol_FL_input_energy_J": input_energy,
                        "FL_peak_power_W": float(power[peak]), "ABS_active_s": float(record["ABSactive_s"]),
                    }

            if not np.array_equal(wheel_series["FL"], wheel_series["FR"]):
                raise ValueError(f"Front-left and front-right wheel histories differ in {case}")
            vehicle_energy = sum(stats.values())
            if not math.isclose(vehicle_energy, float(record["FrictionEnergy_J"]), rel_tol=1e-6):
                raise ValueError(f"Four-wheel energy differs from AB_metrics in {case}")
            metadata["cases"][system]["front_energy_fraction"] = (stats["FL"] + stats["FR"]) / vehicle_energy

        (subfolder / "Run_Metadata.json").write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
        parameters = [f"run_speed_kmh {metadata['speed_kmh']:g}", f"road_mu {road:g}",
            *(f"t_end_{case} {data['stop_from_pedal_s']:.10g}[s]" for case, data in metadata["cases"].items())]
        (subfolder / "run_parameters.txt").write_text("\n".join(parameters) + "\n", encoding="ascii")
        with (subfolder / "Wheel_Load_Verification.csv").open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=energy_rows[0])
            writer.writeheader()
            writer.writerows(energy_rows)
        print(json.dumps(metadata))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Prepare Test2 front-left brake inputs for COMSOL.")
    parser.add_argument("run_folder", type=Path)
    parser.add_argument("output_folder", type=Path)
    parser.add_argument("--pedal-time", type=float, default=1.0, help="Pedal onset in the strong-brake export.")
    args = parser.parse_args()
    args.output_folder.mkdir(parents=True, exist_ok=True)
    if (args.run_folder / "AB_metrics.csv").is_file() and (args.run_folder / "comsol").is_dir():
        prepare_strong(args.run_folder, args.output_folder, args.pedal_time)
    else:
        prepare(args.run_folder, args.output_folder)