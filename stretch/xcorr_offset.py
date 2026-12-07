"""Stretch ST2: ước lượng τ bằng cross-correlation yaw-rate odom ↔ LiDAR. Xem docs/STRETCH.md."""
from pathlib import Path
import sys
import json
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from lib.io import load_log, write_json
from lib import plots
import matplotlib.pyplot as plt


def main():
    log = load_log()
    lidar = log.lidar
    times, angles = [], []
    # Include acceleration into S3: constant yaw rate alone cannot identify a lag.
    start, end = log.segment("S3")
    for sid, stamp in enumerate(lidar["scan_stamp"]):
        if not start - 0.8 <= stamp <= end + 0.5:
            continue
        mask = (lidar["scan_id"] == sid) & (lidar["label"] == 0)
        points = lidar["points"][mask]
        if len(points) < 20:
            continue
        xy = points[:, :2]
        _, _, vh = np.linalg.svd(xy - xy.mean(axis=0), full_matrices=False)
        direction = vh[0]
        angles.append(np.arctan2(direction[1], direction[0]))
        times.append(stamp + points[:, 3].mean())
    times = np.asarray(times)
    angles = np.unwrap(2 * np.asarray(angles)) / 2
    query = 0.5 * (times[1:] + times[:-1])
    lidar_rate = -np.diff(angles) / np.diff(times)
    odom_t = log.odom["t"]
    yaw = np.unwrap(log.odom["yaw"])
    # Compare the same interval-averaged rate for both sensors.
    grid = np.arange(-50.0, 250.01, 0.25)
    correlations = []
    for lag in grid / 1000:
        left, right = times[:-1] - lag, times[1:] - lag
        if left.min() < odom_t[0] or right.max() > odom_t[-1]:
            correlations.append(float("nan"))
            continue
        rate = (np.interp(right, odom_t, yaw) - np.interp(left, odom_t, yaw)) / np.diff(times)
        correlations.append(float(np.corrcoef(lidar_rate, rate)[0, 1]))
    best = int(np.nanargmax(correlations))
    tau_ms = float(grid[best])
    core = json.loads((ROOT / "results/cp5_time.json").read_text(encoding="utf-8"))
    # The camera result is read only after the independent LiDAR/odom estimate.
    out = {"mshv": log.meta["mshv"], "tau_xcorr_ms": tau_ms,
           "tau_camera_ms": core["tau_ms"], "difference_ms": tau_ms - core["tau_ms"],
           "correlation": correlations[best], "grid_ms": grid.tolist(),
           "correlations": correlations, "n_intervals": len(query),
           "method": "wall PCA angle, interval yaw rate, normalized cross-correlation",
           "limitation": "Uses transitions into rotation; constant-rate S3 alone cannot identify lag. Rolling scan wall angle has motion bias."}
    write_json(ROOT / "results/stretch_ST2.json", out)
    fig, ax = plt.subplots(figsize=(6, 3.2))
    ax.plot(grid, correlations)
    ax.axvline(tau_ms, linestyle=":", label=f"LiDAR/odom: {tau_ms:.2f} ms")
    ax.axvline(core["tau_ms"], linestyle="--", label="Camera reference")
    ax.set(xlabel="Lag (ms)", ylabel="Correlation", title="ST2: yaw-rate alignment")
    ax.legend()
    plots._save(fig, ROOT / "results/stretch_ST2.png")
    print(json.dumps({k: v for k, v in out.items() if k not in ("grid_ms", "correlations")}, indent=2))


if __name__ == "__main__":
    main()
