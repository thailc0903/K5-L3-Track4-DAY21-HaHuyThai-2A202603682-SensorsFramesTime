"""Stretch ST3: RMS tái chiếu so với sai số f khi bàn cờ phủ ít hoặc phủ đều ảnh. Xem docs/STRETCH.md."""
from pathlib import Path
import sys
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from lib.io import write_json
from lib import plots
import matplotlib.pyplot as plt


def experiment(mode, seed):
    rng = np.random.default_rng(seed)
    gx, gy = np.meshgrid(np.arange(9), np.arange(6))
    board = np.column_stack([(gx.ravel() - 4) * 0.035,
                             (gy.ravel() - 2.5) * 0.035, np.zeros(gx.size)])
    rows = []
    for _ in range(16):
        ax, ay = rng.uniform(-0.35, 0.35, 2)
        rx = np.array([[1, 0, 0], [0, np.cos(ax), -np.sin(ax)], [0, np.sin(ax), np.cos(ax)]])
        ry = np.array([[np.cos(ay), 0, np.sin(ay)], [0, 1, 0], [-np.sin(ay), 0, np.cos(ay)]])
        z = rng.uniform(1.2, 1.8)
        extent = 0.025 if mode == "center" else 0.48
        center = rng.uniform(-extent, extent, 2)
        p = board @ (ry @ rx).T + np.array([center[0] * z, center[1] * z * 0.55, z])
        rows.append(p[:, :2] / p[:, 2:3])
    xy = np.concatenate(rows)
    r2 = np.sum(xy ** 2, axis=1)
    # Known board poses and principal point; estimate f and radial coefficients jointly.
    design = np.stack([xy, xy * r2[:, None], xy * r2[:, None] ** 2], axis=-1).reshape(-1, 3)
    truth = np.array([800.0, 800.0 * -0.18, 800.0 * 0.06])
    observed = design @ truth + rng.normal(0, 0.5, design.shape[0])
    fit = np.linalg.lstsq(design, observed, rcond=None)[0]
    residual = (observed - design @ fit).reshape(-1, 2)
    return {"f_est_px": float(fit[0]), "f_error_px": float(abs(fit[0] - 800)),
            "rms_px": float(np.sqrt(np.mean(np.sum(residual ** 2, axis=1)))),
            "condition_number": float(np.linalg.cond(design)),
            "radius_max": float(np.sqrt(r2.max()))}


def main():
    out = {"f_true_px": 800.0, "n_seeds": 30, "noise_std_px": 0.5,
           "assumptions": "Planar 9x6 board, 16 known poses, fixed principal point; jointly fit f, f*k1, f*k2. Conditional calibration, not full pose estimation."}
    for mode in ("center", "full"):
        runs = [experiment(mode, seed) for seed in range(30)]
        out[mode] = {"runs": runs, **{key + "_median": float(np.median([r[key] for r in runs]))
                                          for key in runs[0]}}
    write_json(ROOT / "results/stretch_ST3.json", out)
    fig, axes = plt.subplots(1, 2, figsize=(7, 3))
    for ax, key, label in zip(axes, ("rms_px", "f_error_px"), ("Reprojection RMS (px)", "Absolute f error (px)")):
        ax.boxplot([[r[key] for r in out[mode]["runs"]] for mode in ("center", "full")], tick_labels=["Center", "Full"])
        ax.set_ylabel(label)
    plots._save(fig, ROOT / "results/stretch_ST3.png")
    for mode in ("center", "full"):
        print(mode, {k: v for k, v in out[mode].items() if k != "runs"})


if __name__ == "__main__":
    main()
