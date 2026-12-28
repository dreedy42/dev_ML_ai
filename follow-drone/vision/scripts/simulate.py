"""Fly the follow code against a simulated walking person and say how well it followed.

    python scripts/simulate.py                       # the standard walk, 70 s
    python scripts/simulate.py --path zigzag --display
    python scripts/simulate.py --all                 # every walking pattern, one line each
    python scripts/simulate.py --plot sim.png        # top view of both paths and the distance over time

See followdrone/sim.py for what the simulation does and does not model.
"""
import argparse
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from followdrone.config import load_config        # noqa: E402
from followdrone.sim import SimConfig, sim_config, simulate     # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--path", default="walk", choices=["walk", "zigzag", "jog", "stop_go", "still"])
p.add_argument("--seconds", type=float, default=70.0)
p.add_argument("--gust", type=float, default=SimConfig.gust, help="wind push, m/s^2")
p.add_argument("--lag", type=int, default=SimConfig.latency_frames, help="camera delay in frames")
p.add_argument("--hfov", type=float, help="camera field of view in degrees (default: the config's)")
p.add_argument("--config", default=str(pathlib.Path(__file__).resolve().parents[1] / "config" / "pi5.yaml"),
               help="settings file to fly with (default: the drone's, config/pi5.yaml)")
p.add_argument("--seed", type=int, default=SimConfig.seed, help="which random wind: try several")
p.add_argument("--display", action="store_true", help="show what the drone's camera sees")
p.add_argument("--all", action="store_true", help="run every walking pattern")
p.add_argument("--plot", help="save a plot of the run to this PNG (needs matplotlib)")
args = p.parse_args()


def one(path):
    cfg = sim_config(load_config(args.config))
    if args.hfov:
        cam = cfg.camera
        cam.hfov_deg, cam.fx, cam.fy, cam.cx, cam.cy, cam.dist = args.hfov, 0.0, 0.0, 0.0, 0.0, []   # not the calibrated lens
    return simulate(cfg, SimConfig(duration_s=args.seconds, path=path, gust=args.gust, latency_frames=args.lag, seed=args.seed),
                    display=args.display), cfg


cfg = load_config(args.config)
print(f"{pathlib.Path(args.config).name}: top speed {cfg.follow.forward.limit} m/s, floor {cfg.behaviour.min_alt_m} m, "
      f"lens {args.hfov or cfg.camera.hfov_deg:.0f} deg, wind {args.gust}, seed {args.seed}")
if args.all:
    for path in ("walk", "zigzag", "stop_go", "jog"):
        rep, _ = one(path)
        print(f"{path:8s} in view {rep.in_view_pct:4.0f} %   distance error median {rep.distance_median_err_m:.2f} m, "
              f"95 % {rep.distance_p95_err_m:.2f} m   closest {rep.closest_m:.1f} m   pointing 95 % {rep.bearing_p95_deg:.1f} deg")
    raise SystemExit(0)

rep, cfg = one(args.path)
print(rep.summary())
if args.plot:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    tr = list(zip(*rep.trace))
    fig, (a, b) = plt.subplots(1, 2, figsize=(11, 4.6), gridspec_kw={"width_ratios": [1, 1.3]})
    a.plot(tr[5], tr[4], color="#d62728", lw=2, label="person")
    a.plot(tr[2], tr[1], color="#1f77b4", lw=1.5, label="drone")
    a.set_aspect("equal")
    a.set_xlabel("east (m)")
    a.set_ylabel("north (m)")
    a.legend(frameon=False)
    a.set_title("Seen from above")
    b.plot(tr[0], tr[6], color="#1f77b4", lw=1.5, label="distance on the ground")
    b.axhline(cfg.follow.target_range_m, color="0.4", ls="--", lw=1, label="wanted")
    b.axhline(cfg.follow.min_range_m, color="#d62728", ls=":", lw=1, label="never closer than")
    b.set_xlabel("time (s)")
    b.set_ylabel("metres")
    b.legend(frameon=False, loc="upper right")
    b.set_title("Distance to the person")
    for ax in (a, b):
        ax.spines[["top", "right"]].set_visible(False)
    fig.tight_layout()
    fig.savefig(args.plot, dpi=150)
    print(f"saved {args.plot}")
