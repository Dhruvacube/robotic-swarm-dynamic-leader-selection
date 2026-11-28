"""
main.py — CLI Entry Point for the Aerospace & Ground Robotic Swarm
Dynamic Leader Selection Simulator.
"""

from __future__ import annotations
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from simulation import OldAlgorithmSimulation, Simulation
from swarm_config import SimulationConfig
from visualizer import Visualizer


def parse_args():
    parser = argparse.ArgumentParser(description="Swarm Dynamic Leader Selection Simulator")
    parser.add_argument(
        "--scenario", type=str, default="normal",
        choices=["normal", "fault", "stable", "compare", "partition"],
        help="Scenario preset to execute"
    )
    parser.add_argument("--robots", type=int, default=6, help="Number of agents (default: 6)")
    parser.add_argument("--steps", type=int, default=350, help="Simulation steps (default: 350)")
    parser.add_argument("--dim", type=int, default=3, choices=[2, 3], help="Spatial dimension (2=UGV, 3=UAV)")
    parser.add_argument("--seed", type=int, default=42, help="Random seed")
    parser.add_argument("--no-show", action="store_true", help="Save figures without interactive window")
    parser.add_argument("--save", type=str, default=None, help="Output dashboard PNG path")
    return parser.parse_args()


def build_config(args) -> SimulationConfig:
    cfg = SimulationConfig(
        num_robots=args.robots,
        total_steps=args.steps,
        random_seed=args.seed,
    )
    cfg.formation.spatial_dim = args.dim

    if args.scenario == "stable":
        cfg.fault_schedule = {}
    elif args.scenario == "fault":
        cfg.fault_schedule = {
            70: ("leader", "sensor_degrade"),
            120: ("leader", "battery_drain"),
            180: ("leader", "crash"),
            240: (min(args.robots - 1, 4), "byzantine_liar"),
            290: ("leader", "sensor_fail"),
        }
    elif args.scenario == "partition":
        half_group = list(range(args.robots // 2))
        cfg.rf_channel.partition_schedule = [(100, 200, half_group)]
        cfg.fault_schedule = {140: ("leader", "crash")}
    elif args.scenario == "compare":
        cfg.fault_schedule = {
            90: ("leader", "sensor_degrade"),
            180: ("leader", "crash"),
            250: (min(args.robots - 1, 3), "byzantine_liar"),
        }
    return cfg


def run_single(args, cfg: SimulationConfig) -> None:
    sim = Simulation(cfg)
    swarm = sim.run(verbose=True)

    default_dir = os.path.join(os.path.dirname(__file__), "..", "images")
    os.makedirs(default_dir, exist_ok=True)
    save_path = args.save or os.path.join(default_dir, f"dashboard_{args.scenario}.png")
    viz = Visualizer(swarm, cfg)
    viz.dashboard(save_path=save_path, show=not args.no_show)


def run_comparison(args, cfg: SimulationConfig) -> None:
    sim_new = Simulation(cfg)
    swarm_new = sim_new.run(verbose=True)

    sim_old = OldAlgorithmSimulation(cfg)
    swarm_old = sim_old.run(verbose=False)

    def count_transitions(h):
        return sum(1 for i in range(1, len(h)) if h[i] != h[i - 1])

    new_t = count_transitions(swarm_new.leader_id_history)
    old_t = count_transitions(swarm_old.leader_id_history)
    reduction = ((old_t - new_t) / max(old_t, 1)) * 100.0
    print(f"\nBaseline transitions: {old_t} | Proposed TALA transitions: {new_t} ({reduction:.1f}% reduction)")

    default_dir = os.path.join(os.path.dirname(__file__), "..", "images")
    os.makedirs(default_dir, exist_ok=True)
    viz = Visualizer(swarm_new, cfg)
    viz.dashboard(save_path=args.save or os.path.join(default_dir, "dashboard_improved.png"), show=False)

    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(8, 5))
    fig.patch.set_facecolor("#1A1A2E")
    Visualizer.plot_flapping_comparison(swarm_new, swarm_old, ax)
    comp_path = os.path.join(default_dir, "comparison.png")
    fig.savefig(comp_path, dpi=160, facecolor="#1A1A2E")
    plt.close(fig)
    print(f"Comparison chart saved to {comp_path}")


def main() -> None:
    args = parse_args()
    cfg = build_config(args)
    if args.scenario == "compare":
        run_comparison(args, cfg)
    else:
        run_single(args, cfg)


if __name__ == "__main__":
    main()
