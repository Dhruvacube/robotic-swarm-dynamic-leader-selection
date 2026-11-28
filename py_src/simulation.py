"""
Simulation — Time-stepped swarm simulation driver and baseline runners
for T-AES experimental comparisons (Proposed TALA, Simple Max, Bully,
Raft-Lite, and Static TOPSIS).
"""

from __future__ import annotations
import copy
import time
from swarm import Swarm
from swarm_config import SimulationConfig


class Simulation:
    """Executes a configured 3-D UAV or 2-D Rover swarm simulation."""

    def __init__(self, config: SimulationConfig | None = None):
        self.cfg = copy.deepcopy(config) if config is not None else SimulationConfig()
        self.swarm = Swarm(self.cfg)
        self.wall_time = 0.0

    def run(self, verbose: bool = True) -> Swarm:
        dim_label = f"{self.cfg.formation.spatial_dim}D"
        if verbose:
            print("=" * 66)
            print(
                f"  SWARM SIMULATION [{dim_label}] -- {self.cfg.num_robots} agents, "
                f"{self.cfg.total_steps} steps, algo='{self.cfg.election.algorithm}'"
            )
            print("=" * 66)

        t0 = time.perf_counter()
        for step in range(self.cfg.total_steps):
            self.swarm.step(step, verbose=verbose)

            if verbose and step % 50 == 0:
                ldr = self.swarm.leader
                ldr_str = f"R{ldr.id}" if ldr else "NONE"
                alive = len(self.swarm.alive_robots)
                lam2 = self.swarm.algebraic_conn_history[-1]
                print(
                    f"  Step {step:>4d} | Leader: {ldr_str:>4s} | "
                    f"Alive: {alive}/{self.cfg.num_robots} | "
                    f"lambda2: {lam2:.2f} | {self._score_str()}"
                )

        self.wall_time = time.perf_counter() - t0
        if verbose:
            print()
            print(self.swarm.summary())
            print(f"Completed in {self.wall_time:.2f}s")
        return self.swarm

    def _score_str(self) -> str:
        parts = []
        for r in self.swarm.robots:
            tag = "*" if r.is_leader else " "
            if r.is_alive:
                parts.append(f"R{r.id}{tag}{r.leader_score:.2f}")
            else:
                parts.append(f"R{r.id}X")
        return " ".join(parts)


class OldAlgorithmSimulation:
    """
    Baseline 1: Original unweighted sensor-sum selection without hysteresis,
    consensus, link awareness, or Byzantine trust filtering.
    """

    def __init__(self, config: SimulationConfig | None = None):
        self.cfg = copy.deepcopy(config) if config is not None else SimulationConfig()
        self.cfg.election.algorithm = "old_simple_max"
        self.cfg.election.hysteresis_threshold = 0.0
        self.cfg.election.adaptive_hysteresis = False
        self.cfg.election.consensus_quorum = 0.0
        self.cfg.election.adaptive_weights = False
        self.cfg.election.enable_trust_filter = False
        self.cfg.sensor_weights.imu = 1.0
        self.cfg.sensor_weights.ultrasonic = 1.0
        self.cfg.sensor_weights.ir = 1.0
        self.cfg.sensor_weights.gps = 1.0
        self.cfg.sensor_weights.encoder = 1.0
        self.cfg.election.alpha = 1.0
        self.cfg.election.beta = 0.0
        self.cfg.election.gamma = 0.0
        self.cfg.election.delta = 0.0
        self.swarm = Swarm(self.cfg)

    def run(self, verbose: bool = False) -> Swarm:
        for step in range(self.cfg.total_steps):
            self.swarm.step(step, verbose=verbose)
        return self.swarm


def make_baseline_config(base_cfg: SimulationConfig, variant: str) -> SimulationConfig:
    """Factory producing cleanly configured baseline or ablation variants."""
    cfg = copy.deepcopy(base_cfg)
    if variant == "proposed":
        cfg.election.algorithm = "proposed"
        cfg.election.adaptive_hysteresis = True
        cfg.election.adaptive_weights = True
        cfg.election.consensus_quorum = 0.50
        cfg.election.enable_trust_filter = True
    elif variant == "old_simple_max":
        cfg.election.algorithm = "old_simple_max"
        cfg.election.hysteresis_threshold = 0.0
        cfg.election.adaptive_hysteresis = False
        cfg.election.consensus_quorum = 0.0
        cfg.election.adaptive_weights = False
        cfg.election.enable_trust_filter = False
        cfg.sensor_weights.imu = cfg.sensor_weights.ultrasonic = cfg.sensor_weights.ir = 1.0
        cfg.sensor_weights.gps = cfg.sensor_weights.encoder = 1.0
        cfg.election.alpha, cfg.election.beta, cfg.election.gamma, cfg.election.delta = 1.0, 0.0, 0.0, 0.0
    elif variant == "bully":
        cfg.election.algorithm = "bully"
        cfg.election.hysteresis_threshold = 0.0
        cfg.election.adaptive_hysteresis = False
        cfg.election.consensus_quorum = 0.0
        cfg.election.enable_trust_filter = False
    elif variant == "raft_lite":
        cfg.election.algorithm = "raft_lite"
        cfg.election.adaptive_hysteresis = False
        cfg.election.consensus_quorum = 0.50
        cfg.election.enable_trust_filter = False
    elif variant == "static_topsis":
        cfg.election.algorithm = "static_topsis"
        cfg.election.hysteresis_threshold = 0.0
        cfg.election.adaptive_hysteresis = False
        cfg.election.consensus_quorum = 0.0
        cfg.election.adaptive_weights = False
        cfg.election.enable_trust_filter = False
    # --- Ablation variants ---
    elif variant == "ablation_score_only":
        cfg.election.algorithm = "proposed"
        cfg.election.hysteresis_threshold = 0.0
        cfg.election.adaptive_hysteresis = False
        cfg.election.consensus_quorum = 0.0
        cfg.election.adaptive_weights = False
        cfg.election.enable_trust_filter = False
    elif variant == "ablation_plus_hyst":
        cfg.election.algorithm = "proposed"
        cfg.election.adaptive_hysteresis = True
        cfg.election.consensus_quorum = 0.0
        cfg.election.adaptive_weights = False
        cfg.election.enable_trust_filter = False
    elif variant == "ablation_plus_consensus":
        cfg.election.algorithm = "proposed"
        cfg.election.adaptive_hysteresis = True
        cfg.election.consensus_quorum = 0.50
        cfg.election.adaptive_weights = False
        cfg.election.enable_trust_filter = False
    else:
        raise ValueError(f"Unknown baseline/ablation variant: {variant}")
    return cfg
