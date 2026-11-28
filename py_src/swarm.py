"""
Swarm — Orchestrates N 3-D UAV / 2-D UGV agents, the NetworkX wireless channel
G(t) = (V, E(t)), fault/attack injection, and decentralized leader election.
"""

from __future__ import annotations
from typing import List, Optional
import numpy as np

from channel import RFChannel
from leader_election import LeaderElectionEngine
from robot import Robot
from swarm_config import SimulationConfig


class Swarm:
    """Manages the autonomous swarm, RF communication topology, and telemetry."""

    def __init__(self, config: SimulationConfig):
        self.cfg = config
        self.rng = np.random.default_rng(config.random_seed)

        self.robots: List[Robot] = [
            Robot(i, config, self.rng) for i in range(config.num_robots)
        ]
        self.channel = RFChannel(config, self.rng)
        self.election = LeaderElectionEngine(config)

        # Swarm-level histories
        self.centroid_history: List[np.ndarray] = []
        self.alive_count_history: List[int] = []
        self.leader_id_history: List[int] = []
        self.algebraic_conn_history: List[float] = []
        self.agreement_ratio_history: List[float] = []
        self.mean_formation_err_history: List[float] = []
        self.score_regret_history: List[float] = []
        self.injected_events: List[tuple] = []  # (step, robot_id, fault_type)

    @property
    def alive_robots(self) -> List[Robot]:
        return [r for r in self.robots if r.is_alive]

    @property
    def centroid(self) -> np.ndarray:
        alive = self.alive_robots
        dim = self.cfg.formation.spatial_dim
        if not alive:
            base = [self.cfg.arena_size / 2.0, self.cfg.arena_size / 2.0]
            if dim == 3:
                base.append(self.cfg.altitude_max / 2.0)
            return np.array(base, dtype=float)
        return np.mean([r.position for r in alive], axis=0)

    @property
    def leader(self) -> Optional[Robot]:
        lid = self.election.current_leader_id
        if lid is not None and 0 <= lid < len(self.robots) and self.robots[lid].is_alive:
            return self.robots[lid]
        for r in self.robots:
            if r.is_leader and r.is_alive:
                return r
        return None

    def step(self, step_num: int, verbose: bool = False) -> None:
        """
        Advance swarm by one discrete step:
          1. Inject scheduled sensor/energy/crash/Byzantine faults
          2. Advance 3-D/2-D formation physics & non-linear LiPo discharge
          3. Broadcast heartbeats & propagate gossip frames over G(t)
          4. Execute decentralized local-view leader election & consensus
          5. Record swarm & per-agent metrics
        """
        # 1. Scheduled faults
        self._apply_faults(step_num, verbose=verbose)

        # 2. Kinematics & battery physics
        for r in self.robots:
            r.step(self.cfg.dt)
            r.broadcast_heartbeat()

        # 3. Wireless graph G(t) & multi-hop message dissemination
        self.channel.propagate_messages(self.robots, step_num)

        # 4. Fault detection & decentralized election
        self.election.detect_faults(self.robots)
        leader_id = self.election.elect_leader(self.robots, step_num)

        # 5. Record metrics
        self.centroid_history.append(self.centroid.copy())
        alive = self.alive_robots
        self.alive_count_history.append(len(alive))
        self.leader_id_history.append(leader_id)
        self.algebraic_conn_history.append(self.channel.algebraic_connectivity())

        # Consensus agreement ratio among non-muted alive agents
        active_voters = [r for r in alive if not r.comm_muted]
        if active_voters:
            _, counts = np.unique([r.recognized_leader_id for r in active_voters], return_counts=True)
            agreement = float(counts.max()) / len(active_voters)
        else:
            agreement = 1.0
        self.agreement_ratio_history.append(agreement)

        # Mean Slave formation tracking error (metres)
        slave_errs = [r.formation_error for r in alive if not r.is_leader and r.formation_error > 0.0]
        self.mean_formation_err_history.append(float(np.mean(slave_errs)) if slave_errs else 0.0)

        # Instantaneous capability regret: max honest alive true score minus active leader true score
        honest_alive = [r for r in alive if r.byzantine_mode == "honest"]
        if honest_alive and 0 <= leader_id < len(self.robots):
            best_true = max(r.leader_score for r in honest_alive)
            elected_true = (
                self.robots[leader_id].leader_score
                if self.robots[leader_id].byzantine_mode == "honest"
                else 0.10
            )
            self.score_regret_history.append(max(0.0, best_true - elected_true))
        else:
            self.score_regret_history.append(0.0)

        # Per-robot mean trust score assigned by peers
        for r in self.robots:
            peer_trusts = [
                other.peer_table[r.id].trust_score
                for other in alive
                if other.id != r.id and r.id in other.peer_table
            ]
            mean_trust = float(np.mean(peer_trusts)) if peer_trusts else 1.0
            r.record(mean_peer_trust=mean_trust)

    def _apply_faults(self, step_num: int, verbose: bool = False) -> None:
        if step_num not in self.cfg.fault_schedule:
            return

        target_spec, fault_type = self.cfg.fault_schedule[step_num]
        if target_spec == "leader":
            ldr = self.leader
            if ldr is None:
                alive = self.alive_robots
                if not alive:
                    return
                robot_id = alive[0].id
            else:
                robot_id = ldr.id
        else:
            robot_id = int(target_spec)

        if not (0 <= robot_id < len(self.robots)):
            return

        robot = self.robots[robot_id]
        self.injected_events.append((step_num, robot_id, fault_type))
        if verbose:
            print(f"  [Step {step_num}] Injecting '{fault_type}' on Robot {robot_id}")

        if fault_type == "sensor_degrade":
            robot.inject_sensor_degrade(sensor_idx=3, severity=0.70)
            robot.inject_sensor_degrade(sensor_idx=4, severity=0.55)
        elif fault_type == "battery_drain":
            robot.inject_battery_drain(amount=45.0)
        elif fault_type == "crash":
            robot.inject_crash()
        elif fault_type == "sensor_fail":
            robot.inject_sensor_fail(sensor_idx=3)
            robot.inject_sensor_fail(sensor_idx=0)
        elif fault_type == "comm_mute":
            robot.inject_comm_mute()
        elif fault_type == "byzantine_liar":
            robot.inject_byzantine_liar()
        elif fault_type == "stuck_high":
            robot.inject_stuck_high()

    def add_robot(self) -> Robot:
        new_id = len(self.robots)
        r = Robot(new_id, self.cfg, self.rng)
        self.robots.append(r)
        return r

    def remove_robot(self, robot_id: int) -> None:
        if 0 <= robot_id < len(self.robots):
            self.robots[robot_id].inject_crash()

    def summary(self) -> str:
        lines = ["=" * 66, "SWARM MISSION SUMMARY", "=" * 66]
        for r in self.robots:
            lines.append(f"  {r}")
        lines.append(f"\nTotal Leader Transitions : {len(self.election.transition_log)}")
        lines.append(f"Packet Delivery Ratio    : {self.channel.packet_delivery_ratio * 100:.1f}%")
        lines.append(f"Mean Consensus Agreement : {np.mean(self.agreement_ratio_history) * 100:.1f}%")
        lines.append(f"Mean Capability Regret   : {np.mean(self.score_regret_history):.4f}")
        lines.append(f"Mean Formation Error (m) : {np.mean(self.mean_formation_err_history):.3f}")
        for step, old, new, os_val, ns_val in self.election.transition_log:
            lines.append(
                f"  Step {step:>4d}: R{old} (L={os_val:.3f}) -> R{new} (L={ns_val:.3f})"
            )
        lines.append("=" * 66)
        return "\n".join(lines)
