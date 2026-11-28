"""
Robot — Models an autonomous 3-D UAV or 2-D UGV agent with:
  • Decentralized local peer state table (populated solely via RFChannel)
  • Master waypoint patrol + Slave 3-D/2-D V-wedge formation & collision avoidance
  • Non-linear LiPo battery discharge & load-dependent voltage sag
  • Local Byzantine / stuck-sensor reputation trust filter
"""

from __future__ import annotations
from dataclasses import dataclass
from typing import Dict, Tuple
import numpy as np

from channel import GossipStateMsg
from swarm_config import SimulationConfig, SensorWeights


@dataclass
class PeerRecord:
    """Local perception of a peer robot maintained inside each agent's memory."""
    robot_id: int
    sensor_health: np.ndarray
    battery_soc: float
    position: np.ndarray
    voted_leader_id: int
    reported_leader_id: int
    election_term: int
    link_quality: float
    trust_score: float
    last_seen_step: int
    last_seq_num: int
    is_alive: bool = True


class Robot:
    """Autonomous swarm agent operating with strictly local radio state."""

    SENSOR_NAMES = ["IMU", "Ultrasonic", "IR", "GNSS", "Odometry"]

    def __init__(self, robot_id: int, config: SimulationConfig, rng: np.random.Generator):
        self.id = robot_id
        self.cfg = config
        self.rng = rng
        self.dim = config.formation.spatial_dim

        # --- Spatial state (2-D or 3-D) ---
        if self.dim == 3:
            self.position = np.array([
                rng.uniform(4.0, config.arena_size * 0.45),
                rng.uniform(4.0, config.arena_size * 0.45),
                rng.uniform(6.0, config.altitude_max * 0.65),
            ], dtype=float)
            self.velocity = rng.uniform(-0.4, 0.4, size=3)
        else:
            self.position = rng.uniform(3.0, config.arena_size * 0.5, size=2)
            self.velocity = rng.uniform(-0.4, 0.4, size=2)

        # --- True vs. Broadcast sensor health (differs if Byzantine liar / stuck) ---
        self.sensor_health = np.clip(rng.normal(0.90, 0.04, size=5), 0.0, 1.0)
        self.byzantine_mode: str = "honest"   # 'honest', 'byzantine_liar', 'stuck_high'
        self.comm_muted: bool = False

        # --- Non-linear LiPo battery state ---
        self.charge_capacity = config.battery_full     # Coulombs / % internal charge
        self.battery = config.battery_full             # Apparent SoC [0..100]

        # --- Decentralized role & consensus state ---
        self.is_leader: bool = False
        self.recognized_leader_id: int = robot_id
        self.voted_leader_id: int = robot_id
        self.election_term: int = 1
        self.leader_score: float = 0.0
        self.own_link_centrality: float = 1.0
        self.is_alive: bool = True
        self.heartbeat_counter: int = 0
        self.seq_num: int = 0

        # --- Local peer table (strictly local view of the swarm) ---
        self.peer_table: Dict[int, PeerRecord] = {}
        self.latest_master_waypoint = self._build_patrol_waypoints()[0].copy()
        self.latest_master_velocity = np.zeros(self.dim)
        self.waypoints = self._build_patrol_waypoints()
        self.wp_idx: int = 0
        self.formation_error: float = 0.0

        # --- Telemetry history ---
        self.history = {
            "position": [],
            "velocity": [],
            "sensor_health": [],
            "battery": [],
            "leader_score": [],
            "is_leader": [],
            "recognized_leader": [],
            "formation_error": [],
            "mean_trust_received": [],
        }

    def _build_patrol_waypoints(self) -> np.ndarray:
        s = self.cfg.arena_size
        if self.dim == 3:
            z_lo = 0.35 * self.cfg.altitude_max
            z_hi = 0.75 * self.cfg.altitude_max
            return np.array([
                [0.78 * s, 0.22 * s, z_hi],
                [0.80 * s, 0.78 * s, z_lo],
                [0.22 * s, 0.78 * s, z_hi],
                [0.22 * s, 0.22 * s, z_lo],
            ], dtype=float)
        return np.array([
            [0.78 * s, 0.22 * s],
            [0.80 * s, 0.78 * s],
            [0.22 * s, 0.78 * s],
            [0.22 * s, 0.22 * s],
        ], dtype=float)

    # ------------------------------------------------------------------
    # Radio Broadcast & Local Peer Reception (with Byzantine Trust Filter)
    # ------------------------------------------------------------------
    def reported_sensor_health(self) -> np.ndarray:
        if self.byzantine_mode == "byzantine_liar":
            # Malicious / faulty node broadcasts suspiciously perfect 1.00 health
            return np.ones(5, dtype=float)
        if self.byzantine_mode == "stuck_high":
            return np.full(5, 0.998, dtype=float)
        return self.sensor_health.copy()

    def reported_battery(self) -> float:
        if self.byzantine_mode == "byzantine_liar":
            return 100.0
        return float(self.battery)

    def build_broadcast_message(self, step: int, ttl: int = 2) -> GossipStateMsg:
        self.seq_num += 1
        wp = self.waypoints[self.wp_idx].copy()
        return GossipStateMsg(
            origin_id=self.id,
            seq_num=self.seq_num,
            step_sent=step,
            sensor_health=self.reported_sensor_health(),
            battery_soc=self.reported_battery(),
            position=self.position.copy(),
            voted_leader_id=self.voted_leader_id,
            reported_leader_id=self.recognized_leader_id,
            election_term=self.election_term,
            master_waypoint=wp,
            master_velocity=self.velocity.copy(),
            ttl=ttl,
        )

    def receive_peer_messages(
        self,
        received: Dict[int, Tuple[GossipStateMsg, float]],
        degree_centrality: float,
        step: int,
    ) -> None:
        ec = self.cfg.election
        link_vals = []

        for origin_id, (msg, rssi_dbm) in received.items():
            inst_link = min(1.0, max(0.05, (rssi_dbm + 92.0) / 55.0))
            link_vals.append(inst_link)

            prev = self.peer_table.get(origin_id)
            trust = prev.trust_score if prev is not None else 1.0

            if ec.enable_trust_filter:
                anomaly = False
                mh = msg.sensor_health
                # 1. Implausible zero-variance perfection across all 5 noisy sensors
                if float(mh.min()) >= 0.995 or float(mh.max() - mh.min()) < 1e-4:
                    anomaly = True
                # 2. Non-physical battery recharge jump (> 8% upward spike)
                if prev is not None and (msg.battery_soc - prev.battery_soc) > 8.0:
                    anomaly = True
                # 3. Kinematics violation (teleportation > 4x max_speed * dt_elapsed)
                if prev is not None:
                    dt_steps = max(1, step - prev.last_seen_step)
                    max_disp = 4.0 * self.cfg.max_speed * self.cfg.dt * dt_steps + 1.5
                    dp = msg.position - prev.position
                    if float(dp @ dp) > max_disp * max_disp:
                        anomaly = True

                if anomaly:
                    trust = max(0.05, trust - ec.trust_decay_anomaly)
                else:
                    trust = min(1.0, trust + ec.trust_recovery_rate)

            smoothed_link = (
                0.70 * prev.link_quality + 0.30 * inst_link if prev is not None else inst_link
            )

            self.peer_table[origin_id] = PeerRecord(
                robot_id=origin_id,
                sensor_health=msg.sensor_health.copy(),
                battery_soc=msg.battery_soc,
                position=msg.position.copy(),
                voted_leader_id=msg.voted_leader_id,
                reported_leader_id=msg.reported_leader_id,
                election_term=msg.election_term,
                link_quality=smoothed_link,
                trust_score=trust,
                last_seen_step=step,
                last_seq_num=msg.seq_num,
                is_alive=True,
            )

            if origin_id == self.recognized_leader_id:
                self.latest_master_waypoint = msg.master_waypoint.copy()
                self.latest_master_velocity = msg.master_velocity.copy()

        # Age out silent peers via local heartbeat timeout
        for pid, rec in self.peer_table.items():
            if rec.is_alive and (step - rec.last_seen_step) > ec.heartbeat_timeout_steps:
                rec.is_alive = False

        mean_rssi_link = float(np.mean(link_vals)) if link_vals else 0.25
        self.own_link_centrality = float(np.clip(0.55 * degree_centrality + 0.45 * mean_rssi_link, 0.05, 1.0))

    # ------------------------------------------------------------------
    # 3-D UAV / 2-D Rover Formation Kinematics & Non-Linear Battery Step
    # ------------------------------------------------------------------
    def _compute_formation_slot_offset(self, leader_id: int, leader_vel: np.ndarray) -> np.ndarray:
        fc = self.cfg.formation
        slot_idx = abs(self.id - leader_id)
        if slot_idx == 0:
            slot_idx = 1
        rank = (slot_idx + 1) // 2
        side = 1.0 if (self.id % 2 == 0) else -1.0

        horiz_vel = leader_vel[:2]
        horiz_norm = float(np.linalg.norm(horiz_vel))
        if horiz_norm > 0.15:
            fwd2 = horiz_vel / horiz_norm
        else:
            fwd2 = np.array([1.0, 0.0])
        lat2 = np.array([-fwd2[1], fwd2[0]])

        if fc.formation_type == "ring":
            angle = 2.0 * np.pi * (slot_idx / max(1, self.cfg.num_robots - 1))
            offset2 = fc.spacing_m * np.array([np.cos(angle), np.sin(angle)])
        else:
            # Aerospace V-wedge / 3-D echelon
            offset2 = (-rank * fc.spacing_m) * fwd2 + (side * rank * 0.80 * fc.spacing_m) * lat2

        if self.dim == 3:
            z_offset = side * 0.45 * rank
            return np.array([offset2[0], offset2[1], z_offset], dtype=float)
        return offset2

    def step(self, dt: float) -> None:
        if not self.is_alive:
            return

        fc = self.cfg.formation
        if fc.enabled:
            accel = self._compute_formation_control_accel()
        else:
            accel = self.rng.normal(0.0, 0.4, size=self.dim)

        accel_norm = float(np.linalg.norm(accel))
        if accel_norm > self.cfg.max_accel:
            accel = accel * (self.cfg.max_accel / accel_norm)

        self.velocity = 0.92 * self.velocity + accel * dt
        speed = float(np.linalg.norm(self.velocity))
        if speed > self.cfg.max_speed:
            self.velocity *= self.cfg.max_speed / speed

        self.position = self.position + self.velocity * dt

        # Enforce arena / altitude safety box
        bounds_hi = (
            np.array([self.cfg.arena_size, self.cfg.arena_size, self.cfg.altitude_max])
            if self.dim == 3
            else np.array([self.cfg.arena_size, self.cfg.arena_size])
        )
        bounds_lo = np.array([0.0, 0.0, 1.5]) if self.dim == 3 else np.zeros(2)

        for d in range(self.dim):
            if self.position[d] < bounds_lo[d]:
                self.position[d] = bounds_lo[d] + (bounds_lo[d] - self.position[d])
                self.velocity[d] *= -0.6
            elif self.position[d] > bounds_hi[d]:
                self.position[d] = bounds_hi[d] - (self.position[d] - bounds_hi[d])
                self.velocity[d] *= -0.6

        # Sensor health evolution (bounded Ornstein-Uhlenbeck / Gaussian drift)
        drift = self.rng.normal(0.0, self.cfg.sensor_noise_std, size=5)
        # Slight mean-reversion keeps healthy sensors realistic over 1000-step missions
        reversion = 0.03 * (0.88 - self.sensor_health) * (self.sensor_health > 0.25)
        self.sensor_health = np.clip(self.sensor_health + drift + reversion, 0.0, 1.0)

        # Non-linear LiPo battery discharge (propulsion + hover + coordinator TX/CPU)
        speed_ratio = speed / max(self.cfg.max_speed, 0.1)
        prop_load = self.cfg.battery_drain_rate * (0.75 + 0.55 * speed_ratio ** 2)
        coord_load = self.cfg.battery_drain_leader_penalty if self.is_leader else 0.0
        total_drain = prop_load + coord_load

        self.charge_capacity = max(0.0, self.charge_capacity - total_drain)
        if self.cfg.nonlinear_battery:
            # Peukert / S-curve terminal voltage sag under load
            q = self.charge_capacity / self.cfg.battery_full
            sag = 0.025 * (1.5 if self.is_leader else 1.0)
            q_eff = float(np.clip(q - sag * (1.0 - q), 0.0, 1.0))
            self.battery = 100.0 * (0.15 * q_eff + 0.85 * (3.0 * q_eff ** 2 - 2.0 * q_eff ** 3))
        else:
            self.battery = self.charge_capacity

        if self.charge_capacity <= 0.0 or self.battery <= 0.2:
            self.battery = 0.0
            self.is_alive = False

        self.heartbeat_counter += 1

    def _compute_formation_control_accel(self) -> np.ndarray:
        fc = self.cfg.formation
        accel = np.zeros(self.dim, dtype=float)

        if self.is_leader or self.recognized_leader_id == self.id:
            # Master navigates patrol waypoints autonomously
            wp = self.waypoints[self.wp_idx]
            err = wp - self.position
            dist = float(np.linalg.norm(err))
            if dist < 2.2:
                self.wp_idx = (self.wp_idx + 1) % len(self.waypoints)
                wp = self.waypoints[self.wp_idx]
                err = wp - self.position
                dist = float(np.linalg.norm(err))
            desired_vel = (err / max(dist, 1e-6)) * (0.80 * self.cfg.max_speed)
            accel += 1.2 * (desired_vel - self.velocity)
            self.formation_error = 0.0
        else:
            # Slave tracks its V-wedge / 3-D echelon slot around recognized Master
            leader_rec = self.peer_table.get(self.recognized_leader_id)
            if leader_rec is not None and leader_rec.is_alive:
                offset = self._compute_formation_slot_offset(
                    self.recognized_leader_id, self.latest_master_velocity
                )
                target_pos = leader_rec.position + offset
                pos_err = target_pos - self.position
                self.formation_error = float(np.linalg.norm(pos_err))
                accel += fc.kp_pos * pos_err + fc.kd_vel * (self.latest_master_velocity - self.velocity)
            else:
                # Loiter / cohesive flock toward known alive neighbours until election resolves
                alive_peers = [p.position for p in self.peer_table.values() if p.is_alive]
                if alive_peers:
                    center = np.mean(alive_peers, axis=0)
                    accel += 0.45 * (center - self.position) - 0.4 * self.velocity
                self.formation_error = 0.0

        # Inter-robot collision repulsion (using locally known peer positions)
        r_safe = fc.repulsion_radius_m
        r_safe_sq = r_safe * r_safe
        for rec in self.peer_table.values():
            if not rec.is_alive:
                continue
            diff = self.position - rec.position
            d_sq = float(diff @ diff)
            if 1e-8 < d_sq < r_safe_sq:
                d = d_sq ** 0.5
                accel += fc.repulsion_gain * ((r_safe - d) / (d * d)) * diff

        # Static obstacle potential-field repulsion
        obs_lim = fc.obstacle_radius_m * 1.6
        obs_lim_sq = obs_lim * obs_lim
        for obs in fc.obstacles:
            obs_arr = np.array(obs[: self.dim], dtype=float)
            diff = self.position - obs_arr
            d_sq = float(diff @ diff)
            if 1e-8 < d_sq < obs_lim_sq:
                d = d_sq ** 0.5
                accel += 3.0 * ((obs_lim - d) / (d * d)) * diff

        # Mild turbulence / wind gust disturbance
        accel += self.rng.normal(0.0, 0.12, size=self.dim)
        return accel

    def broadcast_heartbeat(self) -> None:
        if self.is_alive and not self.comm_muted:
            self.heartbeat_counter = 0

    # ------------------------------------------------------------------
    # Multi-Criteria Eligibility Sub-Scores
    # ------------------------------------------------------------------
    def compute_sensor_score(self, weights: SensorWeights) -> float:
        return float(np.dot(weights.as_array(), self.sensor_health))

    def compute_proximity_score(self, centroid: np.ndarray) -> float:
        dist = float(np.linalg.norm(self.position - centroid))
        half = max(1.0, self.cfg.arena_size / 2.0)
        return float(np.exp(-dist / half))

    def compute_battery_score(self) -> float:
        return float(np.clip(self.battery / self.cfg.battery_full, 0.0, 1.0))

    def compute_leader_score(
        self,
        weights: SensorWeights,
        centroid: np.ndarray,
        alpha: float,
        beta: float,
        gamma: float,
        delta: float = 0.0,
    ) -> float:
        s = self.compute_sensor_score(weights)
        p = self.compute_proximity_score(centroid)
        b = self.compute_battery_score()
        lk = self.own_link_centrality
        norm = alpha + beta + gamma + delta
        if norm > 1e-9:
            alpha, beta, gamma, delta = alpha / norm, beta / norm, gamma / norm, delta / norm
        self.leader_score = alpha * s + beta * p + gamma * b + delta * lk
        return self.leader_score

    # ------------------------------------------------------------------
    # Fault & Attack Injection
    # ------------------------------------------------------------------
    def inject_sensor_degrade(self, sensor_idx: int | None = None, severity: float = 0.65) -> None:
        if sensor_idx is None:
            sensor_idx = 3  # GNSS
        self.sensor_health[sensor_idx] *= (1.0 - severity)

    def inject_battery_drain(self, amount: float = 40.0) -> None:
        self.charge_capacity = max(0.0, self.charge_capacity - amount)
        self.battery = max(0.0, self.battery - amount)
        if self.charge_capacity <= 0.0:
            self.is_alive = False

    def inject_crash(self) -> None:
        self.is_alive = False
        self.comm_muted = True
        self.sensor_health[:] = 0.0
        self.charge_capacity = 0.0
        self.battery = 0.0

    def inject_sensor_fail(self, sensor_idx: int | None = None) -> None:
        if sensor_idx is None:
            sensor_idx = 3
        self.sensor_health[sensor_idx] = 0.0

    def inject_comm_mute(self) -> None:
        """Simulate radio transceiver failure while robot continues moving."""
        self.comm_muted = True

    def inject_byzantine_liar(self) -> None:
        """Degrade true sensors severely while broadcasting fake 1.00 perfection."""
        self.sensor_health[:] = 0.15
        self.byzantine_mode = "byzantine_liar"

    def inject_stuck_high(self) -> None:
        self.sensor_health[:] = 0.20
        self.byzantine_mode = "stuck_high"

    # ------------------------------------------------------------------
    # Telemetry Snapshot
    # ------------------------------------------------------------------
    def record(self, mean_peer_trust: float = 1.0) -> None:
        self.history["position"].append(self.position.copy())
        self.history["velocity"].append(self.velocity.copy())
        self.history["sensor_health"].append(self.sensor_health.copy())
        self.history["battery"].append(self.battery)
        self.history["leader_score"].append(self.leader_score)
        self.history["is_leader"].append(self.is_leader)
        self.history["recognized_leader"].append(self.recognized_leader_id)
        self.history["formation_error"].append(self.formation_error)
        self.history["mean_trust_received"].append(mean_peer_trust)

    def __repr__(self) -> str:
        role = "LEADER" if self.is_leader else f"slave->R{self.recognized_leader_id}"
        alive = "alive" if self.is_alive else "DEAD"
        byz = f", {self.byzantine_mode}" if self.byzantine_mode != "honest" else ""
        return (
            f"Robot(id={self.id}, {role}, {alive}{byz}, "
            f"score={self.leader_score:.3f}, batt={self.battery:.1f}%)"
        )
