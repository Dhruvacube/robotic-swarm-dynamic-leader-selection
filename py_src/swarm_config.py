"""
Swarm Configuration — Centralised parameters for the Aerospace & Ground
Robotic Swarm Dynamic Leader Selection Simulator (2-D UGV & 3-D UAV).
"""

from __future__ import annotations
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple
import numpy as np


@dataclass
class SensorWeights:
    """
    Mission-profile weights for onboard sensing modalities:
      [IMU, Ultrasonic/LiDAR, IR/OpticalFlow, GNSS/GPS, Encoder/VIO]
    """
    imu: float = 0.20
    ultrasonic: float = 0.15
    ir: float = 0.10
    gps: float = 0.30
    encoder: float = 0.25

    def as_array(self) -> np.ndarray:
        w = np.array([self.imu, self.ultrasonic, self.ir, self.gps, self.encoder], dtype=float)
        total = w.sum()
        return w / total if total > 1e-9 else np.full(5, 0.2)

    @property
    def names(self) -> List[str]:
        return ["IMU", "Ultrasonic", "IR", "GNSS", "Odometry"]


@dataclass
class RFChannelConfig:
    """
    Log-distance path-loss + log-normal shadowing wireless channel model
    governing the time-varying graph G(t) = (V, E(t)).
    """
    enabled: bool = True
    comm_range_m: float = 28.0          # Nominal 50% PRR cutoff range (metres)
    tx_power_dbm: float = 4.0           # Transmit power (dBm)
    path_loss_d0_db: float = 40.0       # Reference loss at d0 = 1 m (2.4 GHz)
    path_loss_exp: float = 2.6          # Path-loss exponent n (2.0 free space .. 3.5 cluttered)
    shadowing_std_db: float = 3.0       # Log-normal shadowing standard deviation (dB)
    receiver_sens_dbm: float = -82.0    # Receiver sensitivity threshold (dBm)
    base_packet_loss: float = 0.02      # Baseline collision/interference drop probability
    gossip_ttl: int = 2                 # Multi-hop state relay TTL (1 = 1-hop, 2+ = mesh gossip)
    # Scheduled network partitions: list of (start_step, end_step, group_A_ids)
    partition_schedule: List[Tuple[int, int, List[int]]] = field(default_factory=list)


@dataclass
class FormationConfig:
    """3-D UAV / 2-D Rover Master-Slave formation & obstacle avoidance settings."""
    enabled: bool = True
    spatial_dim: int = 3                # 3 = 3-D UAV aerial swarm, 2 = 2-D ground rover swarm
    formation_type: str = "wedge"       # 'wedge', 'echelon_3d', 'ring'
    spacing_m: float = 3.2              # Desired inter-agent spacing (metres)
    kp_pos: float = 0.85                # Formation slot proportional gain
    kd_vel: float = 0.55                # Velocity damping / consensus gain
    repulsion_radius_m: float = 1.8     # Collision avoidance safety radius
    repulsion_gain: float = 2.4
    obstacle_radius_m: float = 2.2
    obstacles: List[Tuple[float, ...]] = field(default_factory=lambda: [
        (16.0, 15.0, 10.0),
        (28.0, 26.0, 14.0),
    ])


@dataclass
class ElectionConfig:
    """Parameters governing decentralized scoring, hysteresis, consensus, and trust."""
    algorithm: str = "proposed"         # 'proposed', 'old_simple_max', 'bully', 'raft_lite', 'static_topsis'

    # 4-factor MCDM meta-weights: alpha (sensors) + beta (proximity) + gamma (battery) + delta (RF link)
    alpha: float = 0.45
    beta: float = 0.20
    gamma: float = 0.20
    delta: float = 0.15

    # Adaptive mission-phase weight shifting (battery reserve & RF connectivity aware)
    adaptive_weights: bool = True

    # Hysteresis anti-flapping margin
    hysteresis_threshold: float = 0.075
    adaptive_hysteresis: bool = True    # Use closed-form analytical tau*(sigma, Q, N)

    # Distributed majority-vote consensus
    consensus_quorum: float = 0.50

    # Heartbeat & sensor fault bounds
    heartbeat_timeout_steps: int = 5
    min_sensor_health: float = 0.15

    # Byzantine / stuck-sensor reputation trust filter
    enable_trust_filter: bool = True
    min_eligible_trust: float = 0.45
    trust_decay_anomaly: float = 0.28
    trust_recovery_rate: float = 0.02


@dataclass
class SimulationConfig:
    """Top-level simulation configuration."""
    num_robots: int = 6
    total_steps: int = 350
    dt: float = 0.1                     # Seconds per simulation tick
    arena_size: float = 40.0            # Arena horizontal side length (metres)
    altitude_max: float = 22.0          # Arena vertical ceiling for 3-D UAV mode (metres)
    random_seed: int = 42

    # Agent kinematics & non-linear LiPo battery model
    max_speed: float = 3.2              # m/s
    max_accel: float = 2.5              # m/s^2
    battery_full: float = 100.0
    battery_drain_rate: float = 0.065   # Base propulsion/hover drain per step
    battery_drain_leader_penalty: float = 0.055  # Extra coordinator compute + TX load
    nonlinear_battery: bool = True      # Apply LiPo S-curve voltage sag & Peukert load scaling

    # Sensor health Gaussian drift/observation noise standard deviation
    sensor_noise_std: float = 0.03

    # Fault schedule: {step: (robot_id_or_'leader', fault_type)}
    # Supported fault_types:
    #   'sensor_degrade', 'sensor_fail', 'battery_drain', 'crash',
    #   'comm_mute', 'byzantine_liar', 'stuck_high'
    fault_schedule: Dict[int, Tuple[int | str, str]] = field(default_factory=lambda: {
        90: ("leader", "sensor_degrade"),
        140: ("leader", "battery_drain"),
        210: ("leader", "crash"),
        270: (4, "byzantine_liar"),
    })

    sensor_weights: SensorWeights = field(default_factory=SensorWeights)
    rf_channel: RFChannelConfig = field(default_factory=RFChannelConfig)
    formation: FormationConfig = field(default_factory=FormationConfig)
    election: ElectionConfig = field(default_factory=ElectionConfig)
