"""
Comprehensive unit & integration test suite verifying:
  1. 3-D UAV and 2-D UGV kinematics & V-formation convergence
  2. NetworkX RFChannel graph G(t), path-loss PRR, multi-hop gossip, & lambda_2(L)
  3. Analytical hysteresis tau* & flapping probability bound
  4. Active leader degradation & crash failover (actual leadership handover!)
  5. Byzantine liar detection & exclusion from leadership
  6. Network partition split-brain isolation & post-merge consensus convergence
  7. All 5 baselines and 3 ablation configurations
"""

from __future__ import annotations
import os
import sys
import unittest
import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from leader_election import compute_analytical_tau, theoretical_flapping_probability
from simulation import Simulation, make_baseline_config
from swarm_config import SimulationConfig


class TestSwarmUpgrade(unittest.TestCase):

    def test_analytical_tau_and_flapping_bound_monotonicity(self):
        w = np.array([0.20, 0.15, 0.10, 0.30, 0.25])
        tau_low = compute_analytical_tau(0.02, w, 0.45, num_alive=5)
        tau_high = compute_analytical_tau(0.06, w, 0.45, num_alive=5)
        self.assertGreater(tau_high, tau_low)

        p_small_tau = theoretical_flapping_probability(0.01, 0.04, w, 0.45, 0.5, 6)
        p_large_tau = theoretical_flapping_probability(0.10, 0.04, w, 0.45, 0.5, 6)
        self.assertGreater(p_small_tau, p_large_tau)
        self.assertLess(p_large_tau, 0.01)

    def test_3d_uav_and_2d_rover_stable_zero_flapping(self):
        for dim in (2, 3):
            cfg = SimulationConfig(num_robots=6, total_steps=150, random_seed=11, fault_schedule={})
            cfg.formation.spatial_dim = dim
            swarm = Simulation(cfg).run(verbose=False)
            self.assertEqual(len(swarm.robots[0].history["position"][-1]), dim)
            # Zero rapid ping-pong flapping (<10 step return to prior leader) & <= 4 planned energy rotations
            tlog = swarm.election.transition_log
            flaps = sum(
                1 for k in range(1, len(tlog))
                if (tlog[k][0] - tlog[k - 1][0]) < 10 and tlog[k][2] == tlog[k - 1][1]
            )
            self.assertEqual(flaps, 0)
            self.assertLessEqual(len(tlog), 4)
            self.assertGreater(np.mean(swarm.agreement_ratio_history), 0.95)

    def test_leader_crash_triggers_real_handover(self):
        cfg = SimulationConfig(
            num_robots=6,
            total_steps=160,
            random_seed=7,
            fault_schedule={60: ("leader", "crash")},
        )
        swarm = Simulation(cfg).run(verbose=False)
        ldr_before = swarm.leader_id_history[59]
        ldr_after = swarm.leader_id_history[80]
        self.assertNotEqual(ldr_before, ldr_after)
        self.assertFalse(swarm.robots[ldr_before].is_alive)
        self.assertTrue(swarm.robots[ldr_after].is_alive)
        self.assertGreaterEqual(len(swarm.election.transition_log), 2)

    def test_byzantine_liar_rejected_by_trust_filter(self):
        cfg = SimulationConfig(
            num_robots=6,
            total_steps=160,
            random_seed=21,
            fault_schedule={
                20: (3, "byzantine_liar"),
                70: ("leader", "crash"),
            },
        )
        swarm = Simulation(cfg).run(verbose=False)
        # Robot 3 broadcasts fake 1.00 sensors + 100% battery; trust filter must decay its trust < 0.45
        final_trust = swarm.robots[3].history["mean_trust_received"][-1]
        self.assertLess(final_trust, cfg.election.min_eligible_trust)
        # Robot 3 must NOT take over leadership when the leader crashes at step 70
        self.assertNotEqual(swarm.leader_id_history[-1], 3)

    def test_network_partition_and_merge_healing(self):
        cfg = SimulationConfig(
            num_robots=6,
            total_steps=180,
            random_seed=99,
            fault_schedule={},
        )
        # Partition [0,1,2] from [3,4,5] between steps 40 and 100, then heal
        cfg.rf_channel.partition_schedule = [(40, 100, [0, 1, 2])]
        swarm = Simulation(cfg).run(verbose=False)
        # During partition, algebraic connectivity must drop to 0.0
        self.assertEqual(swarm.algebraic_conn_history[60], 0.0)
        # After partition heals (steps 130..179), swarm must re-converge to >= 95% consensus agreement
        post_heal_agreement = float(np.mean(swarm.agreement_ratio_history[130:]))
        self.assertGreaterEqual(post_heal_agreement, 0.95)

    def test_all_baselines_and_ablations_execute(self):
        base = SimulationConfig(num_robots=5, total_steps=80, random_seed=5)
        variants = [
            "proposed", "old_simple_max", "bully", "raft_lite", "static_topsis",
            "ablation_score_only", "ablation_plus_hyst", "ablation_plus_consensus",
        ]
        for v in variants:
            v_cfg = make_baseline_config(base, v)
            sw = Simulation(v_cfg).run(verbose=False)
            self.assertEqual(len(sw.leader_id_history), 80)


if __name__ == "__main__":
    unittest.main()
