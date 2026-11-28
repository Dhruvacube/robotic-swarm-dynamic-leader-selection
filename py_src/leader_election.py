"""
Leader Election Engine — Decentralized Multi-Criteria Dynamic Leader Selection
with Analytical Hysteresis, Gossip Majority-Vote Consensus, Split-Brain Merge
Resolution, Byzantine Trust Filtering, and 4 Literature Baselines:
  1. proposed       : Trust-Aware Link-Adaptive MCDM + Analytical tau* + Consensus
  2. old_simple_max : Unweighted sensor sum, no hysteresis, no consensus
  3. bully          : Classical Bully highest-ID alive election
  4. raft_lite      : Term/heartbeat persistence (keeps leader until crash/timeout)
  5. static_topsis  : Ideal-point TOPSIS multi-criteria ranking without anti-flapping
"""

from __future__ import annotations
from math import erfc, log, sqrt
from typing import Dict, List, Optional, Tuple
import numpy as np

from robot import Robot
from swarm_config import SimulationConfig


def compute_analytical_tau(
    sigma_sensor: float,
    weights: np.ndarray,
    alpha: float,
    num_alive: int,
    delta: float = 0.15,
    sigma_link: float = 0.05,
    target_flap_prob: float = 5e-4,
) -> float:
    """
    Closed-Form Optimal Hysteresis Threshold tau*(sigma_s, sigma_l, alpha, delta, w, N).

    Derivation:
      Under independent Gaussian sensor noise eps_k ~ N(0, sigma_s^2) and smoothed
      log-normal RF link-quality fluctuations eta_i ~ N(0, sigma_l^2), the composite
      score variance of agent i is:
          sigma_L^2 = alpha^2 * ||w||_2^2 * sigma_s^2 + delta^2 * sigma_l^2.
      For incumbent c and challenger j with equal nominal score, (L_j - L_c) ~ N(0, 2*sigma_L^2).
      Applying the union bound across (N - 1) challengers for target false-challenge rate p_target:
          tau* = sqrt(2) * sigma_L * sqrt(2 * ln(max(2, (N - 1) / p_target))).
    """
    if sigma_sensor <= 1e-9 and sigma_link <= 1e-9:
        return 0.05
    w_norm = float(np.linalg.norm(weights))
    sigma_comp = sqrt((alpha * w_norm * sigma_sensor) ** 2 + (delta * sigma_link) ** 2)
    sigma_diff = sqrt(2.0) * sigma_comp
    n_challengers = max(1, num_alive - 1)
    tail_factor = sqrt(2.0 * log(max(2.0, n_challengers / max(target_flap_prob, 1e-9))))
    return float(np.clip(sigma_diff * tail_factor, 0.055, 0.22))


def theoretical_flapping_probability(
    tau: float,
    sigma_sensor: float,
    weights: np.ndarray,
    alpha: float,
    quorum: float,
    num_alive: int,
    delta: float = 0.15,
    sigma_link: float = 0.0,
    sigma_voter: float = 0.01,
) -> float:
    """
    Analytical upper bound on per-step false leadership transition (flapping)
    probability when candidates have tied nominal capability (Delta L = 0)
    under shared physical sensor drift sigma_sensor and independent per-voter
    perception noise sigma_voter:
      - Each voter perceives perturbation std sigma_tot = sqrt(sigma_L^2 + sigma_voter^2).
      - By union bound over (N - 1) challengers, P(flap) <= min(1, 0.5*(N-1)*erfc(tau / (2*sigma_tot))).
    """
    if sigma_sensor <= 1e-9 and sigma_link <= 1e-9 and sigma_voter <= 1e-9:
        return 0.0
    w_norm = float(np.linalg.norm(weights))
    sigma_comp = sqrt((alpha * w_norm * sigma_sensor) ** 2 + (delta * sigma_link) ** 2 + sigma_voter ** 2)
    denom = 2.0 * max(sigma_comp, 1e-9)
    p_gate = 0.5 * erfc(max(0.0, tau) / denom)
    return float(np.clip(max(1, num_alive - 1) * p_gate, 0.0, 1.0))


class LeaderElectionEngine:
    """
    Executes decentralized per-robot leader election using each robot's local
    `peer_table`, and aggregates swarm-level consensus metrics & transition logs.
    """

    def __init__(self, config: SimulationConfig):
        self.cfg = config
        self.ec = config.election
        self.current_leader_id: Optional[int] = None
        self.election_history: List[dict] = []
        self.transition_log: List[Tuple[int, int, int, float, float]] = []
        self.split_brain_steps: int = 0
        self.effective_tau_history: List[float] = []

    # ------------------------------------------------------------------
    # Global reference score computation (for ground-truth regret benchmarking)
    # ------------------------------------------------------------------
    def compute_scores(self, robots: List[Robot]) -> np.ndarray:
        alive = [r for r in robots if r.is_alive]
        if not alive:
            return np.full(len(robots), -np.inf)

        positions = np.array([r.position for r in alive])
        centroid = positions.mean(axis=0)
        a, b, g, d = self._adaptive_weights_from_view(
            mean_batt=float(np.mean([r.battery for r in alive])),
            mean_link=float(np.mean([r.own_link_centrality for r in alive])),
        )

        scores = np.full(len(robots), -np.inf)
        for r in alive:
            scores[r.id] = r.compute_leader_score(
                weights=self.cfg.sensor_weights,
                centroid=centroid,
                alpha=a,
                beta=b,
                gamma=g,
                delta=d,
            )
        return scores

    def _adaptive_weights_from_view(
        self, mean_batt: float, mean_link: float
    ) -> Tuple[float, float, float, float]:
        a, b, g, d = self.ec.alpha, self.ec.beta, self.ec.gamma, self.ec.delta
        if self.ec.adaptive_weights and self.ec.algorithm == "proposed":
            if mean_batt < 45.0:
                g += 0.22 * ((45.0 - mean_batt) / 45.0)
            if mean_link < 0.60:
                d += 0.16 * ((0.60 - mean_link) / 0.60)
                b += 0.08 * ((0.60 - mean_link) / 0.60)
        s = a + b + g + d
        return (a / s, b / s, g / s, d / s) if s > 1e-9 else (0.25, 0.25, 0.25, 0.25)

    def detect_faults(self, robots: List[Robot]) -> List[int]:
        faulted = []
        for r in robots:
            if not r.is_alive:
                continue
            if not r.comm_muted and r.heartbeat_counter > self.ec.heartbeat_timeout_steps:
                faulted.append(r.id)
                r.inject_crash()
        return faulted

    # ------------------------------------------------------------------
    # Per-Robot Local Score Evaluation (No Global Oracle!)
    # ------------------------------------------------------------------
    def _evaluate_local_scores(self, voter: Robot) -> Tuple[Dict[int, float], float]:
        """
        Compute candidate scores strictly from `voter`'s own sensors and its
        radio-received `peer_table`. Returns (score_dict, effective_tau).
        """
        w_arr = self.cfg.sensor_weights.as_array()
        half = max(1.0, self.cfg.arena_size / 2.0)

        # Collect locally known alive nodes (self + non-timed-out peers)
        nodes: Dict[int, dict] = {
            voter.id: {
                "health": voter.reported_sensor_health(),
                "batt": voter.reported_battery(),
                "pos": voter.position,
                "link": voter.own_link_centrality,
                "trust": 1.0,
            }
        }
        for pid, rec in voter.peer_table.items():
            if rec.is_alive:
                nodes[pid] = {
                    "health": rec.sensor_health,
                    "batt": rec.battery_soc,
                    "pos": rec.position,
                    "link": rec.link_quality,
                    "trust": rec.trust_score if self.ec.enable_trust_filter else 1.0,
                }

        local_centroid = np.mean([v["pos"] for v in nodes.values()], axis=0)
        mean_batt = float(np.mean([v["batt"] for v in nodes.values()]))
        mean_link = float(np.mean([v["link"] for v in nodes.values()]))
        a, b, g, d = self._adaptive_weights_from_view(mean_batt, mean_link)

        tau = (
            compute_analytical_tau(
                self.cfg.sensor_noise_std, w_arr, a, len(nodes), delta=d
            )
            if self.ec.adaptive_hysteresis and self.ec.algorithm == "proposed"
            else self.ec.hysteresis_threshold
        )

        algo = self.ec.algorithm
        local_scores: Dict[int, float] = {}

        if algo == "bully":
            # Classical Bully: highest alive robot ID wins
            for nid in nodes:
                local_scores[nid] = float(nid) / max(1, self.cfg.num_robots)
            return local_scores, 0.0

        if algo == "static_topsis":
            # TOPSIS ideal-point closeness across [sensor, prox, batt, link]
            ids = sorted(nodes.keys())
            mat = []
            for nid in ids:
                nd = nodes[nid]
                s_val = float(np.dot(w_arr, nd["health"]))
                p_val = float(np.exp(-np.linalg.norm(nd["pos"] - local_centroid) / half))
                b_val = float(np.clip(nd["batt"] / self.cfg.battery_full, 0.0, 1.0))
                mat.append([s_val, p_val, b_val, nd["link"]])
            mat_arr = np.array(mat, dtype=float)
            norms = np.linalg.norm(mat_arr, axis=0)
            norms[norms < 1e-9] = 1.0
            weighted = (mat_arr / norms) * np.array([a, b, g, d])
            ideal_best = weighted.max(axis=0)
            ideal_worst = weighted.min(axis=0)
            d_pos = np.linalg.norm(weighted - ideal_best, axis=1)
            d_neg = np.linalg.norm(weighted - ideal_worst, axis=1)
            closeness = d_neg / np.maximum(d_pos + d_neg, 1e-9)
            for idx, nid in enumerate(ids):
                local_scores[nid] = float(closeness[idx])
            return local_scores, 0.0

        # Proposed / Old Simple Max / Raft-lite / Ablations
        inv_batt_full = 1.0 / self.cfg.battery_full
        inv_half = 1.0 / half
        for nid, nd in nodes.items():
            if self.ec.enable_trust_filter and nd["trust"] < self.ec.min_eligible_trust and len(nodes) > 1:
                local_scores[nid] = -1.0
                continue
            s_val = float(w_arr @ nd["health"])
            dp = nd["pos"] - local_centroid
            dist = float(dp @ dp) ** 0.5
            p_val = float(np.exp(-dist * inv_half))
            b_val = min(1.0, max(0.0, nd["batt"] * inv_batt_full))
            l_val = nd["link"]
            raw = a * s_val + b * p_val + g * b_val + d * l_val
            local_scores[nid] = raw * nd["trust"]

        return local_scores, tau

    # ------------------------------------------------------------------
    # Full Decentralized Election Round
    # ------------------------------------------------------------------
    def elect_leader(self, robots: List[Robot], step: int) -> int:
        true_scores = self.compute_scores(robots)
        alive_robots = [r for r in robots if r.is_alive]

        if not alive_robots:
            self._record(step, -1, true_scores)
            return -1

        taus_used = []
        # Step 1: Each alive robot independently updates its local vote & leader
        for r in alive_robots:
            local_scores, tau = self._evaluate_local_scores(r)
            taus_used.append(tau)

            # Best candidate in `r`'s local neighbourhood (tie-break: lowest ID)
            best_id = min(local_scores.keys(), key=lambda i: (-local_scores[i], i))
            best_score = local_scores[best_id]

            incumbent = r.recognized_leader_id
            incumbent_alive_locally = (
                (incumbent == r.id and not r.comm_muted)
                or (incumbent in r.peer_table and r.peer_table[incumbent].is_alive)
            )
            incumbent_trusted = True
            if incumbent != r.id and incumbent in r.peer_table and self.ec.enable_trust_filter:
                incumbent_trusted = r.peer_table[incumbent].trust_score >= self.ec.min_eligible_trust

            # Raft-lite baseline: stick strictly to incumbent until heartbeat timeout/crash!
            if self.ec.algorithm == "raft_lite":
                if step == 0 or not incumbent_alive_locally:
                    r.voted_leader_id = best_id
                    r.recognized_leader_id = best_id
                    r.election_term += 1
                else:
                    r.voted_leader_id = incumbent
                continue

            # Initial boot, leader timeout/crash, or Byzantine distrust -> immediate failover
            if step == 0 or not incumbent_alive_locally or not incumbent_trusted:
                r.voted_leader_id = best_id
                r.recognized_leader_id = best_id
                r.election_term += 1
                continue

            # Majority-Backed Partition Merge Rule:
            # When formerly disconnected components reconnect, adopt a peer's active
            # leader if it commands strictly greater swarm support (or equal support
            # with higher score / lower ID tie-break), preventing lone stragglers
            # with inflated local terms from unseating a stable majority leader.
            support_counts: Dict[int, int] = {incumbent: 1}
            for rec in r.peer_table.values():
                if not rec.is_alive:
                    continue
                if self.ec.enable_trust_filter and rec.trust_score < self.ec.min_eligible_trust:
                    continue
                plr = rec.reported_leader_id
                if plr in local_scores:
                    support_counts[plr] = support_counts.get(plr, 0) + 1

            dominant_ldr = min(
                support_counts.keys(),
                key=lambda lid: (-support_counts[lid], -local_scores.get(lid, -1.0), lid),
            )
            if dominant_ldr != incumbent:
                incumbent = dominant_ldr
                r.recognized_leader_id = dominant_ldr
                max_peer_term = max(
                    (rec.election_term for rec in r.peer_table.values() if rec.reported_leader_id == dominant_ldr),
                    default=r.election_term,
                )
                r.election_term = max(r.election_term, max_peer_term)

            inc_score = local_scores.get(incumbent, -1.0)
            margin = best_score - inc_score

            if best_id != incumbent and margin > tau:
                r.voted_leader_id = best_id
            else:
                r.voted_leader_id = incumbent

        # Step 2: Distributed consensus commit (each robot checks votes in its peer_table)
        for r in alive_robots:
            cand = r.voted_leader_id
            inc = r.recognized_leader_id
            if cand == inc:
                continue

            if self.ec.consensus_quorum <= 0.0:
                r.recognized_leader_id = cand
                r.election_term += 1
                continue

            # Count votes among locally reachable trusted alive nodes
            eligible_voters = [r.id]
            votes_for_cand = 1 if r.voted_leader_id == cand else 0
            for pid, rec in r.peer_table.items():
                if not rec.is_alive:
                    continue
                if self.ec.enable_trust_filter and rec.trust_score < self.ec.min_eligible_trust:
                    continue
                eligible_voters.append(pid)
                # Count explicit current-round votes for the challenger
                if rec.voted_leader_id == cand:
                    votes_for_cand += 1

            if (votes_for_cand / max(1, len(eligible_voters))) >= self.ec.consensus_quorum:
                r.recognized_leader_id = cand
                r.election_term += 1

        # Step 3: Assign role flags & determine swarm plurality leader for logging
        recognized_list = [r.recognized_leader_id for r in alive_robots if not r.comm_muted]
        if not recognized_list:
            recognized_list = [r.recognized_leader_id for r in alive_robots]

        unique_leaders, counts = np.unique(recognized_list, return_counts=True)
        if len(unique_leaders) > 1:
            self.split_brain_steps += 1

        plurality_leader = int(unique_leaders[int(np.argmax(counts))])
        for r in robots:
            r.is_leader = bool(r.is_alive and r.recognized_leader_id == r.id and r.id == plurality_leader)

        # Ensure if split-brain occurs during a forced partition, each isolated sub-swarm
        # leader acts as local Master for its component
        if len(unique_leaders) > 1:
            for lid in unique_leaders:
                if 0 <= int(lid) < len(robots) and robots[int(lid)].is_alive:
                    robots[int(lid)].is_leader = True

        old_id = self.current_leader_id
        if old_id is None or plurality_leader != old_id:
            old_score = (
                float(true_scores[old_id])
                if old_id is not None and 0 <= old_id < len(true_scores) and np.isfinite(true_scores[old_id])
                else 0.0
            )
            new_score = (
                float(true_scores[plurality_leader])
                if 0 <= plurality_leader < len(true_scores) and np.isfinite(true_scores[plurality_leader])
                else 0.0
            )
            self.transition_log.append(
                (step, old_id if old_id is not None else -1, plurality_leader, old_score, new_score)
            )
            self.current_leader_id = plurality_leader

        self.effective_tau_history.append(float(np.mean(taus_used)) if taus_used else self.ec.hysteresis_threshold)
        self._record(step, plurality_leader, true_scores)
        return plurality_leader

    def _record(self, step: int, leader_id: int, scores: np.ndarray) -> None:
        self.election_history.append({
            "step": step,
            "leader_id": leader_id,
            "scores": scores.copy(),
        })
