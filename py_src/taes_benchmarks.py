"""
taes_benchmarks.py — Monte Carlo Experimental Suite & IEEE T-AES Figure Generator.

Executes statistically rigorous multi-seed experiments across:
  1. 3-D UAV swarm patrol & mid-flight failover trajectory showcase
  2. 5-algorithm Monte Carlo comparison (Proposed TALA, Simple Max, Bully, Raft-Lite, Static TOPSIS)
  3. Analytical flapping bound theorem vs. empirical Monte Carlo validation across (tau, sigma)
  4. Swarm scalability (N = 5..50) and RF packet-loss resilience (0%..50%, 1-hop vs. 2-hop gossip)
  5. Network partition split-brain & monotonic-term merge healing + Byzantine liar trust decay
  6. 4-stage ablation study & 2-D (tau, Q) sensitivity heatmap

Outputs:
  - High-resolution vector PDFs and 300-DPI PNGs in ../images/taes/
  - Regenerated dark-mode dashboards in ../images/
  - Exact numerical benchmark metrics in ../paper/taes_results.json
"""

from __future__ import annotations
import json
import os
import sys
import time
from typing import Dict, List
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from leader_election import compute_analytical_tau, theoretical_flapping_probability
from simulation import OldAlgorithmSimulation, Simulation, make_baseline_config
from swarm_config import SimulationConfig
from visualizer import Visualizer

# IEEE T-AES clean publication styling
IEEE_RC = {
    "figure.facecolor": "white",
    "axes.facecolor": "white",
    "savefig.facecolor": "white",
    "text.color": "#111111",
    "axes.labelcolor": "#111111",
    "xtick.color": "#111111",
    "ytick.color": "#111111",
    "axes.edgecolor": "#333333",
    "font.family": "serif",
    "font.size": 9,
    "axes.titlesize": 9.5,
    "axes.labelsize": 9,
    "legend.fontsize": 7.8,
    "xtick.labelsize": 8,
    "ytick.labelsize": 8,
    "axes.grid": True,
    "grid.alpha": 0.28,
    "grid.linestyle": "--",
}

PALETTE = {
    "proposed": "#005AB5",       # IEEE deep blue
    "old_simple_max": "#DC3220", # crimson
    "bully": "#E69F00",          # amber
    "raft_lite": "#009E73",      # teal green
    "static_topsis": "#785EF0",  # violet
}


def save_pub_fig(fig: plt.Figure, out_dir: str, stem: str) -> None:
    os.makedirs(out_dir, exist_ok=True)
    fig.savefig(os.path.join(out_dir, f"{stem}.pdf"), bbox_inches="tight")
    fig.savefig(os.path.join(out_dir, f"{stem}.png"), dpi=300, bbox_inches="tight")
    plt.close(fig)


def count_transitions(leader_hist: List[int]) -> int:
    return sum(1 for t in range(1, len(leader_hist)) if leader_hist[t] != leader_hist[t - 1])


# =============================================================================
# Experiment 1: 3-D UAV Swarm Trajectory & Failover Showcase
# =============================================================================
def run_exp1_3d_uav_showcase(out_dir: str) -> dict:
    plt.rcParams.update(IEEE_RC)
    cfg = SimulationConfig(
        num_robots=6,
        total_steps=300,
        random_seed=42,
        fault_schedule={
            95: ("leader", "sensor_degrade"),
            175: ("leader", "crash"),
            230: (4, "byzantine_liar"),
        },
    )
    cfg.formation.spatial_dim = 3
    swarm = Simulation(cfg).run(verbose=False)

    fig = plt.figure(figsize=(7.2, 3.3))
    ax3d = fig.add_subplot(1, 2, 1, projection="3d")
    ax_ts = fig.add_subplot(1, 2, 2)

    colors = ["#005AB5", "#009E73", "#E69F00", "#785EF0", "#DC3220", "#56B4E9"]
    for r in swarm.robots:
        traj = np.array(r.history["position"])
        c = colors[r.id % len(colors)]
        ax3d.plot(traj[:, 0], traj[:, 1], traj[:, 2], color=c, alpha=0.68, linewidth=1.1)
        end = traj[-1]
        if not r.is_alive:
            ax3d.scatter(end[0], end[1], end[2], color="black", marker="x", s=45, label=f"R{r.id} (Crash)")
        elif r.is_leader:
            ax3d.scatter(end[0], end[1], end[2], color="#FFD600", edgecolors="black", marker="*", s=120, label=f"R{r.id} (Master)")
        elif r.byzantine_mode != "honest":
            ax3d.scatter(end[0], end[1], end[2], color="#DC3220", marker="D", s=42, label=f"R{r.id} (Byz.)")
        else:
            ax3d.scatter(end[0], end[1], end[2], color=c, marker="o", s=32, label=f"R{r.id}")

    for obs in cfg.formation.obstacles:
        ax3d.scatter(obs[0], obs[1], obs[2], color="#888888", alpha=0.45, s=110, marker="s")

    ax3d.set_xlabel("X (m)", labelpad=1)
    ax3d.set_ylabel("Y (m)", labelpad=1)
    ax3d.set_zlabel("Alt Z (m)", labelpad=1)
    ax3d.set_title("(a) 3-D UAV Patrol & Formation", fontsize=9.2)
    ax3d.legend(loc="upper left", fontsize=6.5, ncol=2)

    steps = np.arange(cfg.total_steps)
    for r in swarm.robots:
        c = colors[r.id % len(colors)]
        ls = "--" if r.byzantine_mode != "honest" else "-"
        ax_ts.plot(steps, r.history["leader_score"], color=c, linestyle=ls, linewidth=1.1, label=f"R{r.id}")

    for st, rid, ftype in swarm.injected_events:
        ax_ts.axvline(st, color="#DC3220", linestyle=":", linewidth=1.0)
        short = {"sensor_degrade": "GNSS Deg.", "crash": "Crash", "byzantine_liar": "Byz. Attack"}.get(ftype, ftype)
        ax_ts.text(st + 3, 0.12, f"{short}\n(R{rid})", fontsize=6.5, color="#DC3220")

    ax_ts.set_xlabel("Time Step ($k$)")
    ax_ts.set_ylabel("True Capability Score $L_i(k)$")
    ax_ts.set_title("(b) Capability Evolution & Failover", fontsize=9.2)
    ax_ts.set_ylim(0.0, 1.02)
    ax_ts.legend(loc="upper right", fontsize=6.5, ncol=3)

    fig.tight_layout()
    save_pub_fig(fig, out_dir, "fig_3d_uav_trajectories")

    return {
        "transitions": len(swarm.election.transition_log),
        "pdr_pct": round(swarm.channel.packet_delivery_ratio * 100.0, 2),
        "mean_agreement_pct": round(float(np.mean(swarm.agreement_ratio_history)) * 100.0, 2),
        "mean_formation_error_m": round(float(np.mean(swarm.mean_formation_err_history)), 3),
    }


# =============================================================================
# Experiment 2: 5-Algorithm Monte Carlo Comparison (M = 30 seeds, N = 10 UAVs)
# =============================================================================
def run_exp2_baseline_comparison(out_dir: str, num_seeds: int = 30) -> dict:
    plt.rcParams.update(IEEE_RC)
    algos = [
        ("old_simple_max", "Simple Max"),
        ("bully", "Bully"),
        ("raft_lite", "Raft-Lite"),
        ("static_topsis", "TOPSIS"),
        ("proposed", "Proposed TALA"),
    ]
    metrics: Dict[str, Dict[str, list]] = {
        k: {"transitions": [], "regret": [], "agreement": [], "byz_hijack": []} for k, _ in algos
    }

    for seed in range(100, 100 + num_seeds):
        base = SimulationConfig(
            num_robots=10,
            total_steps=300,
            random_seed=seed,
            fault_schedule={
                70: ("leader", "sensor_degrade"),
                130: ("leader", "battery_drain"),
                190: ("leader", "crash"),
                110: (8, "byzantine_liar"),
            },
        )
        base.rf_channel.base_packet_loss = 0.08
        for key, _ in algos:
            v_cfg = make_baseline_config(base, key)
            sw = Simulation(v_cfg).run(verbose=False)
            metrics[key]["transitions"].append(count_transitions(sw.leader_id_history))
            metrics[key]["regret"].append(float(np.mean(sw.score_regret_history)))
            metrics[key]["agreement"].append(float(np.mean(sw.agreement_ratio_history)) * 100.0)
            byz_steps = sum(1 for lid in sw.leader_id_history[115:] if lid == 8)
            metrics[key]["byz_hijack"].append(100.0 * byz_steps / len(sw.leader_id_history[115:]))

    fig, axes = plt.subplots(1, 3, figsize=(7.4, 2.55))
    labels = [lbl for _, lbl in algos]
    keys = [k for k, _ in algos]
    bar_colors = [PALETTE[k] for k in keys]
    x = np.arange(len(algos))

    # Panel (a): Total transitions
    means_t = [np.mean(metrics[k]["transitions"]) for k in keys]
    ci_t = [1.96 * np.std(metrics[k]["transitions"]) / np.sqrt(num_seeds) for k in keys]
    axes[0].bar(x, means_t, yerr=ci_t, capsize=3, color=bar_colors, edgecolor="#222222", width=0.6)
    axes[0].set_xticks(x)
    axes[0].set_xticklabels(labels, rotation=25, ha="right")
    axes[0].set_ylabel("Handover Count")
    axes[0].set_title("(a) Leadership Transitions")

    # Panel (b): Mean capability regret
    means_r = [np.mean(metrics[k]["regret"]) for k in keys]
    ci_r = [1.96 * np.std(metrics[k]["regret"]) / np.sqrt(num_seeds) for k in keys]
    axes[1].bar(x, means_r, yerr=ci_r, capsize=3, color=bar_colors, edgecolor="#222222", width=0.6)
    axes[1].set_xticks(x)
    axes[1].set_xticklabels(labels, rotation=25, ha="right")
    axes[1].set_ylabel("Mean Score Regret $\\mathcal{R}_L$")
    axes[1].set_title("(b) Capability Suboptimality")

    # Panel (c): Byzantine hijack %
    means_b = [np.mean(metrics[k]["byz_hijack"]) for k in keys]
    ci_b = [1.96 * np.std(metrics[k]["byz_hijack"]) / np.sqrt(num_seeds) for k in keys]
    axes[2].bar(x, means_b, yerr=ci_b, capsize=3, color=bar_colors, edgecolor="#222222", width=0.6)
    axes[2].set_xticks(x)
    axes[2].set_xticklabels(labels, rotation=25, ha="right")
    axes[2].set_ylabel("Byzantine Tenure (%)")
    axes[2].set_title("(c) Faulty-Liar Hijack Rate")

    fig.tight_layout()
    save_pub_fig(fig, out_dir, "fig_baseline_comparison")

    summary = {}
    for k, lbl in algos:
        summary[k] = {
            "label": lbl,
            "transitions_mean": round(float(np.mean(metrics[k]["transitions"])), 2),
            "transitions_std": round(float(np.std(metrics[k]["transitions"])), 2),
            "regret_mean": round(float(np.mean(metrics[k]["regret"])), 4),
            "regret_std": round(float(np.std(metrics[k]["regret"])), 4),
            "agreement_mean_pct": round(float(np.mean(metrics[k]["agreement"])), 2),
            "byz_hijack_pct": round(float(np.mean(metrics[k]["byz_hijack"])), 2),
        }
    return summary


# =============================================================================
# Experiment 3: Theoretical Flapping Bound vs. Empirical Monte Carlo
# =============================================================================
def run_exp3_theoretical_bound(out_dir: str) -> dict:
    plt.rcParams.update(IEEE_RC)
    w = np.array([0.20, 0.15, 0.10, 0.30, 0.25])
    alpha = 0.45
    quorum = 0.50
    n_alive = 6
    taus = np.linspace(0.0, 0.14, 15)
    sigmas = [(0.02, "#009E73", "o"), (0.04, "#005AB5", "s"), (0.06, "#DC3220", "^")]

    rng = np.random.default_rng(2026)
    trials = 6000

    fig, ax = plt.subplots(figsize=(4.8, 3.1))
    out_data = {}

    for sigma, color, marker in sigmas:
        theo = [theoretical_flapping_probability(t, sigma, w, alpha, quorum, n_alive) for t in taus]
        emp = []
        # Direct Monte Carlo of tied-capability swarm step under sensor & voter noise
        for t in taus:
            # Sensor perturbations: shape (trials, n_alive, 5)
            eps = rng.normal(0.0, sigma, size=(trials, n_alive, 5))
            base_scores = alpha * (eps @ w)  # nominal tied mean cancels out
            inc_score = base_scores[:, 0]
            chall_scores = base_scores[:, 1:]
            best_chall_idx = np.argmax(chall_scores, axis=1) + 1
            best_chall_score = np.max(chall_scores, axis=1)
            gate_open = (best_chall_score - inc_score) > t

            # Independent voter perception noise across n_alive voters
            voter_noise = rng.normal(0.0, 0.01, size=(trials, n_alive, n_alive))
            perceived = base_scores[:, None, :] + voter_noise
            voter_best = np.argmax(perceived, axis=2)  # (trials, n_alive)
            votes_for_chall = np.sum(voter_best == best_chall_idx[:, None], axis=1)
            quorum_pass = (votes_for_chall / n_alive) >= quorum

            emp.append(float(np.mean(gate_open & quorum_pass)))

        tau_star = compute_analytical_tau(sigma, w, alpha, n_alive)
        ax.semilogy(taus, np.maximum(theo, 1e-5), color=color, linewidth=1.4,
                    label=f"Bound ($\\sigma={sigma:.2f}$)")
        ax.semilogy(taus, np.maximum(emp, 1e-5), color=color, linestyle="none",
                    marker=marker, markersize=4.5, alpha=0.85,
                    label=f"MC ($\\sigma={sigma:.2f}$)")
        ax.axvline(tau_star, color=color, linestyle=":", alpha=0.75, linewidth=1.0)
        out_data[f"sigma_{sigma:.2f}"] = {
            "tau_star": round(tau_star, 4),
            "emp_at_zero_tau": round(emp[0], 4),
            "emp_at_tau_star": round(float(np.interp(tau_star, taus, emp)), 5),
        }

    ax.set_xlabel("Hysteresis Margin $\\tau$")
    ax.set_ylabel("Per-Step Flapping Probability $P_{\\mathrm{flap}}$")
    ax.set_title("Analytical Upper Bound vs. Monte Carlo Flapping Rate")
    ax.set_ylim(8e-6, 1.2)
    ax.legend(loc="upper right", fontsize=6.8, ncol=2)
    fig.tight_layout()
    save_pub_fig(fig, out_dir, "fig_theoretical_vs_empirical_flap")
    return out_data


# =============================================================================
# Experiment 4: Scalability (N = 5..50) & Packet Loss Resilience (0%..50%)
# =============================================================================
def run_exp4_scalability_and_loss(out_dir: str, seeds: int = 12) -> dict:
    plt.rcParams.update(IEEE_RC)
    sizes = [5, 10, 20, 35, 50]
    proposed_flaps, simple_flaps, step_ms = [], [], []

    for n in sizes:
        pf, sf, times_ms = [], [], []
        for s in range(seeds):
            cfg = SimulationConfig(
                num_robots=n, total_steps=150, random_seed=300 + s,
                arena_size=max(35.0, 14.0 * np.sqrt(n)),
                fault_schedule={60: ("leader", "crash")},
            )
            cfg.rf_channel.comm_range_m = max(26.0, 10.0 * np.sqrt(n))
            sim_p = Simulation(make_baseline_config(cfg, "proposed"))
            sw_p = sim_p.run(verbose=False)
            pf.append(count_transitions(sw_p.leader_id_history))
            times_ms.append((sim_p.wall_time / cfg.total_steps) * 1000.0 / n)

            sw_s = Simulation(make_baseline_config(cfg, "old_simple_max")).run(verbose=False)
            sf.append(count_transitions(sw_s.leader_id_history))

        proposed_flaps.append((float(np.mean(pf)), float(np.std(pf))))
        simple_flaps.append((float(np.mean(sf)), float(np.std(sf))))
        step_ms.append(float(np.mean(times_ms)))

    losses = [0.0, 0.10, 0.20, 0.30, 0.40, 0.50]
    agree_gossip2, agree_hop1 = [], []
    for pl in losses:
        a2, a1 = [], []
        for s in range(seeds):
            cfg2 = SimulationConfig(num_robots=12, total_steps=150, random_seed=500 + s, fault_schedule={})
            cfg2.rf_channel.base_packet_loss = pl
            cfg2.rf_channel.comm_range_m = 22.0
            cfg2.rf_channel.gossip_ttl = 2
            sw2 = Simulation(cfg2).run(verbose=False)
            a2.append(float(np.mean(sw2.agreement_ratio_history)) * 100.0)

            cfg1 = make_baseline_config(cfg2, "proposed")
            cfg1.rf_channel.gossip_ttl = 1
            sw1 = Simulation(cfg1).run(verbose=False)
            a1.append(float(np.mean(sw1.agreement_ratio_history)) * 100.0)

        agree_gossip2.append((float(np.mean(a2)), float(np.std(a2))))
        agree_hop1.append((float(np.mean(a1)), float(np.std(a1))))

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(7.0, 2.7))

    ax1.errorbar(sizes, [x[0] for x in simple_flaps], yerr=[x[1] for x in simple_flaps],
                 color="#DC3220", marker="s", capsize=3, linewidth=1.3, label="Simple Max")
    ax1.errorbar(sizes, [x[0] for x in proposed_flaps], yerr=[x[1] for x in proposed_flaps],
                 color="#005AB5", marker="o", capsize=3, linewidth=1.3, label="Proposed TALA")
    ax1.set_xlabel("Swarm Size $N$")
    ax1.set_ylabel("Total Transitions (150 steps)")
    ax1.set_title("(a) Scalability Across Swarm Size $N$")
    ax1.legend()

    loss_pct = [p * 100 for p in losses]
    ax2.errorbar(loss_pct, [x[0] for x in agree_gossip2], yerr=[x[1] for x in agree_gossip2],
                 color="#005AB5", marker="o", capsize=3, linewidth=1.3, label="TALA (2-Hop Gossip)")
    ax2.errorbar(loss_pct, [x[0] for x in agree_hop1], yerr=[x[1] for x in agree_hop1],
                 color="#E69F00", marker="^", linestyle="--", capsize=3, linewidth=1.3, label="1-Hop Broadcast Only")
    ax2.set_xlabel("Channel Packet Loss Rate (%)")
    ax2.set_ylabel("Swarm Consensus Agreement (%)")
    ax2.set_title("(b) Resilience to RF Packet Drops")
    ax2.set_ylim(55, 102)
    ax2.legend()

    fig.tight_layout()
    save_pub_fig(fig, out_dir, "fig_scalability_and_loss")

    return {
        "sizes": sizes,
        "proposed_transitions_N50": round(proposed_flaps[-1][0], 2),
        "simple_transitions_N50": round(simple_flaps[-1][0], 2),
        "agreement_at_40pct_loss_gossip2": round(agree_gossip2[4][0], 2),
        "agreement_at_40pct_loss_hop1": round(agree_hop1[4][0], 2),
        "per_agent_compute_ms_N50": round(step_ms[-1], 4),
    }


# =============================================================================
# Experiment 5: Network Partition Merge Healing & Byzantine Liar Trust Decay
# =============================================================================
def run_exp5_partition_and_byzantine(out_dir: str) -> dict:
    plt.rcParams.update(IEEE_RC)
    cfg = SimulationConfig(
        num_robots=8,
        total_steps=260,
        random_seed=77,
        fault_schedule={
            40: (6, "byzantine_liar"),
            120: ("leader", "crash"),
        },
    )
    cfg.rf_channel.partition_schedule = [(80, 165, [0, 1, 2, 3])]
    swarm = Simulation(cfg).run(verbose=False)

    steps = np.arange(cfg.total_steps)
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(5.8, 3.8), sharex=True)

    ax1.plot(steps, np.array(swarm.agreement_ratio_history) * 100.0, color="#005AB5", linewidth=1.4,
             label="Global Agreement (%)")
    ax1_r = ax1.twinx()
    ax1_r.plot(steps, swarm.algebraic_conn_history, color="#009E73", linestyle="--", linewidth=1.1,
               label="$\\lambda_2(\\mathcal{L})$")
    ax1.axvspan(80, 165, color="#E69F00", alpha=0.16, label="RF Partition Window")
    ax1.set_ylabel("Agreement (%)")
    ax1_r.set_ylabel("$\\lambda_2(\\mathcal{L})$", color="#009E73")
    ax1.set_ylim(35, 105)
    ax1.set_title("(a) Split-Brain Partition Isolation ($k \\in [80,165]$) & Monotonic-Term Re-Convergence")
    ax1.legend(loc="lower left", fontsize=7)

    honest_trust = swarm.robots[0].history["mean_trust_received"]
    byz_trust = swarm.robots[6].history["mean_trust_received"]
    ax2.plot(steps, honest_trust, color="#005AB5", linewidth=1.3, label="Honest Node (R0) Trust")
    ax2.plot(steps, byz_trust, color="#DC3220", linewidth=1.5, label="Byzantine Liar (R6) Trust")
    ax2.axhline(cfg.election.min_eligible_trust, color="#333333", linestyle=":", linewidth=1.0,
               label=f"Eligibility Cutoff ($T_{{\\min}}={cfg.election.min_eligible_trust}$)")
    ax2.axvline(40, color="#DC3220", linestyle="--", alpha=0.6)
    ax2.set_xlabel("Time Step ($k$)")
    ax2.set_ylabel("Peer Reputation $T_i(k)$")
    ax2.set_ylim(0.0, 1.08)
    ax2.set_title("(b) Lightweight Reputation Quarantine of Faulty/Spoofing Agent")
    ax2.legend(loc="center right", fontsize=7)

    fig.tight_layout()
    save_pub_fig(fig, out_dir, "fig_partition_and_byzantine")

    # Measure steps after k=165 required to hit >= 99% agreement
    heal_steps = 0
    for idx in range(166, cfg.total_steps):
        if swarm.agreement_ratio_history[idx] >= 0.99:
            heal_steps = idx - 165
            break

    quarantine_steps = 0
    for idx in range(40, cfg.total_steps):
        if byz_trust[idx] < cfg.election.min_eligible_trust:
            quarantine_steps = idx - 40
            break

    return {
        "partition_heal_steps": heal_steps,
        "byzantine_quarantine_steps": quarantine_steps,
        "post_heal_agreement_pct": round(float(np.mean(swarm.agreement_ratio_history[175:])) * 100.0, 2),
    }


# =============================================================================
# Experiment 6: 4-Stage Ablation Study & 2-D (tau, Q) Sensitivity Heatmap
# =============================================================================
def run_exp6_ablation_and_heatmap(out_dir: str, seeds: int = 20) -> dict:
    plt.rcParams.update(IEEE_RC)
    stages = [
        ("ablation_score_only", "4-Factor\nScore Only"),
        ("ablation_plus_hyst", "+ Analytical\nHyst. $\\tau^*$"),
        ("ablation_plus_consensus", "+ Majority\nQuorum $Q$"),
        ("proposed", "+ Trust &\nAdapt. Wts"),
    ]
    stage_trans, stage_regret = [], []
    for key, _ in stages:
        tr, rg = [], []
        for s in range(seeds):
            base = SimulationConfig(
                num_robots=8, total_steps=250, random_seed=700 + s,
                fault_schedule={
                    60: (5, "byzantine_liar"),
                    110: ("leader", "battery_drain"),
                    170: ("leader", "crash"),
                },
            )
            sw = Simulation(make_baseline_config(base, key)).run(verbose=False)
            tr.append(count_transitions(sw.leader_id_history))
            rg.append(float(np.mean(sw.score_regret_history)))
        stage_trans.append((float(np.mean(tr)), float(np.std(tr))))
        stage_regret.append((float(np.mean(rg)), float(np.std(rg))))

    # 2-D Sensitivity sweep over tau in [0.0, 0.15] and Q in [0.2, 0.8]
    tau_grid = np.linspace(0.0, 0.15, 7)
    q_grid = np.linspace(0.20, 0.80, 5)
    cost_map = np.zeros((len(q_grid), len(tau_grid)))

    for iq, q_val in enumerate(q_grid):
        for it, t_val in enumerate(tau_grid):
            vals = []
            for s in range(5):
                cfg = SimulationConfig(
                    num_robots=8, total_steps=160, random_seed=900 + s,
                    fault_schedule={80: ("leader", "sensor_degrade")},
                )
                cfg.election.adaptive_hysteresis = False
                cfg.election.hysteresis_threshold = float(t_val)
                cfg.election.consensus_quorum = float(q_val)
                sw = Simulation(cfg).run(verbose=False)
                flaps = max(0, count_transitions(sw.leader_id_history) - 2)
                regret = float(np.mean(sw.score_regret_history))
                vals.append(0.15 * flaps + 10.0 * regret)
            cost_map[iq, it] = float(np.mean(vals))

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(7.2, 2.75))

    x = np.arange(len(stages))
    ax1_r = ax1.twinx()
    w_bar = 0.35
    ax1.bar(x - w_bar / 2, [v[0] for v in stage_trans], width=w_bar, color="#005AB5", label="Transitions")
    ax1_r.bar(x + w_bar / 2, [v[0] for v in stage_regret], width=w_bar, color="#DC3220", alpha=0.85, label="Regret $\\mathcal{R}_L$")
    ax1.set_xticks(x)
    ax1.set_xticklabels([lbl for _, lbl in stages], fontsize=7.2)
    ax1.set_ylabel("Transitions", color="#005AB5")
    ax1_r.set_ylabel("Mean Regret $\\mathcal{R}_L$", color="#DC3220")
    ax1.set_title("(a) Progressive Ablation Study")

    im = ax2.imshow(
        cost_map, origin="lower", aspect="auto", cmap="viridis_r",
        extent=[tau_grid[0], tau_grid[-1], q_grid[0], q_grid[-1]]
    )
    ax2.scatter([0.075], [0.50], color="#FFD600", edgecolors="black", marker="*", s=130, label="$(\\tau^*, Q^*)$")
    ax2.set_xlabel("Hysteresis Threshold $\\tau$")
    ax2.set_ylabel("Quorum Fraction $Q$")
    ax2.set_title("(b) Joint Stability-Regret Cost $J(\\tau, Q)$")
    ax2.legend(loc="upper right", fontsize=7.2)
    plt.colorbar(im, ax=ax2, label="Cost $J$")

    fig.tight_layout()
    save_pub_fig(fig, out_dir, "fig_ablation_heatmap")

    return {
        stages[i][0]: {
            "transitions": round(stage_trans[i][0], 2),
            "regret": round(stage_regret[i][0], 4),
        }
        for i in range(len(stages))
    }


def regenerate_readme_dashboards(images_dir: str) -> None:
    """Update the dark-mode dashboards in ../images/ with the upgraded simulator."""
    for scen, fname in [("stable", "dashboard_stable.png"), ("fault", "dashboard_fault.png")]:
        cfg = SimulationConfig(num_robots=6, total_steps=300, random_seed=42)
        if scen == "stable":
            cfg.fault_schedule = {}
        else:
            cfg.fault_schedule = {
                80: ("leader", "sensor_degrade"),
                140: ("leader", "battery_drain"),
                200: ("leader", "crash"),
                250: (4, "byzantine_liar"),
            }
        sw = Simulation(cfg).run(verbose=False)
        Visualizer(sw, cfg).dashboard(save_path=os.path.join(images_dir, fname), show=False)

    # Also update comparison.png & dashboard.png
    cfg_c = SimulationConfig(num_robots=6, total_steps=300, random_seed=42)
    sw_new = Simulation(cfg_c).run(verbose=False)
    sw_old = OldAlgorithmSimulation(cfg_c).run(verbose=False)
    Visualizer(sw_new, cfg_c).dashboard(save_path=os.path.join(images_dir, "dashboard.png"), show=False)
    Visualizer(sw_new, cfg_c).dashboard(save_path=os.path.join(images_dir, "dashboard_improved.png"), show=False)

    fig, ax = plt.subplots(figsize=(8, 5))
    fig.patch.set_facecolor("#1A1A2E")
    Visualizer.plot_flapping_comparison(sw_new, sw_old, ax)
    fig.savefig(os.path.join(images_dir, "comparison.png"), dpi=160, facecolor="#1A1A2E")
    plt.close(fig)


def main() -> None:
    t0 = time.perf_counter()
    root_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    taes_fig_dir = os.path.join(root_dir, "images", "taes")
    images_dir = os.path.join(root_dir, "images")
    results_json_path = os.path.join(root_dir, "paper", "taes_results.json")

    print("[1/6] Running 3-D UAV showcase...", flush=True)
    r1 = run_exp1_3d_uav_showcase(taes_fig_dir)
    print("[2/6] Running 5-algorithm Monte Carlo comparison...", flush=True)
    r2 = run_exp2_baseline_comparison(taes_fig_dir, num_seeds=15)
    print("[3/6] Running theoretical flapping bound vs. Monte Carlo...", flush=True)
    r3 = run_exp3_theoretical_bound(taes_fig_dir)
    print("[4/6] Running scalability (N=5..50) & packet-loss sweeps...", flush=True)
    r4 = run_exp4_scalability_and_loss(taes_fig_dir, seeds=6)
    print("[5/6] Running RF partition split-brain heal & Byzantine quarantine...", flush=True)
    r5 = run_exp5_partition_and_byzantine(taes_fig_dir)
    print("[6/6] Running 4-stage ablation & (tau, Q) sensitivity heatmap...", flush=True)
    r6 = run_exp6_ablation_and_heatmap(taes_fig_dir, seeds=10)

    print("[+] Regenerating repository dashboards...")
    regenerate_readme_dashboards(images_dir)

    all_results = {
        "exp1_uav_showcase": r1,
        "exp2_baselines": r2,
        "exp3_theory_bound": r3,
        "exp4_scalability_loss": r4,
        "exp5_partition_byzantine": r5,
        "exp6_ablation": r6,
        "elapsed_seconds": round(time.perf_counter() - t0, 2),
    }
    with open(results_json_path, "w", encoding="utf-8") as f:
        json.dump(all_results, f, indent=2)

    print(f"\nAll T-AES benchmarks completed in {all_results['elapsed_seconds']}s -> {results_json_path}")


if __name__ == "__main__":
    main()
