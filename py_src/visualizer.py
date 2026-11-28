"""
Visualizer — Rich 3-D/2-D swarm dashboard and comparison charts.
Supports 3-D UAV trajectories, wireless graph G(t) edges, leader score
evolution, transition timelines, sensor health heatmaps, LiPo discharge,
algebraic connectivity lambda_2(t), and Byzantine trust scores.
"""

from __future__ import annotations
from typing import Optional
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec
from matplotlib.colors import LinearSegmentedColormap
import matplotlib.ticker as mticker

from swarm import Swarm
from swarm_config import SimulationConfig

ROBOT_COLORS = [
    "#4FC3F7", "#81C784", "#FFB74D", "#E57373",
    "#BA68C8", "#4DB6AC", "#FF8A65", "#AED581",
]
LEADER_COLOR = "#FFD600"
DEAD_COLOR = "#616161"
BG_COLOR = "#1A1A2E"
PANEL_COLOR = "#16213E"
TEXT_COLOR = "#E0E0E0"
GRID_COLOR = "#2C2C54"
ACCENT = "#E94560"


def _style_axes(ax, title: str = "") -> None:
    ax.set_facecolor(PANEL_COLOR)
    ax.set_title(title, color=TEXT_COLOR, fontsize=10.5, fontweight="bold", pad=8)
    ax.tick_params(colors=TEXT_COLOR, labelsize=8)
    for spine in ax.spines.values():
        spine.set_color(GRID_COLOR)
    ax.grid(True, color=GRID_COLOR, alpha=0.3, linewidth=0.5)


class Visualizer:
    """Generates multi-panel interactive/saved dashboards for 2-D and 3-D swarms."""

    def __init__(self, swarm: Swarm, config: SimulationConfig):
        self.swarm = swarm
        self.cfg = config
        self.n_robots = len(swarm.robots)
        self.steps = len(swarm.leader_id_history)

    def plot_positions(self, ax: Optional[plt.Axes] = None, step: int = -1) -> None:
        if ax is None:
             _, ax = plt.subplots(figsize=(6, 6))
        dim_str = "3-D Top-Down XY" if self.cfg.formation.spatial_dim == 3 else "2-D Arena"
        _style_axes(ax, f"Swarm Formation & RF Topology ({dim_str})")

        arena = plt.Rectangle(
            (0, 0), self.cfg.arena_size, self.cfg.arena_size,
            fill=False, edgecolor=ACCENT, linewidth=1.2, linestyle="--"
        )
        ax.add_patch(arena)

        # Draw wireless graph edges G(t)
        idx = step if step >= 0 else -1
        for u, v, edata in self.swarm.channel.graph.edges(data=True):
            pu = self.swarm.robots[u].history["position"][idx]
            pv = self.swarm.robots[v].history["position"][idx]
            prr = edata.get("prr", 0.5)
            ax.plot(
                [pu[0], pv[0]], [pu[1], pv[1]],
                color="#4FC3F7", alpha=0.15 + 0.35 * prr, linewidth=0.9, zorder=2
            )

        # Draw static obstacles
        if self.cfg.formation.enabled:
            for obs in self.cfg.formation.obstacles:
                circ = plt.Circle(
                    (obs[0], obs[1]), self.cfg.formation.obstacle_radius_m,
                    color="#E94560", alpha=0.22, zorder=3
                )
                ax.add_patch(circ)

        for r in self.swarm.robots:
            pos = r.history["position"][idx]
            is_leader = r.history["is_leader"][idx]
            alive = r.is_alive if idx == -1 else r.history["battery"][idx] > 0.2

            if not alive:
                color, marker, size = DEAD_COLOR, "x", 80
            elif is_leader:
                color, marker, size = LEADER_COLOR, "*", 240
            elif r.byzantine_mode != "honest":
                color, marker, size = "#FF5252", "D", 110
            else:
                color = ROBOT_COLORS[r.id % len(ROBOT_COLORS)]
                marker, size = "o", 95

            scatter_kw = {"edgecolors": "white", "linewidths": 0.6} if marker != "x" else {"linewidths": 1.2}
            ax.scatter(
                pos[0], pos[1], c=color, marker=marker, s=size,
                zorder=5, **scatter_kw
            )
            lbl = f"R{r.id}" + (f" ({pos[2]:.0f}m)" if self.cfg.formation.spatial_dim == 3 else "")
            ax.annotate(
                lbl, (pos[0], pos[1]), fontsize=7, color="white",
                ha="center", va="bottom", xytext=(0, 7), textcoords="offset points",
                fontweight="bold" if is_leader else "normal"
            )

            trail_len = min(45, len(r.history["position"]))
            if trail_len > 1 and alive:
                trail = np.array(
                    r.history["position"][max(0, len(r.history["position"]) - trail_len):]
                )
                ax.plot(trail[:, 0], trail[:, 1], color=color, alpha=0.35, linewidth=1.1, zorder=3)

        centroid = self.swarm.centroid_history[idx]
        ax.scatter(centroid[0], centroid[1], c=ACCENT, marker="+", s=130, zorder=6, linewidths=2)
        ax.set_xlim(-2, self.cfg.arena_size + 2)
        ax.set_ylim(-2, self.cfg.arena_size + 2)
        ax.set_aspect("equal")
        ax.set_xlabel("X (m)", color=TEXT_COLOR)
        ax.set_ylabel("Y (m)", color=TEXT_COLOR)

    def plot_scores(self, ax: Optional[plt.Axes] = None) -> None:
        if ax is None:
             _, ax = plt.subplots(figsize=(10, 4))
        _style_axes(ax, "Composite Capability Scores & Fault/Handover Events")

        steps = np.arange(self.steps)
        for r in self.swarm.robots:
            scores = np.array(r.history["leader_score"])
            is_leader = np.array(r.history["is_leader"])
            color = ROBOT_COLORS[r.id % len(ROBOT_COLORS)]
            lbl = f"R{r.id}" + (" [Byz]" if r.byzantine_mode != "honest" else "")
            ax.plot(steps, scores, color=color, alpha=0.85, linewidth=1.25, label=lbl)

            ldr_steps = np.where(is_leader)[0]
            if len(ldr_steps) > 0:
                ax.scatter(ldr_steps, scores[ldr_steps], color=LEADER_COLOR, s=4, zorder=4, alpha=0.7)

        for step, rid, ftype in self.swarm.injected_events:
            if step < self.steps:
                ax.axvline(x=step, color=ACCENT, linestyle=":", alpha=0.7, linewidth=1.1)
                ax.annotate(
                    f"{ftype}\n(R{rid})", (step, 0.96), xycoords=("data", "axes fraction"),
                    fontsize=6.5, color=ACCENT, ha="center", va="top"
                )

        ax.set_xlabel("Simulation Step", color=TEXT_COLOR)
        ax.set_ylabel("True Score $L_i$", color=TEXT_COLOR)
        ax.legend(loc="lower left", fontsize=7, ncol=min(4, self.n_robots), framealpha=0.35)

    def plot_leader_timeline(self, ax: Optional[plt.Axes] = None) -> None:
        if ax is None:
             _, ax = plt.subplots(figsize=(10, 2))
        _style_axes(ax, "Elected Master Assignment Over Time")

        leaders = np.array(self.swarm.leader_id_history)
        steps = np.arange(len(leaders))
        for rid in range(self.n_robots):
            mask = leaders == rid
            if np.any(mask):
                color = ROBOT_COLORS[rid % len(ROBOT_COLORS)]
                ax.fill_between(steps, 0, 1, where=mask, color=color, alpha=0.75, label=f"R{rid}", step="mid")

        for step, _, _, _, _ in self.swarm.election.transition_log:
            if step < len(leaders):
                ax.axvline(x=step, color="white", linewidth=0.9, alpha=0.75, linestyle="--")

        ax.set_xlabel("Simulation Step", color=TEXT_COLOR)
        ax.set_yticks([])
        ax.set_ylim(0, 1)
        ax.legend(loc="upper right", fontsize=7, ncol=self.n_robots, framealpha=0.35)

    def plot_sensor_heatmap(self, robot_id: int = 0, ax: Optional[plt.Axes] = None) -> None:
        if ax is None:
             _, ax = plt.subplots(figsize=(10, 3))
        r = self.swarm.robots[robot_id]
        health = np.array(r.history["sensor_health"])
        _style_axes(ax, f"Onboard Sensor Health Matrix — Robot {robot_id}")

        cmap = LinearSegmentedColormap.from_list("health", ["#B71C1C", "#FDD835", "#43A047"])
        im = ax.imshow(health.T, aspect="auto", cmap=cmap, vmin=0, vmax=1, interpolation="nearest")
        ax.set_yticks(range(5))
        ax.set_yticklabels(["IMU", "Ultra", "IR", "GNSS", "Odom"], fontsize=8)
        ax.set_xlabel("Simulation Step", color=TEXT_COLOR)
        plt.colorbar(im, ax=ax, label="Health", shrink=0.82)

    def plot_battery(self, ax: Optional[plt.Axes] = None) -> None:
        if ax is None:
             _, ax = plt.subplots(figsize=(10, 3))
        _style_axes(ax, "Non-Linear LiPo State-of-Charge (%)")

        steps = np.arange(self.steps)
        for r in self.swarm.robots:
            batt = np.array(r.history["battery"])
            color = ROBOT_COLORS[r.id % len(ROBOT_COLORS)]
            ax.plot(steps, batt, color=color, linewidth=1.2, label=f"R{r.id}")

        ax.set_xlabel("Simulation Step", color=TEXT_COLOR)
        ax.set_ylabel("Battery SoC (%)", color=TEXT_COLOR)
        ax.set_ylim(-4, 105)
        ax.legend(loc="upper right", fontsize=7, ncol=3, framealpha=0.35)

    def plot_connectivity_and_trust(self, ax: Optional[plt.Axes] = None) -> None:
        if ax is None:
             _, ax = plt.subplots(figsize=(6, 3))
        _style_axes(ax, "Graph Connectivity $\\lambda_2(t)$ & Peer Trust")

        steps = np.arange(self.steps)
        ax.plot(steps, self.swarm.algebraic_conn_history, color="#4FC3F7", linewidth=1.3, label="$\\lambda_2(\\mathcal{L})$")
        for r in self.swarm.robots:
            if r.byzantine_mode != "honest":
                ax.plot(
                    steps, r.history["mean_trust_received"],
                    color="#FF5252", linestyle="--", linewidth=1.4, label=f"Trust(R{r.id})"
                )
        ax.set_xlabel("Step", color=TEXT_COLOR)
        ax.set_ylabel("Metric", color=TEXT_COLOR)
        ax.legend(loc="best", fontsize=7, framealpha=0.35)

    @staticmethod
    def plot_flapping_comparison(
        swarm_new: Swarm, swarm_old: Swarm, ax: Optional[plt.Axes] = None
    ) -> None:
        if ax is None:
             _, ax = plt.subplots(figsize=(8, 4))
        _style_axes(ax, "Leadership Stability: Baseline vs. Proposed TALA")

        def count_transitions(leader_history):
            return sum(1 for i in range(1, len(leader_history)) if leader_history[i] != leader_history[i - 1])

        new_t = count_transitions(swarm_new.leader_id_history)
        old_t = count_transitions(swarm_old.leader_id_history)

        bars = ax.bar(
            ["Baseline\n(Unweighted Simple Max)", "Proposed TALA\n(Adaptive MCDM + $\\tau^*$ + Consensus)"],
            [old_t, new_t],
            color=[ACCENT, "#4FC3F7"], width=0.48, edgecolor="white", linewidth=0.6
        )
        for bar, val in zip(bars, [old_t, new_t]):
            ax.text(
                bar.get_x() + bar.get_width() / 2.0, bar.get_height() + 0.4,
                str(val), ha="center", va="bottom", fontsize=12, fontweight="bold", color=TEXT_COLOR
            )
        ax.set_ylabel("Leader Handover Count", color=TEXT_COLOR)
        ax.set_ylim(0, max(old_t, new_t) * 1.3 + 2)

    def dashboard(self, save_path: Optional[str] = None, show: bool = True):
        plt.rcParams.update({
            "figure.facecolor": BG_COLOR,
            "axes.facecolor": PANEL_COLOR,
            "text.color": TEXT_COLOR,
            "axes.labelcolor": TEXT_COLOR,
            "xtick.color": TEXT_COLOR,
            "ytick.color": TEXT_COLOR,
        })
        fig = plt.figure(figsize=(18, 14))
        fig.suptitle(
            "Autonomous Swarm — Trust-Aware Dynamic Leader Selection Dashboard",
            color=LEADER_COLOR, fontsize=15, fontweight="bold", y=0.98
        )
        gs = GridSpec(4, 3, figure=fig, hspace=0.45, wspace=0.32, left=0.06, right=0.96, top=0.93, bottom=0.04)

        ax_pos = fig.add_subplot(gs[0, 0])
        ax_scores = fig.add_subplot(gs[0, 1:])
        self.plot_positions(ax_pos)
        self.plot_scores(ax_scores)

        ax_timeline = fig.add_subplot(gs[1, :2])
        ax_batt = fig.add_subplot(gs[1, 2])
        self.plot_leader_timeline(ax_timeline)
        self.plot_battery(ax_batt)

        first_ldr = self.swarm.leader_id_history[0] if self.swarm.leader_id_history else 0
        ax_heat = fig.add_subplot(gs[2, :2])
        ax_conn = fig.add_subplot(gs[2, 2])
        self.plot_sensor_heatmap(max(0, first_ldr), ax_heat)
        self.plot_connectivity_and_trust(ax_conn)

        ax_info = fig.add_subplot(gs[3, :])
        ax_info.axis("off")
        pdr = self.swarm.channel.packet_delivery_ratio * 100.0
        agree = float(np.mean(self.swarm.agreement_ratio_history)) * 100.0
        ferr = float(np.mean(self.swarm.mean_formation_err_history))
        info_lines = [
            f"Steps: {self.steps} | Agents: {self.n_robots} ({self.cfg.formation.spatial_dim}D) | "
            f"PRR: {pdr:.1f}% | Agreement: {agree:.1f}% | Mean Formation Err: {ferr:.2f} m | "
            f"Quorum Q={self.cfg.election.consensus_quorum}",
            "",
            "LEADERSHIP TRANSITION LOG:",
        ]
        for step, old, new, os_val, ns_val in self.swarm.election.transition_log[:8]:
            tag = "initial" if old == -1 else "handover"
            info_lines.append(
                f"  Step {step:>4d}: R{old} -> R{new}  (L: {os_val:.3f} -> {ns_val:.3f}) [{tag}]"
            )
        ax_info.text(
            0.02, 0.95, "\n".join(info_lines), transform=ax_info.transAxes,
            fontsize=8.2, verticalalignment="top", fontfamily="monospace", color=TEXT_COLOR,
            bbox=dict(boxstyle="round,pad=0.5", facecolor=PANEL_COLOR, edgecolor=GRID_COLOR)
        )

        if save_path:
            fig.savefig(save_path, dpi=160, facecolor=BG_COLOR)
            print(f"  Dashboard saved to {save_path}")
        if show:
            plt.show()
        plt.close(fig)
        return fig
