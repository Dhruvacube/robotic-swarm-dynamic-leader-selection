"""
RFChannel — Models the time-varying wireless communication graph G(t) = (V, E(t))
using NetworkX, log-distance path loss with log-normal shadowing, stochastic
packet drops, network partitions, and multi-hop gossip state dissemination.
"""

from __future__ import annotations
from dataclasses import dataclass
from typing import Dict, List, Set, Tuple
import networkx as nx
import numpy as np

from swarm_config import SimulationConfig


@dataclass
class GossipStateMsg:
    """Compact over-the-air state and vote frame originated by `origin_id`."""
    origin_id: int
    seq_num: int
    step_sent: int
    sensor_health: np.ndarray
    battery_soc: float
    position: np.ndarray
    voted_leader_id: int
    reported_leader_id: int
    election_term: int
    master_waypoint: np.ndarray
    master_velocity: np.ndarray
    ttl: int


class RFChannel:
    """
    Simulates realistic inter-agent RF communication over G(t) = (V, E(t)).
    Computes RSSI (dBm), packet reception ratio (PRR), algebraic connectivity
    lambda_2(L), connected components, and multi-hop gossip delivery.
    """

    def __init__(self, config: SimulationConfig, rng: np.random.Generator):
        self.cfg = config
        self.rc = config.rf_channel
        self.rng = rng

        self.graph: nx.Graph = nx.Graph()
        self.rssi_matrix: np.ndarray = np.full((config.num_robots, config.num_robots), -100.0)
        self.prr_matrix: np.ndarray = np.zeros((config.num_robots, config.num_robots))

        self.total_tx_attempts: int = 0
        self.total_rx_delivered: int = 0

    def _in_different_partitions(self, step: int, i: int, j: int) -> bool:
        """Check if scheduled network partition artificially isolates i and j."""
        for start_s, end_s, group_a in self.rc.partition_schedule:
            if start_s <= step <= end_s:
                in_a_i = i in group_a
                in_a_j = j in group_a
                if in_a_i != in_a_j:
                    return True
        return False

    def update_topology(self, robots: list, step: int) -> nx.Graph:
        """Rebuild G(t) from alive, radio-active robot positions."""
        n = len(robots)
        if self.rssi_matrix.shape[0] != n:
            self.rssi_matrix = np.full((n, n), -100.0)
            self.prr_matrix = np.zeros((n, n))
        else:
            self.rssi_matrix.fill(-100.0)
            self.prr_matrix.fill(0.0)

        g = nx.Graph()
        active_ids = [r.id for r in robots if r.is_alive and not r.comm_muted]
        for rid in active_ids:
            g.add_node(rid)

        if not self.rc.enabled:
            # Ideal all-to-all fallback (only honouring explicit partitions)
            for idx_a, i in enumerate(active_ids):
                self.rssi_matrix[i, i] = -35.0
                self.prr_matrix[i, i] = 1.0
                for j in active_ids[idx_a + 1:]:
                    if self._in_different_partitions(step, i, j):
                        continue
                    self.rssi_matrix[i, j] = self.rssi_matrix[j, i] = -48.0
                    self.prr_matrix[i, j] = self.prr_matrix[j, i] = 1.0 - self.rc.base_packet_loss
                    g.add_edge(i, j, weight=1.0, rssi=-48.0, prr=self.prr_matrix[i, j])
            self.graph = g
            return g

        active_arr = np.array(active_ids, dtype=int)
        m_act = len(active_arr)
        if m_act > 0:
            self.rssi_matrix[active_arr, active_arr] = -35.0
            self.prr_matrix[active_arr, active_arr] = 1.0

        if m_act >= 2:
            pos_act = np.array([robots[i].position for i in active_ids], dtype=float)
            diff = pos_act[:, None, :] - pos_act[None, :, :]
            dist_mat = np.sqrt(np.sum(diff * diff, axis=2))
            d_eff = np.maximum(dist_mat, 0.5)

            # Symmetric shadowing draw
            shadow_raw = self.rng.normal(0.0, self.rc.shadowing_std_db, size=(m_act, m_act))
            shadow = np.triu(shadow_raw, 1)
            shadow = shadow + shadow.T

            pl_db = self.rc.path_loss_d0_db + 10.0 * self.rc.path_loss_exp * np.log10(d_eff) + shadow
            rssi_act = self.rc.tx_power_dbm - pl_db

            margin_db = np.clip(rssi_act - self.rc.receiver_sens_dbm, -50.0, 50.0)
            range_factor = 1.0 / (1.0 + (dist_mat / max(self.rc.comm_range_m, 1.0)) ** 4)
            snr_factor = 1.0 / (1.0 + np.exp(-0.45 * margin_db))
            prr_act = np.clip(snr_factor * range_factor * (1.0 - self.rc.base_packet_loss), 0.0, 1.0)
            np.fill_diagonal(prr_act, 1.0)
            np.fill_diagonal(rssi_act, -35.0)

            # Apply scheduled network partitions if active at this step
            for start_s, end_s, group_a in self.rc.partition_schedule:
                if start_s <= step <= end_s:
                    in_a = np.array([i in group_a for i in active_ids], dtype=bool)
                    cross = in_a[:, None] ^ in_a[None, :]
                    prr_act[cross] = 0.0
                    rssi_act[cross] = -100.0

            ix = np.ix_(active_arr, active_arr)
            self.rssi_matrix[ix] = rssi_act
            self.prr_matrix[ix] = prr_act

            rows, cols = np.where(np.triu(prr_act > 0.08, 1))
            for r_i, c_i in zip(rows.tolist(), cols.tolist()):
                u, v = active_ids[r_i], active_ids[c_i]
                p_val = float(prr_act[r_i, c_i])
                g.add_edge(u, v, weight=p_val, prr=p_val)

        self.graph = g
        return g

    def propagate_messages(self, robots: list, step: int) -> None:
        """
        Vectorised stochastic 1-hop broadcast + multi-hop gossip forwarding
        (up to gossip_ttl hops) over G(t). Each robot updates its local peer_table.
        """
        self.update_topology(robots, step)
        n = len(robots)
        active_mask = np.array([r.is_alive and not r.comm_muted for r in robots], dtype=bool)
        active_ids = np.where(active_mask)[0]
        if len(active_ids) <= 1:
            for rid in active_ids:
                robots[int(rid)].receive_peer_messages({}, 0.0, step)
            return

        # Build 1 message per active origin
        origin_msgs: Dict[int, GossipStateMsg] = {
            int(rid): robots[int(rid)].build_broadcast_message(step, ttl=max(1, self.rc.gossip_ttl))
            for rid in active_ids
        }

        # Draw stochastic 1-hop packet receptions across all directed links simultaneously
        prr_active = self.prr_matrix.copy()
        np.fill_diagonal(prr_active, 0.0)
        edge_mask = prr_active > 0.08
        self.total_tx_attempts += int(np.sum(edge_mask))

        rand_draw = self.rng.random((n, n))
        rx_1hop = edge_mask & (rand_draw <= prr_active)
        self.total_rx_delivered += int(np.sum(rx_1hop))

        # Multi-hop gossip reachability via fast matrix boolean power
        reachable = rx_1hop.copy()
        hop_dist = np.where(rx_1hop, 1, 0)
        max_hops = max(1, self.rc.gossip_ttl)
        if max_hops >= 2:
            step_mat = rx_1hop.astype(np.int32)
            curr = step_mat
            for hop in range(2, max_hops + 1):
                # Draw second-hop relay success with independent link draw
                relay_rx = edge_mask & (self.rng.random((n, n)) <= prr_active)
                curr = curr @ relay_rx.astype(np.int32)
                newly_reached = (curr > 0) & (~reachable)
                np.fill_diagonal(newly_reached, False)
                reachable |= newly_reached
                hop_dist = np.where(newly_reached & (hop_dist == 0), hop, hop_dist)

        max_deg = max(1, len(active_ids) - 1)
        for dst_id in active_ids:
            dst = int(dst_id)
            srcs = np.where(reachable[:, dst])[0]
            received_map: Dict[int, Tuple[GossipStateMsg, float]] = {}
            for src in srcs:
                s = int(src)
                if s not in origin_msgs:
                    continue
                hops = int(hop_dist[s, dst])
                raw_rssi = float(self.rssi_matrix[s, dst])
                eff_rssi = raw_rssi if hops <= 1 else min(raw_rssi - 6.0 * (hops - 1), -68.0)
                received_map[s] = (origin_msgs[s], eff_rssi)

            deg = self.graph.degree(dst) if dst in self.graph else 0
            robots[dst].receive_peer_messages(received_map, deg / max_deg, step)

    def algebraic_connectivity(self) -> float:
        """Compute Fiedler eigenvalue lambda_2 of the weighted Laplacian of G(t) in pure NumPy."""
        nodes = list(self.graph.nodes())
        n = len(nodes)
        if n <= 1:
            return 1.0 if n == 1 else 0.0
        if not nx.is_connected(self.graph):
            return 0.0
        idx_map = {nid: idx for idx, nid in enumerate(nodes)}
        adj = np.zeros((n, n), dtype=float)
        for u, v, edata in self.graph.edges(data=True):
            iu, iv = idx_map[u], idx_map[v]
            w = float(edata.get("weight", 1.0))
            adj[iu, iv] = w
            adj[iv, iu] = w
        lap = np.diag(adj.sum(axis=1)) - adj
        eigvals = np.linalg.eigvalsh(lap)
        return float(max(0.0, eigvals[1]))

    def num_connected_components(self) -> int:
        if self.graph.number_of_nodes() == 0:
            return 0
        return nx.number_connected_components(self.graph)

    def connected_components(self) -> List[Set[int]]:
        return list(nx.connected_components(self.graph))

    @property
    def packet_delivery_ratio(self) -> float:
        if self.total_tx_attempts == 0:
            return 1.0
        return self.total_rx_delivered / self.total_tx_attempts
