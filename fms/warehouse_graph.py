"""Warehouse Waypoint Graph + A* & Space-Time A* path planners."""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from pathlib import Path

import yaml


@dataclass(frozen=True)
class GraphNode:
    node_id: str
    x: float
    y: float
    node_type: str


class WarehouseGraph:
    """Undirected weighted waypoint graph loaded from warehouse_graph.yaml."""

    def __init__(self, yaml_path: str | Path) -> None:
        self.yaml_path = Path(yaml_path)
        data = yaml.safe_load(self.yaml_path.read_text(encoding="utf-8"))

        self.width: float = float(data["warehouse"]["width"])
        self.height: float = float(data["warehouse"]["height"])
        self.racks: list[dict] = list(data["warehouse"].get("racks", []))
        self.spawns: list[dict] = list(data.get("spawns", []))
        self.benchmark_orders: list[dict] = list(data.get("benchmark_orders", []))
        self.burst20_orders: list[dict] = list(data.get("burst20_orders", []))

        self.nodes: dict[str, GraphNode] = {}
        for nid, info in data["nodes"].items():
            self.nodes[nid] = GraphNode(
                node_id=nid,
                x=float(info["x"]),
                y=float(info["y"]),
                node_type=str(info.get("type", "intersection")),
            )

        self.adj: dict[str, list[tuple[str, float]]] = {nid: [] for nid in self.nodes}
        self.edges: list[tuple[str, str]] = []
        self.directed_edges: list[tuple[str, str]] = []
        self.is_directed: bool = bool(data.get("directed_edges"))

        for u, v in data.get("edges", []):
            dist = self.distance(u, v)
            self.adj[u].append((v, dist))
            self.adj[v].append((u, dist))
            self.edges.append((u, v))

        for u, v in data.get("directed_edges", []):
            dist = self.distance(u, v)
            self.adj[u].append((v, dist))
            self.directed_edges.append((u, v))

    def distance(self, u: str, v: str) -> float:
        nu, nv = self.nodes[u], self.nodes[v]
        return math.hypot(nu.x - nv.x, nu.y - nv.y)

    def nearest_node(self, x: float, y: float) -> str:
        return min(
            self.nodes.keys(),
            key=lambda nid: math.hypot(self.nodes[nid].x - x, self.nodes[nid].y - y),
        )

    def nodes_by_type(self, node_type: str) -> list[str]:
        return [nid for nid, n in self.nodes.items() if n.node_type == node_type]

    @staticmethod
    def edge_key(u: str, v: str) -> tuple[str, str]:
        return (u, v) if u <= v else (v, u)

    def astar(
        self,
        start: str,
        goal: str,
        blocked_nodes: set[str] | None = None,
        edge_penalties: dict[tuple[str, str], float] | None = None,
    ) -> list[str]:
        """Standard 2D A* shortest path on the warehouse graph."""
        if start == goal:
            return [start]
        blocked = blocked_nodes or set()
        penalties = edge_penalties or {}

        open_heap: list[tuple[float, float, str]] = [(self.distance(start, goal), 0.0, start)]
        came_from: dict[str, str] = {}
        g_score: dict[str, float] = {start: 0.0}

        while open_heap:
            _, cur_g, cur = heapq.heappop(open_heap)
            if cur == goal:
                path = [cur]
                while cur in came_from:
                    cur = came_from[cur]
                    path.append(cur)
                path.reverse()
                return path
            if cur_g > g_score.get(cur, float("inf")):
                continue

            for nxt, w in self.adj[cur]:
                if nxt in blocked and nxt != goal:
                    continue
                extra = penalties.get(self.edge_key(cur, nxt), 0.0)
                cand_g = cur_g + w + extra
                if cand_g < g_score.get(nxt, float("inf")):
                    g_score[nxt] = cand_g
                    came_from[nxt] = cur
                    f = cand_g + self.distance(nxt, goal)
                    heapq.heappush(open_heap, (f, cand_g, nxt))
        return []

    def space_time_astar(
        self,
        start: str,
        goal: str,
        start_tick: int,
        reserved_nodes: dict[tuple[str, int], str],
        reserved_edges: dict[tuple[str, str, int], str],
        robot_id: str,
        blocked_nodes: set[str] | None = None,
        max_ticks: int = 80,
        nominal_speed: float = 0.8,
        tick_sec: float = 2.5,
    ) -> list[tuple[str, int]]:
        """Space-Time A* planner returning [(node_id, arrival_tick), ...].

        Avoids:
          - Vertex conflict: two robots at the same node at the same tick
          - Edge swap conflict: robot A moving u->v while robot B moves v->u on the same tick
        """
        blocked = blocked_nodes or set()
        # State: (node, tick)
        start_state = (start, start_tick)
        open_heap: list[tuple[float, float, str, int]] = [
            (self.distance(start, goal) / max(nominal_speed * tick_sec, 0.1), 0.0, start, start_tick)
        ]
        came_from: dict[tuple[str, int], tuple[str, int]] = {}
        g_score: dict[tuple[str, int], float] = {start_state: 0.0}

        while open_heap:
            _, cur_g, cur_node, cur_t = heapq.heappop(open_heap)
            if cur_node == goal:
                out = [(cur_node, cur_t)]
                st = (cur_node, cur_t)
                while st in came_from:
                    st = came_from[st]
                    out.append(st)
                out.reverse()
                return out

            if cur_t - start_tick >= max_ticks:
                continue
            if cur_g > g_score.get((cur_node, cur_t), float("inf")):
                continue

            # Candidate actions: wait in place (1 tick) or move along an adjacent edge
            candidates: list[tuple[str, int, float]] = [(cur_node, cur_t + 1, 1.15)]
            for nxt, dist in self.adj[cur_node]:
                if nxt in blocked and nxt != goal:
                    continue
                edge_ticks = max(1, int(math.ceil(dist / max(nominal_speed * tick_sec, 0.1))))
                candidates.append((nxt, cur_t + edge_ticks, float(edge_ticks)))

            for nxt_node, nxt_t, step_cost in candidates:
                # Check vertex conflict at nxt_t (and intermediate ticks)
                conflict = False
                for t_chk in range(cur_t + 1, nxt_t + 1):
                    holder = reserved_nodes.get((nxt_node, t_chk))
                    if holder is not None and holder != robot_id:
                        conflict = True
                        break
                    # Check edge swap conflict (another robot traversing nxt_node -> cur_node)
                    if nxt_node != cur_node:
                        rev_holder = reserved_edges.get((nxt_node, cur_node, t_chk))
                        fwd_holder = reserved_edges.get((cur_node, nxt_node, t_chk))
                        if (rev_holder is not None and rev_holder != robot_id) or (
                            fwd_holder is not None and fwd_holder != robot_id
                        ):
                            conflict = True
                            break
                if conflict:
                    continue

                nxt_state = (nxt_node, nxt_t)
                cand_g = cur_g + step_cost
                if cand_g < g_score.get(nxt_state, float("inf")):
                    g_score[nxt_state] = cand_g
                    came_from[nxt_state] = (cur_node, cur_t)
                    h = self.distance(nxt_node, goal) / max(nominal_speed * tick_sec, 0.1)
                    heapq.heappush(open_heap, (cand_g + h, cand_g, nxt_node, nxt_t))

        return []

    def to_dict(self) -> dict:
        return {
            "width": self.width,
            "height": self.height,
            "racks": self.racks,
            "nodes": {
                nid: {"x": n.x, "y": n.y, "type": n.node_type}
                for nid, n in self.nodes.items()
            },
            "edges": [[u, v] for u, v in self.edges],
            "directed_edges": [[u, v] for u, v in self.directed_edges],
        }
