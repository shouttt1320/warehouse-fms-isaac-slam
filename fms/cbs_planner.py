#!/usr/bin/env python3
"""2-Level Conflict-Based Search (CBS) Multi-Agent Path Finder (MAPF).

High-Level (Constraint Tree — Best-First Search by Sum-of-Costs):
  - Starts with independent shortest paths for all active robots.
  - Detects the earliest Vertex Conflict (two robots at same node & tick) or
    Edge Swap Conflict (robot A moving u->v while robot B moves v->u at same tick).
  - Branches into two child CT nodes, adding a negative constraint to robot A in one
    child and to robot B in the other, replanning ONLY the constrained robot.
  - Returns the first conflict-free joint plan (globally optimal Sum-of-Costs!).

Low-Level:
  - Constrained Space-Time A* for a single robot respecting its vertex & edge constraints.
"""

from __future__ import annotations

import heapq
import math
import time
from dataclasses import dataclass, field

from warehouse_graph import WarehouseGraph


@dataclass(frozen=True)
class Constraint:
    robot_id: str
    tick: int
    node: str | None = None              # Vertex constraint: cannot be at `node` at `tick`
    edge: tuple[str, str] | None = None  # Edge constraint: cannot traverse u->v arriving at `tick`


@dataclass
class Conflict:
    robot_a: str
    robot_b: str
    tick: int
    node: str | None = None
    edge_a: tuple[str, str] | None = None
    edge_b: tuple[str, str] | None = None


@dataclass(order=True)
class CTNode:
    cost: int
    tie_id: int
    constraints: list[Constraint] = field(compare=False)
    paths: dict[str, list[str]] = field(compare=False)  # robot_id -> [node at t=0, t=1, ...]


class CBSPlanner:
    """Bounded-expansion 2-level CBS solver over WarehouseGraph."""

    def __init__(
        self,
        graph: WarehouseGraph,
        max_expansions: int = 120,
        max_ticks: int = 45,
    ) -> None:
        self.graph = graph
        self.max_expansions = max_expansions
        self.max_ticks = max_ticks

    def _low_level_astar(
        self,
        robot_id: str,
        start: str,
        goal: str,
        constraints: list[Constraint],
        blocked_nodes: set[str],
    ) -> list[str] | None:
        """Single-agent Space-Time A* with unit-tick steps respecting CBS constraints."""
        vertex_forbid: set[tuple[str, int]] = set()
        edge_forbid: set[tuple[str, str, int]] = set()
        max_c_tick = 0
        for c in constraints:
            if c.robot_id != robot_id:
                continue
            max_c_tick = max(max_c_tick, c.tick)
            if c.node is not None:
                vertex_forbid.add((c.node, c.tick))
            if c.edge is not None:
                edge_forbid.add((c.edge[0], c.edge[1], c.tick))

        # Precompute heuristic (shortest hop/dist in graph -> lower bound in ticks)
        def h(nid: str) -> float:
            return self.graph.distance(nid, goal) / 4.5  # admissible optimistic bound

        open_heap: list[tuple[float, int, str]] = [(h(start), 0, start)]
        came_from: dict[tuple[str, int], tuple[str, int]] = {}
        visited: set[tuple[str, int]] = set()

        while open_heap:
            _, t, cur = heapq.heappop(open_heap)
            if (cur, t) in visited:
                continue
            visited.add((cur, t))

            # Must reach goal AND have no future vertex constraint blocking us at goal
            if cur == goal and t >= max_c_tick:
                seq = [cur]
                st = (cur, t)
                while st in came_from:
                    st = came_from[st]
                    seq.append(st[0])
                seq.reverse()
                return seq

            if t >= self.max_ticks:
                continue

            nt = t + 1
            # Actions: wait at cur, or move to adjacent node
            neighbors = [cur] + [nxt for nxt, _ in self.graph.adj.get(cur, []) if nxt not in blocked_nodes or nxt == goal]
            for nxt in neighbors:
                if (nxt, nt) in vertex_forbid:
                    continue
                if nxt != cur and (cur, nxt, nt) in edge_forbid:
                    continue
                if (nxt, nt) in visited:
                    continue
                if (nxt, nt) not in came_from:
                    came_from[(nxt, nt)] = (cur, t)
                    heapq.heappush(open_heap, (nt + h(nxt), nt, nxt))

        return None

    @staticmethod
    def _node_at(path: list[str], t: int) -> str:
        return path[t] if t < len(path) else path[-1]

    def _find_first_conflict(self, paths: dict[str, list[str]]) -> Conflict | None:
        rids = sorted(paths.keys())
        if len(rids) < 2:
            return None
        horizon = max(len(p) for p in paths.values())

        for t in range(1, horizon):
            # 1. Vertex conflict
            occ: dict[str, str] = {}
            for rid in rids:
                n = self._node_at(paths[rid], t)
                if n in occ:
                    return Conflict(robot_a=occ[n], robot_b=rid, tick=t, node=n)
                occ[n] = rid

            # 2. Edge swap conflict (A: u->v and B: v->u between t-1 and t)
            for i in range(len(rids)):
                ra = rids[i]
                a_prev, a_cur = self._node_at(paths[ra], t - 1), self._node_at(paths[ra], t)
                if a_prev == a_cur:
                    continue
                for j in range(i + 1, len(rids)):
                    rb = rids[j]
                    b_prev, b_cur = self._node_at(paths[rb], t - 1), self._node_at(paths[rb], t)
                    if a_prev == b_cur and a_cur == b_prev:
                        return Conflict(
                            robot_a=ra,
                            robot_b=rb,
                            tick=t,
                            edge_a=(a_prev, a_cur),
                            edge_b=(b_prev, b_cur),
                        )
        return None

    @staticmethod
    def _compress_path(timed_path: list[str]) -> list[str]:
        """Convert unit-tick node sequence into waypoint list (keeping consecutive distinct nodes)."""
        if not timed_path:
            return []
        out = [timed_path[0]]
        for n in timed_path[1:]:
            if n != out[-1]:
                out.append(n)
        return out

    def solve(
        self,
        starts_goals: dict[str, tuple[str, str]],
        blocked_nodes: set[str] | None = None,
    ) -> tuple[dict[str, list[str]], float, bool]:
        """Solve MAPF for all robots in starts_goals.

        Returns:
            (robot_id -> waypoint_list, elapsed_ms, solved_conflict_free)
        """
        t0 = time.perf_counter()
        blocked = blocked_nodes or set()
        if not starts_goals:
            return {}, 0.0, True

        root_paths: dict[str, list[str]] = {}
        for rid, (s, g) in starts_goals.items():
            p = self._low_level_astar(rid, s, g, [], blocked)
            if p is None:
                p = self.graph.astar(s, g, blocked_nodes=blocked) or [s]
            root_paths[rid] = p

        tie = 0
        root = CTNode(
            cost=sum(len(p) - 1 for p in root_paths.values()),
            tie_id=tie,
            constraints=[],
            paths=root_paths,
        )
        open_ct: list[CTNode] = [root]
        expansions = 0
        best_node = root

        while open_ct and expansions < self.max_expansions:
            node = heapq.heappop(open_ct)
            expansions += 1
            conflict = self._find_first_conflict(node.paths)
            if conflict is None:
                elapsed_ms = (time.perf_counter() - t0) * 1000.0
                return (
                    {rid: self._compress_path(p) for rid, p in node.paths.items()},
                    elapsed_ms,
                    True,
                )

            best_node = node
            # Branch into 2 child CT nodes
            branches: list[tuple[str, Constraint]] = []
            if conflict.node is not None:
                branches.append((conflict.robot_a, Constraint(conflict.robot_a, conflict.tick, node=conflict.node)))
                branches.append((conflict.robot_b, Constraint(conflict.robot_b, conflict.tick, node=conflict.node)))
            elif conflict.edge_a is not None and conflict.edge_b is not None:
                branches.append((conflict.robot_a, Constraint(conflict.robot_a, conflict.tick, edge=conflict.edge_a)))
                branches.append((conflict.robot_b, Constraint(conflict.robot_b, conflict.tick, edge=conflict.edge_b)))

            for rid, new_c in branches:
                child_constraints = node.constraints + [new_c]
                s, g = starts_goals[rid]
                new_p = self._low_level_astar(rid, s, g, child_constraints, blocked)
                if new_p is None:
                    continue
                child_paths = dict(node.paths)
                child_paths[rid] = new_p
                tie += 1
                heapq.heappush(
                    open_ct,
                    CTNode(
                        cost=sum(len(p) - 1 for p in child_paths.values()),
                        tie_id=tie,
                        constraints=child_constraints,
                        paths=child_paths,
                    ),
                )

        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        return (
            {rid: self._compress_path(p) for rid, p in best_node.paths.items()},
            elapsed_ms,
            False,
        )


if __name__ == "__main__":
    from pathlib import Path

    g = WarehouseGraph(Path(__file__).resolve().parent.parent / "config" / "warehouse_graph.yaml")
    cbs = CBSPlanner(g)
    # Classic head-on swap across middle corridor: W_MID <-> E_MID
    sol, ms, ok = cbs.solve({"robot_1": ("W_MID", "E_MID"), "robot_2": ("E_MID", "W_MID")})
    print(f"CBS head-on test: solved={ok}, time={ms:.2f}ms, paths={sol}")
