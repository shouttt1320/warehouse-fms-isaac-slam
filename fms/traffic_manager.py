"""Traffic Management / Multi-Agent Path Coordination policies.

Supported policies (for hands-on deadlock & throughput comparison):
  1. none       : No traffic control! Every robot follows its own A* path blindly.
                  Great for observing head-on DEADLOCKS in narrow warehouse aisles.
  2. zone_lock  : Edge & next-node mutual-exclusion lock (traffic-light style).
                  Prevents collisions; if a deadlock cycle forms, detects it and
                  reroutes/yields one robot.
  3. space_time : Prioritized Space-Time A* reservation table (MAPF).
                  Plans conflict-free space-time trajectories across nodes & edges
                  before robots move, avoiding head-on aisle deadlocks proactively!
"""

from __future__ import annotations

from cbs_planner import CBSPlanner
from warehouse_graph import WarehouseGraph


class TrafficManager:
    """Coordinates robot movement permissions on the warehouse waypoint graph."""

    POLICIES = ("none", "zone_lock", "space_time", "cbs")

    def __init__(self, graph: WarehouseGraph, policy: str = "zone_lock") -> None:
        if policy not in self.POLICIES:
            raise ValueError(f"Unknown traffic policy '{policy}'. Choose from {self.POLICIES}")
        self.graph = graph
        self.policy = policy
        self.cbs = CBSPlanner(graph) if policy == "cbs" else None
        self.plan_times_ms: list[float] = []
        self.last_joint_paths: dict[str, list[str]] = {}

        # zone_lock state
        self.node_locks: dict[str, str] = {}                     # node_id -> robot_id
        self.edge_locks: dict[tuple[str, str], str] = {}         # edge_key -> robot_id
        self.wait_for: dict[str, str] = {}                       # waiting_robot -> blocking_robot (Wait-For Graph)

        # space_time reservation tables
        self.reserved_nodes: dict[tuple[str, int], str] = {}     # (node_id, tick) -> robot_id
        self.reserved_edges: dict[tuple[str, str, int], str] = {}  # (u, v, tick) -> robot_id
        self.tick_sec: float = 2.5

    def current_tick(self, sim_time: float) -> int:
        return int(sim_time // self.tick_sec)

    def clear_robot(self, robot_id: str) -> None:
        """Release all node/edge locks and space-time reservations held by robot_id."""
        self.node_locks = {k: v for k, v in self.node_locks.items() if v != robot_id}
        self.edge_locks = {k: v for k, v in self.edge_locks.items() if v != robot_id}
        self.wait_for = {k: v for k, v in self.wait_for.items() if k != robot_id and v != robot_id}
        self.reserved_nodes = {k: v for k, v in self.reserved_nodes.items() if v != robot_id}
        self.reserved_edges = {k: v for k, v in self.reserved_edges.items() if v != robot_id}

    def occupy_node(self, robot_id: str, node_id: str) -> None:
        """Mark that robot_id is physically standing at node_id."""
        if self.policy == "none":
            return
        self.node_locks[node_id] = robot_id

    def release_edge_and_prev(self, robot_id: str, prev_node: str, cur_node: str) -> None:
        """Release previous node and traversed edge once robot reaches cur_node."""
        if self.node_locks.get(prev_node) == robot_id and prev_node != cur_node:
            del self.node_locks[prev_node]
        ek = self.graph.edge_key(prev_node, cur_node)
        if self.edge_locks.get(ek) == robot_id:
            del self.edge_locks[ek]
        if self.policy != "none":
            self.node_locks[cur_node] = robot_id

    def plan_path(
        self,
        robot_id: str,
        start_node: str,
        goal_node: str,
        sim_time: float,
        blocked_nodes: set[str],
        active_agents: dict[str, tuple[str, str]] | None = None,
    ) -> list[str]:
        """Compute a path according to the active traffic policy."""
        import time

        if start_node == goal_node:
            return [start_node]

        t_start = time.perf_counter()

        if self.policy == "none":
            p = self.graph.astar(start_node, goal_node, blocked_nodes=blocked_nodes)
            self.plan_times_ms.append((time.perf_counter() - t_start) * 1000.0)
            return p

        if self.policy == "zone_lock":
            # Softly penalize currently locked edges so robots naturally choose free aisles
            penalties = {ek: 6.0 for ek, holder in self.edge_locks.items() if holder != robot_id}
            p = self.graph.astar(
                start_node, goal_node, blocked_nodes=blocked_nodes, edge_penalties=penalties
            )
            self.plan_times_ms.append((time.perf_counter() - t_start) * 1000.0)
            return p

        if self.policy == "cbs" and self.cbs is not None:
            starts_goals = dict(active_agents or {})
            starts_goals[robot_id] = (start_node, goal_node)
            joint_paths, ms, _ = self.cbs.solve(starts_goals, blocked_nodes=blocked_nodes)
            self.plan_times_ms.append(ms)
            self.last_joint_paths = joint_paths
            return joint_paths.get(robot_id, self.graph.astar(start_node, goal_node, blocked_nodes=blocked_nodes))

        # policy == "space_time": Prioritized Space-Time A* reservation
        self.reserved_nodes = {k: v for k, v in self.reserved_nodes.items() if v != robot_id}
        self.reserved_edges = {k: v for k, v in self.reserved_edges.items() if v != robot_id}
        t0 = self.current_tick(sim_time)
        st_path = self.graph.space_time_astar(
            start=start_node,
            goal=goal_node,
            start_tick=t0,
            reserved_nodes=self.reserved_nodes,
            reserved_edges=self.reserved_edges,
            robot_id=robot_id,
            blocked_nodes=blocked_nodes,
            tick_sec=self.tick_sec,
        )
        if not st_path:
            # Fallback to penalized A* if space-time window is saturated
            penalties = {ek: 8.0 for ek, holder in self.edge_locks.items() if holder != robot_id}
            return self.graph.astar(
                start_node, goal_node, blocked_nodes=blocked_nodes, edge_penalties=penalties
            )

        # Register reservations in the space-time table
        node_seq: list[str] = [st_path[0][0]]
        self.reserved_nodes[(st_path[0][0], st_path[0][1])] = robot_id
        for i in range(1, len(st_path)):
            prev_n, prev_t = st_path[i - 1]
            cur_n, cur_t = st_path[i]
            for t in range(prev_t + 1, cur_t + 1):
                self.reserved_nodes[(cur_n, t)] = robot_id
                if cur_n != prev_n:
                    self.reserved_edges[(prev_n, cur_n, t)] = robot_id
            if cur_n != node_seq[-1]:
                node_seq.append(cur_n)
        self.plan_times_ms.append((time.perf_counter() - t_start) * 1000.0)
        return node_seq

    def avg_plan_ms(self) -> float:
        return round(sum(self.plan_times_ms) / len(self.plan_times_ms), 3) if self.plan_times_ms else 0.0

    def request_step(self, robot_id: str, cur_node: str, next_node: str) -> bool:
        """Ask TrafficManager for permission to traverse edge cur_node -> next_node."""
        if self.policy == "none":
            return True

        ek = self.graph.edge_key(cur_node, next_node)
        edge_holder = self.edge_locks.get(ek)
        node_holder = self.node_locks.get(next_node)

        blocker: str | None = None
        if edge_holder is not None and edge_holder != robot_id:
            blocker = edge_holder
        elif node_holder is not None and node_holder != robot_id:
            blocker = node_holder

        if blocker is not None:
            self.wait_for[robot_id] = blocker
            return False

        # Grant exclusive lock on the corridor edge and target node
        self.wait_for.pop(robot_id, None)
        self.edge_locks[ek] = robot_id
        self.node_locks[next_node] = robot_id
        return True

    def clear_wait(self, robot_id: str) -> None:
        self.wait_for.pop(robot_id, None)

    def detect_deadlock_cycles(self) -> list[list[str]]:
        """Detect cycles in the Wait-For Graph (waiting_robot -> blocking_robot) via DFS.

        Example: robot_1 waits for robot_3, and robot_3 waits for robot_1
        -> returns [["robot_1", "robot_3"]] immediately (no 3.5s timeout needed!).
        """
        if self.policy == "none" or not self.wait_for:
            return []

        state: dict[str, int] = {}  # 0=unvisited, 1=visiting, 2=done
        cycles: list[list[str]] = []

        for start in list(self.wait_for.keys()):
            if state.get(start, 0) != 0:
                continue
            path: list[str] = []
            idx_map: dict[str, int] = {}
            cur: str | None = start
            while cur is not None and state.get(cur, 0) == 0:
                state[cur] = 1
                idx_map[cur] = len(path)
                path.append(cur)
                cur = self.wait_for.get(cur)
            if cur is not None and state.get(cur, 0) == 1 and cur in idx_map:
                cycles.append(path[idx_map[cur]:])
            for node in path:
                state[node] = 2

        return cycles

    def find_yield_node(self, robot_id: str, cur_node: str, avoid: set[str]) -> str | None:
        """Find a free adjacent node so a yielding robot can step aside to break a deadlock."""
        for nxt, _ in self.graph.adj.get(cur_node, []):
            if nxt in avoid:
                continue
            ek = self.graph.edge_key(cur_node, nxt)
            if self.node_locks.get(nxt) in (None, robot_id) and self.edge_locks.get(ek) in (None, robot_id):
                return nxt
        return None

    def prune_old_reservations(self, sim_time: float) -> None:
        """Clean expired space-time reservations behind current tick."""
        t_now = self.current_tick(sim_time) - 2
        self.reserved_nodes = {k: v for k, v in self.reserved_nodes.items() if k[1] >= t_now}
        self.reserved_edges = {k: v for k, v in self.reserved_edges.items() if k[2] >= t_now}

    def snapshot(self) -> dict:
        return {
            "policy": self.policy,
            "node_locks": dict(self.node_locks),
            "edge_locks": [
                {"u": ek[0], "v": ek[1], "robot": r} for ek, r in self.edge_locks.items()
            ],
        }
