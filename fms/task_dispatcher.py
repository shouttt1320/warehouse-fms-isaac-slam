"""Task Dispatching policies for Multi-Robot Warehouse FMS (MRTA).

Supported policies:
  1. round_robin : Cyclic assignment among idle robots (ignores distance/battery/priority)
  2. nearest     : Greedy per-order nearest idle robot (ignores global interaction)
  3. cost_based  : Greedy per-order weighted cost = distance + battery penalty + urgency
  4. hungarian   : Global optimal batch matching via scipy.optimize.linear_sum_assignment
                   Minimizes total Deadhead (empty travel) + battery + urgency cost across
                   ALL pending orders and ALL idle robots simultaneously!
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.optimize import linear_sum_assignment

from warehouse_graph import WarehouseGraph


@dataclass
class Order:
    order_id: str
    pickup: str
    dropoff: str
    created_time: float
    priority: str = "normal"      # normal | urgent
    status: str = "PENDING"       # PENDING | ASSIGNED | PICKED_UP | DONE
    assigned_robot: str | None = None
    assigned_time: float | None = None
    completed_time: float | None = None


class TaskDispatcher:
    """Assigns pending warehouse orders to available IDLE robots."""

    POLICIES = ("round_robin", "nearest", "cost_based", "hungarian")

    def __init__(self, graph: WarehouseGraph, policy: str = "nearest") -> None:
        if policy not in self.POLICIES:
            raise ValueError(f"Unknown dispatch policy '{policy}'. Choose from {self.POLICIES}")
        self.graph = graph
        self.policy = policy
        self._rr_cursor = 0

    def _path_distance(self, start: str, goal: str, blocked_nodes: set[str]) -> float | None:
        path = self.graph.astar(start, goal, blocked_nodes=blocked_nodes)
        if not path:
            return None
        return sum(self.graph.distance(path[i], path[i + 1]) for i in range(len(path) - 1))

    def _pair_cost(self, order: Order, robot: dict, dist: float) -> float:
        if self.policy == "nearest":
            return dist
        battery = float(robot.get("battery", 100.0))
        battery_penalty = max(0.0, (60.0 - battery) * 0.25)
        # Urgent orders get a strong negative offset so Hungarian always prioritizes them
        urgency_bonus = -60.0 if order.priority == "urgent" else 0.0
        return dist + battery_penalty + urgency_bonus

    def assign_batch(
        self,
        pending_orders: list[Order],
        idle_robots: list[dict],
        blocked_nodes: set[str],
    ) -> list[tuple[Order, str]]:
        """Return list of (Order, robot_id) assignments for the current tick."""
        if not pending_orders or not idle_robots:
            return []

        if self.policy == "hungarian":
            return self._assign_hungarian(pending_orders, idle_robots, blocked_nodes)

        # Sequential policies (round_robin | nearest | cost_based)
        # For cost_based, sort urgent orders first; nearest & round_robin stay FIFO
        orders_ordered = (
            sorted(pending_orders, key=lambda o: (0 if o.priority == "urgent" else 1, o.created_time))
            if self.policy == "cost_based"
            else list(pending_orders)
        )

        remaining = list(idle_robots)
        assignments: list[tuple[Order, str]] = []
        for order in orders_ordered:
            if not remaining:
                break
            chosen = self._select_one(order, remaining, blocked_nodes)
            if chosen is not None:
                assignments.append((order, chosen))
                remaining = [r for r in remaining if r["id"] != chosen]
        return assignments

    def _select_one(
        self,
        order: Order,
        idle_robots: list[dict],
        blocked_nodes: set[str],
    ) -> str | None:
        if self.policy == "round_robin":
            idle_sorted = sorted(idle_robots, key=lambda r: r["id"])
            chosen = idle_sorted[self._rr_cursor % len(idle_sorted)]
            self._rr_cursor += 1
            return chosen["id"]

        best_id: str | None = None
        best_cost = float("inf")
        for r in idle_robots:
            dist = self._path_distance(r["node"], order.pickup, blocked_nodes)
            if dist is None:
                continue
            cost = self._pair_cost(order, r, dist)
            if cost < best_cost:
                best_cost = cost
                best_id = r["id"]
        return best_id

    def _assign_hungarian(
        self,
        pending_orders: list[Order],
        idle_robots: list[dict],
        blocked_nodes: set[str],
    ) -> list[tuple[Order, str]]:
        """Global optimal matching using the Hungarian Algorithm (linear_sum_assignment).

        Builds an (M orders x N robots) cost matrix and finds the minimum-total-cost
        1-to-1 matching simultaneously across all waiting orders and idle robots.
        """
        BIG = 1e6
        # Prioritize urgent orders into the candidate pool if there are more orders than robots
        ordered = sorted(
            pending_orders,
            key=lambda o: (0 if o.priority == "urgent" else 1, o.created_time),
        )
        # Take up to max(len(idle_robots) * 2, len(idle_robots)) orders so Hungarian sees full batch
        cand_orders = ordered[: max(len(idle_robots), 8)]

        m, n = len(cand_orders), len(idle_robots)
        cost_matrix = np.full((m, n), BIG, dtype=float)

        for i, order in enumerate(cand_orders):
            for j, r in enumerate(idle_robots):
                dist = self._path_distance(r["node"], order.pickup, blocked_nodes)
                if dist is not None:
                    # Shift by +80 so all valid entries stay positive while preserving relative differences
                    cost_matrix[i, j] = 80.0 + self._pair_cost(order, r, dist)

        row_ind, col_ind = linear_sum_assignment(cost_matrix)
        assignments: list[tuple[Order, str]] = []
        for i, j in zip(row_ind, col_ind):
            if cost_matrix[i, j] < BIG * 0.5:
                assignments.append((cand_orders[i], idle_robots[j]["id"]))
        return assignments
