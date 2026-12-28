"""VDA 5050 v2.0 Standard Message Builder (Master Control <-> AGV/AMR).

Implements the core VDA 5050 JSON schemas used in industrial warehouse fleets:
  - Order message (FMS -> Robot):
      headerId, timestamp, version, manufacturer, serialNumber,
      orderId, orderUpdateId, nodes[] (Base released=True vs Horizon released=False),
      edges[], actions[] (pick / drop / startCharging)
  - State message (Robot -> FMS):
      headerId, timestamp, version, manufacturer, serialNumber,
      orderId, lastNodeId, driving, operatingMode,
      agvPosition {x, y, theta, mapId, positionInitialized},
      batteryState {batteryCharge, charging}, errors[]
"""

from __future__ import annotations

from datetime import datetime, timezone


def _iso_now() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"


class VDA5050Builder:
    """Formats internal FMS robot/order state into VDA 5050 v2.0 JSON dicts."""

    INTERFACE = "uagv"
    MAJOR_VERSION = "v2"
    VERSION = "2.0.0"
    MANUFACTURER = "WarehouseLab"

    def __init__(self, map_id: str = "warehouse_v1") -> None:
        self.map_id = map_id
        self._header_seq: dict[str, int] = {}

    @classmethod
    def topic(cls, robot_id: str, channel: str) -> str:
        """Standard VDA 5050 MQTT topic: uagv/v2/<manufacturer>/<serial>/<channel>."""
        return f"{cls.INTERFACE}/{cls.MAJOR_VERSION}/{cls.MANUFACTURER}/{robot_id}/{channel}"

    def _next_header(self, key: str) -> int:
        val = self._header_seq.get(key, 0) + 1
        self._header_seq[key] = val
        return val

    def build_order(
        self,
        robot_id: str,
        order_id: str,
        order_update_id: int,
        node_sequence: list[str],
        released_count: int,
        graph_nodes: dict,
        final_action: str | None = None,
    ) -> dict:
        """Build a VDA 5050 Order payload with Base (released=True) & Horizon (released=False)."""
        nodes_payload = []
        edges_payload = []

        for idx, nid in enumerate(node_sequence):
            seq_id = idx * 2
            released = idx < released_count
            gn = graph_nodes[nid]
            actions = []
            if idx == len(node_sequence) - 1 and final_action:
                actions.append(
                    {
                        "actionType": final_action,
                        "actionId": f"{order_id}_{final_action}_{seq_id}",
                        "blockingType": "HARD",
                    }
                )
            nodes_payload.append(
                {
                    "nodeId": nid,
                    "sequenceId": seq_id,
                    "released": released,
                    "nodePosition": {
                        "x": round(gn.x, 3),
                        "y": round(gn.y, 3),
                        "mapId": self.map_id,
                    },
                    "actions": actions,
                }
            )
            if idx > 0:
                prev_nid = node_sequence[idx - 1]
                edges_payload.append(
                    {
                        "edgeId": f"{prev_nid}->{nid}",
                        "sequenceId": seq_id - 1,
                        "released": released,
                        "startNodeId": prev_nid,
                        "endNodeId": nid,
                        "actions": [],
                    }
                )

        return {
            "headerId": self._next_header(f"order_{robot_id}"),
            "timestamp": _iso_now(),
            "version": self.VERSION,
            "manufacturer": self.MANUFACTURER,
            "serialNumber": robot_id,
            "orderId": order_id,
            "orderUpdateId": order_update_id,
            "nodes": nodes_payload,
            "edges": edges_payload,
        }

    def build_state(
        self,
        robot_id: str,
        order_id: str | None,
        last_node_id: str,
        state_name: str,
        x: float,
        y: float,
        yaw: float,
        battery: float,
        fault: bool,
    ) -> dict:
        """Build a VDA 5050 State telemetry payload."""
        errors = []
        if fault:
            errors.append(
                {
                    "errorType": "EMERGENCY_STOP_INJECTED",
                    "errorLevel": "FATAL",
                    "errorDescription": f"Simulated fault on {robot_id} at {last_node_id}",
                }
            )
        return {
            "headerId": self._next_header(f"state_{robot_id}"),
            "timestamp": _iso_now(),
            "version": self.VERSION,
            "manufacturer": self.MANUFACTURER,
            "serialNumber": robot_id,
            "orderId": order_id or "",
            "orderUpdateId": 0,
            "lastNodeId": last_node_id,
            "driving": state_name in ("TO_PICKUP", "TO_DROPOFF", "TO_CHARGER", "EVACUATING"),
            "operatingMode": "FAULT" if fault else "AUTOMATIC",
            "agvPosition": {
                "x": round(x, 3),
                "y": round(y, 3),
                "theta": round(yaw, 3),
                "mapId": self.map_id,
                "positionInitialized": True,
            },
            "batteryState": {
                "batteryCharge": round(battery, 1),
                "charging": state_name == "CHARGING",
            },
            "errors": errors,
        }

    def build_instant_action(
        self,
        robot_id: str,
        action_type: str,
        blocking_type: str = "HARD",
        params: list[dict] | None = None,
    ) -> dict:
        """Build a VDA 5050 InstantActions payload (e.g. stopPause, startPause, cancelOrder)."""
        hid = self._next_header(f"instant_{robot_id}")
        return {
            "headerId": hid,
            "timestamp": _iso_now(),
            "version": self.VERSION,
            "manufacturer": self.MANUFACTURER,
            "serialNumber": robot_id,
            "actions": [
                {
                    "actionType": action_type,
                    "actionId": f"{action_type}_{robot_id}_{hid}",
                    "blockingType": blocking_type,
                    "actionParameters": params or [],
                }
            ],
        }

    def build_connection(self, robot_id: str, connection_state: str = "ONLINE") -> dict:
        """Build a VDA 5050 Connection payload (ONLINE | OFFLINE | CONNECTIONBROKEN)."""
        return {
            "headerId": self._next_header(f"conn_{robot_id}"),
            "timestamp": _iso_now(),
            "version": self.VERSION,
            "manufacturer": self.MANUFACTURER,
            "serialNumber": robot_id,
            "connectionState": connection_state,
        }
