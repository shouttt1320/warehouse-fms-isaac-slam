#!/usr/bin/env python3
"""Run automated policy comparison benchmarks using the fast 2D fleet simulator.

Compares (dispatch x traffic) combinations on the exact same 10-order warehouse
stream and prints a side-by-side KPI comparison table (throughput, wait time,
deadlocks, proximity warnings, utilization).

Usage:
    python3 fms/run_benchmark.py --robots 5
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
RESULTS_DIR = PROJECT_ROOT / "results"


def run_case(
    graph_mode: str,
    num_robots: int,
    dispatch: str,
    traffic: str,
    speed: float,
    timeout: float,
    scenario: str = "default10",
    proactive_charge: bool = False,
) -> dict:
    cfg_path = (
        PROJECT_ROOT / "config" / ("warehouse_oneway.yaml" if graph_mode == "oneway" else "warehouse_graph.yaml")
    )
    out_json = RESULTS_DIR / f"bench_{graph_mode}_{scenario}_{num_robots}r_{dispatch}_{traffic}.json"
    env = os.environ.copy()
    env["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"

    sim_proc = subprocess.Popen(
        [
            sys.executable,
            str(PROJECT_ROOT / "sim" / "sim2d_node.py"),
            "--config",
            str(cfg_path),
            "--robots",
            str(num_robots),
            "--speed-scale",
            "2.0",
        ],
        env=env,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    time.sleep(1.0)

    try:
        subprocess.run(
            [
                sys.executable,
                str(PROJECT_ROOT / "fms" / "fms_server.py"),
                "--config",
                str(cfg_path),
                "--robots",
                str(num_robots),
                "--dispatch",
                dispatch,
                "--traffic",
                traffic,
                "--max-linear",
                str(speed),
                "--benchmark",
                "--scenario",
                scenario,
                *(["--proactive-charge"] if proactive_charge else []),
                "--benchmark-out",
                str(out_json),
                "--timeout",
                str(timeout),
                "--port",
                "0",
            ],
            env=env,
            check=True,
        )
    finally:
        sim_proc.terminate()
        try:
            sim_proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            sim_proc.kill()

    data = json.loads(out_json.read_text(encoding="utf-8"))
    data["graph_mode"] = graph_mode
    return data


def main() -> None:
    parser = argparse.ArgumentParser(description="Benchmark Warehouse FMS dispatch, traffic & graph policies")
    parser.add_argument("--robots", type=int, default=5)
    parser.add_argument("--timeout", type=float, default=90.0)
    parser.add_argument(
        "--graph-mode",
        default="compare",
        choices=("compare", "twoway", "oneway", "mrta", "mapf"),
        help="compare | twoway | oneway | mrta (Stage 2) | mapf (Stage 3: zone_lock vs space_time vs cbs)",
    )
    args = parser.parse_args()

    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    scenario = "burst20" if args.graph_mode == "mrta" else "default10"
    if args.graph_mode == "mapf":
        cases = [
            ("twoway", "nearest", "zone_lock"),
            ("twoway", "nearest", "space_time"),
            ("twoway", "nearest", "cbs"),
        ]
    elif args.graph_mode == "mrta":
        cases = [
            ("oneway", "round_robin", "zone_lock"),
            ("oneway", "nearest", "zone_lock"),
            ("oneway", "cost_based", "zone_lock"),
            ("oneway", "hungarian", "zone_lock"),
        ]
    elif args.graph_mode in ("twoway", "oneway"):
        g = args.graph_mode
        cases = [
            (g, "round_robin", "none"),
            (g, "round_robin", "zone_lock"),
            (g, "nearest", "zone_lock"),
            (g, "cost_based", "space_time"),
        ]
    else:
        cases = [
            ("twoway", "round_robin", "none"),
            ("twoway", "nearest", "zone_lock"),
            ("oneway", "nearest", "zone_lock"),
            ("oneway", "cost_based", "space_time"),
        ]

    results = []
    for graph_mode, dispatch, traffic in cases:
        print(f"\n>>> Running benchmark: graph={graph_mode}, scenario={scenario}, robots={args.robots}, dispatch={dispatch}, traffic={traffic} ...")
        res = run_case(
            graph_mode,
            args.robots,
            dispatch,
            traffic,
            speed=1.4,
            timeout=args.timeout,
            scenario=scenario,
            proactive_charge=(dispatch == "hungarian"),
        )
        results.append(res)

    print("\n" + "=" * 134)
    print(f"{'Graph':<7} {'Dispatch':<12} {'Traffic':<11} {'Done':<7} {'Time(s)':<8} {'Tput/m':<8} {'Deadhd(m)':<10} {'Wait(s)':<8} {'Deadlk':<7} {'PlanMs':<8} {'Prox':<5} {'Util%':<6}")
    print("-" * 134)
    for r in results:
        print(
            f"{r['graph_mode']:<7} {r['dispatch_policy']:<12} {r['traffic_policy']:<11} "
            f"{r['orders_completed']}/{r['orders_total']:<5} {r['elapsed_sec']:<8.1f} "
            f"{r['throughput_per_min']:<8.2f} {r.get('total_deadhead_m', 0.0):<10.1f} "
            f"{r['total_wait_sec']:<8.1f} {r['deadlock_events']:<7} "
            f"{r.get('avg_plan_ms', 0.0):<8.3f} {r['proximity_warnings']:<5} {r['avg_utilization_pct']:<6.1f}"
        )
    print("=" * 134)


if __name__ == "__main__":
    main()
