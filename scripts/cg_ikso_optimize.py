#!/usr/bin/env python3
"""Offline candidate-graph IK sequence optimization for dual-arm candidates.

Input is the candidate CSV produced by collect_dual_ik_candidates.cpp. The
script does not call the robot SDK. It only selects a dual-arm joint sequence
from already collected IK candidates.
"""

from __future__ import annotations

import argparse
import csv
import math
import time
from dataclasses import dataclass
from pathlib import Path


JOINT_LOWER_DEG = [-360.0, -105.0, -360.0, -145.0, -360.0, -105.0, -360.0]
JOINT_UPPER_DEG = [360.0, 105.0, 360.0, 30.0, 360.0, 105.0, 360.0]


@dataclass(frozen=True)
class Candidate:
    step: int
    arm: str
    seed_name: str
    fk_pos_err_mm: float
    fk_rot_err_rad: float
    min_margin_deg: float
    q: tuple[float, ...]


@dataclass(frozen=True)
class PairNode:
    step: int
    left: Candidate
    right: Candidate


@dataclass
class Metrics:
    method: str
    success: bool
    nodes: int
    total_joint_motion_l1_deg: float
    max_joint_jump_inf_deg: float
    min_joint_margin_deg: float
    mean_pose_pos_err_mm: float
    max_pose_pos_err_mm: float
    mean_pose_rot_err_deg: float
    max_pose_rot_err_deg: float
    mean_sync_error_deg: float
    max_sync_error_deg: float
    objective_cost: float
    planning_time_ms: float


def parse_bool_cell(value: str) -> bool:
    return value.strip().lower() in {"1", "true", "yes", "y"}


def parse_float(value: str, default: float = math.nan) -> float:
    try:
        return float(value)
    except ValueError:
        return default


def load_candidates(path: Path) -> dict[int, dict[str, list[Candidate]]]:
    grouped: dict[int, dict[str, list[Candidate]]] = {}
    with path.open(newline="") as f:
        reader = csv.DictReader(f)
        required = {
            "step",
            "arm",
            "seed_name",
            "valid",
            "unique",
            "fk_pos_err_mm",
            "fk_rot_err_rad",
            "min_margin_deg",
            "q1_deg",
            "q2_deg",
            "q3_deg",
            "q4_deg",
            "q5_deg",
            "q6_deg",
            "q7_deg",
        }
        missing = required - set(reader.fieldnames or [])
        if missing:
            raise ValueError(f"candidate CSV missing columns: {sorted(missing)}")

        for row in reader:
            if not parse_bool_cell(row["valid"]) or not parse_bool_cell(row["unique"]):
                continue
            step = int(row["step"])
            arm = row["arm"].strip().lower()
            if arm not in {"left", "right"}:
                continue
            q = tuple(parse_float(row[f"q{i}_deg"]) for i in range(1, 8))
            if any(math.isnan(v) for v in q):
                continue
            cand = Candidate(
                step=step,
                arm=arm,
                seed_name=row["seed_name"].strip(),
                fk_pos_err_mm=parse_float(row["fk_pos_err_mm"]),
                fk_rot_err_rad=parse_float(row["fk_rot_err_rad"]),
                min_margin_deg=parse_float(row["min_margin_deg"]),
                q=q,
            )
            grouped.setdefault(step, {"left": [], "right": []})[arm].append(cand)
    return grouped


def build_layers(grouped: dict[int, dict[str, list[Candidate]]]) -> list[list[PairNode]]:
    layers: list[list[PairNode]] = []
    for step in sorted(grouped):
        left = grouped[step].get("left", [])
        right = grouped[step].get("right", [])
        if not left or not right:
            raise ValueError(f"step {step} has no valid unique candidate for one arm")
        layer = [PairNode(step, l, r) for l in left for r in right]
        layers.append(layer)
    if not layers:
        raise ValueError("no valid dual-arm candidate pair found")
    return layers


def force_first_layer_seed(
    layers: list[list[PairNode]],
    left_seed: str,
    right_seed: str,
) -> list[list[PairNode]]:
    """Restrict the first waypoint to a known executable start configuration."""
    first = [
        node
        for node in layers[0]
        if node.left.seed_name == left_seed and node.right.seed_name == right_seed
    ]
    if not first:
        raise ValueError(
            "first layer has no candidate pair with "
            f"left_seed={left_seed!r}, right_seed={right_seed!r}"
        )
    return [first, *layers[1:]]


def pair_q(node: PairNode) -> tuple[float, ...]:
    return node.left.q + node.right.q


def joint_l1_delta(a: tuple[float, ...], b: tuple[float, ...]) -> float:
    return sum(abs(x - y) for x, y in zip(a, b))


def joint_inf_delta(a: tuple[float, ...], b: tuple[float, ...]) -> float:
    return max(abs(x - y) for x, y in zip(a, b))


def arm_l1_delta(a: Candidate, b: Candidate) -> float:
    return sum(abs(x - y) for x, y in zip(a.q, b.q))


def sync_error(prev_node: PairNode, node: PairNode) -> float:
    left_motion = arm_l1_delta(prev_node.left, node.left) / 7.0
    right_motion = arm_l1_delta(prev_node.right, node.right) / 7.0
    return abs(left_motion - right_motion)


def limit_cost(c: Candidate) -> float:
    margin = max(c.min_margin_deg, 1e-3)
    return 1.0 / margin


def unary_cost(node: PairNode, w_limit: float, w_pose: float) -> float:
    pose = (
        node.left.fk_pos_err_mm
        + node.right.fk_pos_err_mm
        + 20.0 * (node.left.fk_rot_err_rad + node.right.fk_rot_err_rad)
    )
    return w_limit * (limit_cost(node.left) + limit_cost(node.right)) + w_pose * pose


def transition_cost(
    prev_node: PairNode,
    node: PairNode,
    w_jump: float,
    w_sync: float,
) -> float:
    return (
        w_jump * joint_l1_delta(pair_q(prev_node), pair_q(node))
        + w_sync * sync_error(prev_node, node)
    )


def node_local_cost(
    prev_node: PairNode | None,
    node: PairNode,
    w_limit: float,
    w_pose: float,
    w_jump: float,
    w_sync: float,
) -> float:
    cost = unary_cost(node, w_limit, w_pose)
    if prev_node is not None:
        cost += transition_cost(prev_node, node, w_jump, w_sync)
    return cost


def choose_fixed_seed(layers: list[list[PairNode]], preferred_seed: str) -> list[PairNode]:
    out: list[PairNode] = []
    prev: PairNode | None = None
    for layer in layers:
        exact = [
            n
            for n in layer
            if n.left.seed_name == preferred_seed and n.right.seed_name == preferred_seed
        ]
        if exact:
            out.append(exact[0])
            prev = exact[0]
            continue
        if prev is None:
            out.append(layer[0])
            prev = layer[0]
            continue
        best = min(layer, key=lambda n: joint_l1_delta(pair_q(prev), pair_q(n)))
        out.append(best)
        prev = best
    return out


def choose_nearest(layers: list[list[PairNode]], w_limit: float, w_pose: float) -> list[PairNode]:
    out = [min(layers[0], key=lambda n: unary_cost(n, w_limit, w_pose))]
    for layer in layers[1:]:
        prev = out[-1]
        out.append(min(layer, key=lambda n: joint_l1_delta(pair_q(prev), pair_q(n))))
    return out


def choose_greedy(
    layers: list[list[PairNode]],
    w_limit: float,
    w_pose: float,
    w_jump: float,
    w_sync: float,
) -> list[PairNode]:
    out = [min(layers[0], key=lambda n: unary_cost(n, w_limit, w_pose))]
    for layer in layers[1:]:
        prev = out[-1]
        out.append(
            min(
                layer,
                key=lambda n: node_local_cost(prev, n, w_limit, w_pose, w_jump, w_sync),
            )
        )
    return out


def choose_dp(
    layers: list[list[PairNode]],
    w_limit: float,
    w_pose: float,
    w_jump: float,
    w_sync: float,
) -> tuple[list[PairNode], float]:
    costs: list[list[float]] = []
    parent: list[list[int]] = []

    costs.append([unary_cost(node, w_limit, w_pose) for node in layers[0]])
    parent.append([-1 for _ in layers[0]])

    for i in range(1, len(layers)):
        prev_layer = layers[i - 1]
        layer = layers[i]
        layer_costs: list[float] = []
        layer_parent: list[int] = []
        for node in layer:
            u = unary_cost(node, w_limit, w_pose)
            best_prev = 0
            best_cost = math.inf
            for j, prev_node in enumerate(prev_layer):
                c = costs[i - 1][j] + transition_cost(prev_node, node, w_jump, w_sync)
                if c < best_cost:
                    best_cost = c
                    best_prev = j
            layer_costs.append(u + best_cost)
            layer_parent.append(best_prev)
        costs.append(layer_costs)
        parent.append(layer_parent)

    last_index = min(range(len(costs[-1])), key=lambda j: costs[-1][j])
    best_total = costs[-1][last_index]
    sequence = [layers[-1][last_index]]
    for i in range(len(layers) - 1, 0, -1):
        last_index = parent[i][last_index]
        sequence.append(layers[i - 1][last_index])
    sequence.reverse()
    return sequence, best_total


def evaluate_sequence(
    method: str,
    seq: list[PairNode],
    objective_cost: float,
    planning_time_ms: float,
) -> Metrics:
    total_motion = 0.0
    max_jump = 0.0
    sync_values: list[float] = []
    for prev, node in zip(seq, seq[1:]):
        dq_l1 = joint_l1_delta(pair_q(prev), pair_q(node))
        dq_inf = joint_inf_delta(pair_q(prev), pair_q(node))
        total_motion += dq_l1
        max_jump = max(max_jump, dq_inf)
        sync_values.append(sync_error(prev, node))

    pos_errors = [n.left.fk_pos_err_mm for n in seq] + [n.right.fk_pos_err_mm for n in seq]
    rot_errors_deg = [
        math.degrees(n.left.fk_rot_err_rad) for n in seq
    ] + [math.degrees(n.right.fk_rot_err_rad) for n in seq]
    margins = [
        min(n.left.min_margin_deg, n.right.min_margin_deg)
        for n in seq
    ]

    return Metrics(
        method=method,
        success=True,
        nodes=len(seq),
        total_joint_motion_l1_deg=total_motion,
        max_joint_jump_inf_deg=max_jump,
        min_joint_margin_deg=min(margins),
        mean_pose_pos_err_mm=sum(pos_errors) / len(pos_errors),
        max_pose_pos_err_mm=max(pos_errors),
        mean_pose_rot_err_deg=sum(rot_errors_deg) / len(rot_errors_deg),
        max_pose_rot_err_deg=max(rot_errors_deg),
        mean_sync_error_deg=sum(sync_values) / len(sync_values) if sync_values else 0.0,
        max_sync_error_deg=max(sync_values) if sync_values else 0.0,
        objective_cost=objective_cost,
        planning_time_ms=planning_time_ms,
    )


def sequence_objective(
    seq: list[PairNode],
    w_limit: float,
    w_pose: float,
    w_jump: float,
    w_sync: float,
) -> float:
    total = 0.0
    for i, node in enumerate(seq):
        total += unary_cost(node, w_limit, w_pose)
        if i > 0:
            total += transition_cost(seq[i - 1], node, w_jump, w_sync)
    return total


def write_sequence(path: Path, method: str, seq: list[PairNode]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "method",
                "step",
                "left_seed",
                "right_seed",
                "left_margin_deg",
                "right_margin_deg",
                "left_pos_err_mm",
                "right_pos_err_mm",
                *[f"left_q{i}_deg" for i in range(1, 8)],
                *[f"right_q{i}_deg" for i in range(1, 8)],
            ]
        )
        for node in seq:
            writer.writerow(
                [
                    method,
                    node.step,
                    node.left.seed_name,
                    node.right.seed_name,
                    f"{node.left.min_margin_deg:.6f}",
                    f"{node.right.min_margin_deg:.6f}",
                    f"{node.left.fk_pos_err_mm:.6f}",
                    f"{node.right.fk_pos_err_mm:.6f}",
                    *[f"{v:.6f}" for v in node.left.q],
                    *[f"{v:.6f}" for v in node.right.q],
                ]
            )


def write_metrics(path: Path, metrics: list[Metrics]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(list(Metrics.__dataclass_fields__.keys()))
        for m in metrics:
            writer.writerow(
                [
                    m.method,
                    int(m.success),
                    m.nodes,
                    f"{m.total_joint_motion_l1_deg:.6f}",
                    f"{m.max_joint_jump_inf_deg:.6f}",
                    f"{m.min_joint_margin_deg:.6f}",
                    f"{m.mean_pose_pos_err_mm:.6f}",
                    f"{m.max_pose_pos_err_mm:.6f}",
                    f"{m.mean_pose_rot_err_deg:.6f}",
                    f"{m.max_pose_rot_err_deg:.6f}",
                    f"{m.mean_sync_error_deg:.6f}",
                    f"{m.max_sync_error_deg:.6f}",
                    f"{m.objective_cost:.6f}",
                    f"{m.planning_time_ms:.6f}",
                ]
            )


def run_method(name: str, fn) -> tuple[list[PairNode], float]:
    start = time.perf_counter()
    seq = fn()
    elapsed_ms = (time.perf_counter() - start) * 1000.0
    return seq, elapsed_ms


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Run offline dual-arm candidate-graph IK sequence optimization."
    )
    parser.add_argument("--candidates", required=True, type=Path)
    parser.add_argument("--out-dir", required=True, type=Path)
    parser.add_argument("--fixed-seed", default="safe_seed")
    parser.add_argument("--w-limit", type=float, default=40.0)
    parser.add_argument("--w-pose", type=float, default=1.0)
    parser.add_argument("--w-jump", type=float, default=1.0)
    parser.add_argument("--w-sync", type=float, default=5.0)
    parser.add_argument(
        "--force-start-current",
        action="store_true",
        help="Force the first dual-arm node to use current/current seed candidates.",
    )
    parser.add_argument("--start-left-seed", default="current")
    parser.add_argument("--start-right-seed", default="current")
    args = parser.parse_args()

    grouped = load_candidates(args.candidates)
    layers = build_layers(grouped)
    if args.force_start_current:
        layers = force_first_layer_seed(
            layers, args.start_left_seed, args.start_right_seed
        )
    pair_count = sum(len(layer) for layer in layers)
    print(f"loaded {len(layers)} waypoint layers, {pair_count} dual-arm pair nodes")

    methods: list[tuple[str, list[PairNode], float]] = []

    seq, elapsed = run_method(
        "fixed_seed",
        lambda: choose_fixed_seed(layers, args.fixed_seed),
    )
    methods.append(("fixed_seed", seq, elapsed))

    seq, elapsed = run_method(
        "nearest",
        lambda: choose_nearest(layers, args.w_limit, args.w_pose),
    )
    methods.append(("nearest", seq, elapsed))

    seq, elapsed = run_method(
        "greedy",
        lambda: choose_greedy(layers, args.w_limit, args.w_pose, args.w_jump, args.w_sync),
    )
    methods.append(("greedy", seq, elapsed))

    start = time.perf_counter()
    dp_seq, dp_objective = choose_dp(
        layers, args.w_limit, args.w_pose, args.w_jump, args.w_sync
    )
    dp_elapsed = (time.perf_counter() - start) * 1000.0
    methods.append(("proposed_dp", dp_seq, dp_elapsed))

    metrics: list[Metrics] = []
    for name, seq, elapsed in methods:
        objective = (
            dp_objective
            if name == "proposed_dp"
            else sequence_objective(seq, args.w_limit, args.w_pose, args.w_jump, args.w_sync)
        )
        metrics.append(evaluate_sequence(name, seq, objective, elapsed))
        write_sequence(args.out_dir / f"{name}_selected_sequence.csv", name, seq)

    write_metrics(args.out_dir / "metrics_summary.csv", metrics)

    for m in metrics:
        print(
            f"{m.method}: total_motion={m.total_joint_motion_l1_deg:.3f} deg, "
            f"max_jump={m.max_joint_jump_inf_deg:.3f} deg, "
            f"min_margin={m.min_joint_margin_deg:.3f} deg, "
            f"sync_mean={m.mean_sync_error_deg:.3f} deg, "
            f"cost={m.objective_cost:.3f}"
        )
    print(f"wrote results to {args.out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
