"""Passive ROS 2 JointState logger. Never starts a driver or sends actuator commands."""
import argparse
import csv
import json
import math
import statistics
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
AXES = [f"J{i}" for i in range(1, 8)]
FIELDS = ("position", "velocity", "effort")
UNITS = ("rad", "rad_s", "Nm")
HEADER = ["header_ns", "receive_monotonic_ns"] + [
    f"{j}_{f}_{u}" for f, u in zip(FIELDS, UNITS) for j in AXES
]


def load_names(file):
    with Path(file).open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    if [r.get("axis") for r in rows] != AXES:
        raise ValueError("joint_map.csv must contain J1 through J7 in that order")
    names = [(r.get("actual_joint_name") or "").strip() for r in rows]
    if not all(names) or len(set(names)) != 7:
        raise ValueError("Fill seven unique actual_joint_name cells from observed joint names")
    return names


def sample(msg, names, now):
    lookup = {s: i for i, s in enumerate(msg.name)}
    if len(lookup) != len(msg.name) or len(names) != 7 or len(set(names)) != 7:
        raise ValueError("duplicate or invalid joint list")
    if not all(s in lookup for s in names):
        raise ValueError("missing mapped joint")
    stamp = msg.header.stamp
    row = [int(stamp.sec)*1_000_000_000 + int(stamp.nanosec), now]
    for field in FIELDS:
        vals = getattr(msg, field)
        if not len(vals) and field != "position":
            row += [""] * 7
            continue
        if len(vals) != len(msg.name):
            raise ValueError("missing or malformed " + field)
        values = [float(vals[lookup[s]]) for s in names]
        if not all(math.isfinite(x) for x in values):
            raise ValueError("nonfinite " + field)
        row += values
    return row


def summarize(rows):
    out = {"valid_messages": len(rows)}
    if not rows:
        return out
    intervals = [(b[1]-a[1])/1e6 for a,b in zip(rows, rows[1:])]
    out["receive_span_s"] = (rows[-1][1]-rows[0][1])/1e9
    out["zero_header_stamps"] = sum(r[0] == 0 for r in rows)
    out["non_increasing_header_stamps"] = sum(b[0] <= a[0] for a,b in zip(rows,rows[1:]))
    if intervals:
        out["median_receive_gap_ms"] = statistics.median(intervals)
        out["max_receive_gap_ms"] = max(intervals)
    out["missing_velocity_rows"] = sum(r[9] == "" for r in rows)
    out["missing_effort_rows"] = sum(r[16] == "" for r in rows)
    out["constant_effort_axes"] = [name for i,name in enumerate(AXES)
        if len({r[16+i] for r in rows if r[16+i] != ""}) == 1]
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["inspect", "record"])
    parser.add_argument("--topic", default="/joint_states")
    parser.add_argument("--map", type=Path, default=HERE/"joint_map.csv")
    parser.add_argument("--seconds", type=float, default=10.)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--source", choices=["unknown", "mock", "hardware", "replay"], default="unknown")
    args = parser.parse_args()
    if not (0 < args.seconds <= 600):
        parser.error("Choose a recording interval in (0, 600] seconds")
    names = []
    if args.mode == "record":
        names = load_names(args.map)
        if not args.out or args.out.exists():
            parser.error("Select a new directory using --out")
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    rows, skipped, observed = [], {}, set()

    def receive(msg):
        now = time.monotonic_ns()
        if args.mode == "inspect":
            shape = (tuple(msg.name), len(msg.position), len(msg.velocity), len(msg.effort))
            if shape not in observed:
                print("names, position/velocity/effort lengths", shape, flush=True)
                observed.add(shape)
            return
        try:
            rows.append(sample(msg, names, now))
        except ValueError as exc:
            skipped[str(exc)] = skipped.get(str(exc), 0) + 1

    rclpy.init(args=[])
    node = rclpy.create_node("openarm_feedback_observer", enable_rosout=False,
                              start_parameter_services=False)
    try:
        node.create_subscription(JointState, args.topic, receive, qos_profile_sensor_data)
        deadline = time.monotonic() + args.seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.10)
        publishers = [p.node_namespace.rstrip("/")+"/"+p.node_name
                      for p in node.get_publishers_info_by_topic(args.topic)]
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print("Publishers at end:", publishers)
    if args.mode == "inspect":
        return 0 if observed else 2
    stats = dict(summarize(rows), topic=args.topic, mapped_names=names,
                 publishers_at_end=publishers, rejected=skipped,
                 source_declared_by_operator=args.source, requested_duration_s=args.seconds,
                 source_verified_by_program=False)
    args.out.mkdir(parents=True, exist_ok=False)
    with (args.out/"joint_states.csv").open("x", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(HEADER)
        w.writerows(rows)
    report = json.dumps(stats, indent=2, ensure_ascii=False)
    (args.out/"summary.json").write_text(report, encoding="utf-8")
    print(report)
    print("Data quality only. Confirm hardware identity, effort source and limits separately.")
    return 0 if len(rows) >= 2 else 2


if __name__ == "__main__":
    raise SystemExit(main())
