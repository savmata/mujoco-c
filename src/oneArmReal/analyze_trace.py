#!/usr/bin/env python3
"""Timing analysis of a TwoArmController trace (LF tracing + manually set tracepoints).

Input: the CSV written by `trace_to_csv main_0.lft` (or the .lft itself, if
`trace_to_csv` is on PATH or named in $TRACE_TO_CSV).

    python3 tools/analyze_trace.py main_0.csv --skip 15
    python3 tools/analyze_trace.py main_0.lft --leader right --chain-csv chain.csv

What it reports (all times in microseconds unless noted):

 1. Reaction duration           per reaction group (e.g. the planner tick of the
                                leader and of the follower, bridge read/command).
 2. Execution lag               physical start of a reaction minus its logical
                                tag. The Python target runs on ONE worker, so
                                reactions of one tick execute back to back and
                                later ones inherit the delay of earlier ones.
 3. Tick makespan / overrun     time from the tag until the last reaction of the
                                tick finished; a tick overruns if that exceeds
                                one period (the next tick then starts late).
 4. Latency chain               leader sample read -> goal sent to / received by
                                the follower -> follower command published, with
                                every hop (= message exchange between the arm
                                controllers inside one process).
 5. User tracepoints            ROS-side metrics recorded by RealRobotROS2 and
                                the sample skew recorded by SampleSkewProbe.
"""

import argparse
import csv
import math
import os
import subprocess
import sys
from collections import defaultdict

# Reaction numbers are the declaration order inside each reactor.
#  In the trace CSV they appear in the column "Destination".
REACTION_NAMES = {
    "robotDriver": ["startup", "restart", "read_state", "command", "shutdown"],
    "planner": ["startup", "tick", "goal", "actual_position"],
    "read_data": ["tick", "qposition", "qvelocity"],
    "motor_ctrl": ["tick", "motor"],
    "goal_mux": ["goal", "sensor_goal"],
    "coordinator": ["position_a", "position_b"],
}
ARM_REACTIONS = ["startup", "read_state_timer"]

# (last path component, reaction number) that are reported by default.
FOCUS = [("robotDriver", 2), ("robotDriver", 3), ("planner", 1), ("read_data", 0),
         ("motor_ctrl", 0), ("motor_ctrl", 1), ("goal_mux", 1),
         ("coordinator", 0), ("coordinator", 1)]


def label(reactor, idx):
    last = reactor.rsplit(".", 1)[-1]
    names = REACTION_NAMES.get(last)
    if names is None and last.endswith("ArmController"):
        names = ARM_REACTIONS
    if names is not None and 0 <= idx < len(names):
        return f"{reactor}.{names[idx]}"
    return f"{reactor}.reaction{idx}"


def pct(sorted_vals, q):
    if not sorted_vals:
        return float("nan")
    k = max(0, min(len(sorted_vals) - 1, math.ceil(q * len(sorted_vals)) - 1))
    return sorted_vals[k]


def stats_row(vals):
    v = sorted(vals)
    n = len(v)
    if n == 0:
        return None
    return (n, sum(v) / n, pct(v, 0.5), pct(v, 0.95), pct(v, 0.99), v[-1])


def us(x):
    return x / 1000.0


def print_table(title, rows, unit="us", name_width=52):
    """rows: list of (name, values_in_ns)."""
    print(f"\n{title}")
    print(f"  {'':{name_width}} {'n':>6} {'mean':>10} {'p50':>10} {'p95':>10} {'p99':>10} {'max':>10}  [{unit}]")
    for name, vals in rows:
        s = stats_row(vals)
        if s is None:
            continue
        n, mean, p50, p95, p99, mx = s
        print(f"  {name:{name_width}} {n:6d} {us(mean):10.1f} {us(p50):10.1f} "
              f"{us(p95):10.1f} {us(p99):10.1f} {us(mx):10.1f}")


def ensure_csv(path):
    if not path.endswith(".lft"):
        return path
    tool = os.environ.get("TRACE_TO_CSV", "trace_to_csv")
    subprocess.run([tool, path], check=True, stdout=subprocess.DEVNULL)
    return path[:-4] + ".csv"


class Trace:
    def __init__(self, path, t_min, t_max):
        self.reactions = []            # dicts: reactor, rxn, logical, start, end
        self.by_key = defaultdict(dict)  # (reactor, rxn) -> {logical: record}
        self.user = defaultdict(list)  # description -> [(logical, value)]
        pending = {}                   # worker -> record (single worker in practice)
        with open(path, newline="") as f:
            rd = csv.reader(f, skipinitialspace=True)
            next(rd, None)  # header
            for row in rd:
                if len(row) < 9:
                    continue
                ev, reactor = row[0], row[1]
                try:
                    worker, num = int(row[2]), int(row[3])
                    logical, phys, extra = int(row[4]), int(row[6]), int(row[8])
                except ValueError:
                    continue
                if logical < t_min or logical > t_max:
                    continue
                if ev == "Reaction starts":
                    pending[worker] = {"reactor": reactor, "rxn": num,
                                       "logical": logical, "start": phys}
                elif ev == "Reaction ends":
                    rec = pending.pop(worker, None)
                    if rec is None:
                        continue
                    rec["end"] = phys
                    self.reactions.append(rec)
                    self.by_key[(rec["reactor"], rec["rxn"])][rec["logical"]] = rec
                elif ev == "User-defined valued event":
                    self.user[reactor].append((logical, extra))


def focus_groups(tr, show_all):
    groups = defaultdict(list)
    for r in tr.reactions:
        last = r["reactor"].rsplit(".", 1)[-1]
        if show_all or (last, r["rxn"]) in FOCUS:
            groups[(r["reactor"], r["rxn"])].append(r)
    return sorted(groups.items(), key=lambda kv: (kv[0][0], kv[0][1]))


def infer_period(tr, driver):
    ticks = sorted(tr.by_key.get((driver, 2), {}))
    diffs = sorted(b - a for a, b in zip(ticks, ticks[1:]) if b > a)
    return diffs[len(diffs) // 2] if diffs else 100_000_000


def section_durations_and_lag(tr, show_all):
    groups = focus_groups(tr, show_all)
    print_table("1. Reaction duration (end - start)",
                [(label(*k), [r["end"] - r["start"] for r in v]) for k, v in groups])
    print_table("2. Execution lag (physical start - logical tag)",
                [(label(*k), [r["start"] - r["logical"] for r in v]) for k, v in groups])


def section_ticks(tr, period):
    first, last = {}, {}
    for r in tr.reactions:
        t = r["logical"]
        first[t] = min(first.get(t, r["start"]), r["start"])
        last[t] = max(last.get(t, r["end"]), r["end"])
    tags = sorted(first)
    makespan = [last[t] - first[t] for t in tags]
    end_lag = [last[t] - t for t in tags]
    over = sum(1 for t in tags if last[t] - t > period)
    print_table("3. Tick makespan (last reaction end - first reaction start of a tag)",
                [("all tags", makespan)])
    print_table("   Tick end lag (last reaction end - logical tag)", [("all tags", end_lag)])
    print(f"  period = {us(period):.0f} us; ticks finishing later than one period "
          f"after their tag: {over} of {len(tags)}")


def section_chain(tr, args, period):
    leader, follower = f"{args.leader}ArmController", f"{args.follower}ArmController"
    coord_rxn = 0 if args.leader == "left" else 1  # leader_is_a <=> leader is left
    k = args.pipeline_ticks
    chain = [
        ("read", f"{leader}.robotDriver", 2),
        ("coord", "coordinator", coord_rxn),
        ("mux", f"{follower}.goal_mux", 1),
        ("goal", f"{follower}.waist.planner", 2),
    ]
    cmd_key = (f"{follower}.robotDriver", 3)
    seq_desc = f"{args.leader_robot}/sample_seq"
    age_desc = f"{args.leader_robot}/age_at_lf_ns"
    seq_tags = {t for t, _ in tr.user.get(seq_desc, [])}
    age = dict(tr.user.get(age_desc, []))

    rows = defaultdict(list)
    chain_rows = []
    for t in sorted(seq_tags):
        recs = {name: tr.by_key.get((reactor, rxn), {}).get(t) for name, reactor, rxn in chain}
        cmd = tr.by_key.get(cmd_key, {}).get(t + k * period)
        if any(v is None for v in recs.values()) or cmd is None:
            continue
        rd, co, mx, go = (recs[n] for n in ("read", "coord", "mux", "goal"))
        row = {
            "tag_ns": t,
            "read_duration": rd["end"] - rd["start"],
            "hop_read_to_coordinator": co["start"] - rd["end"],
            "coordinator_duration": co["end"] - co["start"],
            "hop_coordinator_to_follower": mx["start"] - co["end"],
            "goal_mux_duration": mx["end"] - mx["start"],
            "hop_mux_to_planner": go["start"] - mx["end"],
            "read_start_to_goal_sent": co["end"] - rd["start"],
            "read_start_to_goal_received": go["end"] - rd["start"],
            "read_start_to_command_end": cmd["end"] - rd["start"],
        }
        if t in age:
            row["sensor_stamp_to_goal_sent"] = age[t] + row["read_start_to_goal_sent"]
            row["sensor_stamp_to_command_end"] = age[t] + row["read_start_to_command_end"]
        chain_rows.append(row)
        for key, val in row.items():
            if key != "tag_ns":
                rows[key].append(val)

    print(f"\n4. Latency chain: leader '{args.leader}' -> follower '{args.follower}'"
          f" ({len(chain_rows)} complete samples)")
    if not chain_rows:
        print("  No complete chains found. Check --leader/--follower, --leader-robot,"
              " --pipeline-ticks, and that the leader delivered samples after --skip.")
        return
    order = ["read_duration", "hop_read_to_coordinator", "coordinator_duration",
             "hop_coordinator_to_follower", "goal_mux_duration", "hop_mux_to_planner",
             "read_start_to_goal_sent", "read_start_to_goal_received",
             "read_start_to_command_end", "sensor_stamp_to_goal_sent",
             "sensor_stamp_to_command_end"]
    print_table("   Hops and totals", [(n, rows[n]) for n in order if n in rows])
    print(f"  pipeline: sample read at tag T -> command published at tag T + {k} x period "
          f"({k * us(period):.0f} us logical, deterministic).")
    print("  read_start_to_command_end therefore contains that logical delay plus the physical"
          " execution lag.")
    print("  sensor_stamp_* add the sample age at the moment LF received it (header.stamp"
          " based, same machine).")
    if args.chain_csv:
        with open(args.chain_csv, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(chain_rows[0].keys()))
            w.writeheader()
            w.writerows(chain_rows)
        print(f"  per-sample chain written to {args.chain_csv}")


def section_user(tr):
    print("\n5. User tracepoints (ROS side and sample skew)")
    rows = []
    for desc in sorted(tr.user):
        vals = [v for _, v in tr.user[desc]]
        if desc.endswith("/sample_seq"):
            seqs = vals
            stale = sum(1 for a, b in zip(seqs, seqs[1:]) if a == b)
            print(f"  {desc}: {len(seqs)} reads, {stale} returned the same sample as the "
                  f"previous read (stale), {seqs[-1] - seqs[0]} new messages in between")
            continue
        if desc.endswith("/both_fresh"):
            print(f"  {desc}: {sum(vals)} of {len(vals)} ticks had two fresh samples")
            continue
        if desc.endswith("/stamp_ns") and not desc.startswith("skew/"):
            continue  # raw epoch stamps, only useful for offline joins
        if desc.startswith("skew/"):
            rows.append((desc + " (abs)", [abs(v) for v in vals]))
            fresh_desc = desc.rsplit("/", 1)[0] + "/both_fresh"
            fresh = {t for t, v in tr.user.get(fresh_desc, []) if v == 1}
            only = [abs(v) for t, v in tr.user[desc] if t in fresh]
            if only:
                rows.append((desc + " (abs, both fresh)", only))
            print(f"  {desc}: signed mean = {us(sum(vals) / len(vals)):.1f} us "
                  f"(positive: first arm's samples are newer)")
        else:
            rows.append((desc, vals))
    print_table("   Statistics", rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("trace", help="CSV from trace_to_csv (or the .lft file)")
    ap.add_argument("--leader", choices=["left", "right"], default="left")
    ap.add_argument("--leader-robot", help="robot_name of the leader (default: same as --leader)")
    ap.add_argument("--follower", help="default: the other side")
    ap.add_argument("--skip", type=float, default=0.0, help="discard the first N s (logical time)")
    ap.add_argument("--end", type=float, default=float("inf"), help="stop at N s (logical time)")
    ap.add_argument("--pipeline-ticks", type=int, default=2,
                    help="ticks between leader read and follower command (default 2)")
    ap.add_argument("--all", action="store_true", help="report every reaction, not only the focus set")
    ap.add_argument("--chain-csv", help="write the per-sample latency chain to this CSV")
    args = ap.parse_args()
    args.follower = args.follower or ("right" if args.leader == "left" else "left")
    args.leader_robot = args.leader_robot or args.leader

    path = ensure_csv(args.trace)
    tr = Trace(path, int(args.skip * 1e9), int(args.end * 1e9) if args.end != float("inf") else 1 << 62)
    if not tr.reactions:
        sys.exit("No reaction events found in the selected window.")
    leader_driver = f"{args.leader}ArmController.robotDriver"
    period = infer_period(tr, leader_driver)
    span = (max(r["logical"] for r in tr.reactions) - min(r["logical"] for r in tr.reactions)) / 1e9
    print(f"Trace: {path}  window: {args.skip:.1f} s ... , {len(tr.reactions)} reactions, "
          f"{span:.1f} s logical time, period {us(period) / 1000:.0f} ms")

    section_durations_and_lag(tr, args.all)
    section_ticks(tr, period)
    section_chain(tr, args, period)
    section_user(tr)


if __name__ == "__main__":
    main()
