#!/usr/bin/env python3
"""Sampling-time skew between two joint_states streams (input: record_joint_states.py).

    python3 tools/analyze_skew.py joint_states.csv [--skip 5]

Reports, in microseconds:
 * per topic: message rate, inter-sample interval (jitter), gaps (missed
   samples) and delivery latency (recv - stamp);
 * skew: for every sample of the first topic, the offset to the nearest-in-time
   sample of the second topic (a - b, signed). Its absolute value is bounded by
   half a sample period. What matters is its distribution and its drift: two
   independent driver timers slowly slide against each other, so the offset
   sweeps through the whole range over time (the script estimates the drift
   from the mean sample intervals).

The stamps come from the driver node (not from the servos), so the skew is that
of the drivers' sampling loops plus whatever delay precedes stamping. The
nearest-sample offset is the sampling mismatch a consumer sees if it always
uses the newest sample of each stream.
"""

import argparse
import bisect
import csv
import math
import statistics
from collections import defaultdict


def pct(v, q):
    return v[max(0, min(len(v) - 1, math.ceil(q * len(v)) - 1))]


def row(name, vals, width=34):
    v = sorted(vals)
    n = len(v)
    print(f"  {name:{width}} {n:6d} {sum(v) / n / 1e3:10.1f} {pct(v, .5) / 1e3:10.1f} "
          f"{pct(v, .95) / 1e3:10.1f} {pct(v, .99) / 1e3:10.1f} {v[-1] / 1e3:10.1f}")


def header(title):
    print(f"\n{title}")
    print(f"  {'':34} {'n':>6} {'mean':>10} {'p50':>10} {'p95':>10} {'p99':>10} {'max':>10}  [us]")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("--skip", type=float, default=0.0, help="discard the first N seconds")
    args = ap.parse_args()

    streams = defaultdict(list)  # topic -> [(seq, stamp, recv)]
    with open(args.csv, newline="") as f:
        for r in csv.DictReader(f):
            streams[r["topic"]].append((int(r["seq"]), int(r["stamp_ns"]), int(r["recv_ns"])))
    topics = list(streams)
    if len(topics) < 2:
        raise SystemExit("need two topics in the CSV")
    t0 = min(s[0][1] for s in streams.values())
    for t in topics:
        streams[t] = sorted((x for x in streams[t] if x[1] - t0 >= args.skip * 1e9),
                            key=lambda x: x[1])

    header("Per topic")
    for t in topics:
        s = streams[t]
        stamps = [x[1] for x in s]
        dts = [b - a for a, b in zip(stamps, stamps[1:])]
        med = sorted(dts)[len(dts) // 2]
        rate = 1e9 / med if med else float("nan")
        gaps = sum(1 for d in dts if d > 1.5 * med)
        print(f"\n  {t}: {len(s)} samples, median interval {med / 1e3:.0f} us (~{rate:.1f} Hz), "
              f"{gaps} gaps (>1.5x median)")
        row("inter-sample interval", dts)
        row("delivery latency (recv - stamp)", [x[2] - x[1] for x in s])
        seqs = [x[0] for x in s]
        miss = sum(b - a - 1 for a, b in zip(seqs, seqs[1:]) if b - a > 1)
        if miss:
            print(f"  note: {miss} messages missing by sequence number (recorder drops)")

    a, b = topics[0], topics[1]
    sb = [x[1] for x in streams[b]]
    offs, times = [], []
    for _, st, _ in streams[a]:
        i = bisect.bisect_left(sb, st)
        cands = [sb[j] for j in (i - 1, i) if 0 <= j < len(sb)]
        if not cands:
            continue
        nearest = min(cands, key=lambda x: abs(x - st))
        offs.append(st - nearest)
        times.append((st - t0) / 1e9)
    header(f"Sampling skew {a} - {b} (nearest sample of {b})")
    row("signed offset", offs)
    row("absolute offset", [abs(o) for o in offs])
    # Drift: the offset wraps around at half a period, so a linear fit of the
    # offset over time is meaningless. Estimate the slide of one stream against
    # the other from the mean sample intervals over the whole recording instead.
    def interval_stats(t):
        st = [x[1] for x in streams[t]]
        dts = [y - x for x, y in zip(st, st[1:])]
        mean = (st[-1] - st[0]) / (len(st) - 1)
        # Error of the mean interval from the jitter of the two end stamps.
        err = statistics.pstdev(dts) / (len(st) - 1) / mean * 1e6
        return mean, err
    (dt_a, err_a), (dt_b, err_b) = interval_stats(a), interval_stats(b)
    slide = (1.0 - dt_b / dt_a) * 1e6  # us the streams slide against each other per second
    resolution = err_a + err_b
    covered = (streams[a][-1][1] - streams[a][0][1]) / 1e9
    print(f"\n  mean sample interval: {a}: {dt_a / 1e3:.3f} us, {b}: {dt_b / 1e3:.3f} us")
    print(f"  estimated relative drift: {slide:+.1f} us per second (resolution about "
          f"+/-{resolution:.1f} us per second for this recording)")
    if abs(slide) < 2 * resolution:
        print("  -> no drift detectable within the measurement resolution.")
    else:
        cycle = (dt_a / 1e3) / abs(slide)  # seconds for the offset to sweep one sample period
        print(f"  -> the offset sweeps through a full sample period about every {cycle:.1f} s"
              f" (recording: {covered:.0f} s).")
        if covered < cycle:
            print(f"     The recording covers only {covered / cycle:.1%} of one sweep: the offset above is"
                  f" valid for this time window only\n     and changes slowly. Record for at least"
                  f" {cycle:.0f} s to see its full range.")


if __name__ == "__main__":
    main()
