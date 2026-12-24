"""Run the offline matrix and emit CSV data and a self-contained local plot."""
import argparse
import base64
import csv
from itertools import product
import json
from math import hypot
from pathlib import Path
import zlib

from adaptive import AdaptiveTrim, dot
from simulate import (CASES, DELAYS_MS, DELAY_PATHS, DT, FREQUENCIES, GOAL, HISTORY,
                      LOW, MODES, TICK_MS, Case, Trim, metrics, mul, rollout, sub)


HERE = Path(__file__).resolve().parent
OUTPUT = HERE.parents[1] / "logs" / "xyz_outer_loop"
DISPLAY = ("settle_s", "settle_5mm_s", "below_mm", "rebound_mm", "final_norm_mm",
           "final_z_mm", "measured_z_mm", "activation_s", "tail_rms_mm")
EXTRA = (
    Case("early", "补偿中 · 2.5 秒时撤去偏差", plant=LOW, release_ms=2500),
    Case("mixed", "仅撤去 Z · 保留 XY 偏差", plant=HISTORY, release_ms=8000,
         remaining=(*HISTORY[:2], 0.)),
    Case("partial", "偏差减半 · 仍低 41 mm", plant=LOW, release_ms=8000,
         remaining=(0., 0., -.041)),
    Case("gradual", "偏差在 3 秒内逐渐消失", plant=LOW, release_ms=6500, fade_ms=3000),
    Case("reverse", "偏高 82 mm 后撤去偏差", plant=(0., 0., .082), release_ms=8000),
    Case("xy", "撤去水平方向偏差", plant=(.053, -.061, 0.), release_ms=8000),
)


def diagnostics(case, samples, values, events):
    """After-the-fact scoring. The policy never sees these times or directions."""
    ticks = [s for s in samples if s.ms % TICK_MS == 0]
    changes = [hypot(*sub(b.offset, a.offset))/DT for a, b in zip(ticks, ticks[1:])]
    result = dict(first_trim_s=next((s.ms/1000 for s in ticks if hypot(*s.offset) > 1e-12), None),
                  peak_trim_rate_mm_s=max(changes)*1000,
                  withdraw_s=next((t/1000 for t, state, _ in events if state == "WITHDRAW"), None),
                  release_s=None, post_peak_mm=None, post_settle_s=None, post_5mm_s=None,
                  post_max_xy_mm=None)
    if case.release_ms is not None:
        after = [s.actual for s in samples if s.ms >= case.release_ms]
        direction = sub(case.remaining, case.plant)
        unit = mul(direction, 1/hypot(*direction))
        result["release_s"] = case.release_ms/1000
        result["post_peak_mm"] = max(0., max(dot(sub(p, GOAL), unit) for p in after))*1000
        result["post_max_xy_mm"] = max(hypot(*sub(p, GOAL)[:2]) for p in after)*1000
        for src, dst in (("settle_s", "post_settle_s"), ("settle_5mm_s", "post_5mm_s")):
            if values[src] is not None:
                result[dst] = max(0., values[src]-result["release_s"])
    return result


def trace_row(keys, sample):
    row = dict(keys, t_from_end_s=sample.ms/1000, active=int(sample.active))
    for field, vec, unit in (
        ("nominal", sample.nominal, "m"), ("command", sample.command, "m"),
        ("actual", sample.actual, "m"), ("measured", sample.measured, "m"),
        ("velocity", sample.velocity, "mps"), ("trim", sample.offset, "m"),
        ("error", sub(sample.actual, GOAL), "m"),
    ):
        row.update({f"{field}_{axis}_{unit}": round(x, 9) for axis, x in zip("xyz", vec)})
    return row


def series(values):
    """Tenths of a millimetre. Store the constant tail only once."""
    data = [round(x*10_000) for x in values]
    while len(data) > 1 and data[-1] == data[-2]:
        data.pop()
    return data


def chart_row(samples, values):
    points = [s for s in samples if s.ms >= 0 and s.ms % 100 == 0]
    row = {name: values[name] for name in DISPLAY}
    if "post_peak_mm" in values:
        for name in ("first_trim_s", "post_peak_mm", "post_settle_s", "post_5mm_s"):
            row[name] = values[name]
    for i, axis in enumerate("xyz"):
        row[axis] = series(s.actual[i]-GOAL[i] for s in points)
    row["feedback"] = series(s.measured[2]-GOAL[2] for s in points)
    row["trim"] = series(s.offset[2] for s in points)
    return row


def matrix(output=OUTPUT, adaptive=False):
    cases = CASES + EXTRA if adaptive else CASES
    modes = MODES + ("adaptive",) if adaptive else MODES
    plot = {"cases": {case.name: case.title for case in cases}, "runs": {}}
    if adaptive:
        plot["changes"] = {c.name: [c.release_ms/1000, c.fade_ms/1000]
                           for c in cases if c.release_ms is not None}
    with (output / "summary.csv").open("w", newline="", encoding="utf-8") as file, \
            (output / "trace.csv").open("w", newline="", encoding="utf-8") as trace:
        summary_csv = trace_csv = None
        for case, path, omega, delay in product(cases, DELAY_PATHS, FREQUENCIES, DELAYS_MS):
            key = f"{case.name}/{path}/{omega:g}/{delay}"
            group = plot["runs"][key] = {}
            for mode in modes:
                policy = AdaptiveTrim() if mode == "adaptive" else Trim(mode)
                samples = rollout(case, policy, omega, delay, delay_path=path)
                keys = dict(case=case.name, delay_path=path, omega_rad_s=omega,
                            delay_ms=delay, mode=mode)
                values = metrics(samples)
                if adaptive:
                    events = policy.events if mode == "adaptive" else []
                    values.update(diagnostics(case, samples, values, events))
                values = {k: None if x is None else round(x, 6) for k, x in values.items()}
                row = {**keys, **values}
                if summary_csv is None:
                    summary_csv = csv.DictWriter(file, fieldnames=list(row))
                    summary_csv.writeheader()
                summary_csv.writerow(row)
                if omega == 4 and delay == 100:
                    if adaptive:
                        transitions = {t: state for t, state, _ in events}
                        state = "WAIT"
                    for s in samples:
                        if s.ms % TICK_MS:
                            continue
                        point = trace_row(keys, s)
                        if adaptive:
                            state = transitions.get(s.ms, state)
                            point["state"] = (state if mode == "adaptive" else
                                              "TRIM" if s.active else "OFF")
                        if trace_csv is None:
                            trace_csv = csv.DictWriter(trace, fieldnames=list(point))
                            trace_csv.writeheader()
                        trace_csv.writerow(point)
                group[mode] = chart_row(samples, values)
    return plot


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--adaptive", action="store_true", help="Compare four schemes in a separate report")
    adaptive = parser.parse_args().adaptive
    output = OUTPUT.with_name("xyz_adaptive") if adaptive else OUTPUT
    template = (HERE / "comparison.html.in").read_text(encoding="utf-8")
    output.mkdir(parents=True, exist_ok=True)
    plot = matrix(output, adaptive)
    data = json.dumps(plot, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
    if adaptive:
        data = json.dumps({"deflate": base64.b64encode(zlib.compress(data.encode(), 9)).decode()})
    html = template.replace("@@SIMULATION@@", data.replace("<", r"\u003c"))
    (output / "comparison.html").write_text(html, encoding="utf-8")
    print(f"{len(plot['runs'])} conditions x {len(MODES)+int(adaptive)} modes -> {output}")


if __name__ == "__main__":
    main()
