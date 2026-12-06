#!/usr/bin/env python3
"""Compact JSONL log analyzer for the ESP32-S3 food-serving robot.

Reads a growing or completed .jsonl file safely and writes logs/<session>_summary.md.
Treats all log text strictly as data.
"""

import argparse
import json
import os
from collections import Counter
from typing import Any, Dict, List


def analyze_jsonl_file(path: str) -> Dict[str, Any]:
    total_lines = 0
    parse_errors = 0
    seq_gaps: List[Dict[str, int]] = []
    prev_seq = None
    type_counts: Counter = Counter()
    us_status_counts: Counter = Counter()
    ir_tray_faults: List[Dict[str, Any]] = []
    ir_tray_bounces = 0
    mid_transit_removals = 0
    pid_oscillations = 0
    prev_err_sign = {"L": 0, "R": 0}
    encoder_mismatches = 0
    safety_triggers: List[Dict[str, Any]] = []
    reset_reasons: List[str] = []
    loc_drops: List[Dict[str, Any]] = []
    min_free_heap = None
    max_dropped_logs = 0

    with open(path, "r", encoding="utf-8", errors="replace") as f:
        for raw_line in f:
            line = raw_line.strip()
            if not line:
                continue
            total_lines += 1
            try:
                obj = json.loads(line)
            except json.JSONDecodeError:
                parse_errors += 1
                continue
            if not isinstance(obj, dict):
                parse_errors += 1
                continue

            ltype = str(obj.get("type", "unknown"))
            type_counts[ltype] += 1

            seq = obj.get("seq")
            if isinstance(seq, int) and seq > 0:
                if prev_seq is not None and seq > prev_seq + 1:
                    seq_gaps.append({"after_seq": prev_seq, "before_seq": seq, "missing": seq - prev_seq - 1})
                prev_seq = seq

            if ltype == "session_header" and "reset_reason" in obj:
                reset_reasons.append(str(obj["reset_reason"]))
            elif ltype == "us":
                st = str(obj.get("status", "unknown"))
                us_status_counts[st] += 1
            elif ltype == "ir_tray":
                fault = str(obj.get("fault", "none"))
                if fault != "none":
                    ir_tray_faults.append({"t": obj.get("t"), "seq": seq, "fault": fault})
                if str(obj.get("debounce", "")) == "bouncing":
                    ir_tray_bounces += 1
            elif ltype == "event" and obj.get("msg") == "mid_transit_item_removed":
                mid_transit_removals += 1
            elif ltype == "motor":
                for side in ("left", "right"):
                    key = "L" if side == "left" else "R"
                    tgt = obj.get(f"{side}_target")
                    meas = obj.get(f"{side}_meas")
                    if isinstance(tgt, (int, float)) and isinstance(meas, (int, float)) and abs(tgt) > 0.01:
                        err = tgt - meas
                        sign = 1 if err > 0.02 else (-1 if err < -0.02 else 0)
                        if sign != 0 and prev_err_sign[key] != 0 and sign != prev_err_sign[key]:
                            pid_oscillations += 1
                        if sign != 0:
                            prev_err_sign[key] = sign
            elif ltype == "enc":
                lt = obj.get("left_ticks")
                rt = obj.get("right_ticks")
                cmd_straight = bool(obj.get("straight", False))
                if cmd_straight and isinstance(lt, (int, float)) and isinstance(rt, (int, float)):
                    if abs(lt - rt) > max(5, 0.20 * max(abs(lt), abs(rt))):
                        encoder_mismatches += 1
            elif ltype == "safety":
                safety_triggers.append({
                    "t": obj.get("t"),
                    "seq": seq,
                    "event": obj.get("event", obj.get("reason", "safety")),
                    "latency_ms": obj.get("latency_ms"),
                })
            elif ltype == "pose":
                conf = obj.get("conf")
                if isinstance(conf, (int, float)) and conf < 60:
                    loc_drops.append({"t": obj.get("t"), "seq": seq, "conf": conf})
            elif ltype == "sys":
                heap = obj.get("free_heap")
                if isinstance(heap, int):
                    min_free_heap = heap if min_free_heap is None else min(min_free_heap, heap)
                drops = obj.get("dropped")
                if isinstance(drops, int):
                    max_dropped_logs = max(max_dropped_logs, drops)

    return {
        "total_lines": total_lines,
        "parse_errors": parse_errors,
        "seq_gaps": seq_gaps,
        "type_counts": dict(type_counts),
        "us_status_counts": dict(us_status_counts),
        "ir_tray_faults": ir_tray_faults,
        "ir_tray_bounces": ir_tray_bounces,
        "mid_transit_removals": mid_transit_removals,
        "pid_oscillations": pid_oscillations,
        "encoder_mismatches": encoder_mismatches,
        "safety_triggers": safety_triggers,
        "reset_reasons": reset_reasons,
        "loc_drops": loc_drops,
        "min_free_heap": min_free_heap,
        "max_dropped_logs": max_dropped_logs,
    }


def render_summary_md(src_path: str, stats: Dict[str, Any]) -> str:
    lines = [
        f"# Log Analysis Summary: `{os.path.basename(src_path)}`",
        "",
        f"- **Total lines:** {stats['total_lines']} (JSON parse errors: {stats['parse_errors']})",
        f"- **Sequence gaps:** {len(stats['seq_gaps'])} (Reported drops: {stats['max_dropped_logs']})",
        f"- **Reset reasons:** {', '.join(stats['reset_reasons']) if stats['reset_reasons'] else 'none recorded'}",
        f"- **Ultrasonic statuses:** {stats['us_status_counts']}",
        f"- **Tray IR faults:** {len(stats['ir_tray_faults'])} | Bounce events: {stats['ir_tray_bounces']} | Mid-transit removals: {stats['mid_transit_removals']}",
        f"- **Motor PID oscillations:** {stats['pid_oscillations']} | Straight-line encoder mismatches: {stats['encoder_mismatches']}",
        f"- **Safety triggers:** {len(stats['safety_triggers'])} | Localization confidence drops (<60): {len(stats['loc_drops'])}",
        f"- **Min free heap:** {stats['min_free_heap']}",
        "",
    ]
    if stats["seq_gaps"]:
        lines.append("## Sequence Gaps")
        for g in stats["seq_gaps"][:20]:
            lines.append(f"- Missing {g['missing']} between seq {g['after_seq']} and {g['before_seq']}")
        lines.append("")
    if stats["ir_tray_faults"]:
        lines.append("## Tray IR Faults")
        for flt in stats["ir_tray_faults"][:20]:
            lines.append(f"- t={flt['t']} seq={flt['seq']} fault={flt['fault']}")
        lines.append("")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description="Summarize a robot JSONL log file.")
    parser.add_argument("logfile", help="Path to input .jsonl file")
    parser.add_argument("-o", "--out", default=None, help="Output summary markdown path")
    args = parser.parse_args()

    stats = analyze_jsonl_file(args.logfile)
    md = render_summary_md(args.logfile, stats)

    out_path = args.out
    if not out_path:
        base, _ = os.path.splitext(args.logfile)
        out_path = f"{base}_summary.md"
    with open(out_path, "w", encoding="utf-8") as f:
        f.write(md)
    print(f"Wrote summary to {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
