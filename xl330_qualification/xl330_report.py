#!/usr/bin/env python3
"""Summarize XL330 bench-test text logs, one CSV row per device."""
import argparse
import csv
import re
import sys
from decimal import Decimal
from pathlib import Path

NUMBER = r"[+-]?\d+(?:\.\d+)?"
INSPECTION_FIELDS = {
    "Communication": "communication",
    "Model number": "model_number",
    "Firmware version": "firmware_version",
    "Operating mode": "operating_mode",
    "Torque enable": "inspection_torque_enable",
    "Present position": "inspection_position_raw",
    "Present velocity": "inspection_velocity_raw",
    "Present current": "inspection_current_mA",
    "Input voltage": "inspection_voltage_V",
    "Temperature": "inspection_temperature_C",
    "Hardware error": "inspection_hw_error",
}
FIELDS = [
    "device_id", *INSPECTION_FIELDS.values(),
    "movement_initial_deg", "movement_targets", "movement_reached",
    "movement_max_final_error_deg", "movement_status",
    "bench_idle_A", "bench_idle_voltage_V", "bench_max_observed_A",
    "bench_max_voltage_V", "power_initial_deg", "power_targets",
    "power_reached", "power_max_final_error_deg", "power_samples",
    "power_peak_abs_sampled_current_mA", "power_min_voltage_V",
    "power_max_voltage_V", "power_max_temperature_C", "power_hw_error_bits",
    "power_status", "overall_status", "notes",
]
HEADERS = ("inspection", "movement test", "power test")


def sections(text):
    parts = re.split(r"^\s*XL330 (inspection|movement test|power test)\s*$",
                     text, flags=re.MULTILINE | re.IGNORECASE)
    result = {}
    for name, body in zip(parts[1::2], parts[2::2]):
        name = name.lower()
        if name in result:
            raise ValueError(f"Duplicate section: {name}")
        result[name] = body
    return result


def value(text, label):
    match = re.search(rf"^{re.escape(label)}:\s*([^\r\n]+)", text, re.MULTILINE)
    return match.group(1).strip() if match else None


def target_blocks(text):
    parts = re.split(rf"^Target:\s*({NUMBER})(?:\s+degrees)?[ \t]*$",
                     text, flags=re.MULTILINE)
    return [(Decimal(target), body) for target, body in
            zip(parts[1::2], parts[2::2])]


def read_text(path):
    data = path.read_bytes()
    if data.startswith((b"\xff\xfe", b"\xfe\xff")):
        return data.decode("utf-16")
    return data.decode("utf-8-sig")


def parse_file(path):
    row = {"device_id": path.stem}
    notes = []
    failed = False
    incomplete = False
    parts = sections("\n".join(read_text(path).splitlines()))
    for name in HEADERS:
        if name not in parts:
            notes.append(f"Missing {name} section")
            incomplete = True

    inspection = parts.get("inspection", "")
    for label, field in INSPECTION_FIELDS.items():
        raw = value(inspection, label)
        if raw is None:
            incomplete = True
            notes.append(f"Missing {label}")
            continue
        if label == "Input voltage":
            row[field] = Decimal(raw) / 10  # XL330 register unit: 0.1 V
        elif label == "Communication":
            row[field] = raw
        else:
            row[field] = int(raw)

    for field, expected in (("communication", "OK"), ("model_number", 1200),
                            ("inspection_hw_error", 0)):
        if field in row and row[field] != expected:
            failed = True
            notes.append(f"Unexpected {field}: {row[field]}")

    power = parts.get("power test", "")
    for label, current_field, voltage_field in (
        ("Idle Current", "bench_idle_A", "bench_idle_voltage_V"),
        ("Max Current", "bench_max_observed_A", "bench_max_voltage_V"),
    ):
        match = re.search(
            rf"^{label}:\s*({NUMBER})\s*A?\s+at\s+({NUMBER})\s*V\s*$",
            power, re.MULTILINE | re.IGNORECASE)
        if match:
            row[current_field], row[voltage_field] = map(Decimal, match.groups())
        else:
            incomplete = True
            notes.append(f"Missing or invalid {label}")

    samples = []
    for prefix, section_name, success_marker in (
        ("movement", "movement test", "Movement test completed."),
        ("power", "power test", "POWER TEST PASSED."),
    ):
        body = parts.get(section_name, "")
        initial = value(body, "Initial position")
        if initial is not None:
            row[f"{prefix}_initial_deg"] = Decimal(initial)
        else:
            incomplete = True
            notes.append(f"Missing {prefix} initial position")
        blocks = target_blocks(body)
        reached = 0
        errors = []
        missing_samples = False
        for target, block in blocks:
            # Only use samples before the first target-reached marker.
            reached_marker = bool(re.search(r"^Target reached\.[ \t]*$", block, re.M))
            reached += int(reached_marker)
            block = block.split("Target reached.", 1)[0]
            if prefix == "movement":
                positions = [Decimal(p) for p in re.findall(
                    rf"^Actual:\s*({NUMBER})[ \t]*$", block, re.M)]
            else:
                positions = []
                for line in block.splitlines():
                    if not re.match(r"^\s*\d+\s*,", line):
                        continue
                    elapsed, pos, current, voltage, temp, hw = next(csv.reader([line]))
                    sample = (int(elapsed), Decimal(pos), int(current),
                              Decimal(voltage), int(temp), int(hw))
                    samples.append(sample)
                    positions.append(sample[1])
            if positions:
                errors.append(abs(target - positions[-1]))
            else:
                missing_samples = True
                notes.append(f"No {prefix} samples for target {target}")
        row[f"{prefix}_targets"] = len(blocks)
        row[f"{prefix}_reached"] = reached
        if errors:
            row[f"{prefix}_max_final_error_deg"] = max(errors)
        explicit_failure = bool(re.search(r"\b(?:FAILED|FAILURE|TIMEOUT|TIMED OUT)\b", body, re.I))
        if explicit_failure:
            status = "FAIL"
            failed = True
        elif (len(blocks) == 3 and reached == 3 and not missing_samples
              and success_marker in body and "Torque disabled." in body):
            status = "PASS"
        else:
            status = "INCOMPLETE"
            incomplete = True
        row[f"{prefix}_status"] = status
        if status != "PASS":
            notes.append(f"{prefix} test: {status}")

    row["power_samples"] = len(samples)
    if samples:
        row["power_peak_abs_sampled_current_mA"] = max(abs(s[2]) for s in samples)
        row["power_min_voltage_V"] = min(s[3] for s in samples)
        row["power_max_voltage_V"] = max(s[3] for s in samples)
        row["power_max_temperature_C"] = max(s[4] for s in samples)
        hw_bits = 0
        for s in samples:
            hw_bits |= s[5]
        row["power_hw_error_bits"] = hw_bits
        if hw_bits:
            failed = True
            notes.append(f"Power hardware error bits: {hw_bits}")
    else:
        incomplete = True

    row["overall_status"] = "FAIL" if failed else "INCOMPLETE" if incomplete else "PASS"
    row["notes"] = "; ".join(notes)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="Directory containing device .txt files")
    parser.add_argument("-o", "--output", type=Path, default=Path("xl330_report.csv"))
    args = parser.parse_args()
    if not args.directory.is_dir():
        parser.error(f"Not a directory: {args.directory}")
    paths = sorted(p for p in args.directory.iterdir()
                   if p.is_file() and p.suffix.lower() == ".txt")
    if not paths:
        parser.error("No .txt files found")
    rows = []
    for path in paths:
        try:
            row = parse_file(path)
        except (OSError, ValueError, ArithmeticError, csv.Error) as exc:
            row = {"device_id": path.stem, "overall_status": "PARSE_ERROR",
                   "notes": str(exc)}
            print(f"{path.name}: {exc}", file=sys.stderr)
        rows.append(row)
        print(f"{path.name}: {row['overall_status']}")
    with args.output.open("w", newline="", encoding="utf-8-sig") as output:
        writer = csv.DictWriter(output, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    print(f"Wrote {len(rows)} device(s) to {args.output}")


if __name__ == "__main__":
    main()
