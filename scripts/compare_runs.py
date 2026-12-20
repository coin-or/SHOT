#!/usr/bin/env python3
"""Compares two runs of SHOT from their debug directories.

Reports the differences between the run records in summary.json and the first differing row of each CSV file that
both directories have, e.g., iterations.csv and cuts.csv, so that the first difference shown is one of solver behavior.
Times, and the parts of the run record that describe how SHOT was run, are left out unless asked for.

Exit status: 0 if the runs agree, 1 if they differ, 2 if a directory cannot be read.
"""

import argparse
import csv
import json
import math
import sys
from pathlib import Path

# The CSV files of the debug directory, in the order of the solution process
CSV_FILES = [
    "bounds_changes.csv",
    "iterations.csv",
    "cuts.csv",
    "primal_candidates.csv",
    "primalnlp_summary.csv",
    "bounds.csv",
]

# Columns that depend on the time; printed depends on the time since the last printed row
TIME_COLUMNS = {"time", "integral", "primalIntegral", "dualIntegral", "printed"}

# Keys of a run that depend on the time
TIME_KEYS = {
    "timers",
    "primal_dual_integral",
    "average_primal_dual_gap",
    "primal_integral",
    "average_primal_gap",
    "dual_integral",
    "average_dual_gap",
    "integral_is_reliable",
    "slowest",
    "hidden",
}

# Keys of a run that describe how SHOT was run rather than what it did
RECORD_KEYS = {"number", "started", "ended", "settings", "solvers", "messages", "debug", "file"}


def is_time_key(key):
    return key in TIME_KEYS or key == "time" or key.endswith("_time") or key.startswith("time_")


def read_run(directory, run_number):
    path = Path(directory)

    if path.is_file():
        path = path.parent

    with open(path / "summary.json", encoding="utf-8") as file:
        record = json.load(file)

    runs = record.get("runs", [])

    if not runs:
        raise ValueError(f"{path / 'summary.json'} has no runs")

    if run_number is None:
        return path, runs[-1]

    for run in runs:
        if run.get("number") == run_number:
            return path, run

    raise ValueError(f"{path / 'summary.json'} has no run {run_number}")


def flatten(value, prefix, include_times, include_record, result):
    if isinstance(value, dict):
        for key, item in value.items():
            if not include_times and is_time_key(key):
                continue

            if not include_record and not prefix and key in RECORD_KEYS:
                continue

            if not include_record and prefix == "problem" and key == "file":
                continue

            flatten(item, f"{prefix}.{key}" if prefix else key, include_times, include_record, result)
    elif isinstance(value, list):
        result[prefix + ".length"] = len(value)

        for index, item in enumerate(value):
            flatten(item, f"{prefix}[{index}]", include_times, include_record, result)
    else:
        result[prefix] = value


def is_equal(first, second, tolerance):
    if first == second:
        return True

    try:
        a = float(first)
        b = float(second)
    except (TypeError, ValueError):
        return False

    if math.isnan(a) and math.isnan(b):
        return True

    return (
        tolerance > 0 and math.isfinite(a) and math.isfinite(b) and abs(a - b) <= tolerance * max(1.0, abs(a), abs(b))
    )


def compare_runs(first_run, second_run, args):
    first = {}
    second = {}
    flatten(first_run, "", args.include_times, args.include_record, first)
    flatten(second_run, "", args.include_times, args.include_record, second)

    differences = []

    for key in list(first) + [key for key in second if key not in first]:
        a = first.get(key, "(missing)")
        b = second.get(key, "(missing)")

        if not is_equal(a, b, args.tolerance):
            differences.append((key, a, b))

    return differences


def read_rows(path, run_number, include_times):
    with open(path, newline="", encoding="utf-8") as file:
        reader = csv.reader(file)
        header = next(reader, None)

        if header is None:
            return [], []

        kept = [i for i, name in enumerate(header) if include_times or name not in TIME_COLUMNS]
        run_column = header.index("run") if "run" in header else None
        rows = []

        for line, row in enumerate(reader, start=2):
            if run_column is not None and run_number is not None and row[run_column] != str(run_number):
                continue

            rows.append((line, [row[i] if i < len(row) else "" for i in kept]))

        return [header[i] for i in kept], rows


def compare_csv(name, first_directory, second_directory, first_run, second_run, args):
    first_header, first_rows = read_rows(first_directory / name, first_run, args.include_times)
    second_header, second_rows = read_rows(second_directory / name, second_run, args.include_times)

    if first_header != second_header:
        return [f"{name}: the columns differ: {','.join(first_header)} vs {','.join(second_header)}"]

    # The run numbers may differ between the directories
    run_column = first_header.index("run") if "run" in first_header else None

    for (first_line, a), (second_line, b) in zip(first_rows, second_rows):
        columns = [
            column
            for i, column in enumerate(first_header)
            if i != run_column and not is_equal(a[i], b[i], args.tolerance)
        ]

        if columns:
            lines = [f"{name}: first difference in line {first_line} vs {second_line}, in {', '.join(columns)}:"]
            lines.append("  " + ",".join(first_header))
            lines.append("  " + ",".join(a))
            lines.append("  " + ",".join(b))
            return lines

    if len(first_rows) != len(second_rows):
        return [f"{name}: {len(first_rows)} vs {len(second_rows)} rows, which agree as far as both go"]

    return []


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("first", help="the first debug directory, or its summary.json")
    parser.add_argument("second", help="the second debug directory, or its summary.json")
    parser.add_argument("--run", type=int, help="the number of the run in both directories (default: the last)")
    parser.add_argument("--include-times", action="store_true", help="also compare the times")
    parser.add_argument(
        "--include-record", action="store_true", help="also compare the settings, solvers, messages and run times"
    )
    parser.add_argument(
        "--tolerance", type=float, default=0.0, help="the relative tolerance of numbers that are equal (default: 0)"
    )
    parser.add_argument("--all", action="store_true", help="list all differences of summary.json, not the first 30")
    args = parser.parse_args()

    try:
        first_directory, first_run = read_run(args.first, args.run)
        second_directory, second_run = read_run(args.second, args.run)
    except (OSError, ValueError) as error:
        print(f"Cannot read the runs: {error}", file=sys.stderr)
        return 2

    differs = False
    differences = compare_runs(first_run, second_run, args)

    if differences:
        differs = True
        print(f"summary.json: {len(differences)} differences")

        for key, a, b in differences if args.all else differences[:30]:
            print(f"  {key}: {json.dumps(a)} vs {json.dumps(b)}")

        if not args.all and len(differences) > 30:
            print(f"  ... {len(differences) - 30} more, see --all")

    for name in CSV_FILES:
        first_exists = (first_directory / name).is_file()
        second_exists = (second_directory / name).is_file()

        if not first_exists and not second_exists:
            continue

        if first_exists != second_exists:
            differs = True
            print(f"{name}: only in {first_directory if first_exists else second_directory}")
            continue

        lines = compare_csv(
            name, first_directory, second_directory, first_run.get("number"), second_run.get("number"), args
        )

        if lines:
            differs = True
            print("\n".join(lines))

    if not differs:
        print("The runs agree.")

    return 1 if differs else 0


if __name__ == "__main__":
    sys.exit(main())
