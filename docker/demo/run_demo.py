"""Repeat a part of the simulation experiment and compare it with the authors' stored results.

The reference file holds 184 rows of results/results_v3.csv from the authors' development
repository (https://github.com/TAU-CGL/uav-fdml, commit ceb170a, MIT licence). It is the file
that python/figures/sim_figures.py reads. The files of the experiment are identical in that
commit and in the release.

Three programs run the same settings, with the same (unseeded) random numbers:
  released  the released code, unchanged
  fixed     the released method with suggested_fixes.patch: the success flag is reset for each
            localization, so the containment of the true pose is measured properly
  filter    the released code with the five commented-out lines of localize() active
"""
import csv
import math
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
BIN = Path(os.environ.get("FDML_BIN", "/opt/uav-fdml/bin"))
GROUPS = ("lab363", "lab446", "perlin", "isprs")
VOLUME = "localizationVolumePercentageXYT"
PROGRAMS = {
    "released": "experiment_accuracy",
    "fixed": "experiment_accuracy_fixed",
    "filter": "experiment_accuracy_cleaning",
}
LIMIT = 300  # seconds for one setting (10 localizations)


def group_of(environment):
    return next((g for g in GROUPS if g in environment), "isprs")


def block_of(row):
    """Name of the part of the subset that a row belongs to, or None."""
    delta, epsilon = float(row["delta"]), float(row["epsilon"])
    group = group_of(row["environment"])
    lab = group.startswith("lab")
    if delta == 0.1 and epsilon == 0:
        return "A"
    if lab and delta == 0.1:
        return "B"
    if lab and epsilon <= 0.01:
        return "C"
    if group == "perlin" and delta == 0.1 and epsilon == 0.01:
        return "D"
    return None


def number(text):
    """The reference has two settings without values; they become NaN."""
    return float(text or "nan")


def run_setting(program, row):
    """Run the authors' program for one setting; None if it crashes or takes too long."""
    command = [str(BIN / PROGRAMS[program])]
    for name in ("environment", "k", "delta", "epsilon", "num_experiments"):
        command += ["--" + name, row[name]]
    begin = time.monotonic()
    try:
        done = subprocess.run(
            command, cwd=BIN, capture_output=True, text=True, check=True, timeout=LIMIT
        )
    except (subprocess.TimeoutExpired, subprocess.CalledProcessError) as error:
        print(f"no result: {error} {error.stderr}")
        return None
    result = {"wall": time.monotonic() - begin}
    for line in done.stdout.splitlines():
        name, found, value = line.partition(":")
        if found:
            result[name.strip()] = float(value)
    return result


def summarize(program, pairs, total):
    """Print the comparison and return the three checks, with the limits fixed beforehand."""
    contained = all(
        ours["numTimeouts"] == 10 or ours["conservativeSuccess"] == 1 for _, ours in pairs
    )
    same = [
        (ref, ours)
        for ref, ours in pairs
        if ours["numTimeouts"] == number(ref["numTimeouts"]) and ours["numTimeouts"] < 10
    ]
    exact = sum(ours["numVoxels"] == float(ref["numVoxels"]) for ref, ours in same)
    empty = sum(ours["numTimeouts"] for _, ours in pairs)
    # The 30 s limit of localize() cannot be reached in a setting that ends sooner.
    fast = sum(ours["numTimeouts"] for _, ours in pairs if ours["wall"] < 30)
    empty_ref = sum(float(ref["numTimeouts"] or 0) for ref, _ in pairs)
    results = sum(10 - ours["numTimeouts"] for _, ours in pairs)
    hits = sum(
        ours["conservativeSuccess"] * (10 - ours["numTimeouts"])
        for _, ours in pairs
        if ours["numTimeouts"] < 10
    )
    note = "" if program == "fixed" else " (as reported; the flag is not reset, so maybe too high)"
    print(f"[demo] --- {program}: {len(pairs)} of {total} settings gave a result")
    print(f"[demo] true pose contained in {hits:.0f} of {results:.0f} non-empty results{note}")
    print(
        f"[demo] empty results, counted as timeouts by the code: {empty:.0f} (authors "
        f"{empty_ref:.0f}) of {10 * len(pairs)}; {fast:.0f} of them well before the time limit"
    )
    print(f"[demo] comparable settings: {len(same)}/{total}; identical voxel count: {exact}")
    close = True
    for group in GROUPS:
        rows = [(r, o) for r, o in same if group_of(r["environment"]) == group]
        if not rows:
            continue
        ratio = math.exp(
            sum(math.log(o[VOLUME] / float(r[VOLUME])) for r, o in rows) / len(rows)
        )
        ours = sum(o["errorXYZ"] for _, o in rows) / len(rows)
        reference = sum(float(r["errorXYZ"]) for r, _ in rows) / len(rows)
        volume = 100 * sum(o[VOLUME] for _, o in rows) / len(rows)
        volume_ref = 100 * sum(float(r[VOLUME]) for r, _ in rows) / len(rows)
        print(
            f"[demo] {group:7s} n={len(rows):3d}  volume XYT {volume:.4f} % (authors "
            f"{volume_ref:.4f} %), mean ratio {ratio:.4f}  error XYZ {ours:.4f} m "
            f"(authors {reference:.4f} m)"
        )
        close = close and 0.8 <= ratio <= 1.25 and abs(ours / reference - 1) <= 0.2
    return {
        "ground_truth_contained": contained,
        "comparable": len(same) >= 0.9 * total,
        "close_to_authors": close and bool(same),
    }


def run_program(program, rows, out):
    """Run all settings with one program and return the pairs (reference, our result)."""
    pairs = []
    start = time.monotonic()
    with open(out / f"results_{program}.csv", "w", newline="", encoding="utf-8") as handle:
        writer = None
        for row in rows:
            result = run_setting(program, row)
            if result is None:
                continue
            pairs.append((row, result))
            setting = {n: row[n] for n in ("environment", "k", "delta", "epsilon")}
            if writer is None:
                writer = csv.DictWriter(handle, list(setting) + list(result))
                writer.writeheader()
            writer.writerow({**setting, **result})
            handle.flush()
            print(
                f"[{time.monotonic() - start:6.0f} s] {program:8s} "
                f"{Path(row['environment']).stem:8s} k={row['k']:>2s} delta={row['delta']} "
                f"eps={row['epsilon']:5s} voxels {result['numVoxels']:.1f} "
                f"(authors {number(row['numVoxels']):.1f}) "
                f"empty {result['numTimeouts']:.0f} ({number(row['numTimeouts']):.0f}) "
                f"time {result['time']:.0f} ms ({number(row['time']):.0f})",
                flush=True,
            )
    return pairs


def main():
    with open(HERE / "reference.tsv", newline="", encoding="utf-8") as handle:
        rows = [row for row in csv.DictReader(handle, delimiter="\t") if block_of(row)]
    if os.environ.get("SUBSET", "short") != "full":
        rows = [r for r in rows if block_of(r) == "A" and r["k"] in ("10", "20", "30")]
        print("[demo] short run; the limits were fixed for the 184 settings of SUBSET=full")
    out = Path(os.environ.get("DEMO_OUT") or tempfile.mkdtemp(prefix="fdml_"))
    programs = os.environ.get("PROGRAMS", ",".join(PROGRAMS)).split(",")
    pairs = {program: run_program(program, rows, out) for program in programs}
    checks = {p: summarize(p, pairs[p], len(rows)) for p in programs}

    limits = {
        "ground_truth_contained": "1. true pose in 100 % of the non-empty results",
        "comparable": "2. same number of empty results in at least 90 % of the settings",
        "close_to_authors": "3. volume ratio 0.8-1.25 and position error within 20 %, each group",
    }
    print("[demo] criteria, with the limits fixed before the first run:")
    for name, text in limits.items():
        verdicts = ", ".join(f"{p} {'PASS' if checks[p][name] else 'FAIL'}" for p in programs)
        print(f"[demo]   {text}: {verdicts}")

    # The parts that work: the true pose is always kept by the released method, and the stored
    # results come back with the five lines active. STRICT=1 asks for every criterion.
    working = []
    if "released" in programs:
        # The released program is known to crash in some settings with k = 4.
        done = {id(row) for row, _ in pairs["released"]}
        working.append(all(id(r) in done for r in rows if r["k"] != "4"))
    if "fixed" in programs:
        working.append(len(pairs["fixed"]) == len(rows))
        working.append(checks["fixed"]["ground_truth_contained"])
    if "filter" in programs:
        working += [checks["filter"]["comparable"], checks["filter"]["close_to_authors"]]
    if os.environ.get("STRICT") == "1":
        working += [value for p in programs for value in checks[p].values()]
    print(f"[demo] working parts: {'OK' if all(working) else 'NOT OK'}")
    return 0 if all(working) else 1


if __name__ == "__main__":
    sys.exit(main())
