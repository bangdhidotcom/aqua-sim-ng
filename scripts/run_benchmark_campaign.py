#!/usr/bin/env python3
"""
UWSN-B-01 Micro-Benchmark Campaign Orchestrator
Menjalankan 9 kondisi x 5 protokol x 3 seeds = 135 runs
Output: CSV hasil agregasi + per-run JSON
"""

import subprocess
import csv
import json
import os
import sys
from datetime import datetime
from concurrent.futures import ProcessPoolExecutor, as_completed

# Konfigurasi
MICROBENCH_PATH = "/home/xsar/ns-3.42/build/src/aqua-sim-ng/ns3.42-uwsn-microbench"
OUTPUT_DIR = "/home/xsar/ns-3.42/build/src/aqua-sim-ng/bench_results"
PROTOCOLS = ["DBR", "VBF", "HHVBF", "VAPR", "DASF"]
DENSITIES = ["SPARSE", "MEDIUM", "DENSE"]
VOID_TYPES = ["NO_VOID", "SMALL_VOID", "LARGE_VOID"]
SEEDS = [1, 2, 3]
SIM_TIME = 100  # seconds
DATA_RATE = 10000
PACKET_SIZE = 100

os.makedirs(OUTPUT_DIR, exist_ok=True)


def run_single_benchmark(protocol, density, void_type, seed):
    """Jalankan satu run micro-benchmark, return hasil parse dari CSV stdout."""
    cmd = [
        MICROBENCH_PATH,
        f"--protocol={protocol}",
        f"--density={density}",
        f"--voidType={void_type}",
        f"--seed={seed}",
        f"--simTime={SIM_TIME}",
        f"--dataRate={DATA_RATE}",
        f"--packetSize={PACKET_SIZE}",
        f"--outputFile={OUTPUT_DIR}/{protocol}_{density}_{void_type}_seed{seed}.json",
    ]

    try:
        result = subprocess.run(
            cmd, capture_output=True, text=True, timeout=180
        )
        if result.returncode != 0:
            print(f"ERROR {protocol}/{density}/{void_type}/seed{seed}: {result.stderr[:200]}")
            return None

        # Parse CSV line dari stdout
        for line in result.stdout.splitlines():
            if line.startswith(protocol + ","):
                parts = line.split(",")
                return {
                    "protocol": parts[0],
                    "density": parts[1],
                    "voidType": parts[2],
                    "seed": int(parts[3]),
                    "simTime": float(parts[4]),
                    "numSources": int(parts[5]),
                    "numSinks": int(parts[6]),
                    "numRelays": int(parts[7]),
                    "pdr": float(parts[8]),
                    "avgDelayMs": float(parts[9]),
                    "avgEnergyJ": float(parts[10]),
                    "routingOverhead": float(parts[11]),
                    "avgHopCount": float(parts[12]),
                    "throughputBps": float(parts[13]),
                }

        print(f"WARNING: No CSV line found for {protocol}/{density}/{void_type}/seed{seed}")
        return None

    except subprocess.TimeoutExpired:
        print(f"TIMEOUT {protocol}/{density}/{void_type}/seed{seed}")
        return None
    except Exception as e:
        print(f"EXCEPTION {protocol}/{density}/{void_type}/seed{seed}: {e}")
        return None


def run_campaign(parallel=True):
    """Jalankan seluruh campaign dan return list hasil."""
    all_runs = []
    total_runs = len(PROTOCOLS) * len(DENSITIES) * len(VOID_TYPES) * len(SEEDS)
    run_count = 0

    print(f"Campaign: {total_runs} runs ({len(PROTOCOLS)} proto x {len(DENSITIES)} dens x {len(VOID_TYPES)} void x {len(SEEDS)} seeds)")
    print(f"Output dir: {OUTPUT_DIR}")
    print("-" * 60)

    jobs = []
    for protocol in PROTOCOLS:
        for density in DENSITIES:
            for void_type in VOID_TYPES:
                for seed in SEEDS:
                    jobs.append((protocol, density, void_type, seed))

    if parallel:
        with ProcessPoolExecutor(max_workers=4) as executor:
            futures = {
                executor.submit(run_single_benchmark, p, d, v, s): (p, d, v, s)
                for p, d, v, s in jobs
            }
            for future in as_completed(futures):
                run_count += 1
                p, d, v, s = futures[future]
                try:
                    result = future.result()
                    if result:
                        all_runs.append(result)
                        print(f"[{run_count}/{total_runs}] {p:6s} | {d:7s} | {v:11s} | seed={s} | PDR={result['pdr']:.4f}")
                    else:
                        print(f"[{run_count}/{total_runs}] {p:6s} | {d:7s} | {v:11s} | seed={s} | FAILED")
                except Exception as e:
                    print(f"[{run_count}/{total_runs}] {p:6s} | {d:7s} | {v:11s} | seed={s} | ERROR: {e}")
    else:
        for protocol, density, void_type, seed in jobs:
            run_count += 1
            result = run_single_benchmark(protocol, density, void_type, seed)
            if result:
                all_runs.append(result)
                print(f"[{run_count}/{total_runs}] {protocol:6s} | {density:7s} | {void_type:11s} | seed={seed} | PDR={result['pdr']:.4f}")
            else:
                print(f"[{run_count}/{total_runs}] {protocol:6s} | {density:7s} | {void_type:11s} | seed={seed} | FAILED")

    return all_runs


def save_results(all_runs):
    """Simpan hasil ke CSV dan ringkasan statistik."""
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = os.path.join(OUTPUT_DIR, f"uwsn_benchmark_{timestamp}.csv")
    summary_path = os.path.join(OUTPUT_DIR, f"uwsn_summary_{timestamp}.txt")

    # Simpan semua run ke CSV
    fieldnames = ["protocol", "density", "voidType", "seed", "simTime", "numSources",
                  "numSinks", "numRelays", "pdr", "avgDelayMs", "avgEnergyJ",
                  "routingOverhead", "avgHopCount", "throughputBps"]

    with open(csv_path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for run in all_runs:
            writer.writerow(run)

    # Ringkasan statistik per (protocol, density, voidType)
    print("\n" + "=" * 70)
    print("RINGKASAN STATISTIK (mean PDR per kondisi)")
    print("=" * 70)

    # Group by protocol, density, voidType
    groups = {}
    for run in all_runs:
        key = (run["protocol"], run["density"], run["voidType"])
        groups.setdefault(key, []).append(run["pdr"])

    # Print per protocol
    for protocol in PROTOCOLS:
        print(f"\n--- {protocol} ---")
        for density in DENSITIES:
            for void_type in VOID_TYPES:
                key = (protocol, density, void_type)
                if key in groups:
                    pdrs = groups[key]
                    mean_pdr = sum(pdrs) / len(pdrs)
                    min_pdr = min(pdrs)
                    max_pdr = max(pdrs)
                    print(f"  {density:7s} {void_type:11s}: mean={mean_pdr:.4f} min={min_pdr:.4f} max={max_pdr:.4f} n={len(pdrs)}")
                else:
                    print(f"  {density:7s} {void_type:11s}: NO DATA")

    # Ringkasan per kondisi (avg across all protocols)
    print("\n" + "=" * 70)
    print("RINGKASAN PER KONDISI (avg across all protocols)")
    print("=" * 70)
    for density in DENSITIES:
        for void_type in VOID_TYPES:
            all_pdrs = []
            for protocol in PROTOCOLS:
                key = (protocol, density, void_type)
                if key in groups:
                    all_pdrs.extend(groups[key])
            if all_pdrs:
                mean_pdr = sum(all_pdrs) / len(all_pdrs)
                print(f"  {density:7s} {void_type:11s}: mean={mean_pdr:.4f} n={len(all_pdrs)}")

    # Simpan summary ke file
    with open(summary_path, "w") as f:
        f.write("UWSN-B-01 Micro-Benchmark Campaign Summary\n")
        f.write(f"Generated: {datetime.now()}\n")
        f.write(f"Total runs: {len(all_runs)}\n")
        f.write(f"Protocols: {', '.join(PROTOCOLS)}\n")
        f.write(f"Densities: {', '.join(DENSITIES)}\n")
        f.write(f"Void types: {', '.join(VOID_TYPES)}\n")
        f.write(f"Seeds: {SEEDS}\n\n")
        f.write("PDR per kondisi:\n")
        for key in sorted(groups.keys()):
            pdrs = groups[key]
            mean_pdr = sum(pdrs) / len(pdrs)
            f.write(f"  {key[0]:6s} {key[1]:7s} {key[2]:11s}: mean={mean_pdr:.4f} n={len(pdrs)}\n")

    print(f"\nHasil disimpan ke: {csv_path}")
    print(f"Ringkasan disimpan ke: {summary_path}")

    return csv_path, summary_path


if __name__ == "__main__":
    parallel = "--parallel" in sys.argv
    runs = run_campaign(parallel=parallel)
    save_results(runs)
    print("\nCampaign selesai!")