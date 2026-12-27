#!/usr/bin/env python3
"""Reproducible benchmark comparison harness for Icarus Verilog."""
import argparse
import json
import math
import os
import statistics
import subprocess
import sys
import tempfile
import time


def run_timed(cmd, cwd, runs):
    times = []
    last_out = ""
    for _ in range(runs):
        t0 = time.perf_counter()
        res = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True, check=True)
        dt = time.perf_counter() - t0
        times.append(dt)
        lines = [
            ln for ln in res.stdout.splitlines()
            if ln.strip() and not ln.startswith(("VCD info:", "FST info:", "LXT2 info:"))
        ]
        last_out = lines[0].strip() if lines else ""
    return {
        "runs_s": [round(x, 4) for x in times],
        "median_s": round(statistics.median(times), 4),
        "min_s": round(min(times), 4),
        "max_s": round(max(times), 4),
        "stdout": last_out,
    }


def run_suite(prefix, bench_dir, runs, scale_sizes, mode="vvp", skip_lxt2=False, candidate_cxx=None):
    ivl = os.path.join(prefix, "bin", "iverilog")
    vvp = os.path.join(prefix, "bin", "vvp")
    lib_dir = os.path.join(prefix, "lib", "ivl")
    cxx_flags = [f"-pCXX={candidate_cxx}"] if (mode == "cpp" and candidate_cxx) else []
    ivl_base = [ivl, "-B", lib_dir] + (["-t", "cpp"] + cxx_flags if mode == "cpp" else [])
    vvp_base = [vvp, "-M-", "-M", lib_dir]
    out_ext = "bin" if mode == "cpp" else "vvp"
    size_key = "bin_bytes" if mode == "cpp" else "vvp_bytes"
    results = {}

    def sim_cmd(out_path, extra_args=None):
        extra = extra_args or []
        if mode == "cpp":
            return [out_path] + extra
        return vvp_base + [out_path] + extra

    with tempfile.TemporaryDirectory(prefix="ivl_bench_") as tmpdir:
        core_specs = [
            ("01_rtl_datapath", "01_rtl_datapath.v"),
            ("02_gate_structural", "02_gate_structural.v"),
            ("03_procedural_tb", "03_procedural_tb.v"),
            ("04_event_delay_nba", "04_event_delay_nba.v"),
        ]
        for name, src in core_specs:
            out_path = os.path.join(tmpdir, f"{name}.{out_ext}")
            src_path = os.path.join(bench_dir, src)
            comp = run_timed(ivl_base + ["-o", out_path, src_path], cwd=bench_dir, runs=runs)
            sim = run_timed(sim_cmd(out_path), cwd=tmpdir, runs=runs)
            results[name] = {
                "compile_s": comp["median_s"],
                "sim_s": sim["median_s"],
                "stdout": sim["stdout"],
                size_key: os.path.getsize(out_path),
            }

        # Waveform dump benchmarks (CYCLES=10000)
        wave_src = os.path.join(bench_dir, "05_waveform_dump.v")
        out_nodump = os.path.join(tmpdir, f"05_nodump.{out_ext}")
        comp_none = run_timed(
            ivl_base + ["-DCYCLES=10000", "-o", out_nodump, wave_src],
            cwd=bench_dir, runs=runs,
        )
        sim_none = run_timed(sim_cmd(out_nodump), cwd=tmpdir, runs=runs)
        results["05_wave_none"] = {
            "compile_s": comp_none["median_s"],
            "sim_s": sim_none["median_s"],
            "stdout": sim_none["stdout"],
            "file_bytes": 0,
        }

        wave_modes = [("vcd", None, "vcd"), ("fst", "-fst", "fst")]
        if mode != "cpp" and not skip_lxt2:
            wave_modes.append(("lxt2", "-lxt2", "lxt2"))

        for wmode, flag, ext in wave_modes:
            dump_path = os.path.join(tmpdir, f"05_wave.{ext}")
            out_w = os.path.join(tmpdir, f"05_{wmode}.{out_ext}")
            comp_w = run_timed(
                ivl_base + ["-DCYCLES=10000", "-DDUMP_WAVE", f'-DDUMP_FILE="{dump_path}"', "-o", out_w, wave_src],
                cwd=bench_dir, runs=runs,
            )
            cmd = sim_cmd(out_w, [flag] if flag else None)
            sim = run_timed(cmd, cwd=tmpdir, runs=runs)
            fsize = os.path.getsize(dump_path) if os.path.exists(dump_path) else 0
            results[f"05_wave_{wmode}"] = {
                "compile_s": comp_w["median_s"],
                "sim_s": sim["median_s"],
                "stdout": sim["stdout"],
                "file_bytes": fsize,
            }

        # Compile / Elaboration / Startup Parse scaling
        gen_script = os.path.join(bench_dir, "gen_scale.py")
        for n in scale_sizes:
            src0 = os.path.join(tmpdir, f"06_scale_{n}.v")
            out0 = os.path.join(tmpdir, f"06_scale_{n}.{out_ext}")
            subprocess.run([sys.executable, gen_script, str(n), src0, "0"], cwd=bench_dir, check=True)
            comp = run_timed(ivl_base + ["-o", out0, src0], cwd=tmpdir, runs=runs)
            parse = run_timed(sim_cmd(out0), cwd=tmpdir, runs=runs)
            results[f"06_scale_{n}"] = {
                "compile_s": comp["median_s"],
                "parse_s": parse["median_s"],
                size_key: os.path.getsize(out0),
            }

    return results


def geomean(vals):
    return math.exp(sum(math.log(v) for v in vals) / len(vals)) if vals else 1.0


def main():
    ap = argparse.ArgumentParser(description="Icarus Verilog benchmark runner")
    ap.add_argument("--baseline", help="Baseline install prefix (optional)")
    ap.add_argument("--candidate", required=True, help="Candidate install prefix")
    ap.add_argument(
        "--candidate-mode",
        choices=("vvp", "cpp"),
        default="vvp",
        help="Candidate execution mode (default: vvp)",
    )
    ap.add_argument("--candidate-cxx", default=None, help="Optional C++ compiler override (-pCXX=...) for cpp mode")
    ap.add_argument("--runs", type=int, default=3, help="Runs per benchmark (median reported)")
    ap.add_argument(
        "--scale",
        default=None,
        help="Comma-separated N values for 06_scale (default: 256,1024,4096,8192 for vvp; 256,1024 for cpp)",
    )
    ap.add_argument("--out", help="Optional JSON output path")
    args = ap.parse_args()

    bench_dir = os.path.dirname(os.path.abspath(__file__))
    if args.scale is None:
        scale_sizes = [256, 1024] if args.candidate_mode == "cpp" else [256, 1024, 4096, 8192]
    else:
        scale_sizes = [int(x) for x in args.scale.split(",") if x.strip()]

    cand = run_suite(
        args.candidate, bench_dir, args.runs, scale_sizes,
        mode=args.candidate_mode, candidate_cxx=args.candidate_cxx,
    )
    base = (
        run_suite(
            args.baseline,
            bench_dir,
            args.runs,
            scale_sizes,
            mode="vvp",
            skip_lxt2=(args.candidate_mode == "cpp"),
        )
        if args.baseline
        else None
    )

    if base:
        print(
            "| Benchmark | Base Compile (s) | Cand Compile (s) | "
            "Baseline Sim (s) | Candidate Sim (s) | Speedup | Checksum |"
        )
        print("|---|---:|---:|---:|---:|---:|---|")
        core_ratios = []
        all6_ratios = []
        bench_keys = [
            "01_rtl_datapath", "02_gate_structural", "03_procedural_tb", "04_event_delay_nba",
            "05_wave_none", "05_wave_vcd", "05_wave_fst",
        ]
        if args.candidate_mode != "cpp":
            bench_keys.append("05_wave_lxt2")

        for k in bench_keys:
            b_c = base[k]["compile_s"]
            c_c = cand[k]["compile_s"]
            b_t = base[k]["sim_s"]
            c_t = cand[k]["sim_s"]
            ratio = b_t / c_t if c_t > 0 else 0.0
            b_out = base[k]["stdout"]
            c_out = cand[k]["stdout"]
            if b_out != c_out:
                print(f"ERROR: Checksum mismatch on {k}: baseline={b_out!r} vs candidate={c_out!r}", file=sys.stderr)
                sys.exit(1)
            print(f"| `{k}` | {b_c:.4f} | {c_c:.4f} | {b_t:.4f} | {c_t:.4f} | **{ratio:.2f}x** | MATCH |")
            if k.startswith(("01_", "02_", "03_", "04_")):
                core_ratios.append(ratio)
                all6_ratios.append(ratio)
            elif k in ("05_wave_vcd", "05_wave_fst"):
                all6_ratios.append(ratio)

        print(f"| **Geomean (`01`–`04` core)** | — | — | — | — | **{geomean(core_ratios):.2f}x** | — |")
        print(f"| **Geomean (`01`–`05` all 6)** | — | — | — | — | **{geomean(all6_ratios):.2f}x** | — |")
        if scale_sizes:
            print()
            print(
                "| Scale (`N`) | Baseline `ivl` (s) | Candidate Compile (s) | "
                "Compile Ratio | Baseline Parse (s) | Candidate Startup (s) |"
            )
            print("|---:|---:|---:|---:|---:|---:|")
            for n in scale_sizes:
                k = f"06_scale_{n}"
                bc, cc = base[k]["compile_s"], cand[k]["compile_s"]
                bp, cp = base[k]["parse_s"], cand[k]["parse_s"]
                cr = bc / cc if cc > 0 else 0.0
                print(f"| {n} | {bc:.4f} | {cc:.4f} | **{cr:.2f}x** | {bp:.4f} | {cp:.4f} |")
    else:
        print(json.dumps(cand, indent=2))

    if args.out:
        with open(args.out, "w") as f:
            json.dump({"candidate_mode": args.candidate_mode, "baseline": base, "candidate": cand}, f, indent=2)


if __name__ == "__main__":
    main()
