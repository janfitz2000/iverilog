#!/usr/bin/env python3
"""Differential equivalence fuzzer comparing baseline vs candidate Icarus Verilog.

Generates deterministic seeded IEEE 1364-2005 Verilog testbenches exercising:
- Stratified event regions (=, #0, <=, $strobe, $display)
- 4-state 0/1/X/Z arithmetic (+, -, *), bitwise, shifts, ? : X-select blend, ===/!==, casez/casex
- Multi-driver tri/wand/wor nets with strong/pull/weak strengths and bufif1
- Inertial #delay pulse rejection vs transport NBA <= #delay
- Procedural force/release and assign/deassign on nets and regs (full + part-selects)
- Narrow (1/8/32/64-bit) and wide (96/128/256-bit) vectors
- VCD ($dumpvars) canonical value-trace equivalence and FST (-fst) smoke verification
"""
import argparse
import os
import random
import subprocess
import sys
import tempfile


def rand_lit(rng, width):
    bits = []
    for _ in range(width):
        r = rng.random()
        if r < 0.42:
            bits.append("0")
        elif r < 0.84:
            bits.append("1")
        elif r < 0.92:
            bits.append("x")
        else:
            bits.append("z")
    return f"{width}'b{''.join(bits)}"


def gen_testbench(seed, dump_path):
    rng = random.Random(seed)
    w_nar = rng.choice([8, 16, 32, 64])
    w_wid = rng.choice([96, 128, 192, 256])
    d_in = rng.choice([2, 3, 4])
    d_nba = rng.choice([1, 2, 3])
    sel_a = rand_lit(rng, 4)
    sel_b = rand_lit(rng, 4)

    lines = [
        "`timescale 1ns/1ps",
        "module tb;",
        f"  reg [{w_nar-1}:0] a, b, r_nba, r_cassign;",
        f"  reg [{w_wid-1}:0] wa, wb, wr_nba;",
        "  reg [3:0] sel;",
        "  reg en1, en2, drv1, drv2;",
        "  wire [7:0] w_tri;",
        "  wand [7:0] w_and;",
        "  wor  [7:0] w_or;",
        f"  wire [{w_nar-1}:0] w_sum, w_mul, w_blend, w_del, w_xor;",
        f"  wire [{w_wid-1}:0] w_wide_sum, w_wide_xor, w_wide_del;",
        "  wire w_bufif, w_eq, w_ne;",
        "",
        f"  assign w_sum = a + b;",
        f"  assign w_mul = a * b;",
        f"  assign w_xor = a ^ b;",
        f"  assign w_blend = sel[0] ? a : b;",
        f"  assign #{d_in} w_del = (a ^ b) + (a & ~b);",
        f"  assign w_wide_sum = wa + wb;",
        f"  assign w_wide_xor = wa ^ wb;",
        f"  assign #{d_in} w_wide_del = wa ^ wb;",
        "  assign w_eq = (a === b);",
        "  assign w_ne = (a !== b);",
        "",
        "  bufif1 (strong0, pull1) u_bf1 (w_bufif, drv1, en1);",
        "  bufif1 (weak0, strong1) u_bf2 (w_bufif, drv2, en2);",
        "  assign (strong0, pull1) w_tri = en1 ? a[7:0] : 8'bz;",
        "  assign (weak0, strong1) w_tri = en2 ? b[7:0] : 8'bz;",
        "  assign w_and = a[7:0];",
        "  assign w_and = b[7:0];",
        "  assign w_or  = a[7:0];",
        "  assign w_or  = b[7:0];",
        "",
        "  reg [3:0] cz_out, cx_out;",
        "  always @(*) begin",
        "    casez (sel)",
        "      4'b1??0: cz_out = 4'h1;",
        "      4'b01?1: cz_out = 4'h2;",
        "      4'b??1?: cz_out = 4'h3;",
        "      default: cz_out = 4'hF;",
        "    endcase",
        "    casex (sel)",
        "      4'b1xx0: cx_out = 4'h4;",
        "      4'b0x1x: cx_out = 4'h5;",
        "      default: cx_out = 4'hE;",
        "    endcase",
        "  end",
        "",
        "  initial begin",
        f'    $dumpfile("{dump_path}");',
        "    $dumpvars(0, tb);",
        f"    a = {rand_lit(rng, w_nar)};",
        f"    b = {rand_lit(rng, w_nar)};",
        f"    wa = {rand_lit(rng, w_wid)};",
        f"    wb = {rand_lit(rng, w_wid)};",
        f"    r_nba = {rand_lit(rng, w_nar)};",
        f"    wr_nba = {rand_lit(rng, w_wid)};",
        f"    r_cassign = {rand_lit(rng, w_nar)};",
        f"    sel = {sel_a};",
        f"    en1 = {rand_lit(rng, 1)}; en2 = {rand_lit(rng, 1)};",
        f"    drv1 = {rand_lit(rng, 1)}; drv2 = {rand_lit(rng, 1)};",
        "    #1;",
    ]

    for step in range(12):
        # Stratified region + inertial pulse + NBA transport + force/assign tests
        lines.append(f"    a = {rand_lit(rng, w_nar)};")
        lines.append(f"    b = {rand_lit(rng, w_nar)};")
        lines.append(f"    wa = {rand_lit(rng, w_wid)};")
        lines.append(f"    wb = {rand_lit(rng, w_wid)};")
        lines.append(f"    sel = {rand_lit(rng, 4)};")
        lines.append(f"    en1 = {rand_lit(rng, 1)}; en2 = {rand_lit(rng, 1)};")
        lines.append(f"    drv1 = {rand_lit(rng, 1)}; drv2 = {rand_lit(rng, 1)};")
        # Short glitch pulse shorter than d_in to test inertial rejection
        lines.append("    #1;")
        lines.append(f"    a = {rand_lit(rng, w_nar)};")
        # Transport NBA with intra-assignment delay + #0 inactive delta
        lines.append(f"    r_nba <= #{d_nba} (a + b);")
        lines.append(f"    wr_nba <= #{d_nba} (wa ^ wb);")
        lines.append(f"    r_nba[3:0] <= {rand_lit(rng, 4)};")
        if step == 3:
            lines.append(f"    force w_sum = {rand_lit(rng, w_nar)};")
            lines.append(f"    force r_nba[3:0] = {rand_lit(rng, 4)};")
            lines.append("    assign r_cassign = w_xor;")
        elif step == 5:
            lines.append("    release w_sum;")
            lines.append("    release r_nba[3:0];")
            lines.append("    deassign r_cassign;")
        elif step == 7:
            lines.append(f"    force wa[31:0] = {rand_lit(rng, 32)};")
        elif step == 9:
            lines.append("    release wa[31:0];")
        lines.append("    #0;")
        lines.append(
            f'    $strobe("S{step} %t eq=%b ne=%b sum=%b mul=%b bl=%b del=%b '
            f'tri=%b and=%b or=%b bf=%b cz=%h cx=%h nba=%b ca=%b wsum=%b wdel=%b wnba=%b", '
            f"$time, w_eq, w_ne, w_sum, w_mul, w_blend, w_del, "
            f"w_tri, w_and, w_or, w_bufif, cz_out, cx_out, r_nba, r_cassign, w_wide_sum, w_wide_del, wr_nba);"
        )
        lines.append(f"    #{d_in + 2};")

    lines.extend([
        f"    sel = {sel_b};",
        "    #5;",
        "    $finish(0);",
        "  end",
        "endmodule",
    ])
    return "\n".join(lines) + "\n"


def canonicalize_vcd(path):
    """Extract canonical (timestamp, id, value) sequence ignoring $date/$version headers."""
    events = []
    in_body = False
    cur_time = "0"
    with open(path, "r") as f:
        for raw in f:
            line = raw.strip()
            if not line:
                continue
            if not in_body:
                if line == "$enddefinitions $end":
                    in_body = True
                continue
            if line.startswith("#"):
                cur_time = line[1:]
            elif line.startswith("$"):
                continue
            else:
                events.append((cur_time, line))
    return events


def filter_stdout(text):
    return "\n".join(
        line for line in text.splitlines()
        if not line.startswith(("VCD info:", "FST info:"))
    ) + "\n"


def run_one(prefix, src_path, vcd_path, fst_path, tmpdir):
    ivl = os.path.join(prefix, "bin", "iverilog")
    vvp = os.path.join(prefix, "bin", "vvp")
    lib_dir = os.path.join(prefix, "lib", "ivl")
    vvp_out = os.path.join(tmpdir, "sim.vvp")
    subprocess.run([ivl, "-B", lib_dir, "-o", vvp_out, src_path], check=True, capture_output=True, text=True)
    res_vcd = subprocess.run([vvp, "-M-", "-M", lib_dir, vvp_out], check=True, capture_output=True, text=True)
    vcd_events = canonicalize_vcd(vcd_path)
    out_vcd = filter_stdout(res_vcd.stdout)

    # Also verify FST dump mode runs cleanly and produces identical stdout
    src_fst = src_path + ".fst.v"
    with open(src_path, "r") as fin, open(src_fst, "w") as fout:
        fout.write(fin.read().replace(vcd_path, fst_path))
    vvp_fst = os.path.join(tmpdir, "sim_fst.vvp")
    subprocess.run([ivl, "-B", lib_dir, "-o", vvp_fst, src_fst], check=True, capture_output=True, text=True)
    res_fst = subprocess.run([vvp, "-M-", "-M", lib_dir, vvp_fst, "-fst"], check=True, capture_output=True, text=True)
    out_fst = filter_stdout(res_fst.stdout)
    if out_fst != out_vcd:
        raise RuntimeError(f"FST stdout differed from VCD stdout under {prefix}")
    if not os.path.exists(fst_path) or os.path.getsize(fst_path) == 0:
        raise RuntimeError(f"FST file missing or empty under {prefix}")

    return out_vcd, vcd_events


def main():
    ap = argparse.ArgumentParser(description="Differential equivalence fuzzer for Icarus Verilog")
    ap.add_argument("--baseline", required=True, help="Baseline install prefix")
    ap.add_argument("--candidate", required=True, help="Candidate install prefix")
    ap.add_argument("--seeds", type=int, default=200, help="Number of random seeds to test")
    ap.add_argument("--start-seed", type=int, default=1, help="First seed number")
    args = ap.parse_args()

    passed = 0
    for seed in range(args.start_seed, args.start_seed + args.seeds):
        with tempfile.TemporaryDirectory(prefix=f"ivl_fuzz_{seed}_") as tmpdir:
            base_dir = os.path.join(tmpdir, "base")
            cand_dir = os.path.join(tmpdir, "cand")
            os.makedirs(base_dir)
            os.makedirs(cand_dir)

            base_vcd = os.path.join(base_dir, "out.vcd")
            cand_vcd = os.path.join(cand_dir, "out.vcd")
            base_fst = os.path.join(base_dir, "out.fst")
            cand_fst = os.path.join(cand_dir, "out.fst")

            base_src = os.path.join(base_dir, "tb.v")
            cand_src = os.path.join(cand_dir, "tb.v")
            with open(base_src, "w") as f:
                f.write(gen_testbench(seed, base_vcd))
            with open(cand_src, "w") as f:
                f.write(gen_testbench(seed, cand_vcd))

            b_out, b_vcd = run_one(args.baseline, base_src, base_vcd, base_fst, base_dir)
            c_out, c_vcd = run_one(args.candidate, cand_src, cand_vcd, cand_fst, cand_dir)

            if b_out != c_out:
                print(f"[FAIL] seed={seed}: stdout mismatch!", file=sys.stderr)
                sys.exit(1)
            if b_vcd != c_vcd:
                print(f"[FAIL] seed={seed}: VCD trace mismatch (base={len(b_vcd)} vs cand={len(c_vcd)})!", file=sys.stderr)
                sys.exit(1)
            passed += 1

    print(f"[PASS] Differential equivalence fuzzer: {passed}/{args.seeds} seeds matched (stdout + canonical VCD + FST).")


if __name__ == "__main__":
    main()
