#!/usr/bin/env python3
"""Differential equivalence fuzzer comparing baseline vs candidate Icarus Verilog.

Generates deterministic seeded IEEE 1364-2005 Verilog testbenches exercising:
- Stratified event regions (=, #0, <=, $strobe, $display)
- 4-state 0/1/X/Z arithmetic (+, -, *), bitwise, shifts, ? : X-select blend, ===/!==, casez/casex
- Multi-driver tri/wand/wor nets with strong/pull/weak strengths and bufif1
- Inertial #delay pulse rejection vs transport NBA <= #delay
- Procedural force/release and assign/deassign on nets and regs (full + part-selects)
- Narrow (1/8/32/64-bit) and wide (96/128/192/256-bit) vectors
- $random (seeded/unseeded), $urandom, always @(q_unassigned) non-firing at t=0
- Part-select continuous assign with mixed drive strengths and #(rise, fall, decay)
- %t with $realtime and $timeformat(-9, 2, " ns", 12)
- Early $finish(0) followed by $display("SHOULD_NOT_RUN") and recursive function automatic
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
    n_fact = rng.randint(1, 10)
    rseed_init = (seed * 1103515245 + 12345) & 0x7FFFFFFF

    lines = [
        "`timescale 1ns/1ps",
        "module tb;",
        f"  reg [{w_nar-1}:0] a, b, r_nba, r_cassign;",
        f"  reg [{w_wid-1}:0] wa, wb, wr_nba;",
        "  reg [3:0] sel;",
        "  reg [3:0] q_unassigned;",
        "  reg en1, en2, drv1, drv2;",
        "  wire [7:0] w_tri;",
        "  wand [7:0] w_and;",
        "  wor  [7:0] w_or;",
        "  wire [7:0] w_ps_str;",
        "  wire [7:0] w_rfd;",
        f"  wire [{w_nar-1}:0] w_sum, w_mul, w_blend, w_del, w_xor;",
        f"  wire [{w_wid-1}:0] w_wide_sum, w_wide_xor, w_wide_del;",
        "  wire w_bufif, w_eq, w_ne;",
        "  integer rseed, rnd_s1, rnd_s2, rnd_u;",
        "  reg [31:0] urnd_s, urnd_u, fact_res;",
        "",
        "  function automatic [31:0] fact;",
        "    input [3:0] n;",
        "    begin",
        "      if (n <= 4'd1)",
        "        fact = 32'd1;",
        "      else",
        "        fact = n * fact(n - 4'd1);",
        "    end",
        "  endfunction",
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
        "  assign (strong0, strong1) w_ps_str = en1 ? a[7:0] : 8'bz;",
        "  assign (weak0, weak1) w_ps_str[3:0] = en2 ? b[3:0] : 4'bz;",
        "  assign #(2, 3, 1) w_rfd = en1 ? a[7:0] : (en2 ? b[7:0] : 8'bz);",
        "  assign w_and = a[7:0];",
        "  assign w_and = b[7:0];",
        "  assign w_or  = a[7:0];",
        "  assign w_or  = b[7:0];",
        "",
        "  // Verify unassigned reg event control does NOT spuriously fire at time 0",
        "  always @(q_unassigned) begin",
        '    $display("ERR_UNASSIGNED_FIRED");',
        "  end",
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
        '    $timeformat(-9, 2, " ns", 12);',
        f'    $dumpfile("{dump_path}");',
        "    $dumpvars(0, tb);",
        f"    rseed = 32'd{rseed_init};",
        "    rnd_s1 = $random(rseed);",
        "    rnd_s2 = $random(rseed);",
        "    rnd_u  = $random;",
        "    urnd_s = $urandom(rseed);",
        "    urnd_u = $urandom;",
        f"    fact_res = fact(4'd{n_fact});",
        '    $display("INIT rnd=%0d,%0d,%0d urnd=%0d,%0d fact(%0d)=%0d", rnd_s1, rnd_s2, rnd_u, urnd_s, urnd_u, '
        f"4'd{n_fact}, fact_res);",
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
        "    #1.25;",
        '    $display("RT %t", $realtime);',
        "    #0.75;",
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
            f'tri=%b ps=%b rfd=%b and=%b or=%b bf=%b cz=%h cx=%h nba=%b ca=%b wsum=%b wdel=%b wnba=%b", '
            f"$realtime, w_eq, w_ne, w_sum, w_mul, w_blend, w_del, "
            f"w_tri, w_ps_str, w_rfd, w_and, w_or, w_bufif, cz_out, cx_out, r_nba, r_cassign, w_wide_sum, w_wide_del, wr_nba);"
        )
        lines.append(f"    #{d_in + 2};")

    lines.extend([
        f"    sel = {sel_b};",
        "    #5;",
        "    $finish(0);",
        '    $display("SHOULD_NOT_RUN");',
        "  end",
        "endmodule",
    ])
    return "\n".join(lines) + "\n"


def _strip_vcd_range(ref_tokens):
    """Normalize VCD $var reference tokens (e.g. ['a', '[7:0]'] or ['a[7:0]']) to base signal name."""
    if not ref_tokens:
        return ""
    if (
        len(ref_tokens) >= 2
        and ref_tokens[-1].startswith("[")
        and ref_tokens[-1].endswith("]")
        and ":" in ref_tokens[-1]
    ):
        name = "".join(ref_tokens[:-1])
    else:
        name = "".join(ref_tokens)
    if name.endswith("]"):
        lbr = name.rfind("[")
        if lbr != -1 and ":" in name[lbr:]:
            name = name[:lbr]
    return name


def _normalize_vcd_bits(bits, width):
    """Normalize a VCD scalar/vector bitstring to lowercase `width` bits per IEEE 1364 left-extension."""
    s = bits.lower()
    if len(s) == width:
        return s
    if len(s) > width:
        return s[-width:]
    pad = s[0] if s and s[0] in ("x", "z") else "0"
    return (pad * (width - len(s))) + s


def canonicalize_vcd(path):
    """Parse VCD header ($scope/$var/$upscope) and return canonical
    [(timestamp, ((hier_name, normalized_val), ...)), ...] independent of
    VCD short-ID assignment or within-timestamp emission order.
    """
    scope_stack = []
    # short_id -> list of (hier_name, width) to handle aliased VCD IDs
    id_map = {}
    header_tokens = []
    in_body = False
    in_comment = False

    events = []
    cur_time = 0
    cur_changes = {}
    last_val = {}

    def flush_time():
        if not cur_changes:
            return
        emitted = []
        for hname, val in cur_changes.items():
            if last_val.get(hname) != val:
                last_val[hname] = val
                emitted.append((hname, val))
        cur_changes.clear()
        if emitted:
            emitted.sort()
            events.append((cur_time, tuple(emitted)))

    with open(path, "r") as f:
        for raw in f:
            line = raw.strip()
            if not line:
                continue
            if not in_body:
                for tok in line.split():
                    if tok == "$end":
                        if header_tokens:
                            cmd = header_tokens[0]
                            if cmd == "$scope" and len(header_tokens) >= 3:
                                scope_stack.append(header_tokens[2])
                            elif cmd == "$upscope":
                                if scope_stack:
                                    scope_stack.pop()
                            elif cmd == "$var" and len(header_tokens) >= 5:
                                width = int(header_tokens[2])
                                short_id = header_tokens[3]
                                ref = _strip_vcd_range(header_tokens[4:])
                                hier_name = ".".join(scope_stack + [ref]) if scope_stack else ref
                                id_map.setdefault(short_id, []).append((hier_name, width))
                            elif cmd == "$enddefinitions":
                                in_body = True
                            header_tokens = []
                    else:
                        header_tokens.append(tok)
                continue

            if in_comment:
                if "$end" in line.split():
                    in_comment = False
                continue

            if line.startswith("#"):
                new_time = int(line[1:])
                if new_time != cur_time:
                    flush_time()
                    cur_time = new_time
                continue

            if line.startswith("$"):
                if line.startswith("$comment") and "$end" not in line.split():
                    in_comment = True
                continue

            c0 = line[0]
            if c0 in ("b", "B"):
                parts = line.split()
                if len(parts) >= 2:
                    bits = parts[0][1:]
                    short_id = parts[1]
                    for hier_name, width in id_map.get(short_id, ()):
                        cur_changes[hier_name] = _normalize_vcd_bits(bits, width)
            elif c0 in ("r", "R"):
                parts = line.split()
                if len(parts) >= 2:
                    rval = parts[0][1:]
                    short_id = parts[1]
                    try:
                        norm = f"r{float(rval):.16g}"
                    except ValueError:
                        norm = "r" + rval.lower()
                    for hier_name, _width in id_map.get(short_id, ()):
                        cur_changes[hier_name] = norm
            elif c0 in ("0", "1", "x", "X", "z", "Z"):
                bit = c0.lower()
                short_id = line[1:].strip()
                for hier_name, width in id_map.get(short_id, ()):
                    cur_changes[hier_name] = _normalize_vcd_bits(bit, width)

    flush_time()
    return events


def filter_stdout(text):
    return "\n".join(
        line for line in text.splitlines()
        if not line.startswith(("VCD info:", "FST info:"))
    ) + "\n"


def run_one(prefix, src_path, vcd_path, fst_path, tmpdir, mode="vvp", candidate_cxx=None):
    ivl = os.path.join(prefix, "bin", "iverilog")
    vvp = os.path.join(prefix, "bin", "vvp")
    lib_dir = os.path.join(prefix, "lib", "ivl")
    cxx_flags = [f"-pCXX={candidate_cxx}"] if (mode == "cpp" and candidate_cxx) else []

    if mode == "cpp":
        bin_out = os.path.join(tmpdir, "sim_cpp")
        subprocess.run(
            [ivl, "-B", lib_dir, "-t", "cpp"] + cxx_flags + ["-o", bin_out, src_path],
            check=True, capture_output=True, text=True,
        )
        res_vcd = subprocess.run([bin_out], check=True, capture_output=True, text=True)
    else:
        vvp_out = os.path.join(tmpdir, "sim.vvp")
        subprocess.run(
            [ivl, "-B", lib_dir, "-o", vvp_out, src_path],
            check=True, capture_output=True, text=True,
        )
        res_vcd = subprocess.run(
            [vvp, "-M-", "-M", lib_dir, vvp_out],
            check=True, capture_output=True, text=True,
        )

    vcd_events = canonicalize_vcd(vcd_path)
    out_vcd = filter_stdout(res_vcd.stdout)

    # Also verify FST dump mode runs cleanly and produces identical stdout
    src_fst = src_path + ".fst.v"
    with open(src_path, "r") as fin, open(src_fst, "w") as fout:
        fout.write(fin.read().replace(vcd_path, fst_path))

    if mode == "cpp":
        bin_fst = os.path.join(tmpdir, "sim_fst_cpp")
        subprocess.run(
            [ivl, "-B", lib_dir, "-t", "cpp"] + cxx_flags + ["-o", bin_fst, src_fst],
            check=True, capture_output=True, text=True,
        )
        res_fst = subprocess.run([bin_fst, "-fst"], check=True, capture_output=True, text=True)
    else:
        vvp_fst = os.path.join(tmpdir, "sim_fst.vvp")
        subprocess.run(
            [ivl, "-B", lib_dir, "-o", vvp_fst, src_fst],
            check=True, capture_output=True, text=True,
        )
        res_fst = subprocess.run(
            [vvp, "-M-", "-M", lib_dir, vvp_fst, "-fst"],
            check=True, capture_output=True, text=True,
        )

    out_fst = filter_stdout(res_fst.stdout)
    if out_fst != out_vcd:
        raise RuntimeError(f"FST stdout differed from VCD stdout under {prefix} (mode={mode})")
    if not os.path.exists(fst_path) or os.path.getsize(fst_path) == 0:
        raise RuntimeError(f"FST file missing or empty under {prefix} (mode={mode})")

    return out_vcd, vcd_events


def main():
    ap = argparse.ArgumentParser(description="Differential equivalence fuzzer for Icarus Verilog")
    ap.add_argument("--baseline", required=True, help="Baseline install prefix")
    ap.add_argument("--candidate", required=True, help="Candidate install prefix")
    ap.add_argument(
        "--candidate-mode",
        choices=("vvp", "cpp"),
        default="vvp",
        help="Candidate execution mode (default: vvp)",
    )
    ap.add_argument("--candidate-cxx", default=None, help="Optional C++ compiler override (-pCXX=...) for cpp mode")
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

            b_out, b_vcd = run_one(args.baseline, base_src, base_vcd, base_fst, base_dir, mode="vvp")
            c_out, c_vcd = run_one(
                args.candidate, cand_src, cand_vcd, cand_fst, cand_dir,
                mode=args.candidate_mode, candidate_cxx=args.candidate_cxx,
            )

            if b_out != c_out:
                print(f"[FAIL] seed={seed}: stdout mismatch!", file=sys.stderr)
                sys.exit(1)
            if b_vcd != c_vcd:
                print(
                    f"[FAIL] seed={seed}: VCD trace mismatch (base={len(b_vcd)} vs cand={len(c_vcd)})!",
                    file=sys.stderr,
                )
                for idx, (be, ce) in enumerate(zip(b_vcd, c_vcd)):
                    if be != ce:
                        print(f"  first diff at idx={idx}: base={be} vs cand={ce}", file=sys.stderr)
                        break
                sys.exit(1)
            passed += 1

    print(
        f"[PASS] Differential equivalence fuzzer (candidate-mode={args.candidate_mode}): "
        f"{passed}/{args.seeds} seeds matched (stdout + canonical VCD + FST)."
    )


if __name__ == "__main__":
    main()
