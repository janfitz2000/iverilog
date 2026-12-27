#!/usr/bin/env python3
"""Differential equivalence fuzzer comparing baseline vs candidate Icarus Verilog.

Two generators, selected with --mode (default: both), each deterministic per seed:

"random" builds structurally random designs: random declarations (1..200 bits,
signed or unsigned), nested expressions, continuous assigns, always @* blocks
and clocked non-blocking assignments. It compares stdout only.

"template" is one fixed testbench in which only literals and a few widths vary.
It compares stdout, the VCD value trace and, if fst2vcd / lxt2vcd are on PATH,
the FST and LXT2 value traces, and exercises:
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
- VCD ($dumpvars) canonical value-trace, FST (-fst) and LXT2 (-lxt2) equivalence

The reproducer directory of a failing seed is kept and its path is printed.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import os
import random
import shutil
import subprocess
import sys
import tempfile

COMPILE_TIMEOUT = 600
SIM_TIMEOUT = 120

RANDOM_WIDTHS = (1, 3, 8, 16, 31, 32, 33, 63, 64, 65, 100, 128, 130, 200)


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


class _RandomDesign:
    """Structurally random, race-free design.

    Constructs that trip known upstream (baseline) bugs are never generated; each
    restriction is commented where it is applied. Because no $monitor, force,
    release or gate primitive is emitted at all, the upstream "duplicate $monitor
    lines around force/release" and "buf of z gives z" bugs cannot be reached.
    """

    def __init__(self, seed):
        self.rng = random.Random(seed)
        self.vars = [
            (f"v{i}", self.rng.choice(RANDOM_WIDTHS), self.rng.random() < 0.4)
            for i in range(8)
        ]

    def lit(self, width=None):
        r = self.rng
        width = width or r.choice(RANDOM_WIDTHS)
        digits = "01xz" if r.random() < 0.12 else "01"
        sign = "s" if r.random() < 0.3 else ""
        return f"{width}'{sign}b" + "".join(r.choice(digits) for _ in range(width))

    def const(self):
        """A constant operand: a binary literal or a signed 32-bit decimal.

        Always sized, because unsized constants are illegal in concatenations.
        """
        r = self.rng
        if r.random() < 0.5:
            width = r.choice(RANDOM_WIDTHS)
            return self.lit(width), width
        return f"32'sd{r.choice([0, 2, 3, 7, 100, 12345, r.randrange(1 << 31)])}", 32

    def leaf(self):
        r = self.rng
        name, width, _signed = r.choice(self.vars)
        k = r.random()
        if k < 0.6 or (k >= 0.8 and width == 1):
            return name, width
        if k < 0.8:
            return self.const()
        # Upstream truncates a part-select index to 32 bits, so select bases are
        # only ever small in-range constants, never expressions.
        if k < 0.9:
            return f"{name}[{r.randrange(width)}]", 1
        part = r.randint(1, width)
        return f"{name}[{r.randint(0, width - part)} +: {part}]", part

    def shift_amount(self):
        # Upstream mishandles a shift by a huge wide value, so the amount is
        # always narrow: a small constant, at most 8 selected bits, or 1 bit.
        r = self.rng
        name, width, _signed = r.choice(self.vars)
        k = r.random()
        if k < 0.4:
            return str(r.randint(0, 70))
        if k < 0.8 and width > 1:
            part = r.randint(1, min(8, width))
            return f"{name}[{r.randint(0, width - part)} +: {part}]"
        return f"(!{name})"

    def expr(self, depth):
        """Return (text, approximate self-determined width)."""
        r = self.rng
        if depth == 0 or r.random() < 0.1:
            return self.leaf()
        k = r.randrange(18)
        if k < 4:
            op = r.choice(["+", "-", "*", "&", "|", "^", "~^"])
            a, wa = self.expr(depth - 1)
            b, wb = self.expr(depth - 1)
            return f"({a} {op} {b})", max(wa, wb)
        if k < 7:
            op = r.choice(["/", "%"])
            a, wa = self.const() if r.random() < 0.5 else self.expr(depth - 1)
            b, wb = self.expr(depth - 1)
            # Upstream returns 0 for (wide all-ones / 1). Clearing bit 0 keeps the
            # divisor from ever being 1 (it can still be 0, x or negative) and
            # does not change the signedness of the expression.
            return f"({a} {op} (({b}) & ~2'sd1))", max(wa, wb, 2)
        if k < 9:
            a, wa = self.expr(depth - 1)
            return f"({a} {r.choice(['<<', '>>', '<<<', '>>>'])} {self.shift_amount()})", wa
        if k < 11:
            op = r.choice(["==", "!=", "===", "!==", "<", "<=", ">", ">=", "&&", "||"])
            return f"({self.expr(depth - 1)[0]} {op} {self.expr(depth - 1)[0]})", 1
        if k < 13:
            c = self.expr(depth - 1)[0]
            a, wa = self.expr(depth - 1)
            b, wb = self.expr(depth - 1)
            return f"({c} ? {a} : {b})", max(wa, wb)
        if k == 13:
            op = r.choice(["~", "-", "+"])
            a, wa = self.expr(depth - 1)
            return f"({op}({a}))", wa
        if k == 14:
            op = r.choice(["!", "&", "|", "^", "~&", "~|", "~^"])
            return f"({op}({self.expr(depth - 1)[0]}))", 1
        if k < 17:
            parts = [self.expr(depth - 1) for _ in range(2)]
            count = r.randint(1, 3) if k == 16 else 1
            width = count * sum(w for _t, w in parts)
            if width > 600:
                return parts[0]
            text = "{" + ", ".join(t for t, _w in parts) + "}"
            return (f"{{{count}{text}}}" if k == 16 else text), width
        a, wa = self.expr(depth - 1)
        return f"{r.choice(['$signed', '$unsigned'])}({a})", wa

    def decl(self):
        signed = "signed " if self.rng.random() < 0.4 else ""
        return f"{signed}[{self.rng.choice(RANDOM_WIDTHS) - 1}:0]"

    def generate(self, items=8, steps=10):
        r = self.rng
        out = ["module tb;"]
        for name, width, signed in self.vars:
            out.append(f"  reg {'signed ' if signed else ''}[{width - 1}:0] {name};")
        out.append("  reg clk;")
        for i in range(items):
            out.append(f"  wire {self.decl()} c{i};")
            out.append(f"  assign c{i} = {self.expr(3)[0]};")
            out.append(f"  reg {self.decl()} p{i};")
            out.append(f"  always @* p{i} = {r.choice(self.vars)[0]} ^ {self.expr(3)[0]};")
            out.append(f"  reg {self.decl()} q{i};")
        for i in range(items):
            # NBAs on one edge all read pre-edge values, so reading q is race-free.
            rhs = self.expr(2)[0]
            other = f"{r.choice('cpq')}{r.randrange(items)}"
            out.append(f"  always @(posedge clk) q{i} <= {rhs} + {other};")
        # The initial #1 lets every always block reach its event control first.
        out.append("  initial begin")
        out.append("    clk = 0;")
        out.append("    #1;")
        for step in range(steps):
            for name, width, _signed in self.vars:
                k = r.random()
                if k < 0.6:
                    value = self.lit(width)
                elif k < 0.85:
                    value = str(r.randrange(1000))
                else:
                    value = r.choice(["0", "1", "-1", "-7"])
                out.append(f"    {name} = {value};")
            if step % 3 == 0:
                name, width, _signed = r.choice(self.vars)
                base = r.choice([0, 1, 2])
                if width > 1:
                    # May run past the MSB; those bits are dropped.
                    out.append(f"    {name}[{base} +: {r.randint(1, width)}] = {self.expr(2)[0]};")
            out.append("    #1 clk = 1;")
            out.append("    #1 clk = 0;")
            out.append("    #1;")
            for i in range(items):
                out.append(f'    $display("{step}.{i} %b %b %b %0d", c{i}, p{i}, q{i}, c{i});')
            out.append(f'    $display("{step} %b", {self.expr(4)[0]});')
        out.append("  end")
        out.append("endmodule")
        return "\n".join(out) + "\n"


def gen_random(seed):
    return _RandomDesign(seed).generate()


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
        if not line.startswith(("VCD info:", "FST info:", "LXT2 info:"))
    ) + "\n"


def _run(cmd, cwd, timeout):
    """Run one step; raise with its stderr if it fails or times out."""
    res = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True,
                         errors="replace", timeout=timeout)
    if res.returncode != 0:
        raise RuntimeError(
            f"rc={res.returncode}: {' '.join(cmd)}\n{(res.stderr or res.stdout)[-1500:]}"
        )
    return res


def run_sim(prefix, src_path, outdir, name, mode="vvp", candidate_cxx=None, sim_args=()):
    """Compile src_path under prefix, run it and return the filtered stdout."""
    ivl = os.path.join(prefix, "bin", "iverilog")
    lib_dir = os.path.join(prefix, "lib", "ivl")
    out = os.path.join(outdir, name)
    if mode == "cpp":
        cxx_flags = [f"-pCXX={candidate_cxx}"] if candidate_cxx else []
        _run([ivl, "-B", lib_dir, "-t", "cpp"] + cxx_flags + ["-o", out, src_path],
             outdir, COMPILE_TIMEOUT)
        cmd = [out]
    else:
        _run([ivl, "-B", lib_dir, "-o", out, src_path], outdir, COMPILE_TIMEOUT)
        cmd = [os.path.join(prefix, "bin", "vvp"), "-M-", "-M", lib_dir, out]
    return filter_stdout(_run(cmd + list(sim_args), outdir, SIM_TIMEOUT).stdout)


def run_one(prefix, src_path, vcd_path, fst_path, tmpdir, mode="vvp", candidate_cxx=None):
    """Run a template testbench with VCD, FST and LXT2 dumping.

    Returns (stdout, VCD trace, FST trace, LXT2 trace); the FST and LXT2 traces
    are None without fst2vcd and lxt2vcd respectively.
    """
    out_vcd = run_sim(prefix, src_path, tmpdir, "sim_vcd", mode, candidate_cxx)
    vcd_events = canonicalize_vcd(vcd_path)

    src_fst = src_path + ".fst.v"
    with open(src_path, "r") as fin, open(src_fst, "w") as fout:
        fout.write(fin.read().replace(vcd_path, fst_path))
    out_fst = run_sim(prefix, src_fst, tmpdir, "sim_fst", mode, candidate_cxx, ["-fst"])
    if out_fst != out_vcd:
        raise RuntimeError(f"FST stdout differed from VCD stdout under {prefix} (mode={mode})")
    if not os.path.exists(fst_path) or os.path.getsize(fst_path) == 0:
        raise RuntimeError(f"FST file missing or empty under {prefix} (mode={mode})")

    fst_events = None
    fst2vcd = shutil.which("fst2vcd")
    if fst2vcd:
        converted = fst_path + ".vcd"
        _run([fst2vcd, "-f", fst_path, "-o", converted], tmpdir, SIM_TIMEOUT)
        fst_events = canonicalize_vcd(converted)
        if not fst_events:
            raise RuntimeError(f"fst2vcd produced no value changes from {fst_path}")

    lxt2_events = None
    lxt2vcd = shutil.which("lxt2vcd")
    if lxt2vcd:
        lx2_path = os.path.splitext(vcd_path)[0] + ".lx2"
        src_lx2 = src_path + ".lx2.v"
        with open(src_path, "r") as fin, open(src_lx2, "w") as fout:
            fout.write(fin.read().replace(vcd_path, lx2_path))
        out_lx2 = run_sim(prefix, src_lx2, tmpdir, "sim_lx2", mode, candidate_cxx, ["-lxt2"])
        if out_lx2 != out_vcd:
            raise RuntimeError(f"LXT2 stdout differed from VCD stdout under {prefix} (mode={mode})")
        converted = lx2_path + ".vcd"
        with open(converted, "w") as f:
            f.write(_run([lxt2vcd, lx2_path], tmpdir, SIM_TIMEOUT).stdout)
        lxt2_events = canonicalize_vcd(converted)
        if not lxt2_events:
            raise RuntimeError(f"lxt2vcd produced no value changes from {lx2_path}")

    return out_vcd, vcd_events, fst_events, lxt2_events


def _first_line_diff(base, cand):
    b_lines, c_lines = base.splitlines(), cand.splitlines()
    for idx, (b, c) in enumerate(zip(b_lines, c_lines)):
        if b != c:
            return f"  line {idx + 1}:\n    base={b[:200]}\n    cand={c[:200]}"
    return f"  line counts differ: base={len(b_lines)} cand={len(c_lines)}"


def _compare_trace(kind, base, cand):
    if base == cand:
        return
    detail = f"{kind} trace mismatch (base={len(base)} vs cand={len(cand)} timesteps)"
    for idx, (be, ce) in enumerate(zip(base, cand)):
        if be != ce:
            changed = sorted(set(be[1]) ^ set(ce[1]))[:6]
            detail += f"\n  first diff at idx={idx}, time {be[0]} vs {ce[0]}: {changed}"
            break
    raise RuntimeError(detail)


def check_template(seed, tmpdir, args):
    paths = {}
    for side in ("base", "cand"):
        d = os.path.join(tmpdir, side)
        os.makedirs(d)
        vcd = os.path.join(d, "out.vcd")
        src = os.path.join(d, "tb.v")
        with open(src, "w") as f:
            f.write(gen_testbench(seed, vcd))
        paths[side] = (d, src, vcd, os.path.join(d, "out.fst"))

    d, src, vcd, fst = paths["base"]
    b_out, b_vcd, b_fst, b_lx2 = run_one(args.baseline, src, vcd, fst, d, mode="vvp")
    d, src, vcd, fst = paths["cand"]
    c_out, c_vcd, c_fst, c_lx2 = run_one(
        args.candidate, src, vcd, fst, d,
        mode=args.candidate_mode, candidate_cxx=args.candidate_cxx,
    )
    if b_out != c_out:
        raise RuntimeError("stdout mismatch\n" + _first_line_diff(b_out, c_out))
    _compare_trace("VCD", b_vcd, c_vcd)
    if b_fst is not None:
        _compare_trace("FST", b_fst, c_fst)
    if b_lx2 is not None:
        _compare_trace("LXT2", b_lx2, c_lx2)
    return "pass"


def check_random(seed, tmpdir, args):
    src = os.path.join(tmpdir, "tb.v")
    with open(src, "w") as f:
        f.write(gen_random(seed))
    try:
        b_out = run_sim(args.baseline, src, tmpdir, "sim_base")
    except RuntimeError as exc:
        # Upstream ivl can assert on a constant part-select base; there is then
        # no reference output to compare against.
        if "Assertion" in str(exc):
            return "skip"
        raise
    c_out = run_sim(args.candidate, src, tmpdir, "sim_cand",
                    args.candidate_mode, args.candidate_cxx)
    if b_out != c_out:
        raise RuntimeError("stdout mismatch\n" + _first_line_diff(b_out, c_out))
    return "pass"


def run_seed(mode, seed, args):
    """Return (seed, status, detail, kept_dir)."""
    tmpdir = tempfile.mkdtemp(prefix=f"ivl_fuzz_{mode}_{seed}_")
    check = check_template if mode == "template" else check_random
    try:
        status = check(seed, tmpdir, args)
    except Exception as exc:  # keep the reproducer for any failure
        return seed, "fail", str(exc), tmpdir
    shutil.rmtree(tmpdir, ignore_errors=True)
    return seed, status, "", None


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
    ap.add_argument(
        "--mode",
        choices=("template", "random", "both"),
        default="both",
        help="Testbench generator (default: both)",
    )
    ap.add_argument("--seeds", type=int, default=200, help="Number of seeds per generator")
    ap.add_argument("--start-seed", type=int, default=1, help="First seed number")
    ap.add_argument("--jobs", type=int, default=1, help="Seeds run in parallel (default: 1)")
    args = ap.parse_args()
    args.baseline = os.path.abspath(args.baseline)
    args.candidate = os.path.abspath(args.candidate)

    have_fst2vcd = shutil.which("fst2vcd") is not None
    modes = ("template", "random") if args.mode == "both" else (args.mode,)
    seeds = range(args.start_seed, args.start_seed + args.seeds)
    failed = False
    for mode in modes:
        counts = {"pass": 0, "fail": 0, "skip": 0}
        with ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
            for seed, status, detail, kept in pool.map(lambda s: run_seed(mode, s, args), seeds):
                counts[status] += 1
                if status == "fail":
                    print(f"[FAIL] mode={mode} seed={seed}: {detail}\n  reproducer: {kept}",
                          file=sys.stderr, flush=True)

        if mode == "random":
            compared = "stdout"
        elif have_fst2vcd:
            compared = "stdout + canonical VCD + FST"
        else:
            compared = "stdout + canonical VCD; FST content NOT compared (fst2vcd not found)"
        if mode == "template":
            compared += " + LXT2" if shutil.which("lxt2vcd") else "; LXT2 NOT compared (lxt2vcd not found)"
        ran = counts["pass"] + counts["fail"]
        ok = counts["fail"] == 0 and counts["pass"] > 0
        failed = failed or not ok
        print(
            f"[{'PASS' if ok else 'FAIL'}] mode={mode} candidate-mode={args.candidate_mode}: "
            f"{counts['pass']}/{ran} seeds matched ({compared}); "
            f"{counts['fail']} failed, {counts['skip']} skipped (baseline ivl assertion)."
        )

    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
