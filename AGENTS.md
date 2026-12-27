# AGENTS.md — Guide for AI Coding Agents & Developers

This fork of Icarus Verilog provides a **dual-mode simulation architecture**. The default `vvp` flow is meant to stay compatible with upstream `iverilog`/`vvp`; what has been tested (2026-12-27) is 1,945/1,945 `ivtest/vvp_reg.py` and 83/83 `ivtest/vpi_reg.pl`:

1. **Interpreted mode (`vvp`, default / `-O0`)**: The upstream language and VPI coverage, plus Phase 1a `ivl` O(N²) compiler fixes and Phase 1b `vvp` runtime + LZ4 FST optimizations. Measured simulation speedup over upstream `vvp`: 1.27× (geomean of benchmarks `01`–`04`).
2. **AOT compiled mode (`tgt-cpp`, `-O1` / `-O2` / `-O3` or `-t cpp`)**: Compiles the elaborated `ivl_target.h` netlist into standalone C++20 native simulation executables. Measured with `g++` on the repository's benchmarks, simulation is **6×–54×** faster than upstream `vvp` (16.9× geomean of `01`–`04`; about 65×–71× for a 5× longer run of `03_procedural_tb`). `g++` takes 0.4–6 s to compile these benchmarks, so **short simulations are slower end to end than `vvp`**. **FTLC** (`-pCXX=ftlc` / `IVL_CPP_CXX=ftlc`) is an optional faster compiler. Unsupported constructs are meant to stop with a `tgt-cpp: sorry:` diagnostic; a wrong result without one is a bug.

---

## Quick Build & Install

Always build **out-of-tree** into a dedicated install prefix so candidate builds never collide with a baseline or system `iverilog` install:

```bash
# 1. Generate configure (only needed once or after configure.ac changes)
autoconf

# 2. Out-of-tree configure, build, and install
SRC=$PWD                          # this repository
PREFIX=$HOME/iverilog-install     # candidate install
mkdir -p "$SRC/../iverilog-build"
cd "$SRC/../iverilog-build"
"$SRC/configure" --prefix="$PREFIX"
make -j$(nproc)
make install
```

### Install Isolation Rules (CRITICAL)

`iverilog` and `vvp` default to their compiled-in `libdir`, which can accidentally cross-contaminate baseline vs candidate runs if `PATH` or default search paths overlap. **Always** pass explicit isolation flags when invoking installed binaries directly:

```bash
PREFIX=$HOME/iverilog-install
LIB=$PREFIX/lib/ivl

# iverilog: -B overrides the ivl/target/module search directory
$PREFIX/bin/iverilog -B $LIB -t cpp -o sim_bin design.v

# vvp: -M- clears default VPI module search paths; -M sets the exact prefix libdir
$PREFIX/bin/vvp -M- -M $LIB sim.vvp
```

---

## CLI Reference

### Compilation Flags (`iverilog`)

| Flag / Env Var | Behavior |
|---|---|
| *(default)* or `-O0` | Target `vvp` bytecode interpreter (upstream language and VPI coverage). |
| `-O1`, `-O2`, `-O3` | Target `tgt-cpp` AOT backend and pass `-O1` / `-O2` / `-O3` to the C++ compiler (produces a native executable directly at `-o <path>`). |
| `-t cpp` | Explicitly select `tgt-cpp` backend (defaults to `-pOPT=-O2`). |
| `-pOPT=-O0..-O3` | Override C++ optimization level when using `-t cpp`. |
| `-pCXX=<compiler>` | Override C++ compiler (default: `g++`). Use `-pCXX=ftlc` (or full path e.g. `-pCXX=/path/to/ftlc`) for FTLC direct-source compilation. |
| `IVL_CPP_CXX=<compiler>` | Environment variable fallback for `-pCXX=...` (e.g. `IVL_CPP_CXX=ftlc`). Precedence: `-pCXX` > `IVL_CPP_CXX` > build-time default `g++`. |
| `-pemit_only=1` | Emit generated C++ source to `-o <path>` without invoking the C++ compiler. |
| `-pkeep_cpp=1` | Keep generated `<out>.cpp` alongside the compiled binary (normally removed on success; always kept on C++ compile error). |

> **Precompiled Header (PCH):** When compiling with the default `g++` at `-O2`, `tgt-cpp` automatically uses `<prefix>/lib/ivl/cpp_rt/pch_O2/ivl_rt.hpp.gch` to cut C++ compile time. It is not used with clang, whose precompiled headers depend on the build tree. FTLC compiles `ivl_rt.cpp` + vendored `fst/*.c` directly into a static executable (no `.a`/`.gch`/`-lz` needed).

### Runtime Flags (Compiled `tgt-cpp` Executables)

Run the compiled binary directly (`./sim_bin [flags]`):

| Flag | Behavior |
|---|---|
| `-vcd` | Dump VCD waveforms (default when `$dumpvars` is present). |
| `-fst` / `-fst-speed` | Dump parallel LZ4-compressed FST waveforms (fast, small). |
| `-fst-space` / `-fst-space-speed` / `-fst-speed-space` | Dump space-optimized FST waveforms (falls back gracefully to LZ4 under FTLC). |
| `-lxt` / `-lxt-speed` / `-lxt-space` | Dump LXT waveforms (needs zlib and bzip2; `-lxt-space` compresses harder). |
| `-lxt2` / `-lx2`, each also `-speed` / `-space` | Dump LXT2 waveforms (needs zlib; default name `dump.lx2`). |
| `-none` / `-vcd-off` / `-vcd-none` / `-fst-none` / `-lxt-none` / `-lxt2-none` / `-lx2-none` | Disable waveform dumping completely at runtime. |
| `IVERILOG_DUMPER=<vcd\|fst\|lxt\|lxt2\|lx2\|none>` | Environment variable selecting the format when no flag does. |
| `+arg` / `+key=val` | Runtime plusargs (`$test$plusargs` / `$value$plusargs`). |

LXT and LXT2 are written by the same `vpi/lxt_write.c` / `vpi/lxt2_write.c` as `vvp`. Executables built with FTLC (no `-lz`/`-lbz2`), or by a build without those libraries, exit with an error when asked for them; they never write another format instead.

---

## When to Use `tgt-cpp` vs `vvp`

### Use `tgt-cpp` (`-O2` / `-t cpp`) for:
- Synthesizable & behavioral RTL, gate-level netlists, and Verilog/SV testbenches that run long enough to repay the C++ compile time.
- Full 4-state (`0/1/X/Z`) narrow (`1..64`-bit) and wide (`>64`-bit) vectors (`Vec4<W>`), `===`/`!==`, `casez`/`casex`, signed/unsigned arithmetic, shifts, and `?:` X-select blending.
- Stratified IEEE 1364-2005 event regions (Active, Inactive `#0`, NBA `<=`, Monitor/Strobe, Postponed waveform dump).
- Multi-driver `tri`/`wand`/`wor` nets with 8-level IEEE drive strengths, part-select continuous assigns, inertial `#delay` and `#(rise, fall, decay)` delays, transport NBA `<= #delay`, procedural `force`/`release` and `assign`/`deassign`.
- Automatic/recursive functions, `$random`/`$urandom`, `$time`/`$realtime`/`$timeformat`/`%t`, `$finish`/`$stop`, `$display`/`$write`/`$strobe`/`$monitor`, `$dumpfile`/`$dumpvars` (VCD, parallel LZ4 FST, LXT & LXT2).

### Use `vvp` (`-O0` / default) for (clean `tgt-cpp: sorry:` list):
`tgt-cpp` rejects unsupported constructs with `tgt-cpp: sorry: <reason>` and non-zero exit status. About a third of the non-VPI `ivtest` cases end this way. The list is not exhaustive:
- **VPI / cocotb** external C modules (`-m <vpi_module>`).
- **`$error`, `$fatal`, `$info`, `$warning`** (and other system tasks not listed above).
- **`void` functions**.
- **Event-controlled non-blocking assignment** (`q <= @(posedge clk) d;`).
- **UDPs** (user-defined primitives) and **MOS/tran bidirectional switches** (`tran`, `rtran`, `pmos`, `nmos`, `cmos`, etc.).
- **Specify blocks & timing checks** (`$setup`, `$hold`, SDF back-annotation).
- **File I/O & memory loading** (`$readmemh`/`$readmemb`, `$fopen`/`$fwrite`/`$fscanf`).
- **SystemVerilog OOP / dynamic types** (classes, queues, dynamic arrays, associative arrays, SV strings).
- **Non-local `disable`** (disabling named blocks/tasks outside functions).
- **`fork / join_any` and `fork / join_none`** (plain `fork / join` is supported).
- **Suspending `automatic` tasks** (tasks with `#delay` or `@(event)` inside `automatic` scope).

---

## Exact Test & Benchmark Commands

> **Important distinction:**
> - `ivtest/vvp_reg.py` tests the **`vvp` interpreter** (`-O0`).
> - `tools/tgt_cpp_reg.py` tests the **`tgt-cpp` AOT backend** (`-t cpp`) against baseline `iverilog`/`vvp`.

The commands below use these variables. The baseline is an upstream build of the fork point, commit `f3017be`, installed into its own prefix.

```bash
SRC=$PWD                            # this repository
BASE=$HOME/iverilog-baseline        # upstream baseline install
PREFIX=$HOME/iverilog-install       # candidate install
FTLC=$HOME/.local/bin/ftlc          # optional
```

FTLC results in this section marked *reported* come from the author of the backend. FTLC was not available for the 2026-12-27 measurements, so they have **not been independently verified**.

### 1. `tgt-cpp` Full Regression Suite (All 5 `ivtest` Lists)
Runs all non-VPI `normal` tests across `regress-vvp.list`, `regress-ivl1.list`, `regress-vlg.list`, `regress-sv.list`, and `regress-synth.list` (`-S`). `--baseline` and `--candidate` are required:

```bash
# Default (g++)
$SRC/tools/tgt_cpp_reg.py --baseline $BASE --candidate $PREFIX --jobs 4

# With FTLC
$SRC/tools/tgt_cpp_reg.py --baseline $BASE --candidate $PREFIX --cxx $FTLC --jobs 4

# Filtered subset + JSON report + strict warning check
$SRC/tools/tgt_cpp_reg.py --baseline $BASE --candidate $PREFIX \
  --filter '^(vvp|synth):' --strict-warnings --json-out /tmp/tgt_cpp_reg.json

# One of four shards (0/4 .. 3/4), split by test key
$SRC/tools/tgt_cpp_reg.py --baseline $BASE --candidate $PREFIX --shard 0/4
```

Full-suite status, `g++`, **measured 2026-12-27**, before (`7094b7f`) and after the audit fixes:

| Status | `7094b7f` | After fixes |
|---|---:|---:|
| `PASS` | 2,292 | 2,332 |
| `SORRY` | 1,122 | 1,121 |
| `MISMATCH` | 19 | 9 |
| `WARN_ONLY` | 6 | 0 |
| `IVL_SORRY` | 4 | 4 |
| `CPP_COMP_ERR` | 1 | 0 |
| Total | 3,444 | 3,466 |

The 22 added tests are the `tgtcpp_*` regressions. `MISMATCH` is a hard failure, so this run still exits non-zero. The 9 that remain:

- `br_gh508a`, `br_gh508b`, `pr587`, `pr2001162`: legal differences in same-time process order.
- `br916a`, `br916b`, `pr1830834`: `vvp` prints `SORRY:` for a `$strobe`/`$monitor` expression that `tgt-cpp` handles.
- `sv_unit1c`, `genvar_inc_dec`: believed to be `vvp` quirks (`buf` of `z`; display width of a constant-indexed signed value).

CI gates on `--filter '^synth:|^vvp:[c-z]'` and only reports the full suite.

Known deliberate differences from `vvp`: on `wor`/`wand` nets the stronger driver wins (IEEE 1364-2005 7.10), and negative variable gate/net delays are sign-extended (9.7.1).

### 2. `vvp` Regression Suite (`ivtest/vvp_reg.py`)
Tests `iverilog` + `vvp` (`-O0`) against upstream gold files (must be run with `ivtest/` as cwd and candidate `bin/` first on `PATH`):

```bash
cd $SRC/ivtest
PATH="$PREFIX/bin:$PATH" python3 vvp_reg.py
PATH="$PREFIX/bin:$PATH" perl vpi_reg.pl
```

Measured 2026-12-27: `vvp_reg.py` **1,945 / 1,945**, `vpi_reg.pl` **83 / 83**.

### 3. Differential Equivalence Fuzzer (`tools/diff_fuzz.py`)
`--mode template|random|both` (default `both`) selects the generator; `--seeds` applies to each.

- `random`: structurally random designs (widths 1–200, nested signed/unsigned expressions, continuous assigns, `always @*`, clocked NBAs). Compares stdout only. Seeds on which the baseline `ivl` asserts are skipped and counted.
- `template`: one fixed testbench with random literals and widths (4-state ops, strengths, delays, force/release, `$random`). Compares stdout, the VCD value trace and the FST value trace. The FST comparison needs `fst2vcd` (GTKWave); without it the summary says FST content was not compared.

A failing seed's directory is kept and its path printed. `--jobs N` runs seeds in parallel.

```bash
# tgt-cpp (g++)
python3 $SRC/tools/diff_fuzz.py --baseline $BASE --candidate $PREFIX \
  --candidate-mode cpp --seeds 100 --jobs 4

# tgt-cpp (FTLC)
python3 $SRC/tools/diff_fuzz.py --baseline $BASE --candidate $PREFIX \
  --candidate-mode cpp --candidate-cxx $FTLC --seeds 200

# Optimized vvp
python3 $SRC/tools/diff_fuzz.py --baseline $BASE --candidate $PREFIX \
  --candidate-mode vvp --seeds 200
```

Measured 2026-12-27:

| Run | Result |
|---|---|
| `random`, `vvp` mode, 200 seeds | 200 pass |
| `random`, `cpp` mode, 8 seeds, on `7094b7f` | **7 fail** (`/` or `%` with a constant left operand gave 0 instead of `x`; since fixed) |
| `random`, `cpp` mode, 50 seeds, after fixes | all pass |
| `template`, `cpp` mode, 12 seeds, after fixes | all pass (VCD and FST content compared) |
| `template`, `vvp` and `cpp` (`g++`) mode, 10 seeds each | all pass |
| `template`, `ftlc`, 200 seeds | *reported* pass (stdout + VCD; FST content was not compared then) |

### 4. Benchmark Suite (`benchmarks/run_bench.py`)
Compares compile time, simulation time, and output checksums across benchmarks `01`–`05` plus scaled netlist `N=1024`:

```bash
# tgt-cpp (g++)
python3 $SRC/benchmarks/run_bench.py --baseline $BASE --candidate $PREFIX \
  --candidate-mode cpp --runs 3

# tgt-cpp (FTLC)
python3 $SRC/benchmarks/run_bench.py --baseline $BASE --candidate $PREFIX \
  --candidate-mode cpp --candidate-cxx $FTLC --runs 3
```

Simulation speedup over upstream `vvp` (output checksums matched). `g++` columns **measured 2026-12-27** on a shared 4-core machine; FTLC columns are *reported* and unverified:

| Benchmark | `g++ -O2` speedup | `g++` compile (s) | `ftlc` speedup (*reported*) | `ftlc` compile (s, *reported*) |
|---|---:|---:|---:|---:|
| `01_rtl_datapath` | 35.6× | 2.8 | 31.66× | 0.13 |
| `02_gate_structural` | 7.0× | 2.0 | 6.24× | 0.16 |
| `03_procedural_tb` | 54.2× | 0.4 | 73.04× | 0.09 |
| `04_event_delay_nba` | 6.1× | 4.4 | 5.35× | 0.15 |
| `05_wave_none` | 28.3× | 2.6 | 39.65× | 0.15 |
| `05_wave_vcd` | 14.6× | 5.8 | 15.88× | 0.22 |
| `05_wave_fst` | 16.4× | 5.7 | 22.00× | 0.21 |
| Geomean (`01`–`04`) | 16.9× | — | 16.67× | — |

Upstream `vvp` runs each of these in under 3.1 s, so with `g++` several of them are slower compile-plus-run than `vvp`. For `06_scale` (`N=1024`) the author reports compile times of 115.28 s (`g++`) and 0.93 s (`ftlc`); not re-measured.

---

## Architecture Map

### Phase 0 — Verification & Benchmarking Infrastructure
- `tools/diff_fuzz.py`: Seeded differential equivalence fuzzer (stdout + canonical VCD + FST).
- `tools/cpp_smoke.sh`: Quick check that compiled mode works in the installed copy (`tgtcpp_*` designs against `vvp`, and the VCD/FST/LXT/LXT2 writers). `.github/workflows/test.yml` runs it on Linux, macOS and Windows.
- `tools/tgt_cpp_reg.py`: Full 5-suite `tgt-cpp` vs baseline `vvp` regression runner.
- `benchmarks/01_rtl_datapath.v` .. `05_waveform_dump.v`, `gen_scale.py`, `run_bench.py`: Core & scaling benchmark harness.
- `.github/workflows/perf-conformance.yml`: CI workflow for conformance & performance checks.

### Phase 1a — `ivl` Frontend O(N²) Bottleneck Fixes
- `net_link.cc`, `netlist.h`, `link_const.cc`: O(1) doubly-linked `Nexus`/`Link` list operations.
- `nodangle.cc`: Hash-indexed dangling-net/signal elimination.
- `net_design.cc`: O(1) tail insertion for `Design::procs_`.
- `t-dll.cc`, `t-dll.h`, `t-dll-api.cc`, `t-dll-expr.cc`, `t-dll-proc.cc`: O(1) tail-pointer list construction in `ivl_target` export.

### Phase 1b — `vvp` Runtime & FST Optimizations
- `vvp/vvp_net.h`, `vvp/vvp_net.cc`, `vvp/vvp_net_sig.h`, `vvp/vvp_net_sig.cc`: Eliminated RTTI hot-path overhead, fast-pathed VPI/force checks, optimized `vec4`/`vec8` propagation.
- `vvp/delay.h`, `vvp/delay.cc`, `vvp/logic.h`, `vvp/logic.cc`, `vvp/arith.cc`, `vvp/schedule.cc`: Event pooling, delay queue and gate evaluation optimizations.
- `vvp/vpi_callback.cc`, `vvp/vpi_signal.cc`, `vvp/vvp_vpi_callback.h`, `vvp/vthread.cc`: Fast-path callback dispatch and thread execution.
- `vpi/sys_fst.c`: Default FST compression switched to LZ4.

### Phase 2 — `tgt-cpp` C++20 AOT Backend, Runtime & FTLC Integration
- `driver/main.c`, `configure.ac`, `Makefile.in`: Added `-O0`/`-O1`/`-O2`/`-O3` driver routing and `tgt-cpp` build integration.
- `tgt-cpp/tgt_cpp.cc`, `tgt-cpp/Makefile.in`, `tgt-cpp/cpp.conf.in`, `tgt-cpp/cpp-s.conf.in`: Target entry point, PCH/libivl_rt.a linking, and opt-in FTLC direct-source compilation (`-pCXX=ftlc` / `IVL_CPP_CXX`).
- `tgt-cpp/design_ir.h`, `tgt-cpp/design_ir.cc`: `ivl_target.h` → `DesignIR` lowering, feature validation, and clean `tgt-cpp: sorry:` checks.
- `tgt-cpp/cone_opt.h`, `tgt-cpp/cone_opt.cc`: Combinational cone analysis, `CONCAT`/`PART_PV` → `PART_VP` forwarding, CSE, and combinational inlining.
- `tgt-cpp/emit.h`, `tgt-cpp/emit_struct.cc`, `tgt-cpp/emit_expr.cc`, `tgt-cpp/emit_proc.cc`: C++20 code generation for `Sim` state, structural nets/gates/strength resolvers, expressions, and procedural/coroutine-style event processes.
- `tgt-cpp/runtime/ivl_rt.hpp`, `tgt-cpp/runtime/ivl_rt.cpp`: C++20 simulation runtime — `Vec4<W>`, 8-level drive-strength 256×256 LUT, stratified `Scheduler` with 65,536-slot 2-level bitmap timing wheel & `FastNba64`, `FastGate1Engine` 1-bit gate/resolver engine, and direct Postponed-region VCD + parallel LZ4 FST waveform dumper.
- `tgt-cpp/runtime/ftlc_zlib/zlib.h`: Zero-dependency `zlib.h` shim enabling parallel LZ4 FST compilation under FTLC without `-lz`.
