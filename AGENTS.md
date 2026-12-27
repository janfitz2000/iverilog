# AGENTS.md — Guide for AI Coding Agents & Developers

This fork of Icarus Verilog provides a **dual-mode simulation architecture** while maintaining 100% backward compatibility with upstream `iverilog`/`vvp`:

1. **Interpreted mode (`vvp`, default / `-O0`)**: Full IEEE 1364-2005 / IEEE 1800 SystemVerilog and VPI/cocotb coverage, accelerated by Phase 1a `ivl` O(N²) compiler fixes and Phase 1b `vvp` runtime + LZ4 FST optimizations.
2. **AOT compiled mode (`tgt-cpp`, `-O1` / `-O2` / `-O3` or `-t cpp`)**: Compiles the elaborated `ivl_target.h` netlist into standalone C++20 native simulation executables for **15×–200×** simulation speedup (with optional ultra-fast **FTLC** compilation via `-pCXX=ftlc` / `IVL_CPP_CXX=ftlc`). Unsupported constructs emit a clean `tgt-cpp: sorry:` diagnostic rather than silently miscompiling.

---

## Quick Build & Install

Always build **out-of-tree** into a dedicated install prefix so candidate builds never collide with a baseline or system `iverilog` install:

```bash
# 1. Generate configure (only needed once or after configure.ac changes)
autoconf

# 2. Out-of-tree configure, build, and install
mkdir -p /home/antigravity/iverilog-build
cd /home/antigravity/iverilog-build
/home/antigravity/iverilog/configure --prefix=/home/antigravity/iverilog-install
make -j$(nproc)
make install
```

### Install Isolation Rules (CRITICAL)

`iverilog` and `vvp` default to their compiled-in `libdir`, which can accidentally cross-contaminate baseline vs candidate runs if `PATH` or default search paths overlap. **Always** pass explicit isolation flags when invoking installed binaries directly:

```bash
PREFIX=/home/antigravity/iverilog-install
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
| *(default)* or `-O0` | Target `vvp` bytecode interpreter (full IEEE / VPI coverage). |
| `-O1`, `-O2`, `-O3` | Target `tgt-cpp` AOT backend and pass `-O1` / `-O2` / `-O3` to the C++ compiler (produces a native executable directly at `-o <path>`). |
| `-t cpp` | Explicitly select `tgt-cpp` backend (defaults to `-pOPT=-O2`). |
| `-pOPT=-O0..-O3` | Override C++ optimization level when using `-t cpp`. |
| `-pCXX=<compiler>` | Override C++ compiler (default: `g++`). Use `-pCXX=ftlc` (or full path e.g. `-pCXX=/home/antigravity/.local/bin/ftlc`) for FTLC direct-source compilation. |
| `IVL_CPP_CXX=<compiler>` | Environment variable fallback for `-pCXX=...` (e.g. `IVL_CPP_CXX=ftlc`). Precedence: `-pCXX` > `IVL_CPP_CXX` > build-time default `g++`. |
| `-pemit_only=1` | Emit generated C++ source to `-o <path>` without invoking the C++ compiler. |
| `-pkeep_cpp=1` | Keep generated `<out>.cpp` alongside the compiled binary (normally removed on success; always kept on C++ compile error). |

> **Precompiled Header (PCH):** When compiling with the default `g++` at `-O2`, `tgt-cpp` automatically uses `<prefix>/lib/ivl/cpp_rt/pch_O2/ivl_rt.hpp.gch` to cut C++ compile time. FTLC compiles `ivl_rt.cpp` + vendored `fst/*.c` directly into a static executable (no `.a`/`.gch`/`-lz` needed).

### Runtime Flags (Compiled `tgt-cpp` Executables)

Run the compiled binary directly (`./sim_bin [flags]`):

| Flag | Behavior |
|---|---|
| `-vcd` | Dump VCD waveforms (default when `$dumpvars` is present). |
| `-fst` / `-fst-speed` | Dump parallel LZ4-compressed FST waveforms (fast, small). |
| `-fst-space` / `-fst-space-speed` | Dump space-optimized FST waveforms (falls back gracefully to LZ4 under FTLC). |
| `-none` / `-vcd-none` / `-fst-none` | Disable waveform dumping completely at runtime. |
| `+arg` / `+key=val` | Runtime plusargs (`$test$plusargs` / `$value$plusargs`). |

---

## When to Use `tgt-cpp` vs `vvp`

### Use `tgt-cpp` (`-O2` / `-t cpp`) for:
- Synthesizable & behavioral RTL, gate-level netlists, and Verilog/SV testbenches needing 15×–200× faster simulation.
- Full 4-state (`0/1/X/Z`) narrow (`1..64`-bit) and wide (`>64`-bit) vectors (`Vec4<W>`), `===`/`!==`, `casez`/`casex`, signed/unsigned arithmetic, shifts, and `?:` X-select blending.
- Stratified IEEE 1364-2005 event regions (Active, Inactive `#0`, NBA `<=`, Monitor/Strobe, Postponed waveform dump).
- Multi-driver `tri`/`wand`/`wor` nets with 8-level IEEE drive strengths, part-select continuous assigns, inertial `#delay` and `#(rise, fall, decay)` delays, transport NBA `<= #delay`, procedural `force`/`release` and `assign`/`deassign`.
- Automatic/recursive functions, `$random`/`$urandom`, `$time`/`$realtime`/`$timeformat`/`%t`, `$finish`/`$stop`, `$display`/`$write`/`$strobe`/`$monitor`, `$dumpfile`/`$dumpvars` (VCD & parallel LZ4 FST).

### Use `vvp` (`-O0` / default) for (clean `tgt-cpp: sorry:` list):
`tgt-cpp` explicitly rejects unsupported constructs with `tgt-cpp: sorry: <reason>` and non-zero exit status:
- **VPI / cocotb** external C modules (`-m <vpi_module>`).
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

### 1. `tgt-cpp` Full Regression Suite (All 5 `ivtest` Lists)
Runs all non-VPI `normal` tests across `regress-vvp.list`, `regress-ivl1.list`, `regress-vlg.list`, `regress-sv.list`, and `regress-synth.list` (`-S`):

```bash
# Default (g++)
/home/antigravity/iverilog/tools/tgt_cpp_reg.py \
  --baseline /home/antigravity/iverilog-baseline \
  --candidate /home/antigravity/iverilog-install \
  --jobs 4

# With FTLC
/home/antigravity/iverilog/tools/tgt_cpp_reg.py \
  --baseline /home/antigravity/iverilog-baseline \
  --candidate /home/antigravity/iverilog-install \
  --cxx /home/antigravity/.local/bin/ftlc \
  --jobs 4

# Filtered subset + JSON report + strict warning check
/home/antigravity/iverilog/tools/tgt_cpp_reg.py \
  --filter '^(vvp|synth):' --strict-warnings --json-out /tmp/tgt_cpp_reg.json
```

Verified full-suite status (3,444 non-VPI `normal` tests across all 5 `ivtest` lists vs baseline `vvp`):
- **`PASS`: 2,294** | **`SORRY`: 1,122** | **`IVL_SORRY`: 4** | **`WARN_ONLY`: 6**
- **Hard failures: 0** (`COMP_CRASH=0`, `COMP_TO=0`, `CPP_ERR=0`, `SIM_CRASH=0`, `SIM_TO=0`, `0` real silent bugs)
- **Benign `MISMATCH`: 18** (6 VCD/LXT info/warning diffs, 3 runtime warning-only diffs, 3 `tgt-cpp` succeeds where `vvp` emits `SORRY:` on `$strobe`/`$monitor` expressions, 4 legal IEEE same-timestamp process-ordering diffs, 2 minor `vvp` quirks: `genvar_inc_dec` width padding and `sv_unit1c` `buf(a,b)` on undriven `z`).
- All 44 newly-fixed regression tests and all 8 independent-audit reproducers (16/16 across `g++` and `ftlc`) verified bit-for-bit identical on both default `g++` and `ftlc`.

### 2. `vvp` Regression Suite (`ivtest/vvp_reg.py`)
Tests `iverilog` + `vvp` (`-O0`) against upstream gold files (must be run with `ivtest/` as cwd and candidate `bin/` first on `PATH`):

```bash
cd /home/antigravity/iverilog/ivtest
PATH="/home/antigravity/iverilog-install/bin:$PATH" python3 vvp_reg.py regress-vvp.list
```

Verified `vvp` regression status: **1,923 / 1,923 PASS** (`0` failures).

### 3. Differential Equivalence Fuzzer (`tools/diff_fuzz.py`)
Generates seeded IEEE 1364-2005 testbenches (4-state ops, 2-state SV `int`/`bit`, drive-strength part-selects, `#(rise,fall,decay)` delays, recursive `function automatic`, `$random`/`$urandom`, `$realtime`/`%t`, `$finish` unwind) and verifies exact stdout, canonical VCD value-trace, and FST equivalence against baseline `vvp`:

```bash
# Test tgt-cpp (g++)
python3 /home/antigravity/iverilog/tools/diff_fuzz.py \
  --baseline /home/antigravity/iverilog-baseline \
  --candidate /home/antigravity/iverilog-install \
  --candidate-mode cpp --seeds 100

# Test tgt-cpp (FTLC)
python3 /home/antigravity/iverilog/tools/diff_fuzz.py \
  --baseline /home/antigravity/iverilog-baseline \
  --candidate /home/antigravity/iverilog-install \
  --candidate-mode cpp --candidate-cxx /home/antigravity/.local/bin/ftlc --seeds 200

# Test optimized vvp
python3 /home/antigravity/iverilog/tools/diff_fuzz.py \
  --baseline /home/antigravity/iverilog-baseline \
  --candidate /home/antigravity/iverilog-install \
  --candidate-mode vvp --seeds 200
```

Verified fuzzer status: **100/100 PASS** (`g++`) and **200/200 PASS** (`ftlc`) across stdout + canonical VCD + FST.

### 4. Benchmark Suite (`benchmarks/run_bench.py`)
Compares compile time, simulation time, and output checksums across benchmarks `01`–`05` plus scaled netlist `N=1024`:

```bash
# tgt-cpp (g++)
python3 /home/antigravity/iverilog/benchmarks/run_bench.py \
  --baseline /home/antigravity/iverilog-baseline \
  --candidate /home/antigravity/iverilog-install \
  --candidate-mode cpp --runs 3

# tgt-cpp (FTLC)
python3 /home/antigravity/iverilog/benchmarks/run_bench.py \
  --baseline /home/antigravity/iverilog-baseline \
  --candidate /home/antigravity/iverilog-install \
  --candidate-mode cpp --candidate-cxx /home/antigravity/.local/bin/ftlc --runs 3
```

Verified benchmark speedups vs upstream baseline `vvp` (100% checksum `MATCH` on all benchmarks):

| Benchmark | `tgt-cpp` (`g++ -O2`) | `tgt-cpp` (`ftlc`) | `ftlc` Compile (s) |
|---|---:|---:|---:|
| `01_rtl_datapath` | **33.07×** | **31.66×** | 0.13 s |
| `02_gate_structural` | **5.63×** | **6.24×** | 0.16 s |
| `03_procedural_tb` | **56.86×** | **73.04×** | 0.09 s |
| `04_event_delay_nba` | **6.44×** | **5.35×** | 0.15 s |
| `05_wave_none` | **34.64×** | **39.65×** | 0.15 s |
| `05_wave_vcd` | **14.53×** | **15.88×** | 0.22 s |
| `05_wave_fst` | **17.56×** | **22.00×** | 0.21 s |
| **Geomean (`01`–`04` core)** | **16.16×** | **16.67×** | — |
| **Geomean (`01`–`05` all 6)** | **16.09×** | **17.32×** | — |
| `06_scale` (`N=1024` compile) | 115.28 s | **0.93 s** | 0.93 s |

---

## Architecture Map

### Phase 0 — Verification & Benchmarking Infrastructure
- `tools/diff_fuzz.py`: Seeded differential equivalence fuzzer (stdout + canonical VCD + FST).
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
