# High-Performance Fork (`tgt-cpp` AOT Backend & Runtime Optimizations)

This fork extends upstream Icarus Verilog with a **dual-mode execution architecture**:

- **Default / `-O0` (`vvp` interpreter):** the upstream flow with O(N²) compiler fixes (`ivl`), `vvp` runtime hot-path optimizations (measured 1.27× geomean on the core benchmarks), and LZ4-default FST waveform compression. Tested 2026-12-27: 1945/1945 `vvp_reg` and 83/83 `vpi_reg`.
- **`-O1` / `-O2` / `-O3` / `-t cpp` (`tgt-cpp` C++20 AOT backend):** Compiles Verilog designs into native C++20 simulation executables. With `g++`, simulation measured **6×–54×** faster than upstream `vvp` on the repository's benchmarks (16.9× core geomean), but compiling takes 0.4–6 s there, so **short simulations are slower end to end than `vvp`**. **FTLC** (`-pCXX=ftlc` / `IVL_CPP_CXX=ftlc`) is an optional faster compiler; see below. About a third of `ivtest` cases are rejected with `tgt-cpp: sorry:`.

For build isolation rules, full CLI reference, architecture map, and test/benchmark workflows, see **[`AGENTS.md`](AGENTS.md)**.

### Install

CI builds and tests both modes on Ubuntu, macOS and Windows (MSYS2). On Ubuntu/Debian:

```bash
sudo apt-get install -y build-essential autoconf automake bison flex gperf zlib1g-dev libbz2-dev

git clone https://github.com/janfitz2000/iverilog.git
cd iverilog
sh autoconf.sh
mkdir ../iverilog-build && cd ../iverilog-build
../iverilog/configure --prefix="$HOME/iverilog-install"
make -j"$(nproc)"
make install
export PATH="$HOME/iverilog-install/bin:$PATH"
```

On macOS, install a recent `bison` first (`brew install bison`, then put it on your `PATH`).

On Windows, build and install the MSYS2 package from a UCRT64, CLANG64 or CLANGARM64 shell, with `git` and `base-devel` installed:

```bash
git clone https://github.com/janfitz2000/iverilog.git
cd iverilog/msys2
makepkg-mingw -sCLf
pacman -U *.zst
```

Compiled mode runs the C++ compiler (`g++`, or `clang++` on macOS and the CLANG MSYS2 environments; C++20) each time you build a design, so it must also be on the machine where you use it. On MSYS2 that is the `cc` package of your environment, for example `mingw-w64-ucrt-x86_64-cc`. `zlib` and `bzip2` are needed for LXT dumps.

### Quick Start

```verilog
// counter.v
module counter;
  reg clk = 0;
  reg [31:0] n = 0;
  always #5 clk = ~clk;
  always @(posedge clk) n <= n + 1;
  initial begin
    $dumpfile("counter.out");
    $dumpvars(0, counter);
    #1000 $display("n = %0d", n);
    $finish;
  end
endmodule
```

```bash
# Interpreted mode (default)
iverilog -o counter.vvp counter.v
vvp counter.vvp

# Compiled mode: -O1, -O2 or -O3 produces a native executable
iverilog -O2 -o counter counter.v
./counter            # VCD waveforms (default)
./counter -fst       # FST waveforms (LZ4)
./counter -lxt2      # LXT2 waveforms (-lxt for LXT)
./counter -none      # no waveforms
```

The dump file name comes from `$dumpfile`; the flag only selects the format. `+name=value` plusargs are passed on the same command line.

### Which Mode to Use

| Situation | Mode |
|---|---|
| Takes under about 5 s in `vvp` | `vvp`: compiling costs more than it saves |
| Longer runs, or one build run many times | Compiled (`-O2`) |
| Very large designs | Compiled only for very long runs: the `N=1024` scaling netlist took `g++` about 2 minutes at `-O2` and 1 minute at `-O1` |
| VPI/cocotb, or `tgt-cpp: sorry:` appears | `vvp` |

### Supported Features (`tgt-cpp`)

- 4-state (`0/1/X/Z`) vectors of any width, signed and unsigned arithmetic, `casez`/`casex`
- IEEE 1364-2005 event regions: `=`, `#0`, `<=`, `$strobe`, `$monitor`
- Multi-driver `tri`/`wand`/`wor` nets with drive strengths
- Inertial `#delay` / `#(rise, fall, decay)` and transport NBA delays
- `force`/`release`, `assign`/`deassign`, `fork`/`join`, `function automatic`
- `$random`/`$urandom`, `$realtime`/`$timeformat`/`%t`, plusargs
- VCD, FST, LXT and LXT2 dumping

Not supported; these are meant to stop with `tgt-cpp: sorry:` so you can fall back to `vvp`:

- `$readmemh`/`$readmemb` and file I/O
- `$error`/`$fatal`/`$warning`/`$info`
- `void` functions, automatic tasks that suspend, `disable` of a block or task outside functions
- `fork`/`join_any`/`join_none`, event-controlled non-blocking assignments
- SystemVerilog classes, queues, dynamic arrays and strings
- UDPs, MOS/`tran` switches, specify blocks and timing checks
- VPI modules and cocotb

If a compiled program gives a wrong result without a `sorry`, that is a bug.

### Optional: FTLC

FTLC is an alternative, faster-building C++ compiler, selected with `-pCXX=ftlc` or `IVL_CPP_CXX=ftlc`:

```bash
iverilog -t cpp -pCXX=ftlc -o counter counter.v
```

Its speed figures come from the author, and the fixes since `7094b7f` have not been tested with it. LXT and LXT2 dumps are not available in FTLC builds; asking for one exits with an error.

### Testing

`make check` in the build directory is a quick smoke test. `tools/cpp_smoke.sh` checks compiled mode in the installed copy. The full regression suites, fuzzer and benchmarks are described in [`AGENTS.md`](AGENTS.md#exact-test--benchmark-commands), with the latest results.

---

# The ICARUS Verilog Compilation System

Copyright 2000-2026 Stephen Williams

<details>
<summary><h2>Table of Contents</h2></summary>

1. [What is ICARUS Verilog?](#what-is-icarus-verilog)
2. [Building/Installing Icarus Verilog From Source](#buildinginstalling-icarus-verilog-from-source)
	- [Compile Time Prerequisites](#compile-time-prerequisites)
	- [Compilation](#compilation)
	- [(Optional) Testing](#optional-testing)
	- [Installation](#installation)
3. [How Icarus Verilog Works](#how-icarus-verilog-works)
	- [Preprocessing](#preprocessing)
	- [Parse](#parse)
	- [Elaboration](#elaboration)
	- [Optimization](#optimization)
	- [Code Generation](#code-generation)
	- [Attributes](#attributes)
4.	[Running iverilog](#running-iverilog)
	- [Examples](#examples)
5. [Unsupported Constructs](#unsupported-constructs)
6. [Nonstandard Constructs or Behaviors](#nonstandard-constructs-or-behaviors)
	- [Builtin system functions](#builtin-system-functions)
	- [Preprocessing Library Modules](#preprocessing-library-modules)
	- [Width in %t Time Formats](#width-in-t-time-formats)
	- [vpiScope iterator on vpiScope objects](#vpiscope-iterator-on-vpiscope-objects)
	- [Time 0 Race Resolution](#time-0-race-resolution)
	- [Nets with Types](#nets-with-types)
7. [Credits](#credits)

</details>

## What is ICARUS Verilog?

Icarus Verilog is intended to compile ALL of the Verilog HDL, as
described in the IEEE 1364 standard. Of course, it's not quite there
yet. It also compiles a (slowly growing) subset of the SystemVerilog
language, as described in the IEEE 1800 standard. For a view of the
current state of Icarus Verilog, see its home page at
https://steveicarus.github.io/iverilog/.

Icarus Verilog is not aimed at being a simulator in the traditional
sense, but a compiler that generates code employed by back-end
tools.

> For instructions on how to run Icarus Verilog, see the `iverilog` man page.


## Building/Installing Icarus Verilog from Source

If you are starting from the source, the build process is designed to be
as simple as practical. Someone basically familiar with the target
system and C/C++ compilation should be able to build the source
distribution with little effort. Some actual programming skills are
not required, but helpful in case of problems.

### Compile Time Prerequisites

You can use:
```bash
# Debian/Ubuntu
apt install -y autoconf gperf make gcc g++ bison flex
# openSUSE
zypper install -y autoconf gperf make gcc gcc-c++ bison flex
```

You need the following software to compile Icarus Verilog from source
on a UNIX-like system:

- GNU Make
  The Makefiles use some GNU extensions, so a basic POSIX
  make will not work. Linux systems typically come with a
  satisfactory make. BSD based systems (i.e., NetBSD, FreeBSD)
  typically have GNU make as the gmake program.

- ISO C++ Compiler
  The ivl and ivlpp programs are written in C++ and make use
  of templates and some of the standard C++ library. egcs and
  recent gcc compilers with the associated libstdc++ are known
  to work. MSVC++ 5 and 6 are known to definitely *not* work.

- bison and flex
  OSX note: bison 2.3 shipped with MacOS including Catalina generates
  broken code, but bison 3+ works. We recommend using the Fink
  project version of bison and flex (finkproject.org), brew version
  works fine too.

- gperf 3.0 or later
  The lexical analyzer doesn't recognize keywords directly,
  but instead matches symbols and looks them up in a hash
  table in order to get the proper lexical code. The gperf
  program generates the lookup table.

  A version problem with this program is the most common cause
  of difficulty. See the Icarus Verilog FAQ.

- readline 4.2 or later
  On Linux systems, this usually means the readline-devel
  rpm. In any case, it is the development headers of readline
  that are needed.

- termcap
  The readline library, in turn, uses termcap.

	> If you are building from git, you will also need software to generate the configure scripts.

- autoconf 2.53 or later
  This generates configure scripts from configure.ac. The 2.53
  or later versions are known to work, autoconf 2.13 is
  reported to *not* work.

### Compilation

<details>
<summary><h4><a href="https://github.com/steveicarus/iverilog/releases">Compiling From Release</a></h4></summary>

Unpack the tar-ball, `cd` into the `verilog-#########` directory,
and compile the source with the commands:

```bash
  ./configure
  make
```
</details>

<details>
<summary><h4>Compiling From GitHub</h4></summary>

If you are building from git, you have to run the command below before
compiling the source. This will generate the "configure" file, which is
automatically done when building from tarball.

```bash
  sh autoconf.sh
  ./configure
  make
```

Normally, this command automatically figures out everything it needs
to know. It generally works pretty well. There are a few flags to the
configure script that modify its behaviour:

```
	--prefix=<root>
		The default is /usr/local, which causes the tool suite to
		be compiled for install in /usr/local/bin,
		/usr/local/share/ivl, etc.

		I recommend that if you are configuring for precompiled
		binaries, use --prefix=/usr.  On Solaris systems, it is
		common to use --prefix=/opt.  You can configure for a non-root
		install with --prefix=$HOME.

	--enable-suffix
	--enable-suffix=<your-suffix>
	--disable-suffix
		Enable/disable changing the names of install files to use
		a suffix string so that this version or install can co-
		exist with other versions. This renames the installed
		commands (iverilog, iverilog-vpi, vvp) and the installed
		library files and include directory so that installations
		with the same prefix but different suffix are guaranteed
		to not interfere with each other.

	--host=<host-type>
		Compile iverilog for a different platform. You can use:
				x64_64-w64-mingw32 for building 64-bit Windows executables
				i686-w64-mingw32 for building 32-bit Windows executables
			Both options require installing the required mingw-w64 packages.
```
</details>

### (Optional) Testing

To run a simple test before installation, execute

```bash
  make check
```

The commands printed by this run might help you in running Icarus
Verilog on your own Verilog sources before the package is installed
by root.

### Installation

Now install the files in an appropriate place. (The makefiles by
default install in /usr/local unless you specify a different prefix
with the `--prefix=<path>` flag to the configure command.) You may need
to do this as root to gain access to installation directories.

```bash
	make install
```

### Uninstallation

The generated Makefiles also include the uninstall target. This should
remove all the files that `make install` creates.

### Enum names in FST waveforms

Scalar enum variables include their literal-to-value mappings in FST output.
Run the simulation with `vvp sim.vvp -fst` and use `$dumpfile("wave.fst")` and
`$dumpvars` in the testbench. In GTKWave, select the signals and choose
**Edit > Data Format > Enum** to display the names. VCD output is unchanged.

Package typedefs and shared enum types retain their mappings across module
instances. Enum nets/ports, arrays and struct members are not fully supported
by this metadata path. The literal names are preserved; the FST table name
is generated rather than taken from the typedef name.

VVP declarations now carry an optional enum type reference. The updated
runtime accepts existing VVP files, but older runtimes cannot read the new
enum declarations. Compile and simulate with matching Icarus Verilog builds.

## How Icarus Verilog Works

This tool includes a parser which reads in Verilog (plus extensions)
and generates an internal netlist. The netlist is passed to various
processing steps that transform the design to more optimal/practical
forms, then is passed to a code generator for final output. The
processing steps and the code generator are selected by command line
switches.

### Preprocessing

There is a separate program, `ivlpp`, that does the preprocessing. This
program implements the `` `include `` and  `` `define `` directives producing
output that is equivalent but without the directives. The output is a
single file with line number directives, so that the actual compiler
only sees a single input file. See `ivlpp/ivlpp.txt` for details.

### Parse

The Verilog compiler starts by parsing the Verilog source file. The
output of the parse is a list of Module objects in "pform". The pform
(see `pform.h`) is mostly a direct reflection of the compilation
step. There may be dangling references, and it is not yet clear which
module is the root.

One can see a human-readable version of the final pform by using the
`-P <path>` flag to the `ivl` subcommand. This will cause ivl
to dump the pform into the file named `<path>`. (Note that this is not
normally done, unless debugging the `ivl` subcommand.)

### Elaboration

This phase takes the pform and generates a netlist. The driver selects
(by user request or lucky guess) the root module to elaborate,
resolves references and expands the instantiations to form the design
netlist. (See netlist.txt.) Final semantic checks are performed during
elaboration, and some simple optimizations are performed. The netlist
includes all the behavioural descriptions, as well as gates and wires.

The `elaborate()` function performs the elaboration.

One can see a human-readable version of the final, elaborated and
optimized netlist by using the `-N <path>` flag to the compiler. If
elaboration succeeds, the final netlist (i.e., after optimizations but
before code generation) will be dumped into the file named `<path>`.

Elaboration is performed in two steps: scopes and parameters
first, followed by the structural and behavioural elaboration.

#### Scope Elaboration

This pass scans through the pform looking for scopes and parameters. A
tree of NetScope objects is built up and placed in the Design object,
with the root module represented by the root NetScope object. The
`elab_scope.cc` file contains most of the code for handling this phase.

The tail of the elaborate_scope behaviour (after the pform is
traversed) includes a scan of the NetScope tree to locate defparam
assignments that were collected during scope elaboration. This is when
the defparam overrides are applied to the parameters.

#### Netlist Elaboration

After the scopes and parameters are generated and the NetScope tree
fully formed, the elaboration runs through the pform again, this time
generating the structural and behavioural netlist. Parameters are
elaborated and evaluated by now so all the constants of code
generation are now known locally, so the netlist can be generated by
simply passing through the pform.

### Optimization

This is a collection of processing steps that perform
optimizations that do not depend on the target technology. Examples of
some useful transformations are

- eliminate null effect circuitry
- combinational reduction
- constant propagation

The actual functions performed are specified on the `ivl` command line by
the `-F` flags (see below).

### Code Generation

This step takes the design netlist and uses it to drive the code
generator (see target.h). This may require transforming the
design to suit the technology.

The `emit()` method of the Design class performs this step. It runs
through the design elements, calling target functions as the need arises
to generate actual output.

The user selects the target code generator with the `-t` flag on the
command line.

### Attributes

> NOTE: The $attribute syntax will soon be deprecated in favour of the Verilog-2001 attribute syntax, which is cleaner and standardized.

The parser accepts, as an extension to Verilog, the $attribute module
item. The syntax of the $attribute item is:

```
	$attribute (<identifier>, <key>, <value>);
```

The $attribute keyword looks like a system task invocation. The
difference here is that the parameters are more restricted than those
of a system task. The `<identifier>` must be an identifier. This will be
the item to get an attribute. The `<key>` and `<value>` are strings, not
expressions, that give the key and the value of the attribute to be
attached to the identified object.

Attributes are `[<key> <value>]` pairs and are used to communicate with
the various processing steps. See the documentation for the processing
step for a list of the pertinent attributes.

Attributes can also be applied to gate types. When this is done, the
attribute is given to every instantiation of the primitive. The syntax
for the attribute statement is the same, except that the `<identifier>`
names a primitive earlier in the compilation unit and the statement is
placed in the global scope, instead of within a module. The semicolon is
not part of a type attribute.

Note that attributes are also occasionally used for communication
between processing steps. Processing steps that are aware of others
may place attributes on netlist objects to communicate information to
later steps.

Icarus Verilog also accepts the Verilog 2001 syntax for
attributes. They have the same general meaning as with the $attribute
syntax, but they are attached to objects by position instead of by
name. Also, the key is a Verilog identifier instead of a string.

## Running `iverilog`

The preferred way to invoke the compiler is with the `iverilog`(1)
command. This program invokes the preprocessor (`ivlpp`) and the
compiler (`ivl`) with the proper command line options to get the job
done in a friendly way. See the `iverilog`(1) man page for usage details.


### EXAMPLE: Hello World

Example: Compiling `"hello.vl"`

```verilog
// ------------------------ hello.vl ----------------------------

module main();

initial
  begin
    $display("Hello World");
    $finish ;
  end

endmodule

// --------------------------------------------------------------
```

Ensure that `iverilog` is on your search path, and the vpi library
is available.

To compile the program:

```bash
	iverilog hello.vl
```

(The above presumes that `/usr/local/include` and `/usr/local/lib` are
part of the compiler search path, which is usually the case for `gcc`.)

To run the generated program:

```bash
	./a.out
```

You can use the `-o` switch to name the output command to be generated
by the compiler. See the `iverilog`(1) man page.

## Unsupported Constructs

Icarus Verilog is in development - as such it still only supports a
(growing) subset of Verilog.  Below is a description of some of the
currently unsupported Verilog features. This list is not exhaustive
and does not account for errors in the compiler. See the Icarus
Verilog web page for the current state of support for Verilog, and in
particular, browse the bug report database for reported unsupported
constructs.

  - Specify blocks are parsed but ignored by default. When enabled
    by the `-gspecify` compiler option, a subset of specify block
    constructs are supported.

  - `trireg` is not supported. `tri0` and `tri1` are supported.

  - Net delays, of the form `wire #N foo;` do not work. Delays in
    every other context do work properly, including the V2001 form
    `wire #5 foo = bar;`

The list of unsupported SystemVerilog constructs is too large to
enumerate here.

Explicit `automatic` locals in a static sequential block are supported when
all locals in that block are automatic. This uses the existing scope-based
automatic storage. Mixed static and automatic locals, static named events,
nested lifetime overrides, detached forks, and overrides in functions remain
unsupported. Unpacked arrays in these blocks currently require four-state
integral elements.

## Nonstandard Constructs and Behaviors

Icarus Verilog includes some features that are not part of the IEEE 1364
standard, but have well-defined meaning, and also sometimes gives nonstandard
(but extended) meanings to some features of the language that are defined.
See the "Icarus Verilog Extensions" and "Icarus Verilog Quirks" sections at
https://steveicarus.github.io/iverilog/ for more details.

## Credits

Except where otherwise noted, Icarus Verilog, ivl, and ivlpp are
Copyright Stephen Williams. The proper notices are in the head of each
file. However, I have early on received aid in the form of fixes,
Verilog guidance, and especially testing from many people. Testers, in
particular, include a larger community of people interested in a GPL
Verilog for Linux.
