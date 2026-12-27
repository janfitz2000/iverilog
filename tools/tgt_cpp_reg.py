#!/usr/bin/env python3
"""Full regression runner for tgt-cpp against baseline iverilog/vvp.

Runs all non-VPI `normal` tests across:
  - ivtest/regress-vvp.list   (JSON format via ivtest/test_lists.py)
  - ivtest/regress-ivl1.list  (legacy list format)
  - ivtest/regress-vlg.list   (legacy list format)
  - ivtest/regress-sv.list    (legacy list format)
  - ivtest/regress-synth.list (legacy list format, compiled with -S)

Each test is compiled and executed under both candidate (tgt-cpp) and baseline
(iverilog + vvp) inside isolated per-test temporary directories (each containing
its own work/ directory and read-only symlinks to ivtest subdirectories).
"""

import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor, as_completed
import difflib
import json
import os
import re
import subprocess
import sys
import tempfile
import time
import zlib


STATUSES = (
    "PASS",
    "SORRY",
    "IVL_SORRY",
    "WARN_ONLY",
    "COMP_CRASH",
    "COMP_TIMEOUT",
    "CPP_COMP_ERR",
    "SIM_CRASH",
    "SIM_TIMEOUT",
    "MISMATCH",
    "BASE_FAIL",
)

HARD_FAIL_STATUSES = (
    "COMP_CRASH",
    "COMP_TIMEOUT",
    "CPP_COMP_ERR",
    "SIM_CRASH",
    "SIM_TIMEOUT",
    "MISMATCH",
)


def _load_vvp_json_suite(ivtest_dir):
    """Load non-VPI normal tests from ivtest/regress-vvp.list using test_lists.py."""
    if ivtest_dir not in sys.path:
        sys.path.insert(0, ivtest_dir)
    import test_lists  # noqa: PLC0415

    list_path = os.path.join(ivtest_dir, "regress-vvp.list")
    if not os.path.exists(list_path):
        return []

    tests = []
    for item in test_lists.read_lists([list_path]):
        if len(item) < 2:
            continue
        key, rel_json = item[0], item[1]
        json_path = os.path.join(ivtest_dir, rel_json)
        with open(json_path, "rt", encoding="utf-8", errors="replace") as fd:
            spec = json.load(fd)

        if spec.get("type") != "normal":
            continue
        if spec.get("vpi-sources"):
            continue

        ivl_args = list(spec.get("iverilog-args", []))
        ivl_args.append("-D__ICARUS_UNSIZED__")
        vvp_args = list(spec.get("vvp-args", []))
        runtime_args = list(spec.get("vvp-args-extended", []))
        source = os.path.join("ivltests", spec["source"])

        tests.append({
            "suite": "vvp",
            "key": key,
            "full_key": f"vvp:{key}",
            "source": source,
            "iverilog_args": ivl_args,
            "vvp_args": vvp_args,
            "runtime_args": runtime_args,
        })
    return tests


def _read_legacy_lines(path):
    """Read legacy regress-*.list lines, joining backslash-continued lines."""
    logical_lines = []
    buf = ""
    with open(path, "rt", encoding="utf-8", errors="replace") as fd:
        for raw in fd:
            idx = raw.find("#")
            if idx >= 0:
                raw = raw[:idx]
            stripped = raw.rstrip("\r\n")
            if stripped.endswith("\\"):
                buf += stripped[:-1].strip()
                continue
            if buf:
                line = buf + stripped.strip()
                buf = ""
            else:
                line = stripped.strip()
            if line:
                logical_lines.append(line)
    if buf:
        logical_lines.append(buf)
    return logical_lines


def _load_legacy_suite(ivtest_dir, list_name, suite_name, extra_ivl_args=None):
    """Load non-VPI normal tests from a legacy regress-*.list file."""
    list_path = os.path.join(ivtest_dir, list_name)
    if not os.path.exists(list_path):
        return []

    seen = {}
    for line in _read_legacy_lines(list_path):
        tokens = line.split()
        if len(tokens) < 3:
            continue
        key = tokens[0]
        seen[key] = tokens

    tests = []
    for key in sorted(seen.keys()):
        tokens = seen[key]
        type_spec = tokens[1]
        subdir = tokens[2]
        rest = tokens[3:]

        parts = type_spec.split(",")
        if parts[0] != "normal":
            continue

        ivl_args = []
        runtime_args = []
        for opt in parts[1:]:
            opt = opt.strip()
            if not opt:
                continue
            if opt.startswith("+"):
                runtime_args.append(opt)
            else:
                ivl_args.append(opt)

        for tok in rest:
            if tok.startswith(("gold=", "diff=")):
                continue
            # Bare identifier in column 4+ is the top-level module name (-s).
            ivl_args.extend(["-s", tok])

        if extra_ivl_args:
            for arg in extra_ivl_args:
                if arg not in ivl_args:
                    ivl_args.append(arg)

        # Find source file (.v or .sv)
        src_v = os.path.join(subdir, f"{key}.v")
        src_sv = os.path.join(subdir, f"{key}.sv")
        if os.path.exists(os.path.join(ivtest_dir, src_v)):
            source = src_v
        elif os.path.exists(os.path.join(ivtest_dir, src_sv)):
            source = src_sv
        else:
            source = src_v

        tests.append({
            "suite": suite_name,
            "key": key,
            "full_key": f"{suite_name}:{key}",
            "source": source,
            "iverilog_args": ivl_args,
            "vvp_args": [],
            "runtime_args": runtime_args,
        })
    return tests


def collect_tests(ivtest_dir, filter_re=None):
    """Collect all non-VPI normal tests across all 5 suites."""
    all_tests = []
    all_tests.extend(_load_vvp_json_suite(ivtest_dir))
    all_tests.extend(_load_legacy_suite(ivtest_dir, "regress-ivl1.list", "ivl1"))
    all_tests.extend(_load_legacy_suite(ivtest_dir, "regress-vlg.list", "vlg"))
    all_tests.extend(_load_legacy_suite(ivtest_dir, "regress-sv.list", "sv"))
    all_tests.extend(_load_legacy_suite(ivtest_dir, "regress-synth.list", "synth", extra_ivl_args=["-S"]))

    if filter_re is not None:
        pat = re.compile(filter_re)
        all_tests = [
            t for t in all_tests
            if pat.search(t["full_key"]) or pat.search(t["key"])
        ]
    return all_tests


def parse_shard(text):
    """Parse --shard "I/N" (0 <= I < N)."""
    m = re.fullmatch(r"(\d+)/(\d+)", text)
    if not m or not int(m.group(1)) < int(m.group(2)):
        raise argparse.ArgumentTypeError(f"expected I/N with 0 <= I < N, got {text!r}")
    return int(m.group(1)), int(m.group(2))


def shard_tests(tests, index, count):
    """Stable partition by test key, so a key shared by two suites stays together."""
    return [t for t in tests if zlib.crc32(t["key"].encode()) % count == index]


def _prepare_run_dir(run_dir, ivtest_dir):
    """Create isolated work/ dir and read-only symlinks to ivtest source dirs."""
    os.makedirs(os.path.join(run_dir, "work"), exist_ok=True)
    for sub in ("ivltests", "contrib"):
        src = os.path.join(ivtest_dir, sub)
        dst = os.path.join(run_dir, sub)
        if os.path.isdir(src) and not os.path.exists(dst):
            os.symlink(src, dst)


def _run_proc(cmd, cwd, timeout):
    """Run subprocess and return (rc, stdout_str, stderr_str, timed_out)."""
    try:
        res = subprocess.run(
            cmd,
            cwd=cwd,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=timeout,
            check=False,
        )
        out = res.stdout.decode("utf-8", errors="replace")
        err = res.stderr.decode("utf-8", errors="replace")
        return res.returncode, out, err, False
    except subprocess.TimeoutExpired as exc:
        out = (exc.stdout or b"").decode("utf-8", errors="replace")
        err = (exc.stderr or b"").decode("utf-8", errors="replace")
        return None, out, err, True


def _extract_sorry_reason(text):
    """Extract and normalize the first tgt-cpp: sorry: reason for grouping."""
    for line in text.splitlines():
        idx = line.find("tgt-cpp: sorry:")
        if idx >= 0:
            reason = line[idx + len("tgt-cpp: sorry:"):].strip()
            # Collapse specific identifiers/file:line prefixes for cleaner grouping
            return reason or "unspecified"
    return "unspecified"


def _strip_warning_lines(text):
    """Strip WARNING: / VCD warning: lines for warning-only diff detection."""
    kept = []
    for line in text.splitlines():
        s = line.lstrip()
        if s.startswith(("WARNING:", "VCD warning:")):
            continue
        kept.append(line)
    return "\n".join(kept)


def _first_diff_snippet(base_out, cand_out, max_lines=12):
    diff = list(difflib.unified_diff(
        base_out.splitlines(),
        cand_out.splitlines(),
        fromfile="baseline",
        tofile="candidate",
        lineterm="",
        n=1,
    ))
    if len(diff) > max_lines:
        diff = diff[:max_lines] + ["... (truncated)"]
    return "\n".join(diff)


def run_one_test(test, baseline_prefix, candidate_prefix, ivtest_dir, cxx, comp_timeout, sim_timeout):
    """Compile and execute one test under candidate (tgt-cpp) and baseline (vvp)."""
    cand_ivl = os.path.join(candidate_prefix, "bin", "iverilog")
    cand_lib = os.path.join(candidate_prefix, "lib", "ivl")
    base_ivl = os.path.join(baseline_prefix, "bin", "iverilog")
    base_vvp = os.path.join(baseline_prefix, "bin", "vvp")
    base_lib = os.path.join(baseline_prefix, "lib", "ivl")

    t0 = time.monotonic()
    with tempfile.TemporaryDirectory(prefix="tgt_cpp_reg_") as td:
        base_td = os.path.join(td, "base")
        os.makedirs(base_td, exist_ok=True)
        _prepare_run_dir(td, ivtest_dir)
        _prepare_run_dir(base_td, ivtest_dir)

        sim_bin = os.path.join(td, "sim_cpp")
        cand_cmd = [cand_ivl, "-B", cand_lib, "-t", "cpp"]
        if cxx:
            cand_cmd.append(f"-pCXX={cxx}")
        cand_cmd.extend(["-o", sim_bin])
        cand_cmd.extend(test["iverilog_args"])
        cand_cmd.append(test["source"])

        c_rc, c_out, c_err, c_to = _run_proc(cand_cmd, cwd=td, timeout=comp_timeout)
        if c_to:
            return _result(test, "COMP_TIMEOUT", "candidate compile timed out", t0)

        combined_c = c_err + "\n" + c_out
        if c_rc < 0:
            return _result(test, "COMP_CRASH", f"signal {-c_rc}: {c_err.strip()[:300]}", t0)

        if c_rc != 0:
            if "tgt-cpp: sorry:" in combined_c:
                reason = _extract_sorry_reason(combined_c)
                return _result(test, "SORRY", reason, t0)
            if "tgt-cpp: error: C++ compilation failed" in combined_c:
                return _result(test, "CPP_COMP_ERR", c_err.strip()[-400:], t0)
            if "sorry:" in combined_c:
                return _result(test, "IVL_SORRY", combined_c.strip()[:300], t0)

            # Check whether baseline also fails to compile
            base_vvp_out = os.path.join(base_td, "sim.vvp")
            base_cmd = [base_ivl, "-B", base_lib, "-o", base_vvp_out]
            base_cmd.extend(test["iverilog_args"])
            base_cmd.append(test["source"])
            b_rc, b_out, b_err, b_to = _run_proc(base_cmd, cwd=base_td, timeout=comp_timeout)
            if b_to or b_rc != 0:
                if "sorry:" in (b_err + "\n" + b_out):
                    return _result(test, "IVL_SORRY", (b_err + "\n" + b_out).strip()[:300], t0)
                return _result(test, "BASE_FAIL", f"baseline compile failed (rc={b_rc})", t0)
            return _result(test, "COMP_CRASH", f"rc={c_rc}: {c_err.strip()[:300]}", t0)

        # Run candidate binary
        cs_rc, cs_out, cs_err, cs_to = _run_proc(
            [sim_bin] + test["runtime_args"], cwd=td, timeout=sim_timeout
        )
        if cs_to:
            return _result(test, "SIM_TIMEOUT", "candidate simulation timed out", t0)
        if cs_rc < 0:
            return _result(test, "SIM_CRASH", f"signal {-cs_rc}: {cs_err.strip()[:300]}", t0)

        # Compile baseline
        base_vvp_out = os.path.join(base_td, "sim.vvp")
        base_cmd = [base_ivl, "-B", base_lib, "-o", base_vvp_out]
        base_cmd.extend(test["iverilog_args"])
        base_cmd.append(test["source"])
        b_rc, b_out, b_err, b_to = _run_proc(base_cmd, cwd=base_td, timeout=comp_timeout)
        if b_to:
            return _result(test, "BASE_FAIL", "baseline compile timed out", t0)
        if b_rc != 0:
            if "sorry:" in (b_err + "\n" + b_out):
                return _result(test, "IVL_SORRY", (b_err + "\n" + b_out).strip()[:300], t0)
            return _result(test, "BASE_FAIL", f"baseline compile failed (rc={b_rc}): {b_err.strip()[:200]}", t0)

        # Run baseline vvp
        bs_cmd = [base_vvp, "-M-", "-M", base_lib] + test["vvp_args"] + [base_vvp_out] + test["runtime_args"]
        bs_rc, bs_out, bs_err, bs_to = _run_proc(bs_cmd, cwd=base_td, timeout=sim_timeout)
        if bs_to or bs_rc < 0:
            return _result(test, "BASE_FAIL", f"baseline sim failed (rc={bs_rc}, to={bs_to})", t0)

        if cs_rc != bs_rc:
            if cs_rc != 0 and bs_rc == 0:
                return _result(test, "SIM_CRASH", f"cand rc={cs_rc}, base rc=0: {cs_err.strip()[:250]}", t0)
            return _result(test, "MISMATCH", f"exit code mismatch: cand={cs_rc}, base={bs_rc}", t0)

        if cs_out == bs_out:
            return _result(test, "PASS", "", t0)

        if _strip_warning_lines(cs_out) == _strip_warning_lines(bs_out):
            return _result(test, "WARN_ONLY", _first_diff_snippet(bs_out, cs_out, max_lines=6), t0)

        return _result(test, "MISMATCH", _first_diff_snippet(bs_out, cs_out), t0)


def _result(test, status, detail, t0):
    return {
        "suite": test["suite"],
        "key": test["key"],
        "full_key": test["full_key"],
        "source": test["source"],
        "status": status,
        "detail": detail,
        "elapsed_s": round(time.monotonic() - t0, 3),
    }


def print_summary(results, elapsed_total, strict_warnings):
    suites = ["vvp", "ivl1", "vlg", "sv", "synth"]
    by_suite = {s: Counter() for s in suites}
    totals = Counter()
    sorry_reasons = Counter()
    failures = []

    fail_set = set(HARD_FAIL_STATUSES)
    if strict_warnings:
        fail_set.add("WARN_ONLY")

    for r in results:
        st = r["status"]
        totals[st] += 1
        by_suite.setdefault(r["suite"], Counter())[st] += 1
        if st == "SORRY":
            sorry_reasons[r["detail"]] += 1
        if st in fail_set:
            failures.append(r)

    # Summary table
    cols = ["PASS", "SORRY", "IVL_SORRY", "WARN_ONLY", "COMP_CRASH", "COMP_TO", "CPP_ERR", "SIM_CRASH", "SIM_TO", "MISMATCH", "BASE_FAIL"]
    col_keys = list(STATUSES)
    header = f"{'Suite':<8} {'Total':>6} " + " ".join(f"{c:>10}" for c in cols)
    sep = "-" * len(header)
    print("\n" + sep)
    print(header)
    print(sep)
    for s in suites:
        cnt = by_suite.get(s, Counter())
        stotal = sum(cnt.values())
        if stotal == 0:
            continue
        row = f"{s:<8} {stotal:>6} " + " ".join(f"{cnt[k]:>10}" for k in col_keys)
        print(row)
    print(sep)
    grand_total = len(results)
    row = f"{'TOTAL':<8} {grand_total:>6} " + " ".join(f"{totals[k]:>10}" for k in col_keys)
    print(row)
    print(sep)
    print(f"Elapsed: {elapsed_total:.1f}s | Hard failures: {sum(totals[k] for k in HARD_FAIL_STATUSES)}"
          f" | WARN_ONLY: {totals['WARN_ONLY']} (strict={strict_warnings})")

    if sorry_reasons:
        print("\nTop SORRY reasons:")
        for reason, count in sorry_reasons.most_common(20):
            print(f"  {count:>5}  {reason}")

    if failures:
        print(f"\nFailures ({len(failures)}):")
        for f in sorted(failures, key=lambda x: (x["status"], x["full_key"])):
            print(f"  [{f['status']}] {f['full_key']} ({f['source']})")
            if f["detail"]:
                for line in f["detail"].splitlines()[:8]:
                    print(f"      {line}")

    return len(failures) == 0


def main():
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    default_ivtest = os.path.join(repo_root, "ivtest")

    ap = argparse.ArgumentParser(
        description="Full tgt-cpp vs baseline iverilog/vvp regression runner"
    )
    ap.add_argument(
        "--baseline",
        required=True,
        help="Baseline iverilog install prefix",
    )
    ap.add_argument(
        "--candidate",
        required=True,
        help="Candidate iverilog install prefix",
    )
    ap.add_argument(
        "--ivtest-dir",
        default=default_ivtest,
        help="Path to ivtest directory (default: <repo>/ivtest)",
    )
    ap.add_argument(
        "--cxx",
        default=None,
        help="Optional C++ compiler override (-pCXX=..., e.g. g++ or ftlc)",
    )
    ap.add_argument(
        "--jobs",
        type=int,
        default=4,
        help="Number of parallel worker threads (default: 4)",
    )
    ap.add_argument(
        "--filter",
        default=None,
        help="Optional regex filter on test key (matches suite:key or key)",
    )
    ap.add_argument(
        "--shard",
        type=parse_shard,
        default=None,
        metavar="I/N",
        help="Run only shard I of N (0-based), applied after --filter",
    )
    ap.add_argument(
        "--json-out",
        default=None,
        help="Optional path to write full JSON report",
    )
    ap.add_argument(
        "--strict-warnings",
        action="store_true",
        help="Treat WARN_ONLY diffs as failures",
    )
    ap.add_argument(
        "--comp-timeout",
        type=int,
        default=60,
        help="Per-test compile timeout in seconds (default: 60)",
    )
    ap.add_argument(
        "--sim-timeout",
        type=int,
        default=30,
        help="Per-test simulation timeout in seconds (default: 30)",
    )
    args = ap.parse_args()

    ivtest_dir = os.path.abspath(args.ivtest_dir)
    args.baseline = os.path.abspath(args.baseline)
    args.candidate = os.path.abspath(args.candidate)
    tests = collect_tests(ivtest_dir, filter_re=args.filter)
    if args.shard:
        tests = shard_tests(tests, *args.shard)
    if not tests:
        ap.error("no tests selected")
    print(
        f"Running {len(tests)} tests (jobs={args.jobs}, cxx={args.cxx or 'default'}, "
        f"baseline={args.baseline}, candidate={args.candidate})..."
    )

    t_start = time.monotonic()
    results = []
    completed = 0
    with ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        futs = [
            pool.submit(
                run_one_test,
                t,
                args.baseline,
                args.candidate,
                ivtest_dir,
                args.cxx,
                args.comp_timeout,
                args.sim_timeout,
            )
            for t in tests
        ]
        for fut in as_completed(futs):
            res = fut.result()
            results.append(res)
            completed += 1
            if completed % 250 == 0 or completed == len(tests):
                print(f"  progress: {completed}/{len(tests)} ({time.monotonic() - t_start:.1f}s)", flush=True)

    results.sort(key=lambda r: r["full_key"])
    elapsed_total = time.monotonic() - t_start
    ok = print_summary(results, elapsed_total, args.strict_warnings)

    if args.json_out:
        counts = Counter(r["status"] for r in results)
        sorry_counts = Counter(r["detail"] for r in results if r["status"] == "SORRY")
        report = {
            "config": {
                "baseline": args.baseline,
                "candidate": args.candidate,
                "ivtest_dir": ivtest_dir,
                "cxx": args.cxx,
                "jobs": args.jobs,
                "filter": args.filter,
                "shard": "%d/%d" % args.shard if args.shard else None,
                "strict_warnings": args.strict_warnings,
            },
            "elapsed_s": round(elapsed_total, 2),
            "total": len(results),
            "counts": {k: counts[k] for k in STATUSES},
            "top_sorry_reasons": sorry_counts.most_common(30),
            "results": results,
        }
        os.makedirs(os.path.dirname(os.path.abspath(args.json_out)), exist_ok=True)
        with open(args.json_out, "wt", encoding="utf-8") as fd:
            json.dump(report, fd, indent=2)
        print(f"\nWrote JSON report to {args.json_out}")

    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
