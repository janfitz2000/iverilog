#include "cone_opt.h"
#include "design_ir.h"
#include "emit.h"

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <unistd.h>
#include <vector>
#ifdef _WIN32
#include <process.h>
#include <windows.h>
#else
#include <dlfcn.h>
#include <sys/types.h>
#include <sys/wait.h>
#endif

namespace {

// Path of the file this code generator was loaded from, or "" if unknown.
static std::string module_path() {
#ifdef _WIN32
    HMODULE mod = nullptr;
    if (!GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS |
                                GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                            reinterpret_cast<LPCSTR>(&target_design), &mod)) {
        return "";
    }
    char buf[4096];
    DWORD len = GetModuleFileNameA(mod, buf, sizeof buf);
    if (len == 0 || len >= sizeof buf) return "";
    std::string p(buf, len);
    for (char& c : p) {
        if (c == '\\') c = '/';
    }
    return p;
#else
    Dl_info dli{};
    if (dladdr(reinterpret_cast<const void*>(&target_design), &dli) == 0 || !dli.dli_fname) return "";
    return dli.dli_fname;
#endif
}

static std::string find_runtime_dir(ivl_design_t des) {
    std::string p = module_path();
    size_t slash = p.rfind('/');
    if (slash != std::string::npos) {
        std::string dir = p.substr(0, slash);
        std::string rt_hdr = dir + "/cpp_rt/ivl_rt.hpp";
        if (access(rt_hdr.c_str(), R_OK) == 0) {
            return dir;
        }
    }
    const char* libdir = ivl_design_flag(des, "IVL_CPP_LIBDIR");
    if (libdir && *libdir) return std::string(libdir);
    return ".";
}

static bool flag_is_true(const char* v) {
    if (!v || !*v) return false;
    return std::strcmp(v, "1") == 0 || std::strcmp(v, "true") == 0 || std::strcmp(v, "yes") == 0;
}

#ifdef _WIN32
// _spawnvp() joins the arguments with spaces and the child splits them again,
// so quote each one the way the C runtime's command line parser expects.
static std::string quote_arg(const std::string& s) {
    if (!s.empty() && s.find_first_of(" \t\"") == std::string::npos) return s;
    std::string out = "\"";
    size_t slashes = 0;
    for (char c : s) {
        if (c == '\\') {
            slashes += 1;
            continue;
        }
        // Backslashes are only special in front of a quote.
        out.append(c == '"' ? 2 * slashes + 1 : slashes, '\\');
        slashes = 0;
        out += c;
    }
    out.append(2 * slashes, '\\');
    return out + "\"";
}

static int run_compiler(const std::vector<std::string>& args) {
    std::vector<std::string> quoted;
    for (const auto& s : args) quoted.push_back(quote_arg(s));
    std::vector<const char*> argv;
    for (const auto& s : quoted) argv.push_back(s.c_str());
    argv.push_back(nullptr);

    intptr_t rc = _spawnvp(_P_WAIT, args[0].c_str(), argv.data());
    if (rc == -1) {
        std::fprintf(stderr, "tgt-cpp: cannot run '%s': %s\n", args[0].c_str(), std::strerror(errno));
        return 127;
    }
    return static_cast<int>(rc);
}
#else
static int run_compiler(const std::vector<std::string>& args) {
    std::vector<char*> argv;
    argv.reserve(args.size() + 1);
    for (const auto& s : args) {
        argv.push_back(const_cast<char*>(s.c_str()));
    }
    argv.push_back(nullptr);

    pid_t pid = fork();
    if (pid < 0) {
        std::perror("tgt-cpp: fork");
        return 1;
    }
    if (pid == 0) {
        execvp(argv[0], argv.data());
        std::perror("tgt-cpp: execvp");
        _exit(127);
    }
    int status = 0;
    if (waitpid(pid, &status, 0) < 0) {
        std::perror("tgt-cpp: waitpid");
        return 1;
    }
    if (WIFEXITED(status)) return WEXITSTATUS(status);
    return 1;
}
#endif

static bool is_ftlc_compiler(const std::string& cxx) {
    size_t slash = cxx.find_last_of("/\\");
    std::string base = (slash == std::string::npos) ? cxx : cxx.substr(slash + 1);
    return base == "ftlc" || base == "ftlc.exe" || base.rfind("ftlc-", 0) == 0;
}

} // namespace

extern "C" DLLEXPORT int target_design(ivl_design_t des) {
    const char* out_path_c = ivl_design_flag(des, "-o");
    if (!out_path_c || !*out_path_c) {
        std::fprintf(stderr, "tgt-cpp: error: missing -o output path\n");
        return 1;
    }
    std::string out_path(out_path_c);

    bool emit_only = flag_is_true(ivl_design_flag(des, "emit_only"));
    bool keep_cpp = flag_is_true(ivl_design_flag(des, "keep_cpp"));

    const char* default_cxx_c = ivl_design_flag(des, "IVL_CPP_CXX");
    std::string default_cxx = (default_cxx_c && *default_cxx_c) ? std::string(default_cxx_c) : "g++";
    const char* user_cxx_c = ivl_design_flag(des, "CXX");
    const char* env_cxx_c = std::getenv("IVL_CPP_CXX");
    std::string cxx = (user_cxx_c && *user_cxx_c)
                          ? std::string(user_cxx_c)
                          : ((env_cxx_c && *env_cxx_c) ? std::string(env_cxx_c) : default_cxx);

    const char* opt_c = ivl_design_flag(des, "OPT");
    std::string opt_flag = (opt_c && *opt_c) ? std::string(opt_c) : "-O2";

    const char* have_zlib_c = ivl_design_flag(des, "IVL_CPP_HAVE_ZLIB");
    bool have_zlib = (have_zlib_c && std::strcmp(have_zlib_c, "yes") == 0);
    const char* have_bz2_c = ivl_design_flag(des, "IVL_CPP_HAVE_BZ2");
    bool have_bz2 = (have_bz2_c && std::strcmp(have_bz2_c, "yes") == 0);

    // 1. Build DesignIR & ConeOpt
    tgt_cpp::DesignIR ir;
    if (!ir.build(des)) {
        return ir.errors > 0 ? ir.errors : 1;
    }

    tgt_cpp::ConeOpt opt;
    opt.build(ir);

    // 2. Emit C++ source
    std::string cpp_path = emit_only ? out_path : (out_path + ".cpp");
    FILE* fp = std::fopen(cpp_path.c_str(), "wb");
    if (!fp) {
        std::fprintf(stderr, "tgt-cpp: error: cannot open '%s' for writing\n", cpp_path.c_str());
        return 1;
    }

    tgt_cpp::CodeBuf cb;
    cb.fp = fp;
    cb.indent = 0;

    cb.line("// Generated by Icarus Verilog tgt-cpp AOT backend");
    cb.line("#include \"ivl_rt.hpp\"");
    cb.raw("\n");
    cb.line("struct Sim {");
    cb.indent = 1;

    tgt_cpp::emit_sim_state_and_struct(cb, ir, opt);
    tgt_cpp::emit_funcs_tasks_and_procs(cb, ir, opt);

    std::fclose(fp);

    if (emit_only) {
        return 0;
    }

    // 3. Invoke C++ compiler to build native simulation binary
    std::string rtdir = find_runtime_dir(des);
    std::vector<std::string> cmd;
    if (is_ftlc_compiler(cxx)) {
        // FTLC compiles all sources directly into a static executable (no .a / .gch / -lz).
        cmd.push_back(cxx);
        cmd.push_back(opt_flag);
        cmd.push_back("-Wno-unused-variable");
        cmd.push_back("-Wno-unused-label");
        cmd.push_back("-I" + rtdir + "/cpp_rt");
        cmd.push_back("-DIVL_RT_FTLC=1"); // no LXT/LXT2: they need -lz / -lbz2

        std::string fst_c = rtdir + "/cpp_rt/fst/fstapi.c";
        bool use_fst = ir.has_dumpvars && (access(fst_c.c_str(), R_OK) == 0);
        if (use_fst) {
            cmd.push_back("-Wno-deprecated-declarations");
            cmd.push_back("-DIVL_RT_HAVE_FST=1");
            cmd.push_back("-DIVL_RT_FTLC_NO_ZLIB=1");
            cmd.push_back("-DHAVE_LIBPTHREAD=1");
            cmd.push_back("-DFST_WRITER_PARALLEL=1");
            cmd.push_back("-I" + rtdir + "/cpp_rt/ftlc_zlib");
            cmd.push_back("-I" + rtdir + "/cpp_rt/fst");
        }

        cmd.push_back(cpp_path);
        cmd.push_back(rtdir + "/cpp_rt/ivl_rt.cpp");
        if (use_fst) {
            cmd.push_back(fst_c);
            cmd.push_back(rtdir + "/cpp_rt/fst/lz4.c");
            cmd.push_back(rtdir + "/cpp_rt/fst/fastlz.c");
        }
        cmd.push_back("-o");
        cmd.push_back(out_path);
    } else {
        cmd.push_back(cxx);
        cmd.push_back("-std=c++20");
        cmd.push_back(opt_flag);
        cmd.push_back("-Wno-unused-variable");
        cmd.push_back("-Wno-unused-label");
        cmd.push_back("-I" + rtdir + "/cpp_rt");

        // Use precompiled header when OPT == -O2 and using default compiler and .gch exists.
        // Not with clang (the default compiler also built this file): its precompiled
        // headers refer back to the header in the build tree, which need not exist any more.
#ifdef __clang__
        const bool pch_ok = false;
#else
        const bool pch_ok = true;
#endif
        std::string pch_hdr = rtdir + "/cpp_rt/pch_O2/ivl_rt.hpp";
        std::string pch_gch = pch_hdr + ".gch";
        if (pch_ok && opt_flag == "-O2" && cxx == default_cxx && access(pch_gch.c_str(), R_OK) == 0) {
            cmd.push_back("-include");
            cmd.push_back(pch_hdr);
        }

        cmd.push_back(cpp_path);
        cmd.push_back("-o");
        cmd.push_back(out_path);
        cmd.push_back(rtdir + "/libivl_rt.a");
        if (have_zlib) {
            // libivl_rt.a holds the LXT writer only when both are available
            if (have_bz2) cmd.push_back("-lbz2");
            cmd.push_back("-lz");
        }
        cmd.push_back("-lpthread");
        cmd.push_back("-lm");
#ifdef _WIN32
        // Match the usual 8 MiB; the Windows default is 1 MiB.
        cmd.push_back("-Wl,--stack,8388608");
#endif
    }

    int rc = run_compiler(cmd);
    if (!keep_cpp && rc == 0) {
        std::remove(cpp_path.c_str());
    }
    if (rc != 0) {
        std::fprintf(stderr, "tgt-cpp: error: C++ compilation failed (exit %d); generated source kept at %s\n",
                     rc, cpp_path.c_str());
    }
    return rc;
}

extern "C" DLLEXPORT const char* target_query(const char* key) {
    if (!key) return nullptr;
    if (std::strcmp(key, "version") == 0) {
        return "Icarus Verilog C++ AOT Code Generator (tgt-cpp)";
    }
    if (std::strcmp(key, "supports-width") == 0 || std::strcmp(key, "supports-period") == 0 ||
        std::strcmp(key, "supports-setup") == 0 || std::strcmp(key, "supports-hold") == 0 ||
        std::strcmp(key, "supports-recovery") == 0 || std::strcmp(key, "supports-removal") == 0 ||
        std::strcmp(key, "supports-recrem") == 0 || std::strcmp(key, "supports-setuphold") == 0) {
        return "1";
    }
    return nullptr;
}
