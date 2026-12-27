#include "emit.h"

#include <algorithm>
#include <cassert>
#include <cstring>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace tgt_cpp {

namespace {

static std::string pad_expr(const std::string& expr_str, unsigned from_w, unsigned to_w, bool is_signed) {
    if (from_w == to_w) return expr_str;
    return std::string(is_signed ? "ivl_rt::pad_s<" : "ivl_rt::pad_u<") +
           std::to_string(to_w) + ">(" + expr_str + ")";
}

enum class FinishMode {
    VOID_RET,
    TIER1_RET,
};

static void emit_finish_ret(std::ostringstream& os, const std::string& ind, FinishMode fmode) {
    if (fmode == FinishMode::TIER1_RET) {
        os << ind << "st.pc = 0xFFFFFFFFU; return;\n";
    } else {
        os << ind << "return;\n";
    }
}

static bool expr_has_ufunc(ivl_expr_t ex) {
    if (!ex) return false;
    switch (ivl_expr_type(ex)) {
        case IVL_EX_UFUNC:
            return true;
        case IVL_EX_BINARY:
            return expr_has_ufunc(ivl_expr_oper1(ex)) || expr_has_ufunc(ivl_expr_oper2(ex));
        case IVL_EX_UNARY:
            return expr_has_ufunc(ivl_expr_oper1(ex));
        case IVL_EX_TERNARY:
            return expr_has_ufunc(ivl_expr_oper1(ex)) || expr_has_ufunc(ivl_expr_oper2(ex)) ||
                   expr_has_ufunc(ivl_expr_oper3(ex));
        case IVL_EX_SELECT:
            return expr_has_ufunc(ivl_expr_oper1(ex)) || expr_has_ufunc(ivl_expr_oper2(ex));
        case IVL_EX_SIGNAL:
            return expr_has_ufunc(ivl_expr_oper1(ex));
        case IVL_EX_CONCAT:
        case IVL_EX_SFUNC:
            for (unsigned i = 0; i < ivl_expr_parms(ex); ++i) {
                if (expr_has_ufunc(ivl_expr_parm(ex, i))) return true;
            }
            return false;
        default:
            return false;
    }
}

static std::string arr_rd_expr(const DesignIR& ir, const SignalInfo& si) {
    if (si.is_auto) {
        int32_t root = ir.scopes[si.scope_id].auto_root_id;
        return "rd_S" + std::to_string(root) + "->arr_" + std::to_string(si.id);
    }
    return "arr_" + std::to_string(si.id);
}

static std::string arr_wt_expr(const DesignIR& ir, const SignalInfo& si) {
    if (si.is_auto) {
        int32_t root = ir.scopes[si.scope_id].auto_root_id;
        return "wt_S" + std::to_string(root) + "->arr_" + std::to_string(si.id);
    }
    return "arr_" + std::to_string(si.id);
}

// Lines to put before and after a write to a variable array, so that a change
// to a $monitor'ed word is seen even if a later write restores it.
static std::pair<std::string, std::string> arr_mon_hooks(const DesignIR& ir, const SignalInfo& si,
                                                         const std::string& self_prefix) {
    std::string pre, post;
    for (size_t k = 0; k < si.mon_watch.size(); ++k) {
        const MonWatch& w = si.mon_watch[k];
        std::string word = self_prefix + arr_wt_expr(ir, si) + "[" + std::to_string(w.word) + "]";
        std::string old = "_mo" + std::to_string(k);
        pre += "auto " + old + " = " + word + "; ";
        std::string a = old, b = word;
        if (w.width && !si.is_real) {
            std::string sel = "ivl_rt::part_select<" + std::to_string(w.width) + ">(";
            std::string tail = ", " + std::to_string(w.lo) + ", false)";
            a = sel + a + tail;
            b = sel + b + tail;
        }
        std::string same = si.is_real ? "ivl_rt::real_eeq(" + a + ", " + b + ")" : a + ".eeq(" + b + ")";
        post += "if (" + self_prefix + "mon_id == " + std::to_string(w.mon_id) + " && !" + same + ") " +
                self_prefix + "mon_touch(); ";
    }
    return {pre, post};
}

static std::string full_scope_name(ivl_scope_t sc) {
    if (!sc) return "";
    const char* n = ivl_scope_name(sc);
    return n ? std::string(n) : std::string();
}

// Track deferred helper structs/callbacks emitted at Sim class scope
struct ProcEmitGlobal {
    const DesignIR& ir;
    const ConeOpt& opt;

    std::vector<std::string> nba_decls;      // NbaP_<id> structs & nba_cb_<id> callbacks
    std::vector<int32_t> nba64_targets;      // deduplicated canonical nex_ids for push_nba64
    std::unordered_map<int32_t, uint32_t> nba64_index;
    std::vector<std::string> strobe_decls;   // strobe_cb_<id> callbacks
    std::vector<std::string> monitor_decls;  // monitor_cb_<id> callbacks
    std::vector<std::string> fork_decls;     // ForkState & run_fork callbacks

    int next_nba_id = 0;
    int next_strobe_id = 0;
    int next_fork_id = 0;
    int next_tmp_id = 0;
    bool has_nb_trigger = false;
    std::vector<bool> nb_trig_used;

    ProcEmitGlobal(const DesignIR& ir_, const ConeOpt& opt_)
        : ir(ir_), opt(opt_), nb_trig_used(ir_.events.size(), false) {}

    uint32_t get_nba64_chunk(int32_t nex_id) {
        auto it = nba64_index.find(nex_id);
        if (it != nba64_index.end()) return it->second / 512U;
        uint32_t idx = uint32_t(nba64_targets.size());
        nba64_targets.push_back(nex_id);
        nba64_index[nex_id] = idx;
        return idx / 512U;
    }

    std::string tmp(const char* prefix) {
        return std::string(prefix) + std::to_string(next_tmp_id++);
    }
};

// Emit C++ statements to write the double `v` to a real variable or array word
static void emit_real_write(std::ostringstream& os, const std::string& ind,
                            const DesignIR& ir, const ConeOpt& opt, int32_t sid,
                            const std::string& idx_v, const std::string& v, bool bypass_cassign) {
    const SignalInfo& si = ir.sigs[sid];
    if (si.is_array) {
        if (!si.word_nex_ids.empty()) {
            os << ind << "  if (!" << idx_v << ".has_xz()) {\n";
            os << ind << "    switch (ivl_rt::vec4_to_index(" << idx_v << ")) {\n";
            for (size_t k = 0; k < si.word_nex_ids.size(); ++k) {
                int32_t wn = si.word_nex_ids[k];
                if (wn < 0 || ir.nexuses[wn].is_const || ir.nexuses[wn].is_dead) continue;
                os << ind << "    case " << k << ": set_n" << wn << "(" << v << "); break;\n";
            }
            os << ind << "    default: break;\n";
            os << ind << "    }\n";
            os << ind << "  }\n";
        } else {
            os << ind << "  uint64_t _iu = ivl_rt::vec4_to_index(" << idx_v << ");\n";
            os << ind << "  if (!" << idx_v << ".has_xz() && _iu < " << si.array_count << "ULL) {\n";
            auto mon = arr_mon_hooks(ir, si, "");
            os << ind << "    " << mon.first << arr_wt_expr(ir, si) << "[_iu] = " << v << "; " << mon.second << "\n";
            if (!si.is_auto) {
                for (int32_t tid : opt.arr_comb_fanout[sid]) {
                    os << ind << "    mark_comb_dirty(" << tid << ");\n";
                }
            }
            os << ind << "  }\n";
        }
    } else if (si.is_auto) {
        os << ind << "  wt_S" << ir.scopes[si.scope_id].auto_root_id << "->v_" << sid << " = " << v << ";\n";
    } else if (si.nex_id >= 0 && !ir.nexuses[si.nex_id].is_const) {
        if (ir.nexuses[si.nex_id].is_cassigned && !bypass_cassign) {
            os << ind << "  if (!ca_active_" << si.nex_id << ") set_n" << si.nex_id << "(" << v << ");\n";
        } else {
            os << ind << "  set_n" << si.nex_id << "(" << v << ");\n";
        }
    }
}

// Emit a Vec4<W> expression for reading a single lval (used for compound assignments +=, -=, etc.)
static std::string emit_lval_read(const DesignIR& ir, ivl_lval_t lv,
                                  const std::string& idx_var, const std::string& off_var,
                                  int32_t cur_func_scope) {
    ivl_signal_t sig = ivl_lval_sig(lv);
    if (!sig) return vec4_type(ivl_lval_width(lv)) + "::all_x()";
    int32_t sid = ir.sig_id_of(sig);
    const SignalInfo& si = ir.sigs[sid];
    unsigned w = ivl_lval_width(lv);

    std::string base_val;
    if (si.is_array) {
        if (!si.word_nex_ids.empty()) {
            std::ostringstream oss;
            oss << "([&]() -> " << vec4_type(si.width) << " { if (" << idx_var << ".has_xz()) return "
                << vec4_type(si.width) << "::all_x(); switch (ivl_rt::vec4_to_index(" << idx_var << ")) { ";
            for (size_t k = 0; k < si.word_nex_ids.size(); ++k) {
                if (si.word_nex_ids[k] >= 0) {
                    oss << "case " << k << ": return " << nex_read_expr(ir, si.word_nex_ids[k]) << "; ";
                }
            }
            oss << "default: return " << vec4_type(si.width) << "::all_x(); } })()";
            base_val = oss.str();
        } else {
            std::string a = arr_rd_expr(ir, si);
            base_val = "((!" + idx_var + ".has_xz() && ivl_rt::vec4_to_index(" + idx_var + ") < " +
                       std::to_string(si.array_count) + "ULL) ? " + a + "[ivl_rt::vec4_to_index(" + idx_var + ")] : " +
                       vec4_type(si.width) + "::all_x())";
        }
    } else {
        base_val = sig_read_expr(ir, sid, cur_func_scope);
    }

    ivl_expr_t part_ex = ivl_lval_part_off(lv);
    if (!part_ex) {
        return (w == si.width) ? base_val : ("ivl_rt::slice<0, " + std::to_string(w) + ">(" + base_val + ")");
    }
    uint64_t coff = 0;
    if (!ivl_expr_signed(part_ex) && extract_const_u64(part_ex, coff) && coff < 65536) {
        return "ivl_rt::slice<" + std::to_string(coff) + ", " + std::to_string(w) + ">(" + base_val + ")";
    }
    bool osgn = (ivl_expr_signed(part_ex) != 0);
    return "ivl_rt::part_select<" + std::to_string(w) + ">(" + base_val + ", ivl_rt::vec4_to_part_off(" +
           off_var + ", " + (osgn ? "true" : "false") + "), " + off_var + ".has_xz())";
}

static void emit_sig_write(std::ostringstream& os, const std::string& ind,
                           const DesignIR& ir, const ConeOpt& opt,
                           ivl_signal_t sig, unsigned w, ivl_expr_t part_ex, bool bool_lval,
                           const std::string& val_expr,
                           const std::string& idx_var, const std::string& off_var,
                           const std::string& self_prefix, bool bypass_cassign);

// Emit C++ statements to write `val_expr` (of type Vec4<w>) to a single lval `lv`
static void emit_lval_write(std::ostringstream& os, const std::string& ind,
                            const DesignIR& ir, const ConeOpt& opt,
                            ivl_lval_t lv, const std::string& val_expr,
                            const std::string& idx_var, const std::string& off_var,
                            const std::string& self_prefix, bool bypass_cassign = false) {
    ivl_signal_t sig = ivl_lval_sig(lv);
    if (!sig) return;
    emit_sig_write(os, ind, ir, opt, sig, ivl_lval_width(lv), ivl_lval_part_off(lv),
                   ivl_lval_data_type(lv) == IVL_VT_BOOL, val_expr, idx_var, off_var,
                   self_prefix, bypass_cassign);
}

static void emit_sig_write(std::ostringstream& os, const std::string& ind,
                           const DesignIR& ir, const ConeOpt& opt,
                           ivl_signal_t sig, unsigned w, ivl_expr_t part_ex, bool bool_lval,
                           const std::string& val_expr,
                           const std::string& idx_var, const std::string& off_var,
                           const std::string& self_prefix, bool bypass_cassign) {
    int32_t sid = ir.sig_id_of(sig);
    const SignalInfo& si = ir.sigs[sid];

    std::string v = val_expr;
    if (bool_lval || si.is_bool) {
        v = "(" + v + ").cast_bool()";
    }

    if (si.is_array) {
        if (!si.word_nex_ids.empty()) {
            os << ind << "if (!" << idx_var << ".has_xz()) {\n";
            os << ind << "  switch (ivl_rt::vec4_to_index(" << idx_var << ")) {\n";
            for (size_t k = 0; k < si.word_nex_ids.size(); ++k) {
                int32_t wn = si.word_nex_ids[k];
                if (wn < 0 || ir.nexuses[wn].is_const || ir.nexuses[wn].is_dead ||
                    ir.nexuses[wn].is_inlined || ir.nexuses[wn].fg1_internal) continue;
                os << ind << "  case " << k << ": ";
                if (part_ex || w != si.width) {
                    const NexInfo& wnx = ir.nexuses[wn];
                    std::string cur_rd = self_prefix + (wnx.is_forced ? ("unf_" + std::to_string(wn)) : ("n" + std::to_string(wn)));
                    os << "{ auto _cur = " << cur_rd << "; ";
                    if (part_ex) {
                        uint64_t coff = 0;
                        if (!ivl_expr_signed(part_ex) && extract_const_u64(part_ex, coff) && coff < 65536) {
                            os << "ivl_rt::set_slice<" << coff << ", " << w << ">(_cur, " << v << "); ";
                        } else {
                            bool osgn = (ivl_expr_signed(part_ex) != 0);
                            os << "ivl_rt::part_assign<" << w << ">(_cur, ivl_rt::vec4_to_part_off("
                               << off_var << ", " << (osgn ? "true" : "false") << "), " << off_var << ".has_xz(), " << v << "); ";
                        }
                    } else {
                        os << "ivl_rt::set_slice<0, " << w << ">(_cur, " << v << "); ";
                    }
                    os << self_prefix << "set_n" << wn << "(_cur); } break;\n";
                } else {
                    os << self_prefix << "set_n" << wn << "(" << v << "); break;\n";
                }
            }
            os << ind << "  default: break;\n";
            os << ind << "  }\n";
            os << ind << "}\n";
            return;
        }
        std::string a = self_prefix + arr_wt_expr(ir, si);
        os << ind << "if (!" << idx_var << ".has_xz() && ivl_rt::vec4_to_index(" << idx_var << ") < " << si.array_count << "ULL) {\n";
        os << ind << "  uint64_t _iu = ivl_rt::vec4_to_index(" << idx_var << ");\n";
        auto mon = arr_mon_hooks(ir, si, self_prefix);
        if (!mon.first.empty()) os << ind << "  " << mon.first << "\n";
        if (part_ex) {
            uint64_t coff = 0;
            if (!ivl_expr_signed(part_ex) && extract_const_u64(part_ex, coff) && coff < 65536) {
                os << ind << "  ivl_rt::set_slice<" << coff << ", " << w << ">(" << a << "[_iu], " << v << ");\n";
            } else {
                bool osgn = (ivl_expr_signed(part_ex) != 0);
                os << ind << "  ivl_rt::part_assign<" << w << ">(" << a << "[_iu], ivl_rt::vec4_to_part_off("
                   << off_var << ", " << (osgn ? "true" : "false") << "), " << off_var << ".has_xz(), " << v << ");\n";
            }
        } else if (w != si.width) {
            os << ind << "  " << a << "[_iu] = ivl_rt::pad_u<" << si.width << ">(" << v << ");\n";
        } else {
            os << ind << "  " << a << "[_iu] = " << v << ";\n";
        }
        if (!mon.second.empty()) os << ind << "  " << mon.second << "\n";
        if (!si.is_auto) {
            for (int32_t tid : opt.arr_comb_fanout[sid]) {
                os << ind << "  " << self_prefix << "mark_comb_dirty(" << tid << ");\n";
            }
        }
        os << ind << "}\n";
        return;
    }

    if (si.is_auto) {
        int32_t root = ir.scopes[si.scope_id].auto_root_id;
        std::string dst = self_prefix + "wt_S" + std::to_string(root) + "->v_" + std::to_string(sid);
        if (part_ex) {
            uint64_t coff = 0;
            if (!ivl_expr_signed(part_ex) && extract_const_u64(part_ex, coff) && coff < 65536) {
                os << ind << "ivl_rt::set_slice<" << coff << ", " << w << ">(" << dst << ", " << v << ");\n";
            } else {
                bool osgn = (ivl_expr_signed(part_ex) != 0);
                os << ind << "ivl_rt::part_assign<" << w << ">(" << dst << ", ivl_rt::vec4_to_part_off("
                   << off_var << ", " << (osgn ? "true" : "false") << "), " << off_var << ".has_xz(), " << v << ");\n";
            }
        } else if (w != si.width) {
            os << ind << dst << " = ivl_rt::pad_u<" << si.width << ">(" << v << ");\n";
        } else {
            os << ind << dst << " = " << v << ";\n";
        }
        return;
    }

    if (si.nex_id < 0) return;
    const NexInfo& nx = ir.nexuses[si.nex_id];
    if (nx.is_const) return;

    std::string ca_guard = (nx.is_cassigned && !bypass_cassign)
        ? ("if (!" + self_prefix + "ca_active_" + std::to_string(si.nex_id) + ") ")
        : "";
    if (part_ex || w != si.width) {
        std::string cur_rd = self_prefix + (nx.is_forced ? ("unf_" + std::to_string(si.nex_id))
                                                         : ("n" + std::to_string(si.nex_id)));
        os << ind << ca_guard << "{ auto _cur = " << cur_rd << "; ";
        if (part_ex) {
            uint64_t coff = 0;
            if (!ivl_expr_signed(part_ex) && extract_const_u64(part_ex, coff) && coff < 65536) {
                os << "ivl_rt::set_slice<" << coff << ", " << w << ">(_cur, " << v << "); ";
            } else {
                bool osgn = (ivl_expr_signed(part_ex) != 0);
                os << "ivl_rt::part_assign<" << w << ">(_cur, ivl_rt::vec4_to_part_off("
                   << off_var << ", " << (osgn ? "true" : "false") << "), " << off_var << ".has_xz(), " << v << "); ";
            }
        } else {
            os << "ivl_rt::set_slice<0, " << w << ">(_cur, " << v << "); ";
        }
        os << self_prefix << "set_n" << si.nex_id << "(_cur); }\n";
    } else {
        os << ind << ca_guard << self_prefix << "set_n" << si.nex_id << "(" << v << ");\n";
    }
}

// True if vvp hands this system task argument to VPI as a signal handle, which
// is read at call time, after all other arguments have been evaluated.
static bool is_vpi_handle_arg(ivl_expr_t p) {
    if (!p) return false;
    if (ivl_expr_type(p) == IVL_EX_SIGNAL) {
        ivl_signal_t sig = ivl_expr_signal(p);
        ivl_scope_t sc = ivl_signal_scope(sig);
        if (ivl_scope_type(sc) == IVL_SCT_FUNCTION &&
            std::strcmp(ivl_signal_basename(sig), ivl_scope_basename(sc)) == 0) return false;
        if (ivl_expr_signed(p) != ivl_signal_signed(sig)) return false;
        ivl_expr_t idx = ivl_expr_oper1(p);
        return !idx || ivl_expr_type(idx) == IVL_EX_NUMBER || is_vpi_handle_arg(idx);
    }
    if (ivl_expr_type(p) == IVL_EX_SELECT) {
        ivl_expr_t sub = ivl_expr_oper1(p);
        ivl_expr_t base = ivl_expr_oper2(p);
        if (!base || ivl_expr_signed(p) || ivl_expr_type(sub) != IVL_EX_SIGNAL) return false;
        ivl_expr_t word = ivl_expr_oper1(sub);
        if (word) return ivl_expr_type(word) == IVL_EX_NUMBER && ivl_expr_type(base) == IVL_EX_NUMBER;
        return ivl_expr_type(base) == IVL_EX_NUMBER || is_vpi_handle_arg(base);
    }
    return false;
}

// The runtime warning for an unmatched unique/priority case without a
// default, or "" if the statement needs none.
static std::string case_warning(const DesignIR& ir, ivl_statement_t st,
                                int32_t scope_id, const char* now) {
    ivl_case_quality_t qual = ivl_stmt_case_quality(st);
    if (ivl_statement_type(st) == IVL_ST_CASER || scope_id < 0 ||
        (qual != IVL_CASE_QUALITY_UNIQUE && qual != IVL_CASE_QUALITY_PRIORITY))
        return "";
    return std::string("ivl_rt::warn_unhandled_case(\"") + escape_c_string(ivl_stmt_file(st)) +
           "\", " + std::to_string(ivl_stmt_lineno(st)) + "U, " + now + ", \"" +
           escape_c_string(full_scope_name(ir.scopes[scope_id].scope).c_str()) + "\");";
}

// Emit arguments array + format_display call for $display/$write/$strobe/$monitor
static void emit_format_call(std::ostringstream& os, const std::string& ind,
                             const DesignIR& ir, ivl_statement_t st,
                             int32_t cur_scope_id, int32_t cur_func_scope,
                             char def_fmt, bool newline, const std::string& self_prefix) {
    unsigned np = ivl_stmt_parm_count(st);
    int units = (cur_scope_id >= 0) ? ivl_scope_time_units(ir.scopes[cur_scope_id].scope) : ir.time_precision;
    int scope_prec = (cur_scope_id >= 0) ? ivl_scope_time_precision(ir.scopes[cur_scope_id].scope) : ir.time_precision;
    std::string sc_name = (cur_scope_id >= 0) ? escape_c_string(full_scope_name(ir.scopes[cur_scope_id].scope).c_str()) : "";
    // Task name and source location, for format warnings.
    std::string where = std::string("\"") + ivl_stmt_name(st) + "\", \"" +
                        escape_c_string(ivl_stmt_file(st)) + "\", " +
                        std::to_string(ivl_stmt_lineno(st)) + "U";

    os << ind << "{\n";
    if (np == 0) {
        os << ind << "  ivl_rt::format_display('" << def_fmt << "', " << (newline ? "true" : "false")
           << ", \"" << sc_name << "\", " << units << ", " << scope_prec << ", " << ir.time_precision << ", " << where << ", nullptr, 0);\n";
        os << ind << "}\n";
        return;
    }

    std::vector<char> arg_spec = fmt_arg_specs(st);

    // Evaluate vector arguments into locals so pointers inside FmtArg stay valid
    std::vector<ivl_expr_t> ops;
    for (unsigned i = 0; i < np; ++i) ops.push_back(ivl_stmt_parm(st, i));
    bool ordered = needs_ordering(ops);
    std::vector<unsigned> eval_order;
    for (unsigned i = 0; i < np; ++i) {
        if (!ordered || !is_vpi_handle_arg(ops[i])) eval_order.push_back(i);
    }
    for (unsigned i = 0; i < np; ++i) {
        if (ordered && is_vpi_handle_arg(ops[i])) eval_order.push_back(i);
    }

    std::vector<std::string> arg_inits(np);
    for (unsigned i : eval_order) {
        ivl_expr_t p = ivl_stmt_parm(st, i);
        if (!p) {
            arg_inits[i] = ("ivl_rt::make_str_arg(\" \")");
            continue;
        }
        // Vector nets: a whole net, array word or constant part select.
        if (arg_spec[i] == 'v' && ivl_expr_width(p) > 1) {
            ivl_expr_t sub = p;
            uint64_t base = 0, word = 0;
            if (ivl_expr_type(p) == IVL_EX_SELECT && ivl_expr_oper2(p) &&
                extract_const_u64(ivl_expr_oper2(p), base) && base < 65536 &&
                !(ivl_expr_signed(ivl_expr_oper2(p)) &&
                  (base >> (ivl_expr_width(ivl_expr_oper2(p)) - 1)) != 0)) {
                sub = ivl_expr_oper1(p);
            }
            if (sub && ivl_expr_type(sub) == IVL_EX_SIGNAL) {
                int32_t sid = ir.sig_id_of(ivl_expr_signal(sub));
                if (sid >= 0 && !ir.sigs[sid].is_auto) {
                    const SignalInfo& si = ir.sigs[sid];
                    int32_t nex = si.is_array ? -1 : si.nex_id;
                    if (si.is_array && ivl_expr_oper1(sub) && extract_const_u64(ivl_expr_oper1(sub), word) &&
                        word < si.word_nex_ids.size()) {
                        nex = si.word_nex_ids[word];
                    }
                    if (nex >= 0 && ir.nexuses[nex].store_vec8 && base + ivl_expr_width(p) <= si.width) {
                        arg_inits[i] = ("ivl_rt::make_strength_vec_arg(" + self_prefix + "s8_" +
                                            std::to_string(nex) + ".s + " + std::to_string(base) + ", " +
                                            std::to_string(ivl_expr_width(p)) + "U)");
                        continue;
                    }
                }
            }
        }
        if (arg_spec[i] == 'v' && ivl_expr_width(p) == 1 && ivl_expr_value(p) != IVL_VT_REAL) {
            std::string s8_expr;
            if (ivl_expr_type(p) == IVL_EX_SIGNAL) {
                int32_t sid = ir.sig_id_of(ivl_expr_signal(p));
                if (sid >= 0) {
                    const SignalInfo& si = ir.sigs[sid];
                    if (!si.is_array && !si.is_auto && si.nex_id >= 0 && ir.nexuses[si.nex_id].store_vec8) {
                        s8_expr = self_prefix + "s8_" + std::to_string(si.nex_id) + ".s[0]";
                    } else if (si.is_array && !si.word_nex_ids.empty()) {
                        ivl_expr_t idx_ex = ivl_expr_oper1(p);
                        uint64_t cidx = 0;
                        if (extract_const_u64(idx_ex, cidx) && cidx < si.word_nex_ids.size()) {
                            int32_t wn = si.word_nex_ids[cidx];
                            if (wn >= 0 && ir.nexuses[wn].store_vec8) {
                                s8_expr = self_prefix + "s8_" + std::to_string(wn) + ".s[0]";
                            }
                        } else {
                            bool any_v8 = false;
                            for (int32_t wn : si.word_nex_ids) {
                                if (wn >= 0 && ir.nexuses[wn].store_vec8) { any_v8 = true; break; }
                            }
                            if (any_v8) {
                                std::string ie = emit_expr_vec4(ir, idx_ex, cur_scope_id, cur_func_scope);
                                std::ostringstream oss;
                                oss << "([&]() -> uint8_t { auto _i = " << ie
                                    << "; if (_i.has_xz()) return ivl_rt::make_scalar8(ivl_rt::BIT4_X, 6, 6); switch (ivl_rt::vec4_to_index(_i)) { ";
                                for (size_t k = 0; k < si.word_nex_ids.size(); ++k) {
                                    int32_t wn = si.word_nex_ids[k];
                                    if (wn >= 0) {
                                        if (ir.nexuses[wn].store_vec8) {
                                            oss << "case " << k << ": return " << self_prefix << "s8_" << wn << ".s[0]; ";
                                        } else {
                                            oss << "case " << k << ": return ivl_rt::make_scalar8((" << nex_read_expr(ir, wn) << ").bit0(), 6, 6); ";
                                        }
                                    }
                                }
                                oss << "default: return ivl_rt::make_scalar8(ivl_rt::BIT4_X, 6, 6); } })()";
                                s8_expr = oss.str();
                            }
                        }
                    }
                }
            } else if (ivl_expr_type(p) == IVL_EX_SELECT && ivl_expr_oper2(p)) {
                ivl_expr_t sub = ivl_expr_oper1(p);
                ivl_expr_t base = ivl_expr_oper2(p);
                if (sub && ivl_expr_type(sub) == IVL_EX_SIGNAL && !ivl_expr_oper1(sub)) {
                    int32_t sid = ir.sig_id_of(ivl_expr_signal(sub));
                    if (sid >= 0) {
                        const SignalInfo& si = ir.sigs[sid];
                        if (!si.is_array && !si.is_auto && si.nex_id >= 0 && ir.nexuses[si.nex_id].store_vec8) {
                            uint64_t cbase = 0;
                            if (!ivl_expr_signed(base) && extract_const_u64(base, cbase) && cbase < si.width) {
                                s8_expr = self_prefix + "s8_" + std::to_string(si.nex_id) + ".s[" + std::to_string(cbase) + "]";
                            } else {
                                std::string be = emit_expr_vec4(ir, base, cur_scope_id, cur_func_scope);
                                bool bsgn = (ivl_expr_signed(base) != 0);
                                s8_expr = "([&]() -> uint8_t { auto _b = " + be +
                                          "; int64_t _o = ivl_rt::vec4_to_part_off(_b, " + (bsgn ? "true" : "false") +
                                          "); if (_b.has_xz() || _o < 0 || uint64_t(_o) >= " + std::to_string(si.width) +
                                          "ULL) return ivl_rt::make_scalar8(ivl_rt::BIT4_X, 6, 6); return " +
                                          self_prefix + "s8_" + std::to_string(si.nex_id) + ".s[_o]; })()";
                            }
                        }
                    }
                }
            }
            if (!s8_expr.empty()) {
                arg_inits[i] = ("ivl_rt::make_strength_arg(" + s8_expr + ")");
                continue;
            }
        }
        if (ivl_expr_type(p) == IVL_EX_STRING) {
            std::string raw = unescape_ivl_string(ivl_expr_string(p));
            std::string s = escape_c_string_len(raw);
            if (raw.find('\0') != std::string::npos) {
                arg_inits[i] = ("ivl_rt::make_str_arg_len(\"" + s + "\", " + std::to_string(raw.size()) + "U)");
            } else {
                arg_inits[i] = ("ivl_rt::make_str_arg(\"" + s + "\")");
            }
        } else if (ivl_expr_type(p) == IVL_EX_SFUNC && std::strcmp(ivl_expr_name(p), "$time") == 0) {
            arg_inits[i] = ("ivl_rt::make_time_arg(ivl_rt::scale_time_u64(" + self_prefix + "sched.now, " +
                                std::to_string(units) + ", " + std::to_string(ir.time_precision) + "))");
        } else if (ivl_expr_type(p) == IVL_EX_SFUNC && std::strcmp(ivl_expr_name(p), "$stime") == 0) {
            arg_inits[i] = ("ivl_rt::make_stime_arg(ivl_rt::scale_time_u64(" + self_prefix + "sched.now, " +
                                std::to_string(units) + ", " + std::to_string(ir.time_precision) + "))");
        } else if (ivl_expr_type(p) == IVL_EX_SFUNC && std::strcmp(ivl_expr_name(p), "$simtime") == 0) {
            arg_inits[i] = ("ivl_rt::make_time_arg(" + self_prefix + "sched.now)");
        } else if (ivl_expr_type(p) == IVL_EX_SFUNC && std::strcmp(ivl_expr_name(p), "$realtime") == 0) {
            std::string rv = emit_expr_real(ir, p, cur_scope_id, cur_func_scope);
            arg_inits[i] = ("ivl_rt::make_realtime_arg(" + rv + ")");
        } else if (ivl_expr_value(p) == IVL_VT_REAL) {
            std::string rv = emit_expr_real(ir, p, cur_scope_id, cur_func_scope);
            if (ordered) {
                std::string vname = "_fa" + std::to_string(i);
                os << ind << "  double " << vname << " = " << rv << ";\n";
                rv = vname;
            }
            arg_inits[i] = ("ivl_rt::make_real_arg(" + rv + ")");
        } else {
            std::string vv = emit_expr_vec4(ir, p, cur_scope_id, cur_func_scope);
            std::string vname = "_fa" + std::to_string(i);
            os << ind << "  auto " << vname << " = " << vv << ";\n";
            arg_inits[i] = ("ivl_rt::make_arg(" + vname + ", " + (ivl_expr_signed(p) ? "true" : "false") + ")");
        }
    }
    os << ind << "  ivl_rt::FmtArg _fargs[" << np << "] = {\n";
    for (unsigned i = 0; i < np; ++i) {
        os << ind << "    " << arg_inits[i] << (i + 1 < np ? "," : "") << "\n";
    }
    os << ind << "  };\n";
    os << ind << "  ivl_rt::format_display('" << def_fmt << "', " << (newline ? "true" : "false")
       << ", \"" << sc_name << "\", " << units << ", " << scope_prec << ", " << ir.time_precision << ", " << where << ", _fargs, " << np << ");\n";
    os << ind << "}\n";
}

// The optimizer results, for function copy-out code emitted from expressions.
static const ConeOpt* copy_out_opt = nullptr;

// Forward declaration for non-suspending statement emitter
static void emit_nonsuspend_stmt(std::ostringstream& os, const std::string& ind,
                                 ProcEmitGlobal& g, ivl_statement_t st,
                                 int32_t cur_scope_id, int32_t cur_func_scope,
                                 FinishMode fmode = FinishMode::VOID_RET,
                                 const std::string& cont_lbl = "");

// True if `st` assigns a whole unpacked array (checked to be a plain copy).
static bool is_array_copy(ivl_statement_t st) {
    ivl_lval_t lv = ivl_stmt_lval(st, 0);
    ivl_signal_t sig = ivl_lval_sig(lv);
    return sig && ivl_signal_dimensions(sig) > 0 && !ivl_lval_idx(lv);
}

// Source words of an unpacked array copy, in destination word order. Words
// correspond left to right in each dimension (IEEE 1800 7.6).
static std::vector<unsigned> array_copy_map(ivl_signal_t dst, ivl_signal_t src, unsigned count) {
    std::vector<unsigned> map(count);
    for (unsigned k = 0; k < count; ++k) {
        unsigned rest = k, stride = 1, word = 0;
        for (unsigned dim = ivl_signal_dimensions(dst); dim > 0; --dim) {
            int dm = ivl_signal_array_msb(dst, dim - 1), dl = ivl_signal_array_lsb(dst, dim - 1);
            int sm = ivl_signal_array_msb(src, dim - 1), sl = ivl_signal_array_lsb(src, dim - 1);
            unsigned width = unsigned(std::abs(dm - dl)) + 1;
            unsigned off = rest % width;
            rest /= width;
            if ((dm < dl) != (sm < sl)) off = width - 1 - off;
            word += off * stride;
            stride *= width;
        }
        map[k] = word;
    }
    return map;
}

static std::string array_word_read(const DesignIR& ir, const SignalInfo& si, unsigned k) {
    if (si.word_nex_ids.empty()) return arr_rd_expr(ir, si) + "[" + std::to_string(k) + "]";
    if (si.word_nex_ids[k] >= 0) return nex_read_expr(ir, si.word_nex_ids[k]);
    return si.is_real ? std::string("0.0") : vec4_type(si.width) + "::all_x()";
}

// Write every word of array `dst`. `val(k)` is the value of word k, and
// `loop_val` that of word `_k` if the words can be copied in a loop.
template <class Val>
static void emit_array_write(std::ostringstream& os, const std::string& ind,
                             const DesignIR& ir, const ConeOpt& opt, const SignalInfo& dst,
                             Val val, const std::string& loop_val, const std::string& self_prefix) {
    if (!dst.word_nex_ids.empty()) {
        for (unsigned k = 0; k < dst.array_count; ++k) {
            int32_t wn = dst.word_nex_ids[k];
            if (wn < 0 || ir.nexuses[wn].is_const || ir.nexuses[wn].is_dead ||
                ir.nexuses[wn].is_inlined || ir.nexuses[wn].fg1_internal) continue;
            os << ind << self_prefix << "set_n" << wn << "(" << val(k) << ");\n";
        }
        return;
    }
    std::string a = self_prefix + arr_wt_expr(ir, dst);
    auto mon = arr_mon_hooks(ir, dst, self_prefix);
    if (!mon.first.empty()) os << ind << mon.first << "\n";
    if (!loop_val.empty()) {
        os << ind << "for (unsigned _k = 0; _k < " << dst.array_count << "U; ++_k) " << a << "[_k] = " << loop_val << ";\n";
    } else {
        for (unsigned k = 0; k < dst.array_count; ++k) os << ind << a << "[" << k << "] = " << val(k) << ";\n";
    }
    if (!mon.second.empty()) os << ind << mon.second << "\n";
    if (!dst.is_auto) {
        for (int32_t tid : opt.arr_comb_fanout[dst.id]) os << ind << self_prefix << "mark_comb_dirty(" << tid << ");\n";
    }
}

// Emit a blocking whole unpacked array copy.
static void emit_array_copy(std::ostringstream& os, const std::string& ind,
                            const DesignIR& ir, const ConeOpt& opt, ivl_statement_t st) {
    ivl_signal_t dsig = ivl_lval_sig(ivl_stmt_lval(st, 0));
    ivl_signal_t ssig = ivl_expr_signal(ivl_stmt_rval(st));
    const SignalInfo& dst = ir.sigs[ir.sig_id_of(dsig)];
    const SignalInfo& src = ir.sigs[ir.sig_id_of(ssig)];
    std::vector<unsigned> map = array_copy_map(dsig, ssig, dst.array_count);
    bool to_bool = dst.is_bool && !src.is_bool;
    bool in_order = src.word_nex_ids.empty();
    for (unsigned k = 0; k < dst.array_count; ++k) in_order = in_order && map[k] == k;
    auto val = [&](unsigned k) {
        std::string v = array_word_read(ir, src, map[k]);
        return to_bool ? "(" + v + ").cast_bool()" : v;
    };
    std::string loop_val;
    if (in_order) {
        loop_val = arr_rd_expr(ir, src) + "[_k]";
        if (to_bool) loop_val = "(" + loop_val + ").cast_bool()";
    }
    os << ind << "{\n";
    emit_array_write(os, ind + "  ", ir, opt, dst, val, loop_val, "");
    os << ind << "}\n";
}

// Emit IVL_ST_ASSIGN (always non-suspending)
static void emit_stmt_assign(std::ostringstream& os, const std::string& ind,
                             ProcEmitGlobal& g, ivl_statement_t st,
                             int32_t cur_scope_id, int32_t cur_func_scope,
                             bool bypass_cassign = false,
                             FinishMode fmode = FinishMode::VOID_RET) {
    const DesignIR& ir = g.ir;
    unsigned nlvals = ivl_stmt_lvals(st);
    if (nlvals == 0) return;

    if (is_array_copy(st)) {
        emit_array_copy(os, ind, ir, g.opt, st);
        return;
    }

    ivl_expr_t rval = ivl_stmt_rval(st);
    char op = (ivl_statement_type(st) == IVL_ST_ASSIGN) ? ivl_stmt_opcode(st) : 0;
    bool check_fin = expr_has_ufunc(rval);

    // Real single-lval assignment
    if (nlvals == 1 && ivl_lval_data_type(ivl_stmt_lval(st, 0)) == IVL_VT_REAL) {
        ivl_lval_t lv = ivl_stmt_lval(st, 0);
        ivl_signal_t sig = ivl_lval_sig(lv);
        if (!sig) return;
        int32_t sid = ir.sig_id_of(sig);
        const SignalInfo& si = ir.sigs[sid];
        std::string rv = emit_expr_real(ir, rval, cur_scope_id, cur_func_scope);

        os << ind << "{\n";
        std::string idx_v;
        bool rval_first = si.is_array && op == 0 &&
                          (expr_has_side_effect(rval) || expr_has_side_effect(ivl_lval_idx(lv)));
        if (rval_first) os << ind << "  double _rv = " << rv << ";\n";
        if (si.is_array) {
            idx_v = "_ai0";
            os << ind << "  auto " << idx_v << " = " << emit_expr_vec4(ir, ivl_lval_idx(lv), cur_scope_id, cur_func_scope) << ";\n";
        }
        std::string cur_v;
        if (op != 0) {
            if (si.is_array) {
                if (!si.word_nex_ids.empty()) {
                    std::ostringstream oss;
                    oss << "([&]() -> double { if (" << idx_v << ".has_xz()) return 0.0; switch (ivl_rt::vec4_to_index(" << idx_v << ")) { ";
                    for (size_t k = 0; k < si.word_nex_ids.size(); ++k) {
                        if (si.word_nex_ids[k] >= 0) oss << "case " << k << ": return " << nex_read_expr(ir, si.word_nex_ids[k]) << "; ";
                    }
                    oss << "default: return 0.0; } })()";
                    cur_v = oss.str();
                } else {
                    cur_v = "((!" + idx_v + ".has_xz() && ivl_rt::vec4_to_index(" + idx_v + ") < " + std::to_string(si.array_count) +
                            "ULL) ? " + arr_rd_expr(ir, si) + "[ivl_rt::vec4_to_index(" + idx_v + ")] : 0.0)";
                }
            } else {
                cur_v = sig_read_expr(ir, sid, cur_func_scope);
            }
            if (expr_has_side_effect(rval)) {
                os << ind << "  double _cur_lv = " << cur_v << ";\n";
                cur_v = "_cur_lv";
            }
            if (op == '+') rv = "((" + cur_v + ") + (" + rv + "))";
            else if (op == '-') rv = "((" + cur_v + ") - (" + rv + "))";
            else if (op == '*') rv = "((" + cur_v + ") * (" + rv + "))";
            else if (op == '/') rv = "((" + cur_v + ") / (" + rv + "))";
            else if (op == '%') rv = "std::fmod(" + cur_v + ", " + rv + ")";
            else if (op == 'p') rv = "std::pow(" + cur_v + ", " + rv + ")";
        }
        if (!rval_first) os << ind << "  double _rv = " << rv << ";\n";
        if (check_fin) {
            os << ind << "  if (__builtin_expect(sched.proc_abort, 0)) { ";
            if (fmode == FinishMode::TIER1_RET) os << "st.pc = 0xFFFFFFFFU; return; }\n";
            else os << "return; }\n";
        }
        emit_real_write(os, ind, ir, g.opt, sid, idx_v, "_rv", bypass_cassign);
        os << ind << "}\n";
        return;
    }

    // Vector assignment (possibly multi-lval, LSB-first!)
    unsigned lw = ivl_stmt_lwidth(st);
    if (lw == 0) lw = 1;

    os << ind << "{\n";
    // Pre-evaluate dynamic array indices & dynamic part offsets
    std::vector<std::string> idx_vars(nlvals), off_vars(nlvals);
    bool idx_effect = false;
    for (unsigned i = 0; i < nlvals; ++i) {
        ivl_lval_t lv = ivl_stmt_lval(st, i);
        idx_effect = idx_effect || expr_has_side_effect(ivl_lval_idx(lv)) ||
                     expr_has_side_effect(ivl_lval_part_off(lv));
    }
    // vvp evaluates the r-value before the l-value selects, except for compound
    // assignments, which read the l-values first, most significant one first.
    bool rval_first = op == 0 && (idx_effect || expr_has_side_effect(rval));
    std::ostringstream sel;
    for (unsigned k = 0; k < nlvals; ++k) {
        unsigned i = (op != 0 && idx_effect) ? nlvals - 1 - k : k;
        ivl_lval_t lv = ivl_stmt_lval(st, i);
        ivl_expr_t idx_ex = ivl_lval_idx(lv);
        ivl_expr_t off_ex = ivl_lval_part_off(lv);
        if (idx_ex) {
            idx_vars[i] = "_ai" + std::to_string(i);
            sel << ind << "  auto " << idx_vars[i] << " = " << emit_expr_vec4(ir, idx_ex, cur_scope_id, cur_func_scope) << ";\n";
        }
        if (off_ex) {
            uint64_t coff = 0;
            if (ivl_expr_signed(off_ex) || !extract_const_u64(off_ex, coff) || coff >= 65536) {
                off_vars[i] = "_po" + std::to_string(i);
                sel << ind << "  auto " << off_vars[i] << " = " << emit_expr_vec4(ir, off_ex, cur_scope_id, cur_func_scope) << ";\n";
            }
        }
    }
    if (!rval_first) os << sel.str();

    if (op != 0) {
        // Build current LHS value (LSB-first concatenation)
        std::string lhs_e = emit_lval_read(ir, ivl_stmt_lval(st, 0), idx_vars[0], off_vars[0], cur_func_scope);
        for (unsigned i = 1; i < nlvals; ++i) {
            std::string part = emit_lval_read(ir, ivl_stmt_lval(st, i), idx_vars[i], off_vars[i], cur_func_scope);
            lhs_e = "ivl_rt::concat(" + part + ", " + lhs_e + ")";
        }
        bool lsgn = (ivl_stmt_lval_signed(st) != 0);
        if (op != 'l' && op != 'r' && op != 'R' && expr_has_side_effect(rval)) {
            os << ind << "  auto _lhs = " << lhs_e << ";\n";
            lhs_e = "_lhs";
        }
        if (ivl_expr_value(rval) == IVL_VT_REAL) {
            std::string rv = emit_expr_real(ir, rval, cur_scope_id, cur_func_scope);
            std::string ld = "ivl_rt::vec4_to_real(" + lhs_e + ", " + (lsgn ? "true" : "false") + ")";
            std::string res_d = rv;
            if (op == '+') res_d = "((" + ld + ") + (" + rv + "))";
            else if (op == '-') res_d = "((" + ld + ") - (" + rv + "))";
            else if (op == '*') res_d = "((" + ld + ") * (" + rv + "))";
            else if (op == '/') res_d = "((" + ld + ") / (" + rv + "))";
            else if (op == '%') res_d = "std::fmod(" + ld + ", " + rv + ")";
            os << ind << "  auto _val = ivl_rt::real_to_vec4<" << lw << ">(" << res_d << ");\n";
        } else if (op == 'l' || op == 'r' || op == 'R') {
            const char* fn = (op == 'l') ? "shl" : ((op == 'R' && lsgn) ? "shr_s" : "shr_u");
            std::string rv = emit_expr_vec4(ir, rval, cur_scope_id, cur_func_scope);
            os << ind << "  auto _lhs = " << lhs_e << ";\n";
            os << ind << "  auto _sh = " << rv << ";\n";
            os << ind << "  auto _val = _lhs." << fn << "(_sh.to_u64(), _sh.has_xz());\n";
        } else {
            unsigned rw = ivl_expr_width(rval);
            unsigned cw = std::max(lw, rw);
            bool rsgn = (ivl_expr_signed(rval) != 0);
            bool sgn = lsgn && rsgn;
            std::string lp = pad_expr(lhs_e, lw, cw, lsgn);
            std::string rp = pad_expr(emit_expr_vec4(ir, rval, cur_scope_id, cur_func_scope), rw, cw, rsgn);
            const char* fn = "add";
            switch (op) {
                case '+': fn = "add"; break;
                case '-': fn = "sub"; break;
                case '*': fn = "mul"; break;
                case '/': fn = sgn ? "div_s" : "div_u"; break;
                case '%': fn = sgn ? "mod_s" : "mod_u"; break;
                case '&': fn = "bit_and"; break;
                case '|': fn = "bit_or"; break;
                case '^': fn = "bit_xor"; break;
                default: break;
            }
            std::string res = "(" + lp + ")." + fn + "(" + rp + ")";
            os << ind << "  auto _val = " << pad_expr(res, cw, lw, sgn) << ";\n";
        }
    } else {
        if (ivl_expr_value(rval) == IVL_VT_REAL) {
            std::string rv = emit_expr_real(ir, rval, cur_scope_id, cur_func_scope);
            os << ind << "  auto _val = ivl_rt::real_to_vec4<" << lw << ">(" << rv << ");\n";
        } else {
            std::string rv = emit_expr_vec4(ir, rval, cur_scope_id, cur_func_scope);
            os << ind << "  auto _val = " << pad_expr(rv, ivl_expr_width(rval), lw, ivl_expr_signed(rval) != 0) << ";\n";
        }
    }
    if (rval_first) os << sel.str();

    if (check_fin) {
        os << ind << "  if (__builtin_expect(sched.proc_abort, 0)) { ";
        if (fmode == FinishMode::TIER1_RET) os << "st.pc = 0xFFFFFFFFU; return; }\n";
        else os << "return; }\n";
    }
    // Store LSB-first across lvals
    unsigned bit_off = 0;
    for (unsigned i = 0; i < nlvals; ++i) {
        ivl_lval_t lv = ivl_stmt_lval(st, i);
        unsigned w = ivl_lval_width(lv);
        std::string sl = (nlvals == 1 && w == lw) ? "_val"
                         : ("ivl_rt::slice<" + std::to_string(bit_off) + ", " + std::to_string(w) + ">(_val)");
        emit_lval_write(os, ind + "  ", ir, g.opt, lv, sl, idx_vars[i], off_vars[i], "", bypass_cassign);
        bit_off += w;
    }
    os << ind << "}\n";
}

// Emit IVL_ST_ASSIGN_NB (always non-suspending; schedules FIFO REG_NBASSIGN)
// Evaluate a computed NBA delay into `_d`.
static void emit_nba_delay(std::ostream& os, const std::string& ind, const DesignIR& ir, ivl_expr_t dex,
                           int32_t cur_scope_id, int32_t cur_func_scope) {
    uint64_t cdel = 0;
    if (!dex || extract_const_u64(dex, cdel)) return;
    if (ivl_expr_value(dex) == IVL_VT_REAL) {
        os << ind << "  double _dr = " << emit_expr_real(ir, dex, cur_scope_id, cur_func_scope) << ";\n";
        os << ind << "  uint64_t _d = (_dr <= 0.0 || !std::isfinite(_dr)) ? 0ULL : uint64_t(std::llround(_dr));\n";
    } else {
        os << ind << "  auto _de = " << emit_expr_vec4(ir, dex, cur_scope_id, cur_func_scope) << ";\n";
        os << ind << "  uint64_t _d = _de.has_xz() ? 0ULL : _de.to_u64();\n";
    }
}

// Schedule the NBA payload `_p` for callback `nba_cb_<nid>`.
static void emit_nba_push(std::ostream& os, const std::string& ind, int nid, ivl_expr_t dex, bool is_zero_delay) {
    uint64_t cdel = 0;
    if (is_zero_delay) {
        os << ind << "  uint32_t _off = sched.alloc_nba_now(&_p, sizeof(_p));\n";
        os << ind << "  sched.push_nba(nba_cb_" << nid << ", _off, 0);\n";
    } else if (extract_const_u64(dex, cdel) && cdel > 0) {
        os << ind << "  uint32_t _fidx = sched.alloc_nba_fut(&_p, sizeof(_p));\n";
        os << ind << "  sched.schedule_at(" << cdel << "ULL, nba_cb_" << nid << ", _fidx, 1, ivl_rt::REG_NBASSIGN);\n";
    } else {
        os << ind << "  if (_d == 0) { uint32_t _off = sched.alloc_nba_now(&_p, sizeof(_p)); sched.push_nba(nba_cb_" << nid << ", _off, 0); }\n";
        os << ind << "  else { uint32_t _fidx = sched.alloc_nba_fut(&_p, sizeof(_p)); sched.schedule_at(_d, nba_cb_" << nid << ", _fidx, 1, ivl_rt::REG_NBASSIGN); }\n";
    }
}

// Emit a non-blocking whole unpacked array copy.
static void emit_array_copy_nb(std::ostringstream& os, const std::string& ind,
                               ProcEmitGlobal& g, ivl_statement_t st,
                               int32_t cur_scope_id, int32_t cur_func_scope) {
    const DesignIR& ir = g.ir;
    ivl_signal_t dsig = ivl_lval_sig(ivl_stmt_lval(st, 0));
    ivl_signal_t ssig = ivl_expr_signal(ivl_stmt_rval(st));
    const SignalInfo& dst = ir.sigs[ir.sig_id_of(dsig)];
    const SignalInfo& src = ir.sigs[ir.sig_id_of(ssig)];
    std::vector<unsigned> map = array_copy_map(dsig, ssig, dst.array_count);
    bool to_bool = dst.is_bool && !src.is_bool;
    int nid = g.next_nba_id++;

    std::ostringstream decl;
    decl << "  struct NbaP_" << nid << " { "
         << (dst.is_real ? std::string("double") : vec4_type(dst.width))
         << " val[" << dst.array_count << "]; };\n";
    decl << "  static void nba_cb_" << nid << "(void* _s, uint32_t _idx, uint32_t _is_fut) {\n";
    decl << "    Sim* self = static_cast<Sim*>(_s);\n";
    decl << "    NbaP_" << nid << " _p;\n";
    decl << "    const void* _ptr = _is_fut ? self->sched.get_nba_fut(_idx) : self->sched.get_nba_now(_idx);\n";
    decl << "    std::memcpy(&_p, _ptr, sizeof(_p));\n";
    decl << "    if (_is_fut) self->sched.free_nba_fut(_idx);\n";
    auto val = [](unsigned k) { return "_p.val[" + std::to_string(k) + "]"; };
    emit_array_write(decl, "    ", ir, g.opt, dst, val, "_p.val[_k]", "self->");
    decl << "  }\n";
    g.nba_decls.push_back(decl.str());

    os << ind << "{\n";
    os << ind << "  NbaP_" << nid << " _p{};\n";
    for (unsigned k = 0; k < dst.array_count; ++k) {
        std::string v = array_word_read(ir, src, map[k]);
        if (to_bool) v = "(" + v + ").cast_bool()";
        os << ind << "  _p.val[" << k << "] = " << v << ";\n";
    }
    ivl_expr_t dex = ivl_stmt_delay_expr(st);
    uint64_t cdel = 0;
    bool is_zero_delay = (!dex || (extract_const_u64(dex, cdel) && cdel == 0));
    emit_nba_delay(os, ind, ir, dex, cur_scope_id, cur_func_scope);
    emit_nba_push(os, ind, nid, dex, is_zero_delay);
    os << ind << "}\n";
}

static void emit_stmt_assign_nb(std::ostringstream& os, const std::string& ind,
                                ProcEmitGlobal& g, ivl_statement_t st,
                                int32_t cur_scope_id, int32_t cur_func_scope,
                                FinishMode fmode = FinishMode::VOID_RET) {
    const DesignIR& ir = g.ir;
    unsigned nlvals = ivl_stmt_lvals(st);
    if (nlvals == 0) return;

    if (is_array_copy(st)) {
        emit_array_copy_nb(os, ind, g, st, cur_scope_id, cur_func_scope);
        return;
    }

    ivl_expr_t rval = ivl_stmt_rval(st);
    bool is_real = (nlvals == 1 && ivl_lval_data_type(ivl_stmt_lval(st, 0)) == IVL_VT_REAL);
    unsigned lw = is_real ? 64 : ivl_stmt_lwidth(st);
    if (lw == 0) lw = 1;
    bool check_fin = expr_has_ufunc(rval);

    // Fast path: narrow (<= 64-bit) zero-delay full-nexus NBA via sched.push_nba64 (zero arena/memcpy)
    ivl_expr_t dex = ivl_stmt_delay_expr(st);
    uint64_t cdel = 0;
    bool is_zero_delay = (!dex || (extract_const_u64(dex, cdel) && cdel == 0));
    if (nlvals == 1 && !is_real && lw <= 64 && is_zero_delay && !check_fin) {
        ivl_lval_t lv0 = ivl_stmt_lval(st, 0);
        ivl_signal_t sig0 = ivl_lval_sig(lv0);
        if (sig0 && !ivl_lval_part_off(lv0) && !ivl_lval_idx(lv0)) {
            int32_t sid0 = ir.sig_id_of(sig0);
            const SignalInfo& si0 = ir.sigs[sid0];
            if (!si0.is_array && !si0.is_auto && ivl_lval_width(lv0) == si0.width &&
                si0.nex_id >= 0 && !ir.nexuses[si0.nex_id].is_const && !ir.nexuses[si0.nex_id].is_cassigned) {
                uint32_t ch = g.get_nba64_chunk(si0.nex_id);
                std::string rhs_e;
                if (ivl_expr_value(rval) == IVL_VT_REAL) {
                    rhs_e = "ivl_rt::real_to_vec4<" + std::to_string(lw) + ">(" +
                            emit_expr_real(ir, rval, cur_scope_id, cur_func_scope) + ")";
                } else {
                    std::string rv = emit_expr_vec4(ir, rval, cur_scope_id, cur_func_scope);
                    rhs_e = pad_expr(rv, ivl_expr_width(rval), lw, ivl_expr_signed(rval) != 0);
                }
                if (ivl_lval_data_type(lv0) == IVL_VT_BOOL || si0.is_bool) {
                    rhs_e = "(" + rhs_e + ").cast_bool()";
                }
                os << ind << "{ auto _v = " << rhs_e << "; sched.push_nba64(nba64_chunk_" << ch
                   << ", " << si0.nex_id << "U, _v.a, _v.b); }\n";
                return;
            }
        }
    }

    int nid = g.next_nba_id++;

    // Build payload struct & callback
    std::ostringstream decl;
    decl << "  struct NbaP_" << nid << " {\n";
    if (is_real) decl << "    double val;\n";
    else decl << "    " << vec4_type(lw) << " val;\n";

    std::vector<bool> has_idx(nlvals, false);
    std::vector<bool> has_dyn_off(nlvals, false);
    for (unsigned i = 0; i < nlvals; ++i) {
        ivl_lval_t lv = ivl_stmt_lval(st, i);
        if (ivl_lval_idx(lv)) {
            has_idx[i] = true;
            decl << "    uint64_t idx_" << i << ";\n";
            decl << "    bool idx_xz_" << i << ";\n";
        }
        ivl_expr_t off_ex = ivl_lval_part_off(lv);
        if (off_ex) {
            uint64_t coff = 0;
            if (ivl_expr_signed(off_ex) || !extract_const_u64(off_ex, coff) || coff >= 65536) {
                has_dyn_off[i] = true;
                decl << "    int64_t off_" << i << ";\n";
                decl << "    bool off_xz_" << i << ";\n";
            }
        }
    }
    decl << "  };\n";

    decl << "  static void nba_cb_" << nid << "(void* _s, uint32_t _idx, uint32_t _is_fut) {\n";
    decl << "    Sim* self = static_cast<Sim*>(_s);\n";
    decl << "    NbaP_" << nid << " _p;\n";
    decl << "    const void* _ptr = _is_fut ? self->sched.get_nba_fut(_idx) : self->sched.get_nba_now(_idx);\n";
    decl << "    std::memcpy(&_p, _ptr, sizeof(_p));\n";
    decl << "    if (_is_fut) self->sched.free_nba_fut(_idx);\n";

    if (is_real) {
        ivl_lval_t lv = ivl_stmt_lval(st, 0);
        int32_t sid = ir.sig_id_of(ivl_lval_sig(lv));
        const SignalInfo& si = ir.sigs[sid];
        if (si.is_array) {
            if (!si.word_nex_ids.empty()) {
                decl << "    if (!_p.idx_xz_0) {\n";
                decl << "      switch (_p.idx_0) {\n";
                for (size_t k = 0; k < si.word_nex_ids.size(); ++k) {
                    int32_t wn = si.word_nex_ids[k];
                    if (wn < 0 || ir.nexuses[wn].is_const || ir.nexuses[wn].is_dead) continue;
                    decl << "      case " << k << ": self->set_n" << wn << "(_p.val); break;\n";
                }
                decl << "      default: break;\n";
                decl << "      }\n";
                decl << "    }\n";
            } else {
                decl << "    if (!_p.idx_xz_0 && _p.idx_0 < " << si.array_count << "ULL) {\n";
                auto mon = arr_mon_hooks(ir, si, "self->");
                decl << "      " << mon.first << "self->" << arr_wt_expr(ir, si) << "[_p.idx_0] = _p.val; " << mon.second << "\n";
                if (!si.is_auto) {
                    for (int32_t tid : g.opt.arr_comb_fanout[sid]) {
                        decl << "      self->mark_comb_dirty(" << tid << ");\n";
                    }
                }
                decl << "    }\n";
            }
        } else if (si.is_auto) {
            decl << "    self->wt_S" << ir.scopes[si.scope_id].auto_root_id << "->v_" << sid << " = _p.val;\n";
        } else if (si.nex_id >= 0 && !ir.nexuses[si.nex_id].is_const) {
            if (ir.nexuses[si.nex_id].is_cassigned) {
                decl << "    if (!self->ca_active_" << si.nex_id << ") self->set_n" << si.nex_id << "(_p.val);\n";
            } else {
                decl << "    self->set_n" << si.nex_id << "(_p.val);\n";
            }
        }
    } else {
        unsigned bit_off = 0;
        for (unsigned i = 0; i < nlvals; ++i) {
            ivl_lval_t lv = ivl_stmt_lval(st, i);
            ivl_signal_t sig = ivl_lval_sig(lv);
            unsigned w = ivl_lval_width(lv);
            if (sig) {
                int32_t sid = ir.sig_id_of(sig);
                const SignalInfo& si = ir.sigs[sid];
                std::string sl = (nlvals == 1 && w == lw) ? "_p.val"
                                 : ("ivl_rt::slice<" + std::to_string(bit_off) + ", " + std::to_string(w) + ">(_p.val)");
                if (ivl_lval_data_type(lv) == IVL_VT_BOOL || si.is_bool) sl = "(" + sl + ").cast_bool()";
                ivl_expr_t part_ex = ivl_lval_part_off(lv);

                if (si.is_array) {
                    if (!si.word_nex_ids.empty()) {
                        decl << "    if (!_p.idx_xz_" << i << ") {\n";
                        decl << "      switch (_p.idx_" << i << ") {\n";
                        for (size_t k = 0; k < si.word_nex_ids.size(); ++k) {
                            int32_t wn = si.word_nex_ids[k];
                            if (wn < 0 || ir.nexuses[wn].is_const || ir.nexuses[wn].is_dead ||
                                ir.nexuses[wn].is_inlined || ir.nexuses[wn].fg1_internal) continue;
                            decl << "      case " << k << ": ";
                            if (part_ex || w != si.width) {
                                const NexInfo& wnx = ir.nexuses[wn];
                                std::string cur_rd = wnx.is_forced ? ("self->unf_" + std::to_string(wn)) : ("self->n" + std::to_string(wn));
                                decl << "{ auto _cur = " << cur_rd << "; ";
                                if (part_ex) {
                                    uint64_t coff = 0;
                                    if (!ivl_expr_signed(part_ex) && extract_const_u64(part_ex, coff) && coff < 65536) {
                                        decl << "ivl_rt::set_slice<" << coff << ", " << w << ">(_cur, " << sl << "); ";
                                    } else {
                                        decl << "ivl_rt::part_assign<" << w << ">(_cur, _p.off_" << i << ", _p.off_xz_" << i << ", " << sl << "); ";
                                    }
                                } else {
                                    decl << "ivl_rt::set_slice<0, " << w << ">(_cur, " << sl << "); ";
                                }
                                decl << "self->set_n" << wn << "(_cur); } break;\n";
                            } else {
                                decl << "self->set_n" << wn << "(" << sl << "); break;\n";
                            }
                        }
                        decl << "      default: break;\n";
                        decl << "      }\n";
                        decl << "    }\n";
                    } else {
                        decl << "    if (!_p.idx_xz_" << i << " && _p.idx_" << i << " < " << si.array_count << "ULL) {\n";
                        std::string dst = "self->" + arr_wt_expr(ir, si) + "[_p.idx_" + std::to_string(i) + "]";
                        auto mon = arr_mon_hooks(ir, si, "self->");
                        if (!mon.first.empty()) decl << "      " << mon.first << "\n";
                        if (part_ex) {
                            uint64_t coff = 0;
                            if (!ivl_expr_signed(part_ex) && extract_const_u64(part_ex, coff) && coff < 65536) {
                                decl << "      ivl_rt::set_slice<" << coff << ", " << w << ">(" << dst << ", " << sl << ");\n";
                            } else {
                                decl << "      ivl_rt::part_assign<" << w << ">(" << dst << ", _p.off_" << i << ", _p.off_xz_" << i << ", " << sl << ");\n";
                            }
                        } else if (w != si.width) {
                            decl << "      " << dst << " = ivl_rt::pad_u<" << si.width << ">(" << sl << ");\n";
                        } else {
                            decl << "      " << dst << " = " << sl << ";\n";
                        }
                        if (!mon.second.empty()) decl << "      " << mon.second << "\n";
                        if (!si.is_auto) {
                            for (int32_t tid : g.opt.arr_comb_fanout[sid]) {
                                decl << "      self->mark_comb_dirty(" << tid << ");\n";
                            }
                        }
                        decl << "    }\n";
                    }
                } else if (si.is_auto) {
                    int32_t root = ir.scopes[si.scope_id].auto_root_id;
                    std::string dst = "self->wt_S" + std::to_string(root) + "->v_" + std::to_string(sid);
                    if (part_ex) {
                        uint64_t coff = 0;
                        if (!ivl_expr_signed(part_ex) && extract_const_u64(part_ex, coff) && coff < 65536) {
                            decl << "    ivl_rt::set_slice<" << coff << ", " << w << ">(" << dst << ", " << sl << ");\n";
                        } else {
                            decl << "    ivl_rt::part_assign<" << w << ">(" << dst << ", _p.off_" << i << ", _p.off_xz_" << i << ", " << sl << ");\n";
                        }
                    } else if (w != si.width) {
                        decl << "    " << dst << " = ivl_rt::pad_u<" << si.width << ">(" << sl << ");\n";
                    } else {
                        decl << "    " << dst << " = " << sl << ";\n";
                    }
                } else if (si.nex_id >= 0 && !ir.nexuses[si.nex_id].is_const) {
                    const NexInfo& nx = ir.nexuses[si.nex_id];
                    std::string ca_guard = nx.is_cassigned ? ("if (!self->ca_active_" + std::to_string(si.nex_id) + ") ") : "";
                    if (part_ex || w != si.width) {
                        std::string cur_rd = nx.is_forced ? ("self->unf_" + std::to_string(si.nex_id))
                                                          : ("self->n" + std::to_string(si.nex_id));
                        decl << "    " << ca_guard << "{ auto _cur = " << cur_rd << "; ";
                        if (part_ex) {
                            uint64_t coff = 0;
                            if (!ivl_expr_signed(part_ex) && extract_const_u64(part_ex, coff) && coff < 65536) {
                                decl << "ivl_rt::set_slice<" << coff << ", " << w << ">(_cur, " << sl << "); ";
                            } else {
                                decl << "ivl_rt::part_assign<" << w << ">(_cur, _p.off_" << i << ", _p.off_xz_" << i << ", " << sl << "); ";
                            }
                        } else {
                            decl << "ivl_rt::set_slice<0, " << w << ">(_cur, " << sl << "); ";
                        }
                        decl << "self->set_n" << si.nex_id << "(_cur); }\n";
                    } else {
                        decl << "    " << ca_guard << "self->set_n" << si.nex_id << "(" << sl << ");\n";
                    }
                }
            }
            bit_off += w;
        }
    }
    decl << "  }\n";
    g.nba_decls.push_back(decl.str());

    // Emit call site: evaluate RHS, indices, offsets, and delay NOW
    os << ind << "{\n";
    os << ind << "  NbaP_" << nid << " _p{};\n";
    if (is_real) {
        os << ind << "  _p.val = " << emit_expr_real(ir, rval, cur_scope_id, cur_func_scope) << ";\n";
    } else if (ivl_expr_value(rval) == IVL_VT_REAL) {
        os << ind << "  _p.val = ivl_rt::real_to_vec4<" << lw << ">("
           << emit_expr_real(ir, rval, cur_scope_id, cur_func_scope) << ");\n";
    } else {
        std::string rv = emit_expr_vec4(ir, rval, cur_scope_id, cur_func_scope);
        os << ind << "  _p.val = " << pad_expr(rv, ivl_expr_width(rval), lw, ivl_expr_signed(rval) != 0) << ";\n";
    }
    if (check_fin) {
        os << ind << "  if (__builtin_expect(sched.proc_abort, 0)) { ";
        if (fmode == FinishMode::TIER1_RET) os << "st.pc = 0xFFFFFFFFU; return; }\n";
        else os << "return; }\n";
    }
    // For a vector with a computed offset, vvp evaluates a computed delay first.
    std::ostringstream delay_eval;
    bool dyn_delay = !is_zero_delay && !extract_const_u64(dex, cdel);
    emit_nba_delay(delay_eval, ind, ir, dex, cur_scope_id, cur_func_scope);
    bool delay_first = false;
    for (unsigned i = 0; i < nlvals; ++i) {
        ivl_lval_t lv = ivl_stmt_lval(st, i);
        if (dyn_delay && has_dyn_off[i] && !has_idx[i] &&
            (expr_has_side_effect(dex) || expr_has_side_effect(ivl_lval_part_off(lv)))) delay_first = true;
    }
    if (delay_first) os << delay_eval.str();

    for (unsigned i = 0; i < nlvals; ++i) {
        ivl_lval_t lv = ivl_stmt_lval(st, i);
        if (has_idx[i]) {
            os << ind << "  { auto _i = " << emit_expr_vec4(ir, ivl_lval_idx(lv), cur_scope_id, cur_func_scope)
               << "; _p.idx_" << i << " = _i.to_u64(); _p.idx_xz_" << i << " = _i.has_xz(); }\n";
        }
        if (has_dyn_off[i]) {
            ivl_expr_t off_ex = ivl_lval_part_off(lv);
            bool osgn = (ivl_expr_signed(off_ex) != 0);
            os << ind << "  { auto _o = " << emit_expr_vec4(ir, off_ex, cur_scope_id, cur_func_scope)
               << "; _p.off_" << i << " = ivl_rt::vec4_to_part_off(_o, " << (osgn ? "true" : "false")
               << "); _p.off_xz_" << i << " = _o.has_xz(); }\n";
        }
    }

    if (!is_zero_delay && !delay_first) os << delay_eval.str();
    emit_nba_push(os, ind, nid, dex, is_zero_delay);
    os << ind << "}\n";
}

// Find matching DynLink id (-1 if none)
static int32_t find_dyn_link(const DesignIR& ir, ivl_statement_t st, bool is_force) {
    ivl_expr_t rv = ivl_stmt_rval(st);
    if (!rv || ivl_expr_type(rv) != IVL_EX_SIGNAL || ivl_expr_oper1(rv) || ivl_stmt_lvals(st) != 1)
        return -1;
    int32_t rsid = ir.sig_id_of(ivl_expr_signal(rv));
    int32_t lsid = ir.sig_id_of(ivl_lval_sig(ivl_stmt_lval(st, 0)));
    if (rsid < 0 || lsid < 0) return -1;
    int32_t rnex = ir.sigs[rsid].nex_id;
    for (const auto& dl : ir.dyn_links) {
        if (dl.is_force == is_force && dl.dst_sig == lsid && dl.src_nex == rnex) {
            return dl.id;
        }
    }
    return -1;
}

// Emit IVL_ST_STASK (always non-suspending)
static void emit_stmt_stask(std::ostringstream& os, const std::string& ind,
                            ProcEmitGlobal& g, ivl_statement_t st,
                            int32_t cur_scope_id, int32_t cur_func_scope,
                            FinishMode fmode) {
    const DesignIR& ir = g.ir;
    const char* name = ivl_stmt_name(st);
    if (!name) return;

    // $display* / $write*
    auto match_disp = [&](const char* base, bool nl) -> bool {
        size_t blen = std::strlen(base);
        if (std::strncmp(name, base, blen) != 0) return false;
        char suf = name[blen];
        if (suf != '\0' && suf != 'b' && suf != 'o' && suf != 'h') return false;
        char def_fmt = (suf == '\0') ? 'd' : suf;
        emit_format_call(os, ind, ir, st, cur_scope_id, cur_func_scope, def_fmt, nl, "");
        bool any_uf = false;
        for (unsigned i = 0; i < ivl_stmt_parm_count(st); ++i) {
            if (expr_has_ufunc(ivl_stmt_parm(st, i))) { any_uf = true; break; }
        }
        if (any_uf) {
            os << ind << "if (__builtin_expect(sched.proc_abort, 0)) { ";
            if (fmode == FinishMode::TIER1_RET) os << "st.pc = 0xFFFFFFFFU; return; }\n";
            else os << "return; }\n";
        }
        return true;
    };
    if (match_disp("$display", true)) return;
    if (match_disp("$write", false)) return;

    // $strobe*
    if (std::strncmp(name, "$strobe", 7) == 0) {
        char suf = name[7];
        if (suf == '\0' || suf == 'b' || suf == 'o' || suf == 'h') {
            char def_fmt = (suf == '\0') ? 'd' : suf;
            int sid = g.next_strobe_id++;
            std::ostringstream decl;
            decl << "  void run_strobe_" << sid << "() {\n";
            emit_format_call(decl, "    ", ir, st, cur_scope_id, -1, def_fmt, true, "");
            decl << "  }\n";
            decl << "  static void strobe_cb_" << sid << "(void* _s, uint32_t, uint32_t) { static_cast<Sim*>(_s)->run_strobe_" << sid << "(); }\n";
            g.strobe_decls.push_back(decl.str());
            os << ind << "sched.push_rosync(strobe_cb_" << sid << ");\n";
            return;
        }
    }

    // $monitor*
    if (std::strcmp(name, "$monitoron") == 0) {
        if (ir.has_monitor) os << ind << "monitor_off = false; if (mon_cb) mon_schedule();\n";
        return;
    }
    if (std::strcmp(name, "$monitoroff") == 0) {
        if (ir.has_monitor) {
            // A display already triggered in this time step still happens.
            os << ind << "if (!monitor_off && !mon_pending && monitor_hash_fn && monitor_hash_fn(this) != monitor_hash) mon_schedule();\n";
            os << ind << "monitor_off = true;\n";
        }
        return;
    }
    if (std::strncmp(name, "$monitor", 8) == 0) {
        char suf = name[8];
        if (suf == '\0' || suf == 'b' || suf == 'o' || suf == 'h') {
            char def_fmt = (suf == '\0') ? 'd' : suf;
            int mid = int(std::find(ir.monitor_stmts.begin(), ir.monitor_stmts.end(), st) - ir.monitor_stmts.begin());
            std::ostringstream decl;
            decl << "  uint64_t monitor_hash_" << mid << "() {\n";
            decl << "    uint64_t _h = 1469598103934665603ULL;\n";
            unsigned np = ivl_stmt_parm_count(st);
            for (unsigned i = 0; i < np; ++i) {
                ivl_expr_t p = ivl_stmt_parm(st, i);
                if (!p || ivl_expr_type(p) == IVL_EX_STRING) continue;
                if (ivl_expr_type(p) == IVL_EX_SFUNC &&
                    (std::strcmp(ivl_expr_name(p), "$time") == 0 ||
                     std::strcmp(ivl_expr_name(p), "$stime") == 0 ||
                     std::strcmp(ivl_expr_name(p), "$realtime") == 0)) continue;
                if (ivl_expr_value(p) == IVL_VT_REAL) {
                    decl << "    { double _d = " << emit_expr_real(ir, p, cur_scope_id, -1)
                         << "; uint64_t _u; std::memcpy(&_u, &_d, 8); _h ^= _u; _h *= 1099511628211ULL; }\n";
                } else {
                    decl << "    { auto _v = " << emit_expr_vec4(ir, p, cur_scope_id, -1) << "; "
                         << "for (unsigned _w = 0; _w < decltype(_v)::NW; ++_w) { "
                         << "_h ^= ivl_rt::vec_word_a(_v, _w); _h *= 1099511628211ULL; "
                         << "_h ^= ivl_rt::vec_word_b(_v, _w); _h *= 1099511628211ULL; } }\n";
                }
            }
            decl << "    return _h;\n";
            decl << "  }\n";
            decl << "  static uint64_t monitor_hash_cb_" << mid << "(void* _s) { return static_cast<Sim*>(_s)->monitor_hash_" << mid << "(); }\n";
            decl << "  void run_monitor_" << mid << "() {\n";
            decl << "    mon_pending = false;\n";
            decl << "    monitor_hash = monitor_hash_" << mid << "();\n";
            emit_format_call(decl, "    ", ir, st, cur_scope_id, -1, def_fmt, true, "");
            decl << "  }\n";
            decl << "  static void monitor_cb_" << mid << "(void* _s, uint32_t, uint32_t _gen) { Sim* self = static_cast<Sim*>(_s); if (_gen == self->mon_gen) self->run_monitor_" << mid << "(); }\n";
            g.monitor_decls.push_back(decl.str());
            // Replaces the previous monitor, but keeps the $monitoroff state.
            os << ind << "++mon_gen; mon_id = " << mid << "; mon_cb = monitor_cb_" << mid << "; monitor_hash_fn = monitor_hash_cb_" << mid << "; sched.monitor_hook = monitor_hook_cb; mon_schedule();\n";
            return;
        }
    }

    if (std::strcmp(name, "$timeformat") == 0) {
        unsigned np = ivl_stmt_parm_count(st);
        std::string u_expr = std::to_string(ir.time_precision);
        std::string p_expr = "0";
        std::string s_expr = "\"\"";
        std::string w_expr = "20";
        if (np >= 1 && ivl_stmt_parm(st, 0)) {
            u_expr = "int((" + emit_expr_vec4(ir, ivl_stmt_parm(st, 0), cur_scope_id, cur_func_scope) + ").to_i64_signed())";
        }
        if (np >= 2 && ivl_stmt_parm(st, 1)) {
            p_expr = "int((" + emit_expr_vec4(ir, ivl_stmt_parm(st, 1), cur_scope_id, cur_func_scope) + ").to_i64_signed())";
        }
        if (np >= 3 && ivl_stmt_parm(st, 2)) {
            ivl_expr_t p2 = ivl_stmt_parm(st, 2);
            if (ivl_expr_type(p2) == IVL_EX_STRING) {
                s_expr = "\"" + escape_c_string(unescape_ivl_string(ivl_expr_string(p2)).c_str()) + "\"";
            }
        }
        if (np >= 4 && ivl_stmt_parm(st, 3)) {
            w_expr = "int((" + emit_expr_vec4(ir, ivl_stmt_parm(st, 3), cur_scope_id, cur_func_scope) + ").to_i64_signed())";
        }
        std::vector<ivl_expr_t> ops;
        for (unsigned i = 0; i < np; ++i) ops.push_back(ivl_stmt_parm(st, i));
        Sequence seq;
        if (needs_ordering(ops)) {
            u_expr = seq.bind(u_expr);
            p_expr = seq.bind(p_expr);
            w_expr = seq.bind(w_expr);
        }
        os << ind << "{ " << seq.pre << "ivl_rt::set_timeformat(" << u_expr << ", " << p_expr << ", " << s_expr << ", " << w_expr << "); }\n";
        return;
    }

    if (std::strcmp(name, "$finish") == 0 || std::strcmp(name, "$stop") == 0) {
        const char* prec_s = "1ps";
        switch (ir.time_precision) {
            case 0:   prec_s = "1s"; break;
            case -1:  prec_s = "100ms"; break;
            case -2:  prec_s = "10ms"; break;
            case -3:  prec_s = "1ms"; break;
            case -4:  prec_s = "100us"; break;
            case -5:  prec_s = "10us"; break;
            case -6:  prec_s = "1us"; break;
            case -7:  prec_s = "100ns"; break;
            case -8:  prec_s = "10ns"; break;
            case -9:  prec_s = "1ns"; break;
            case -10: prec_s = "100ps"; break;
            case -11: prec_s = "10ps"; break;
            case -12: prec_s = "1ps"; break;
            case -13: prec_s = "100fs"; break;
            case -14: prec_s = "10fs"; break;
            case -15: prec_s = "1fs"; break;
            default:  prec_s = "1ps"; break;
        }
        std::string at = "\"" + escape_c_string(ivl_stmt_file(st)) + "\", " +
                         std::to_string(ivl_stmt_lineno(st)) + "U, ";
        std::string now = std::string("static_cast<unsigned long long>(sched.now), \"") + prec_s + "\");";
        // The diagnostic level (default 1) is read like vpiIntVal; 0 is silent.
        if (ivl_stmt_parm_count(st) >= 1 && ivl_stmt_parm(st, 0)) {
            os << ind << "{ int32_t _fa = int32_t(uint32_t((ivl_rt::pad_s<32>("
               << emit_expr_vec4(ir, ivl_stmt_parm(st, 0), cur_scope_id, cur_func_scope) << ")).to_u64()));\n";
            os << ind << "  if (_fa < 0 || _fa > 2) std::printf(\"WARNING: %s:%u: " << name
               << "(%d) argument must be 0, 1, or 2.\\n\", " << at << "_fa);\n";
            os << ind << "  if (_fa != 0) std::printf(\"%s:%u: " << name << "(%d) called at %llu (%s)\\n\", "
               << at << "_fa, " << now << " }\n";
        } else {
            os << ind << "std::printf(\"%s:%u: " << name << " called at %llu (%s)\\n\", " << at << now << "\n";
        }
        if (std::strcmp(name, "$stop") == 0) os << ind << "sched.stop_now(); sched.proc_abort = true;\n";
        else os << ind << "sched.finish_req = true; sched.proc_abort = true;\n";
        emit_finish_ret(os, ind, fmode);
        return;
    }

    if (std::strcmp(name, "$dumpfile") == 0) {
        if (ivl_stmt_parm_count(st) >= 1) {
            ivl_expr_t p0 = ivl_stmt_parm(st, 0);
            if (p0 && ivl_expr_type(p0) == IVL_EX_STRING) {
                std::string path = escape_c_string(unescape_ivl_string(ivl_expr_string(p0)).c_str());
                os << ind << "dumper.set_dumpfile(\"" << path << "\", \""
                   << escape_c_string(ivl_stmt_file(st)) << "\", " << ivl_stmt_lineno(st) << "U);\n";
            }
        }
        return;
    }

    if (std::strcmp(name, "$dumpvars") == 0) {
        unsigned np = ivl_stmt_parm_count(st);
        os << ind << "if (dumper.begin_dumpvars(sched.now, \"" << escape_c_string(ivl_stmt_file(st)) << "\", "
           << ivl_stmt_lineno(st) << "U)) {\n";
        if (np == 0) {
            os << ind << "  dumper.dump_all_roots(0);\n";
        } else {
            os << ind << "  auto _lv = " << emit_expr_vec4(ir, ivl_stmt_parm(st, 0), cur_scope_id, cur_func_scope) << ";\n";
            os << ind << "  int _lvl = _lv.has_xz() ? 0 : int(_lv.to_i64_signed());\n";
            if (np == 1) os << ind << "  dumper.dump_all_roots(_lvl);\n";
            for (unsigned i = 1; i < np; ++i) {
                ivl_expr_t pi = ivl_stmt_parm(st, i);
                if (!pi) continue;
                if (ivl_expr_type(pi) == IVL_EX_SCOPE) {
                    os << ind << "  dumper.dump_scope(_lvl, " << ir.scope_id_of(ivl_expr_scope(pi)) << ");\n";
                } else if (ivl_expr_parameter(pi)) {
                    size_t item = ir.dump_sigs.size() + ir.dump_events.size();
                    for (const auto& dp : ir.dump_params) {
                        if (dp.second == ivl_expr_parameter(pi)) break;
                        ++item;
                    }
                    os << ind << "  dumper.dump_item(_lvl, " << item << ");\n";
                } else if (ivl_expr_type(pi) == IVL_EX_EVENT) {
                    int32_t item = ir.dump_item_of_event(ir.event_id_of(ivl_expr_event(pi)));
                    os << ind << "  dumper.dump_item(_lvl, " << item << ");\n";
                } else if (ivl_expr_type(pi) == IVL_EX_SIGNAL) {
                    int32_t sid = ir.sig_id_of(ivl_expr_signal(pi));
                    if (ir.dump_arrays.count(sid)) {
                        size_t arr = 0;
                        for (int32_t a : ir.dump_arrays) {
                            if (a == sid) break;
                            ++arr;
                        }
                        os << ind << "  { auto _ix = " << emit_expr_vec4(ir, ivl_expr_oper1(pi), cur_scope_id, cur_func_scope)
                           << "; if (!_ix.has_xz()) dumper.dump_word(_lvl, " << arr << ", ivl_rt::vec4_to_index(_ix)); }\n";
                    } else {
                        // Signals in automatic scopes are not dumped.
                        int32_t item = ir.dump_item_of_sig(sid);
                        if (item >= 0) os << ind << "  dumper.dump_item(_lvl, " << item << ");\n";
                    }
                }
            }
        }
        os << ind << "}\n";
        os << ind << "if (dumper.open_failed) {\n";
        os << ind << "  sched.exit_code = 1; sched.finish_req = true; sched.proc_abort = true;\n";
        emit_finish_ret(os, ind + "  ", fmode);
        os << ind << "}\n";
        return;
    }

    if (std::strcmp(name, "$dumplimit") == 0) {
        os << ind << "dumper.set_dumplimit((" << emit_expr_vec4(ir, ivl_stmt_parm(st, 0), cur_scope_id, cur_func_scope)
           << ").to_i64_signed());\n";
        return;
    }

    if (std::strcmp(name, "$dumpoff") == 0) {
        os << ind << "dumper.set_dumpoff(this, sched.now);\n";
        return;
    }
    if (std::strcmp(name, "$dumpon") == 0) {
        os << ind << "dumper.set_dumpon(this, sched.now);\n";
        return;
    }
    if (std::strcmp(name, "$dumpall") == 0) {
        os << ind << "dumper.dumpall(this, sched.now);\n";
        return;
    }
    if (std::strcmp(name, "$dumpflush") == 0) {
        os << ind << "dumper.dumpflush();\n";
        return;
    }
    if (std::strcmp(name, "$fflush") == 0) {
        os << ind << "std::fflush(stdout);\n";
        return;
    }
    // Unknown/ignored system task: evaluate side-effecting args if any, otherwise noop
}

// Emit non-suspending leaf statements (shared between native C++ and Tier-1 states)
static void emit_leaf_stmt(std::ostringstream& os, const std::string& ind,
                           ProcEmitGlobal& g, ivl_statement_t st,
                           int32_t cur_scope_id, int32_t cur_func_scope,
                           FinishMode fmode) {
    const DesignIR& ir = g.ir;
    switch (ivl_statement_type(st)) {
        case IVL_ST_NOOP:
        case IVL_ST_NONE:
            break;

        case IVL_ST_ASSIGN:
            emit_stmt_assign(os, ind, g, st, cur_scope_id, cur_func_scope, false, fmode);
            break;

        case IVL_ST_ASSIGN_NB:
            emit_stmt_assign_nb(os, ind, g, st, cur_scope_id, cur_func_scope, fmode);
            break;

        case IVL_ST_CASSIGN: {
            emit_stmt_assign(os, ind, g, st, cur_scope_id, cur_func_scope, true, fmode);
            int32_t dlid = find_dyn_link(ir, st, false);
            for (unsigned i = 0; i < ivl_stmt_lvals(st); ++i) {
                ivl_signal_t sig = ivl_lval_sig(ivl_stmt_lval(st, i));
                int32_t lsid = ir.sig_id_of(sig);
                if (lsid >= 0 && ir.sigs[lsid].nex_id >= 0 && ir.nexuses[ir.sigs[lsid].nex_id].is_cassigned) {
                    int32_t nex = ir.sigs[lsid].nex_id;
                    os << ind << "ca_active_" << nex << " = true;\n";
                    if (ivl_stmt_lvals(st) == 1) {
                        os << ind << "ca_link_" << nex << " = " << dlid << ";\n";
                    }
                }
            }
            break;
        }

        case IVL_ST_DEASSIGN: {
            for (unsigned i = 0; i < ivl_stmt_lvals(st); ++i) {
                ivl_signal_t sig = ivl_lval_sig(ivl_stmt_lval(st, i));
                int32_t lsid = ir.sig_id_of(sig);
                if (lsid >= 0 && ir.sigs[lsid].nex_id >= 0 && ir.nexuses[ir.sigs[lsid].nex_id].is_cassigned) {
                    int32_t nex = ir.sigs[lsid].nex_id;
                    os << ind << "ca_active_" << nex << " = false;\n";
                    os << ind << "ca_link_" << nex << " = -1;\n";
                }
            }
            break;
        }

        case IVL_ST_FORCE: {
            unsigned nlvals = ivl_stmt_lvals(st);
            if (nlvals == 0) break;
            ivl_expr_t rval = ivl_stmt_rval(st);
            if (nlvals == 1 && ivl_lval_data_type(ivl_stmt_lval(st, 0)) == IVL_VT_REAL) {
                int32_t lsid = ir.sig_id_of(ivl_lval_sig(ivl_stmt_lval(st, 0)));
                if (lsid >= 0 && ir.sigs[lsid].nex_id >= 0 && ir.nexuses[ir.sigs[lsid].nex_id].is_forced) {
                    int32_t nex = ir.sigs[lsid].nex_id;
                    int32_t dlid = find_dyn_link(ir, st, true);
                    os << ind << "{ force_n" << nex << "(" << emit_expr_real(ir, rval, cur_scope_id, cur_func_scope)
                       << "); fc_link_" << nex << " = " << dlid << "; }\n";
                }
                break;
            }
            unsigned lw = ivl_stmt_lwidth(st);
            if (lw == 0) lw = 1;
            os << ind << "{\n";
            if (ivl_expr_value(rval) == IVL_VT_REAL) {
                os << ind << "  auto _fv = ivl_rt::real_to_vec4<" << lw << ">("
                   << emit_expr_real(ir, rval, cur_scope_id, cur_func_scope) << ");\n";
            } else {
                std::string rv = emit_expr_vec4(ir, rval, cur_scope_id, cur_func_scope);
                os << ind << "  auto _fv = " << pad_expr(rv, ivl_expr_width(rval), lw, ivl_expr_signed(rval) != 0) << ";\n";
            }
            unsigned bit_off = 0;
            for (unsigned i = 0; i < nlvals; ++i) {
                ivl_lval_t lv = ivl_stmt_lval(st, i);
                unsigned w = ivl_lval_width(lv);
                int32_t lsid = ir.sig_id_of(ivl_lval_sig(lv));
                if (lsid >= 0 && ir.sigs[lsid].nex_id >= 0 && ir.nexuses[ir.sigs[lsid].nex_id].is_forced) {
                    int32_t nex = ir.sigs[lsid].nex_id;
                    std::string sl = (nlvals == 1 && w == lw) ? "_fv"
                                     : ("ivl_rt::slice<" + std::to_string(bit_off) + ", " + std::to_string(w) + ">(_fv)");
                    ivl_expr_t off_ex = ivl_lval_part_off(lv);
                    if (!off_ex) {
                        os << ind << "  force_n" << nex << "(" << sl << ", 0, false);\n";
                    } else {
                        bool osgn = (ivl_expr_signed(off_ex) != 0);
                        os << ind << "  { auto _o = " << emit_expr_vec4(ir, off_ex, cur_scope_id, cur_func_scope)
                           << "; force_n" << nex << "(" << sl << ", ivl_rt::vec4_to_part_off(_o, "
                           << (osgn ? "true" : "false") << "), _o.has_xz()); }\n";
                    }
                }
                bit_off += w;
            }
            int32_t dlid = find_dyn_link(ir, st, true);
            if (nlvals == 1) {
                int32_t lsid = ir.sig_id_of(ivl_lval_sig(ivl_stmt_lval(st, 0)));
                if (lsid >= 0 && ir.sigs[lsid].nex_id >= 0 && ir.nexuses[ir.sigs[lsid].nex_id].is_forced) {
                    os << ind << "  fc_link_" << ir.sigs[lsid].nex_id << " = " << dlid << ";\n";
                }
            }
            os << ind << "}\n";
            break;
        }

        case IVL_ST_RELEASE: {
            for (unsigned i = 0; i < ivl_stmt_lvals(st); ++i) {
                ivl_lval_t lv = ivl_stmt_lval(st, i);
                int32_t lsid = ir.sig_id_of(ivl_lval_sig(lv));
                if (lsid < 0) continue;
                const SignalInfo& si = ir.sigs[lsid];
                if (si.nex_id < 0 || !ir.nexuses[si.nex_id].is_forced) continue;
                int32_t nex = si.nex_id;
                os << ind << "fc_link_" << nex << " = -1;\n";
                if (si.is_real) {
                    os << ind << "release_n" << nex << "(" << (si.is_reg ? "true" : "false") << ");\n";
                } else {
                    unsigned w = ivl_lval_width(lv);
                    ivl_expr_t off_ex = ivl_lval_part_off(lv);
                    if (!off_ex) {
                        os << ind << "release_n" << nex << "(0, " << w << ", " << (si.is_reg ? "true" : "false") << ");\n";
                    } else {
                        bool osgn = (ivl_expr_signed(off_ex) != 0);
                        os << ind << "{ auto _o = " << emit_expr_vec4(ir, off_ex, cur_scope_id, cur_func_scope)
                           << "; if (!_o.has_xz()) release_n" << nex << "(ivl_rt::vec4_to_part_off(_o, "
                           << (osgn ? "true" : "false") << "), " << w << ", "
                           << (si.is_reg ? "true" : "false") << "); }\n";
                    }
                }
            }
            break;
        }

        case IVL_ST_ALLOC: {
            int32_t scid = ir.scope_id_of(ivl_stmt_call(st));
            if (scid >= 0 && ir.scopes[scid].is_auto) {
                int32_t root = ir.scopes[scid].auto_root_id;
                os << ind << "alloc_S" << root << "();\n";
            }
            break;
        }

        case IVL_ST_FREE: {
            int32_t scid = ir.scope_id_of(ivl_stmt_call(st));
            if (scid >= 0 && ir.scopes[scid].is_auto) {
                int32_t root = ir.scopes[scid].auto_root_id;
                os << ind << "free_S" << root << "();\n";
            }
            break;
        }

        case IVL_ST_TRIGGER: {
            if (ivl_stmt_nevent(st) > 0) {
                int32_t eid = ir.event_id_of(ivl_stmt_events(st, 0));
                if (eid >= 0) os << ind << "fire_ev_" << eid << "();\n";
            }
            break;
        }

        case IVL_ST_NB_TRIGGER: {
            if (ivl_stmt_nevent(st) > 0) {
                int32_t eid = ir.event_id_of(ivl_stmt_events(st, 0));
                if (eid >= 0) {
                    g.has_nb_trigger = true;
                    g.nb_trig_used[eid] = true;
                    os << ind << "sched.push_nba(nb_trig_cb_" << eid << ");\n";
                }
            }
            break;
        }

        case IVL_ST_UTASK: {
            ivl_scope_t tsc = ivl_stmt_call(st);
            int32_t tsid = ir.scope_id_of(tsc);
            if (tsid >= 0) {
                bool is_auto_root = (ir.scopes[tsid].is_auto && ir.scopes[tsid].auto_root_id == tsid);
                bool is_fn = (ivl_scope_type(tsc) == IVL_SCT_FUNCTION);
                if (is_auto_root) os << ind << "enter_S" << tsid << "();\n";
                os << ind << (is_fn ? "fn_body_S" : "task_S") << tsid << "();\n";
                if (is_auto_root) os << ind << "leave_S" << tsid << "();\n";
                os << ind << "if (__builtin_expect(sched.proc_abort, 0)) { ";
                if (fmode == FinishMode::TIER1_RET) os << "st.pc = 0xFFFFFFFFU; return; }\n";
                else os << "return; }\n";
            }
            break;
        }

        case IVL_ST_STASK:
            emit_stmt_stask(os, ind, g, st, cur_scope_id, cur_func_scope, fmode);
            break;

        case IVL_ST_DISABLE: {
            if (ivl_stmt_flow_control(st)) {
                int32_t tgt_sc = ir.scope_id_of(ivl_stmt_call(st));
                if (tgt_sc >= 0 && tgt_sc == cur_func_scope) {
                    os << ind << "return;\n";
                } else if (tgt_sc >= 0) {
                    os << ind << "goto _dis_S" << tgt_sc << ";\n";
                }
            }
            break;
        }

        default:
            break;
    }
}

// Emit pure native C++ for any statement where !stmt_can_suspend(st, ir)
static void emit_nonsuspend_stmt(std::ostringstream& os, const std::string& ind,
                                 ProcEmitGlobal& g, ivl_statement_t st,
                                 int32_t cur_scope_id, int32_t cur_func_scope,
                                 FinishMode fmode,
                                 const std::string& cont_lbl) {
    if (!st) return;
    const DesignIR& ir = g.ir;
    ivl_statement_type_t stype = ivl_statement_type(st);

    switch (stype) {
        case IVL_ST_BLOCK: {
            ivl_scope_t bsc = ivl_stmt_block_scope(st);
            int32_t bsid = bsc ? ir.scope_id_of(bsc) : cur_scope_id;
            bool is_auto_root = (bsc && bsid >= 0 && ir.scopes[bsid].is_auto && ir.scopes[bsid].auto_root_id == bsid);
            os << ind << "{\n";
            if (is_auto_root) {
                os << ind << "  struct _AutoGuard { Sim* s; _AutoGuard(Sim* p) : s(p) { s->enter_S" << bsid
                   << "(); } ~_AutoGuard() { s->leave_S" << bsid << "(); } } _ag(this);\n";
            }
            unsigned n = ivl_stmt_block_count(st);
            for (unsigned i = 0; i < n; ++i) {
                emit_nonsuspend_stmt(os, ind + "  ", g, ivl_stmt_block_stmt(st, i), bsid, cur_func_scope, fmode, cont_lbl);
            }
            os << ind << "}\n";
            if (bsc && bsid >= 0) {
                os << ind << "_dis_S" << bsid << ": ;\n";
            }
            break;
        }

        case IVL_ST_CONDIT: {
            std::string cond = emit_expr_cond(ir, ivl_stmt_cond_expr(st), cur_scope_id, cur_func_scope);
            os << ind << "if (" << cond << ") {\n";
            emit_nonsuspend_stmt(os, ind + "  ", g, ivl_stmt_cond_true(st), cur_scope_id, cur_func_scope, fmode, cont_lbl);
            ivl_statement_t fbr = ivl_stmt_cond_false(st);
            if (fbr && ivl_statement_type(fbr) != IVL_ST_NOOP) {
                os << ind << "} else {\n";
                emit_nonsuspend_stmt(os, ind + "  ", g, fbr, cur_scope_id, cur_func_scope, fmode, cont_lbl);
            }
            os << ind << "}\n";
            break;
        }

        case IVL_ST_CASE:
        case IVL_ST_CASEX:
        case IVL_ST_CASEZ:
        case IVL_ST_CASER: {
            unsigned cnt = ivl_stmt_case_count(st);
            ivl_expr_t cexpr = ivl_stmt_cond_expr(st);
            int def_idx = -1;
            os << ind << "{\n";
            if (stype == IVL_ST_CASER) {
                os << ind << "  double _ce = " << emit_expr_real(ir, cexpr, cur_scope_id, cur_func_scope) << ";\n";
                bool first = true;
                for (unsigned i = 0; i < cnt; ++i) {
                    ivl_expr_t ie = ivl_stmt_case_expr(st, i);
                    if (!ie) { def_idx = int(i); continue; }
                    os << ind << "  " << (first ? "if" : "else if") << " (_ce == ("
                       << emit_expr_real(ir, ie, cur_scope_id, cur_func_scope) << ")) {\n";
                    emit_nonsuspend_stmt(os, ind + "    ", g, ivl_stmt_case_stmt(st, i), cur_scope_id, cur_func_scope, fmode, cont_lbl);
                    os << ind << "  }\n";
                    first = false;
                }
                if (def_idx >= 0) {
                    os << ind << "  " << (first ? "" : "else ") << "{\n";
                    emit_nonsuspend_stmt(os, ind + "    ", g, ivl_stmt_case_stmt(st, unsigned(def_idx)), cur_scope_id, cur_func_scope, fmode, cont_lbl);
                    os << ind << "  }\n";
                }
            } else {
                unsigned cw = ivl_expr_width(cexpr);
                for (unsigned i = 0; i < cnt; ++i) {
                    ivl_expr_t ie = ivl_stmt_case_expr(st, i);
                    if (ie && ivl_expr_width(ie) > cw) cw = ivl_expr_width(ie);
                }
                if (cw == 0) cw = 1;
                os << ind << "  auto _ce = " << pad_expr(emit_expr_vec4(ir, cexpr, cur_scope_id, cur_func_scope),
                                                         ivl_expr_width(cexpr), cw, ivl_expr_signed(cexpr) != 0) << ";\n";
                bool first = true;
                for (unsigned i = 0; i < cnt; ++i) {
                    ivl_expr_t ie = ivl_stmt_case_expr(st, i);
                    if (!ie) { def_idx = int(i); continue; }
                    std::string iv = pad_expr(emit_expr_vec4(ir, ie, cur_scope_id, cur_func_scope),
                                              ivl_expr_width(ie), cw, ivl_expr_signed(ie) != 0);
                    std::string mexpr;
                    if (stype == IVL_ST_CASE) mexpr = "_ce.eeq(" + iv + ")";
                    else if (stype == IVL_ST_CASEZ) mexpr = "_ce.casez_match(" + iv + ")";
                    else mexpr = "_ce.casex_match(" + iv + ")";
                    os << ind << "  " << (first ? "if" : "else if") << " (" << mexpr << ") {\n";
                    emit_nonsuspend_stmt(os, ind + "    ", g, ivl_stmt_case_stmt(st, i), cur_scope_id, cur_func_scope, fmode, cont_lbl);
                    os << ind << "  }\n";
                    first = false;
                }
                if (def_idx >= 0) {
                    os << ind << "  " << (first ? "" : "else ") << "{\n";
                    emit_nonsuspend_stmt(os, ind + "    ", g, ivl_stmt_case_stmt(st, unsigned(def_idx)), cur_scope_id, cur_func_scope, fmode, cont_lbl);
                    os << ind << "  }\n";
                } else {
                    std::string warn = case_warning(ir, st, cur_scope_id, "sched.now");
                    if (!warn.empty()) os << ind << "  " << (first ? "" : "else ") << "{ " << warn << " }\n";
                }
            }
            os << ind << "}\n";
            break;
        }

        case IVL_ST_FORLOOP: {
            os << ind << "{\n";
            emit_nonsuspend_stmt(os, ind + "  ", g, ivl_stmt_init_stmt(st), cur_scope_id, cur_func_scope, fmode, "");
            ivl_expr_t ce = ivl_stmt_cond_expr(st);
            std::string cond = ce ? emit_expr_cond(ir, ce, cur_scope_id, cur_func_scope) : "true";
            ivl_statement_t step = ivl_stmt_step_stmt(st);
            os << ind << "  for (; " << cond << "; ) {\n";
            // Use a label so `continue` runs the step statement
            if (step && ivl_statement_type(step) != IVL_ST_NOOP) {
                std::string clbl = g.tmp("_fc");
                os << ind << "    {\n";
                emit_nonsuspend_stmt(os, ind + "      ", g, ivl_stmt_sub_stmt(st), cur_scope_id, cur_func_scope, fmode, clbl);
                os << ind << "    }\n";
                os << ind << "    " << clbl << ": ;\n";
                emit_nonsuspend_stmt(os, ind + "    ", g, step, cur_scope_id, cur_func_scope, fmode, "");
            } else {
                emit_nonsuspend_stmt(os, ind + "    ", g, ivl_stmt_sub_stmt(st), cur_scope_id, cur_func_scope, fmode, "");
            }
            os << ind << "  }\n";
            os << ind << "}\n";
            break;
        }

        case IVL_ST_WHILE: {
            std::string cond = emit_expr_cond(ir, ivl_stmt_cond_expr(st), cur_scope_id, cur_func_scope);
            os << ind << "while (" << cond << ") {\n";
            emit_nonsuspend_stmt(os, ind + "  ", g, ivl_stmt_sub_stmt(st), cur_scope_id, cur_func_scope, fmode, "");
            os << ind << "}\n";
            break;
        }

        case IVL_ST_DO_WHILE: {
            std::string cond = emit_expr_cond(ir, ivl_stmt_cond_expr(st), cur_scope_id, cur_func_scope);
            os << ind << "do {\n";
            emit_nonsuspend_stmt(os, ind + "  ", g, ivl_stmt_sub_stmt(st), cur_scope_id, cur_func_scope, fmode, "");
            os << ind << "} while (" << cond << ");\n";
            break;
        }

        case IVL_ST_REPEAT: {
            ivl_expr_t ce = ivl_stmt_cond_expr(st);
            std::string rv = g.tmp("_rep");
            os << ind << "{\n";
            os << ind << "  auto _rc = " << emit_expr_vec4(ir, ce, cur_scope_id, cur_func_scope) << ";\n";
            if (ivl_expr_signed(ce)) {
                os << ind << "  uint64_t " << rv << " = (_rc.has_xz() || _rc.to_i64_signed() <= 0) ? 0ULL : uint64_t(_rc.to_i64_signed());\n";
            } else {
                os << ind << "  uint64_t " << rv << " = _rc.has_xz() ? 0ULL : _rc.to_u64();\n";
            }
            os << ind << "  for (uint64_t _ri = 0; _ri < " << rv << "; ++_ri) {\n";
            emit_nonsuspend_stmt(os, ind + "    ", g, ivl_stmt_sub_stmt(st), cur_scope_id, cur_func_scope, fmode, "");
            os << ind << "  }\n";
            os << ind << "}\n";
            break;
        }

        case IVL_ST_FOREVER: {
            os << ind << "for (;;) {\n";
            emit_nonsuspend_stmt(os, ind + "  ", g, ivl_stmt_sub_stmt(st), cur_scope_id, cur_func_scope, fmode, "");
            os << ind << "}\n";
            break;
        }

        case IVL_ST_BREAK:
            os << ind << "break;\n";
            break;

        case IVL_ST_CONTINUE:
            if (!cont_lbl.empty()) {
                os << ind << "goto " << cont_lbl << ";\n";
            } else {
                os << ind << "continue;\n";
            }
            break;

        default:
            emit_leaf_stmt(os, ind, g, st, cur_scope_id, cur_func_scope, fmode);
            break;
    }
}

// ---------------------------------------------------------------------------
// Tier-1 Resumable State Machine Builder
// ---------------------------------------------------------------------------
struct SmBuilder {
    ProcEmitGlobal& g;
    std::string run_fn_name; // e.g., "run_proc_3" or "run_fork_0_1"
    std::vector<std::string> extra_fields;
    std::vector<std::ostringstream> cases;
    int cur_pc = 0;
    int next_rep = 0;
    std::vector<std::pair<int, int>> loop_stack; // {break_pc, continue_pc}

    SmBuilder(ProcEmitGlobal& g_, std::string fn_name)
        : g(g_), run_fn_name(std::move(fn_name)) {
        cases.emplace_back();
    }

    int alloc_pc() {
        int id = int(cases.size());
        cases.emplace_back();
        return id;
    }

    std::ostringstream& cur() { return cases[cur_pc]; }

    void jump(int target_pc) {
        cur() << "        st.pc = " << target_pc << "; continue;\n";
    }

    void emit_stmt(ivl_statement_t st, int32_t cur_scope_id, int inline_depth = 0);
};

void SmBuilder::emit_stmt(ivl_statement_t st, int32_t cur_scope_id, int inline_depth) {
    if (!st) return;
    const DesignIR& ir = g.ir;

    // Fast path: any non-suspending statement/loop/block is emitted as pure native C++!
    if (!stmt_can_suspend(st, ir)) {
        emit_nonsuspend_stmt(cur(), "        ", g, st, cur_scope_id, -1, FinishMode::TIER1_RET, "");
        return;
    }

    ivl_statement_type_t stype = ivl_statement_type(st);
    switch (stype) {
        case IVL_ST_BLOCK: {
            ivl_scope_t bsc = ivl_stmt_block_scope(st);
            int32_t bsid = bsc ? ir.scope_id_of(bsc) : cur_scope_id;
            bool is_auto_root = (bsc && bsid >= 0 && ir.scopes[bsid].is_auto && ir.scopes[bsid].auto_root_id == bsid);
            if (is_auto_root) cur() << "        enter_S" << bsid << "();\n";
            unsigned n = ivl_stmt_block_count(st);
            for (unsigned i = 0; i < n; ++i) {
                emit_stmt(ivl_stmt_block_stmt(st, i), bsid, inline_depth);
            }
            if (is_auto_root) cur() << "        leave_S" << bsid << "();\n";
            break;
        }

        case IVL_ST_DELAY: {
            uint64_t d = ivl_stmt_delay_val(st);
            int res_pc = alloc_pc();
            cur() << "        { uint32_t _wg = ++st.wait_gen; st.pc = " << res_pc << "; ";
            if (d == 0) {
                cur() << "sched.push_inactive(" << run_fn_name << ", _wg); return; }\n";
            } else {
                if (!g.opt.delayed_nodes.empty() || !g.opt.fg1_gates.empty()) {
                    cur() << "if (__builtin_expect(comb_sweep_queued, 0)) comb_sweep(); ";
                }
                cur() << "sched.schedule_at(" << d << "ULL, " << run_fn_name << ", _wg, 0, ivl_rt::REG_ACTIVE); return; }\n";
            }
            cur_pc = res_pc;
            emit_stmt(ivl_stmt_sub_stmt(st), cur_scope_id, inline_depth);
            break;
        }

        case IVL_ST_DELAYX: {
            ivl_expr_t dex = ivl_stmt_delay_expr(st);
            int res_pc = alloc_pc();
            cur() << "        {\n";
            if (ivl_expr_value(dex) == IVL_VT_REAL) {
                cur() << "          double _dr = " << emit_expr_real(ir, dex, cur_scope_id, -1) << ";\n";
                cur() << "          uint64_t _d = 0ULL;\n";
                cur() << "          if (std::isfinite(_dr)) { double _r = std::round(_dr); _d = (_r >= 0.0) ? uint64_t(_r) : uint64_t(int64_t(_r)); }\n";
            } else {
                cur() << "          auto _de = " << emit_expr_vec4(ir, dex, cur_scope_id, -1) << ";\n";
                cur() << "          uint64_t _d = _de.has_xz() ? 0ULL : _de.to_u64();\n";
            }
            cur() << "          uint32_t _wg = ++st.wait_gen; st.pc = " << res_pc << ";\n";
            cur() << "          if (_d == 0) sched.push_inactive(" << run_fn_name << ", _wg);\n";
            if (!g.opt.delayed_nodes.empty() || !g.opt.fg1_gates.empty()) {
                cur() << "          else { if (__builtin_expect(comb_sweep_queued, 0)) comb_sweep(); sched.schedule_at(_d, " << run_fn_name << ", _wg, 0, ivl_rt::REG_ACTIVE); }\n";
            } else {
                cur() << "          else sched.schedule_at(_d, " << run_fn_name << ", _wg, 0, ivl_rt::REG_ACTIVE);\n";
            }
            cur() << "          return;\n";
            cur() << "        }\n";
            cur_pc = res_pc;
            emit_stmt(ivl_stmt_sub_stmt(st), cur_scope_id, inline_depth);
            break;
        }

        case IVL_ST_WAIT: {
            int res_pc = alloc_pc();
            cur() << "        { uint32_t _wg = ++st.wait_gen; st.pc = " << res_pc << "; ";
            unsigned nev = ivl_stmt_nevent(st);
            for (unsigned i = 0; i < nev; ++i) {
                int32_t eid = ir.event_id_of(ivl_stmt_events(st, i));
                if (eid >= 0) {
                    cur() << "ev_w_" << eid << ".push_back({" << run_fn_name << ", _wg}); ";
                }
            }
            cur() << "return; }\n";
            cur_pc = res_pc;
            emit_stmt(ivl_stmt_sub_stmt(st), cur_scope_id, inline_depth);
            break;
        }

        case IVL_ST_CONDIT: {
            int then_pc = alloc_pc();
            int else_pc = alloc_pc();
            int join_pc = alloc_pc();
            std::string cond = emit_expr_cond(ir, ivl_stmt_cond_expr(st), cur_scope_id, -1);
            cur() << "        if (" << cond << ") { st.pc = " << then_pc << "; continue; } else { st.pc = " << else_pc << "; continue; }\n";
            cur_pc = then_pc;
            emit_stmt(ivl_stmt_cond_true(st), cur_scope_id, inline_depth);
            jump(join_pc);
            cur_pc = else_pc;
            if (ivl_stmt_cond_false(st)) {
                emit_stmt(ivl_stmt_cond_false(st), cur_scope_id, inline_depth);
            }
            jump(join_pc);
            cur_pc = join_pc;
            break;
        }

        case IVL_ST_CASE:
        case IVL_ST_CASEX:
        case IVL_ST_CASEZ:
        case IVL_ST_CASER: {
            unsigned cnt = ivl_stmt_case_count(st);
            ivl_expr_t cexpr = ivl_stmt_cond_expr(st);
            int join_pc = alloc_pc();
            std::vector<int> item_pcs(cnt);
            int def_idx = -1;
            for (unsigned i = 0; i < cnt; ++i) {
                item_pcs[i] = alloc_pc();
                if (!ivl_stmt_case_expr(st, i)) def_idx = int(i);
            }

            cur() << "        {\n";
            if (stype == IVL_ST_CASER) {
                cur() << "          double _ce = " << emit_expr_real(ir, cexpr, cur_scope_id, -1) << ";\n";
                for (unsigned i = 0; i < cnt; ++i) {
                    ivl_expr_t ie = ivl_stmt_case_expr(st, i);
                    if (!ie) continue;
                    cur() << "          if (_ce == (" << emit_expr_real(ir, ie, cur_scope_id, -1)
                          << ")) { st.pc = " << item_pcs[i] << "; continue; }\n";
                }
            } else {
                unsigned cw = ivl_expr_width(cexpr);
                for (unsigned i = 0; i < cnt; ++i) {
                    ivl_expr_t ie = ivl_stmt_case_expr(st, i);
                    if (ie && ivl_expr_width(ie) > cw) cw = ivl_expr_width(ie);
                }
                if (cw == 0) cw = 1;
                cur() << "          auto _ce = " << pad_expr(emit_expr_vec4(ir, cexpr, cur_scope_id, -1),
                                                             ivl_expr_width(cexpr), cw, ivl_expr_signed(cexpr) != 0) << ";\n";
                for (unsigned i = 0; i < cnt; ++i) {
                    ivl_expr_t ie = ivl_stmt_case_expr(st, i);
                    if (!ie) continue;
                    std::string iv = pad_expr(emit_expr_vec4(ir, ie, cur_scope_id, -1),
                                              ivl_expr_width(ie), cw, ivl_expr_signed(ie) != 0);
                    std::string mexpr = (stype == IVL_ST_CASE) ? ("_ce.eeq(" + iv + ")")
                                      : (stype == IVL_ST_CASEZ) ? ("_ce.casez_match(" + iv + ")")
                                                                : ("_ce.casex_match(" + iv + ")");
                    cur() << "          if (" << mexpr << ") { st.pc = " << item_pcs[i] << "; continue; }\n";
                }
            }
            if (def_idx < 0) {
                std::string warn = case_warning(ir, st, cur_scope_id, "sched.now");
                if (!warn.empty()) cur() << "          " << warn << "\n";
            }
            cur() << "          st.pc = " << (def_idx >= 0 ? item_pcs[def_idx] : join_pc) << "; continue;\n";
            cur() << "        }\n";

            for (unsigned i = 0; i < cnt; ++i) {
                cur_pc = item_pcs[i];
                emit_stmt(ivl_stmt_case_stmt(st, i), cur_scope_id, inline_depth);
                jump(join_pc);
            }
            cur_pc = join_pc;
            break;
        }

        case IVL_ST_FOREVER: {
            int head_pc = alloc_pc();
            int exit_pc = alloc_pc();
            jump(head_pc);
            cur_pc = head_pc;
            loop_stack.push_back({exit_pc, head_pc});
            emit_stmt(ivl_stmt_sub_stmt(st), cur_scope_id, inline_depth);
            jump(head_pc);
            loop_stack.pop_back();
            cur_pc = exit_pc;
            break;
        }

        case IVL_ST_WHILE: {
            int head_pc = alloc_pc();
            int exit_pc = alloc_pc();
            jump(head_pc);
            cur_pc = head_pc;
            std::string cond = emit_expr_cond(ir, ivl_stmt_cond_expr(st), cur_scope_id, -1);
            cur() << "        if (!(" << cond << ")) { st.pc = " << exit_pc << "; continue; }\n";
            loop_stack.push_back({exit_pc, head_pc});
            emit_stmt(ivl_stmt_sub_stmt(st), cur_scope_id, inline_depth);
            jump(head_pc);
            loop_stack.pop_back();
            cur_pc = exit_pc;
            break;
        }

        case IVL_ST_DO_WHILE: {
            int body_pc = alloc_pc();
            int cond_pc = alloc_pc();
            int exit_pc = alloc_pc();
            jump(body_pc);
            cur_pc = body_pc;
            loop_stack.push_back({exit_pc, cond_pc});
            emit_stmt(ivl_stmt_sub_stmt(st), cur_scope_id, inline_depth);
            jump(cond_pc);
            loop_stack.pop_back();
            cur_pc = cond_pc;
            std::string cond = emit_expr_cond(ir, ivl_stmt_cond_expr(st), cur_scope_id, -1);
            cur() << "        if (" << cond << ") { st.pc = " << body_pc << "; continue; } else { st.pc = " << exit_pc << "; continue; }\n";
            cur_pc = exit_pc;
            break;
        }

        case IVL_ST_FORLOOP: {
            emit_stmt(ivl_stmt_init_stmt(st), cur_scope_id, inline_depth);
            int cond_pc = alloc_pc();
            int step_pc = alloc_pc();
            int exit_pc = alloc_pc();
            jump(cond_pc);
            cur_pc = cond_pc;
            ivl_expr_t ce = ivl_stmt_cond_expr(st);
            if (ce) {
                std::string cond = emit_expr_cond(ir, ce, cur_scope_id, -1);
                cur() << "        if (!(" << cond << ")) { st.pc = " << exit_pc << "; continue; }\n";
            }
            loop_stack.push_back({exit_pc, step_pc});
            emit_stmt(ivl_stmt_sub_stmt(st), cur_scope_id, inline_depth);
            jump(step_pc);
            loop_stack.pop_back();
            cur_pc = step_pc;
            emit_stmt(ivl_stmt_step_stmt(st), cur_scope_id, inline_depth);
            jump(cond_pc);
            cur_pc = exit_pc;
            break;
        }

        case IVL_ST_REPEAT: {
            int rk = next_rep++;
            extra_fields.push_back("uint64_t rep_" + std::to_string(rk) + " = 0;");
            ivl_expr_t ce = ivl_stmt_cond_expr(st);
            cur() << "        { auto _rc = " << emit_expr_vec4(ir, ce, cur_scope_id, -1) << "; ";
            if (ivl_expr_signed(ce)) {
                cur() << "st.rep_" << rk << " = (_rc.has_xz() || _rc.to_i64_signed() <= 0) ? 0ULL : uint64_t(_rc.to_i64_signed()); }\n";
            } else {
                cur() << "st.rep_" << rk << " = _rc.has_xz() ? 0ULL : _rc.to_u64(); }\n";
            }
            int head_pc = alloc_pc();
            int exit_pc = alloc_pc();
            jump(head_pc);
            cur_pc = head_pc;
            cur() << "        if (st.rep_" << rk << " == 0) { st.pc = " << exit_pc << "; continue; }\n";
            cur() << "        --st.rep_" << rk << ";\n";
            loop_stack.push_back({exit_pc, head_pc});
            emit_stmt(ivl_stmt_sub_stmt(st), cur_scope_id, inline_depth);
            jump(head_pc);
            loop_stack.pop_back();
            cur_pc = exit_pc;
            break;
        }

        case IVL_ST_BREAK:
            if (!loop_stack.empty()) jump(loop_stack.back().first);
            break;

        case IVL_ST_CONTINUE:
            if (!loop_stack.empty()) jump(loop_stack.back().second);
            break;

        case IVL_ST_UTASK: {
            ivl_scope_t tsc = ivl_stmt_call(st);
            int32_t tsid = ir.scope_id_of(tsc);
            if (tsid >= 0 && inline_depth < 16) {
                emit_stmt(ivl_scope_def(tsc), tsid, inline_depth + 1);
            }
            break;
        }

        case IVL_ST_FORK: {
            unsigned n = ivl_stmt_block_count(st);
            if (n == 0) break;
            int fid = g.next_fork_id++;
            ivl_scope_t fsc = ivl_stmt_block_scope(st);
            int32_t fsid = fsc ? ir.scope_id_of(fsc) : cur_scope_id;
            extra_fields.push_back("uint32_t fork_rem_" + std::to_string(fid) + " = 0;");
            int join_pc = alloc_pc();

            cur() << "        {\n";
            cur() << "          uint32_t _wg = ++st.wait_gen;\n";
            cur() << "          st.fork_rem_" << fid << " = " << n << ";\n";
            cur() << "          st.pc = " << join_pc << ";\n";
            for (unsigned b = 0; b < n; ++b) {
                std::string bfn = "run_fork_" + std::to_string(fid) + "_" + std::to_string(b);
                std::string bst = "fst_" + std::to_string(fid) + "_" + std::to_string(b);
                cur() << "          " << bst << ".pc = 0; " << bst << ".wait_gen = 0; "
                      << bst << ".parent_wg = _wg; " << bst << ".rem_ptr = &st.fork_rem_" << fid << ";\n";
                cur() << "          sched.push_active(" << bfn << ", 0);\n";

                // Build child SM for branch b
                SmBuilder child(g, bfn);
                child.extra_fields.push_back("uint32_t parent_wg = 0;");
                child.extra_fields.push_back("uint32_t* rem_ptr = nullptr;");
                child.emit_stmt(ivl_stmt_block_stmt(st, b), fsid, inline_depth);
                child.cur() << "        st.pc = 0xFFFFFFFFU;\n";
                child.cur() << "        if (--(*st.rem_ptr) == 0) sched.push_active(" << run_fn_name << ", st.parent_wg);\n";
                child.cur() << "        return;\n";

                std::ostringstream fdecl;
                fdecl << "  struct ForkState_" << fid << "_" << b << " {\n";
                fdecl << "    uint32_t pc = 0;\n";
                fdecl << "    uint32_t wait_gen = 0;\n";
                for (const auto& ef : child.extra_fields) fdecl << "    " << ef << "\n";
                fdecl << "  };\n";
                fdecl << "  ForkState_" << fid << "_" << b << " " << bst << ";\n";
                fdecl << "  void exec_fork_" << fid << "_" << b << "(uint32_t _wg) {\n";
                fdecl << "    auto& st = " << bst << ";\n";
                fdecl << "    if (_wg != st.wait_gen) return;\n";
                fdecl << "    ++st.wait_gen;\n";
                fdecl << "    for (;;) {\n";
                fdecl << "      switch (st.pc) {\n";
                for (size_t c = 0; c < child.cases.size(); ++c) {
                    fdecl << "      case " << c << ": {\n";
                    fdecl << child.cases[c].str();
                    fdecl << "        break;\n      }\n";
                }
                fdecl << "      default: return;\n";
                fdecl << "      }\n";
                fdecl << "    }\n";
                fdecl << "  }\n";
                fdecl << "  static void " << bfn << "(void* _s, uint32_t _wg, uint32_t) {\n";
                fdecl << "    static_cast<Sim*>(_s)->exec_fork_" << fid << "_" << b << "(_wg);\n";
                fdecl << "  }\n";
                g.fork_decls.push_back(fdecl.str());
            }
            cur() << "          return;\n";
            cur() << "        }\n";
            cur_pc = join_pc;
            break;
        }

        default:
            emit_leaf_stmt(cur(), "        ", g, st, cur_scope_id, -1, FinishMode::TIER1_RET);
            break;
    }
}

} // namespace

std::string emit_ufunc_copy_out(const DesignIR& ir, ivl_expr_t actual, ivl_signal_t port,
                                const std::string& val, int32_t cur_scope_id,
                                int32_t cur_func_scope) {
    ivl_signal_t sig = ivl_expr_signal(actual);
    int32_t sid = ir.sig_id_of(sig);
    const SignalInfo& si = ir.sigs[sid];
    std::ostringstream os;
    os << "{ ";
    // The word index is evaluated after the function has returned.
    if (si.is_array) {
        os << "auto _ci = " << emit_expr_vec4(ir, ivl_expr_oper1(actual), cur_scope_id, cur_func_scope) << ";\n";
    }
    if (ivl_signal_data_type(port) == IVL_VT_REAL) {
        emit_real_write(os, "", ir, *copy_out_opt, sid, "_ci", val, false);
    } else {
        std::string v = val;
        if (ivl_signal_width(port) != si.width) {
            v = std::string(ivl_signal_signed(port) ? "ivl_rt::pad_s<" : "ivl_rt::pad_u<") +
                std::to_string(si.width) + ">(" + val + ")";
        }
        emit_sig_write(os, "", ir, *copy_out_opt, sig, si.width, nullptr, false, v, "_ci", "", "", false);
    }
    os << "} ";
    return os.str();
}

void emit_funcs_tasks_and_procs(CodeBuf& out, const DesignIR& ir, const ConeOpt& opt) {
    copy_out_opt = &opt;
    ProcEmitGlobal g(ir, opt);

    // Track per-process Tier-0 armed flag + monitor state
    out.line("uint8_t t0_armed[%zu] = {};", std::max<size_t>(1, ir.procs.size()));
    out.line("static void arm_t0_cb(void* _s, uint32_t _pid, uint32_t) { static_cast<Sim*>(_s)->t0_armed[_pid] = 1; }");
    if (ir.has_monitor) {
        out.line("bool monitor_off = false;");
        out.line("bool mon_pending = false;");
        out.line("int mon_id = -1;");
        out.line("uint32_t mon_gen = 0;");
        out.line("void (*mon_cb)(void*, uint32_t, uint32_t) = nullptr;");
        out.line("void mon_schedule() { mon_pending = true; sched.push_rosync(mon_cb, 0, mon_gen); }");
        out.line("void mon_touch() { if (!monitor_off && !mon_pending) mon_schedule(); }");
        out.line("uint64_t monitor_hash = 0;");
        out.line("uint64_t (*monitor_hash_fn)(void*) = nullptr;");
        // End-of-step fallback for arguments without change events.
        out.line("static void monitor_hook_cb(void* _s) {");
        out.line("  Sim* self = static_cast<Sim*>(_s);");
        out.line("  if (!self->monitor_off && !self->mon_pending && self->monitor_hash_fn(_s) != self->monitor_hash) self->mon_cb(_s, 0, self->mon_gen);");
        out.line("}");
    }
    out.line("");

    // Emit Tier-0 callbacks (member functions proc_t0_* and task_S* are mutually visible inside struct Sim)
    for (const auto& pr : ir.procs) {
        if (pr.is_tier0) {
            out.line("static void proc_t0_cb_%d(void* _s, uint32_t, uint32_t) { static_cast<Sim*>(_s)->proc_t0_%d(); }",
                     pr.id, pr.id);
        }
    }
    out.raw("\n");

    // 1. Emit fire_ev_<id>() for every event
    for (const auto& ev : ir.events) {
        if (ev.tier0_procs.empty() && !ev.has_tier1_waiters && !ev.is_named) continue;
        out.line("void fire_ev_%d() {", ev.id);
        out.indent++;
        int32_t dit = ir.has_dumpvars ? ir.dump_item_of_event(ev.id) : -1;
        if (dit >= 0) {
            out.line("if (__builtin_expect(dumper.var_flags[%d] == 1, 0)) { dumper.var_flags[%d] = 2; dumper.mark_dirty(%d); }",
                     dit, dit, dit);
        }
        if (!ev.tier0_procs.empty()) {
            for (int32_t pid : ev.tier0_procs) {
                out.line("if (__builtin_expect(t0_armed[%d], 1) && !t0_q_%d) { t0_q_%d = true; sched.push_active(proc_t0_cb_%d); }",
                         pid, pid, pid, pid);
            }
        }
        if (ev.has_tier1_waiters || ev.is_named) {
            out.line("if (!ev_w_%d.empty()) {", ev.id);
            out.indent++;
            out.line("auto _w = std::move(ev_w_%d);", ev.id);
            out.line("ev_w_%d.clear();", ev.id);
            out.line("for (const auto& _p : _w) sched.push_active(_p.first, _p.second);");
            out.indent--;
            out.line("}");
        }
        out.indent--;
        out.line("}");
    }
    out.line("");

    // Pre-generate bodies for functions, tasks, Tier-0 procs, and Tier-1 procs into buffers
    // so that NBA / strobe / monitor / fork declarations are emitted BEFORE they are referenced!
    std::ostringstream func_buf;
    std::ostringstream task_buf;
    std::ostringstream proc_buf;

    // 2. Emit functions (IVL_SCT_FUNCTION)
    for (int32_t fsid : ir.func_scopes) {
        ivl_scope_t fsc = ir.scopes[fsid].scope;
        bool is_auto = ir.scopes[fsid].is_auto;
        int32_t auto_root = ir.scopes[fsid].auto_root_id;
        bool ret_real = (ivl_scope_func_type(fsc) == IVL_VT_REAL);
        std::string rtype = ret_real ? "double" : vec4_type(ivl_scope_func_width(fsc));
        unsigned np = ivl_scope_ports(fsc);

        func_buf << "  void fn_body_S" << fsid << "() {\n";
        emit_nonsuspend_stmt(func_buf, "    ", g, ivl_scope_def(fsc), fsid, fsid, FinishMode::VOID_RET, "");
        func_buf << "  }\n";

        func_buf << "  " << rtype << " fn_S" << fsid << "(";
        for (unsigned i = 1; i < np; ++i) {
            if (i > 1) func_buf << ", ";
            ivl_signal_t p = ivl_scope_port(fsc, i);
            std::string atype = (ivl_signal_data_type(p) == IVL_VT_REAL) ? "double" : vec4_type(ivl_signal_width(p));
            ivl_signal_port_t dir = ivl_signal_port(p);
            if (dir == IVL_SIP_OUTPUT || dir == IVL_SIP_INOUT) atype += "&";
            else if (atype != "double") atype = "const " + atype + "&";
            func_buf << atype;
            func_buf << " _arg" << i;
        }
        func_buf << ") {\n";

        if (is_auto && auto_root == fsid) {
            func_buf << "    alloc_S" << fsid << "();\n";
            func_buf << "    enter_S" << fsid << "();\n";
        }
        for (unsigned i = 1; i < np; ++i) {
            ivl_signal_t p = ivl_scope_port(fsc, i);
            int32_t psid = ir.sig_id_of(p);
            if (psid < 0 || ivl_signal_port(p) == IVL_SIP_OUTPUT) continue;
            const SignalInfo& psi = ir.sigs[psid];
            std::string aval = "_arg" + std::to_string(i);
            if (!psi.is_real && psi.is_bool) aval = "(" + aval + ").cast_bool()";
            if (psi.is_auto) {
                func_buf << "    wt_S" << ir.scopes[psi.scope_id].auto_root_id << "->v_" << psid << " = " << aval << ";\n";
            } else if (psi.nex_id >= 0 && !ir.nexuses[psi.nex_id].is_const) {
                func_buf << "    set_n" << psi.nex_id << "(" << aval << ");\n";
            }
        }

        func_buf << "    fn_body_S" << fsid << "();\n";

        int32_t ret_sid = (np > 0) ? ir.sig_id_of(ivl_scope_port(fsc, 0)) : -1;
        if (ret_sid >= 0) {
            func_buf << "    auto _ret = " << sig_read_expr(ir, ret_sid, fsid) << ";\n";
        } else {
            func_buf << "    " << rtype << " _ret{};\n";
        }
        for (unsigned i = 1; i < np; ++i) {
            ivl_signal_t p = ivl_scope_port(fsc, i);
            ivl_signal_port_t dir = ivl_signal_port(p);
            if (dir != IVL_SIP_OUTPUT && dir != IVL_SIP_INOUT) continue;
            func_buf << "    _arg" << i << " = " << sig_read_expr(ir, ir.sig_id_of(p), fsid) << ";\n";
        }
        if (is_auto && auto_root == fsid) {
            func_buf << "    leave_S" << fsid << "();\n";
            func_buf << "    free_S" << fsid << "();\n";
        }
        func_buf << "    return _ret;\n";
        func_buf << "  }\n";
    }

    // 3. Emit non-suspending tasks (IVL_SCT_TASK)
    for (int32_t tsid : ir.task_scopes) {
        ivl_scope_t tsc = ir.scopes[tsid].scope;
        if (stmt_can_suspend(ivl_scope_def(tsc), ir)) continue;
        task_buf << "  void task_S" << tsid << "() {\n";
        emit_nonsuspend_stmt(task_buf, "    ", g, ivl_scope_def(tsc), tsid, -1, FinishMode::VOID_RET, "");
        task_buf << "  }\n";
    }

    // 4. Emit processes (Tier-0 and Tier-1)
    std::vector<int32_t> final_procs;
    for (const auto& pr : ir.procs) {
        if (pr.ptype == IVL_PR_FINAL) {
            final_procs.push_back(pr.id);
            proc_buf << "  void proc_final_" << pr.id << "() {\n";
            emit_nonsuspend_stmt(proc_buf, "    ", g, ivl_process_stmt(pr.proc), pr.scope_id, -1, FinishMode::VOID_RET, "");
            proc_buf << "  }\n";
            continue;
        }

        if (pr.is_tier0) {
            proc_buf << "  void proc_t0_" << pr.id << "() {\n";
            proc_buf << "    if (__builtin_expect(comb_sweep_queued, 0)) comb_sweep();\n";
            emit_nonsuspend_stmt(proc_buf, "    ", g, pr.tier0_body, pr.scope_id, -1, FinishMode::VOID_RET, "");
            proc_buf << "    t0_q_" << pr.id << " = false;\n";
            proc_buf << "  }\n";
            continue;
        }

        // Tier-1 process
        ivl_statement_t st = ivl_process_stmt(pr.proc);
        bool is_always = (pr.ptype == IVL_PR_ALWAYS || pr.ptype == IVL_PR_ALWAYS_FF ||
                          pr.ptype == IVL_PR_ALWAYS_COMB || pr.ptype == IVL_PR_ALWAYS_LATCH);
        bool can_susp = stmt_can_suspend(st, ir);

        if (!can_susp && !is_always) {
            // Simple non-suspending initial block: no state machine needed!
            proc_buf << "  void exec_proc_" << pr.id << "() {\n";
            emit_nonsuspend_stmt(proc_buf, "    ", g, st, pr.scope_id, -1, FinishMode::VOID_RET, "");
            proc_buf << "  }\n";
            proc_buf << "  static void run_proc_" << pr.id << "(void* _s, uint32_t, uint32_t) {\n";
            proc_buf << "    static_cast<Sim*>(_s)->exec_proc_" << pr.id << "();\n";
            proc_buf << "  }\n";
            continue;
        }

        std::string rfn = "run_proc_" + std::to_string(pr.id);
        SmBuilder sm(g, rfn);
        sm.emit_stmt(st, pr.scope_id);
        if (is_always) {
            sm.cur() << "        st.pc = 0; continue;\n";
        } else {
            sm.cur() << "        st.pc = 0xFFFFFFFFU; return;\n";
        }

        proc_buf << "  struct ProcState_" << pr.id << " {\n";
        proc_buf << "    uint32_t pc = 0;\n";
        proc_buf << "    uint32_t wait_gen = 0;\n";
        for (const auto& ef : sm.extra_fields) {
            proc_buf << "    " << ef << "\n";
        }
        proc_buf << "  };\n";
        proc_buf << "  ProcState_" << pr.id << " pst_" << pr.id << ";\n";
        proc_buf << "  static void " << rfn << "(void* _s, uint32_t _wg, uint32_t) {\n";
        proc_buf << "    static_cast<Sim*>(_s)->exec_proc_" << pr.id << "(_wg);\n";
        proc_buf << "  }\n";
        proc_buf << "  void exec_proc_" << pr.id << "(uint32_t _wg) {\n";
        proc_buf << "    auto& st = pst_" << pr.id << ";\n";
        proc_buf << "    if (_wg != st.wait_gen) return;\n";
        proc_buf << "    ++st.wait_gen;\n";
        proc_buf << "    for (;;) {\n";
        proc_buf << "      switch (st.pc) {\n";
        for (size_t c = 0; c < sm.cases.size(); ++c) {
            proc_buf << "      case " << c << ": {\n";
            proc_buf << sm.cases[c].str();
            proc_buf << "        break;\n      }\n";
        }
        proc_buf << "      default: return;\n";
        proc_buf << "      }\n";
        proc_buf << "    }\n";
        proc_buf << "  }\n";
    }

    // Emit collected helper declarations (NB triggers, NBAs, strobes, monitors, forks)
    if (g.has_nb_trigger) {
        for (size_t eid = 0; eid < g.nb_trig_used.size(); ++eid) {
            if (g.nb_trig_used[eid]) {
                out.line("static void nb_trig_cb_%zu(void* _s, uint32_t, uint32_t) { static_cast<Sim*>(_s)->fire_ev_%zu(); }",
                         eid, eid);
            }
        }
    }
    for (const auto& s : g.nba_decls) out.raw("%s", s.c_str());
    if (!g.nba64_targets.empty()) {
        const size_t N64_CHUNK = 512;
        size_t n64_chunks = (g.nba64_targets.size() + N64_CHUNK - 1) / N64_CHUNK;
        for (size_t ch = 0; ch < n64_chunks; ++ch) {
            size_t lo = ch * N64_CHUNK;
            size_t hi = std::min(g.nba64_targets.size(), lo + N64_CHUNK);
            out.line("static void nba64_chunk_%zu(void* _s, uint32_t _nid, uint64_t _a, uint64_t _b) {", ch);
            out.indent++;
            out.line("Sim* self = static_cast<Sim*>(_s);");
            out.line("switch (_nid) {");
            for (size_t i = lo; i < hi; ++i) {
                int32_t nid = g.nba64_targets[i];
                unsigned w = ir.nexuses[nid].width;
                out.line("case %dU: self->set_n%d(ivl_rt::Vec4<%u>::from_raw(_a, _b)); break;", nid, nid, w);
            }
            out.line("default: break;");
            out.line("}");
            out.indent--;
            out.line("}");
        }
    }
    for (const auto& s : g.strobe_decls) out.raw("%s", s.c_str());
    for (const auto& s : g.monitor_decls) out.raw("%s", s.c_str());

    for (const auto& s : g.fork_decls) out.raw("%s", s.c_str());

    // Emit functions, tasks, processes
    out.raw("%s", func_buf.str().c_str());
    out.raw("%s", task_buf.str().c_str());
    out.raw("%s", proc_buf.str().c_str());

    // 5. Final hook
    if (!final_procs.empty()) {
        out.line("static void run_final_cb(void* _s) {");
        out.indent++;
        out.line("Sim* self = static_cast<Sim*>(_s);");
        for (int32_t pid : final_procs) {
            out.line("self->sched.proc_abort = false;");
            out.line("self->proc_final_%d();", pid);
            out.line("if (self->sched.finish_req) return;");
        }
        out.indent--;
        out.line("}");
    }

    // 6. Emit init_consts() (runs in active_q after $push processes, before normal processes, matching vvp C4<> schedule_set_vector)
    // Helper to find driver slot for init
    auto find_slot = [&](int32_t nex_id, DriverKind dk, int32_t obj_id) -> int32_t {
        const NexInfo& nx = ir.nexuses[nex_id];
        if (nx.is_disjoint_part_pv || opt.nex_resolv_in_fg1[nex_id]) return -1;
        bool needs_resolv = (nx.drivers.size() > 1) ||
                            (nx.stype == IVL_SIT_TRI0 || nx.stype == IVL_SIT_TRI1);
        if (!needs_resolv) return -1;
        for (size_t i = 0; i < nx.drivers.size(); ++i) {
            if (nx.drivers[i].kind == dk && nx.drivers[i].obj_id == obj_id) return int32_t(i);
        }
        return -1;
    };

    out.line("void init_consts() {");
    out.indent++;
    // Init zero-delay constants into non-const nexuses
    for (const auto& c : ir.consts) {
        if (c.delay.has_delay || c.out_nex < 0) continue;
        const NexInfo& nx = ir.nexuses[c.out_nex];
        if (nx.is_const || nx.is_dead || nx.is_inlined || nx.fg1_internal || opt.nex_resolv_in_fg1[c.out_nex]) continue;
        if (nx.vtype == IVL_VT_REAL) {
            out.line("set_n%d(%s);", c.out_nex, format_real_lit(ivl_const_real(c.con)).c_str());
            continue;
        }
        std::string lit = vec4_lit_from_bits(ivl_const_bits(c.con), ivl_const_width(c.con));
        int32_t slot = find_slot(c.out_nex, DriverKind::CONST, c.id);
        if (slot >= 0) {
            bool is_wired = (nx.stype == IVL_SIT_TRIAND || nx.stype == IVL_SIT_TRIOR);
            if (is_wired) {
                out.line("drv_%d_%d = %s;", c.out_nex, slot, lit.c_str());
            } else {
                out.line("drv_%d_%d = ivl_rt::Vec8<%u>::from_vec4(%s, %u, %u);",
                         c.out_nex, slot, nx.width, lit.c_str(), c.str0, c.str1);
            }
            if (opt.nex_resolv_topo[c.out_nex] >= 0) {
                out.line("mark_comb_dirty(%d);", opt.nex_resolv_topo[c.out_nex]);
            }
        } else if (nx.store_vec8) {
            out.line("set_s8_%d(ivl_rt::Vec8<%u>::from_vec4(%s, %u, %u));",
                     c.out_nex, nx.width, lit.c_str(), c.str0, c.str1);
            for (int32_t tid : opt.nex_comb_fanout[c.out_nex]) {
                out.line("mark_comb_dirty(%d);", tid);
            }
            for (int32_t did : opt.nex_delayed_fanout[c.out_nex]) {
                out.line("mark_del_dirty(%d);", did);
            }
        } else {
            out.line("set_n%d(%s);", c.out_nex, lit.c_str());
            for (int32_t tid : opt.nex_comb_fanout[c.out_nex]) {
                out.line("mark_comb_dirty(%d);", tid);
            }
            for (int32_t did : opt.nex_delayed_fanout[c.out_nex]) {
                out.line("mark_del_dirty(%d);", did);
            }
        }
    }

    // Init PULLUP / PULLDOWN logics
    for (const auto& l : ir.logics) {
        if (l.elided || l.out_nex < 0) continue;
        ivl_logic_t lt = ivl_logic_type(l.log);
        if (lt != IVL_LO_PULLUP && lt != IVL_LO_PULLDOWN) continue;
        const NexInfo& nx = ir.nexuses[l.out_nex];
        if (nx.is_const || nx.is_dead || nx.is_inlined || nx.fg1_internal || opt.nex_resolv_in_fg1[l.out_nex]) continue;
        DriverKind dk = (lt == IVL_LO_PULLUP) ? DriverKind::PULLUP : DriverKind::PULLDOWN;
        std::string bits(nx.width, (lt == IVL_LO_PULLUP) ? '1' : '0');
        std::string lit = vec4_lit_from_bits(bits.c_str(), nx.width);
        int32_t slot = find_slot(l.out_nex, dk, l.id);
        if (slot >= 0) {
            bool is_wired = (nx.stype == IVL_SIT_TRIAND || nx.stype == IVL_SIT_TRIOR);
            if (is_wired) {
                out.line("drv_%d_%d = %s;", l.out_nex, slot, lit.c_str());
            } else {
                out.line("drv_%d_%d = ivl_rt::Vec8<%u>::from_vec4(%s, %u, %u);",
                         l.out_nex, slot, nx.width, lit.c_str(), l.str0, l.str1);
            }
            if (opt.nex_resolv_topo[l.out_nex] >= 0) {
                out.line("mark_comb_dirty(%d);", opt.nex_resolv_topo[l.out_nex]);
            }
        } else if (nx.store_vec8) {
            out.line("set_s8_%d(ivl_rt::Vec8<%u>::from_vec4(%s, %u, %u));",
                     l.out_nex, nx.width, lit.c_str(), l.str0, l.str1);
        } else {
            out.line("set_n%d(%s);", l.out_nex, lit.c_str());
        }
    }
    // Run full initial combinational sweep. Like vvp, every function call is
    // evaluated at time 0, also when none of its inputs ever changes. A call
    // with no constant input is left to init_ufunc(), which runs after the
    // processes, so that it sees what they assign at time 0.
    std::vector<uint64_t> ufunc_wait((opt.comb_nodes.size() + 63) / 64, 0);
    for (size_t tid = 0; tid < opt.comb_nodes.size(); ++tid) {
        const CombNode& cn = opt.comb_nodes[tid];
        if (cn.kind != CombKind::LPM || ivl_lpm_type(ir.lpms[cn.obj_id].lpm) != IVL_LPM_UFUNC) continue;
        bool any_const_in = ir.lpms[cn.obj_id].in_nex.empty();
        for (int32_t inx : ir.lpms[cn.obj_id].in_nex) {
            if (inx >= 0 && (ir.nexuses[inx].is_const ||
                (ir.nexuses[inx].drivers.size() == 1 && ir.nexuses[inx].drivers[0].kind == DriverKind::CONST))) {
                any_const_in = true;
                break;
            }
        }
        if (!any_const_in) ufunc_wait[tid >> 6] |= (1ULL << (tid & 63));
    }
    if (!opt.comb_nodes.empty()) {
        out.line("for (uint32_t _t = 0; _t < %zu; ++_t) if (!ufunc_waits(_t)) comb_dirty[_t >> 6] |= (1ULL << (_t & 63));",
                 opt.comb_nodes.size());
        // Calls already marked by an input change are evaluated now.
        for (size_t w = 0; w < ufunc_wait.size(); ++w) {
            if (ufunc_wait[w]) out.line("ufunc_seen[%zu] = comb_dirty[%zu];", w, w);
        }
        out.line("comb_sweep();");
    } else {
        out.line("if (comb_sweep_queued) comb_sweep();");
    }
    out.indent--;
    out.line("}");
    out.line("static void init_consts_cb(void* _s, uint32_t, uint32_t) { static_cast<Sim*>(_s)->init_consts(); }");

    bool has_ufunc_wait = false;
    if (!opt.comb_nodes.empty()) {
        std::string words;
        for (uint64_t w : ufunc_wait) {
            char buf[32];
            std::snprintf(buf, sizeof(buf), "0x%llxULL,", static_cast<unsigned long long>(w));
            words += buf;
            has_ufunc_wait = has_ufunc_wait || (w != 0);
        }
        out.line("static bool ufunc_waits(uint32_t _t) {");
        out.line("  static constexpr uint64_t _w[] = {%s};", words.c_str());
        out.line("  return (_w[_t >> 6] >> (_t & 63)) & 1ULL;");
        out.line("}");
    }
    if (has_ufunc_wait) {
        out.line("uint64_t ufunc_seen[%zu] = {};", ufunc_wait.size());
        out.line("static void init_ufunc_cb(void* _s, uint32_t, uint32_t) {");
        out.indent++;
        out.line("Sim* self = static_cast<Sim*>(_s);");
        out.line("for (uint32_t _t = 0; _t < %zu; ++_t)", opt.comb_nodes.size());
        out.line("  if (ufunc_waits(_t) && !((self->ufunc_seen[_t >> 6] >> (_t & 63)) & 1ULL)) self->mark_comb_dirty(_t);");
        out.indent--;
        out.line("}");
    }

    // 7. Emit init_sim()
    out.line("void init_sim() {");
    out.indent++;
    out.line("ivl_rt::init_resolve_lut();");
    out.line("ivl_rt::reset_timeformat(%d);", ir.time_precision);

    // Init static unpacked non-real reg arrays (skip wire arrays with word_nex_ids)
    for (const auto& s : ir.sigs) {
        if (!s.is_array || s.is_auto || s.is_real || !s.word_nex_ids.empty()) continue;
        out.line("for (unsigned _i = 0; _i < %u; ++_i) arr_%d[_i] = %s::%s();",
                 s.array_count, s.id, vec4_type(s.width).c_str(), s.is_bool ? "zero" : "all_x");
    }

    // Initial RESOLV/PART_PV + async FF + fg1 + delayed evaluation BEFORE any process is armed
    {
        bool any_pre_comb = false;
        for (size_t tid = 0; tid < opt.comb_nodes.size(); ++tid) {
            const CombNode& cn = opt.comb_nodes[tid];
            if (cn.kind == CombKind::RESOLV ||
                (cn.kind == CombKind::LPM && ivl_lpm_type(ir.lpms[cn.obj_id].lpm) == IVL_LPM_PART_PV)) {
                out.line("comb_dirty[%zu] |= (1ULL << %zu);", tid >> 6, tid & 63);
                any_pre_comb = true;
            }
        }
        if (any_pre_comb) {
            out.line("comb_sweep();");
        }
    }
    {
        bool any_async_ff = false;
        for (int32_t fid : opt.ff_lpms) {
            const LpmInfo& lp = ir.lpms[fid];
            if (lp.aclr_nex >= 0 || lp.aset_nex >= 0) {
                out.line("eval_ff_%d(false);", fid);
                any_async_ff = true;
            }
        }
        if (any_async_ff && !opt.comb_nodes.empty()) {
            out.line("comb_sweep();");
        }
    }
    if (!opt.fg1_gates.empty()) {
        out.line("init_fg1();");
    }
    if (!opt.delayed_nodes.empty()) {
        out.line("for (uint32_t _d = 0; _d < %zu; ++_d) del_dirty[_d >> 6] |= (1ULL << (_d & 63));",
                 opt.delayed_nodes.size());
        out.line("comb_sweep();");
    }

    // Stage 0: _ivl_schedule_init processes in start_q
    for (const auto& pr : ir.procs) {
        if (pr.ptype == IVL_PR_FINAL) continue;
        if (pr.init_flag && !pr.is_tier0) {
            out.line("sched.push_start(run_proc_%d, 0);", pr.id);
        }
    }

    // As in vvp, nets driven by initialized variables settle before any other
    // process can wait on them, so declaration initializers make no events.
    bool has_init = false;
    for (const auto& pr : ir.procs) {
        if (pr.ptype != IVL_PR_FINAL && pr.init_flag && !pr.is_tier0) has_init = true;
    }
    if (has_init && (!opt.comb_nodes.empty() || !opt.delayed_nodes.empty())) {
        out.line("sched.push_start(comb_sweep_cb, 0);");
    }

    // Stage A: $push processes (always @*, always_comb, always_latch) arm/run before constant propagation
    for (const auto& pr : ir.procs) {
        if (pr.ptype == IVL_PR_FINAL) continue;
        if (!pr.init_flag && pr.push_flag) {
            if (pr.is_tier0) {
                out.line("sched.push_active(arm_t0_cb, %dU);", pr.id);
            } else {
                out.line("sched.push_active(run_proc_%d, 0);", pr.id);
            }
        }
    }

    // Stage B: structural constant & pullup/pulldown propagation
    out.line("sched.push_active(init_consts_cb);");

    // Stage C: normal non-$init, non-$push processes in declaration order
    for (const auto& pr : ir.procs) {
        if (pr.ptype == IVL_PR_FINAL) continue;
        if (!pr.init_flag && !pr.push_flag) {
            if (pr.is_tier0) {
                out.line("sched.push_active(arm_t0_cb, %dU);", pr.id);
            } else {
                out.line("sched.push_active(run_proc_%d, 0);", pr.id);
            }
        }
    }

    if (has_ufunc_wait) {
        out.line("sched.push_active(init_ufunc_cb);");
    }

    // Stage D: Tier-0 t0_trigger processes in inactive_q
    for (const auto& pr : ir.procs) {
        if (pr.ptype == IVL_PR_FINAL) continue;
        if (pr.is_tier0 && pr.tier0_t0_trigger) {
            out.line("t0_q_%d = true; sched.push_inactive(proc_t0_cb_%d);", pr.id, pr.id);
        }
    }

    if (!final_procs.empty()) {
        out.line("sched.final_hook = run_final_cb;");
    }

    out.indent--;
    out.line("}");

    // Close struct Sim
    out.indent--;
    out.line("};");
    out.line("");

    // 7. Emit main()
    out.line("int main(int argc, char** argv) {");
    out.indent++;
    out.line("Sim* sim = new Sim();");
    out.line("sim->dumper.parse_args(argc, argv);");
    out.line("sim->init_wave_meta();");
    out.line("sim->init_sim();");
    out.line("sim->sched.run(sim);");
    out.line("sim->dumper.close(sim->sched.now);");
    out.line("int rc = sim->sched.exit_code;");
    out.line("delete sim;");
    out.line("return rc;");
    out.indent--;
    out.line("}");
}

} // namespace tgt_cpp
