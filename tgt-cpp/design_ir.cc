#include "design_ir.h"
#include "emit.h"

#include <algorithm>
#include <cassert>
#include <cstring>

namespace tgt_cpp {

static void sorry_msg(DesignIR& ir, const char* file, unsigned line, const char* msg) {
    std::fprintf(stderr, "%s:%u: tgt-cpp: sorry: %s\n",
                 file ? file : "<unknown>", line, msg);
    ir.errors += 1;
}

bool extract_const_u64(ivl_expr_t e, uint64_t& out) {
    if (!e) return false;
    switch (ivl_expr_type(e)) {
        case IVL_EX_ULONG:
            out = ivl_expr_uvalue(e);
            return true;
        case IVL_EX_DELAY:
            out = ivl_expr_delay_val(e);
            return true;
        case IVL_EX_NUMBER: {
            unsigned wid = ivl_expr_width(e);
            const char* bits = ivl_expr_bits(e);
            uint64_t v = 0;
            for (unsigned i = 0; i < wid; ++i) {
                char c = bits[i];
                if (c != '0' && c != '1') return false;
                if (c == '1') {
                    if (i >= 64) return false;
                    v |= (1ULL << i);
                }
            }
            out = v;
            return true;
        }
        default:
            return false;
    }
}

DelaySpec extract_delay(ivl_expr_t r, ivl_expr_t f, ivl_expr_t d, int scope_units) {
    DelaySpec ds;
    ds.scope_units = scope_units;
    if (!r && !f && !d) return ds;
    ds.has_delay = true;
    ds.has_explicit_decay = (d != nullptr);
    ds.rise_expr = r;
    ds.fall_expr = f ? f : r;
    ds.decay_expr = d ? d : ds.fall_expr;
    uint64_t vr = 0, vf = 0, vd = 0;
    if (extract_const_u64(ds.rise_expr, vr) &&
        extract_const_u64(ds.fall_expr, vf) &&
        (d == nullptr || extract_const_u64(ds.decay_expr, vd))) {
        ds.is_const = true;
        ds.rise = vr;
        ds.fall = vf;
        if (d != nullptr) {
            ds.decay = vd;
        } else if (f != nullptr) {
            ds.decay = std::min(vr, vf);
        } else {
            ds.decay = vr;
        }
    } else {
        ds.is_const = false;
    }
    return ds;
}

std::string escape_c_string(const char* s) {
    std::string out;
    if (!s) return out;
    for (const unsigned char* p = reinterpret_cast<const unsigned char*>(s); *p; ++p) {
        unsigned char c = *p;
        if (c == '\\') out += "\\\\";
        else if (c == '"') out += "\\\"";
        else if (c == '\n') out += "\\n";
        else if (c == '\r') out += "\\r";
        else if (c == '\t') out += "\\t";
        else if (c >= 32 && c < 127) out.push_back(char(c));
        else {
            char buf[8];
            std::snprintf(buf, sizeof(buf), "\\x%02x", c);
            out += buf;
        }
    }
    return out;
}

std::string escape_c_string_len(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (unsigned char c : s) {
        if (c == '\\') out += "\\\\";
        else if (c == '"') out += "\\\"";
        else if (c == '\n') out += "\\n";
        else if (c == '\r') out += "\\r";
        else if (c == '\t') out += "\\t";
        else if (c >= 32 && c < 127) out.push_back(char(c));
        else {
            char buf[8];
            std::snprintf(buf, sizeof(buf), "\\%03o", c);
            out += buf;
        }
    }
    return out;
}

std::string unescape_ivl_string(const char* s) {
    std::string out;
    if (!s) return out;
    for (const char* p = s; *p; ) {
        if (*p == '\\' && p[1] >= '0' && p[1] <= '7' &&
            p[2] >= '0' && p[2] <= '7' && p[3] >= '0' && p[3] <= '7') {
            unsigned val = unsigned(p[1] - '0') * 64U +
                           unsigned(p[2] - '0') * 8U +
                           unsigned(p[3] - '0');
            out.push_back(char(val));
            p += 4;
        } else {
            out.push_back(*p++);
        }
    }
    return out;
}

static bool stmt_can_suspend_impl(ivl_statement_t st, const DesignIR& ir,
                                  std::unordered_set<ivl_scope_t>& visited) {
    if (!st) return false;
    switch (ivl_statement_type(st)) {
        case IVL_ST_DELAY:
        case IVL_ST_DELAYX:
        case IVL_ST_WAIT:
        case IVL_ST_FORK:
        case IVL_ST_FORK_JOIN_ANY:
        case IVL_ST_FORK_JOIN_NONE:
            return true;
        case IVL_ST_BLOCK: {
            unsigned n = ivl_stmt_block_count(st);
            for (unsigned i = 0; i < n; ++i) {
                if (stmt_can_suspend_impl(ivl_stmt_block_stmt(st, i), ir, visited)) return true;
            }
            return false;
        }
        case IVL_ST_CONDIT:
            return stmt_can_suspend_impl(ivl_stmt_cond_true(st), ir, visited) ||
                   stmt_can_suspend_impl(ivl_stmt_cond_false(st), ir, visited);
        case IVL_ST_CASE:
        case IVL_ST_CASEX:
        case IVL_ST_CASEZ:
        case IVL_ST_CASER: {
            unsigned n = ivl_stmt_case_count(st);
            for (unsigned i = 0; i < n; ++i) {
                if (stmt_can_suspend_impl(ivl_stmt_case_stmt(st, i), ir, visited)) return true;
            }
            return false;
        }
        case IVL_ST_FORLOOP:
            return stmt_can_suspend_impl(ivl_stmt_init_stmt(st), ir, visited) ||
                   stmt_can_suspend_impl(ivl_stmt_sub_stmt(st), ir, visited) ||
                   stmt_can_suspend_impl(ivl_stmt_step_stmt(st), ir, visited);
        case IVL_ST_WHILE:
        case IVL_ST_DO_WHILE:
        case IVL_ST_REPEAT:
        case IVL_ST_FOREVER:
            return stmt_can_suspend_impl(ivl_stmt_sub_stmt(st), ir, visited);
        case IVL_ST_UTASK: {
            ivl_scope_t sc = ivl_stmt_call(st);
            if (!sc) return false;
            if (!visited.insert(sc).second) return false;
            return stmt_can_suspend_impl(ivl_scope_def(sc), ir, visited);
        }
        default:
            return false;
    }
}

// True if the body of function `fsc` can only write its own variables, none of
// them a ref formal. Passing a ref argument by value is then not observable.
static bool body_only_writes_locals(ivl_statement_t st, ivl_scope_t fsc) {
    if (!st) return true;
    auto pure = [](ivl_expr_t ex) { return !expr_has_side_effect(ex); };
    switch (ivl_statement_type(st)) {
        case IVL_ST_NOOP:
        case IVL_ST_DISABLE:
        case IVL_ST_ALLOC:
        case IVL_ST_FREE:
            return true;
        case IVL_ST_ASSIGN:
            for (unsigned i = 0; i < ivl_stmt_lvals(st); ++i) {
                ivl_signal_t sig = ivl_lval_sig(ivl_stmt_lval(st, i));
                if (!sig || ivl_signal_port(sig) == IVL_SIP_REF) return false;
                ivl_scope_t sc = ivl_signal_scope(sig);
                while (sc && sc != fsc) sc = ivl_scope_parent(sc);
                if (!sc || !pure(ivl_lval_idx(ivl_stmt_lval(st, i)))) return false;
            }
            return pure(ivl_stmt_rval(st));
        case IVL_ST_BLOCK:
            for (unsigned i = 0; i < ivl_stmt_block_count(st); ++i)
                if (!body_only_writes_locals(ivl_stmt_block_stmt(st, i), fsc)) return false;
            return true;
        case IVL_ST_CONDIT:
            return pure(ivl_stmt_cond_expr(st)) && body_only_writes_locals(ivl_stmt_cond_true(st), fsc) &&
                   body_only_writes_locals(ivl_stmt_cond_false(st), fsc);
        case IVL_ST_CASE:
        case IVL_ST_CASEX:
        case IVL_ST_CASEZ:
        case IVL_ST_CASER:
            for (unsigned i = 0; i < ivl_stmt_case_count(st); ++i)
                if (!body_only_writes_locals(ivl_stmt_case_stmt(st, i), fsc)) return false;
            return pure(ivl_stmt_cond_expr(st));
        case IVL_ST_FORLOOP:
            return pure(ivl_stmt_cond_expr(st)) && body_only_writes_locals(ivl_stmt_init_stmt(st), fsc) &&
                   body_only_writes_locals(ivl_stmt_sub_stmt(st), fsc) &&
                   body_only_writes_locals(ivl_stmt_step_stmt(st), fsc);
        case IVL_ST_WHILE:
        case IVL_ST_REPEAT:
        case IVL_ST_DO_WHILE:
            return pure(ivl_stmt_cond_expr(st)) && body_only_writes_locals(ivl_stmt_sub_stmt(st), fsc);
        case IVL_ST_FOREVER:
            return body_only_writes_locals(ivl_stmt_sub_stmt(st), fsc);
        default:
            return false;
    }
}

bool stmt_can_suspend(ivl_statement_t st, const DesignIR& ir) {
    std::unordered_set<ivl_scope_t> visited;
    return stmt_can_suspend_impl(st, ir, visited);
}

int32_t DesignIR::find_canon_nex(int32_t id) const {
    if (id < 0) return -1;
    while (nexuses[id].canon_id != id) {
        id = nexuses[id].canon_id;
    }
    return id;
}

int32_t DesignIR::nex_id_of(ivl_nexus_t n) const {
    if (!n) return -1;
    auto it = nex_map.find(n);
    if (it == nex_map.end()) return -1;
    return find_canon_nex(it->second);
}

int32_t DesignIR::sig_id_of(ivl_signal_t s) const {
    if (!s) return -1;
    auto it = sig_map.find(s);
    return (it == sig_map.end()) ? -1 : it->second;
}

int32_t DesignIR::scope_id_of(ivl_scope_t sc) const {
    if (!sc) return -1;
    auto it = scope_map.find(sc);
    return (it == scope_map.end()) ? -1 : it->second;
}

int32_t DesignIR::event_id_of(ivl_event_t ev) const {
    if (!ev) return -1;
    auto it = event_map.find(ev);
    return (it == event_map.end()) ? -1 : it->second;
}

int32_t DesignIR::get_or_add_nex(ivl_nexus_t n) {
    if (!n) return -1;
    auto it = nex_map.find(n);
    if (it != nex_map.end()) return it->second;
    int32_t id = int32_t(nexuses.size());
    NexInfo info;
    info.id = id;
    info.canon_id = id;
    info.raw_nex = n;
    nexuses.push_back(std::move(info));
    nex_map[n] = id;
    return id;
}

void DesignIR::collect_scope(ivl_scope_t sc, int32_t parent_id) {
    int32_t sid = int32_t(scopes.size());
    int scope_units = ivl_scope_time_units(sc);
    ScopeInfo si;
    si.id = sid;
    si.scope = sc;
    si.parent_id = parent_id;
    si.is_auto = (ivl_scope_is_auto(sc) != 0);
    if (si.is_auto) {
        si.auto_root_id = (parent_id >= 0 && scopes[parent_id].is_auto)
                              ? scopes[parent_id].auto_root_id
                              : sid;
    }
    scopes.push_back(std::move(si));
    scope_map[sc] = sid;

    if (ivl_scope_classes(sc) > 0) {
        sorry_msg(*this, ivl_scope_file(sc), ivl_scope_lineno(sc), "SystemVerilog classes are not supported in tgt-cpp yet");
        return;
    }
    if (ivl_scope_switches(sc) > 0) {
        sorry_msg(*this, ivl_scope_file(sc), ivl_scope_lineno(sc), "tran switches are not supported in tgt-cpp yet");
        return;
    }
    if (ivl_scope_setupholds(sc) > 0 || ivl_scope_setups(sc) > 0 || ivl_scope_holds(sc) > 0 ||
        ivl_scope_widths(sc) > 0 || ivl_scope_periods(sc) > 0 || ivl_scope_recoveries(sc) > 0 ||
        ivl_scope_removals(sc) > 0 || ivl_scope_recrems(sc) > 0) {
        sorry_msg(*this, ivl_scope_file(sc), ivl_scope_lineno(sc), "specify timing checks are not supported in tgt-cpp yet");
        return;
    }

    ivl_scope_type_t stype = ivl_scope_type(sc);
    if (stype == IVL_SCT_FUNCTION) {
        if (ivl_scope_func_type(sc) == IVL_VT_VOID) {
            sorry_msg(*this, ivl_scope_file(sc), ivl_scope_lineno(sc), "void functions are not supported in tgt-cpp yet");
            return;
        }
        for (unsigned p = 0; p < ivl_scope_ports(sc); ++p) {
            if (ivl_signal_dimensions(ivl_scope_port(sc, p)) > 0) {
                sorry_msg(*this, ivl_scope_file(sc), ivl_scope_lineno(sc), "unpacked array ports on functions/tasks are not supported in tgt-cpp yet");
                return;
            }
        }
        func_scopes.push_back(sid);
    } else if (stype == IVL_SCT_TASK) {
        for (unsigned p = 0; p < ivl_scope_ports(sc); ++p) {
            if (ivl_signal_dimensions(ivl_scope_port(sc, p)) > 0) {
                sorry_msg(*this, ivl_scope_file(sc), ivl_scope_lineno(sc), "unpacked array ports on functions/tasks are not supported in tgt-cpp yet");
                return;
            }
        }
        task_scopes.push_back(sid);
    }

    // Signals
    unsigned nsigs = ivl_scope_sigs(sc);
    for (unsigned i = 0; i < nsigs; ++i) {
        ivl_signal_t sig = ivl_scope_sig(sc, i);
        ivl_variable_type_t vt = ivl_signal_data_type(sig);
        if (vt == IVL_VT_CLASS || vt == IVL_VT_DARRAY || vt == IVL_VT_QUEUE ||
            vt == IVL_VT_EVENT || vt == IVL_VT_STRING || vt == IVL_VT_NO_TYPE) {
            sorry_msg(*this, ivl_signal_file(sig), ivl_signal_lineno(sig),
                      "dynamic arrays/queues/classes/event/string vars are not supported in tgt-cpp yet");
            return;
        }
        if (ivl_signal_npath(sig) > 0) {
            sorry_msg(*this, ivl_signal_file(sig), ivl_signal_lineno(sig),
                      "specify module delay paths are not supported in tgt-cpp yet");
            return;
        }
        int32_t sig_id = int32_t(sigs.size());
        SignalInfo sinfo;
        sinfo.id = sig_id;
        sinfo.sig = sig;
        sinfo.scope_id = sid;
        sinfo.width = ivl_signal_width(sig);
        sinfo.array_count = ivl_signal_array_count(sig);
        sinfo.is_array = (ivl_signal_dimensions(sig) > 0);
        sinfo.is_reg = (ivl_signal_type(sig) == IVL_SIT_REG);
        sinfo.is_real = (vt == IVL_VT_REAL);
        sinfo.is_bool = (vt == IVL_VT_BOOL);
        sinfo.is_signed = (ivl_signal_signed(sig) != 0);
        sinfo.is_local = (ivl_signal_local(sig) != 0);
        sinfo.is_auto = scopes[sid].is_auto;
        if (!sinfo.is_array && !sinfo.is_auto) {
            ivl_nexus_t nex = ivl_signal_nex(sig, 0);
            if (nex) sinfo.nex_id = get_or_add_nex(nex);
        } else if (sinfo.is_array && !sinfo.is_auto) {
            // Unpacked wire/net arrays have a distinct ivl_nexus_t per word (check ANY word!)
            bool any_nex = false;
            for (unsigned w = 0; w < sinfo.array_count; ++w) {
                if (ivl_signal_nex(sig, w) != nullptr) { any_nex = true; break; }
            }
            if (any_nex) {
                sinfo.word_nex_ids.resize(sinfo.array_count, -1);
                for (unsigned w = 0; w < sinfo.array_count; ++w) {
                    ivl_nexus_t wn = ivl_signal_nex(sig, w);
                    if (wn) sinfo.word_nex_ids[w] = get_or_add_nex(wn);
                }
            }
        }
        if (sinfo.is_auto) {
            int32_t root_sid = scopes[sid].auto_root_id;
            if (sinfo.is_array) scopes[root_sid].auto_arrays.push_back(sig_id);
            else scopes[root_sid].auto_sigs.push_back(sig_id);
        }
        sigs.push_back(sinfo);
        sig_map[sig] = sig_id;
        if (!sinfo.is_local && !sinfo.is_array && !sinfo.is_auto && sinfo.nex_id >= 0) {
            dump_sigs.push_back(sig_id);
        }
    }

    unsigned nparams = ivl_scope_params(sc);
    for (unsigned i = 0; i < nparams; ++i) {
        ivl_parameter_t par = ivl_scope_param(sc, i);
        ivl_expr_t ex = ivl_parameter_expr(par);
        if (!ex || ivl_parameter_is_type(par) || ivl_parameter_is_specparam(par)) continue;
        ivl_expr_type_t et = ivl_expr_type(ex);
        if (et == IVL_EX_NUMBER || et == IVL_EX_STRING || et == IVL_EX_REALNUM) {
            dump_params.emplace_back(sid, par);
        }
    }

    // Logic gates
    unsigned nlogs = ivl_scope_logs(sc);
    for (unsigned i = 0; i < nlogs; ++i) {
        ivl_net_logic_t log = ivl_scope_log(sc, i);
        ivl_logic_t ltype = ivl_logic_type(log);
        if (ltype == IVL_LO_UDP) {
            sorry_msg(*this, ivl_logic_file(log), ivl_logic_lineno(log), "UDPs are not supported in tgt-cpp yet");
            return;
        }
        if (ltype == IVL_LO_CMOS || ltype == IVL_LO_PMOS || ltype == IVL_LO_NMOS ||
            ltype == IVL_LO_RCMOS || ltype == IVL_LO_RPMOS || ltype == IVL_LO_RNMOS) {
            sorry_msg(*this, ivl_logic_file(log), ivl_logic_lineno(log), "MOS primitives are not supported in tgt-cpp yet");
            return;
        }
        int32_t lid = int32_t(logics.size());
        LogicInfo li;
        li.id = lid;
        li.log = log;
        li.str0 = uint8_t(ivl_logic_drive0(log));
        li.str1 = uint8_t(ivl_logic_drive1(log));
        li.delay = extract_delay(ivl_logic_delay(log, 0), ivl_logic_delay(log, 1), ivl_logic_delay(log, 2), scope_units);
        unsigned npins = ivl_logic_pins(log);
        if (npins > 0) li.out_nex = get_or_add_nex(ivl_logic_pin(log, 0));
        for (unsigned p = 1; p < npins; ++p) {
            li.in_nex.push_back(get_or_add_nex(ivl_logic_pin(log, p)));
        }
        logics.push_back(std::move(li));
        logic_map[log] = lid;
    }

    // LPMs
    unsigned nlpms = ivl_scope_lpms(sc);
    for (unsigned i = 0; i < nlpms; ++i) {
        ivl_lpm_t lpm = ivl_scope_lpm(sc, i);
        ivl_lpm_type_t ltype = ivl_lpm_type(lpm);
        if (ltype == IVL_LPM_SFUNC &&
            !(std::strcmp(ivl_lpm_string(lpm), "$clog2") == 0 && ivl_lpm_size(lpm) == 1)) {
            sorry_msg(*this, ivl_lpm_file(lpm), ivl_lpm_lineno(lpm), "system function LPMs are not supported in tgt-cpp yet");
            return;
        }
        int32_t pid = int32_t(lpms.size());
        LpmInfo pi;
        pi.id = pid;
        pi.lpm = lpm;
        pi.str0 = uint8_t(ivl_lpm_drive0(lpm));
        pi.str1 = uint8_t(ivl_lpm_drive1(lpm));
        if (ltype != IVL_LPM_FF && ltype != IVL_LPM_LATCH) {
            pi.delay = extract_delay(ivl_lpm_delay(lpm, 0), ivl_lpm_delay(lpm, 1), ivl_lpm_delay(lpm, 2), scope_units);
        }
        pi.out_nex = get_or_add_nex(ivl_lpm_q(lpm));

        switch (ltype) {
            case IVL_LPM_ADD:
            case IVL_LPM_SUB:
            case IVL_LPM_MULT:
            case IVL_LPM_DIVIDE:
            case IVL_LPM_MOD:
            case IVL_LPM_POW:
            case IVL_LPM_CMP_EQ:
            case IVL_LPM_CMP_NE:
            case IVL_LPM_CMP_EEQ:
            case IVL_LPM_CMP_NEE:
            case IVL_LPM_CMP_EQX:
            case IVL_LPM_CMP_EQZ:
            case IVL_LPM_CMP_WEQ:
            case IVL_LPM_CMP_WNE:
            case IVL_LPM_CMP_GT:
            case IVL_LPM_CMP_GE:
            case IVL_LPM_SHIFTL:
            case IVL_LPM_SHIFTR:
            case IVL_LPM_SUBSTITUTE:
                pi.in_nex.push_back(get_or_add_nex(ivl_lpm_data(lpm, 0)));
                pi.in_nex.push_back(get_or_add_nex(ivl_lpm_data(lpm, 1)));
                break;
            case IVL_LPM_ABS:
            case IVL_LPM_CAST_INT:
            case IVL_LPM_CAST_INT2:
            case IVL_LPM_CAST_REAL:
            case IVL_LPM_RE_AND:
            case IVL_LPM_RE_OR:
            case IVL_LPM_RE_XOR:
            case IVL_LPM_RE_NAND:
            case IVL_LPM_RE_NOR:
            case IVL_LPM_RE_XNOR:
            case IVL_LPM_REPEAT:
            case IVL_LPM_SIGN_EXT:
                pi.in_nex.push_back(get_or_add_nex(ivl_lpm_data(lpm, 0)));
                break;
            case IVL_LPM_PART_VP:
            case IVL_LPM_PART_PV:
                pi.in_nex.push_back(get_or_add_nex(ivl_lpm_data(lpm, 0)));
                if (ivl_lpm_data(lpm, 1)) pi.in_nex.push_back(get_or_add_nex(ivl_lpm_data(lpm, 1)));
                break;
            case IVL_LPM_CONCAT:
            case IVL_LPM_CONCATZ:
            case IVL_LPM_UFUNC:
            case IVL_LPM_SFUNC: {
                unsigned sz = ivl_lpm_size(lpm);
                for (unsigned k = 0; k < sz; ++k) {
                    pi.in_nex.push_back(get_or_add_nex(ivl_lpm_data(lpm, k)));
                }
                break;
            }
            case IVL_LPM_MUX: {
                unsigned sz = ivl_lpm_size(lpm);
                for (unsigned k = 0; k < sz; ++k) {
                    pi.in_nex.push_back(get_or_add_nex(ivl_lpm_data(lpm, k)));
                }
                pi.sel_nex = get_or_add_nex(ivl_lpm_select(lpm));
                break;
            }
            case IVL_LPM_ARRAY:
                pi.sel_nex = get_or_add_nex(ivl_lpm_select(lpm));
                break;
            case IVL_LPM_FF:
                pi.in_nex.push_back(get_or_add_nex(ivl_lpm_data(lpm, 0)));
                pi.clk_nex = get_or_add_nex(ivl_lpm_clk(lpm));
                if (ivl_lpm_enable(lpm)) pi.en_nex = get_or_add_nex(ivl_lpm_enable(lpm));
                if (ivl_lpm_async_clr(lpm)) pi.aclr_nex = get_or_add_nex(ivl_lpm_async_clr(lpm));
                if (ivl_lpm_async_set(lpm)) pi.aset_nex = get_or_add_nex(ivl_lpm_async_set(lpm));
                if (ivl_lpm_sync_clr(lpm)) pi.sclr_nex = get_or_add_nex(ivl_lpm_sync_clr(lpm));
                if (ivl_lpm_sync_set(lpm)) pi.sset_nex = get_or_add_nex(ivl_lpm_sync_set(lpm));
                break;
            case IVL_LPM_LATCH:
                pi.in_nex.push_back(get_or_add_nex(ivl_lpm_data(lpm, 0)));
                pi.en_nex = get_or_add_nex(ivl_lpm_enable(lpm));
                break;
            default:
                sorry_msg(*this, ivl_lpm_file(lpm), ivl_lpm_lineno(lpm), "unsupported LPM type in tgt-cpp");
                return;
        }
        lpms.push_back(std::move(pi));
        lpm_map[lpm] = pid;
    }

    // Events
    unsigned nev = ivl_scope_events(sc);
    for (unsigned i = 0; i < nev; ++i) {
        ivl_event_t ev = ivl_scope_event(sc, i);
        int32_t eid = int32_t(events.size());
        EventInfo ei;
        ei.id = eid;
        ei.ev = ev;
        for (unsigned k = 0; k < ivl_event_nany(ev); ++k) ei.any_nex.push_back(get_or_add_nex(ivl_event_any(ev, k)));
        for (unsigned k = 0; k < ivl_event_npos(ev); ++k) ei.pos_nex.push_back(get_or_add_nex(ivl_event_pos(ev, k)));
        for (unsigned k = 0; k < ivl_event_nneg(ev); ++k) ei.neg_nex.push_back(get_or_add_nex(ivl_event_neg(ev, k)));
        for (unsigned k = 0; k < ivl_event_nedg(ev); ++k) ei.edg_nex.push_back(get_or_add_nex(ivl_event_edg(ev, k)));
        ei.is_named = ei.any_nex.empty() && ei.pos_nex.empty() && ei.neg_nex.empty() && ei.edg_nex.empty();
        {
            const char* bn = ivl_event_basename(ev);
            if (ei.is_named && !scopes[sid].is_auto && bn && std::strncmp(bn, "_ivl", 4) != 0) {
                dump_events.push_back(eid);
            }
        }
        events.push_back(std::move(ei));
        event_map[ev] = eid;
    }

    // Children
    size_t nch = ivl_scope_childs(sc);
    for (size_t i = 0; i < nch; ++i) {
        collect_scope(ivl_scope_child(sc, i), sid);
        if (errors > 0) return;
    }
}

int32_t DesignIR::dump_item_of_sig(int32_t sig_id) const {
    for (size_t i = 0; i < dump_sigs.size(); ++i) {
        if (dump_sigs[i] == sig_id) return int32_t(i);
    }
    return -1;
}

int32_t DesignIR::dump_item_of_event(int32_t event_id) const {
    for (size_t i = 0; i < dump_events.size(); ++i) {
        if (dump_events[i] == event_id) return int32_t(dump_sigs.size() + i);
    }
    return -1;
}

void DesignIR::prescan_expr(ivl_expr_t ex) {
    if (!ex || errors > 0) return;
    ivl_expr_type_t et = ivl_expr_type(ex);
    if (et == IVL_EX_DELAY || et == IVL_EX_ULONG || et == IVL_EX_NONE ||
        et == IVL_EX_STRING || et == IVL_EX_SCOPE) {
        return;
    }
    ivl_variable_type_t vt = ivl_expr_value(ex);
    if (vt == IVL_VT_CLASS || vt == IVL_VT_DARRAY || vt == IVL_VT_QUEUE ||
        vt == IVL_VT_EVENT || vt == IVL_VT_STRING) {
        sorry_msg(*this, ivl_expr_file(ex), ivl_expr_lineno(ex), "SV object/queue/darray/string expression not supported in tgt-cpp");
        return;
    }
    switch (et) {
        case IVL_EX_BINARY:
            prescan_expr(ivl_expr_oper1(ex));
            prescan_expr(ivl_expr_oper2(ex));
            break;
        case IVL_EX_UNARY:
            prescan_expr(ivl_expr_oper1(ex));
            break;
        case IVL_EX_TERNARY:
            prescan_expr(ivl_expr_oper1(ex));
            prescan_expr(ivl_expr_oper2(ex));
            prescan_expr(ivl_expr_oper3(ex));
            break;
        case IVL_EX_SELECT:
            prescan_expr(ivl_expr_oper1(ex));
            prescan_expr(ivl_expr_oper2(ex));
            break;
        case IVL_EX_SIGNAL: {
            int32_t sid = sig_id_of(ivl_expr_signal(ex));
            if (sid >= 0) sigs[sid].read_in_proc = true;
            prescan_expr(ivl_expr_oper1(ex));
            break;
        }
        case IVL_EX_ARRAY: {
            int32_t sid = sig_id_of(ivl_expr_signal(ex));
            if (sid >= 0) sigs[sid].read_in_proc = true;
            break;
        }
        case IVL_EX_CONCAT:
        case IVL_EX_UFUNC:
            for (unsigned i = 0; i < ivl_expr_parms(ex); ++i) prescan_expr(ivl_expr_parm(ex, i));
            break;
        case IVL_EX_SFUNC: {
            const char* name = ivl_expr_name(ex);
            bool allowed = false;
            if (name) {
                if (std::strcmp(name, "$time") == 0 || std::strcmp(name, "$stime") == 0 ||
                    std::strcmp(name, "$realtime") == 0 || std::strcmp(name, "$random") == 0 ||
                    std::strcmp(name, "$urandom") == 0 || std::strcmp(name, "$urandom_range") == 0 ||
                    std::strcmp(name, "$dist_uniform") == 0 || std::strcmp(name, "$clog2") == 0 ||
                    std::strcmp(name, "$itor") == 0 || std::strcmp(name, "$rtoi") == 0 ||
                    std::strcmp(name, "$realtobits") == 0 || std::strcmp(name, "$bitstoreal") == 0) {
                    allowed = true;
                } else if (std::strcmp(name, "$test$plusargs") == 0 &&
                           ivl_expr_parms(ex) == 1 && ivl_expr_parm(ex, 0) &&
                           ivl_expr_type(ivl_expr_parm(ex, 0)) == IVL_EX_STRING) {
                    allowed = true;
                }
            }
            if (name && std::strcmp(name, "$clog2") == 0 && ivl_expr_parms(ex) == 1 &&
                ivl_expr_value(ivl_expr_parm(ex, 0)) == IVL_VT_REAL) {
                sorry_msg(*this, ivl_expr_file(ex), ivl_expr_lineno(ex), "$clog2 of a real value is not supported in tgt-cpp yet");
                return;
            }
            if (!allowed) {
                sorry_msg(*this, ivl_expr_file(ex), ivl_expr_lineno(ex), "system function not supported in tgt-cpp yet");
                return;
            }
            for (unsigned i = 0; i < ivl_expr_parms(ex); ++i) prescan_expr(ivl_expr_parm(ex, i));
            break;
        }
        case IVL_EX_PROPERTY:
        case IVL_EX_NEW:
        case IVL_EX_ARRAY_PATTERN:
        case IVL_EX_BACCESS:
            sorry_msg(*this, ivl_expr_file(ex), ivl_expr_lineno(ex), "unsupported SV/analog expression in tgt-cpp");
            break;
        default:
            break;
    }
}

std::vector<char> fmt_arg_specs(ivl_statement_t st) {
    unsigned np = ivl_stmt_parm_count(st);
    std::vector<char> specs(np, 0);
    unsigned idx = 0;
    while (idx < np) {
        ivl_expr_t p = ivl_stmt_parm(st, idx++);
        if (!p || ivl_expr_type(p) != IVL_EX_STRING) continue;
        std::string fs = unescape_ivl_string(ivl_expr_string(p));
        for (size_t k = 0; k < fs.size(); ++k) {
            if (fs[k] != '%') continue;
            ++k;
            // Same grammar as parse_spec() in the runtime.
            while (k < fs.size() && (fs[k] == '-' || fs[k] == '+')) ++k;
            while (k < fs.size() && std::isdigit(static_cast<unsigned char>(fs[k]))) ++k;
            if (k < fs.size() && fs[k] == '.') ++k;
            while (k < fs.size() && std::isdigit(static_cast<unsigned char>(fs[k]))) ++k;
            if (k >= fs.size() || !fs[k]) break;
            char sp = char(std::tolower(static_cast<unsigned char>(fs[k])));
            if (std::strchr("bohxcdefgstuvzp", sp) && idx < np) specs[idx++] = sp;
        }
    }
    return specs;
}

static bool fmt_string_has_v(const std::string& s) {
    for (size_t i = 0; i < s.size(); ++i) {
        if (s[i] != '%') continue;
        ++i;
        if (i >= s.size()) break;
        if (s[i] == '%') continue; // escaped %%
        while (i < s.size() && (s[i] == '-' || s[i] == '+' || s[i] == ' ' || s[i] == '#' ||
                                s[i] == '.' || s[i] == '*' || (s[i] >= '0' && s[i] <= '9'))) {
            ++i;
        }
        if (i < s.size() && (s[i] == 'v' || s[i] == 'V')) {
            return true;
        }
    }
    return false;
}

static void mark_expr_fmt_v(DesignIR& ir, ivl_expr_t ex) {
    if (!ex) return;
    switch (ivl_expr_type(ex)) {
        case IVL_EX_SIGNAL: {
            int32_t sid = ir.sig_id_of(ivl_expr_signal(ex));
            if (sid >= 0) ir.sigs[sid].used_in_fmt_v = true;
            mark_expr_fmt_v(ir, ivl_expr_oper1(ex));
            break;
        }
        case IVL_EX_BINARY:
            mark_expr_fmt_v(ir, ivl_expr_oper1(ex));
            mark_expr_fmt_v(ir, ivl_expr_oper2(ex));
            break;
        case IVL_EX_UNARY:
            mark_expr_fmt_v(ir, ivl_expr_oper1(ex));
            break;
        case IVL_EX_TERNARY:
            mark_expr_fmt_v(ir, ivl_expr_oper1(ex));
            mark_expr_fmt_v(ir, ivl_expr_oper2(ex));
            mark_expr_fmt_v(ir, ivl_expr_oper3(ex));
            break;
        case IVL_EX_SELECT:
            mark_expr_fmt_v(ir, ivl_expr_oper1(ex));
            mark_expr_fmt_v(ir, ivl_expr_oper2(ex));
            break;
        case IVL_EX_CONCAT:
        case IVL_EX_UFUNC:
        case IVL_EX_SFUNC:
            for (unsigned i = 0; i < ivl_expr_parms(ex); ++i) {
                mark_expr_fmt_v(ir, ivl_expr_parm(ex, i));
            }
            break;
        default:
            break;
    }
}

// Record what a $monitor argument watches. Only signals, array words and
// constant selects of them have change events; other expressions are only
// compared by value at the end of each time step.
static void add_monitor_watch(DesignIR& ir, ivl_expr_t ex, int32_t mon_id) {
    if (!ex) return;
    MonWatch w;
    w.mon_id = mon_id;
    if (ivl_expr_type(ex) == IVL_EX_SELECT) {
        ivl_expr_t base = ivl_expr_oper2(ex);
        if (!base) { add_monitor_watch(ir, ivl_expr_oper1(ex), mon_id); return; }
        uint64_t lo = 0;
        if (!extract_const_u64(base, lo)) return;
        w.lo = unsigned(lo);
        w.width = ivl_expr_width(ex);
        ex = ivl_expr_oper1(ex);
    }
    if (ivl_expr_type(ex) != IVL_EX_SIGNAL) return;
    int32_t sid = ir.sig_id_of(ivl_expr_signal(ex));
    if (sid < 0) return;
    SignalInfo& s = ir.sigs[sid];
    if (w.width && uint64_t(w.lo) + w.width > s.width) return;
    ivl_expr_t idx = ivl_expr_oper1(ex);
    if (s.is_array) {
        if (!idx || !extract_const_u64(idx, w.word) || w.word >= s.array_count) return;
        if (s.word_nex_ids.empty()) s.mon_watch.push_back(w);
        else if (w.word < s.word_nex_ids.size() && s.word_nex_ids[w.word] >= 0)
            ir.nexuses[s.word_nex_ids[w.word]].mon_watch.push_back(w);
    } else if (s.nex_id >= 0) {
        ir.nexuses[s.nex_id].mon_watch.push_back(w);
    }
}

void DesignIR::collect_monitor_watches() {
    for (size_t id = 0; id < monitor_stmts.size(); ++id) {
        ivl_statement_t st = monitor_stmts[id];
        for (unsigned i = 0; i < ivl_stmt_parm_count(st); ++i) {
            add_monitor_watch(*this, ivl_stmt_parm(st, i), int32_t(id));
        }
    }
}

// $strobe and $monitor read their arguments at the end of the time step, when
// an automatic frame may be gone (IEEE 1364 17.1).
static bool expr_reads_auto(const DesignIR& ir, ivl_expr_t ex) {
    if (!ex) return false;
    switch (ivl_expr_type(ex)) {
        case IVL_EX_SIGNAL: {
            int32_t sid = ir.sig_id_of(ivl_expr_signal(ex));
            if (sid >= 0 && ir.sigs[sid].is_auto) return true;
            return expr_reads_auto(ir, ivl_expr_oper1(ex));
        }
        case IVL_EX_BINARY:
        case IVL_EX_SELECT:
            return expr_reads_auto(ir, ivl_expr_oper1(ex)) || expr_reads_auto(ir, ivl_expr_oper2(ex));
        case IVL_EX_UNARY:
            return expr_reads_auto(ir, ivl_expr_oper1(ex));
        case IVL_EX_TERNARY:
            return expr_reads_auto(ir, ivl_expr_oper1(ex)) || expr_reads_auto(ir, ivl_expr_oper2(ex)) ||
                   expr_reads_auto(ir, ivl_expr_oper3(ex));
        case IVL_EX_CONCAT:
        case IVL_EX_UFUNC:
        case IVL_EX_SFUNC:
            for (unsigned i = 0; i < ivl_expr_parms(ex); ++i) {
                if (expr_reads_auto(ir, ivl_expr_parm(ex, i))) return true;
            }
            return false;
        default:
            return false;
    }
}

// An assignment to a whole unpacked array is only supported as a copy of
// another array with the same element type.
void DesignIR::check_array_assign(ivl_statement_t st) {
    ivl_lval_t lv = ivl_stmt_lval(st, 0);
    ivl_signal_t dst = ivl_lval_sig(lv);
    if (!dst || ivl_signal_dimensions(dst) == 0 || ivl_lval_idx(lv)) return;

    ivl_expr_t rv = ivl_stmt_rval(st);
    ivl_signal_t src = (rv && ivl_expr_type(rv) == IVL_EX_ARRAY) ? ivl_expr_signal(rv) : nullptr;
    int32_t did = sig_id_of(dst);
    int32_t sid = src ? sig_id_of(src) : -1;
    bool ok = ivl_stmt_lvals(st) == 1 && did >= 0 && sid >= 0 &&
              (ivl_statement_type(st) == IVL_ST_ASSIGN_NB || ivl_stmt_opcode(st) == 0);
    if (ok) {
        const SignalInfo& d = sigs[did];
        const SignalInfo& s = sigs[sid];
        ivl_variable_type_t dt = ivl_signal_data_type(dst);
        ok = d.is_array && s.is_array && d.array_count == s.array_count &&
             d.width == s.width && d.is_real == s.is_real &&
             ivl_signal_dimensions(dst) == ivl_signal_dimensions(src) &&
             (dt == IVL_VT_REAL || dt == IVL_VT_BOOL || dt == IVL_VT_LOGIC);
        // A non-blocking copy snapshots the whole source array.
        if (ok && ivl_statement_type(st) == IVL_ST_ASSIGN_NB)
            ok = uint64_t(d.array_count) * ((d.width + 63) / 64) <= 65536;
    }
    if (!ok) {
        sorry_msg(*this, ivl_stmt_file(st), ivl_stmt_lineno(st),
                  "this whole unpacked array assignment is not supported in tgt-cpp yet");
    }
}

void DesignIR::prescan_stmt(ivl_statement_t st, int32_t scope_id) {
    if (!st || errors > 0) return;
    ivl_statement_type_t stype = ivl_statement_type(st);
    switch (stype) {
        case IVL_ST_FORCE:
        case IVL_ST_RELEASE:
        case IVL_ST_CASSIGN:
        case IVL_ST_DEASSIGN: {
            bool is_f = (stype == IVL_ST_FORCE || stype == IVL_ST_RELEASE);
            for (unsigned i = 0; i < ivl_stmt_lvals(st); ++i) {
                ivl_lval_t lv = ivl_stmt_lval(st, i);
                ivl_signal_t lsig = ivl_lval_sig(lv);
                if (ivl_lval_idx(lv) != nullptr || (!is_f && ivl_lval_part_off(lv) != nullptr) ||
                    (lsig && ivl_signal_dimensions(lsig) > 0)) {
                    sorry_msg(*this, ivl_stmt_file(st), ivl_stmt_lineno(st),
                              "array-element force/release or part-select procedural assign/deassign not supported in tgt-cpp yet");
                    return;
                }
                ivl_signal_t ls = ivl_lval_sig(lv);
                int32_t sid = sig_id_of(ls);
                if (sid >= 0) {
                    if (is_f) sigs[sid].is_forced = true;
                    else sigs[sid].is_cassigned = true;
                }
            }
            if (stype == IVL_ST_FORCE || stype == IVL_ST_CASSIGN) {
                ivl_expr_t rv = ivl_stmt_rval(st);
                prescan_expr(rv);
                // Only a single l-value can follow later changes of its source.
                if (ivl_stmt_lvals(st) > 1 && rv && ivl_expr_type(rv) == IVL_EX_SIGNAL) {
                    sorry_msg(*this, ivl_stmt_file(st), ivl_stmt_lineno(st),
                              "force/assign of a concatenation from a variable source is not supported in tgt-cpp yet");
                    return;
                }
                // Track signal-to-signal continuous link
                if (rv && ivl_expr_type(rv) == IVL_EX_SIGNAL && !ivl_expr_oper1(rv) &&
                    ivl_stmt_lvals(st) == 1) {
                    int32_t rsid = sig_id_of(ivl_expr_signal(rv));
                    int32_t lsid = sig_id_of(ivl_lval_sig(ivl_stmt_lval(st, 0)));
                    if (rsid >= 0 && lsid >= 0 && sigs[rsid].nex_id >= 0) {
                        DynLink dl;
                        dl.id = int32_t(dyn_links.size());
                        dl.src_nex = sigs[rsid].nex_id;
                        dl.dst_sig = lsid;
                        dl.is_force = (stype == IVL_ST_FORCE);
                        dyn_links.push_back(dl);
                    }
                }
            }
            break;
        }
        case IVL_ST_STASK: {
            const char* name = ivl_stmt_name(st);
            bool allowed = false;
            bool is_fmt_task = false;
            if (name) {
                if (std::strcmp(name, "$display") == 0 || std::strcmp(name, "$displayb") == 0 ||
                    std::strcmp(name, "$displayo") == 0 || std::strcmp(name, "$displayh") == 0 ||
                    std::strcmp(name, "$write") == 0 || std::strcmp(name, "$writeb") == 0 ||
                    std::strcmp(name, "$writeo") == 0 || std::strcmp(name, "$writeh") == 0 ||
                    std::strcmp(name, "$strobe") == 0 || std::strcmp(name, "$strobeb") == 0 ||
                    std::strcmp(name, "$strobeo") == 0 || std::strcmp(name, "$strobeh") == 0) {
                    allowed = true;
                    is_fmt_task = true;
                } else if (std::strcmp(name, "$finish") == 0 || std::strcmp(name, "$stop") == 0 ||
                           std::strcmp(name, "$dumpoff") == 0 || std::strcmp(name, "$dumpon") == 0 ||
                           std::strcmp(name, "$dumpall") == 0 || std::strcmp(name, "$dumpflush") == 0 ||
                           std::strcmp(name, "$fflush") == 0 || std::strcmp(name, "$timeformat") == 0) {
                    allowed = true;
                } else if (std::strcmp(name, "$monitor") == 0 || std::strcmp(name, "$monitorb") == 0 ||
                           std::strcmp(name, "$monitoro") == 0 || std::strcmp(name, "$monitorh") == 0 ||
                           std::strcmp(name, "$monitoron") == 0 || std::strcmp(name, "$monitoroff") == 0) {
                    has_monitor = true;
                    allowed = true;
                    is_fmt_task = (std::strcmp(name, "$monitoron") != 0 && std::strcmp(name, "$monitoroff") != 0);
                } else if (std::strcmp(name, "$dumplimit") == 0) {
                    allowed = (ivl_stmt_parm_count(st) == 1 && ivl_stmt_parm(st, 0));
                } else if (std::strcmp(name, "$dumpfile") == 0) {
                    if (ivl_stmt_parm_count(st) == 1 && ivl_stmt_parm(st, 0) &&
                        ivl_expr_type(ivl_stmt_parm(st, 0)) == IVL_EX_STRING) {
                        has_dumpvars = true;
                        allowed = true;
                    }
                } else if (std::strcmp(name, "$dumpvars") == 0) {
                    bool ok = true;
                    for (unsigned i = 1; i < ivl_stmt_parm_count(st) && ok; ++i) {
                        ivl_expr_t pi = ivl_stmt_parm(st, i);
                        if (!pi) continue;
                        if (ivl_expr_type(pi) == IVL_EX_SCOPE) {
                            ivl_scope_t psc = ivl_expr_scope(pi);
                            ok = !(psc && ivl_scope_type(psc) == IVL_SCT_PACKAGE);
                        } else if (ivl_expr_parameter(pi)) {
                            ok = false;
                            for (const auto& dp : dump_params) {
                                if (dp.second == ivl_expr_parameter(pi)) ok = true;
                            }
                            if (ok) dump_param_args.emplace_back(ivl_stmt_file(st), ivl_stmt_lineno(st));
                        } else if (ivl_expr_type(pi) == IVL_EX_EVENT) {
                            ok = dump_item_of_event(event_id_of(ivl_expr_event(pi))) >= 0;
                        } else if (ivl_expr_type(pi) == IVL_EX_SIGNAL) {
                            int32_t sid = sig_id_of(ivl_expr_signal(pi));
                            if (sid < 0) ok = false;
                            else if (sigs[sid].is_array) {
                                ok = (ivl_signal_dimensions(sigs[sid].sig) == 1 && ivl_expr_oper1(pi));
                                if (ok && !sigs[sid].is_auto) dump_arrays.insert(sid);
                            }
                        } else {
                            ok = false;
                        }
                    }
                    if (ok) {
                        has_dumpvars = true;
                        allowed = true;
                    } else {
                        sorry_msg(*this, ivl_stmt_file(st), ivl_stmt_lineno(st),
                                  "this $dumpvars argument is not supported in tgt-cpp yet");
                        return;
                    }
                }
            }
            if (!allowed) {
                sorry_msg(*this, ivl_stmt_file(st), ivl_stmt_lineno(st), "system task not supported in tgt-cpp yet");
                return;
            }
            bool has_v = false;
            unsigned nparms = ivl_stmt_parm_count(st);
            for (unsigned i = 0; i < nparms; ++i) {
                ivl_expr_t pi = ivl_stmt_parm(st, i);
                // Events and parameters named in $dumpvars are not evaluated.
                if (pi && name && std::strcmp(name, "$dumpvars") == 0 &&
                    (ivl_expr_type(pi) == IVL_EX_EVENT || ivl_expr_parameter(pi))) continue;
                prescan_expr(pi);
                if (is_fmt_task && !has_v && pi && ivl_expr_type(pi) == IVL_EX_STRING) {
                    if (fmt_string_has_v(unescape_ivl_string(ivl_expr_string(pi)))) {
                        has_v = true;
                    }
                }
            }
            if (is_fmt_task) {
                std::vector<char> specs = fmt_arg_specs(st);
                for (unsigned i = 0; i < nparms; ++i) {
                    ivl_expr_t pi = ivl_stmt_parm(st, i);
                    bool real = pi && ivl_expr_value(pi) == IVL_VT_REAL;
                    if (specs[i] == 'p' || (real && (specs[i] == 'u' || specs[i] == 'z'))) {
                        sorry_msg(*this, ivl_stmt_file(st), ivl_stmt_lineno(st),
                                  "%p and %u/%z of a real value are not supported in tgt-cpp yet");
                        return;
                    }
                }
            }
            bool is_monitor = is_fmt_task && std::strncmp(name, "$monitor", 8) == 0;
            if (is_fmt_task && (is_monitor || std::strncmp(name, "$strobe", 7) == 0)) {
                for (unsigned i = 0; i < nparms; ++i) {
                    if (expr_reads_auto(*this, ivl_stmt_parm(st, i))) {
                        sorry_msg(*this, ivl_stmt_file(st), ivl_stmt_lineno(st),
                                  "automatic variables in $strobe/$monitor arguments are not supported in tgt-cpp");
                        return;
                    }
                }
            }
            if (is_monitor) monitor_stmts.push_back(st);
            // $monitor also redisplays on a strength-only change of an argument.
            if (has_v || is_monitor) {
                for (unsigned i = 0; i < nparms; ++i) {
                    mark_expr_fmt_v(*this, ivl_stmt_parm(st, i));
                }
            }
            break;
        }
        case IVL_ST_ASSIGN:
        case IVL_ST_ASSIGN_NB:
            if (stype == IVL_ST_ASSIGN_NB && ivl_stmt_nevent(st) > 0) {
                sorry_msg(*this, ivl_stmt_file(st), ivl_stmt_lineno(st), "event-controlled non-blocking assignment not supported in tgt-cpp yet");
                return;
            }
            prescan_expr(ivl_stmt_rval(st));
            prescan_expr(ivl_stmt_delay_expr(st));
            if (errors == 0) check_array_assign(st);
            for (unsigned i = 0; i < ivl_stmt_lvals(st); ++i) {
                ivl_lval_t lv = ivl_stmt_lval(st, i);
                if (ivl_lval_property_idx(lv) >= 0) {
                    sorry_msg(*this, ivl_stmt_file(st), ivl_stmt_lineno(st), "class property lval not supported in tgt-cpp");
                    return;
                }
                prescan_expr(ivl_lval_part_off(lv));
                prescan_expr(ivl_lval_idx(lv));
            }
            break;
        case IVL_ST_BLOCK:
            for (unsigned i = 0; i < ivl_stmt_block_count(st); ++i)
                prescan_stmt(ivl_stmt_block_stmt(st, i), scope_id);
            break;
        case IVL_ST_FORK:
            for (unsigned i = 0; i < ivl_stmt_block_count(st); ++i)
                prescan_stmt(ivl_stmt_block_stmt(st, i), scope_id);
            break;
        case IVL_ST_FORK_JOIN_ANY:
        case IVL_ST_FORK_JOIN_NONE:
            sorry_msg(*this, ivl_stmt_file(st), ivl_stmt_lineno(st), "fork/join_any and fork/join_none not supported in tgt-cpp yet");
            break;
        case IVL_ST_CONDIT:
            prescan_expr(ivl_stmt_cond_expr(st));
            prescan_stmt(ivl_stmt_cond_true(st), scope_id);
            prescan_stmt(ivl_stmt_cond_false(st), scope_id);
            break;
        case IVL_ST_CASE:
        case IVL_ST_CASEX:
        case IVL_ST_CASEZ:
        case IVL_ST_CASER:
            prescan_expr(ivl_stmt_cond_expr(st));
            for (unsigned i = 0; i < ivl_stmt_case_count(st); ++i) {
                prescan_expr(ivl_stmt_case_expr(st, i));
                prescan_stmt(ivl_stmt_case_stmt(st, i), scope_id);
            }
            break;
        case IVL_ST_FORLOOP:
            prescan_stmt(ivl_stmt_init_stmt(st), scope_id);
            prescan_expr(ivl_stmt_cond_expr(st));
            prescan_stmt(ivl_stmt_sub_stmt(st), scope_id);
            prescan_stmt(ivl_stmt_step_stmt(st), scope_id);
            break;
        case IVL_ST_WHILE:
        case IVL_ST_DO_WHILE:
        case IVL_ST_REPEAT:
            prescan_expr(ivl_stmt_cond_expr(st));
            prescan_stmt(ivl_stmt_sub_stmt(st), scope_id);
            break;
        case IVL_ST_FOREVER:
        case IVL_ST_DELAY:
            prescan_stmt(ivl_stmt_sub_stmt(st), scope_id);
            break;
        case IVL_ST_WAIT:
            if (ivl_stmt_nevent(st) == 1 && ivl_stmt_events(st, 0) == nullptr) {
                sorry_msg(*this, ivl_stmt_file(st), ivl_stmt_lineno(st), "wait fork not supported in tgt-cpp yet");
                return;
            }
            prescan_stmt(ivl_stmt_sub_stmt(st), scope_id);
            break;
        case IVL_ST_DELAYX:
            prescan_expr(ivl_stmt_delay_expr(st));
            prescan_stmt(ivl_stmt_sub_stmt(st), scope_id);
            break;
        case IVL_ST_DISABLE: {
            ivl_scope_t dsc = ivl_stmt_call(st);
            if (!ivl_stmt_flow_control(st) || !dsc || ivl_scope_type(dsc) != IVL_SCT_FUNCTION) {
                sorry_msg(*this, ivl_stmt_file(st), ivl_stmt_lineno(st), "disable statement not supported in tgt-cpp yet");
                return;
            }
            break;
        }
        case IVL_ST_CONTRIB:
            sorry_msg(*this, ivl_stmt_file(st), ivl_stmt_lineno(st), "analog contribution not supported in tgt-cpp");
            break;
        default:
            break;
    }
}

// Canonical nexuses whose value may carry a strength other than strong (or
// HiZ). Strength only crosses BUFT, PART_PV and CONCATZ; every other device,
// including the BUFZ of a continuous assign, drives with its own strength.
std::vector<bool> DesignIR::weak_nets() const {
    std::vector<bool> weak(nexuses.size(), false);
    std::vector<int> ndrv(nexuses.size(), 0);
    std::vector<bool> wired(nexuses.size(), false);
    auto canon = [&](int32_t n) { return n < 0 ? n : find_canon_nex(n); };
    auto seed = [&](int32_t n, bool w) {
        if (n < 0) return;
        ndrv[n]++;
        if (w) weak[n] = true;
    };
    auto non_strong = [](uint8_t s0, uint8_t s1) {
        return s0 != IVL_DR_STRONG || s1 != IVL_DR_STRONG;
    };
    for (const auto& s : sigs) {
        int32_t n = canon(s.nex_id);
        if (n < 0) continue;
        ivl_signal_type_t st = ivl_signal_type(s.sig);
        if (st == IVL_SIT_TRI0 || st == IVL_SIT_TRI1) weak[n] = true;
        if (st == IVL_SIT_TRIAND || st == IVL_SIT_TRIOR) wired[n] = true;
        if (s.is_reg) ndrv[n]++;
    }
    for (const auto& c : consts) seed(canon(c.out_nex), non_strong(c.str0, c.str1));
    for (const auto& l : logics) {
        if (l.elided) continue;
        ivl_logic_t lt = ivl_logic_type(l.log);
        seed(canon(l.out_nex), non_strong(l.str0, l.str1) ||
             lt == IVL_LO_BUFIF0 || lt == IVL_LO_BUFIF1 ||
             lt == IVL_LO_NOTIF0 || lt == IVL_LO_NOTIF1 ||
             lt == IVL_LO_PULLUP || lt == IVL_LO_PULLDOWN);
    }
    for (const auto& lp : lpms) {
        if (!lp.elided) seed(canon(lp.out_nex), non_strong(lp.str0, lp.str1));
    }
    // A multiply driven wor/wand net is resolved to a plain value.
    for (size_t n = 0; n < nexuses.size(); ++n) {
        if (wired[n] && ndrv[n] > 1) weak[n] = false;
    }
    bool changed = true;
    auto pass = [&](int32_t in, int32_t out) {
        in = canon(in); out = canon(out);
        if (in < 0 || out < 0 || !weak[in] || weak[out] || (wired[out] && ndrv[out] > 1)) return;
        weak[out] = true;
        changed = true;
    };
    while (changed) {
        changed = false;
        for (const auto& l : logics) {
            if (l.elided || ivl_logic_type(l.log) != IVL_LO_BUFT) continue;
            for (int32_t in : l.in_nex) pass(in, l.out_nex);
        }
        for (const auto& lp : lpms) {
            if (lp.elided) continue;
            ivl_lpm_type_t lt = ivl_lpm_type(lp.lpm);
            if (lt != IVL_LPM_PART_PV && lt != IVL_LPM_CONCATZ) continue;
            for (int32_t in : lp.in_nex) pass(in, lp.out_nex);
        }
    }
    return weak;
}

void DesignIR::rebuild_nexus_metadata() {
    // Reset per-nexus computed metadata (preserve canon_id and is_dead)
    for (auto& nx : nexuses) {
        nx.sig_ids.clear();
        nx.drivers.clear();
        nx.width = 1;
        nx.vtype = IVL_VT_NO_TYPE;
        nx.stype = IVL_SIT_TRI;
        nx.is_strength_aware = false;
        nx.has_vec8 = false;
        nx.wired_s8 = false;
        nx.store_vec8 = false;
        nx.used_in_fmt_v = false;
        nx.has_reg_driver = false;
        nx.is_const = false;
        nx.const_id = -1;
        nx.read_in_proc = false;
        nx.is_disjoint_part_pv = false;
    }

    // Remap all nexus IDs to canonical IDs
    for (auto& s : sigs) {
        bool dumpable = has_dumpvars && !s.is_local && !s.is_array && !s.is_auto;
        bool dump_word = dump_arrays.count(s.id) > 0;
        if (s.nex_id >= 0) {
            s.nex_id = find_canon_nex(s.nex_id);
            NexInfo& nx = nexuses[s.nex_id];
            nx.sig_ids.push_back(s.id);
            if (s.is_forced) nx.is_forced = true;
            if (s.is_cassigned) nx.is_cassigned = true;
            if (s.read_in_proc || dumpable) nx.read_in_proc = true;
            if (s.used_in_fmt_v) nx.used_in_fmt_v = true;
        }
        for (auto& wn : s.word_nex_ids) {
            if (wn >= 0) {
                wn = find_canon_nex(wn);
                NexInfo& nx = nexuses[wn];
                nx.sig_ids.push_back(s.id);
                if (dump_word) nx.read_in_proc = true;
                if (s.read_in_proc) nx.read_in_proc = true;
                if (s.used_in_fmt_v) nx.used_in_fmt_v = true;
            }
        }
    }
    for (auto& c : consts) c.out_nex = find_canon_nex(c.out_nex);
    for (auto& l : logics) {
        l.out_nex = find_canon_nex(l.out_nex);
        for (auto& x : l.in_nex) x = find_canon_nex(x);
    }
    for (auto& lp : lpms) {
        lp.out_nex = find_canon_nex(lp.out_nex);
        for (auto& x : lp.in_nex) x = find_canon_nex(x);
        lp.sel_nex = find_canon_nex(lp.sel_nex);
        lp.clk_nex = find_canon_nex(lp.clk_nex);
        lp.en_nex = find_canon_nex(lp.en_nex);
        lp.aclr_nex = find_canon_nex(lp.aclr_nex);
        lp.aset_nex = find_canon_nex(lp.aset_nex);
        lp.sclr_nex = find_canon_nex(lp.sclr_nex);
        lp.sset_nex = find_canon_nex(lp.sset_nex);
        if (!lp.elided && ivl_lpm_type(lp.lpm) == IVL_LPM_ARRAY && lp.array_sig_id >= 0) {
            for (int32_t wn : sigs[lp.array_sig_id].word_nex_ids) {
                if (wn >= 0) nexuses[wn].read_in_proc = true;
            }
        }
    }
    for (auto& ev : events) {
        for (auto& x : ev.any_nex) x = find_canon_nex(x);
        for (auto& x : ev.pos_nex) x = find_canon_nex(x);
        for (auto& x : ev.neg_nex) x = find_canon_nex(x);
        for (auto& x : ev.edg_nex) x = find_canon_nex(x);
    }
    for (auto& dl : dyn_links) {
        dl.src_nex = find_canon_nex(dl.src_nex);
    }

    // Populate width, vtype, stype from attached signals
    for (size_t i = 0; i < nexuses.size(); ++i) {
        if (nexuses[i].canon_id != int32_t(i)) continue;
        NexInfo& nx = nexuses[i];
        for (int32_t sid : nx.sig_ids) {
            const SignalInfo& s = sigs[sid];
            nx.width = s.width;
            ivl_variable_type_t vt = ivl_signal_data_type(s.sig);
            // Compiler temporaries take BOOL from one operand (e.g. 32'd77 / v)
            // but may carry X/Z, so only declared signals make a net 2-state.
            if (vt == IVL_VT_BOOL && s.is_local) vt = IVL_VT_LOGIC;
            if (vt == IVL_VT_REAL) nx.vtype = IVL_VT_REAL;
            else if (nx.vtype != IVL_VT_REAL && vt == IVL_VT_LOGIC) nx.vtype = IVL_VT_LOGIC;
            else if (nx.vtype == IVL_VT_NO_TYPE) nx.vtype = vt;

            ivl_signal_type_t st = ivl_signal_type(s.sig);
            if (st == IVL_SIT_REG) nx.has_reg_driver = true;
            else if (st != IVL_SIT_TRI && st != IVL_SIT_NONE) nx.stype = st;
        }
    }

    // Add drivers from constants, logics, LPMs, regs
    for (const auto& c : consts) {
        if (c.out_nex < 0) continue;
        NexInfo& nx = nexuses[c.out_nex];
        nx.width = ivl_const_width(c.con);
        if (ivl_const_type(c.con) == IVL_VT_REAL) nx.vtype = IVL_VT_REAL;
        DriverRef dr{DriverKind::CONST, c.id, c.str0, c.str1, false, 0, 0};
        nx.drivers.push_back(dr);
        if (c.str0 != IVL_DR_STRONG || c.str1 != IVL_DR_STRONG) nx.is_strength_aware = true;
    }
    for (const auto& l : logics) {
        if (l.elided || l.out_nex < 0) continue;
        NexInfo& nx = nexuses[l.out_nex];
        nx.width = ivl_logic_width(l.log);
        ivl_logic_t lt = ivl_logic_type(l.log);
        DriverKind dk = DriverKind::LOGIC;
        if (lt == IVL_LO_PULLUP) dk = DriverKind::PULLUP;
        else if (lt == IVL_LO_PULLDOWN) dk = DriverKind::PULLDOWN;
        DriverRef dr{dk, l.id, l.str0, l.str1, false, 0, 0};
        nx.drivers.push_back(dr);
        if (l.str0 != IVL_DR_STRONG || l.str1 != IVL_DR_STRONG ||
            lt == IVL_LO_BUFIF0 || lt == IVL_LO_BUFIF1 ||
            lt == IVL_LO_NOTIF0 || lt == IVL_LO_NOTIF1 ||
            lt == IVL_LO_PULLUP || lt == IVL_LO_PULLDOWN) {
            nx.is_strength_aware = true;
        }
    }
    for (const auto& lp : lpms) {
        if (lp.elided || lp.out_nex < 0) continue;
        NexInfo& nx = nexuses[lp.out_nex];
        ivl_lpm_type_t lt = ivl_lpm_type(lp.lpm);
        unsigned out_w = ivl_lpm_width(lp.lpm);
        switch (lt) {
            case IVL_LPM_CMP_EQ: case IVL_LPM_CMP_NE: case IVL_LPM_CMP_EEQ:
            case IVL_LPM_CMP_NEE: case IVL_LPM_CMP_EQX: case IVL_LPM_CMP_EQZ:
            case IVL_LPM_CMP_WEQ: case IVL_LPM_CMP_WNE: case IVL_LPM_CMP_GT:
            case IVL_LPM_CMP_GE: case IVL_LPM_RE_AND: case IVL_LPM_RE_OR:
            case IVL_LPM_RE_XOR: case IVL_LPM_RE_NAND: case IVL_LPM_RE_NOR:
            case IVL_LPM_RE_XNOR:
                out_w = 1;
                break;
            case IVL_LPM_PART_PV:
                out_w = nx.width;
                break;
            default:
                break;
        }
        if (lt != IVL_LPM_PART_PV && out_w > 0) nx.width = out_w;
        if (lt == IVL_LPM_CAST_REAL) nx.vtype = IVL_VT_REAL;
        DriverRef dr{DriverKind::LPM, lp.id, lp.str0, lp.str1,
                     (lt == IVL_LPM_PART_PV),
                     (lt == IVL_LPM_PART_PV ? ivl_lpm_base(lp.lpm) : 0U),
                     (lt == IVL_LPM_PART_PV ? ivl_lpm_width(lp.lpm) : 0U)};
        nx.drivers.push_back(dr);
        if (lp.str0 != IVL_DR_STRONG || lp.str1 != IVL_DR_STRONG || lt == IVL_LPM_CONCATZ) {
            nx.is_strength_aware = true;
        }
    }
    for (const auto& s : sigs) {
        if (s.nex_id >= 0 && s.is_reg) {
            NexInfo& nx = nexuses[s.nex_id];
            nx.drivers.push_back({DriverKind::REG, s.id, 6, 6, false, 0, 0});
        }
    }

    for (const auto& lp : lpms) {
        if (ivl_lpm_type(lp.lpm) == IVL_LPM_SFUNC && nexuses[lp.in_nex[0]].vtype == IVL_VT_REAL) {
            sorry_msg(*this, ivl_lpm_file(lp.lpm), ivl_lpm_lineno(lp.lpm), "$clog2 of a real value is not supported in tgt-cpp yet");
        }
    }

    // A wor/wand net with a non-strong driver must be resolved by strength.
    const std::vector<bool> weak = weak_nets();
    for (auto& nx : nexuses) {
        if (nx.canon_id != nx.id || nx.drivers.size() < 2 ||
            (nx.stype != IVL_SIT_TRIAND && nx.stype != IVL_SIT_TRIOR)) continue;
        for (const auto& dr : nx.drivers) {
            if (dr.str0 != IVL_DR_STRONG || dr.str1 != IVL_DR_STRONG) nx.wired_s8 = true;
            if (dr.kind == DriverKind::LOGIC) {
                const LogicInfo& l = logics[dr.obj_id];
                if (ivl_logic_type(l.log) == IVL_LO_BUFT && l.in_nex[0] >= 0 && weak[l.in_nex[0]])
                    nx.wired_s8 = true;
            } else if (dr.kind == DriverKind::LPM) {
                const LpmInfo& lp = lpms[dr.obj_id];
                ivl_lpm_type_t lt = ivl_lpm_type(lp.lpm);
                if (lt != IVL_LPM_PART_PV && lt != IVL_LPM_CONCATZ) continue;
                for (int32_t in : lp.in_nex) if (in >= 0 && weak[in]) nx.wired_s8 = true;
            }
        }
        if (nx.wired_s8) nx.is_strength_aware = true;
    }

    // Identify pure compile-time constant nexuses and seed has_vec8
    for (auto& nx : nexuses) {
        if (nx.canon_id != nx.id) continue;
        if (nx.drivers.size() == 1 && nx.drivers[0].kind == DriverKind::CONST &&
            !nx.is_forced && !nx.is_cassigned && nx.sig_ids.empty()) {
            const ConstInfo& ci = consts[nx.drivers[0].obj_id];
            if (!ci.delay.has_delay) {
                nx.is_const = true;
                nx.const_id = ci.id;
            }
        }
        if (nx.stype == IVL_SIT_TRI0 || nx.stype == IVL_SIT_TRI1 ||
            (nx.drivers.size() > 1 && !nx.wired4())) {
            nx.has_vec8 = true;
        }
        for (const auto& dr : nx.drivers) {
            if (dr.str0 != IVL_DR_STRONG || dr.str1 != IVL_DR_STRONG ||
                dr.kind == DriverKind::PULLUP || dr.kind == DriverKind::PULLDOWN) {
                nx.has_vec8 = true;
                break;
            }
            if (dr.kind == DriverKind::LOGIC) {
                ivl_logic_t lt = ivl_logic_type(logics[dr.obj_id].log);
                if (lt == IVL_LO_BUFIF0 || lt == IVL_LO_BUFIF1 ||
                    lt == IVL_LO_NOTIF0 || lt == IVL_LO_NOTIF1) {
                    nx.has_vec8 = true;
                    break;
                }
            }
        }
    }

    // Forward fixpoint for nx.has_vec8 through strength-preserving primitives/LPMs
    bool v8_changed = true;
    while (v8_changed) {
        v8_changed = false;
        for (const auto& l : logics) {
            if (l.elided || l.out_nex < 0 || l.in_nex.empty()) continue;
            ivl_logic_t lt = ivl_logic_type(l.log);
            if (lt == IVL_LO_BUFT) {
                int32_t inx = l.in_nex[0];
                if (inx >= 0 && nexuses[inx].has_vec8 && !nexuses[l.out_nex].has_vec8) {
                    nexuses[l.out_nex].has_vec8 = true;
                    v8_changed = true;
                }
            }
        }
        for (const auto& lp : lpms) {
            if (lp.elided || lp.out_nex < 0) continue;
            ivl_lpm_type_t lt = ivl_lpm_type(lp.lpm);
            if (lt == IVL_LPM_PART_PV) {
                if (!lp.in_nex.empty() && lp.in_nex[0] >= 0 &&
                    nexuses[lp.in_nex[0]].has_vec8 && !nexuses[lp.out_nex].has_vec8) {
                    nexuses[lp.out_nex].has_vec8 = true;
                    v8_changed = true;
                }
            } else if (lt == IVL_LPM_CONCATZ) {
                for (int32_t inx : lp.in_nex) {
                    if (inx >= 0 && nexuses[inx].has_vec8 && !nexuses[lp.out_nex].has_vec8) {
                        nexuses[lp.out_nex].has_vec8 = true;
                        v8_changed = true;
                        break;
                    }
                }
            }
        }
    }

    // Backward fixpoint for nx.store_vec8
    for (auto& nx : nexuses) {
        if (nx.canon_id != nx.id) continue;
        if (nx.has_vec8 && !nx.is_const && !nx.is_dead && nx.used_in_fmt_v) {
            nx.store_vec8 = true;
        }
        // A lone highz0/highz1 driver turns 0 or 1 into z, which only the
        // strength path does.
        if (!nx.is_const && !nx.is_dead && nx.vtype != IVL_VT_REAL && nx.drivers.size() == 1 &&
            (nx.drivers[0].str0 == IVL_DR_HiZ || nx.drivers[0].str1 == IVL_DR_HiZ)) {
            nx.store_vec8 = true;
        }
    }
    auto out_demands_vec8 = [&](int32_t out_nex) -> bool {
        if (out_nex < 0) return false;
        const NexInfo& onx = nexuses[out_nex];
        return onx.store_vec8 ||
               (onx.drivers.size() > 1 && !onx.wired4());
    };
    bool s8_changed = true;
    while (s8_changed) {
        s8_changed = false;
        for (const auto& l : logics) {
            if (l.elided || l.out_nex < 0 || l.in_nex.empty()) continue;
            ivl_logic_t lt = ivl_logic_type(l.log);
            if (lt == IVL_LO_BUFT && out_demands_vec8(l.out_nex)) {
                int32_t id = l.in_nex[0];
                if (id >= 0) {
                    NexInfo& inx = nexuses[id];
                    if (inx.has_vec8 && !inx.is_const && !inx.is_dead && !inx.store_vec8) {
                        inx.store_vec8 = true;
                        s8_changed = true;
                    }
                }
            }
        }
        for (const auto& lp : lpms) {
            if (lp.elided || lp.out_nex < 0 || !out_demands_vec8(lp.out_nex)) continue;
            ivl_lpm_type_t lt = ivl_lpm_type(lp.lpm);
            if (lt == IVL_LPM_PART_PV) {
                if (!lp.in_nex.empty() && lp.in_nex[0] >= 0) {
                    NexInfo& inx = nexuses[lp.in_nex[0]];
                    if (inx.has_vec8 && !inx.is_const && !inx.is_dead && !inx.store_vec8) {
                        inx.store_vec8 = true;
                        s8_changed = true;
                    }
                }
            } else if (lt == IVL_LPM_CONCATZ) {
                for (int32_t id : lp.in_nex) {
                    if (id >= 0) {
                        NexInfo& inx = nexuses[id];
                        if (inx.has_vec8 && !inx.is_const && !inx.is_dead && !inx.store_vec8) {
                            inx.store_vec8 = true;
                            s8_changed = true;
                        }
                    }
                }
            }
        }
    }

    // Identify disjoint PART_PV nexuses (including mixed REG + disjoint PART_PV),
    // finalize is_strength_aware, and default remaining IVL_VT_NO_TYPE to IVL_VT_LOGIC
    for (auto& nx : nexuses) {
        if (nx.vtype == IVL_VT_NO_TYPE) nx.vtype = IVL_VT_LOGIC;
        if (nx.canon_id != nx.id) continue;
        // If sole driver is a 2-state REG aliased with a 4-state wire (e.g. wire x = a[0]), keep IVL_VT_BOOL
        if (nx.vtype != IVL_VT_REAL && nx.has_reg_driver &&
            (nx.drivers.empty() || (nx.drivers.size() == 1 && nx.drivers[0].kind == DriverKind::REG))) {
            bool has_bool_reg = false, has_logic_reg = false;
            for (int32_t sid : nx.sig_ids) {
                const SignalInfo& s = sigs[sid];
                if (ivl_signal_type(s.sig) == IVL_SIT_REG) {
                    ivl_variable_type_t vt = ivl_signal_data_type(s.sig);
                    if (vt == IVL_VT_BOOL) has_bool_reg = true;
                    else if (vt == IVL_VT_LOGIC) has_logic_reg = true;
                }
            }
            if (has_bool_reg && !has_logic_reg) nx.vtype = IVL_VT_BOOL;
        }
        // Check if all non-REG drivers are pairwise-disjoint zero-delay strong constant PART_PV LPMs
        if (!nx.store_vec8 && !nx.is_forced && !nx.is_cassigned && nx.vtype != IVL_VT_REAL &&
            (nx.stype == IVL_SIT_TRI || nx.stype == IVL_SIT_REG || nx.stype == IVL_SIT_UWIRE) &&
            !nx.drivers.empty() && nx.width > 0) {
            bool all_disjoint = true;
            bool has_part_pv = false;
            std::vector<bool> used(nx.width, false);
            for (const auto& dr : nx.drivers) {
                if (dr.kind == DriverKind::REG) continue;
                if (dr.kind != DriverKind::LPM || !dr.is_partial) { all_disjoint = false; break; }
                const LpmInfo& lp = lpms[dr.obj_id];
                if (lp.elided || lp.delay.has_delay ||
                    lp.str0 != IVL_DR_STRONG || lp.str1 != IVL_DR_STRONG ||
                    lp.in_nex.size() != 1 || dr.part_width == 0 ||
                    dr.part_base + dr.part_width > nx.width) {
                    all_disjoint = false;
                    break;
                }
                if (lp.in_nex[0] >= 0 && nexuses[lp.in_nex[0]].has_vec8) {
                    all_disjoint = false;
                    break;
                }
                has_part_pv = true;
                for (unsigned b = dr.part_base; b < dr.part_base + dr.part_width; ++b) {
                    if (used[b]) { all_disjoint = false; break; }
                    used[b] = true;
                }
                if (!all_disjoint) break;
            }
            if (all_disjoint && has_part_pv) {
                nx.is_disjoint_part_pv = true;
                nx.is_strength_aware = false;
            }
        }
        // Any multi-driver TRI/TRI0/TRI1 nexus needs strength resolution (unless WAND/WOR or disjoint PART_PV)
        if (!nx.is_disjoint_part_pv && nx.drivers.size() > 1 &&
            nx.stype != IVL_SIT_TRIAND && nx.stype != IVL_SIT_TRIOR) {
            nx.is_strength_aware = true;
        }
        if (nx.stype == IVL_SIT_TRI0 || nx.stype == IVL_SIT_TRI1) {
            nx.is_strength_aware = true;
        }
    }
}

void DesignIR::resolve_nexuses() {
    // Link IVL_LPM_ARRAY to its signal id
    for (auto& lp : lpms) {
        if (ivl_lpm_type(lp.lpm) == IVL_LPM_ARRAY) {
            lp.array_sig_id = sig_id_of(ivl_lpm_array(lp.lpm));
        }
    }

    // Mark forced/cassigned nexuses BEFORE BUFZ elision so forced nets are never merged away
    for (const auto& s : sigs) {
        if (s.nex_id >= 0) {
            if (s.is_forced) nexuses[s.nex_id].is_forced = true;
            if (s.is_cassigned) nexuses[s.nex_id].is_cassigned = true;
        }
    }

    // First pass: count drivers per raw nexus to know which BUFZ/BUFT can be elided
    std::vector<int> raw_drv_count(nexuses.size(), 0);
    for (const auto& c : consts) {
        if (c.out_nex >= 0) raw_drv_count[c.out_nex]++;
    }
    for (const auto& l : logics) {
        if (l.out_nex >= 0) raw_drv_count[l.out_nex]++;
    }
    for (const auto& lp : lpms) {
        if (lp.out_nex >= 0) raw_drv_count[lp.out_nex]++;
    }
    for (const auto& s : sigs) {
        if (s.nex_id >= 0 && s.is_reg) raw_drv_count[s.nex_id]++;
    }

    // Helper: check if raw nexus has any non-TRI net type (TRI0/TRI1/TRIAND/TRIOR)
    std::vector<bool> raw_special_net(nexuses.size(), false);
    for (const auto& s : sigs) {
        if (s.nex_id >= 0) {
            ivl_signal_type_t st = ivl_signal_type(s.sig);
            if (st == IVL_SIT_TRI0 || st == IVL_SIT_TRI1 ||
                st == IVL_SIT_TRIAND || st == IVL_SIT_TRIOR) {
                raw_special_net[s.nex_id] = true;
            }
        }
    }

    // Elide transparent zero-delay strong-drive BUFZ/BUFT. A BUFZ is only
    // transparent if its input can never carry a non-strong strength.
    const std::vector<bool> weak_in = weak_nets();
    for (auto& l : logics) {
        ivl_logic_t lt = ivl_logic_type(l.log);
        if ((lt == IVL_LO_BUFZ || lt == IVL_LO_BUFT) &&
            !l.delay.has_delay &&
            l.str0 == IVL_DR_STRONG && l.str1 == IVL_DR_STRONG &&
            l.out_nex >= 0 && l.in_nex.size() == 1 && l.in_nex[0] >= 0) {
            int32_t out_c = find_canon_nex(l.out_nex);
            int32_t in_c = find_canon_nex(l.in_nex[0]);
            if (lt == IVL_LO_BUFZ && weak_in[in_c]) continue;
            if (out_c != in_c && raw_drv_count[l.out_nex] == 1 && raw_drv_count[out_c] == 1 &&
                !raw_special_net[l.out_nex] && !raw_special_net[out_c] &&
                !nexuses[out_c].is_forced && !nexuses[in_c].is_forced &&
                !nexuses[out_c].is_cassigned && !nexuses[in_c].is_cassigned) {
                nexuses[out_c].canon_id = in_c;
                l.elided = true;
            }
        }
    }

    // Initial canonical metadata build (identifies is_disjoint_part_pv)
    rebuild_nexus_metadata();

    // A part select drives strong, so it must not merge with a weak source.
    const std::vector<bool> weak = weak_nets();

    // 3b/3c. Unified fixpoint loop:
    //   - Exact-slice PART_VP forwarding through disjoint PART_PV
    //   - CONCAT/CONCATZ -> constant PART_VP forwarding (exact elision + sub-slice rewrite)
    //   - Constant PART_VP(PART_VP) composition
    //   - Duplicate constant PART_VP CSE
    struct PartVpKey {
        int32_t in_nex;
        unsigned base;
        unsigned width;
        bool operator==(const PartVpKey& o) const noexcept {
            return in_nex == o.in_nex && base == o.base && width == o.width;
        }
    };
    struct PartVpHash {
        size_t operator()(const PartVpKey& k) const noexcept {
            size_t h = std::hash<int32_t>{}(k.in_nex);
            h ^= std::hash<unsigned>{}(k.base) * 2654435761ULL;
            h ^= std::hash<unsigned>{}(k.width) * 40503ULL;
            return h;
        }
    };

    bool fwd_changed = true;
    while (fwd_changed) {
        fwd_changed = false;
        std::unordered_map<PartVpKey, int32_t, PartVpHash> vp_cse;

        for (auto& lp : lpms) {
            if (lp.elided || ivl_lpm_type(lp.lpm) != IVL_LPM_PART_VP) continue;
            if (lp.delay.has_delay || lp.str0 != IVL_DR_STRONG || lp.str1 != IVL_DR_STRONG ||
                lp.in_nex.size() != 1 || lp.in_nex[0] < 0 || lp.out_nex < 0) continue;

            int32_t vn = find_canon_nex(lp.in_nex[0]);
            int32_t on = find_canon_nex(lp.out_nex);
            if (vn < 0 || on < 0) continue;
            const NexInfo& onx = nexuses[on];
            if (onx.drivers.size() != 1 || onx.stype != IVL_SIT_TRI ||
                onx.is_forced || onx.is_cassigned) continue;

            unsigned base = lp.has_custom_base ? lp.part_base : ivl_lpm_base(lp.lpm);
            unsigned pw = ivl_lpm_width(lp.lpm);
            const NexInfo& vnx = nexuses[vn];

            // (i) Exact-slice PART_VP forwarding through disjoint PART_PV
            if (vnx.is_disjoint_part_pv && !vnx.has_reg_driver) {
                bool elided_now = false;
                for (const auto& dr : vnx.drivers) {
                    if (dr.kind == DriverKind::LPM && dr.is_partial &&
                        dr.part_base == base && dr.part_width == pw) {
                        int32_t src = find_canon_nex(lpms[dr.obj_id].in_nex[0]);
                        if (src >= 0 && src != on && !weak[src] &&
                            !nexuses[src].is_forced && !nexuses[src].is_cassigned &&
                            nexuses[src].width == onx.width && nexuses[src].vtype == onx.vtype) {
                            lp.elided = true;
                            nexuses[on].canon_id = src;
                            fwd_changed = true;
                            elided_now = true;
                        }
                        break;
                    }
                }
                if (elided_now) continue;
            }

            // (ii) Forward through IVL_LPM_CONCAT / IVL_LPM_CONCATZ or compose PART_VP(PART_VP)
            if (vnx.drivers.size() == 1 && vnx.drivers[0].kind == DriverKind::LPM &&
                !vnx.is_forced && !vnx.is_cassigned && vnx.stype == IVL_SIT_TRI &&
                vnx.vtype != IVL_VT_REAL) {
                const LpmInfo& drv = lpms[vnx.drivers[0].obj_id];
                ivl_lpm_type_t dlt = ivl_lpm_type(drv.lpm);
                if (!drv.elided && !drv.delay.has_delay &&
                    drv.str0 == IVL_DR_STRONG && drv.str1 == IVL_DR_STRONG) {
                    if (dlt == IVL_LPM_CONCAT || dlt == IVL_LPM_CONCATZ) {
                        unsigned off = 0;
                        bool handled = false;
                        for (size_t k = 0; k < drv.in_nex.size(); ++k) {
                            int32_t src = find_canon_nex(drv.in_nex[k]);
                            if (src < 0) break;
                            unsigned wk = nexuses[src].width;
                            if (base == off && pw == wk) {
                                if (src != on && !weak[src] &&
                                    !nexuses[src].is_forced && !nexuses[src].is_cassigned &&
                                    nexuses[src].width == onx.width && nexuses[src].vtype == onx.vtype) {
                                    lp.elided = true;
                                    nexuses[on].canon_id = src;
                                    fwd_changed = true;
                                    handled = true;
                                }
                                break;
                            } else if (base >= off && base + pw <= off + wk) {
                                if (src != on && !nexuses[src].is_forced && !nexuses[src].is_cassigned) {
                                    lp.in_nex[0] = src;
                                    lp.part_base = base - off;
                                    lp.has_custom_base = true;
                                    fwd_changed = true;
                                    base = lp.part_base;
                                    vn = src;
                                }
                                break;
                            }
                            off += wk;
                        }
                        if (handled) continue;
                    } else if (dlt == IVL_LPM_PART_VP && drv.in_nex.size() == 1 && drv.in_nex[0] >= 0) {
                        unsigned up_base = drv.has_custom_base ? drv.part_base : ivl_lpm_base(drv.lpm);
                        unsigned up_w = ivl_lpm_width(drv.lpm);
                        int32_t grand = find_canon_nex(drv.in_nex[0]);
                        if (base + pw <= up_w && grand >= 0 && grand != on &&
                            !nexuses[grand].is_forced && !nexuses[grand].is_cassigned) {
                            lp.in_nex[0] = grand;
                            lp.part_base = up_base + base;
                            lp.has_custom_base = true;
                            fwd_changed = true;
                            base = lp.part_base;
                            vn = grand;
                        }
                    }
                }
            }

            // (iii) Duplicate constant PART_VP CSE
            PartVpKey key{find_canon_nex(lp.in_nex[0]), base, pw};
            auto it = vp_cse.find(key);
            if (it == vp_cse.end()) {
                vp_cse.emplace(key, on);
            } else {
                int32_t rep = find_canon_nex(it->second);
                if (rep != on && !nexuses[rep].is_forced && !nexuses[rep].is_cassigned &&
                    nexuses[rep].width == onx.width && nexuses[rep].vtype == onx.vtype) {
                    lp.elided = true;
                    nexuses[on].canon_id = rep;
                    fwd_changed = true;
                }
            }
        }
    }

    // 3d. Re-remap all canonical nexus IDs and rebuild metadata cleanly
    rebuild_nexus_metadata();

    // 3e. Generalized fixpoint dead-wiring LPM nexus pruning
    bool pruned = true;
    while (pruned) {
        pruned = false;
        std::vector<int> reader_cnt(nexuses.size(), 0);
        for (const auto& l : logics) {
            if (l.elided) continue;
            for (int32_t inx : l.in_nex) if (inx >= 0) reader_cnt[inx]++;
        }
        for (const auto& lp : lpms) {
            if (lp.elided) continue;
            for (int32_t inx : lp.in_nex) if (inx >= 0) reader_cnt[inx]++;
            if (lp.sel_nex >= 0) reader_cnt[lp.sel_nex]++;
            if (lp.clk_nex >= 0) reader_cnt[lp.clk_nex]++;
            if (lp.en_nex >= 0) reader_cnt[lp.en_nex]++;
            if (lp.aclr_nex >= 0) reader_cnt[lp.aclr_nex]++;
            if (lp.aset_nex >= 0) reader_cnt[lp.aset_nex]++;
            if (lp.sclr_nex >= 0) reader_cnt[lp.sclr_nex]++;
            if (lp.sset_nex >= 0) reader_cnt[lp.sset_nex]++;
            if (ivl_lpm_type(lp.lpm) == IVL_LPM_ARRAY && lp.array_sig_id >= 0) {
                for (int32_t wn : sigs[lp.array_sig_id].word_nex_ids) {
                    if (wn >= 0) reader_cnt[wn]++;
                }
            }
        }
        for (const auto& ev : events) {
            for (int32_t x : ev.any_nex) if (x >= 0) reader_cnt[x]++;
            for (int32_t x : ev.pos_nex) if (x >= 0) reader_cnt[x]++;
            for (int32_t x : ev.neg_nex) if (x >= 0) reader_cnt[x]++;
            for (int32_t x : ev.edg_nex) if (x >= 0) reader_cnt[x]++;
        }
        for (const auto& dl : dyn_links) {
            if (dl.src_nex >= 0) reader_cnt[dl.src_nex]++;
        }
        for (auto& nx : nexuses) {
            if (nx.canon_id != nx.id || nx.is_dead || nx.read_in_proc ||
                nx.is_forced || nx.is_cassigned || nx.stype != IVL_SIT_TRI ||
                nx.drivers.empty() || reader_cnt[nx.id] > 0) continue;

            bool all_wiring_lpm = true;
            for (const auto& dr : nx.drivers) {
                if (dr.kind != DriverKind::LPM) { all_wiring_lpm = false; break; }
                const LpmInfo& dlp = lpms[dr.obj_id];
                if (dlp.elided || dlp.delay.has_delay) { all_wiring_lpm = false; break; }
                ivl_lpm_type_t dlt = ivl_lpm_type(dlp.lpm);
                bool ok = (dlt == IVL_LPM_PART_PV ||
                           dlt == IVL_LPM_CONCAT ||
                           dlt == IVL_LPM_CONCATZ ||
                           (dlt == IVL_LPM_PART_VP && dlp.in_nex.size() == 1));
                if (!ok) { all_wiring_lpm = false; break; }
            }
            if (!all_wiring_lpm) continue;

            for (const auto& dr : nx.drivers) {
                lpms[dr.obj_id].elided = true;
            }
            nx.is_dead = true;
            pruned = true;
        }
    }

    // Reject mixed procedural (REG) + continuous drivers on the same canonical nexus
    // (unless all continuous drivers are pairwise-disjoint zero-delay strong PART_PV)
    for (const auto& nx : nexuses) {
        if (nx.canon_id != nx.id || nx.is_dead) continue;
        if (nx.has_reg_driver && nx.drivers.size() > 1 && !nx.is_disjoint_part_pv) {
            sorry_msg(*this, nullptr, 0, "mixed procedural and continuous drivers on the same variable are not supported in tgt-cpp yet");
            return;
        }
    }
}

void DesignIR::classify_processes() {
    for (auto& pr : procs) {
        ivl_statement_t st = ivl_process_stmt(pr.proc);
        if ((pr.ptype == IVL_PR_ALWAYS || pr.ptype == IVL_PR_ALWAYS_FF ||
             pr.ptype == IVL_PR_ALWAYS_COMB || pr.ptype == IVL_PR_ALWAYS_LATCH) &&
            st && ivl_statement_type(st) == IVL_ST_WAIT) {
            ivl_statement_t body = ivl_stmt_sub_stmt(st);
            if (!stmt_can_suspend(body, *this)) {
                pr.is_tier0 = true;
                pr.tier0_body = body;
                pr.tier0_t0_trigger = (ivl_stmt_needs_t0_trigger(st) != 0);
                unsigned nev = ivl_stmt_nevent(st);
                for (unsigned i = 0; i < nev; ++i) {
                    int32_t eid = event_id_of(ivl_stmt_events(st, i));
                    if (eid >= 0) {
                        pr.tier0_events.push_back(eid);
                        events[eid].tier0_procs.push_back(pr.id);
                    }
                }
            }
        }
        if (!pr.is_tier0) {
            // Mark any events waited on by Tier 1 processes
            std::vector<ivl_statement_t> stack;
            std::unordered_set<ivl_scope_t> visited_tasks;
            if (st) stack.push_back(st);
            while (!stack.empty()) {
                ivl_statement_t cur = stack.back();
                stack.pop_back();
                if (!cur) continue;
                switch (ivl_statement_type(cur)) {
                    case IVL_ST_WAIT:
                        for (unsigned i = 0; i < ivl_stmt_nevent(cur); ++i) {
                            int32_t eid = event_id_of(ivl_stmt_events(cur, i));
                            if (eid >= 0) events[eid].has_tier1_waiters = true;
                        }
                        stack.push_back(ivl_stmt_sub_stmt(cur));
                        break;
                    case IVL_ST_BLOCK:
                    case IVL_ST_FORK:
                        for (unsigned i = 0; i < ivl_stmt_block_count(cur); ++i)
                            stack.push_back(ivl_stmt_block_stmt(cur, i));
                        break;
                    case IVL_ST_CONDIT:
                        stack.push_back(ivl_stmt_cond_true(cur));
                        stack.push_back(ivl_stmt_cond_false(cur));
                        break;
                    case IVL_ST_CASE: case IVL_ST_CASEX: case IVL_ST_CASEZ: case IVL_ST_CASER:
                        for (unsigned i = 0; i < ivl_stmt_case_count(cur); ++i)
                            stack.push_back(ivl_stmt_case_stmt(cur, i));
                        break;
                    case IVL_ST_FORLOOP:
                        stack.push_back(ivl_stmt_init_stmt(cur));
                        stack.push_back(ivl_stmt_sub_stmt(cur));
                        stack.push_back(ivl_stmt_step_stmt(cur));
                        break;
                    case IVL_ST_WHILE: case IVL_ST_DO_WHILE: case IVL_ST_REPEAT:
                    case IVL_ST_FOREVER: case IVL_ST_DELAY: case IVL_ST_DELAYX:
                        stack.push_back(ivl_stmt_sub_stmt(cur));
                        break;
                    case IVL_ST_UTASK: {
                        ivl_scope_t tsc = ivl_stmt_call(cur);
                        if (tsc && visited_tasks.insert(tsc).second) {
                            stack.push_back(ivl_scope_def(tsc));
                        }
                        break;
                    }
                    default:
                        break;
                }
            }
        }
    }
}

static int collect_proc_cb(ivl_process_t net, void* cd) {
    DesignIR* ir = static_cast<DesignIR*>(cd);
    if (ivl_process_analog(net)) {
        sorry_msg(*ir, ivl_process_file(net), ivl_process_lineno(net), "analog processes not supported in tgt-cpp");
        return 1;
    }
    int32_t pid = int32_t(ir->procs.size());
    ProcInfo pi;
    pi.id = pid;
    pi.proc = net;
    pi.scope_id = ir->scope_id_of(ivl_process_scope(net));
    pi.ptype = ivl_process_type(net);
    for (unsigned i = 0; i < ivl_process_attr_cnt(net); ++i) {
        ivl_attribute_t att = ivl_process_attr_val(net, i);
        if (std::strcmp(att->key, "_ivl_schedule_init") == 0) pi.init_flag = true;
        else if (std::strcmp(att->key, "_ivl_schedule_push") == 0 ||
                 std::strcmp(att->key, "ivl_combinational") == 0) pi.push_flag = true;
    }
    ir->procs.push_back(std::move(pi));
    return 0;
}

bool DesignIR::build(ivl_design_t des) {
    design = des;
    time_precision = ivl_design_time_precision(des);

    if (ivl_design_disciplines(des) > 0) {
        sorry_msg(*this, nullptr, 0, "Verilog-AMS disciplines are not supported in tgt-cpp");
        return false;
    }

    // 1. Collect scopes, signals, logics, LPMs, events
    ivl_scope_t* roots = nullptr;
    unsigned nroots = 0;
    ivl_design_roots(des, &roots, &nroots);
    for (unsigned i = 0; i < nroots; ++i) {
        collect_scope(roots[i], -1);
        if (errors > 0) return false;
    }

    // 2. Collect design constants
    unsigned nconsts = ivl_design_consts(des);
    for (unsigned i = 0; i < nconsts; ++i) {
        ivl_net_const_t con = ivl_design_const(des, i);
        int32_t cid = int32_t(consts.size());
        ConstInfo ci;
        ci.id = cid;
        ci.con = con;
        ci.out_nex = get_or_add_nex(ivl_const_nex(con));
        ci.delay = extract_delay(ivl_const_delay(con, 0), ivl_const_delay(con, 1), ivl_const_delay(con, 2), time_precision);
        // Find drive strengths from nexus ptr
        ivl_nexus_t nex = ivl_const_nex(con);
        if (nex) {
            for (unsigned p = 0; p < ivl_nexus_ptrs(nex); ++p) {
                ivl_nexus_ptr_t ptr = ivl_nexus_ptr(nex, p);
                if (ivl_nexus_ptr_con(ptr) == con) {
                    ci.str0 = uint8_t(ivl_nexus_ptr_drive0(ptr));
                    ci.str1 = uint8_t(ivl_nexus_ptr_drive1(ptr));
                    break;
                }
            }
        }
        consts.push_back(ci);
        const_map[con] = cid;
    }

    // 3. Collect processes
    ivl_design_process(des, collect_proc_cb, this);
    if (errors > 0) return false;

    // 3b. Reject suspending automatic tasks and events in/probing automatic scopes
    for (int32_t tsid : task_scopes) {
        ivl_scope_t sc = scopes[tsid].scope;
        if (scopes[tsid].is_auto && stmt_can_suspend(ivl_scope_def(sc), *this)) {
            sorry_msg(*this, ivl_scope_file(sc), ivl_scope_lineno(sc),
                      "suspending automatic tasks are not supported in tgt-cpp yet");
            return false;
        }
    }
    auto event_probes_auto = [&](const EventInfo& ev) -> bool {
        auto check_list = [&](const std::vector<int32_t>& nlist) -> bool {
            for (int32_t nid : nlist) {
                if (nid < 0) continue;
                ivl_nexus_t raw = nexuses[nid].raw_nex;
                if (!raw) continue;
                for (unsigned p = 0; p < ivl_nexus_ptrs(raw); ++p) {
                    ivl_signal_t ps = ivl_nexus_ptr_sig(ivl_nexus_ptr(raw, p));
                    if (ps) {
                        int32_t psid = sig_id_of(ps);
                        if (psid >= 0 && sigs[psid].is_auto) return true;
                    }
                }
            }
            return false;
        };
        return check_list(ev.any_nex) || check_list(ev.pos_nex) ||
               check_list(ev.neg_nex) || check_list(ev.edg_nex);
    };
    for (const auto& ev : events) {
        ivl_scope_t esc = ivl_event_scope(ev.ev);
        int32_t esid = scope_id_of(esc);
        if ((esid >= 0 && scopes[esid].is_auto && !ev.is_named) || event_probes_auto(ev)) {
            sorry_msg(*this, ivl_event_file(ev.ev), ivl_event_lineno(ev.ev),
                      "events in automatic scopes are not supported in tgt-cpp yet");
            return false;
        }
    }

    // 4. Pre-scan all processes, functions, and tasks for force/cassign/dumpvars/unsupported
    for (const auto& pr : procs) {
        prescan_stmt(ivl_process_stmt(pr.proc), pr.scope_id);
        if (errors > 0) return false;
    }
    for (int32_t fsid : func_scopes) {
        ivl_scope_t fsc = scopes[fsid].scope;
        prescan_stmt(ivl_scope_def(fsc), fsid);
        if (errors > 0) return false;
        for (unsigned i = 1; i < ivl_scope_ports(fsc); ++i) {
            ivl_signal_t port = ivl_scope_port(fsc, i);
            int32_t psid = sig_id_of(port);
            // Output and inout formals are read back by the caller.
            if (psid >= 0 && ivl_signal_port(port) != IVL_SIP_INPUT) sigs[psid].read_in_proc = true;
            if (ivl_signal_port(port) == IVL_SIP_REF &&
                !body_only_writes_locals(ivl_scope_def(fsc), fsc)) {
                sorry_msg(*this, ivl_scope_file(fsc), ivl_scope_lineno(fsc),
                          "functions with ref arguments that can modify variables are not supported in tgt-cpp yet");
                return false;
            }
        }
    }
    for (int32_t tsid : task_scopes) {
        prescan_stmt(ivl_scope_def(scopes[tsid].scope), tsid);
        if (errors > 0) return false;
    }
    for (const auto& l : logics) {
        prescan_expr(l.delay.rise_expr);
        prescan_expr(l.delay.fall_expr);
        prescan_expr(l.delay.decay_expr);
    }
    for (const auto& lp : lpms) {
        prescan_expr(lp.delay.rise_expr);
        prescan_expr(lp.delay.fall_expr);
        prescan_expr(lp.delay.decay_expr);
        if (ivl_lpm_type(lp.lpm) == IVL_LPM_FF) {
            if (lp.aset_nex >= 0) prescan_expr(ivl_lpm_aset_value(lp.lpm));
            if (lp.sset_nex >= 0) prescan_expr(ivl_lpm_sset_value(lp.lpm));
        }
    }
    for (const auto& c : consts) {
        prescan_expr(c.delay.rise_expr);
        prescan_expr(c.delay.fall_expr);
        prescan_expr(c.delay.decay_expr);
    }
    if (errors > 0) return false;

    // 5. Resolve nexuses (BUFZ elision, driver lists, strength flags, const folding)
    resolve_nexuses();
    if (errors > 0) return false;

    collect_monitor_watches();

    // 6. Classify Tier-0 vs Tier-1 processes
    classify_processes();

    return errors == 0;
}

} // namespace tgt_cpp
