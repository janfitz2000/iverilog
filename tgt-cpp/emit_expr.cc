#include "emit.h"

#include <cassert>
#include <cmath>
#include <cstdarg>
#include <cstring>
#include <sstream>

namespace tgt_cpp {

std::string format_real_lit(double d) {
    if (std::isnan(d)) return "std::numeric_limits<double>::quiet_NaN()";
    if (std::isinf(d)) {
        return (d < 0) ? "(-std::numeric_limits<double>::infinity())"
                       : "std::numeric_limits<double>::infinity()";
    }
    if (d == 0.0 && std::signbit(d)) return "(-0.0)";
    char buf[64];
    std::snprintf(buf, sizeof(buf), "(%.17g)", d);
    return std::string(buf);
}

void CodeBuf::line(const char* fmt, ...) {
    for (int i = 0; i < indent; ++i) std::fputs("  ", fp);
    va_list ap;
    va_start(ap, fmt);
    std::vfprintf(fp, fmt, ap);
    va_end(ap);
    std::fputc('\n', fp);
}

void CodeBuf::raw(const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    std::vfprintf(fp, fmt, ap);
    va_end(ap);
}

std::string vec4_type(unsigned w) {
    if (w == 0) w = 1;
    return "ivl_rt::Vec4<" + std::to_string(w) + ">";
}

std::string vec4_lit_from_bits(const char* bits, unsigned width) {
    if (width == 0) width = 1;
    if (width <= 64) {
        uint64_t a = 0, b = 0;
        for (unsigned i = 0; i < width; ++i) {
            char c = bits[i];
            if (c == '1') a |= (1ULL << i);
            else if (c == 'x' || c == 'X') { a |= (1ULL << i); b |= (1ULL << i); }
            else if (c == 'z' || c == 'Z') { b |= (1ULL << i); }
        }
        char buf[128];
        std::snprintf(buf, sizeof(buf), "ivl_rt::Vec4<%u>::from_raw(0x%llxULL, 0x%llxULL)",
                      width, static_cast<unsigned long long>(a), static_cast<unsigned long long>(b));
        return std::string(buf);
    }
    unsigned nw = (width + 63) / 64;
    std::vector<uint64_t> a(nw, 0), b(nw, 0);
    for (unsigned i = 0; i < width; ++i) {
        char c = bits[i];
        unsigned w = i >> 6, sh = i & 63;
        if (c == '1') a[w] |= (1ULL << sh);
        else if (c == 'x' || c == 'X') { a[w] |= (1ULL << sh); b[w] |= (1ULL << sh); }
        else if (c == 'z' || c == 'Z') { b[w] |= (1ULL << sh); }
    }
    std::ostringstream oss;
    oss << "[]{ static constexpr uint64_t a[" << nw << "]={";
    for (unsigned i = 0; i < nw; ++i) {
        if (i) oss << ",";
        char b2[32];
        std::snprintf(b2, sizeof(b2), "0x%llxULL", static_cast<unsigned long long>(a[i]));
        oss << b2;
    }
    oss << "}; static constexpr uint64_t b[" << nw << "]={";
    for (unsigned i = 0; i < nw; ++i) {
        if (i) oss << ",";
        char b2[32];
        std::snprintf(b2, sizeof(b2), "0x%llxULL", static_cast<unsigned long long>(b[i]));
        oss << b2;
    }
    oss << "}; return ivl_rt::Vec4<" << width << ">::from_words(a,b); }()";
    return oss.str();
}

std::string nex_read_expr(const DesignIR& ir, int32_t nex_id) {
    if (nex_id < 0) return "ivl_rt::Vec4<1>::all_z()";
    const NexInfo& nx = ir.nexuses[nex_id];
    if (nx.is_const && nx.const_id >= 0) {
        const ConstInfo& ci = ir.consts[nx.const_id];
        if (ivl_const_type(ci.con) == IVL_VT_REAL) {
            return format_real_lit(ivl_const_real(ci.con));
        }
        return vec4_lit_from_bits(ivl_const_bits(ci.con), ivl_const_width(ci.con));
    }
    return "n" + std::to_string(nex_id);
}

std::string sig_read_expr(const DesignIR& ir, int32_t sig_id, int32_t cur_func_scope) {
    const SignalInfo& s = ir.sigs[sig_id];
    if (s.is_auto) {
        int32_t root = ir.scopes[s.scope_id].auto_root_id;
        return "rd_S" + std::to_string(root) + "->v_" + std::to_string(sig_id);
    }
    // Check if this signal is a static function's return variable
    if (cur_func_scope >= 0 && s.scope_id == cur_func_scope) {
        ivl_scope_t fsc = ir.scopes[cur_func_scope].scope;
        if (ivl_scope_type(fsc) == IVL_SCT_FUNCTION && ivl_scope_ports(fsc) > 0 &&
            ivl_scope_port(fsc, 0) == s.sig) {
            if (s.nex_id >= 0) return "n" + std::to_string(s.nex_id);
        }
    }
    if (s.nex_id >= 0) return nex_read_expr(ir, s.nex_id);
    return "v_" + std::to_string(sig_id);
}

static std::string pad_expr(const std::string& expr_str, unsigned from_w, unsigned to_w, bool is_signed) {
    if (from_w == to_w) return expr_str;
    return std::string(is_signed ? "ivl_rt::pad_s<" : "ivl_rt::pad_u<") +
           std::to_string(to_w) + ">(" + expr_str + ")";
}

// A 32-bit system function argument, converted the way vpiIntVal does it:
// signed operands are sign extended, wide ones truncated, X/Z bits read as 0.
static std::string int_arg_expr(const DesignIR& ir, ivl_expr_t ex, int32_t cur_scope_id, int32_t cur_func_scope) {
    std::string av = emit_expr_vec4(ir, ex, cur_scope_id, cur_func_scope);
    return "uint32_t((" + pad_expr(av, ivl_expr_width(ex), 32, ivl_expr_signed(ex) != 0) + ").to_u64())";
}

bool expr_has_side_effect(ivl_expr_t ex) {
    if (!ex) return false;
    switch (ivl_expr_type(ex)) {
        case IVL_EX_UFUNC:
            return true;
        case IVL_EX_SFUNC: {
            const char* n = ivl_expr_name(ex);
            if (std::strcmp(n, "$random") == 0 || std::strcmp(n, "$urandom") == 0 ||
                std::strcmp(n, "$urandom_range") == 0 || std::strcmp(n, "$dist_uniform") == 0) return true;
            break;
        }
        case IVL_EX_CONCAT:
            break;
        case IVL_EX_UNARY: {
            char op = ivl_expr_opcode(ex);
            if (op == 'I' || op == 'i' || op == 'D' || op == 'd') return true;
            return expr_has_side_effect(ivl_expr_oper1(ex));
        }
        case IVL_EX_BINARY:
        case IVL_EX_SELECT:
            return expr_has_side_effect(ivl_expr_oper1(ex)) || expr_has_side_effect(ivl_expr_oper2(ex));
        case IVL_EX_TERNARY:
            return expr_has_side_effect(ivl_expr_oper1(ex)) || expr_has_side_effect(ivl_expr_oper2(ex)) ||
                   expr_has_side_effect(ivl_expr_oper3(ex));
        case IVL_EX_SIGNAL:
            return expr_has_side_effect(ivl_expr_oper1(ex));
        default:
            return false;
    }
    for (unsigned i = 0; i < ivl_expr_parms(ex); ++i) {
        if (expr_has_side_effect(ivl_expr_parm(ex, i))) return true;
    }
    return false;
}

// True if one operand has a side effect and another is not a constant: the
// other one may then observe it (e.g. `n - f(0)` where f modifies n).
bool needs_ordering(const std::vector<ivl_expr_t>& ops) {
    unsigned variable = 0;
    bool effect = false;
    for (ivl_expr_t e : ops) {
        if (!e) continue;
        ivl_expr_type_t t = ivl_expr_type(e);
        if (t == IVL_EX_NUMBER || t == IVL_EX_ULONG || t == IVL_EX_STRING ||
            t == IVL_EX_REALNUM || t == IVL_EX_DELAY) continue;
        ++variable;
        effect = effect || expr_has_side_effect(e);
    }
    return effect && variable >= 2;
}

std::string Sequence::bind(const std::string& e) {
    static unsigned next_id = 0;
    std::string name = "_sq" + std::to_string(next_id++);
    pre += "auto " + name + " = " + e + "; ";
    return name;
}

std::string Sequence::wrap(const std::string& body) const {
    if (pre.empty()) return body;
    return "([&]() { " + pre + "return " + body + "; })()";
}

// Bind the two operands of a binary operator if their order matters. As in
// vvp, the left one goes first except for > and >=.
static void order_binary(Sequence& seq, ivl_expr_t ex, std::string& lv, std::string& rv) {
    if (!needs_ordering({ivl_expr_oper1(ex), ivl_expr_oper2(ex)})) return;
    char op = ivl_expr_opcode(ex);
    if (op == '>' || op == 'G') {
        rv = seq.bind(rv);
        lv = seq.bind(lv);
    } else {
        lv = seq.bind(lv);
        rv = seq.bind(rv);
    }
}

// Emit a user function call, evaluating the arguments left to right. Output
// and inout formals are passed by reference to a temporary, which is copied to
// the actual argument when the function returns, in port order.
static std::string emit_ufunc_call(const DesignIR& ir, ivl_expr_t ex, int32_t cur_scope_id, int32_t cur_func_scope) {
    ivl_scope_t def = ivl_expr_def(ex);
    unsigned np = ivl_expr_parms(ex);
    std::vector<ivl_expr_t> ops;
    std::vector<std::string> args(np);
    std::vector<unsigned> outs;
    for (unsigned i = 0; i < np; ++i) {
        ivl_signal_t port = ivl_scope_port(def, i + 1);
        ivl_expr_t arg = ivl_expr_parm(ex, i);
        ivl_signal_port_t dir = ivl_signal_port(port);
        if (dir == IVL_SIP_OUTPUT || dir == IVL_SIP_INOUT) outs.push_back(i);
        if (dir == IVL_SIP_OUTPUT) continue;  // the actual is not read
        ops.push_back(arg);
        if (ivl_signal_data_type(port) == IVL_VT_REAL) {
            args[i] = emit_expr_real(ir, arg, cur_scope_id, cur_func_scope);
        } else {
            std::string av = emit_expr_vec4(ir, arg, cur_scope_id, cur_func_scope);
            args[i] = pad_expr(av, ivl_expr_width(arg), ivl_signal_width(port), ivl_expr_signed(arg) != 0);
        }
    }
    Sequence seq;
    if (needs_ordering(ops)) {
        for (std::string& a : args) {
            if (!a.empty()) a = seq.bind(a);
        }
    }
    std::string copy_out;
    for (unsigned i : outs) {
        ivl_signal_t port = ivl_scope_port(def, i + 1);
        std::string type = (ivl_signal_data_type(port) == IVL_VT_REAL) ? "double" : vec4_type(ivl_signal_width(port));
        std::string init = args[i].empty() ? type + "{}" : args[i];
        args[i] = seq.bind(init);
        copy_out += emit_ufunc_copy_out(ir, ivl_expr_parm(ex, i), port, args[i], cur_scope_id, cur_func_scope);
    }
    std::string call = "fn_S" + std::to_string(ir.scope_id_of(def)) + "(";
    for (unsigned i = 0; i < np; ++i) call += (i ? ", " : "") + args[i];
    call += ")";
    if (outs.empty()) return seq.wrap(call);
    // Nothing is copied out if the function called $finish.
    return "([&]() { " + seq.pre + "auto _ret = " + call + "; if (__builtin_expect(!sched.proc_abort, 1)) { " +
           copy_out + "} return _ret; })()";
}

std::string emit_expr_real(const DesignIR& ir, ivl_expr_t ex, int32_t cur_scope_id, int32_t cur_func_scope) {
    if (!ex) return "0.0";
    ivl_variable_type_t vt = ivl_expr_value(ex);
    if (vt != IVL_VT_REAL) {
        std::string v = emit_expr_vec4(ir, ex, cur_scope_id, cur_func_scope);
        return "ivl_rt::vec4_to_real(" + v + ", " + (ivl_expr_signed(ex) ? "true" : "false") + ")";
    }
    switch (ivl_expr_type(ex)) {
        case IVL_EX_REALNUM: {
            return format_real_lit(ivl_expr_dvalue(ex));
        }
        case IVL_EX_SIGNAL: {
            int32_t sid = ir.sig_id_of(ivl_expr_signal(ex));
            const SignalInfo& s = ir.sigs[sid];
            if (s.is_array) {
                ivl_expr_t idx_ex = ivl_expr_oper1(ex);
                uint64_t cidx = 0;
                if (!s.word_nex_ids.empty()) {
                    if (extract_const_u64(idx_ex, cidx)) {
                        if (cidx < s.word_nex_ids.size() && s.word_nex_ids[cidx] >= 0) {
                            return nex_read_expr(ir, s.word_nex_ids[cidx]);
                        }
                        return "0.0";
                    }
                    std::string idx_e = emit_expr_vec4(ir, idx_ex, cur_scope_id, cur_func_scope);
                    std::ostringstream oss;
                    oss << "([&]() -> double { auto _i = " << idx_e
                        << "; if (_i.has_xz()) return 0.0; switch (ivl_rt::vec4_to_index(_i)) { ";
                    for (size_t k = 0; k < s.word_nex_ids.size(); ++k) {
                        if (s.word_nex_ids[k] >= 0) {
                            oss << "case " << k << ": return " << nex_read_expr(ir, s.word_nex_ids[k]) << "; ";
                        }
                    }
                    oss << "default: return 0.0; } })()";
                    return oss.str();
                }
                std::string idx_e = emit_expr_vec4(ir, idx_ex, cur_scope_id, cur_func_scope);
                std::string arr = s.is_auto
                    ? ("rd_S" + std::to_string(ir.scopes[s.scope_id].auto_root_id) + "->arr_" + std::to_string(sid))
                    : ("arr_" + std::to_string(sid));
                return "([&]() -> double { auto _i = " + idx_e +
                       "; uint64_t _iu = ivl_rt::vec4_to_index(_i); if (_i.has_xz() || _iu >= " + std::to_string(s.array_count) +
                       "ULL) return 0.0; return " + arr + "[_iu]; })()";
            }
            return sig_read_expr(ir, sid, cur_func_scope);
        }
        case IVL_EX_UNARY: {
            char op = ivl_expr_opcode(ex);
            if (op == 'I' || op == 'i' || op == 'D' || op == 'd') {
                ivl_expr_t sub_ex = ivl_expr_oper1(ex);
                bool incr = (op == 'I' || op == 'i');
                bool pre = (op == 'I' || op == 'D');
                ivl_signal_t sig = (ivl_expr_type(sub_ex) == IVL_EX_SIGNAL) ? ivl_expr_signal(sub_ex)
                                 : ivl_expr_signal(ivl_expr_oper1(sub_ex));
                int32_t sid = ir.sig_id_of(sig);
                const SignalInfo& si = ir.sigs[sid];
                std::string rd = sig_read_expr(ir, sid, cur_func_scope);
                std::string wr = si.is_auto
                    ? ("wt_S" + std::to_string(ir.scopes[si.scope_id].auto_root_id) + "->v_" + std::to_string(sid) + " = _nv")
                    : ("set_n" + std::to_string(si.nex_id) + "(_nv)");
                return "([&]() -> double { double _ov = " + rd + "; double _nv = _ov " + (incr ? "+ 1.0" : "- 1.0") + "; " +
                       wr + "; return " + (pre ? "_nv" : "_ov") + "; })()";
            }
            std::string sub = emit_expr_real(ir, ivl_expr_oper1(ex), cur_scope_id, cur_func_scope);
            if (op == '-') return "(-(" + sub + "))";
            if (op == 'm') return "std::fabs(" + sub + ")";
            if (op == 'r') return sub;
            return sub;
        }
        case IVL_EX_BINARY: {
            char op = ivl_expr_opcode(ex);
            std::string l = emit_expr_real(ir, ivl_expr_oper1(ex), cur_scope_id, cur_func_scope);
            std::string r = emit_expr_real(ir, ivl_expr_oper2(ex), cur_scope_id, cur_func_scope);
            Sequence seq;
            order_binary(seq, ex, l, r);
            switch (op) {
                case '+': return seq.wrap("((" + l + ") + (" + r + "))");
                case '-': return seq.wrap("((" + l + ") - (" + r + "))");
                case '*': return seq.wrap("((" + l + ") * (" + r + "))");
                case '/': return seq.wrap("((" + l + ") / (" + r + "))");
                case '%': return seq.wrap("std::fmod(" + l + ", " + r + ")");
                case 'p': return seq.wrap("std::pow(" + l + ", " + r + ")");
                case 'm': return seq.wrap("([&]() -> double { double _l = (" + l + "), _r = (" + r + "); return (_l < _r) ? _l : _r; })()");
                case 'M': return seq.wrap("([&]() -> double { double _l = (" + l + "), _r = (" + r + "); return (_l > _r) ? _l : _r; })()");
                default: return "0.0";
            }
        }
        case IVL_EX_TERNARY: {
            std::string c = emit_expr_vec4(ir, ivl_expr_oper1(ex), cur_scope_id, cur_func_scope);
            std::string t = emit_expr_real(ir, ivl_expr_oper2(ex), cur_scope_id, cur_func_scope);
            std::string f = emit_expr_real(ir, ivl_expr_oper3(ex), cur_scope_id, cur_func_scope);
            return "([&]() -> double { auto _c = (" + c + ").red_or(); "
                   "auto _et = [&]() -> double { return (" + t + "); }; "
                   "auto _ef = [&]() -> double { return (" + f + "); }; "
                   "if (_c.b) { double _t = _et(), _f = _ef(); return (_t == _f) ? _t : 0.0; } "
                   "return _c.a ? _et() : _ef(); })()";
        }
        case IVL_EX_SFUNC: {
            const char* name = ivl_expr_name(ex);
            if (std::strcmp(name, "$realtime") == 0) {
                int units = (cur_scope_id >= 0) ? ivl_scope_time_units(ir.scopes[cur_scope_id].scope) : ir.time_precision;
                return "ivl_rt::scale_time_real(sched.now, " + std::to_string(units) + ", " +
                       std::to_string(ir.time_precision) + ")";
            }
            if (std::strcmp(name, "$itor") == 0 && ivl_expr_parms(ex) == 1) {
                ivl_expr_t a0 = ivl_expr_parm(ex, 0);
                if (ivl_expr_value(a0) == IVL_VT_REAL) {
                    std::string rv = emit_expr_real(ir, a0, cur_scope_id, cur_func_scope);
                    return "([&]() -> double { double _d = (" + rv + "); "
                           "if (!std::isfinite(_d)) return 0.0; "
                           "return double(int32_t(int64_t(std::round(_d)))); })()";
                }
                return "double(int32_t(" + int_arg_expr(ir, a0, cur_scope_id, cur_func_scope) + "))";
            }
            if (std::strcmp(name, "$bitstoreal") == 0 && ivl_expr_parms(ex) == 1) {
                std::string arg = emit_expr_vec4(ir, ivl_expr_parm(ex, 0), cur_scope_id, cur_func_scope);
                return "([&]() -> double { uint64_t _u = (" + arg + ").to_u64(); double _d; std::memcpy(&_d, &_u, 8); return _d; })()";
            }
            return "0.0";
        }
        case IVL_EX_UFUNC:
            return emit_ufunc_call(ir, ex, cur_scope_id, cur_func_scope);
        default:
            return "0.0";
    }
}

std::string emit_expr_cond(const DesignIR& ir, ivl_expr_t ex, int32_t cur_scope_id, int32_t cur_func_scope) {
    if (!ex) return "false";
    if (ivl_expr_value(ex) == IVL_VT_REAL) {
        return "((" + emit_expr_real(ir, ex, cur_scope_id, cur_func_scope) + ") != 0.0)";
    }
    return "((" + emit_expr_vec4(ir, ex, cur_scope_id, cur_func_scope) + ").is_true())";
}

std::string emit_expr_vec4(const DesignIR& ir, ivl_expr_t ex, int32_t cur_scope_id, int32_t cur_func_scope) {
    if (!ex) return "ivl_rt::Vec4<1>::zero()";
    unsigned ew = ivl_expr_width(ex);
    if (ew == 0) ew = 1;

    switch (ivl_expr_type(ex)) {
        case IVL_EX_NUMBER:
            return vec4_lit_from_bits(ivl_expr_bits(ex), ew);

        case IVL_EX_ULONG:
            return vec4_type(ew) + "::from_u64(" + std::to_string(ivl_expr_uvalue(ex)) + "ULL)";

        case IVL_EX_DELAY:
            return vec4_type(ew) + "::from_u64(" + std::to_string(ivl_expr_delay_val(ex)) + "ULL)";

        case IVL_EX_STRING: {
            std::string raw = unescape_ivl_string(ivl_expr_string(ex));
            // Pack string bytes MSB-first into ew bits
            std::string bits(ew, '0');
            size_t slen = raw.size();
            for (size_t bi = 0; bi < slen; ++bi) {
                unsigned char ch = static_cast<unsigned char>(raw[slen - 1 - bi]);
                for (unsigned k = 0; k < 8; ++k) {
                    unsigned bit_idx = unsigned(bi) * 8 + k;
                    if (bit_idx < ew && (ch & (1U << k))) bits[bit_idx] = '1';
                }
            }
            return vec4_lit_from_bits(bits.c_str(), ew);
        }

        case IVL_EX_SIGNAL: {
            int32_t sid = ir.sig_id_of(ivl_expr_signal(ex));
            const SignalInfo& s = ir.sigs[sid];
            if (s.is_array) {
                ivl_expr_t idx_ex = ivl_expr_oper1(ex);
                uint64_t cidx = 0;
                if (!s.word_nex_ids.empty()) {
                    if (extract_const_u64(idx_ex, cidx)) {
                        if (cidx < s.word_nex_ids.size() && s.word_nex_ids[cidx] >= 0) {
                            return nex_read_expr(ir, s.word_nex_ids[cidx]);
                        }
                        return vec4_type(ew) + "::all_x()";
                    }
                    std::string ie = emit_expr_vec4(ir, idx_ex, cur_scope_id, cur_func_scope);
                    std::ostringstream oss;
                    oss << "([&]() -> " << vec4_type(ew) << " { auto _i = " << ie
                        << "; if (_i.has_xz()) return " << vec4_type(ew) << "::all_x(); "
                        << "switch (ivl_rt::vec4_to_index(_i)) { ";
                    for (size_t k = 0; k < s.word_nex_ids.size(); ++k) {
                        if (s.word_nex_ids[k] >= 0) {
                            oss << "case " << k << ": return " << nex_read_expr(ir, s.word_nex_ids[k]) << "; ";
                        }
                    }
                    oss << "default: return " << vec4_type(ew) << "::all_x(); } })()";
                    return oss.str();
                }
                std::string arr = s.is_auto
                    ? ("rd_S" + std::to_string(ir.scopes[s.scope_id].auto_root_id) + "->arr_" + std::to_string(sid))
                    : ("arr_" + std::to_string(sid));
                if (extract_const_u64(idx_ex, cidx)) {
                    if (cidx < s.array_count) return arr + "[" + std::to_string(cidx) + "]";
                    return vec4_type(ew) + "::all_x()";
                }
                std::string ie = emit_expr_vec4(ir, idx_ex, cur_scope_id, cur_func_scope);
                return "([&]() -> " + vec4_type(ew) + " { auto _i = " + ie +
                       "; uint64_t _iu = ivl_rt::vec4_to_index(_i); if (_i.has_xz() || _iu >= " + std::to_string(s.array_count) +
                       "ULL) return " + vec4_type(ew) + "::all_x(); return " + arr + "[_iu]; })()";
            }
            return sig_read_expr(ir, sid, cur_func_scope);
        }

        case IVL_EX_SELECT: {
            ivl_expr_t sub = ivl_expr_oper1(ex);
            ivl_expr_t base = ivl_expr_oper2(ex);
            if (base && ivl_expr_value(sub) == IVL_VT_STRING && ivl_expr_type(sub) == IVL_EX_STRING) {
                std::string raw = unescape_ivl_string(ivl_expr_string(sub));
                std::string lit = escape_c_string_len(raw);
                std::string base_e = emit_expr_vec4(ir, base, cur_scope_id, cur_func_scope);
                bool bsigned = (ivl_expr_signed(base) != 0);
                return "([&]() -> " + vec4_type(ew) + " { static constexpr char _s[] = \"" + lit +
                       "\"; auto _b = " + base_e + "; int64_t _i = ivl_rt::vec4_to_part_off(_b, " +
                       (bsigned ? "true" : "false") + "); if (_b.has_xz() || _i < 0 || uint64_t(_i) >= " +
                       std::to_string(raw.size()) + "ULL) return " + vec4_type(ew) + "::zero(); return " +
                       vec4_type(ew) + "::from_u64(uint8_t(_s[_i])); })()";
            }
            std::string sub_e = emit_expr_vec4(ir, sub, cur_scope_id, cur_func_scope);
            if (!base) {
                return pad_expr(sub_e, ivl_expr_width(sub), ew, ivl_expr_signed(ex) != 0);
            }
            uint64_t cbase = 0;
            if (!ivl_expr_signed(base) && extract_const_u64(base, cbase) && cbase < 65536) {
                return "ivl_rt::slice<" + std::to_string(cbase) + ", " + std::to_string(ew) + ">(" + sub_e + ")";
            }
            std::string base_e = emit_expr_vec4(ir, base, cur_scope_id, cur_func_scope);
            bool bsigned = (ivl_expr_signed(base) != 0);
            Sequence seq;
            if (needs_ordering({sub, base})) {
                sub_e = seq.bind(sub_e);
                base_e = seq.bind(base_e);
            }
            return seq.wrap("([&]() -> " + vec4_type(ew) + " { auto _b = " + base_e +
                            "; return ivl_rt::part_select<" + std::to_string(ew) + ">(" + sub_e +
                            ", ivl_rt::vec4_to_part_off(_b, " + (bsigned ? "true" : "false") +
                            "), _b.has_xz()); })()");
        }

        case IVL_EX_CONCAT: {
            unsigned repeat = ivl_expr_repeat(ex);
            unsigned np = ivl_expr_parms(ex);
            if (repeat == 0) {
                if (np == 0) return vec4_type(ew) + "::zero()";
                std::ostringstream oss;
                oss << "([&]() -> " << vec4_type(ew) << " { ";
                for (unsigned i = 0; i < np; ++i) {
                    ivl_expr_t p = ivl_expr_parm(ex, i);
                    if (ivl_expr_value(p) == IVL_VT_REAL) {
                        oss << "(void)(" << emit_expr_real(ir, p, cur_scope_id, cur_func_scope) << "); ";
                    } else {
                        oss << "(void)(" << emit_expr_vec4(ir, p, cur_scope_id, cur_func_scope) << "); ";
                    }
                }
                oss << "return " << vec4_type(ew) << "::zero(); })()";
                return oss.str();
            }
            // NOTE: IVL_EX_CONCAT parm(0) is MSB, parm(np-1) is LSB!
            std::vector<std::string> zero_rep_evals;
            std::string acc;
            bool first = true;
            std::vector<ivl_expr_t> ops;
            for (unsigned i = 0; i < np; ++i) ops.push_back(ivl_expr_parm(ex, i));
            bool ordered = needs_ordering(ops);
            Sequence seq;
            for (unsigned i = 0; i < np; ++i) {
                ivl_expr_t p = ivl_expr_parm(ex, i);
                if (ivl_expr_type(p) == IVL_EX_CONCAT && ivl_expr_repeat(p) == 0) {
                    std::string ze = emit_expr_vec4(ir, p, cur_scope_id, cur_func_scope);
                    if (ordered) seq.pre += "(void)(" + ze + "); ";
                    else zero_rep_evals.push_back(ze);
                    continue;
                }
                std::string pe = emit_expr_vec4(ir, p, cur_scope_id, cur_func_scope);
                if (ordered) pe = seq.bind(pe);
                if (first) {
                    acc = pe;
                    first = false;
                } else {
                    acc = "ivl_rt::concat(" + acc + ", " + pe + ")";
                }
            }
            if (first) acc = vec4_type(ew) + "::zero()";
            else if (repeat > 1) {
                acc = "ivl_rt::replicate<" + std::to_string(repeat) + ">(" + acc + ")";
            }
            if (!zero_rep_evals.empty()) {
                std::ostringstream oss;
                oss << "([&]() { ";
                for (const auto& ze : zero_rep_evals) oss << "(void)(" << ze << "); ";
                oss << "return " << acc << "; })()";
                return oss.str();
            }
            return seq.wrap(acc);
        }

        case IVL_EX_UNARY: {
            char op = ivl_expr_opcode(ex);
            ivl_expr_t sub = ivl_expr_oper1(ex);
            if (op == 'v' || op == '2') {
                if (ivl_expr_value(sub) == IVL_VT_REAL) {
                    std::string rv = emit_expr_real(ir, sub, cur_scope_id, cur_func_scope);
                    std::string cvt = "ivl_rt::real_to_vec4<" + std::to_string(ew) + ">(" + rv + ")";
                    return (op == '2') ? ("(" + cvt + ").cast_bool()") : cvt;
                }
                std::string sv = emit_expr_vec4(ir, sub, cur_scope_id, cur_func_scope);
                if (op == '2') sv = "(" + sv + ").cast_bool()";
                return pad_expr(sv, ivl_expr_width(sub), ew, ivl_expr_signed(sub) != 0);
            }
            std::string sv = emit_expr_vec4(ir, sub, cur_scope_id, cur_func_scope);
            switch (op) {
                case '~': return "(" + sv + ").bit_not()";
                case '!': return "(" + sv + ").red_nor()";
                case '&': return "(" + sv + ").red_and()";
                case '|': return "(" + sv + ").red_or()";
                case '^': return "(" + sv + ").red_xor()";
                case 'A': return "(" + sv + ").red_nand()";
                case 'N': return "(" + sv + ").red_nor()";
                case 'X': return "(" + sv + ").red_xnor()";
                case '-': return "(" + sv + ").neg()";
                case '+': return sv;
                case 'm': return ivl_expr_signed(sub) ? ("(" + sv + ").abs_s()") : sv;
                case 'I':
                case 'i':
                case 'D':
                case 'd': {
                    // Pre/post increment/decrement on signal
                    bool incr = (op == 'I' || op == 'i');
                    bool pre = (op == 'I' || op == 'D');
                    ivl_signal_t sig = (ivl_expr_type(sub) == IVL_EX_SIGNAL) ? ivl_expr_signal(sub)
                                     : ivl_expr_signal(ivl_expr_oper1(sub));
                    int32_t sid = ir.sig_id_of(sig);
                    const SignalInfo& si = ir.sigs[sid];
                    std::string rd = sig_read_expr(ir, sid, cur_func_scope);
                    std::string op_s = incr ? ".add(" : ".sub(";
                    std::string clamp = si.is_bool ? ".cast_bool()" : "";
                    std::string wr = si.is_auto
                        ? ("wt_S" + std::to_string(ir.scopes[si.scope_id].auto_root_id) + "->v_" + std::to_string(sid) + " = _nv")
                        : ("set_n" + std::to_string(si.nex_id) + "(_nv)");
                    return "([&]() { auto _ov = " + rd + "; auto _nv = (_ov" + op_s +
                           vec4_type(si.width) + "::from_u64(1ULL)))" + clamp + "; " + wr + "; return " +
                           (pre ? "_nv" : "_ov") + "; })()";
                }
                default:
                    return sv;
            }
        }

        case IVL_EX_BINARY: {
            char op = ivl_expr_opcode(ex);
            ivl_expr_t le = ivl_expr_oper1(ex);
            ivl_expr_t re = ivl_expr_oper2(ex);

            // Real comparisons
            if (ivl_expr_value(le) == IVL_VT_REAL || ivl_expr_value(re) == IVL_VT_REAL) {
                std::string lv = emit_expr_real(ir, le, cur_scope_id, cur_func_scope);
                std::string rv = emit_expr_real(ir, re, cur_scope_id, cur_func_scope);
                const char* cmp = "==";
                switch (op) {
                    case 'e': case 'E': cmp = "=="; break;
                    case 'n': case 'N': cmp = "!="; break;
                    case '<': cmp = "<"; break;
                    case '>': cmp = ">"; break;
                    case 'L': cmp = "<="; break;
                    case 'G': cmp = ">="; break;
                    default: break;
                }
                Sequence seq;
                order_binary(seq, ex, lv, rv);
                return seq.wrap("ivl_rt::Vec4<1>::from_u64(uint64_t((" + lv + ") " + cmp + " (" + rv + ")))");
            }

            // Logical && and || with short-circuit
            if (op == 'a' || op == 'o') {
                std::string lv = emit_expr_vec4(ir, le, cur_scope_id, cur_func_scope);
                std::string rv = emit_expr_vec4(ir, re, cur_scope_id, cur_func_scope);
                std::string res;
                if (op == 'a') {
                    res = "([&]() -> ivl_rt::Vec4<1> { auto _l = (" + lv + ").red_or(); "
                          "if (_l.b == 0 && _l.a == 0) return {0ULL, 0ULL}; "
                          "return _l.bit_and((" + rv + ").red_or()); })()";
                } else {
                    res = "([&]() -> ivl_rt::Vec4<1> { auto _l = (" + lv + ").red_or(); "
                          "if (_l.b == 0 && _l.a == 1) return {1ULL, 0ULL}; "
                          "return _l.bit_or((" + rv + ").red_or()); })()";
                }
                return pad_expr(res, 1, ew, false);
            }
            if (op == 'q') { // ->
                std::string lv = emit_expr_vec4(ir, le, cur_scope_id, cur_func_scope);
                std::string rv = emit_expr_vec4(ir, re, cur_scope_id, cur_func_scope);
                return "([&]() -> ivl_rt::Vec4<1> { auto _l = (" + lv + ").red_or(); "
                       "if (_l.b == 0 && _l.a == 0) return {1ULL, 0ULL}; "
                       "return _l.bit_not().bit_or((" + rv + ").red_or()); })()";
            }
            if (op == 'Q') { // <->
                std::string lv = emit_expr_vec4(ir, le, cur_scope_id, cur_func_scope);
                std::string rv = emit_expr_vec4(ir, re, cur_scope_id, cur_func_scope);
                Sequence seq;
                order_binary(seq, ex, lv, rv);
                return seq.wrap("((" + lv + ").red_or().bit_xnor((" + rv + ").red_or()))");
            }

            // Shifts
            if (op == 'l' || op == 'r' || op == 'R') {
                std::string lv = pad_expr(emit_expr_vec4(ir, le, cur_scope_id, cur_func_scope),
                                          ivl_expr_width(le), ew, ivl_expr_signed(le) != 0);
                const char* fn = (op == 'l') ? "shl" : ((op == 'R' && ivl_expr_signed(le)) ? "shr_s" : "shr_u");
                uint64_t csh = 0;
                if (extract_const_u64(re, csh)) {
                    return "(" + lv + ")." + fn + "(" + std::to_string(csh) + "ULL, false)";
                }
                std::string rv = emit_expr_vec4(ir, re, cur_scope_id, cur_func_scope);
                Sequence seq;
                order_binary(seq, ex, lv, rv);
                return seq.wrap("([&]() { auto _sh = " + rv + "; return (" + lv + ")." + fn +
                                "(ivl_rt::vec4_to_index(_sh), _sh.has_xz()); })()");
            }

            // Comparisons
            if (op == 'e' || op == 'n' || op == 'E' || op == 'N' || op == 'w' || op == 'W' ||
                op == '<' || op == '>' || op == 'L' || op == 'G') {
                unsigned cw = std::max(ivl_expr_width(le), ivl_expr_width(re));
                bool is_s = (ivl_expr_signed(le) != 0) && (ivl_expr_signed(re) != 0);
                std::string lv = pad_expr(emit_expr_vec4(ir, le, cur_scope_id, cur_func_scope), ivl_expr_width(le), cw, is_s);
                std::string rv = pad_expr(emit_expr_vec4(ir, re, cur_scope_id, cur_func_scope), ivl_expr_width(re), cw, is_s);
                const char* fn = "eq";
                switch (op) {
                    case 'e': fn = "eq"; break;
                    case 'n': fn = "ne"; break;
                    case 'E': fn = "ceq"; break;
                    case 'N': fn = "cne"; break;
                    case 'w': fn = "weq"; break;
                    case 'W': fn = "wne"; break;
                    case '<': fn = is_s ? "lt_s" : "lt_u"; break;
                    case '>': fn = is_s ? "gt_s" : "gt_u"; break;
                    case 'L': fn = is_s ? "le_s" : "le_u"; break;
                    case 'G': fn = is_s ? "ge_s" : "ge_u"; break;
                }
                Sequence seq;
                order_binary(seq, ex, lv, rv);
                return seq.wrap("(" + lv + ")." + fn + "(" + rv + ")");
            }

            // Power
            if (op == 'p') {
                std::string lv = pad_expr(emit_expr_vec4(ir, le, cur_scope_id, cur_func_scope), ivl_expr_width(le), ew, ivl_expr_signed(le) != 0);
                std::string rv = emit_expr_vec4(ir, re, cur_scope_id, cur_func_scope);
                Sequence seq;
                order_binary(seq, ex, lv, rv);
                if (ivl_expr_signed(re)) {
                    return seq.wrap("([&]() { auto _e = " + rv + "; return (" + lv + ").pow_s(_e.to_i64_signed(), _e.has_xz(), " +
                                    (ivl_expr_signed(le) ? "true" : "false") + "); })()");
                }
                return seq.wrap("([&]() { auto _e = " + rv + "; return (" + lv + ").pow_u(_e.to_u64(), _e.has_xz()); })()");
            }

            // Arithmetic & Bitwise
            bool is_s = (ivl_expr_signed(le) != 0) && (ivl_expr_signed(re) != 0);
            // As in vvp, each operand is extended by its own signedness. This
            // matters for delay scaling, which multiplies a narrow signed
            // operand by an unsigned 64-bit constant.
            std::string lv = pad_expr(emit_expr_vec4(ir, le, cur_scope_id, cur_func_scope), ivl_expr_width(le), ew, ivl_expr_signed(le) != 0);
            std::string rv = pad_expr(emit_expr_vec4(ir, re, cur_scope_id, cur_func_scope), ivl_expr_width(re), ew, ivl_expr_signed(re) != 0);
            if (op == 'm' || op == 'M') {
                const char* cmp = (op == 'm') ? (is_s ? "lt_s" : "lt_u") : (is_s ? "gt_s" : "gt_u");
                return "([&]() { auto _l = " + lv + "; auto _r = " + rv + "; auto _c = _l." + cmp +
                       "(_r); if (_c.b) return " + vec4_type(ew) + "::all_x(); return _c.a ? _l : _r; })()";
            }
            const char* fn = "add";
            switch (op) {
                case '+': fn = "add"; break;
                case '-': fn = "sub"; break;
                case '*': fn = "mul"; break;
                case '/': fn = is_s ? "div_s" : "div_u"; break;
                case '%': fn = is_s ? "mod_s" : "mod_u"; break;
                case '&': fn = "bit_and"; break;
                case '|': fn = "bit_or"; break;
                case '^': fn = "bit_xor"; break;
                case 'A': fn = "bit_nand"; break;
                case 'O': fn = "bit_nor"; break;
                case 'X': fn = "bit_xnor"; break;
                default: break;
            }
            Sequence seq;
            order_binary(seq, ex, lv, rv);
            return seq.wrap("(" + lv + ")." + fn + "(" + rv + ")");
        }

        case IVL_EX_TERNARY: {
            ivl_expr_t ce = ivl_expr_oper1(ex);
            ivl_expr_t te = ivl_expr_oper2(ex);
            ivl_expr_t fe = ivl_expr_oper3(ex);
            std::string c = emit_expr_vec4(ir, ce, cur_scope_id, cur_func_scope);
            bool is_s = (ivl_expr_signed(te) != 0) && (ivl_expr_signed(fe) != 0);
            std::string t = pad_expr(emit_expr_vec4(ir, te, cur_scope_id, cur_func_scope), ivl_expr_width(te), ew, is_s);
            std::string f = pad_expr(emit_expr_vec4(ir, fe, cur_scope_id, cur_func_scope), ivl_expr_width(fe), ew, is_s);
            return "([&]() -> " + vec4_type(ew) + " { auto _c = (" + c + ").red_or(); "
                   "auto _et = [&]() -> " + vec4_type(ew) + " { return (" + t + "); }; "
                   "auto _ef = [&]() -> " + vec4_type(ew) + " { return (" + f + "); }; "
                   "if (_c.b == 0) return _c.a ? _et() : _ef(); "
                   + (needs_ordering({te, fe})
                          ? "auto _t = _et(), _f = _ef(); return ivl_rt::mux_blend(_c, _t, _f); })()"
                          : "return ivl_rt::mux_blend(_c, _et(), _ef()); })()");
        }

        case IVL_EX_UFUNC: {
            ivl_scope_t def = ivl_expr_def(ex);
            return pad_expr(emit_ufunc_call(ir, ex, cur_scope_id, cur_func_scope),
                            ivl_scope_func_width(def), ew, ivl_scope_func_signed(def) != 0);
        }

        case IVL_EX_SFUNC: {
            const char* name = ivl_expr_name(ex);
            int units = (cur_scope_id >= 0) ? ivl_scope_time_units(ir.scopes[cur_scope_id].scope) : ir.time_precision;
            if (std::strcmp(name, "$time") == 0 || std::strcmp(name, "$stime") == 0) {
                return vec4_type(ew) + "::from_u64(ivl_rt::scale_time_u64(sched.now, " +
                       std::to_string(units) + ", " + std::to_string(ir.time_precision) + "))";
            }
            if (std::strcmp(name, "$random") == 0) {
                if (ivl_expr_parms(ex) == 1) {
                    ivl_expr_t a0 = ivl_expr_parm(ex, 0);
                    if (a0 && ivl_expr_type(a0) == IVL_EX_SIGNAL && !ivl_expr_oper1(a0)) {
                        int32_t sid = ir.sig_id_of(ivl_expr_signal(a0));
                        const SignalInfo& si = ir.sigs[sid];
                        std::string rd = sig_read_expr(ir, sid, cur_func_scope);
                        std::string sv = pad_expr("ivl_rt::Vec4<32>::from_u64(uint32_t(_s))", 32, si.width, true);
                        std::string wr = si.is_auto
                            ? ("wt_S" + std::to_string(ir.scopes[si.scope_id].auto_root_id) + "->v_" + std::to_string(sid) + " = " + sv)
                            : ("set_n" + std::to_string(si.nex_id) + "(" + sv + ")");
                        return "([&]() { int32_t _s = int32_t((" + rd + ").to_u64()); int32_t _r = ivl_rt::verilog_random(&_s); " +
                               wr + "; return " + pad_expr("ivl_rt::Vec4<32>::from_u64(uint32_t(_r))", 32, ew, true) + "; })()";
                    }
                    std::string av = emit_expr_vec4(ir, a0, cur_scope_id, cur_func_scope);
                    return "([&]() { int32_t _s = int32_t((" + av + ").to_u64()); int32_t _r = ivl_rt::verilog_random(&_s); return " +
                           pad_expr("ivl_rt::Vec4<32>::from_u64(uint32_t(_r))", 32, ew, true) + "; })()";
                }
                return pad_expr("ivl_rt::Vec4<32>::from_u64(uint32_t(ivl_rt::verilog_random(nullptr)))", 32, ew, true);
            }
            if (std::strcmp(name, "$urandom") == 0) {
                if (ivl_expr_parms(ex) == 1) {
                    ivl_expr_t a0 = ivl_expr_parm(ex, 0);
                    if (a0 && ivl_expr_type(a0) == IVL_EX_SIGNAL && !ivl_expr_oper1(a0)) {
                        int32_t sid = ir.sig_id_of(ivl_expr_signal(a0));
                        const SignalInfo& si = ir.sigs[sid];
                        std::string rd = sig_read_expr(ir, sid, cur_func_scope);
                        std::string sv = pad_expr("ivl_rt::Vec4<32>::from_u64(uint32_t(_s))", 32, si.width, true);
                        std::string wr = si.is_auto
                            ? ("wt_S" + std::to_string(ir.scopes[si.scope_id].auto_root_id) + "->v_" + std::to_string(sid) + " = " + sv)
                            : ("set_n" + std::to_string(si.nex_id) + "(" + sv + ")");
                        return "([&]() { int32_t _s = int32_t((" + rd + ").to_u64()); uint32_t _r = ivl_rt::verilog_urandom(&_s); " +
                               wr + "; return " + pad_expr("ivl_rt::Vec4<32>::from_u64(_r)", 32, ew, false) + "; })()";
                    }
                    std::string av = emit_expr_vec4(ir, a0, cur_scope_id, cur_func_scope);
                    return "([&]() { int32_t _s = int32_t((" + av + ").to_u64()); return " +
                           pad_expr("ivl_rt::Vec4<32>::from_u64(ivl_rt::verilog_urandom(&_s))", 32, ew, false) + "; })()";
                }
                return pad_expr("ivl_rt::Vec4<32>::from_u64(ivl_rt::verilog_urandom(nullptr))", 32, ew, false);
            }
            if (std::strcmp(name, "$urandom_range") == 0) {
                if (ivl_expr_parms(ex) >= 1) {
                    std::string a0 = int_arg_expr(ir, ivl_expr_parm(ex, 0), cur_scope_id, cur_func_scope);
                    std::string a1 = "0U";
                    Sequence seq;
                    if (ivl_expr_parms(ex) >= 2) {
                        a1 = int_arg_expr(ir, ivl_expr_parm(ex, 1), cur_scope_id, cur_func_scope);
                        if (needs_ordering({ivl_expr_parm(ex, 0), ivl_expr_parm(ex, 1)})) {
                            a0 = seq.bind(a0);
                            a1 = seq.bind(a1);
                        }
                    }
                    return seq.wrap(pad_expr("ivl_rt::Vec4<32>::from_u64(ivl_rt::verilog_urandom_range(" + a0 + ", " + a1 + "))", 32, ew, false));
                }
            }
            if (std::strcmp(name, "$dist_uniform") == 0 && ivl_expr_parms(ex) == 3) {
                ivl_expr_t a0 = ivl_expr_parm(ex, 0);
                std::string a1 = int_arg_expr(ir, ivl_expr_parm(ex, 1), cur_scope_id, cur_func_scope);
                std::string a2 = int_arg_expr(ir, ivl_expr_parm(ex, 2), cur_scope_id, cur_func_scope);
                if (a0 && ivl_expr_type(a0) == IVL_EX_SIGNAL && !ivl_expr_oper1(a0)) {
                    int32_t sid = ir.sig_id_of(ivl_expr_signal(a0));
                    const SignalInfo& si = ir.sigs[sid];
                    std::string rd = sig_read_expr(ir, sid, cur_func_scope);
                    std::string sv = pad_expr("ivl_rt::Vec4<32>::from_u64(uint32_t(_s))", 32, si.width, true);
                    std::string wr = si.is_auto
                        ? ("wt_S" + std::to_string(ir.scopes[si.scope_id].auto_root_id) + "->v_" + std::to_string(sid) + " = " + sv)
                        : ("set_n" + std::to_string(si.nex_id) + "(" + sv + ")");
                    std::string seed = "int32_t _s = int32_t((" + rd + ").to_u64()); ";
                    std::string bounds = "int32_t _st = int32_t(" + a1 + "); int32_t _en = int32_t(" + a2 + "); ";
                    bool se = expr_has_side_effect(ivl_expr_parm(ex, 1)) || expr_has_side_effect(ivl_expr_parm(ex, 2));
                    return "([&]() { " + (se ? bounds + seed : seed + bounds) + "int32_t _r = ivl_rt::verilog_dist_uniform(&_s, _st, _en); " +
                           wr + "; return " + pad_expr("ivl_rt::Vec4<32>::from_u64(uint32_t(_r))", 32, ew, true) + "; })()";
                }
                std::string av = emit_expr_vec4(ir, a0, cur_scope_id, cur_func_scope);
                return "([&]() { int32_t _s = int32_t((" + av + ").to_u64()); int32_t _st = int32_t(" + a1 + "); int32_t _en = int32_t(" + a2 + "); int32_t _r = ivl_rt::verilog_dist_uniform(&_s, _st, _en); return " +
                       pad_expr("ivl_rt::Vec4<32>::from_u64(uint32_t(_r))", 32, ew, true) + "; })()";
            }
            if (std::strcmp(name, "$test$plusargs") == 0 && ivl_expr_parms(ex) == 1) {
                ivl_expr_t a0 = ivl_expr_parm(ex, 0);
                std::string s = (ivl_expr_type(a0) == IVL_EX_STRING) ? escape_c_string(unescape_ivl_string(ivl_expr_string(a0)).c_str()) : "";
                return vec4_type(ew) + "::from_u64(dumper.test_plusargs(\"" + s + "\") ? 1ULL : 0ULL)";
            }
            if (std::strcmp(name, "$clog2") == 0 && ivl_expr_parms(ex) == 1) {
                ivl_expr_t a0 = ivl_expr_parm(ex, 0);
                std::string av = emit_expr_vec4(ir, a0, cur_scope_id, cur_func_scope);
                return pad_expr("ivl_rt::vec4_clog2(" + av + ")", 32, ew, true);
            }
            if (std::strcmp(name, "$rtoi") == 0 && ivl_expr_parms(ex) == 1) {
                std::string rv = emit_expr_real(ir, ivl_expr_parm(ex, 0), cur_scope_id, cur_func_scope);
                return "([&]() -> " + vec4_type(ew) + " { double _d = (" + rv + "); "
                       "if (!std::isfinite(_d)) return " + vec4_type(ew) + "::all_x(); "
                       "double _m = std::fabs(_d); uint64_t _u = (_m < 18446744073709551616.0) ? uint64_t(_m) : 0ULL; "
                       "if (_d < 0.0) _u = 0ULL - _u; "
                       "return " + vec4_type(ew) + "::from_u64(_u); })()";
            }
            if (std::strcmp(name, "$realtobits") == 0 && ivl_expr_parms(ex) == 1) {
                std::string rv = emit_expr_real(ir, ivl_expr_parm(ex, 0), cur_scope_id, cur_func_scope);
                return "([&]() { double _d = " + rv + "; uint64_t _u; std::memcpy(&_u, &_d, 8); return " +
                       vec4_type(ew) + "::from_u64(_u); })()";
            }
            return vec4_type(ew) + "::zero()";
        }

        default:
            return vec4_type(ew) + "::all_x()";
    }
}

} // namespace tgt_cpp
