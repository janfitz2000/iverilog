#include "emit.h"

#include <algorithm>
#include <cassert>
#include <cstring>
#include <sstream>

namespace tgt_cpp {

static std::string emit_logic_vec4_expr(const DesignIR& ir, const ConeOpt& opt, const LogicInfo& l);
static std::string emit_lpm_expr(const DesignIR& ir, const ConeOpt& opt, const LpmInfo& lp);

static std::string struct_nex_read(const DesignIR& ir, const ConeOpt& opt, int32_t nex_id) {
    if (nex_id >= 0 && ir.nexuses[nex_id].is_inlined) {
        const CombNode& cn = opt.inlined_nodes[ir.nexuses[nex_id].inlined_comb_id];
        if (cn.kind == CombKind::LOGIC) {
            return "(" + emit_logic_vec4_expr(ir, opt, ir.logics[cn.obj_id]) + ")";
        }
        if (cn.kind == CombKind::LPM) {
            return "(" + emit_lpm_expr(ir, opt, ir.lpms[cn.obj_id]) + ")";
        }
    }
    return nex_read_expr(ir, nex_id);
}

static std::string emit_logic_vec4_expr(const DesignIR& ir, const ConeOpt& opt, const LogicInfo& l) {
    ivl_logic_t lt = ivl_logic_type(l.log);
    const NexInfo& onx = ir.nexuses[l.out_nex];
    unsigned w = onx.width;
    bool out_real = (onx.vtype == IVL_VT_REAL);
    if (out_real) {
        if (!l.in_nex.empty() && l.in_nex[0] >= 0) {
            std::string iv = struct_nex_read(ir, opt, l.in_nex[0]);
            if (ir.nexuses[l.in_nex[0]].vtype == IVL_VT_REAL) return iv;
            return "ivl_rt::vec4_to_real(" + iv + ", false)";
        }
        return "0.0";
    }
    auto in = [&](size_t idx) -> std::string {
        if (idx >= l.in_nex.size() || l.in_nex[idx] < 0) return vec4_type(w) + "::all_z()";
        std::string iv = struct_nex_read(ir, opt, l.in_nex[idx]);
        if (ir.nexuses[l.in_nex[idx]].vtype == IVL_VT_REAL) {
            return "ivl_rt::real_to_vec4<" + std::to_string(w) + ">(" + iv + ")";
        }
        return iv;
    };

    switch (lt) {
        case IVL_LO_BUF:
            return "(" + in(0) + ").buf_z2x()";
        case IVL_LO_BUFZ:
        case IVL_LO_BUFT:
            return in(0);
        case IVL_LO_NOT:
            return "(" + in(0) + ").bit_not()";
        case IVL_LO_AND:
        case IVL_LO_NAND: {
            std::string acc = in(0);
            for (size_t i = 1; i < l.in_nex.size(); ++i) acc = "(" + acc + ").bit_and(" + in(i) + ")";
            return (lt == IVL_LO_NAND) ? ("(" + acc + ").bit_not()") : acc;
        }
        case IVL_LO_OR:
        case IVL_LO_NOR: {
            std::string acc = in(0);
            for (size_t i = 1; i < l.in_nex.size(); ++i) acc = "(" + acc + ").bit_or(" + in(i) + ")";
            return (lt == IVL_LO_NOR) ? ("(" + acc + ").bit_not()") : acc;
        }
        case IVL_LO_XOR:
        case IVL_LO_XNOR: {
            std::string acc = in(0);
            for (size_t i = 1; i < l.in_nex.size(); ++i) acc = "(" + acc + ").bit_xor(" + in(i) + ")";
            return (lt == IVL_LO_XNOR) ? ("(" + acc + ").bit_not()") : acc;
        }
        case IVL_LO_EQUIV:
            return "(" + in(0) + ").bit_xnor(" + in(1) + ")";
        case IVL_LO_IMPL:
            return "(" + in(0) + ").bit_not().bit_or(" + in(1) + ")";
        case IVL_LO_BUFIF0:
        case IVL_LO_BUFIF1:
        case IVL_LO_NOTIF0:
        case IVL_LO_NOTIF1: {
            bool en_inv = (lt == IVL_LO_BUFIF0 || lt == IVL_LO_NOTIF0);
            bool out_inv = (lt == IVL_LO_NOTIF0 || lt == IVL_LO_NOTIF1);
            return "ivl_rt::Vec8<" + std::to_string(w) + ">::from_bufif(" +
                   in(0) + ", " + in(1) + ", " + (en_inv ? "true" : "false") + ", " +
                   (out_inv ? "true" : "false") + ", " + std::to_string(l.str0) + ", " +
                   std::to_string(l.str1) + ").reduce4()";
        }
        default:
            return vec4_type(w) + "::all_x()";
    }
}

static std::string emit_nex_vec8_expr(const DesignIR& ir, const ConeOpt& opt,
                                      int32_t nex_id, uint8_t def_s0, uint8_t def_s1) {
    if (nex_id < 0) return "ivl_rt::Vec8<1>::all_z()";
    const NexInfo& nx = ir.nexuses[nex_id];
    if (nx.store_vec8 && !nx.is_const && !nx.is_dead && !nx.is_inlined && !nx.fg1_internal) {
        return "s8_" + std::to_string(nex_id);
    }
    return "ivl_rt::Vec8<" + std::to_string(nx.width) + ">::from_vec4(" +
           struct_nex_read(ir, opt, nex_id) + ", " + std::to_string(def_s0) + ", " +
           std::to_string(def_s1) + ")";
}

static std::string emit_logic_vec8_expr(const DesignIR& ir, const ConeOpt& opt, const LogicInfo& l) {
    ivl_logic_t lt = ivl_logic_type(l.log);
    unsigned w = ir.nexuses[l.out_nex].width;
    if (lt == IVL_LO_BUFT && !l.in_nex.empty() && l.in_nex[0] >= 0 && ir.nexuses[l.in_nex[0]].store_vec8) {
        return emit_nex_vec8_expr(ir, opt, l.in_nex[0], l.str0, l.str1);
    }
    auto in = [&](size_t idx) -> std::string {
        if (idx >= l.in_nex.size() || l.in_nex[idx] < 0) return vec4_type(w) + "::all_z()";
        std::string iv = struct_nex_read(ir, opt, l.in_nex[idx]);
        if (ir.nexuses[l.in_nex[idx]].vtype == IVL_VT_REAL) {
            return "ivl_rt::real_to_vec4<" + std::to_string(w) + ">(" + iv + ")";
        }
        return iv;
    };
    if (lt == IVL_LO_BUFIF0 || lt == IVL_LO_BUFIF1 || lt == IVL_LO_NOTIF0 || lt == IVL_LO_NOTIF1) {
        bool en_inv = (lt == IVL_LO_BUFIF0 || lt == IVL_LO_NOTIF0);
        bool out_inv = (lt == IVL_LO_NOTIF0 || lt == IVL_LO_NOTIF1);
        return "ivl_rt::Vec8<" + std::to_string(w) + ">::from_bufif(" +
               in(0) + ", " + in(1) + ", " + (en_inv ? "true" : "false") + ", " +
               (out_inv ? "true" : "false") + ", " + std::to_string(l.str0) + ", " +
               std::to_string(l.str1) + ")";
    }
    return "ivl_rt::Vec8<" + std::to_string(w) + ">::from_vec4(" +
           emit_logic_vec4_expr(ir, opt, l) + ", " + std::to_string(l.str0) + ", " +
           std::to_string(l.str1) + ")";
}

static std::string emit_lpm_expr(const DesignIR& ir, const ConeOpt& opt, const LpmInfo& lp) {
    ivl_lpm_type_t lt = ivl_lpm_type(lp.lpm);
    unsigned out_w = ir.nexuses[lp.out_nex].width;
    bool out_real = (ir.nexuses[lp.out_nex].vtype == IVL_VT_REAL);
    auto in = [&](size_t idx) -> std::string {
        return struct_nex_read(ir, opt, lp.in_nex[idx]);
    };
    auto in_w = [&](size_t idx) -> unsigned {
        return ir.nexuses[lp.in_nex[idx]].width;
    };
    auto in_real = [&](size_t idx) -> bool {
        return ir.nexuses[lp.in_nex[idx]].vtype == IVL_VT_REAL;
    };

    if (out_real) {
        auto r_in = [&](size_t idx) -> std::string {
            if (in_real(idx)) return in(idx);
            return "ivl_rt::vec4_to_real(" + in(idx) + ", " + (ivl_lpm_signed(lp.lpm) ? "true" : "false") + ")";
        };
        switch (lt) {
            case IVL_LPM_ADD: return "((" + r_in(0) + ") + (" + r_in(1) + "))";
            case IVL_LPM_SUB: return "((" + r_in(0) + ") - (" + r_in(1) + "))";
            case IVL_LPM_MULT: return "((" + r_in(0) + ") * (" + r_in(1) + "))";
            case IVL_LPM_DIVIDE: return "((" + r_in(0) + ") / (" + r_in(1) + "))";
            case IVL_LPM_MOD: return "std::fmod(" + r_in(0) + ", " + r_in(1) + ")";
            case IVL_LPM_POW: return "std::pow(" + r_in(0) + ", " + r_in(1) + ")";
            case IVL_LPM_ABS: return "std::fabs(" + r_in(0) + ")";
            case IVL_LPM_CAST_REAL: return r_in(0);
            case IVL_LPM_UFUNC: {
                ivl_scope_t def = ivl_lpm_define(lp.lpm);
                int32_t fsid = ir.scope_id_of(def);
                std::ostringstream oss;
                oss << "fn_S" << fsid << "(";
                for (size_t i = 0; i < lp.in_nex.size(); ++i) {
                    if (i) oss << ", ";
                    ivl_signal_t port = ivl_scope_port(def, unsigned(i) + 1);
                    if (ivl_signal_data_type(port) == IVL_VT_REAL) {
                        oss << (in_real(i) ? in(i) : ("ivl_rt::vec4_to_real(" + in(i) + ", false)"));
                    } else {
                        unsigned pw = ivl_signal_width(port);
                        if (in_real(i)) {
                            oss << "ivl_rt::real_to_vec4<" << pw << ">(" << in(i) << ")";
                        } else if (in_w(i) == pw) {
                            oss << in(i);
                        } else {
                            oss << "ivl_rt::pad_u<" << pw << ">(" << in(i) << ")";
                        }
                    }
                }
                oss << ")";
                return oss.str();
            }
            case IVL_LPM_MUX: {
                unsigned sz = ivl_lpm_size(lp.lpm);
                std::string sel = struct_nex_read(ir, opt, lp.sel_nex);
                std::ostringstream oss;
                oss << "([&]() -> double { auto _s = " << sel << "; const double _v[" << sz << "] = {";
                for (unsigned k = 0; k < sz; ++k) { if (k) oss << ", "; oss << r_in(k); }
                oss << "}; if (__builtin_expect(!_s.has_xz(), 1)) { uint64_t _iu = ivl_rt::vec4_to_index(_s); "
                    << "return (_iu < " << sz << "ULL) ? _v[_iu] : 0.0; } "
                    << "if (" << sz << " == 2) return (_v[0] == _v[1]) ? _v[0] : 0.0; return 0.0; })()";
                return oss.str();
            }
            case IVL_LPM_ARRAY: {
                const SignalInfo& arr = ir.sigs[lp.array_sig_id];
                std::string sel = struct_nex_read(ir, opt, lp.sel_nex);
                if (!arr.word_nex_ids.empty()) {
                    std::ostringstream oss;
                    oss << "([&]() -> double { auto _i = " << sel
                        << "; if (_i.has_xz()) return 0.0; switch (ivl_rt::vec4_to_index(_i)) { ";
                    for (size_t k = 0; k < arr.word_nex_ids.size(); ++k) {
                        if (arr.word_nex_ids[k] >= 0) {
                            oss << "case " << k << ": return " << struct_nex_read(ir, opt, arr.word_nex_ids[k]) << "; ";
                        }
                    }
                    oss << "default: return 0.0; } })()";
                    return oss.str();
                }
                return "([&]() -> double { auto _i = " + sel +
                       "; uint64_t _iu = ivl_rt::vec4_to_index(_i); if (_i.has_xz() || _iu >= " + std::to_string(arr.array_count) +
                       "ULL) return 0.0; return arr_" + std::to_string(arr.id) + "[_iu]; })()";
            }
            default: return "0.0";
        }
    }

    switch (lt) {
        case IVL_LPM_ADD: {
            std::string a = (in_w(0) == out_w) ? in(0) : ("ivl_rt::pad_u<" + std::to_string(out_w) + ">(" + in(0) + ")");
            std::string b = (in_w(1) == out_w) ? in(1) : ("ivl_rt::pad_u<" + std::to_string(out_w) + ">(" + in(1) + ")");
            return "(" + a + ").add(" + b + ")";
        }
        case IVL_LPM_SUB: {
            std::string a = (in_w(0) == out_w) ? in(0) : ("ivl_rt::pad_u<" + std::to_string(out_w) + ">(" + in(0) + ")");
            std::string b = (in_w(1) == out_w) ? in(1) : ("ivl_rt::pad_u<" + std::to_string(out_w) + ">(" + in(1) + ")");
            return "(" + a + ").sub(" + b + ")";
        }
        case IVL_LPM_MULT: {
            // ivl_target.h:1342: inputs are always unsigned; zero-extend to out_w
            std::string a = (in_w(0) == out_w) ? in(0) : ("ivl_rt::pad_u<" + std::to_string(out_w) + ">(" + in(0) + ")");
            std::string b = (in_w(1) == out_w) ? in(1) : ("ivl_rt::pad_u<" + std::to_string(out_w) + ">(" + in(1) + ")");
            return "(" + a + ").mul(" + b + ")";
        }
        case IVL_LPM_DIVIDE: {
            unsigned cw = std::max({out_w, in_w(0), in_w(1)});
            bool sgn = (ivl_lpm_signed(lp.lpm) != 0);
            std::string pfn = sgn ? "ivl_rt::pad_s<" : "ivl_rt::pad_u<";
            std::string a = (in_w(0) == cw) ? in(0) : (pfn + std::to_string(cw) + ">(" + in(0) + ")");
            std::string b = (in_w(1) == cw) ? in(1) : (pfn + std::to_string(cw) + ">(" + in(1) + ")");
            std::string res = "(" + a + ")." + (sgn ? "div_s(" : "div_u(") + b + ")";
            return (cw == out_w) ? res : ("ivl_rt::pad_u<" + std::to_string(out_w) + ">(" + res + ")");
        }
        case IVL_LPM_MOD: {
            unsigned cw = std::max({out_w, in_w(0), in_w(1)});
            bool sgn = (ivl_lpm_signed(lp.lpm) != 0);
            std::string pfn = sgn ? "ivl_rt::pad_s<" : "ivl_rt::pad_u<";
            std::string a = (in_w(0) == cw) ? in(0) : (pfn + std::to_string(cw) + ">(" + in(0) + ")");
            std::string b = (in_w(1) == cw) ? in(1) : (pfn + std::to_string(cw) + ">(" + in(1) + ")");
            std::string res = "(" + a + ")." + (sgn ? "mod_s(" : "mod_u(") + b + ")";
            return (cw == out_w) ? res : ("ivl_rt::pad_u<" + std::to_string(out_w) + ">(" + res + ")");
        }
        case IVL_LPM_POW: {
            std::string a = (in_w(0) == out_w) ? in(0) : ("ivl_rt::pad_u<" + std::to_string(out_w) + ">(" + in(0) + ")");
            if (ivl_lpm_signed(lp.lpm)) {
                return "([&]() { auto _e = " + in(1) + "; return (" + a + ").pow_s(_e.to_i64_signed(), _e.has_xz(), true); })()";
            }
            return "([&]() { auto _e = " + in(1) + "; return (" + a + ").pow_u(_e.to_u64(), _e.has_xz()); })()";
        }
        case IVL_LPM_ABS: {
            std::string a = (in_w(0) == out_w) ? in(0) : ("ivl_rt::pad_s<" + std::to_string(out_w) + ">(" + in(0) + ")");
            return "(" + a + ").abs_s()";
        }
        case IVL_LPM_CAST_INT:
            if (!in_real(0)) return "ivl_rt::pad_u<" + std::to_string(out_w) + ">(" + in(0) + ")";
            return "ivl_rt::real_to_vec4<" + std::to_string(out_w) + ">(" + in(0) + ")";
        case IVL_LPM_CAST_INT2:
            if (in_real(0)) return "ivl_rt::real_to_vec4<" + std::to_string(out_w) + ">(" + in(0) + ").cast_bool()";
            return "ivl_rt::pad_u<" + std::to_string(out_w) + ">((" + in(0) + ").cast_bool())";
        case IVL_LPM_SIGN_EXT:
            return "ivl_rt::pad_s<" + std::to_string(out_w) + ">(" + in(0) + ")";
        case IVL_LPM_RE_AND:  return "(" + in(0) + ").red_and()";
        case IVL_LPM_RE_OR:   return "(" + in(0) + ").red_or()";
        case IVL_LPM_RE_XOR:  return "(" + in(0) + ").red_xor()";
        case IVL_LPM_RE_NAND: return "(" + in(0) + ").red_nand()";
        case IVL_LPM_RE_NOR:  return "(" + in(0) + ").red_nor()";
        case IVL_LPM_RE_XNOR: return "(" + in(0) + ").red_xnor()";
        case IVL_LPM_CMP_EQ:
        case IVL_LPM_CMP_NE:
        case IVL_LPM_CMP_EEQ:
        case IVL_LPM_CMP_NEE:
        case IVL_LPM_CMP_EQX:
        case IVL_LPM_CMP_EQZ:
        case IVL_LPM_CMP_WEQ:
        case IVL_LPM_CMP_WNE:
        case IVL_LPM_CMP_GT:
        case IVL_LPM_CMP_GE: {
            if (in_real(0) || in_real(1)) {
                std::string a = in_real(0) ? in(0) : ("ivl_rt::vec4_to_real(" + in(0) + ", false)");
                std::string b = in_real(1) ? in(1) : ("ivl_rt::vec4_to_real(" + in(1) + ", false)");
                const char* op = "==";
                if (lt == IVL_LPM_CMP_NE) op = "!=";
                else if (lt == IVL_LPM_CMP_GT) op = ">";
                else if (lt == IVL_LPM_CMP_GE) op = ">=";
                return "ivl_rt::Vec4<1>::from_u64(uint64_t((" + a + ") " + op + " (" + b + ")))";
            }
            bool sgn = (ivl_lpm_signed(lp.lpm) != 0);
            unsigned cw = std::max(in_w(0), in_w(1));
            std::string pfn = sgn ? "ivl_rt::pad_s<" : "ivl_rt::pad_u<";
            std::string a = (in_w(0) == cw) ? in(0) : (pfn + std::to_string(cw) + ">(" + in(0) + ")");
            std::string b = (in_w(1) == cw) ? in(1) : (pfn + std::to_string(cw) + ">(" + in(1) + ")");
            const char* fn = "eq";
            switch (lt) {
                case IVL_LPM_CMP_EQ:  fn = "eq"; break;
                case IVL_LPM_CMP_NE:  fn = "ne"; break;
                case IVL_LPM_CMP_EEQ: fn = "ceq"; break;
                case IVL_LPM_CMP_NEE: fn = "cne"; break;
                case IVL_LPM_CMP_EQX: fn = "casex_match"; break;
                case IVL_LPM_CMP_EQZ: fn = "casez_match"; break;
                case IVL_LPM_CMP_WEQ: fn = "weq"; break;
                case IVL_LPM_CMP_WNE: fn = "wne"; break;
                case IVL_LPM_CMP_GT:  fn = sgn ? "gt_s" : "gt_u"; break;
                case IVL_LPM_CMP_GE:  fn = sgn ? "ge_s" : "ge_u"; break;
                default: break;
            }
            if (lt == IVL_LPM_CMP_EQX || lt == IVL_LPM_CMP_EQZ) {
                return "ivl_rt::Vec4<1>::from_u64(uint64_t((" + a + ")." + fn + "(" + b + ")))";
            }
            return "(" + a + ")." + fn + "(" + b + ")";
        }
        case IVL_LPM_SHIFTL:
        case IVL_LPM_SHIFTR: {
            bool sgn = (ivl_lpm_signed(lp.lpm) != 0);
            const char* fn = (lt == IVL_LPM_SHIFTL) ? "shl" : (sgn ? "shr_s" : "shr_u");
            std::string a = (in_w(0) == out_w) ? in(0) : (std::string(sgn ? "ivl_rt::pad_s<" : "ivl_rt::pad_u<") + std::to_string(out_w) + ">(" + in(0) + ")");
            return "([&]() { auto _sh = " + in(1) + "; uint64_t _sv = ivl_rt::vec4_to_index(_sh); "
                   "return (" + a + ")." + fn + "(_sv, _sh.has_xz()); })()";
        }
        case IVL_LPM_CONCAT:
        case IVL_LPM_CONCATZ: {
            // CRITICAL: IVL_LPM_CONCAT data(0) is LSB, data(N-1) is MSB!
            std::string acc = in(0);
            for (size_t i = 1; i < lp.in_nex.size(); ++i) {
                acc = "ivl_rt::concat(" + in(i) + ", " + acc + ")";
            }
            return acc;
        }
        case IVL_LPM_REPEAT:
            return "ivl_rt::replicate<" + std::to_string(ivl_lpm_size(lp.lpm)) + ">(" + in(0) + ")";
        case IVL_LPM_PART_VP: {
            unsigned base = lp.has_custom_base ? lp.part_base : ivl_lpm_base(lp.lpm);
            unsigned pw = ivl_lpm_width(lp.lpm);
            if (lp.in_nex.size() == 1) {
                return "ivl_rt::slice<" + std::to_string(base) + ", " + std::to_string(pw) + ">(" + in(0) + ")";
            }
            bool bsgn = (ivl_lpm_signed(lp.lpm) != 0);
            return "([&]() { auto _b = " + in(1) + "; return ivl_rt::part_select<" + std::to_string(pw) + ">(" +
                   in(0) + ", ivl_rt::vec4_to_part_off(_b, " + (bsgn ? "true" : "false") + ")" +
                   (base ? (" + " + std::to_string(base)) : "") + ", _b.has_xz()); })()";
        }
        case IVL_LPM_PART_PV: {
            unsigned base = ivl_lpm_base(lp.lpm);
            unsigned pw = ivl_lpm_width(lp.lpm);
            return "([&]() { auto _r = " + vec4_type(out_w) + "::all_z(); ivl_rt::set_slice<" +
                   std::to_string(base) + ", " + std::to_string(pw) + ">(_r, " + in(0) + "); return _r; })()";
        }
        case IVL_LPM_SUBSTITUTE: {
            unsigned base = ivl_lpm_base(lp.lpm);
            unsigned sw = in_w(1);
            return "([&]() { auto _r = " + in(0) + "; ivl_rt::set_slice<" +
                   std::to_string(base) + ", " + std::to_string(sw) + ">(_r, " + in(1) + "); return _r; })()";
        }
        case IVL_LPM_MUX: {
            unsigned sz = ivl_lpm_size(lp.lpm);
            std::string sel = struct_nex_read(ir, opt, lp.sel_nex);
            auto padded_in = [&](unsigned k) -> std::string {
                return (in_w(k) == out_w) ? in(k) : ("ivl_rt::pad_u<" + std::to_string(out_w) + ">(" + in(k) + ")");
            };
            if (sz == 2 && ir.nexuses[lp.sel_nex].width == 1) {
                return "ivl_rt::mux_blend(" + sel + ", " + padded_in(1) + ", " + padded_in(0) + ")";
            }
            std::ostringstream oss;
            oss << "([&]() -> " << vec4_type(out_w) << " { auto _s = " << sel << "; ";
            oss << "const " << vec4_type(out_w) << " _v[" << sz << "] = {";
            for (unsigned k = 0; k < sz; ++k) {
                if (k) oss << ", ";
                oss << padded_in(k);
            }
            oss << "}; ";
            oss << "if (__builtin_expect(!_s.has_xz(), 1)) { uint64_t _iu = ivl_rt::vec4_to_index(_s); "
                << "return (_iu < " << sz << "ULL) ? _v[_iu] : " << vec4_type(out_w) << "::all_x(); } ";
            oss << "uint64_t _sa = ivl_rt::vec_word_a(_s, 0), _sb = ivl_rt::vec_word_b(_s, 0); ";
            oss << "if constexpr (decltype(_s)::NW > 1) { for (unsigned _w = 1; _w < decltype(_s)::NW; ++_w) "
                << "if (ivl_rt::vec_word_a(_s, _w) || ivl_rt::vec_word_b(_s, _w)) return " << vec4_type(out_w) << "::all_x(); } ";
            oss << "uint64_t _smask = (decltype(_s)::WIDTH >= 64) ? ~0ULL : ((1ULL << decltype(_s)::WIDTH) - 1ULL); ";
            oss << "uint64_t _care = (~_sb) & _smask; uint64_t _want = _sa & _care; ";
            oss << "if ((_want | ((~_care) & _smask)) >= " << sz << "ULL) return " << vec4_type(out_w) << "::all_x(); ";
            oss << "bool _first = true; " << vec4_type(out_w) << " _acc = " << vec4_type(out_w) << "::all_x(); ";
            oss << "for (unsigned _k = 0; _k < " << sz << "; ++_k) { if ((_k & _care) == _want) { "
                << "_acc = _first ? _v[_k] : ivl_rt::blend_pair(_acc, _v[_k]); _first = false; } } ";
            oss << "return _acc; })()";
            return oss.str();
        }
        case IVL_LPM_ARRAY: {
            const SignalInfo& arr = ir.sigs[lp.array_sig_id];
            std::string sel = struct_nex_read(ir, opt, lp.sel_nex);
            if (!arr.word_nex_ids.empty()) {
                std::ostringstream oss;
                oss << "([&]() -> " << vec4_type(out_w) << " { auto _i = " << sel
                    << "; if (_i.has_xz()) return " << vec4_type(out_w) << "::all_x(); "
                    << "switch (ivl_rt::vec4_to_index(_i)) { ";
                for (size_t k = 0; k < arr.word_nex_ids.size(); ++k) {
                    if (arr.word_nex_ids[k] >= 0) {
                        oss << "case " << k << ": return " << struct_nex_read(ir, opt, arr.word_nex_ids[k]) << "; ";
                    }
                }
                oss << "default: return " << vec4_type(out_w) << "::all_x(); } })()";
                return oss.str();
            }
            return "([&]() -> " + vec4_type(out_w) + " { auto _i = " + sel +
                   "; uint64_t _iu = ivl_rt::vec4_to_index(_i); if (_i.has_xz() || _iu >= " + std::to_string(arr.array_count) +
                   "ULL) return " + vec4_type(out_w) + "::all_x(); return arr_" +
                   std::to_string(arr.id) + "[_iu]; })()";
        }
        case IVL_LPM_UFUNC: {
            ivl_scope_t def = ivl_lpm_define(lp.lpm);
            int32_t fsid = ir.scope_id_of(def);
            std::ostringstream oss;
            oss << "fn_S" << fsid << "(";
            for (size_t i = 0; i < lp.in_nex.size(); ++i) {
                if (i) oss << ", ";
                ivl_signal_t port = ivl_scope_port(def, unsigned(i) + 1);
                if (ivl_signal_data_type(port) == IVL_VT_REAL) {
                    oss << (in_real(i) ? in(i) : ("ivl_rt::vec4_to_real(" + in(i) + ", false)"));
                } else {
                    unsigned pw = ivl_signal_width(port);
                    if (in_real(i)) {
                        oss << "ivl_rt::real_to_vec4<" << pw << ">(" << in(i) << ")";
                    } else if (in_w(i) == pw) {
                        oss << in(i);
                    } else {
                        oss << "ivl_rt::pad_u<" << pw << ">(" << in(i) << ")";
                    }
                }
            }
            oss << ")";
            unsigned fw = ivl_scope_func_width(def);
            if (fw != out_w) {
                return std::string(ivl_scope_func_signed(def) ? "ivl_rt::pad_s<" : "ivl_rt::pad_u<") +
                       std::to_string(out_w) + ">(" + oss.str() + ")";
            }
            return oss.str();
        }
        case IVL_LPM_SFUNC: {
            // Only $clog2 gets past validation.
            std::string r = "ivl_rt::vec4_clog2(" + in(0) + ")";
            if (out_w == 32) return r;
            return "ivl_rt::pad_s<" + std::to_string(out_w) + ">(" + r + ")";
        }
        default:
            return vec4_type(out_w) + "::all_x()";
    }
}

static std::string emit_lpm_vec8_expr(const DesignIR& ir, const ConeOpt& opt, const LpmInfo& lp) {
    ivl_lpm_type_t lt = ivl_lpm_type(lp.lpm);
    unsigned out_w = ir.nexuses[lp.out_nex].width;
    if (lt == IVL_LPM_PART_PV) {
        unsigned base = ivl_lpm_base(lp.lpm);
        unsigned pw = ivl_lpm_width(lp.lpm);
        if (!lp.in_nex.empty() && lp.in_nex[0] >= 0 && ir.nexuses[lp.in_nex[0]].store_vec8 &&
            lp.str0 == IVL_DR_STRONG && lp.str1 == IVL_DR_STRONG) {
            return "ivl_rt::vec8_part_pv<" + std::to_string(base) + ", " + std::to_string(pw) + ", " +
                   std::to_string(out_w) + ">(s8_" + std::to_string(lp.in_nex[0]) + ")";
        }
        return "ivl_rt::vec8_part_pv<" + std::to_string(base) + ", " + std::to_string(pw) + ", " +
               std::to_string(out_w) + ">(ivl_rt::Vec8<" + std::to_string(pw) + ">::from_vec4(" +
               struct_nex_read(ir, opt, lp.in_nex[0]) + ", " + std::to_string(lp.str0) + ", " +
               std::to_string(lp.str1) + "))";
    }
    if (lt == IVL_LPM_CONCATZ) {
        if (!lp.in_nex.empty()) {
            std::string acc = emit_nex_vec8_expr(ir, opt, lp.in_nex[0], lp.str0, lp.str1);
            for (size_t i = 1; i < lp.in_nex.size(); ++i) {
                acc = "ivl_rt::vec8_concat(" + emit_nex_vec8_expr(ir, opt, lp.in_nex[i], lp.str0, lp.str1) + ", " + acc + ")";
            }
            return acc;
        }
    }
    return "ivl_rt::Vec8<" + std::to_string(out_w) + ">::from_vec4(" +
           emit_lpm_expr(ir, opt, lp) + ", " + std::to_string(lp.str0) + ", " +
           std::to_string(lp.str1) + ")";
}

static std::string emit_delay_expr_u64(const DesignIR& ir, ivl_expr_t e, uint64_t scale) {
    if (!e) return "0ULL";
    uint64_t cv = 0;
    if (ivl_expr_type(e) == IVL_EX_DELAY) {
        return std::to_string(ivl_expr_delay_val(e)) + "ULL";
    }
    if (extract_const_u64(e, cv)) {
        return std::to_string(cv * scale) + "ULL";
    }
    if (ivl_expr_value(e) == IVL_VT_REAL) {
        return "([&]() -> uint64_t { double _dr = (" + emit_expr_real(ir, e, -1) + ") * " +
               std::to_string(scale) + ".0; if (!std::isfinite(_dr)) return 0ULL; "
               "double _r = std::round(_dr); return (_r >= 0.0) ? uint64_t(_r) : uint64_t(int64_t(_r)); })()";
    }
    // A negative signed delay is sign-extended to 64 bits (IEEE 1364 9.7.1).
    const char* val = ivl_expr_signed(e) ? "uint64_t(_de.to_i64_signed())" : "_de.to_u64()";
    return "([&]() -> uint64_t { auto _de = " + emit_expr_vec4(ir, e, -1) +
           "; return _de.has_xz() ? 0ULL : (" + val + " * " + std::to_string(scale) + "ULL); })()";
}

// Binary digits (MSB first) of a constant parameter as a Vec4 literal
static std::string param_vec4_lit(ivl_expr_t ex, unsigned& width) {
    std::string lsb_first;
    if (ivl_expr_type(ex) == IVL_EX_STRING) {
        std::string str = unescape_ivl_string(ivl_expr_string(ex));
        width = ivl_expr_width(ex);
        for (size_t i = str.size(); i > 0; --i) {
            for (unsigned b = 0; b < 8; ++b) lsb_first += ((static_cast<unsigned char>(str[i - 1]) >> b) & 1) ? '1' : '0';
        }
        lsb_first.resize(width, '0');
    } else {
        width = ivl_expr_width(ex);
        lsb_first.assign(ivl_expr_bits(ex), width);
    }
    return vec4_lit_from_bits(lsb_first.c_str(), width);
}

static uint8_t dump_scope_kind(ivl_scope_t sc) {
    switch (ivl_scope_type(sc)) {
        case IVL_SCT_TASK: return 1;
        case IVL_SCT_FUNCTION: return 2;
        case IVL_SCT_BEGIN: return 3;
        case IVL_SCT_FORK: return 4;
        case IVL_SCT_GENERATE: return 5;
        case IVL_SCT_PACKAGE: return 6;
        default: return 0;
    }
}

static void dump_range(ivl_signal_t sig, unsigned width, bool& has_range, int& msb, int& lsb) {
    unsigned dims = ivl_signal_packed_dimensions(sig);
    has_range = dims > 0 || width > 1;
    msb = dims == 1 ? ivl_signal_packed_msb(sig, 0) : int(width) - 1;
    lsb = dims == 1 ? ivl_signal_packed_lsb(sig, 0) : 0;
}

static std::string sim_read(const DesignIR& ir, int32_t nex_id) {
    std::string e = nex_read_expr(ir, nex_id);
    if (nex_id >= 0 && e == "n" + std::to_string(nex_id)) return "s->" + e;
    return e;
}

// Waveform metadata: one DumpItem per dumpable signal, named event and parameter.
static void emit_wave_meta(CodeBuf& out, const DesignIR& ir) {
    const char* head = "static void dump_%s_%zu(void* _s, ivl_rt::WaveDumper& _d, uint32_t _id) {";
    size_t n = 0;
    out.line("static void dump_event(void*, ivl_rt::WaveDumper& _d, uint32_t _id) { _d.emit_event(_id); }");
    for (size_t i = 0; i < ir.dump_sigs.size(); ++i, ++n) {
        const SignalInfo& s = ir.sigs[ir.dump_sigs[i]];
        out.line(head, "v", n);
        out.line("  [[maybe_unused]] Sim* s = static_cast<Sim*>(_s); _d.%s(_id, %s); }",
                 s.is_real ? "emit_real" : "emit_vec4", sim_read(ir, s.nex_id).c_str());
    }
    n += ir.dump_events.size();
    for (size_t i = 0; i < ir.dump_params.size(); ++i, ++n) {
        ivl_expr_t ex = ivl_parameter_expr(ir.dump_params[i].second);
        out.line(head, "v", n);
        if (ivl_expr_type(ex) == IVL_EX_REALNUM) {
            out.line("  _d.emit_real(_id, %s); }", format_real_lit(ivl_expr_dvalue(ex)).c_str());
        } else {
            unsigned w = 0;
            std::string lit = param_vec4_lit(ex, w);
            out.line("  _d.emit_vec4(_id, %s); }", lit.c_str());
        }
    }

    for (int32_t sid : ir.dump_arrays) {
        const SignalInfo& s = ir.sigs[sid];
        const char* emit = s.is_real ? "emit_real" : "emit_vec4";
        out.line(head, "a", size_t(sid));
        out.line("  [[maybe_unused]] Sim* s = static_cast<Sim*>(_s); uint32_t _w = _d.items[_id].word;");
        if (s.word_nex_ids.empty()) {
            out.line("  _d.%s(_id, s->arr_%d[_w]); }", emit, sid);
        } else {
            out.line("  switch (_w) {");
            for (size_t w = 0; w < s.word_nex_ids.size(); ++w) {
                out.line("    case %zu: _d.%s(_id, %s); break;", w, emit, sim_read(ir, s.word_nex_ids[w]).c_str());
            }
            out.line("  } }");
            std::string nexs;
            for (int32_t wn : s.word_nex_ids) nexs += std::to_string(wn) + ",";
            out.line("static constexpr int32_t dump_nex_%d[] = {%s};", sid, nexs.c_str());
        }
    }

    out.line("static void postponed_dump_cb(void* _s, uint64_t _t) { static_cast<Sim*>(_s)->dumper.flush_rosync(_s, _t); }");
    out.line("void init_wave_meta() {");
    out.indent++;
    out.line("dumper.time_precision = %d;", ir.time_precision);
    out.line("dumper.scopes.reserve(%zu);", ir.scopes.size());
    for (const auto& sc : ir.scopes) {
        std::string def = "nullptr";
        if (ivl_scope_type(sc.scope) == IVL_SCT_MODULE &&
            std::strcmp(ivl_scope_tname(sc.scope), ivl_scope_basename(sc.scope)) != 0) {
            def = "\"" + escape_c_string(ivl_scope_tname(sc.scope)) + "\"";
        }
        out.line("dumper.scopes.push_back({\"%s\", %d, %u, %s});",
                 escape_c_string(ivl_scope_basename(sc.scope)).c_str(), sc.parent_id,
                 dump_scope_kind(sc.scope), def.c_str());
    }
    out.line("dumper.items.reserve(%zu);", ir.dump_sigs.size() + ir.dump_events.size() + ir.dump_params.size());
    n = 0;
    for (size_t i = 0; i < ir.dump_sigs.size(); ++i, ++n) {
        const SignalInfo& s = ir.sigs[ir.dump_sigs[i]];
        bool is_int = s.is_reg && (ivl_signal_integer(s.sig) ||
                                   (s.is_bool && s.is_signed && s.width == 32));
        unsigned kind = s.is_real ? 3 : (is_int ? 2 : (s.is_reg ? 1 : 0));
        unsigned group = (s.is_real || is_int) ? 4 : (s.is_reg ? 3 : 1);
        bool has_range; int msb, lsb;
        dump_range(s.sig, s.width, has_range, msb, lsb);
        if (s.is_real) has_range = false;
        out.line("dumper.items.push_back({\"%s\", %d, %u, %u, %u, %s, %d, %d, %d, dump_v_%zu});",
                 escape_c_string(ivl_signal_basename(s.sig)).c_str(), s.scope_id, group, kind, s.width,
                 has_range ? "true" : "false", msb, lsb, s.nex_id, n);
    }
    for (size_t i = 0; i < ir.dump_events.size(); ++i, ++n) {
        const EventInfo& ev = ir.events[ir.dump_events[i]];
        out.line("dumper.items.push_back({\"%s\", %d, 0, 4, 1, false, 0, 0, -1, dump_event});",
                 escape_c_string(ivl_event_basename(ev.ev)).c_str(), ir.scope_id_of(ivl_event_scope(ev.ev)));
    }
    for (size_t i = 0; i < ir.dump_params.size(); ++i, ++n) {
        ivl_parameter_t par = ir.dump_params[i].second;
        ivl_expr_t ex = ivl_parameter_expr(par);
        bool is_real = ivl_expr_type(ex) == IVL_EX_REALNUM;
        unsigned w = is_real ? 1 : ivl_expr_width(ex);
        out.line("dumper.items.push_back({\"%s\", %d, 2, %u, %u, false, 0, 0, -1, dump_v_%zu});",
                 escape_c_string(ivl_parameter_basename(par)).c_str(), ir.dump_params[i].first,
                 is_real ? 3U : 5U, w, n);
    }
    for (int32_t sid : ir.dump_arrays) {
        const SignalInfo& s = ir.sigs[sid];
        bool has_range; int msb, lsb;
        dump_range(s.sig, s.width, has_range, msb, lsb);
        if (s.is_real) has_range = false;
        std::string nexs = s.word_nex_ids.empty() ? "nullptr" : "dump_nex_" + std::to_string(sid);
        out.line("dumper.arrays.push_back({\"%s\", %d, %d, %u, %u, %s, %d, %d, %s, %s, %s, dump_a_%d});",
                 escape_c_string(ivl_signal_basename(s.sig)).c_str(), s.scope_id,
                 ivl_signal_array_base(s.sig), s.array_count, s.width, has_range ? "true" : "false",
                 msb, lsb, s.is_real ? "true" : "false", s.is_reg ? "true" : "false", nexs.c_str(), sid);
    }
    out.line("dumper.var_flags.assign(dumper.items.size(), 0);");
    if (!ir.dump_param_args.empty()) {
        out.line("if (dumper.format != ivl_rt::DumpFormat::NONE) {");
        for (const auto& pa : ir.dump_param_args) {
            out.line("  std::printf(\"SORRY: %%s:%%u: $dumpvars cannot currently dump a parameter.\\n\", \"%s\", %uU);",
                     escape_c_string(pa.first.c_str()).c_str(), pa.second);
        }
        out.line("}");
    }
    out.line("sched.postponed_hook = postponed_dump_cb;");
    out.indent--;
    out.line("}");
}

void emit_sim_state_and_struct(CodeBuf& out, const DesignIR& ir, const ConeOpt& opt) {
    // 1. Core runtime members
    out.line("ivl_rt::Scheduler sched;");
    out.line("ivl_rt::WaveDumper dumper;");
    if (!opt.fg1_gates.empty()) {
        out.line("ivl_rt::FastGate1Engine fg1;");
    }
    size_t ncomb = opt.comb_nodes.size();
    size_t nwords = std::max<size_t>(1, (ncomb + 63) / 64);
    out.line("uint64_t comb_dirty[%zu] = {};", nwords);
    size_t ndel = opt.delayed_nodes.size();
    size_t ndwords = std::max<size_t>(1, (ndel + 63) / 64);
    out.line("uint64_t del_dirty[%zu] = {};", ndwords);
    out.line("bool comb_sweep_queued = false;");
    out.raw("\n");

    // 2. Automatic root scope frame structs & inline 64-deep frame stacks
    for (const auto& sc : ir.scopes) {
        if (!sc.is_auto || sc.auto_root_id != sc.id) continue;
        out.line("struct Frame_S%d {", sc.id);
        out.indent++;
        out.line("Frame_S%d* prev_wt = nullptr;", sc.id);
        out.line("Frame_S%d* prev_rd = nullptr;", sc.id);
        out.line("bool on_heap = false;");
        for (int32_t sid : sc.auto_sigs) {
            const SignalInfo& s = ir.sigs[sid];
            if (s.is_real) out.line("double v_%d = 0.0;", sid);
            else if (s.is_bool) out.line("%s v_%d = %s::zero();", vec4_type(s.width).c_str(), sid, vec4_type(s.width).c_str());
            else out.line("%s v_%d = %s::all_x();", vec4_type(s.width).c_str(), sid, vec4_type(s.width).c_str());
        }
        for (int32_t sid : sc.auto_arrays) {
            const SignalInfo& s = ir.sigs[sid];
            if (s.is_real) out.line("double arr_%d[%u] = {};", sid, s.array_count);
            else out.line("%s arr_%d[%u];", vec4_type(s.width).c_str(), sid, s.array_count);
        }
        out.indent--;
        out.line("};");
        out.line("Frame_S%d frame_pool_S%d[64];", sc.id, sc.id);
        out.line("int frame_sp_S%d = 0;", sc.id);
        out.line("Frame_S%d* rd_S%d = nullptr;", sc.id, sc.id);
        out.line("Frame_S%d* wt_S%d = nullptr;", sc.id, sc.id);
        out.line("void alloc_S%d() {", sc.id);
        out.indent++;
        out.line("bool _heap = (frame_sp_S%d >= 64);", sc.id);
        out.line("Frame_S%d* f = _heap ? new Frame_S%d() : &frame_pool_S%d[frame_sp_S%d++];",
                 sc.id, sc.id, sc.id, sc.id);
        out.line("*f = Frame_S%d{};", sc.id);
        out.line("f->on_heap = _heap;");
        for (int32_t sid : sc.auto_arrays) {
            const SignalInfo& s = ir.sigs[sid];
            if (!s.is_real) {
                out.line("for (unsigned _i = 0; _i < %u; ++_i) f->arr_%d[_i] = %s::%s();",
                         s.array_count, sid, vec4_type(s.width).c_str(), s.is_bool ? "zero" : "all_x");
            }
        }
        out.line("f->prev_wt = wt_S%d; wt_S%d = f;", sc.id, sc.id);
        out.indent--;
        out.line("}");
        out.line("void enter_S%d() {", sc.id);
        out.indent++;
        out.line("Frame_S%d* f = wt_S%d;", sc.id, sc.id);
        out.line("if (f) { f->prev_rd = rd_S%d; rd_S%d = f; }", sc.id, sc.id);
        out.indent--;
        out.line("}");
        out.line("void leave_S%d() {", sc.id);
        out.indent++;
        out.line("Frame_S%d* f = rd_S%d;", sc.id, sc.id);
        out.line("if (f) { wt_S%d = f->prev_wt; }", sc.id);
        out.indent--;
        out.line("}");
        out.line("void free_S%d() {", sc.id);
        out.indent++;
        out.line("Frame_S%d* f = rd_S%d;", sc.id, sc.id);
        out.line("if (!f) return;");
        out.line("rd_S%d = f->prev_rd;", sc.id);
        out.line("if (wt_S%d == f) wt_S%d = f->prev_wt;", sc.id, sc.id);
        out.line("if (f->on_heap) delete f; else if (frame_sp_S%d > 0 && f == &frame_pool_S%d[frame_sp_S%d - 1]) --frame_sp_S%d;",
                 sc.id, sc.id, sc.id, sc.id);
        out.indent--;
        out.line("}");
    }

    // 3. Canonical nexus storage & multi-driver slots & force/cassign fields
    // As in vvp, a delayed driver drives x until its first value matures.
    auto is_delayed = [&](const DriverRef& dr) {
        switch (dr.kind) {
            case DriverKind::LOGIC: return ir.logics[dr.obj_id].delay.has_delay;
            case DriverKind::LPM:   return ir.lpms[dr.obj_id].delay.has_delay;
            case DriverKind::CONST: return ir.consts[dr.obj_id].delay.has_delay;
            default:                return false;
        }
    };
    auto delayed_x8 = [](unsigned w) {
        return "ivl_rt::Vec8<" + std::to_string(w) + ">::from_vec4(" + vec4_type(w) + "::all_x(), 6, 6)";
    };
    size_t live_nex_count = 0;
    for (const auto& nx : ir.nexuses) {
        if (nx.canon_id != nx.id || nx.is_const || nx.is_dead || nx.is_inlined || nx.fg1_internal) continue;
        live_nex_count++;
        if (nx.vtype == IVL_VT_REAL) {
            out.line("double n%d = 0.0;", nx.id);
            if (nx.is_forced) {
                out.line("double unf_%d = 0.0, fval_%d = 0.0; bool fmask_%d = false;", nx.id, nx.id, nx.id);
            }
        } else {
            std::string vt = vec4_type(nx.width);
            const char* init_fn = "all_z";
            if (nx.vtype == IVL_VT_BOOL) {
                init_fn = "zero";
            } else if (nx.has_reg_driver) {
                init_fn = "all_x";
            } else if (!nx.is_disjoint_part_pv && nx.drivers.size() == 1 && !nx.is_strength_aware &&
                       (nx.drivers[0].kind == DriverKind::LOGIC || nx.drivers[0].kind == DriverKind::LPM ||
                        (nx.drivers[0].kind == DriverKind::CONST && ir.consts[nx.drivers[0].obj_id].delay.has_delay))) {
                init_fn = "all_x";
            }
            const DriverRef* dly = (nx.drivers.size() == 1 && is_delayed(nx.drivers[0])) ? &nx.drivers[0] : nullptr;
            if (dly && nx.vtype != IVL_VT_BOOL) init_fn = "all_x";
            out.line("%s n%d = %s::%s();", vt.c_str(), nx.id, vt.c_str(), init_fn);
            if (nx.store_vec8) {
                std::string s8_init = dly ? delayed_x8(nx.width)
                                          : "ivl_rt::Vec8<" + std::to_string(nx.width) + ">::all_z()";
                out.line("ivl_rt::Vec8<%u> s8_%d = %s;", nx.width, nx.id, s8_init.c_str());
                if (nx.is_forced) {
                    out.line("ivl_rt::Vec8<%u> us8_%d = %s;", nx.width, nx.id, s8_init.c_str());
                }
            }
            if (nx.is_forced) {
                unsigned nw = (nx.width + 63) / 64;
                out.line("%s unf_%d = %s::%s();", vt.c_str(), nx.id, vt.c_str(), init_fn);
                out.line("%s fval_%d = %s::zero();", vt.c_str(), nx.id, vt.c_str());
                out.line("uint64_t fmask_%d[%u] = {};", nx.id, nw);
            }
        }
        if (nx.is_cassigned) {
            out.line("bool ca_active_%d = false;", nx.id);
            out.line("int32_t ca_link_%d = -1;", nx.id);
        }
        if (nx.is_forced) {
            out.line("int32_t fc_link_%d = -1;", nx.id);
        }

        // Multi-driver slots (skip disjoint PART_PV and fg1-lowered resolvers)
        bool needs_resolv = !nx.is_disjoint_part_pv && !opt.nex_resolv_in_fg1[nx.id] &&
                            ((nx.drivers.size() > 1) ||
                             (nx.stype == IVL_SIT_TRI0 || nx.stype == IVL_SIT_TRI1));
        if (needs_resolv && nx.vtype != IVL_VT_REAL) {
            bool is_wired = nx.wired4();
            for (size_t d = 0; d < nx.drivers.size(); ++d) {
                bool dly_d = is_delayed(nx.drivers[d]);
                if (is_wired) {
                    out.line("%s drv_%d_%zu = %s::%s();", vec4_type(nx.width).c_str(), nx.id, d, vec4_type(nx.width).c_str(),
                             dly_d ? "all_x" : "all_z");
                } else if (dly_d) {
                    out.line("ivl_rt::Vec8<%u> drv_%d_%zu = %s;", nx.width, nx.id, d, delayed_x8(nx.width).c_str());
                } else {
                    out.line("ivl_rt::Vec8<%u> drv_%d_%zu = ivl_rt::Vec8<%u>::all_z();", nx.width, nx.id, d, nx.width);
                }
            }
        }
    }

    // 4. Static unpacked array storage
    for (const auto& s : ir.sigs) {
        if (!s.is_array || s.is_auto || !s.word_nex_ids.empty()) continue;
        if (s.is_real) {
            out.line("double arr_%d[%u] = {};", s.id, s.array_count);
        } else {
            out.line("%s arr_%d[%u];", vec4_type(s.width).c_str(), s.id, s.array_count);
        }
    }

    // 5. Delayed node inertial slots
    for (const auto& dn : opt.delayed_nodes) {
        const NexInfo& nx = ir.nexuses[dn.out_nex];
        bool is_wired = nx.wired4();
        bool use_vec8 = !dn.is_real && ((dn.drv_slot >= 0 && !is_wired) || nx.store_vec8);
        if (dn.is_real) {
            out.line("ivl_rt::InertialReal del_%d;", dn.id);
        } else if (use_vec8) {
            out.line("ivl_rt::InertialVec8<%u> del_%d;", nx.width, dn.id);
        } else if (dn.is_scalar_1bit) {
            out.line("ivl_rt::Inertial1 del_%d;", dn.id);
        } else {
            out.line("ivl_rt::InertialVec<%u> del_%d;", nx.width, dn.id);
        }
    }

    // 6. Event & Tier-0 dedup state
    for (const auto& pr : ir.procs) {
        if (pr.is_tier0) out.line("bool t0_q_%d = false;", pr.id);
    }
    for (const auto& ev : ir.events) {
        if (ev.has_tier1_waiters || ev.is_named) {
            out.line("std::vector<std::pair<ivl_rt::EventFn, uint32_t>> ev_w_%d;", ev.id);
        }
    }
    out.raw("\n");

    // 7. Helper to queue comb_sweep
    out.line("static void comb_sweep_cb(void* s, uint32_t, uint32_t) { static_cast<Sim*>(s)->comb_sweep(); }");
    out.line("inline void mark_comb_dirty(uint32_t tid) {");
    out.indent++;
    out.line("comb_dirty[tid >> 6] |= (1ULL << (tid & 63));");
    out.line("if (!comb_sweep_queued) { comb_sweep_queued = true; sched.push_active(comb_sweep_cb); }");
    out.indent--;
    out.line("}");
    out.line("inline void mark_del_dirty(uint32_t did) {");
    out.indent++;
    out.line("del_dirty[did >> 6] |= (1ULL << (did & 63));");
    out.line("if (!comb_sweep_queued) { comb_sweep_queued = true; sched.push_active(comb_sweep_cb); }");
    out.indent--;
    out.line("}");
    out.raw("\n");

    // 8. (All member functions inside struct Sim are mutually visible without forward declarations)
    out.raw("\n");

    // 9. Dump items for signals (see DesignIR::dump_sigs)
    static const std::vector<int32_t> no_sigs;
    const std::vector<int32_t>& dump_sigs = ir.has_dumpvars ? ir.dump_sigs : no_sigs;

    // Map canonical nexus -> dump var_ids
    std::vector<std::vector<int32_t>> nex_dump_vids(ir.nexuses.size());
    for (size_t i = 0; i < dump_sigs.size(); ++i) {
        int32_t sid = dump_sigs[i];
        int32_t nid = ir.sigs[sid].nex_id;
        if (nid >= 0) nex_dump_vids[nid].push_back(int32_t(i));
    }

    // 10. Emit nexus setters set_n<id>() + force/release helpers
    const bool large_netlist = (opt.delayed_nodes.size() > 128 || live_nex_count > 1024);
    for (const auto& nx : ir.nexuses) {
        if (nx.canon_id != nx.id || nx.is_const || nx.is_dead || nx.is_inlined || nx.fg1_internal) continue;
        bool is_real = (nx.vtype == IVL_VT_REAL);
        std::string ptype = is_real ? "double" : ("const " + vec4_type(nx.width) + "&");

        auto emit_propagate = [&](const char* old_expr, const char* new_expr) {
            // Mark waveform dumper dirty
            for (int32_t vid : nex_dump_vids[nx.id]) {
                out.line("if (__builtin_expect(dumper.var_flags[%d] == 1, 0)) { dumper.var_flags[%d] = 2; dumper.mark_dirty(%d); }",
                         vid, vid, vid);
            }
            // Mark combinational fanout dirty BEFORE firing events so comb_sweep runs ahead of proc_t0
            for (int32_t tid : opt.nex_comb_fanout[nx.id]) {
                const CombNode& cn = opt.comb_nodes[tid];
                if (cn.kind == CombKind::LOGIC && cn.drv_slot < 0) {
                    const LogicInfo& lg = ir.logics[cn.obj_id];
                    const NexInfo& onx = ir.nexuses[cn.out_nex];
                    if (ivl_logic_type(lg.log) == IVL_LO_BUFZ && onx.is_forced && !onx.store_vec8 &&
                        is_real == (onx.vtype == IVL_VT_REAL) && nx.width == onx.width) {
                        out.line("set_n%d(%s);", cn.out_nex, new_expr);
                        continue;
                    }
                }
                out.line("mark_comb_dirty(%d);", tid);
            }
            // Mark delayed fanout dirty (evaluated in comb_sweep after same-delta/NBA inputs settle)
            for (int32_t did : opt.nex_delayed_fanout[nx.id]) {
                out.line("mark_del_dirty(%d);", did);
            }
            // FastGate1Engine input boundary (NEVER for fg1_driven!)
            if (!nx.fg1_driven && nx.fg1_wire >= 0) {
                out.line("fg1.set_wire_from_sim(%d, (%s).bit0());", nx.fg1_wire, new_expr);
                out.line("if (!comb_sweep_queued) { comb_sweep_queued = true; sched.push_active(comb_sweep_cb); }");
            }
            // Fire edge / anyedge events
            if (!opt.nex_events[nx.id].empty()) {
                if (!is_real) {
                    out.line("uint8_t _ob = (%s).bit0(), _nb = (%s).bit0();", old_expr, new_expr);
                } else {
                    // -0.0 to 0.0 is stored, but is not a change that wakes anyone.
                    out.line("if (%s != %s) {", old_expr, new_expr);
                }
                for (const auto& ew : opt.nex_events[nx.id]) {
                    switch (ew.kind) {
                        case EdgeKind::ANY:
                            out.line("fire_ev_%d();", ew.event_id);
                            break;
                        case EdgeKind::POS:
                            out.line("if (ivl_rt::is_posedge(_ob, _nb)) fire_ev_%d();", ew.event_id);
                            break;
                        case EdgeKind::NEG:
                            out.line("if (ivl_rt::is_negedge(_ob, _nb)) fire_ev_%d();", ew.event_id);
                            break;
                        case EdgeKind::EDG:
                            out.line("if (ivl_rt::is_edge(_ob, _nb)) fire_ev_%d();", ew.event_id);
                            break;
                    }
                }
                if (is_real) out.line("}");
            }
            // Structural FFs
            for (int32_t fid : opt.nex_ff_clk[nx.id]) {
                const LpmInfo& flp = ir.lpms[fid];
                const char* edge_fn = ivl_lpm_negedge(flp.lpm) ? "is_negedge" : "is_posedge";
                out.line("if (ivl_rt::%s((%s).bit0(), (%s).bit0())) eval_ff_%d(true);", edge_fn, old_expr, new_expr, fid);
            }
            for (int32_t fid : opt.nex_ff_async[nx.id]) {
                out.line("eval_ff_%d(false);", fid);
            }
            // Dynamic force/cassign links
            for (int32_t dlid : opt.nex_dyn_links[nx.id]) {
                out.line("run_dyn_link_%d();", dlid);
            }
            for (const MonWatch& w : nx.mon_watch) {
                if (!w.width || is_real) {
                    out.line("if (mon_id == %d) mon_touch();", w.mon_id);
                } else {
                    out.line("if (mon_id == %d && !ivl_rt::part_select<%u>(%s, %u, false).eeq(ivl_rt::part_select<%u>(%s, %u, false))) mon_touch();",
                             w.mon_id, w.width, old_expr, w.lo, w.width, new_expr, w.lo);
                }
            }
        };

        out.line("%s void set_n%d(%s _nv) {", large_netlist ? "__attribute__((noinline))" : "inline", nx.id, ptype.c_str());
        out.indent++;
        bool clamp_bool = (!is_real && nx.vtype == IVL_VT_BOOL);
        if (clamp_bool) {
            out.line("auto _cv = _nv.cast_bool();");
        }
        const char* in_val = clamp_bool ? "_cv" : "_nv";
        if (nx.is_forced) {
            if (is_real) {
                out.line("unf_%d = _nv;", nx.id);
                out.line("double _eff = fmask_%d ? fval_%d : _nv;", nx.id, nx.id);
                out.line("if (ivl_rt::real_eeq(_eff, n%d)) return;", nx.id);
                out.line("double _ov = n%d; n%d = _eff;", nx.id, nx.id);
                emit_propagate("_ov", "_eff");
            } else {
                out.line("unf_%d = %s;", nx.id, in_val);
                out.line("auto _eff = ivl_rt::apply_force_mask(unf_%d, fval_%d, fmask_%d);", nx.id, nx.id, nx.id);
                out.line("if (_eff.eeq(n%d)) return;", nx.id);
                out.line("auto _ov = n%d; n%d = _eff;", nx.id, nx.id);
                emit_propagate("_ov", "_eff");
            }
        } else {
            if (is_real) {
                out.line("if (ivl_rt::real_eeq(_nv, n%d)) return;", nx.id);
                out.line("double _ov = n%d; n%d = _nv;", nx.id, nx.id);
                emit_propagate("_ov", "_nv");
            } else {
                out.line("if (%s.eeq(n%d)) return;", in_val, nx.id);
                out.line("auto _ov = n%d; n%d = %s;", nx.id, nx.id, in_val);
                emit_propagate("_ov", in_val);
            }
        }
        out.indent--;
        out.line("}");

        const bool forced_s8 = !is_real && nx.is_forced && nx.store_vec8;
        if (forced_s8) {
            // A forced bit is driven strong; us8_ keeps what the drivers give.
            out.line("void force_s8_%d() {", nx.id);
            out.indent++;
            out.line("auto _e = us8_%d;", nx.id);
            out.line("for (unsigned _i = 0; _i < %u; ++_i) if ((fmask_%d[_i >> 6] >> (_i & 63)) & 1) "
                     "_e.s[_i] = ivl_rt::make_scalar8(fval_%d.get_bit(_i), 6, 6);", nx.width, nx.id, nx.id);
            out.line("if (_e.eeq(s8_%d)) return;", nx.id);
            out.line("s8_%d = _e;", nx.id);
            for (int32_t tid : opt.nex_comb_fanout[nx.id]) {
                out.line("mark_comb_dirty(%d);", tid);
            }
            for (int32_t did : opt.nex_delayed_fanout[nx.id]) {
                out.line("mark_del_dirty(%d);", did);
            }
            out.indent--;
            out.line("}");
            out.line("void set_s8_%d(const ivl_rt::Vec8<%u>& _v8) {", nx.id, nx.width);
            out.indent++;
            out.line("us8_%d = _v8;", nx.id);
            out.line("force_s8_%d();", nx.id);
            out.line("set_n%d(_v8.reduce4());", nx.id);
            out.indent--;
            out.line("}");
        } else if (!is_real && nx.store_vec8) {
            out.line("void set_s8_%d(const ivl_rt::Vec8<%u>& _v8) {", nx.id, nx.width);
            out.indent++;
            out.line("bool _s8chg = !_v8.eeq(s8_%d);", nx.id);
            for (const MonWatch& w : nx.mon_watch) {
                if (!w.width) {
                    out.line("if (mon_id == %d && _s8chg) mon_touch();", w.mon_id);
                } else {
                    out.line("if (mon_id == %d && std::memcmp(&_v8.s[%u], &s8_%d.s[%u], %u)) mon_touch();",
                             w.mon_id, w.lo, nx.id, w.lo, w.width);
                }
            }
            out.line("if (_s8chg) s8_%d = _v8;", nx.id);
            out.line("auto _old_n = n%d;", nx.id);
            out.line("set_n%d(_v8.reduce4());", nx.id);
            if (!opt.nex_comb_fanout[nx.id].empty() || !opt.nex_delayed_fanout[nx.id].empty()) {
                out.line("if (_s8chg && _old_n.eeq(n%d)) {", nx.id);
                out.indent++;
                for (int32_t tid : opt.nex_comb_fanout[nx.id]) {
                    out.line("mark_comb_dirty(%d);", tid);
                }
                for (int32_t did : opt.nex_delayed_fanout[nx.id]) {
                    out.line("mark_del_dirty(%d);", did);
                }
                out.indent--;
                out.line("}");
            }
            out.indent--;
            out.line("}");
        }

        if (nx.is_forced && is_real) {
            out.line("void force_n%d(double _fv) {", nx.id);
            out.indent++;
            out.line("fval_%d = _fv; fmask_%d = true;", nx.id, nx.id);
            out.line("set_n%d(unf_%d);", nx.id, nx.id);
            out.indent--;
            out.line("}");
            out.line("void release_n%d(bool _is_reg) {", nx.id);
            out.indent++;
            if (nx.is_cassigned) {
                out.line("if (_is_reg && !ca_active_%d) unf_%d = n%d;", nx.id, nx.id, nx.id);
            } else {
                out.line("if (_is_reg) unf_%d = n%d;", nx.id, nx.id);
            }
            out.line("fmask_%d = false; set_n%d(unf_%d);", nx.id, nx.id, nx.id);
            out.indent--;
            out.line("}");
        } else if (nx.is_forced && !is_real) {
            out.line("template <unsigned PW>");
            out.line("void force_n%d(const ivl_rt::Vec4<PW>& _fv, int64_t _off, bool _oxz) {", nx.id);
            out.indent++;
            out.line("if (_oxz) return;");
            if (clamp_bool) {
                out.line("ivl_rt::part_assign<PW>(fval_%d, _off, false, _fv.cast_bool());", nx.id);
            } else {
                out.line("ivl_rt::part_assign<PW>(fval_%d, _off, false, _fv);", nx.id);
            }
            out.line("ivl_rt::set_force_mask_bits<%u>(fmask_%d, _off, PW, true);", nx.width, nx.id);
            if (forced_s8) out.line("force_s8_%d();", nx.id);
            out.line("auto _eff = ivl_rt::apply_force_mask(unf_%d, fval_%d, fmask_%d);", nx.id, nx.id, nx.id);
            out.line("if (_eff.eeq(n%d)) return;", nx.id);
            out.line("auto _ov = n%d; n%d = _eff;", nx.id, nx.id);
            emit_propagate("_ov", "_eff");
            out.indent--;
            out.line("}");

            out.line("void release_n%d(int64_t _off, unsigned _pw, bool _is_reg) {", nx.id);
            out.indent++;
            // A variable with an active procedural assign returns to its value.
            if (nx.is_cassigned) {
                out.line("if (_is_reg && !ca_active_%d) {", nx.id);
            } else {
                out.line("if (_is_reg) {");
            }
            out.indent++;
            out.line("auto _cur = ivl_rt::apply_force_mask(unf_%d, fval_%d, fmask_%d);", nx.id, nx.id, nx.id);
            out.line("unf_%d = _cur;", nx.id);
            out.indent--;
            out.line("}");
            out.line("ivl_rt::set_force_mask_bits<%u>(fmask_%d, _off, _pw, false);", nx.width, nx.id);
            if (forced_s8) out.line("force_s8_%d();", nx.id);
            out.line("auto _eff = ivl_rt::apply_force_mask(unf_%d, fval_%d, fmask_%d);", nx.id, nx.id, nx.id);
            out.line("if (_eff.eeq(n%d)) return;", nx.id);
            out.line("auto _ov = n%d; n%d = _eff;", nx.id, nx.id);
            emit_propagate("_ov", "_eff");
            out.indent--;
            out.line("}");
        }
    }

    // 11. Emit multi-driver resolver helpers eval_resolv_<nex_id>()
    for (const auto& cn : opt.comb_nodes) {
        if (cn.kind != CombKind::RESOLV) continue;
        const NexInfo& nx = ir.nexuses[cn.obj_id];
        bool is_wired = nx.wired4();
        out.line("%s void eval_resolv_%d() {", large_netlist ? "__attribute__((noinline))" : "inline", nx.id);
        out.indent++;
        const char* fn = (nx.stype == IVL_SIT_TRIAND) ? "resolve_wand" : "resolve_wor";
        if (is_wired) {
            out.line("auto _r = drv_%d_0;", nx.id);
            for (size_t d = 1; d < nx.drivers.size(); ++d) {
                out.line("_r = _r.%s(drv_%d_%zu);", fn, nx.id, d);
            }
            out.line("set_n%d(_r);", nx.id);
        } else {
            if (nx.drivers.empty()) {
                out.line("auto _r = ivl_rt::Vec8<%u>::all_z();", nx.width);
            } else {
                out.line("auto _r = drv_%d_0;", nx.id);
                for (size_t d = 1; d < nx.drivers.size(); ++d) {
                    out.line("_r = _r.%s(drv_%d_%zu);", nx.wired_s8 ? fn : "resolve", nx.id, d);
                }
            }
            if (nx.stype == IVL_SIT_TRI0) {
                out.line("_r = _r.apply_hiz_default(ivl_rt::make_scalar8(ivl_rt::BIT4_0, 5, 5));");
            } else if (nx.stype == IVL_SIT_TRI1) {
                out.line("_r = _r.apply_hiz_default(ivl_rt::make_scalar8(ivl_rt::BIT4_1, 5, 5));");
            }
            if (nx.wired_s8 && nx.store_vec8) {
                out.line("set_s8_%d(ivl_rt::Vec8<%u>::from_vec4(_r.reduce4(), 6, 6));", nx.id, nx.width);
            } else if (nx.store_vec8) {
                out.line("set_s8_%d(_r);", nx.id);
            } else {
                out.line("set_n%d(_r.reduce4());", nx.id);
            }
        }
        out.indent--;
        out.line("}");
    }

    // 12. Emit chunked delayed node commit callbacks & compact inline del_chunk_<ch>()
    const size_t DCHUNK = 512;
    size_t ndchunks = (ndel + DCHUNK - 1) / DCHUNK;
    for (size_t ch = 0; ch < ndchunks; ++ch) {
        size_t lo = ch * DCHUNK;
        size_t hi = std::min(ndel, lo + DCHUNK);
        out.line("__attribute__((noinline)) static void commit_del_chunk_%zu(void* _s, uint32_t _did, uint32_t _gen) {", ch);
        out.indent++;
        out.line("Sim* self = static_cast<Sim*>(_s);");
        out.line("switch (_did) {");
        for (size_t d = lo; d < hi; ++d) {
            const DelayedNode& dn = opt.delayed_nodes[d];
            const NexInfo& nx = ir.nexuses[dn.out_nex];
            bool is_wired = nx.wired4();
            bool use_vec8 = !dn.is_real && ((dn.drv_slot >= 0 && !is_wired) || nx.store_vec8);
            std::string act;
            if (dn.is_real) {
                act = "self->set_n" + std::to_string(dn.out_nex) + "(self->del_" + std::to_string(dn.id) + ".pending);";
            } else if (use_vec8) {
                if (dn.drv_slot >= 0) {
                    act = "self->drv_" + std::to_string(dn.out_nex) + "_" + std::to_string(dn.drv_slot) +
                          " = self->del_" + std::to_string(dn.id) + ".pending; self->eval_resolv_" + std::to_string(dn.out_nex) + "();";
                } else {
                    act = "self->set_s8_" + std::to_string(dn.out_nex) + "(self->del_" + std::to_string(dn.id) + ".pending);";
                }
            } else if (dn.is_scalar_1bit) {
                if (dn.drv_slot >= 0) {
                    act = "self->drv_" + std::to_string(dn.out_nex) + "_" + std::to_string(dn.drv_slot) +
                          " = ivl_rt::Vec4<1>::from_bit4(self->del_" + std::to_string(dn.id) + ".pending); self->eval_resolv_" + std::to_string(dn.out_nex) + "();";
                } else {
                    act = "self->set_n" + std::to_string(dn.out_nex) + "(ivl_rt::Vec4<1>::from_bit4(self->del_" + std::to_string(dn.id) + ".pending));";
                }
            } else {
                if (dn.drv_slot >= 0) {
                    act = "self->drv_" + std::to_string(dn.out_nex) + "_" + std::to_string(dn.drv_slot) +
                          " = self->del_" + std::to_string(dn.id) + ".pending; self->eval_resolv_" + std::to_string(dn.out_nex) + "();";
                } else {
                    act = "self->set_n" + std::to_string(dn.out_nex) + "(self->del_" + std::to_string(dn.id) + ".pending);";
                }
            }
            out.line("case %zu: if (_gen == self->del_%d.gen) { self->del_%d.active = 0; %s } break;",
                     d, dn.id, dn.id, act.c_str());
        }
        out.line("default: break;");
        out.line("}");
        out.indent--;
        out.line("}");
    }

    // 13. Emit structural FF helpers eval_ff_<fid>()
    for (int32_t fid : opt.ff_lpms) {
        const LpmInfo& lp = ir.lpms[fid];
        const NexInfo& onx = ir.nexuses[lp.out_nex];
        out.line("void eval_ff_%d(bool _clk) {", fid);
        out.indent++;
        if (lp.aclr_nex >= 0) {
            out.line("if (%s.is_true()) { set_n%d(%s::zero()); return; }",
                     nex_read_expr(ir, lp.aclr_nex).c_str(), lp.out_nex, vec4_type(onx.width).c_str());
        }
        if (lp.aset_nex >= 0) {
            ivl_expr_t av = ivl_lpm_aset_value(lp.lpm);
            std::string aval = av ? emit_expr_vec4(ir, av, -1) : (vec4_type(onx.width) + "::from_u64(~0ULL)");
            out.line("if (%s.is_true()) { set_n%d(%s); return; }",
                     nex_read_expr(ir, lp.aset_nex).c_str(), lp.out_nex, aval.c_str());
        }
        out.line("if (!_clk) return;");
        if (lp.sclr_nex >= 0) {
            out.line("if (%s.is_true()) { set_n%d(%s::zero()); return; }",
                     nex_read_expr(ir, lp.sclr_nex).c_str(), lp.out_nex, vec4_type(onx.width).c_str());
        }
        if (lp.sset_nex >= 0) {
            ivl_expr_t sv = ivl_lpm_sset_value(lp.lpm);
            std::string sval = sv ? emit_expr_vec4(ir, sv, -1) : (vec4_type(onx.width) + "::from_u64(~0ULL)");
            out.line("if (%s.is_true()) { set_n%d(%s); return; }",
                     nex_read_expr(ir, lp.sset_nex).c_str(), lp.out_nex, sval.c_str());
        }
        if (lp.en_nex >= 0) {
            out.line("if (!%s.is_true()) return;", nex_read_expr(ir, lp.en_nex).c_str());
        }
        out.line("set_n%d(%s);", lp.out_nex, nex_read_expr(ir, lp.in_nex[0]).c_str());
        out.indent--;
        out.line("}");
    }

    // 13b. Emit FastGate1Engine callbacks & compact static constexpr descriptor tables
    if (!opt.fg1_gates.empty()) {
        out.line("static void fg1_commit_cb(void* _s, uint32_t _gid, uint32_t _gen) {");
        out.indent++;
        out.line("Sim* self = static_cast<Sim*>(_s);");
        out.line("self->fg1.commit(_s, self->sched, _gid, _gen);");
        out.indent--;
        out.line("}");
        out.line("static void fg1_sweep_cb(void* _s, uint32_t, uint32_t) {");
        out.indent++;
        out.line("Sim* self = static_cast<Sim*>(_s);");
        out.line("self->fg1.sweep(_s, self->sched);");
        out.indent--;
        out.line("}");
        out.line("static void fg1_bridge_cb(void* _s, uint32_t _bid, uint8_t _v) {");
        out.indent++;
        out.line("Sim* self = static_cast<Sim*>(_s);");
        out.line("auto _vv = ivl_rt::Vec4<1>::from_bit4(_v);");
        out.line("switch (_bid) {");
        for (size_t bi = 0; bi < opt.fg1_bridge_nex.size(); ++bi) {
            out.line("case %zu: self->set_n%d(_vv); break;", bi, opt.fg1_bridge_nex[bi]);
        }
        out.line("default: break;");
        out.line("}");
        out.indent--;
        out.line("}");

        out.line("void init_fg1() {");
        out.indent++;
        out.line("static constexpr ivl_rt::Gate1Desc kGates[%zu] = {", opt.fg1_gates.size());
        for (size_t gi = 0; gi < opt.fg1_gates.size(); ++gi) {
            const Fg1GateIR& g = opt.fg1_gates[gi];
            out.line("  {ivl_rt::Gate1Op(%u), %u, %u, %u, %u, %u, %u, %d, %uU, %uU, %lluULL, %lluULL, %lluULL},",
                     unsigned(g.op), unsigned(g.str0), unsigned(g.str1),
                     unsigned(g.is_strength), unsigned(g.is_uniform), unsigned(g.n_in),
                     unsigned(g.drv_slot), g.resolv_idx, g.out_wire, g.in_off,
                     static_cast<unsigned long long>(g.d_rise),
                     static_cast<unsigned long long>(g.d_fall),
                     static_cast<unsigned long long>(g.d_decay));
        }
        out.line("};");
        if (!opt.fg1_gate_in.empty()) {
            out.line("static constexpr uint32_t kGateIn[%zu] = {", opt.fg1_gate_in.size());
            for (size_t i = 0; i < opt.fg1_gate_in.size(); i += 16) {
                std::ostringstream row;
                row << "  ";
                for (size_t j = i; j < std::min(opt.fg1_gate_in.size(), i + 16); ++j) {
                    row << opt.fg1_gate_in[j] << "U,";
                }
                out.line("%s", row.str().c_str());
            }
            out.line("};");
        }
        if (!opt.fg1_resolv.empty()) {
            out.line("static constexpr ivl_rt::Resolv1Desc kResolv[%zu] = {", opt.fg1_resolv.size());
            for (const auto& r : opt.fg1_resolv) {
                out.line("  {%uU, %uU, %u, %u, %u},",
                         r.wire, r.drv_off, unsigned(r.drv_cnt), unsigned(r.hiz_default), unsigned(r.is_wired));
            }
            out.line("};");
        }
        out.line("static constexpr uint32_t kFanOff[%zu] = {", opt.fg1_fan_off.size());
        for (size_t i = 0; i < opt.fg1_fan_off.size(); i += 16) {
            std::ostringstream row;
            row << "  ";
            for (size_t j = i; j < std::min(opt.fg1_fan_off.size(), i + 16); ++j) {
                row << opt.fg1_fan_off[j] << "U,";
            }
            out.line("%s", row.str().c_str());
        }
        out.line("};");
        if (!opt.fg1_fan_gates.empty()) {
            out.line("static constexpr uint32_t kFanGates[%zu] = {", opt.fg1_fan_gates.size());
            for (size_t i = 0; i < opt.fg1_fan_gates.size(); i += 16) {
                std::ostringstream row;
                row << "  ";
                for (size_t j = i; j < std::min(opt.fg1_fan_gates.size(), i + 16); ++j) {
                    row << opt.fg1_fan_gates[j] << "U,";
                }
                out.line("%s", row.str().c_str());
            }
            out.line("};");
        }
        out.line("static constexpr uint32_t kWireBridge[%zu] = {", opt.fg1_wire_bridge.size());
        for (size_t i = 0; i < opt.fg1_wire_bridge.size(); i += 16) {
            std::ostringstream row;
            row << "  ";
            for (size_t j = i; j < std::min(opt.fg1_wire_bridge.size(), i + 16); ++j) {
                row << opt.fg1_wire_bridge[j] << "U,";
            }
            out.line("%s", row.str().c_str());
        }
        out.line("};");
        out.line("static constexpr uint8_t kInitB1[%zu] = {", opt.fg1_init_b1.size());
        for (size_t i = 0; i < opt.fg1_init_b1.size(); i += 32) {
            std::ostringstream row;
            row << "  ";
            for (size_t j = i; j < std::min(opt.fg1_init_b1.size(), i + 32); ++j) {
                row << unsigned(opt.fg1_init_b1[j]) << ",";
            }
            out.line("%s", row.str().c_str());
        }
        out.line("};");
        if (!opt.fg1_init_drv_s8.empty()) {
            out.line("static constexpr uint8_t kInitDrv[%zu] = {", opt.fg1_init_drv_s8.size());
            for (size_t i = 0; i < opt.fg1_init_drv_s8.size(); i += 32) {
                std::ostringstream row;
                row << "  ";
                for (size_t j = i; j < std::min(opt.fg1_init_drv_s8.size(), i + 32); ++j) {
                    row << unsigned(opt.fg1_init_drv_s8[j]) << ",";
                }
                out.line("%s", row.str().c_str());
            }
            out.line("};");
        }
        out.line("fg1.init(kGates, %zuU, %s, %s, %zuU, %zuU, kFanOff, %s, kWireBridge, %zuU, kInitB1, %s, fg1_commit_cb, fg1_sweep_cb, fg1_bridge_cb);",
                 opt.fg1_gates.size(),
                 opt.fg1_gate_in.empty() ? "nullptr" : "kGateIn",
                 opt.fg1_resolv.empty() ? "nullptr" : "kResolv", opt.fg1_resolv.size(),
                 opt.fg1_init_drv_s8.size(),
                 opt.fg1_fan_gates.empty() ? "nullptr" : "kFanGates",
                 opt.fg1_wire_nex.size(),
                 opt.fg1_init_drv_s8.empty() ? "nullptr" : "kInitDrv");
        // Copy initial input-boundary wire values from settled non-fg1 nexuses
        for (size_t w = 0; w < opt.fg1_wire_nex.size(); ++w) {
            const NexInfo& nx = ir.nexuses[opt.fg1_wire_nex[w]];
            if (!nx.fg1_driven) {
                out.line("fg1.b1[%zu] = (%s).bit0();", w, nex_read_expr(ir, nx.id).c_str());
            }
        }
        out.line("fg1.eval_all_init(this, sched);");
        out.line("if (fg1.has_dirty()) fg1.sweep(this, sched);");
        out.indent--;
        out.line("}");
    } else {
        out.line("void init_fg1() {}");
    }

    // 14. Emit comb_sweep() in topological order (chunked per 512 nodes for fast GCC compilation)
    const size_t CHUNK = 512;
    size_t nchunks = (ncomb + CHUNK - 1) / CHUNK;
    for (size_t ch = 0; ch < nchunks; ++ch) {
        size_t lo = ch * CHUNK;
        size_t hi = std::min(ncomb, lo + CHUNK);
        out.line("void comb_chunk_%zu(uint32_t _tid) {", ch);
        out.indent++;
        out.line("switch (_tid) {");
        for (size_t t = lo; t < hi; ++t) {
            const CombNode& cn = opt.comb_nodes[t];
            out.line("case %zu: {", t);
            out.indent++;
            if (cn.kind == CombKind::RESOLV) {
                out.line("eval_resolv_%d();", cn.obj_id);
            } else if (cn.kind == CombKind::LATCH) {
                const LpmInfo& lp = ir.lpms[cn.obj_id];
                out.line("if (%s.is_true()) set_n%d(%s);",
                         struct_nex_read(ir, opt, lp.en_nex).c_str(), lp.out_nex,
                         struct_nex_read(ir, opt, lp.in_nex[0]).c_str());
            } else if (cn.kind == CombKind::LOGIC) {
                const LogicInfo& l = ir.logics[cn.obj_id];
                const NexInfo& onx = ir.nexuses[cn.out_nex];
                bool is_wired = onx.wired4();
                if (cn.drv_slot >= 0) {
                    std::string expr = is_wired ? emit_logic_vec4_expr(ir, opt, l) : emit_logic_vec8_expr(ir, opt, l);
                    out.line("drv_%d_%d = %s;", cn.out_nex, cn.drv_slot, expr.c_str());
                    if (opt.nex_resolv_topo[cn.out_nex] >= 0) {
                        out.line("mark_comb_dirty(%d);", opt.nex_resolv_topo[cn.out_nex]);
                    }
                } else if (onx.store_vec8) {
                    out.line("set_s8_%d(%s);", cn.out_nex, emit_logic_vec8_expr(ir, opt, l).c_str());
                } else {
                    out.line("set_n%d(%s);", cn.out_nex, emit_logic_vec4_expr(ir, opt, l).c_str());
                }
            } else if (cn.kind == CombKind::LPM) {
                const LpmInfo& lp = ir.lpms[cn.obj_id];
                const NexInfo& onx = ir.nexuses[cn.out_nex];
                if (ivl_lpm_type(lp.lpm) == IVL_LPM_PART_PV && onx.is_disjoint_part_pv) {
                    unsigned base = ivl_lpm_base(lp.lpm);
                    unsigned pw = ivl_lpm_width(lp.lpm);
                    out.line("{ auto _cur = n%d; ivl_rt::set_slice<%u, %u>(_cur, %s); set_n%d(_cur); }",
                             cn.out_nex, base, pw, struct_nex_read(ir, opt, lp.in_nex[0]).c_str(), cn.out_nex);
                } else {
                    bool is_wired = onx.wired4();
                    if (cn.drv_slot >= 0) {
                        std::string expr = is_wired ? emit_lpm_expr(ir, opt, lp) : emit_lpm_vec8_expr(ir, opt, lp);
                        out.line("drv_%d_%d = %s;", cn.out_nex, cn.drv_slot, expr.c_str());
                        if (opt.nex_resolv_topo[cn.out_nex] >= 0) {
                            out.line("mark_comb_dirty(%d);", opt.nex_resolv_topo[cn.out_nex]);
                        }
                    } else if (onx.store_vec8) {
                        out.line("set_s8_%d(%s);", cn.out_nex, emit_lpm_vec8_expr(ir, opt, lp).c_str());
                    } else {
                        out.line("set_n%d(%s);", cn.out_nex, emit_lpm_expr(ir, opt, lp).c_str());
                    }
                }
            }
            out.line("break; }");
            out.indent--;
        }
        out.line("}");
        out.indent--;
        out.line("}");
    }

    for (size_t ch = 0; ch < ndchunks; ++ch) {
        size_t lo = ch * DCHUNK;
        size_t hi = std::min(ndel, lo + DCHUNK);
        out.line("__attribute__((noinline)) void del_chunk_%zu(uint32_t _did) {", ch);
        out.indent++;
        out.line("switch (_did) {");
        for (size_t d = lo; d < hi; ++d) {
            const DelayedNode& dn = opt.delayed_nodes[d];
            const NexInfo& nx = ir.nexuses[dn.out_nex];
            bool is_wired = nx.wired4();
            bool use_vec8 = !dn.is_real && ((dn.drv_slot >= 0 && !is_wired) || nx.store_vec8);

            std::string val_expr;
            if (dn.kind == DelayedKind::LOGIC) {
                const LogicInfo& l = ir.logics[dn.obj_id];
                val_expr = use_vec8 ? emit_logic_vec8_expr(ir, opt, l) : emit_logic_vec4_expr(ir, opt, l);
            } else if (dn.kind == DelayedKind::LPM) {
                const LpmInfo& lp = ir.lpms[dn.obj_id];
                val_expr = use_vec8 ? emit_lpm_vec8_expr(ir, opt, lp) : emit_lpm_expr(ir, opt, lp);
            } else {
                const ConstInfo& c = ir.consts[dn.obj_id];
                if (dn.is_real) {
                    val_expr = format_real_lit(ivl_const_real(c.con));
                } else {
                    std::string e4 = vec4_lit_from_bits(ivl_const_bits(c.con), ivl_const_width(c.con));
                    val_expr = use_vec8
                        ? ("ivl_rt::Vec8<" + std::to_string(nx.width) + ">::from_vec4(" + e4 + ", " +
                           std::to_string(c.str0) + ", " + std::to_string(c.str1) + ")")
                        : e4;
                }
            }

            std::string dr_s, df_s, dd_s;
            out.line("case %zu: {", d);
            out.indent++;
            if (dn.delay.is_const) {
                dr_s = std::to_string(dn.delay.rise) + "ULL";
                df_s = std::to_string(dn.delay.fall) + "ULL";
                dd_s = std::to_string(dn.delay.decay) + "ULL";
            } else {
                uint64_t scale = 1;
                for (int k = 0; k < dn.delay.scope_units - ir.time_precision; ++k) scale *= 10ULL;
                out.line("uint64_t _dr = %s;", emit_delay_expr_u64(ir, dn.delay.rise_expr, scale).c_str());
                if (dn.delay.fall_expr == dn.delay.rise_expr) {
                    dr_s = "_dr"; df_s = "_dr";
                    if (dn.delay.has_explicit_decay) {
                        out.line("uint64_t _dd = %s;", emit_delay_expr_u64(ir, dn.delay.decay_expr, scale).c_str());
                        dd_s = "_dd";
                    } else {
                        dd_s = "_dr";
                    }
                } else {
                    out.line("uint64_t _df = %s;", emit_delay_expr_u64(ir, dn.delay.fall_expr, scale).c_str());
                    dr_s = "_dr"; df_s = "_df";
                    if (dn.delay.has_explicit_decay) {
                        out.line("uint64_t _dd = %s;", emit_delay_expr_u64(ir, dn.delay.decay_expr, scale).c_str());
                        dd_s = "_dd";
                    } else {
                        dd_s = "(_dr < _df ? _dr : _df)";
                    }
                }
            }

            if (dn.is_real) {
                out.line("double _nv = %s;", val_expr.c_str());
                out.line("if (ivl_rt::eval_inertial_real(del_%d, _nv, n%d, %s, %s, %s, sched, commit_del_chunk_%zu, %uU)) set_n%d(_nv);",
                         dn.id, dn.out_nex, dr_s.c_str(), df_s.c_str(), dd_s.c_str(), ch, unsigned(dn.id), dn.out_nex);
            } else if (use_vec8) {
                std::string cv = (dn.drv_slot >= 0)
                    ? ("drv_" + std::to_string(dn.out_nex) + "_" + std::to_string(dn.drv_slot))
                    : ("s8_" + std::to_string(dn.out_nex));
                std::string zact = (dn.drv_slot >= 0)
                    ? ("drv_" + std::to_string(dn.out_nex) + "_" + std::to_string(dn.drv_slot) + " = _nv; eval_resolv_" + std::to_string(dn.out_nex) + "();")
                    : ("set_s8_" + std::to_string(dn.out_nex) + "(_nv);");
                out.line("auto _nv = %s;", val_expr.c_str());
                out.line("if (ivl_rt::eval_inertial_vec8(del_%d, _nv, %s, %s, %s, %s, sched, commit_del_chunk_%zu, %uU)) { %s }",
                         dn.id, cv.c_str(), dr_s.c_str(), df_s.c_str(), dd_s.c_str(), ch, unsigned(dn.id), zact.c_str());
            } else if (dn.is_scalar_1bit) {
                std::string cv = (dn.drv_slot >= 0)
                    ? ("drv_" + std::to_string(dn.out_nex) + "_" + std::to_string(dn.drv_slot) + ".bit0()")
                    : ("n" + std::to_string(dn.out_nex) + ".bit0()");
                std::string zact = (dn.drv_slot >= 0)
                    ? ("drv_" + std::to_string(dn.out_nex) + "_" + std::to_string(dn.drv_slot) + " = ivl_rt::Vec4<1>::from_bit4(_nv); eval_resolv_" + std::to_string(dn.out_nex) + "();")
                    : ("set_n" + std::to_string(dn.out_nex) + "(ivl_rt::Vec4<1>::from_bit4(_nv));");
                out.line("uint8_t _nv = (%s).bit0();", val_expr.c_str());
                out.line("if (ivl_rt::eval_inertial_1(del_%d, _nv, %s, %s, %s, %s, sched, commit_del_chunk_%zu, %uU)) { %s }",
                         dn.id, cv.c_str(), dr_s.c_str(), df_s.c_str(), dd_s.c_str(), ch, unsigned(dn.id), zact.c_str());
            } else {
                std::string cv = (dn.drv_slot >= 0)
                    ? ("drv_" + std::to_string(dn.out_nex) + "_" + std::to_string(dn.drv_slot))
                    : ("n" + std::to_string(dn.out_nex));
                std::string zact = (dn.drv_slot >= 0)
                    ? ("drv_" + std::to_string(dn.out_nex) + "_" + std::to_string(dn.drv_slot) + " = _nv; eval_resolv_" + std::to_string(dn.out_nex) + "();")
                    : ("set_n" + std::to_string(dn.out_nex) + "(_nv);");
                out.line("auto _nv = %s;", val_expr.c_str());
                out.line("if (ivl_rt::eval_inertial_vec4(del_%d, _nv, %s, %s, %s, %s, sched, commit_del_chunk_%zu, %uU)) { %s }",
                         dn.id, cv.c_str(), dr_s.c_str(), df_s.c_str(), dd_s.c_str(), ch, unsigned(dn.id), zact.c_str());
            }
            out.line("break; }");
            out.indent--;
        }
        out.line("default: break;");
        out.line("}");
        out.indent--;
        out.line("}");
    }

    out.line("void comb_sweep() {");
    out.indent++;
    out.line("comb_sweep_queued = false;");
    if (ncomb > 0) {
        out.line("for (size_t _w = 0; _w < %zu; ++_w) {", nwords);
        out.indent++;
        out.line("while (uint64_t _m = comb_dirty[_w]) {");
        out.indent++;
        out.line("uint32_t _b = uint32_t(__builtin_ctzll(_m));");
        out.line("comb_dirty[_w] &= ~(_m & (0ULL - _m));");
        out.line("uint32_t _tid = uint32_t(_w * 64 + _b);");
        if (nchunks == 1) {
            out.line("comb_chunk_0(_tid);");
        } else {
            out.line("switch (_tid / %zu) {", CHUNK);
            for (size_t ch = 0; ch < nchunks; ++ch) {
                out.line("case %zu: comb_chunk_%zu(_tid); break;", ch, ch);
            }
            out.line("}");
        }
        out.indent--;
        out.line("}");
        out.indent--;
        out.line("}");
    }
    if (ndel > 0) {
        out.line("for (size_t _w = 0; _w < %zu; ++_w) {", ndwords);
        out.indent++;
        out.line("while (uint64_t _m = del_dirty[_w]) {");
        out.indent++;
        out.line("uint32_t _b = uint32_t(__builtin_ctzll(_m));");
        out.line("del_dirty[_w] &= ~(_m & (0ULL - _m));");
        out.line("uint32_t _did = uint32_t(_w * 64 + _b);");
        if (ndchunks == 1) {
            out.line("del_chunk_0(_did);");
        } else {
            out.line("switch (_did / %zu) {", DCHUNK);
            for (size_t ch = 0; ch < ndchunks; ++ch) {
                out.line("case %zu: del_chunk_%zu(_did); break;", ch, ch);
            }
            out.line("}");
        }
        out.indent--;
        out.line("}");
        out.indent--;
        out.line("}");
    }
    if (!opt.fg1_gates.empty()) {
        out.line("if (fg1.has_dirty()) fg1.sweep(this, sched);");
    }
    out.indent--;
    out.line("}");
    out.raw("\n");

    // 15. Emit waveform metadata registration & emit thunks
    if (ir.has_dumpvars) emit_wave_meta(out, ir);
    else out.line("void init_wave_meta() {}");
    out.raw("\n");

    // 16. Emit dynamic force/cassign link runners
    for (const auto& dl : ir.dyn_links) {
        const SignalInfo& dst = ir.sigs[dl.dst_sig];
        const NexInfo& dnx = ir.nexuses[dst.nex_id];
        out.line("void run_dyn_link_%d() {", dl.id);
        out.indent++;
        if (dl.is_force) {
            out.line("if (fc_link_%d != %d) return;", dst.nex_id, dl.id);
            if (!dst.is_real) {
                out.line("force_n%d(%s, 0, false);", dst.nex_id, nex_read_expr(ir, dl.src_nex).c_str());
            } else {
                out.line("force_n%d(%s);", dst.nex_id, nex_read_expr(ir, dl.src_nex).c_str());
            }
        } else {
            out.line("if (ca_link_%d != %d) return;", dst.nex_id, dl.id);
            if (!dst.is_real) {
                out.line("set_n%d(ivl_rt::pad_u<%u>(%s));", dst.nex_id, dnx.width, nex_read_expr(ir, dl.src_nex).c_str());
            } else {
                out.line("set_n%d(%s);", dst.nex_id, nex_read_expr(ir, dl.src_nex).c_str());
            }
        }
        out.indent--;
        out.line("}");
    }
}

} // namespace tgt_cpp
