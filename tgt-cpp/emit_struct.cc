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
    unsigned w = ir.nexuses[l.out_nex].width;
    auto in = [&](size_t idx) -> std::string {
        if (idx >= l.in_nex.size() || l.in_nex[idx] < 0) return vec4_type(w) + "::all_z()";
        return struct_nex_read(ir, opt, l.in_nex[idx]);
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

static std::string emit_logic_vec8_expr(const DesignIR& ir, const ConeOpt& opt, const LogicInfo& l) {
    ivl_logic_t lt = ivl_logic_type(l.log);
    unsigned w = ir.nexuses[l.out_nex].width;
    auto in = [&](size_t idx) -> std::string {
        if (idx >= l.in_nex.size() || l.in_nex[idx] < 0) return vec4_type(w) + "::all_z()";
        return struct_nex_read(ir, opt, l.in_nex[idx]);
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
            case IVL_LPM_POW: return "std::pow(" + r_in(0) + ", " + r_in(1) + ")";
            case IVL_LPM_ABS: return "std::fabs(" + r_in(0) + ")";
            case IVL_LPM_CAST_REAL: return r_in(0);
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
            return "ivl_rt::real_to_vec4<" + std::to_string(out_w) + ">(" + in(0) + ")";
        case IVL_LPM_CAST_INT2:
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
                oss << in(i);
            }
            oss << ")";
            return oss.str();
        }
        default:
            return vec4_type(out_w) + "::all_x()";
    }
}

static std::string emit_delay_select_expr(const DesignIR& ir, const DelaySpec& ds,
                                          const std::string& old_v, const std::string& new_v,
                                          bool is_scalar_bit4) {
    if (ds.is_uniform()) return std::to_string(ds.rise) + "ULL";
    if (ds.is_const) {
        if (is_scalar_bit4) {
            return "((" + new_v + " == ivl_rt::BIT4_1) ? " + std::to_string(ds.rise) +
                   "ULL : ((" + new_v + " == ivl_rt::BIT4_0) ? " + std::to_string(ds.fall) +
                   "ULL : ((" + new_v + " == ivl_rt::BIT4_Z) ? " + std::to_string(ds.decay) +
                   "ULL : " + std::to_string(std::min({ds.rise, ds.fall, ds.decay})) + "ULL)))";
        }
        (void)old_v;
        return std::to_string(ds.rise) + "ULL";
    }
    // Dynamic delay expression (e.g., IVL_EX_SIGNAL)
    return "([&]() -> uint64_t { auto _d = " + emit_expr_vec4(ir, ds.rise_expr, -1) +
           "; return _d.has_xz() ? 0ULL : _d.to_u64(); })()";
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

    // 2. Automatic scope frame structs & inline 64-deep frame stacks
    for (const auto& sc : ir.scopes) {
        if (!sc.is_auto) continue;
        out.line("struct Frame_S%d {", sc.id);
        out.indent++;
        out.line("Frame_S%d* prev = nullptr;", sc.id);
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
        out.line("Frame_S%d* cur_S%d = nullptr;", sc.id, sc.id);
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
        out.line("f->prev = cur_S%d; cur_S%d = f;", sc.id, sc.id);
        out.indent--;
        out.line("}");
        out.line("void free_S%d() {", sc.id);
        out.indent++;
        out.line("Frame_S%d* f = cur_S%d; cur_S%d = f->prev;", sc.id, sc.id, sc.id);
        out.line("if (f->on_heap) delete f; else --frame_sp_S%d;", sc.id);
        out.indent--;
        out.line("}");
    }

    // 3. Canonical nexus storage & multi-driver slots & force/cassign fields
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
            if (nx.has_reg_driver) {
                init_fn = (nx.vtype == IVL_VT_BOOL) ? "zero" : "all_x";
            } else if (!nx.is_disjoint_part_pv && nx.drivers.size() == 1 && !nx.is_strength_aware &&
                       (nx.drivers[0].kind == DriverKind::LOGIC || nx.drivers[0].kind == DriverKind::LPM)) {
                init_fn = "all_x";
            }
            out.line("%s n%d = %s::%s();", vt.c_str(), nx.id, vt.c_str(), init_fn);
            if (nx.is_forced) {
                unsigned nw = (nx.width + 63) / 64;
                out.line("%s unf_%d = %s::%s();", vt.c_str(), nx.id, vt.c_str(), init_fn);
                out.line("%s fval_%d = %s::zero();", vt.c_str(), nx.id, vt.c_str());
                out.line("uint64_t fmask_%d[%u] = {};", nx.id, nw);
            }
        }
        if (nx.is_cassigned) {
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
            bool is_wired = (nx.stype == IVL_SIT_TRIAND || nx.stype == IVL_SIT_TRIOR);
            for (size_t d = 0; d < nx.drivers.size(); ++d) {
                if (is_wired) {
                    out.line("%s drv_%d_%zu = %s::all_z();", vec4_type(nx.width).c_str(), nx.id, d, vec4_type(nx.width).c_str());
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
        if (dn.is_scalar_1bit && !dn.is_strength) {
            out.line("ivl_rt::Inertial1 del_%d;", dn.id);
        } else if (dn.is_strength) {
            out.line("ivl_rt::InertialVec8<%u> del_%d;", nx.width, dn.id);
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

    // 9. Build dump var mapping (assign var_idx to non-local signals if ir.has_dumpvars)
    std::vector<int32_t> sig_to_dump_vid(ir.sigs.size(), -1);
    std::vector<int32_t> dump_sigs;
    if (ir.has_dumpvars) {
        for (const auto& s : ir.sigs) {
            if (s.is_local || s.is_array || s.is_auto || s.nex_id < 0) continue;
            if (ir.scopes[s.scope_id].is_auto) continue;
            ivl_scope_type_t st = ivl_scope_type(ir.scopes[s.scope_id].scope);
            if (st == IVL_SCT_FUNCTION || st == IVL_SCT_TASK) continue;
            sig_to_dump_vid[s.id] = int32_t(dump_sigs.size());
            dump_sigs.push_back(s.id);
        }
    }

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
            // Fire edge / anyedge events
            if (!opt.nex_events[nx.id].empty()) {
                if (!is_real) {
                    out.line("uint8_t _ob = (%s).bit0(), _nb = (%s).bit0();", old_expr, new_expr);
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
            }
            // Mark combinational fanout dirty
            for (int32_t tid : opt.nex_comb_fanout[nx.id]) {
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
        };

        out.line("%s void set_n%d(%s _nv) {", large_netlist ? "__attribute__((noinline))" : "inline", nx.id, ptype.c_str());
        out.indent++;
        if (nx.is_forced) {
            if (is_real) {
                out.line("unf_%d = _nv;", nx.id);
                out.line("double _eff = fmask_%d ? fval_%d : _nv;", nx.id, nx.id);
                out.line("if (ivl_rt::real_eeq(_eff, n%d)) return;", nx.id);
                out.line("double _ov = n%d; n%d = _eff;", nx.id, nx.id);
                emit_propagate("_ov", "_eff");
            } else {
                out.line("unf_%d = _nv;", nx.id);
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
                out.line("if (_nv.eeq(n%d)) return;", nx.id);
                out.line("auto _ov = n%d; n%d = _nv;", nx.id, nx.id);
                emit_propagate("_ov", "_nv");
            }
        }
        out.indent--;
        out.line("}");

        if (nx.is_forced && !is_real) {
            out.line("template <unsigned PW>");
            out.line("void force_n%d(const ivl_rt::Vec4<PW>& _fv, int64_t _off, bool _oxz) {", nx.id);
            out.indent++;
            out.line("if (_oxz) return;");
            out.line("ivl_rt::part_assign<PW>(fval_%d, _off, false, _fv);", nx.id);
            out.line("ivl_rt::set_force_mask_bits<%u>(fmask_%d, _off, PW, true);", nx.width, nx.id);
            out.line("auto _eff = ivl_rt::apply_force_mask(unf_%d, fval_%d, fmask_%d);", nx.id, nx.id, nx.id);
            out.line("if (_eff.eeq(n%d)) return;", nx.id);
            out.line("auto _ov = n%d; n%d = _eff;", nx.id, nx.id);
            emit_propagate("_ov", "_eff");
            out.indent--;
            out.line("}");

            out.line("void release_n%d(int64_t _off, unsigned _pw, bool _is_reg) {", nx.id);
            out.indent++;
            out.line("if (_is_reg) {");
            out.indent++;
            out.line("auto _cur = ivl_rt::apply_force_mask(unf_%d, fval_%d, fmask_%d);", nx.id, nx.id, nx.id);
            out.line("unf_%d = _cur;", nx.id);
            out.indent--;
            out.line("}");
            out.line("ivl_rt::set_force_mask_bits<%u>(fmask_%d, _off, _pw, false);", nx.width, nx.id);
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
        bool is_wired = (nx.stype == IVL_SIT_TRIAND || nx.stype == IVL_SIT_TRIOR);
        out.line("%s void eval_resolv_%d() {", large_netlist ? "__attribute__((noinline))" : "inline", nx.id);
        out.indent++;
        if (is_wired) {
            const char* fn = (nx.stype == IVL_SIT_TRIAND) ? "resolve_wand" : "resolve_wor";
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
                    out.line("_r = _r.resolve(drv_%d_%zu);", nx.id, d);
                }
            }
            if (nx.stype == IVL_SIT_TRI0) {
                out.line("_r = _r.apply_hiz_default(ivl_rt::make_scalar8(ivl_rt::BIT4_0, 5, 5));");
            } else if (nx.stype == IVL_SIT_TRI1) {
                out.line("_r = _r.apply_hiz_default(ivl_rt::make_scalar8(ivl_rt::BIT4_1, 5, 5));");
            }
            out.line("set_n%d(_r.reduce4());", nx.id);
        }
        out.indent--;
        out.line("}");
    }

    // 12. Emit delayed node eval_del_<did>() and commit_del_<did>()
    for (const auto& dn : opt.delayed_nodes) {
        const NexInfo& nx = ir.nexuses[dn.out_nex];
        bool is_wired = (nx.stype == IVL_SIT_TRIAND || nx.stype == IVL_SIT_TRIOR);

        // Compute commit callback
        out.line("%s static void commit_del_%d(void* _s, uint32_t, uint32_t _gen) {",
                 large_netlist ? "__attribute__((noinline))" : "", dn.id);
        out.indent++;
        out.line("Sim* self = static_cast<Sim*>(_s);");
        out.line("if (_gen != self->del_%d.gen) return;", dn.id);
        out.line("self->del_%d.active = 0;", dn.id);
        if (dn.is_scalar_1bit && !dn.is_strength) {
            if (dn.drv_slot >= 0) {
                out.line("self->drv_%d_%d = ivl_rt::Vec4<1>::from_bit4(self->del_%d.pending);", dn.out_nex, dn.drv_slot, dn.id);
                out.line("self->eval_resolv_%d();", dn.out_nex);
            } else {
                out.line("self->set_n%d(ivl_rt::Vec4<1>::from_bit4(self->del_%d.pending));", dn.out_nex, dn.id);
            }
        } else if (dn.is_strength) {
            if (dn.drv_slot >= 0) {
                out.line("self->drv_%d_%d = self->del_%d.pending;", dn.out_nex, dn.drv_slot, dn.id);
                out.line("self->eval_resolv_%d();", dn.out_nex);
            } else {
                out.line("self->set_n%d(self->del_%d.pending.reduce4());", dn.out_nex, dn.id);
            }
        } else {
            if (dn.drv_slot >= 0) {
                out.line("self->drv_%d_%d = self->del_%d.pending;", dn.out_nex, dn.drv_slot, dn.id);
                out.line("self->eval_resolv_%d();", dn.out_nex);
            } else {
                out.line("self->set_n%d(self->del_%d.pending);", dn.out_nex, dn.id);
            }
        }
        out.indent--;
        out.line("}");

        // Compute eval_del_<did>()
        out.line("%s void eval_del_%d() {", large_netlist ? "__attribute__((noinline))" : "", dn.id);
        out.indent++;
        std::string val_expr;
        if (dn.kind == DelayedKind::LOGIC) {
            const LogicInfo& l = ir.logics[dn.obj_id];
            val_expr = dn.is_strength ? emit_logic_vec8_expr(ir, opt, l) : emit_logic_vec4_expr(ir, opt, l);
        } else if (dn.kind == DelayedKind::LPM) {
            const LpmInfo& lp = ir.lpms[dn.obj_id];
            std::string e4 = emit_lpm_expr(ir, opt, lp);
            val_expr = dn.is_strength
                ? ("ivl_rt::Vec8<" + std::to_string(nx.width) + ">::from_vec4(" + e4 + ", " +
                   std::to_string(lp.str0) + ", " + std::to_string(lp.str1) + ")")
                : e4;
        } else {
            const ConstInfo& c = ir.consts[dn.obj_id];
            std::string e4 = vec4_lit_from_bits(ivl_const_bits(c.con), ivl_const_width(c.con));
            val_expr = dn.is_strength
                ? ("ivl_rt::Vec8<" + std::to_string(nx.width) + ">::from_vec4(" + e4 + ", " +
                   std::to_string(c.str0) + ", " + std::to_string(c.str1) + ")")
                : e4;
        }

        if (dn.is_scalar_1bit && !dn.is_strength) {
            out.line("uint8_t _nv = (%s).bit0();", val_expr.c_str());
            std::string cur_e = (dn.drv_slot >= 0)
                ? ("drv_" + std::to_string(dn.out_nex) + "_" + std::to_string(dn.drv_slot) + ".bit0()")
                : ("n" + std::to_string(dn.out_nex) + ".bit0()");
            out.line("uint8_t _cv = %s;", cur_e.c_str());
            out.line("if (_nv == _cv) { del_%d.gen++; del_%d.active = 0; return; }", dn.id, dn.id);
            out.line("if (del_%d.active && _nv == del_%d.pending) return;", dn.id, dn.id);
            std::string d_expr = emit_delay_select_expr(ir, dn.delay, "_cv", "_nv", true);
            out.line("uint64_t _d = %s;", d_expr.c_str());
            std::string z_act = (dn.drv_slot >= 0)
                ? ("drv_" + std::to_string(dn.out_nex) + "_" + std::to_string(dn.drv_slot) +
                   " = ivl_rt::Vec4<1>::from_bit4(_nv); eval_resolv_" + std::to_string(dn.out_nex) + "()")
                : ("set_n" + std::to_string(dn.out_nex) + "(ivl_rt::Vec4<1>::from_bit4(_nv))");
            out.line("if (_d == 0) { del_%d.gen++; del_%d.active = 0; %s; return; }",
                     dn.id, dn.id, z_act.c_str());
            out.line("uint32_t _g = ++del_%d.gen; del_%d.pending = _nv; del_%d.active = 1;", dn.id, dn.id, dn.id);
            out.line("sched.schedule_at(_d, commit_del_%d, 0, _g, ivl_rt::REG_ACTIVE);", dn.id);
        } else {
            out.line("auto _nv = %s;", val_expr.c_str());
            if (dn.drv_slot >= 0) {
                std::string cur_e = "drv_" + std::to_string(dn.out_nex) + "_" + std::to_string(dn.drv_slot);
                out.line("if (_nv.eeq(%s)) { del_%d.gen++; del_%d.active = 0; return; }", cur_e.c_str(), dn.id, dn.id);
            } else if (dn.is_strength) {
                out.line("if (_nv.reduce4().eeq(n%d)) { del_%d.gen++; del_%d.active = 0; return; }", dn.out_nex, dn.id, dn.id);
            } else {
                out.line("if (_nv.eeq(n%d)) { del_%d.gen++; del_%d.active = 0; return; }", dn.out_nex, dn.id, dn.id);
            }
            out.line("if (del_%d.active && _nv.eeq(del_%d.pending)) return;", dn.id, dn.id);
            std::string d_expr;
            if (dn.is_scalar_1bit && dn.is_strength) {
                out.line("uint8_t _nb4 = ivl_rt::scalar8_to_bit4(_nv.s[0]);");
                d_expr = emit_delay_select_expr(ir, dn.delay, "_nb4", "_nb4", true);
            } else {
                d_expr = emit_delay_select_expr(ir, dn.delay, "_nv", "_nv", false);
            }
            out.line("uint64_t _d = %s;", d_expr.c_str());
            std::string z_act = (dn.drv_slot >= 0)
                ? ("drv_" + std::to_string(dn.out_nex) + "_" + std::to_string(dn.drv_slot) +
                   " = _nv; eval_resolv_" + std::to_string(dn.out_nex) + "()")
                : (dn.is_strength
                       ? ("set_n" + std::to_string(dn.out_nex) + "(_nv.reduce4())")
                       : ("set_n" + std::to_string(dn.out_nex) + "(_nv)"));
            out.line("if (_d == 0) { del_%d.gen++; del_%d.active = 0; %s; return; }",
                     dn.id, dn.id, z_act.c_str());
            out.line("uint32_t _g = ++del_%d.gen; del_%d.pending = _nv; del_%d.active = 1;", dn.id, dn.id, dn.id);
            out.line("sched.schedule_at(_d, commit_del_%d, 0, _g, ivl_rt::REG_ACTIVE);", dn.id);
        }
        (void)is_wired;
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
            out.line("  {ivl_rt::Gate1Op(%u), %u, %u, %u, %u, %u, %u, %d, %uU, {%uU,%uU,%uU,%uU}, %lluULL, %lluULL, %lluULL},",
                     unsigned(g.op), unsigned(g.n_in), unsigned(g.str0), unsigned(g.str1),
                     unsigned(g.is_strength), unsigned(g.is_uniform), unsigned(g.drv_slot),
                     g.resolv_idx, g.out_wire, g.in[0], g.in[1], g.in[2], g.in[3],
                     static_cast<unsigned long long>(g.d_rise),
                     static_cast<unsigned long long>(g.d_fall),
                     static_cast<unsigned long long>(g.d_decay));
        }
        out.line("};");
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
        out.line("fg1.init(kGates, %zuU, %s, %zuU, %zuU, kFanOff, %s, kWireBridge, %zuU, kInitB1, %s, fg1_commit_cb, fg1_sweep_cb, fg1_bridge_cb);",
                 opt.fg1_gates.size(),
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
                bool is_wired = (onx.stype == IVL_SIT_TRIAND || onx.stype == IVL_SIT_TRIOR);
                if (cn.drv_slot >= 0) {
                    std::string expr = is_wired ? emit_logic_vec4_expr(ir, opt, l) : emit_logic_vec8_expr(ir, opt, l);
                    out.line("drv_%d_%d = %s;", cn.out_nex, cn.drv_slot, expr.c_str());
                    if (opt.nex_resolv_topo[cn.out_nex] >= 0) {
                        out.line("mark_comb_dirty(%d);", opt.nex_resolv_topo[cn.out_nex]);
                    }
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
                    bool is_wired = (onx.stype == IVL_SIT_TRIAND || onx.stype == IVL_SIT_TRIOR);
                    std::string expr = emit_lpm_expr(ir, opt, lp);
                    if (cn.drv_slot >= 0) {
                        if (is_wired) {
                            out.line("drv_%d_%d = %s;", cn.out_nex, cn.drv_slot, expr.c_str());
                        } else {
                            out.line("drv_%d_%d = ivl_rt::Vec8<%u>::from_vec4(%s, %u, %u);",
                                     cn.out_nex, cn.drv_slot, onx.width, expr.c_str(), lp.str0, lp.str1);
                        }
                        if (opt.nex_resolv_topo[cn.out_nex] >= 0) {
                            out.line("mark_comb_dirty(%d);", opt.nex_resolv_topo[cn.out_nex]);
                        }
                    } else {
                        out.line("set_n%d(%s);", cn.out_nex, expr.c_str());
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

    const size_t DCHUNK = 512;
    size_t ndchunks = (ndel + DCHUNK - 1) / DCHUNK;
    for (size_t ch = 0; ch < ndchunks; ++ch) {
        size_t lo = ch * DCHUNK;
        size_t hi = std::min(ndel, lo + DCHUNK);
        out.line("__attribute__((noinline)) void del_chunk_%zu(uint32_t _did) {", ch);
        out.indent++;
        out.line("switch (_did) {");
        for (size_t d = lo; d < hi; ++d) {
            out.line("case %zu: eval_del_%zu(); break;", d, d);
        }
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
    if (ir.has_dumpvars) {
        for (size_t i = 0; i < dump_sigs.size(); ++i) {
            const SignalInfo& s = ir.sigs[dump_sigs[i]];
            if (s.is_real) {
                out.line("static void dump_v_%zu(void* _s, ivl_rt::WaveDumper& _d, uint32_t _id) { _d.emit_real(_id, static_cast<Sim*>(_s)->n%d); }",
                         i, s.nex_id);
            } else {
                out.line("static void dump_v_%zu(void* _s, ivl_rt::WaveDumper& _d, uint32_t _id) { _d.emit_vec4(_id, static_cast<Sim*>(_s)->%s); }",
                         i, nex_read_expr(ir, s.nex_id).c_str());
            }
        }
        out.line("static void postponed_dump_cb(void* _s, uint64_t _t) { static_cast<Sim*>(_s)->dumper.flush_rosync(_s, _t); }");
        out.line("void init_wave_meta() {");
        out.indent++;
        out.line("dumper.time_precision = %d;", ir.time_precision);
        out.line("dumper.scopes.reserve(%zu);", ir.scopes.size());
        for (const auto& sc : ir.scopes) {
            uint8_t sk = 0;
            switch (ivl_scope_type(sc.scope)) {
                case IVL_SCT_TASK: sk = 1; break;
                case IVL_SCT_FUNCTION: sk = 2; break;
                case IVL_SCT_BEGIN: sk = 3; break;
                case IVL_SCT_FORK: sk = 4; break;
                default: sk = 0; break;
            }
            out.line("dumper.scopes.push_back({\"%s\", %d, %u});",
                     escape_c_string(ivl_scope_basename(sc.scope)).c_str(), sc.parent_id, sk);
        }
        out.line("dumper.vars.reserve(%zu);", dump_sigs.size());
        std::unordered_map<int32_t, int32_t> nex_first_dump_vid;
        for (size_t i = 0; i < dump_sigs.size(); ++i) {
            const SignalInfo& s = ir.sigs[dump_sigs[i]];
            uint8_t vk = s.is_real ? 3 : (ivl_signal_integer(s.sig) ? 2 : (s.is_reg ? 1 : 0));
            int msb = (ivl_signal_packed_dimensions(s.sig) > 0) ? ivl_signal_packed_msb(s.sig, 0) : int(s.width) - 1;
            int lsb = (ivl_signal_packed_dimensions(s.sig) > 0) ? ivl_signal_packed_lsb(s.sig, 0) : 0;
            int32_t alias_of = -1;
            if (s.nex_id >= 0) {
                auto it = nex_first_dump_vid.find(s.nex_id);
                if (it == nex_first_dump_vid.end()) {
                    nex_first_dump_vid[s.nex_id] = int32_t(i);
                } else {
                    alias_of = it->second;
                }
            }
            out.line("dumper.vars.push_back({\"%s\", %d, %u, %d, %d, %u, dump_v_%zu, %d});",
                     escape_c_string(ivl_signal_basename(s.sig)).c_str(), s.scope_id, s.width, msb, lsb, vk, i, alias_of);
        }
        out.line("dumper.var_flags.assign(%zu, 0);", dump_sigs.size());
        out.line("sched.postponed_hook = postponed_dump_cb;");
        out.indent--;
        out.line("}");
    } else {
        out.line("void init_wave_meta() {}");
    }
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
