#include "cone_opt.h"

#include <algorithm>
#include <climits>
#include <functional>
#include <queue>

namespace tgt_cpp {

namespace {

static constexpr uint32_t FG1_CONST_0_VAL = 0xFFFFFFFCU;
static constexpr uint32_t FG1_CONST_1_VAL = 0xFFFFFFFDU;
static constexpr uint32_t FG1_CONST_Z_VAL = 0xFFFFFFFEU;
static constexpr uint32_t FG1_CONST_X_VAL = 0xFFFFFFFFU;

static constexpr uint8_t B4_0 = 0;
static constexpr uint8_t B4_1 = 1;
static constexpr uint8_t B4_Z = 2;
static constexpr uint8_t B4_X = 3;

static uint8_t make_s8(uint8_t bit4, uint8_t str0, uint8_t str1) {
    if (str0 == 0 && str1 == 0) return 0x00;
    switch (bit4) {
        case B4_0: return str0 ? uint8_t(str0 | (str0 << 4)) : 0x00;
        case B4_1: return str1 ? uint8_t(str1 | (str1 << 4) | 0x88) : 0x00;
        case B4_X: return uint8_t(str0 | (str1 << 4) | 0x80);
        default:   return 0x00;
    }
}

static uint8_t char_to_b4(char c) {
    if (c == '0') return B4_0;
    if (c == '1') return B4_1;
    if (c == 'z' || c == 'Z') return B4_Z;
    return B4_X;
}

static void add_unique(std::vector<int32_t>& vec, int32_t v) {
    if (v < 0) return;
    if (std::find(vec.begin(), vec.end(), v) == vec.end()) {
        vec.push_back(v);
    }
}

static bool logic_fg1_op(ivl_logic_t lt, uint8_t& op_out) {
    switch (lt) {
        case IVL_LO_BUF:    op_out = 0; return true;
        case IVL_LO_BUFZ:
        case IVL_LO_BUFT:   op_out = 1; return true;
        case IVL_LO_NOT:    op_out = 2; return true;
        case IVL_LO_AND:    op_out = 3; return true;
        case IVL_LO_NAND:   op_out = 4; return true;
        case IVL_LO_OR:     op_out = 5; return true;
        case IVL_LO_NOR:    op_out = 6; return true;
        case IVL_LO_XOR:    op_out = 7; return true;
        case IVL_LO_XNOR:   op_out = 8; return true;
        case IVL_LO_BUFIF0: op_out = 9; return true;
        case IVL_LO_BUFIF1: op_out = 10; return true;
        case IVL_LO_NOTIF0: op_out = 11; return true;
        case IVL_LO_NOTIF1: op_out = 12; return true;
        default: return false;
    }
}

static bool is_eligible_fg1_logic(const DesignIR& ir, const LogicInfo& l, uint8_t& op_out) {
    if (l.elided || l.out_nex < 0 || !l.delay.has_delay || !l.delay.is_const) return false;
    const NexInfo& onx = ir.nexuses[l.out_nex];
    if (onx.width != 1 || onx.vtype == IVL_VT_REAL || onx.is_forced || onx.is_cassigned || onx.is_dead) {
        return false;
    }
    if (l.in_nex.empty() || l.in_nex.size() > 4) return false;
    if (!logic_fg1_op(ivl_logic_type(l.log), op_out)) return false;
    if (op_out >= 9 && l.in_nex.size() != 2) return false;
    for (int32_t inx : l.in_nex) {
        if (inx >= 0 && (ir.nexuses[inx].width != 1 || ir.nexuses[inx].vtype == IVL_VT_REAL)) {
            return false;
        }
    }
    return true;
}

static bool is_inlineable_comb_op(const DesignIR& ir, const CombNode& cn) {
    if (cn.kind == CombKind::LOGIC) {
        ivl_logic_t lt = ivl_logic_type(ir.logics[cn.obj_id].log);
        switch (lt) {
            case IVL_LO_BUFIF0: case IVL_LO_BUFIF1:
            case IVL_LO_NOTIF0: case IVL_LO_NOTIF1:
            case IVL_LO_PULLUP: case IVL_LO_PULLDOWN:
                return false;
            default:
                return true;
        }
    }
    if (cn.kind == CombKind::LPM) {
        const LpmInfo& lp = ir.lpms[cn.obj_id];
        ivl_lpm_type_t lt = ivl_lpm_type(lp.lpm);
        switch (lt) {
            case IVL_LPM_ADD: case IVL_LPM_SUB: case IVL_LPM_MULT:
            case IVL_LPM_SHIFTL: case IVL_LPM_SHIFTR:
            case IVL_LPM_CONCAT: case IVL_LPM_SIGN_EXT:
            case IVL_LPM_RE_AND: case IVL_LPM_RE_OR: case IVL_LPM_RE_XOR:
            case IVL_LPM_RE_NAND: case IVL_LPM_RE_NOR: case IVL_LPM_RE_XNOR:
            case IVL_LPM_CMP_EQ: case IVL_LPM_CMP_NE:
            case IVL_LPM_CMP_EEQ: case IVL_LPM_CMP_NEE:
            case IVL_LPM_CMP_EQX: case IVL_LPM_CMP_EQZ:
            case IVL_LPM_CMP_WEQ: case IVL_LPM_CMP_WNE:
            case IVL_LPM_CMP_GT: case IVL_LPM_CMP_GE:
                return true;
            case IVL_LPM_PART_VP:
                return lp.in_nex.size() == 1;
            case IVL_LPM_MUX:
                return ivl_lpm_size(lp.lpm) == 2 && lp.sel_nex >= 0 && ir.nexuses[lp.sel_nex].width == 1;
            default:
                return false;
        }
    }
    return false;
}

static int count_raw_pin_uses(const DesignIR& ir, const CombNode& consumer, int32_t target_nex) {
    int cnt = 0;
    if (consumer.kind == CombKind::LOGIC) {
        for (int32_t x : ir.logics[consumer.obj_id].in_nex) {
            if (x == target_nex) cnt++;
        }
        return cnt;
    }
    if (consumer.kind == CombKind::LPM || consumer.kind == CombKind::LATCH) {
        const LpmInfo& lp = ir.lpms[consumer.obj_id];
        for (int32_t x : lp.in_nex) if (x == target_nex) cnt++;
        if (lp.sel_nex == target_nex) cnt++;
        if (lp.en_nex == target_nex) cnt++;
        return cnt;
    }
    // Never inline into RESOLV (RESOLV reads drv_* slots)
    return 2;
}

} // namespace

void ConeOpt::build(DesignIR& ir) {
    const size_t nnex = ir.nexuses.size();
    nex_resolv_topo.assign(nnex, -1);
    nex_comb_fanout.assign(nnex, {});
    nex_delayed_fanout.assign(nnex, {});
    nex_events.assign(nnex, {});
    nex_dyn_links.assign(nnex, {});
    nex_ff_clk.assign(nnex, {});
    nex_ff_async.assign(nnex, {});
    arr_comb_fanout.assign(ir.sigs.size(), {});
    logic_in_fg1.assign(ir.logics.size(), false);
    nex_resolv_in_fg1.assign(nnex, false);

    // -----------------------------------------------------------------------
    // 0. FastGate1Engine lowering for 1-bit constant-delay gates & resolvers
    // -----------------------------------------------------------------------
    auto get_or_add_fg1_wire = [&](int32_t nex_id) -> uint32_t {
        NexInfo& nx = ir.nexuses[nex_id];
        if (nx.fg1_wire >= 0) return uint32_t(nx.fg1_wire);
        uint32_t w = uint32_t(fg1_wire_nex.size());
        nx.fg1_wire = int32_t(w);
        fg1_wire_nex.push_back(uint32_t(nex_id));
        return w;
    };

    auto encode_fg1_in = [&](int32_t nex_id) -> uint32_t {
        if (nex_id < 0) return FG1_CONST_Z_VAL;
        const NexInfo& nx = ir.nexuses[nex_id];
        if (nx.is_const && nx.const_id >= 0) {
            const ConstInfo& ci = ir.consts[nx.const_id];
            const char* bits = ivl_const_bits(ci.con);
            uint8_t b = (bits && ivl_const_width(ci.con) > 0) ? char_to_b4(bits[0]) : B4_X;
            if (b == B4_0) return FG1_CONST_0_VAL;
            if (b == B4_1) return FG1_CONST_1_VAL;
            if (b == B4_Z) return FG1_CONST_Z_VAL;
            return FG1_CONST_X_VAL;
        }
        return get_or_add_fg1_wire(nex_id);
    };

    // Pass 0a: Identify eligible multi-driver / TRI0 / TRI1 1-bit resolvers and single-driver 1-bit gates
    std::vector<int32_t> fg1_gate_logic_ids;
    for (size_t i = 0; i < nnex; ++i) {
        NexInfo& nx = ir.nexuses[i];
        if (nx.canon_id != int32_t(i) || nx.is_const || nx.is_dead || nx.is_disjoint_part_pv) continue;
        if (nx.width != 1 || nx.vtype == IVL_VT_REAL || nx.is_forced || nx.is_cassigned) continue;

        bool needs_resolv = (nx.drivers.size() > 1) ||
                            (nx.stype == IVL_SIT_TRI0 || nx.stype == IVL_SIT_TRI1);
        if (needs_resolv) {
            bool all_ok = true;
            bool has_logic = false;
            for (const auto& dr : nx.drivers) {
                if (dr.kind == DriverKind::LOGIC) {
                    uint8_t op = 0;
                    if (!is_eligible_fg1_logic(ir, ir.logics[dr.obj_id], op)) {
                        all_ok = false;
                        break;
                    }
                    has_logic = true;
                } else if (dr.kind == DriverKind::CONST) {
                    if (ir.consts[dr.obj_id].delay.has_delay) {
                        all_ok = false;
                        break;
                    }
                } else if (dr.kind == DriverKind::PULLUP || dr.kind == DriverKind::PULLDOWN) {
                    // eligible
                } else {
                    all_ok = false;
                    break;
                }
            }
            if (!all_ok || !has_logic) continue;

            uint32_t w = get_or_add_fg1_wire(nx.id);
            nx.fg1_driven = true;
            nex_resolv_in_fg1[nx.id] = true;

            int32_t ridx = int32_t(fg1_resolv.size());
            Fg1ResolvIR rdesc;
            rdesc.wire = w;
            rdesc.drv_off = uint32_t(fg1_init_drv_s8.size());
            rdesc.drv_cnt = uint16_t(nx.drivers.size());
            rdesc.is_wired = (nx.stype == IVL_SIT_TRIAND) ? 1 : ((nx.stype == IVL_SIT_TRIOR) ? 2 : 0);
            rdesc.hiz_default = (nx.stype == IVL_SIT_TRI0) ? make_s8(B4_0, 5, 5)
                              : (nx.stype == IVL_SIT_TRI1) ? make_s8(B4_1, 5, 5) : 0x00;
            fg1_resolv.push_back(rdesc);

            for (size_t d = 0; d < nx.drivers.size(); ++d) {
                const DriverRef& dr = nx.drivers[d];
                if (dr.kind == DriverKind::LOGIC) {
                    fg1_init_drv_s8.push_back(rdesc.is_wired ? B4_Z : 0x00);
                    const LogicInfo& l = ir.logics[dr.obj_id];
                    logic_in_fg1[l.id] = true;
                    uint8_t op = 0;
                    logic_fg1_op(ivl_logic_type(l.log), op);
                    Fg1GateIR g;
                    g.op = op;
                    g.n_in = uint8_t(l.in_nex.size());
                    g.str0 = l.str0;
                    g.str1 = l.str1;
                    g.is_strength = (rdesc.is_wired == 0) ? 1 : 0;
                    g.is_uniform = l.delay.is_uniform() ? 1 : 0;
                    g.drv_slot = uint16_t(d);
                    g.resolv_idx = ridx;
                    g.out_wire = w;
                    g.d_rise = l.delay.rise;
                    g.d_fall = l.delay.fall;
                    g.d_decay = l.delay.decay;
                    fg1_gates.push_back(g);
                    fg1_gate_logic_ids.push_back(l.id);
                } else if (dr.kind == DriverKind::CONST) {
                    const ConstInfo& ci = ir.consts[dr.obj_id];
                    const char* bits = ivl_const_bits(ci.con);
                    uint8_t b4 = (bits && ivl_const_width(ci.con) > 0) ? char_to_b4(bits[0]) : B4_X;
                    fg1_init_drv_s8.push_back(rdesc.is_wired ? b4 : make_s8(b4, ci.str0, ci.str1));
                } else if (dr.kind == DriverKind::PULLUP) {
                    const LogicInfo& l = ir.logics[dr.obj_id];
                    fg1_init_drv_s8.push_back(rdesc.is_wired ? B4_1 : make_s8(B4_1, l.str0, l.str1));
                } else if (dr.kind == DriverKind::PULLDOWN) {
                    const LogicInfo& l = ir.logics[dr.obj_id];
                    fg1_init_drv_s8.push_back(rdesc.is_wired ? B4_0 : make_s8(B4_0, l.str0, l.str1));
                }
            }
        } else if (nx.drivers.size() == 1 && nx.stype == IVL_SIT_TRI &&
                   nx.drivers[0].kind == DriverKind::LOGIC) {
            const LogicInfo& l = ir.logics[nx.drivers[0].obj_id];
            uint8_t op = 0;
            if (!is_eligible_fg1_logic(ir, l, op)) continue;
            uint32_t w = get_or_add_fg1_wire(nx.id);
            nx.fg1_driven = true;
            logic_in_fg1[l.id] = true;

            Fg1GateIR g;
            g.op = op;
            g.n_in = uint8_t(l.in_nex.size());
            g.str0 = l.str0;
            g.str1 = l.str1;
            g.is_strength = nx.is_strength_aware ? 1 : 0;
            g.is_uniform = l.delay.is_uniform() ? 1 : 0;
            g.drv_slot = 0;
            g.resolv_idx = -1;
            g.out_wire = w;
            g.d_rise = l.delay.rise;
            g.d_fall = l.delay.fall;
            g.d_decay = l.delay.decay;
            fg1_gates.push_back(g);
            fg1_gate_logic_ids.push_back(l.id);
        }
    }

    // Pass 0b: Encode gate inputs & build CSR fanout
    for (size_t gi = 0; gi < fg1_gates.size(); ++gi) {
        const LogicInfo& l = ir.logics[fg1_gate_logic_ids[gi]];
        for (size_t k = 0; k < l.in_nex.size(); ++k) {
            fg1_gates[gi].in[k] = encode_fg1_in(l.in_nex[k]);
        }
    }

    const size_t n_fg1_wires = fg1_wire_nex.size();
    fg1_init_b1.resize(n_fg1_wires, B4_X);
    for (size_t w = 0; w < n_fg1_wires; ++w) {
        const NexInfo& nx = ir.nexuses[fg1_wire_nex[w]];
        if (nx.fg1_driven) {
            fg1_init_b1[w] = (nx.is_strength_aware || nex_resolv_in_fg1[nx.id]) ? B4_Z : B4_X;
        } else {
            fg1_init_b1[w] = B4_X;
        }
    }

    std::vector<std::vector<uint32_t>> wire_fans(n_fg1_wires);
    for (size_t gi = 0; gi < fg1_gates.size(); ++gi) {
        for (uint8_t k = 0; k < fg1_gates[gi].n_in; ++k) {
            uint32_t iw = fg1_gates[gi].in[k];
            if (iw < FG1_CONST_0_VAL) {
                auto& wf = wire_fans[iw];
                if (wf.empty() || wf.back() != uint32_t(gi)) {
                    wf.push_back(uint32_t(gi));
                }
            }
        }
    }
    fg1_fan_off.resize(n_fg1_wires + 1, 0);
    for (size_t w = 0; w < n_fg1_wires; ++w) {
        fg1_fan_off[w] = uint32_t(fg1_fan_gates.size());
        for (uint32_t gi : wire_fans[w]) fg1_fan_gates.push_back(gi);
    }
    fg1_fan_off[n_fg1_wires] = uint32_t(fg1_fan_gates.size());

    // Helper: find driver slot index on a multi-driver/strength nexus (-1 if single direct driver or disjoint PART_PV)
    auto find_drv_slot = [&](int32_t out_nex, DriverKind dk, int32_t obj_id) -> int32_t {
        if (out_nex < 0) return -1;
        const NexInfo& nx = ir.nexuses[out_nex];
        if (nx.is_disjoint_part_pv) return -1;
        bool needs_resolv = (nx.drivers.size() > 1) ||
                            (nx.stype == IVL_SIT_TRI0 || nx.stype == IVL_SIT_TRI1);
        if (!needs_resolv) return -1;
        for (size_t i = 0; i < nx.drivers.size(); ++i) {
            if (nx.drivers[i].kind == dk && nx.drivers[i].obj_id == obj_id) {
                return int32_t(i);
            }
        }
        return -1;
    };

    std::vector<CombNode> raw_comb;

    // 1. Collect Logic nodes (skip elided and fg1-lowered)
    for (const auto& l : ir.logics) {
        if (l.elided || l.out_nex < 0 || logic_in_fg1[l.id]) continue;
        ivl_logic_t lt = ivl_logic_type(l.log);
        if (lt == IVL_LO_PULLUP || lt == IVL_LO_PULLDOWN) continue;

        int32_t slot = find_drv_slot(l.out_nex, DriverKind::LOGIC, l.id);
        if (l.delay.has_delay) {
            DelayedNode dn;
            dn.id = int32_t(delayed_nodes.size());
            dn.kind = DelayedKind::LOGIC;
            dn.obj_id = l.id;
            dn.out_nex = l.out_nex;
            dn.drv_slot = slot;
            dn.delay = l.delay;
            dn.is_scalar_1bit = (ir.nexuses[l.out_nex].width == 1);
            dn.is_strength = ir.nexuses[l.out_nex].is_strength_aware &&
                             ir.nexuses[l.out_nex].stype != IVL_SIT_TRIAND &&
                             ir.nexuses[l.out_nex].stype != IVL_SIT_TRIOR;
            for (int32_t inx : l.in_nex) add_unique(dn.in_nex, inx);
            delayed_nodes.push_back(std::move(dn));
        } else {
            CombNode cn;
            cn.kind = CombKind::LOGIC;
            cn.obj_id = l.id;
            cn.out_nex = l.out_nex;
            cn.drv_slot = slot;
            for (int32_t inx : l.in_nex) add_unique(cn.in_nex, inx);
            raw_comb.push_back(std::move(cn));
        }
    }

    // Helper: collect non-port static signal nexuses read inside a function body (for IVL_LPM_UFUNC)
    std::function<void(ivl_expr_t, ivl_scope_t, std::vector<int32_t>&)> scan_ufunc_expr;
    std::function<void(ivl_statement_t, ivl_scope_t, std::vector<int32_t>&)> scan_ufunc_stmt;
    auto add_sig_deps = [&](ivl_signal_t sig, ivl_scope_t fsc, std::vector<int32_t>& deps) {
        if (!sig) return;
        for (unsigned p = 0; p < ivl_scope_ports(fsc); ++p) {
            if (ivl_scope_port(fsc, p) == sig) return;
        }
        int32_t sid = ir.sig_id_of(sig);
        if (sid < 0) return;
        const SignalInfo& s = ir.sigs[sid];
        if (s.is_auto) return;
        if (!s.word_nex_ids.empty()) {
            for (int32_t wn : s.word_nex_ids) add_unique(deps, wn);
        } else {
            add_unique(deps, s.nex_id);
        }
    };
    scan_ufunc_expr = [&](ivl_expr_t ex, ivl_scope_t fsc, std::vector<int32_t>& deps) {
        if (!ex) return;
        switch (ivl_expr_type(ex)) {
            case IVL_EX_SIGNAL:
                add_sig_deps(ivl_expr_signal(ex), fsc, deps);
                scan_ufunc_expr(ivl_expr_oper1(ex), fsc, deps);
                break;
            case IVL_EX_BINARY:
                scan_ufunc_expr(ivl_expr_oper1(ex), fsc, deps);
                scan_ufunc_expr(ivl_expr_oper2(ex), fsc, deps);
                break;
            case IVL_EX_UNARY:
                scan_ufunc_expr(ivl_expr_oper1(ex), fsc, deps);
                break;
            case IVL_EX_TERNARY:
                scan_ufunc_expr(ivl_expr_oper1(ex), fsc, deps);
                scan_ufunc_expr(ivl_expr_oper2(ex), fsc, deps);
                scan_ufunc_expr(ivl_expr_oper3(ex), fsc, deps);
                break;
            case IVL_EX_SELECT:
                scan_ufunc_expr(ivl_expr_oper1(ex), fsc, deps);
                scan_ufunc_expr(ivl_expr_oper2(ex), fsc, deps);
                break;
            case IVL_EX_CONCAT:
            case IVL_EX_UFUNC:
            case IVL_EX_SFUNC:
                for (unsigned i = 0; i < ivl_expr_parms(ex); ++i) scan_ufunc_expr(ivl_expr_parm(ex, i), fsc, deps);
                break;
            default: break;
        }
    };
    scan_ufunc_stmt = [&](ivl_statement_t st, ivl_scope_t fsc, std::vector<int32_t>& deps) {
        if (!st) return;
        switch (ivl_statement_type(st)) {
            case IVL_ST_ASSIGN:
            case IVL_ST_ASSIGN_NB:
                scan_ufunc_expr(ivl_stmt_rval(st), fsc, deps);
                for (unsigned i = 0; i < ivl_stmt_lvals(st); ++i) {
                    ivl_lval_t lv = ivl_stmt_lval(st, i);
                    scan_ufunc_expr(ivl_lval_part_off(lv), fsc, deps);
                    scan_ufunc_expr(ivl_lval_idx(lv), fsc, deps);
                }
                break;
            case IVL_ST_BLOCK:
                for (unsigned i = 0; i < ivl_stmt_block_count(st); ++i)
                    scan_ufunc_stmt(ivl_stmt_block_stmt(st, i), fsc, deps);
                break;
            case IVL_ST_CONDIT:
                scan_ufunc_expr(ivl_stmt_cond_expr(st), fsc, deps);
                scan_ufunc_stmt(ivl_stmt_cond_true(st), fsc, deps);
                scan_ufunc_stmt(ivl_stmt_cond_false(st), fsc, deps);
                break;
            case IVL_ST_CASE: case IVL_ST_CASEX: case IVL_ST_CASEZ: case IVL_ST_CASER:
                scan_ufunc_expr(ivl_stmt_cond_expr(st), fsc, deps);
                for (unsigned i = 0; i < ivl_stmt_case_count(st); ++i) {
                    scan_ufunc_expr(ivl_stmt_case_expr(st, i), fsc, deps);
                    scan_ufunc_stmt(ivl_stmt_case_stmt(st, i), fsc, deps);
                }
                break;
            case IVL_ST_FORLOOP:
                scan_ufunc_stmt(ivl_stmt_init_stmt(st), fsc, deps);
                scan_ufunc_expr(ivl_stmt_cond_expr(st), fsc, deps);
                scan_ufunc_stmt(ivl_stmt_sub_stmt(st), fsc, deps);
                scan_ufunc_stmt(ivl_stmt_step_stmt(st), fsc, deps);
                break;
            case IVL_ST_WHILE: case IVL_ST_DO_WHILE: case IVL_ST_REPEAT:
                scan_ufunc_expr(ivl_stmt_cond_expr(st), fsc, deps);
                scan_ufunc_stmt(ivl_stmt_sub_stmt(st), fsc, deps);
                break;
            case IVL_ST_FOREVER:
                scan_ufunc_stmt(ivl_stmt_sub_stmt(st), fsc, deps);
                break;
            default: break;
        }
    };

    // 2. Collect LPM nodes (skip elided)
    for (const auto& lp : ir.lpms) {
        if (lp.elided || lp.out_nex < 0) continue;
        ivl_lpm_type_t lt = ivl_lpm_type(lp.lpm);
        if (lt == IVL_LPM_FF) {
            ff_lpms.push_back(lp.id);
            if (lp.clk_nex >= 0) add_unique(nex_ff_clk[lp.clk_nex], lp.id);
            if (lp.aclr_nex >= 0) add_unique(nex_ff_async[lp.aclr_nex], lp.id);
            if (lp.aset_nex >= 0) add_unique(nex_ff_async[lp.aset_nex], lp.id);
            continue;
        }
        auto add_extra_lpm_deps = [&](std::vector<int32_t>& deps) {
            if (lt == IVL_LPM_ARRAY && lp.array_sig_id >= 0) {
                const SignalInfo& arr = ir.sigs[lp.array_sig_id];
                for (int32_t wn : arr.word_nex_ids) add_unique(deps, wn);
            } else if (lt == IVL_LPM_UFUNC) {
                ivl_scope_t fsc = ivl_lpm_define(lp.lpm);
                if (fsc) scan_ufunc_stmt(ivl_scope_def(fsc), fsc, deps);
            }
        };
        int32_t slot = find_drv_slot(lp.out_nex, DriverKind::LPM, lp.id);
        if (lp.delay.has_delay) {
            DelayedNode dn;
            dn.id = int32_t(delayed_nodes.size());
            dn.kind = DelayedKind::LPM;
            dn.obj_id = lp.id;
            dn.out_nex = lp.out_nex;
            dn.drv_slot = slot;
            dn.delay = lp.delay;
            dn.is_scalar_1bit = (ir.nexuses[lp.out_nex].width == 1);
            dn.is_strength = ir.nexuses[lp.out_nex].is_strength_aware &&
                             ir.nexuses[lp.out_nex].stype != IVL_SIT_TRIAND &&
                             ir.nexuses[lp.out_nex].stype != IVL_SIT_TRIOR;
            for (int32_t inx : lp.in_nex) add_unique(dn.in_nex, inx);
            add_unique(dn.in_nex, lp.sel_nex);
            add_extra_lpm_deps(dn.in_nex);
            delayed_nodes.push_back(std::move(dn));
        } else {
            CombNode cn;
            cn.kind = (lt == IVL_LPM_LATCH) ? CombKind::LATCH : CombKind::LPM;
            cn.obj_id = lp.id;
            cn.out_nex = lp.out_nex;
            cn.drv_slot = slot;
            for (int32_t inx : lp.in_nex) add_unique(cn.in_nex, inx);
            add_unique(cn.in_nex, lp.sel_nex);
            add_unique(cn.in_nex, lp.en_nex);
            add_extra_lpm_deps(cn.in_nex);
            raw_comb.push_back(std::move(cn));
        }
    }

    // 3. Collect delayed constants
    for (const auto& c : ir.consts) {
        if (c.out_nex < 0 || !c.delay.has_delay) continue;
        int32_t slot = find_drv_slot(c.out_nex, DriverKind::CONST, c.id);
        DelayedNode dn;
        dn.id = int32_t(delayed_nodes.size());
        dn.kind = DelayedKind::CONST;
        dn.obj_id = c.id;
        dn.out_nex = c.out_nex;
        dn.drv_slot = slot;
        dn.delay = c.delay;
        dn.is_scalar_1bit = (ir.nexuses[c.out_nex].width == 1);
        dn.is_strength = ir.nexuses[c.out_nex].is_strength_aware &&
                         ir.nexuses[c.out_nex].stype != IVL_SIT_TRIAND &&
                         ir.nexuses[c.out_nex].stype != IVL_SIT_TRIOR;
        delayed_nodes.push_back(std::move(dn));
    }

    // 4. Collect multi-driver / TRI0 / TRI1 resolver nodes (skip disjoint PART_PV, dead, and fg1-lowered)
    std::vector<int32_t> raw_resolv_idx(nnex, -1);
    for (size_t i = 0; i < nnex; ++i) {
        const NexInfo& nx = ir.nexuses[i];
        if (nx.canon_id != int32_t(i) || nx.is_dead || nx.is_disjoint_part_pv || nex_resolv_in_fg1[i]) continue;
        bool needs_resolv = (nx.drivers.size() > 1) ||
                            (nx.stype == IVL_SIT_TRI0 || nx.stype == IVL_SIT_TRI1);
        if (!needs_resolv) continue;
        CombNode cn;
        cn.kind = CombKind::RESOLV;
        cn.obj_id = int32_t(i);
        cn.out_nex = int32_t(i);
        cn.drv_slot = -1;
        raw_resolv_idx[i] = int32_t(raw_comb.size());
        raw_comb.push_back(std::move(cn));
    }

    // 5. Build DAG edges between raw_comb nodes and run Kahn topological sort
    const size_t nc = raw_comb.size();
    std::vector<std::vector<int32_t>> nex_producers(nnex);
    for (size_t i = 0; i < nc; ++i) {
        if (raw_comb[i].drv_slot < 0 && raw_comb[i].out_nex >= 0) {
            nex_producers[raw_comb[i].out_nex].push_back(int32_t(i));
        }
    }

    std::vector<std::vector<int32_t>> adj(nc);
    std::vector<int32_t> indeg(nc, 0);
    for (size_t i = 0; i < nc; ++i) {
        if (raw_comb[i].drv_slot >= 0) {
            int32_t ridx = raw_resolv_idx[raw_comb[i].out_nex];
            if (ridx >= 0) {
                adj[i].push_back(ridx);
                indeg[ridx]++;
            }
        }
        for (int32_t inx : raw_comb[i].in_nex) {
            if (inx < 0) continue;
            for (int32_t prod : nex_producers[inx]) {
                if (prod != int32_t(i)) {
                    adj[prod].push_back(int32_t(i));
                    indeg[i]++;
                }
            }
        }
    }

    std::queue<int32_t> q;
    for (size_t i = 0; i < nc; ++i) {
        if (indeg[i] == 0) q.push(int32_t(i));
    }

    std::vector<int32_t> order;
    order.reserve(nc);
    while (!q.empty()) {
        int32_t u = q.front();
        q.pop();
        order.push_back(u);
        for (int32_t v : adj[u]) {
            if (--indeg[v] == 0) q.push(v);
        }
    }
    for (size_t i = 0; i < nc; ++i) {
        if (indeg[i] > 0) {
            raw_comb[i].in_cycle = true;
            order.push_back(int32_t(i));
        }
    }

    comb_nodes.resize(nc);
    for (size_t t = 0; t < nc; ++t) {
        comb_nodes[t] = std::move(raw_comb[order[t]]);
        comb_nodes[t].topo_id = int32_t(t);
        if (comb_nodes[t].kind == CombKind::RESOLV) {
            nex_resolv_topo[comb_nodes[t].obj_id] = int32_t(t);
        }
    }

    // 6. Populate initial fanout adjacency lists
    for (const auto& cn : comb_nodes) {
        for (int32_t inx : cn.in_nex) {
            if (inx >= 0 && !ir.nexuses[inx].is_const) {
                add_unique(nex_comb_fanout[inx], cn.topo_id);
            }
        }
    }

    for (const auto& dn : delayed_nodes) {
        for (int32_t inx : dn.in_nex) {
            if (inx >= 0 && !ir.nexuses[inx].is_const) {
                add_unique(nex_delayed_fanout[inx], dn.id);
            }
        }
    }

    for (const auto& ev : ir.events) {
        if (ev.is_named) continue;
        if (ev.tier0_procs.empty() && !ev.has_tier1_waiters) continue;
        for (int32_t nx : ev.any_nex) if (nx >= 0) nex_events[nx].push_back({ev.id, EdgeKind::ANY});
        for (int32_t nx : ev.pos_nex) if (nx >= 0) nex_events[nx].push_back({ev.id, EdgeKind::POS});
        for (int32_t nx : ev.neg_nex) if (nx >= 0) nex_events[nx].push_back({ev.id, EdgeKind::NEG});
        for (int32_t nx : ev.edg_nex) if (nx >= 0) nex_events[nx].push_back({ev.id, EdgeKind::EDG});
    }

    for (const auto& dl : ir.dyn_links) {
        if (dl.src_nex >= 0) add_unique(nex_dyn_links[dl.src_nex], dl.id);
    }

    // 7. Single-fanout unnamed acyclic CombNode expression inlining
    std::vector<int> subtree_size(nc, 1);
    for (size_t t = 0; t < nc; ++t) {
        CombNode& cn = comb_nodes[t];
        if (cn.in_cycle || cn.drv_slot >= 0) continue;
        if (cn.kind != CombKind::LOGIC && cn.kind != CombKind::LPM) continue;
        if (cn.out_nex < 0) continue;
        NexInfo& nx = ir.nexuses[cn.out_nex];
        if (nx.read_in_proc || nx.is_forced || nx.is_cassigned ||
            nx.is_strength_aware || nx.is_disjoint_part_pv ||
            nx.vtype == IVL_VT_REAL || nx.fg1_wire >= 0) continue;
        if (!nex_events[nx.id].empty() || !nex_delayed_fanout[nx.id].empty() ||
            !nex_ff_clk[nx.id].empty() || !nex_ff_async[nx.id].empty() ||
            !nex_dyn_links[nx.id].empty()) continue;
        if (nex_comb_fanout[nx.id].size() != 1) continue;
        if (!is_inlineable_comb_op(ir, cn)) continue;

        int32_t cons_t = nex_comb_fanout[nx.id][0];
        if (cons_t <= int32_t(t)) continue;
        if (count_raw_pin_uses(ir, comb_nodes[cons_t], nx.id) != 1) continue;
        if (subtree_size[cons_t] + subtree_size[t] > 16) continue;

        subtree_size[cons_t] += subtree_size[t];
        cn.inlined = true;
        int32_t idx = int32_t(inlined_nodes.size());
        inlined_nodes.push_back(cn);
        nx.is_inlined = true;
        nx.inlined_comb_id = idx;
    }

    // Compact comb_nodes to only non-inlined nodes and rebuild nex_comb_fanout / arr_comb_fanout
    if (!inlined_nodes.empty()) {
        std::vector<CombNode> kept;
        kept.reserve(nc - inlined_nodes.size());
        for (auto& cn : comb_nodes) {
            if (!cn.inlined) kept.push_back(std::move(cn));
        }
        comb_nodes = std::move(kept);
        nex_resolv_topo.assign(nnex, -1);
        for (size_t t = 0; t < comb_nodes.size(); ++t) {
            comb_nodes[t].topo_id = int32_t(t);
            if (comb_nodes[t].kind == CombKind::RESOLV) {
                nex_resolv_topo[comb_nodes[t].obj_id] = int32_t(t);
            }
        }
    }

    // Rebuild nex_comb_fanout from transitive non-inlined leaf inputs
    nex_comb_fanout.assign(nnex, {});
    std::function<void(const CombNode&, int32_t)> add_leaf_fanout = [&](const CombNode& node, int32_t root_tid) {
        for (int32_t inx : node.in_nex) {
            if (inx < 0 || ir.nexuses[inx].is_const) continue;
            if (ir.nexuses[inx].is_inlined) {
                add_leaf_fanout(inlined_nodes[ir.nexuses[inx].inlined_comb_id], root_tid);
            } else {
                add_unique(nex_comb_fanout[inx], root_tid);
            }
        }
    };
    for (const auto& cn : comb_nodes) {
        add_leaf_fanout(cn, cn.topo_id);
        if (cn.kind == CombKind::LPM) {
            const LpmInfo& lp = ir.lpms[cn.obj_id];
            if (ivl_lpm_type(lp.lpm) == IVL_LPM_ARRAY && lp.array_sig_id >= 0) {
                add_unique(arr_comb_fanout[lp.array_sig_id], cn.topo_id);
            }
        }
    }

    // Sort comb_fanout lists by topo_id for cache-friendly bitset writes
    for (auto& vec : nex_comb_fanout) {
        std::sort(vec.begin(), vec.end());
    }

    // 8. Finalize FastGate1Engine internal vs output-boundary bridges
    fg1_wire_bridge.assign(n_fg1_wires, UINT32_MAX);
    for (size_t w = 0; w < n_fg1_wires; ++w) {
        NexInfo& nx = ir.nexuses[fg1_wire_nex[w]];
        if (!nx.fg1_driven) continue;
        bool internal = !nx.read_in_proc &&
                        nex_comb_fanout[nx.id].empty() &&
                        nex_delayed_fanout[nx.id].empty() &&
                        nex_events[nx.id].empty() &&
                        nex_ff_clk[nx.id].empty() &&
                        nex_ff_async[nx.id].empty() &&
                        nex_dyn_links[nx.id].empty();
        if (internal) {
            nx.fg1_internal = true;
            fg1_wire_bridge[w] = UINT32_MAX;
        } else {
            fg1_wire_bridge[w] = uint32_t(fg1_bridge_nex.size());
            fg1_bridge_nex.push_back(nx.id);
        }
    }
}

} // namespace tgt_cpp
