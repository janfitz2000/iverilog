#include "ivl_rt.hpp"
#include <cstdarg>

#include <algorithm>
#include <array>
#include <ctime>
#include <cctype>

#ifdef IVL_RT_HAVE_FST
extern "C" {
#include "fstapi.h"
}
#endif
#ifdef IVL_RT_HAVE_LXT2
#include "lxt2_write.h"
#endif
#ifdef IVL_RT_HAVE_LXT
#include "lxt_write.h"
#endif

namespace ivl_rt {

// ---------------------------------------------------------------------------
// 8-level drive strength resolution LUT (exact port of vvp/vvp_net.cc)
// ---------------------------------------------------------------------------
uint8_t g_resolve_lut[256][256];
static bool g_resolve_lut_ready = false;

static inline bool scalar_unambig(uint8_t v) noexcept {
    return ((v & 0x0f) == ((v >> 4) & 0x0f));
}
static inline int scalar_stren1(uint8_t v) noexcept { return (v >> 4) & 7; }
static inline int scalar_stren0(uint8_t v) noexcept { return v & 7; }

static uint8_t resolve_scalar8_exact(uint8_t a, uint8_t b) noexcept {
    if ((a & 0x77) == 0) return b;
    if ((b & 0x77) == 0) return a;
    if (a == b) return a;

    if (scalar_unambig(a) && scalar_unambig(b)) {
        if ((b & 0x07) > (a & 0x07)) return b;
        if ((b & 0x77) == (a & 0x77)) return uint8_t((a & 0x77) | 0x80);
        return a;
    }

    if (scalar_unambig(a)) {
        uint8_t res = 0;
        res |= ((a & 0x70) > (b & 0x70)) ? (a & 0xf0) : (b & 0xf0);
        res |= ((a & 0x07) > (b & 0x07)) ? (a & 0x0f) : (b & 0x0f);
        return res;
    }
    if (scalar_unambig(b)) {
        uint8_t res = 0;
        res |= ((b & 0x70) > (a & 0x70)) ? (b & 0xf0) : (a & 0xf0);
        res |= ((b & 0x07) > (a & 0x07)) ? (b & 0x0f) : (a & 0x0f);
        return res;
    }

    int sv1a = (a & 0x80) ? scalar_stren1(a) : -scalar_stren1(a);
    int sv0a = (a & 0x08) ? scalar_stren0(a) : -scalar_stren0(a);
    int sv1b = (b & 0x80) ? scalar_stren1(b) : -scalar_stren1(b);
    int sv0b = (b & 0x08) ? scalar_stren0(b) : -scalar_stren0(b);

    int sv1 = sv1a;
    int sv0 = sv0a;
    if (sv0a > sv1) sv1 = sv0a;
    if (sv1b > sv1) sv1 = sv1b;
    if (sv0b > sv1) sv1 = sv0b;

    if (sv1a < sv0) sv0 = sv1a;
    if (sv1b < sv0) sv0 = sv1b;
    if (sv0b < sv0) sv0 = sv0b;

    unsigned tmp = 0;
    if (sv1 > 0) {
        tmp |= 0x80U | (unsigned(sv1) << 4);
    } else {
        tmp |= (a & b) & 0x80U;
        tmp |= unsigned(-sv1) << 4;
    }
    if (sv0 > 0) {
        tmp |= 0x08U | unsigned(sv0);
    } else {
        tmp |= unsigned(-sv0);
    }

    uint8_t res = uint8_t(tmp);
    if ((res & 0x77) == 0) res = 0;
    return res;
}

void init_resolve_lut() noexcept {
    if (g_resolve_lut_ready) return;
    for (unsigned a = 0; a < 256; ++a) {
        for (unsigned b = 0; b < 256; ++b) {
            g_resolve_lut[a][b] = resolve_scalar8_exact(uint8_t(a), uint8_t(b));
        }
    }
    g_resolve_lut_ready = true;
}

// ---------------------------------------------------------------------------
// Stratified IEEE 1364-2005 Scheduler + 65536-Slot 2-Level Bitmap Timing Wheel
// ---------------------------------------------------------------------------
Scheduler::Scheduler() {
    init_resolve_lut();
    l0 = static_cast<WheelSlot*>(std::malloc(size_t(WHEEL_SIZE) * sizeof(WheelSlot)));
    if (!l0) std::abort();
    for (uint32_t i = 0; i < WHEEL_SIZE; ++i) {
        l0[i].head = NIL;
        l0[i].tail = NIL;
    }
    nodes_cap = 4096;
    nodes = static_cast<WheelNode*>(std::malloc(size_t(nodes_cap) * sizeof(WheelNode)));
    if (!nodes) std::abort();
    nba_now_cap = 4096;
    nba_now_data = static_cast<uint8_t*>(std::malloc(nba_now_cap));
    if (!nba_now_data) std::abort();
    active_q.reserve(256);
    inactive_q.reserve(64);
    nba_q.reserve(256);
    rosync_q.reserve(64);
}

Scheduler::~Scheduler() {
    std::free(nba_now_data);
    std::free(nodes);
    std::free(l0);
}

__attribute__((noinline, cold)) void Scheduler::grow_nodes() noexcept {
    uint32_t ncap = nodes_cap ? (nodes_cap * 2U) : 4096U;
    WheelNode* nn = static_cast<WheelNode*>(std::realloc(nodes, size_t(ncap) * sizeof(WheelNode)));
    if (!nn) std::abort();
    nodes = nn;
    nodes_cap = ncap;
}

__attribute__((noinline, cold)) void Scheduler::grow_nba_now(size_t need) noexcept {
    size_t ncap = nba_now_cap ? (nba_now_cap * 2U) : 4096U;
    while (ncap < need) ncap *= 2U;
    uint8_t* nd = static_cast<uint8_t*>(std::realloc(nba_now_data, ncap));
    if (!nd) std::abort();
    nba_now_data = nd;
    nba_now_cap = ncap;
}

uint32_t Scheduler::alloc_nba_fut(const void* src, size_t nbytes) {
    uint32_t idx;
    if (nba_fut_free != NIL) {
        idx = nba_fut_free;
        nba_fut_free = nba_fut_pool[idx].next_free;
    } else {
        idx = uint32_t(nba_fut_pool.size());
        nba_fut_pool.emplace_back();
    }
    nba_fut_pool[idx].data.resize(nbytes);
    if (nbytes > 0) std::memcpy(nba_fut_pool[idx].data.data(), src, nbytes);
    return idx;
}

__attribute__((noinline, cold))
void Scheduler::schedule_overflow(uint64_t target, EventFn fn, uint32_t id, uint32_t aux, uint8_t region) {
    if (target < now) target = ~0ULL; // e.g. a negative delay: never wrap into the past
    overflow.push_back({target, ovf_seq++, {fn, id, aux}, region});
    std::push_heap(overflow.begin(), overflow.end(), std::greater<OverflowEntry>{});
}

bool Scheduler::advance_time() {
    bool has_l0 = (l0_count > 0);
    bool has_ovf = !overflow.empty();
    if (!has_l0 && !has_ovf) return false;

    uint64_t t_l0 = ~0ULL;
    uint32_t l0_slot = 0;
    if (has_l0) {
        l0_slot = find_next_l0_slot();
        t_l0 = nodes[l0[l0_slot].head].time;
    }

    uint64_t t_ovf = has_ovf ? overflow.front().time : ~0ULL;
    uint64_t next_t = (t_l0 <= t_ovf) ? t_l0 : t_ovf;
    now = next_t;

    auto dispatch = [&](const SchedItem& item, uint8_t region) {
        if (region == REG_ACTIVE) active_q.push(item);
        else if (region == REG_NBASSIGN) nba_q.push({item.fn, nullptr, item.id, item.aux, 0, 0});
        else if (region == REG_INACTIVE) inactive_q.push(item);
        else rosync_q.push(item);
    };

    bool take_l0 = (has_l0 && t_l0 == next_t);
    bool take_ovf = (has_ovf && t_ovf == next_t);

    if (take_l0 && !take_ovf) {
        WheelSlot& ws = l0[l0_slot];
        uint32_t cur = ws.head;
        ws.head = ws.tail = NIL;
        clear_l0_slot_bit(l0_slot);
        while (cur != NIL) {
            WheelNode nd = nodes[cur];
            nodes[cur].next = free_node;
            free_node = cur;
            l0_count -= 1;
            dispatch(nd.item, nd.region);
            cur = nd.next;
        }
    } else if (!take_l0 && take_ovf) {
        while (!overflow.empty() && overflow.front().time == next_t) {
            std::pop_heap(overflow.begin(), overflow.end(), std::greater<OverflowEntry>{});
            OverflowEntry ov = overflow.back();
            overflow.pop_back();
            dispatch(ov.item, ov.region);
        }
    } else if (take_l0 && take_ovf) {
        WheelSlot& ws = l0[l0_slot];
        uint32_t cur = ws.head;
        ws.head = ws.tail = NIL;
        clear_l0_slot_bit(l0_slot);
        while (cur != NIL || (!overflow.empty() && overflow.front().time == next_t)) {
            bool use_l0 = (cur != NIL) &&
                          (overflow.empty() || overflow.front().time != next_t ||
                           nodes[cur].seq < overflow.front().seq);
            if (use_l0) {
                WheelNode nd = nodes[cur];
                nodes[cur].next = free_node;
                free_node = cur;
                l0_count -= 1;
                dispatch(nd.item, nd.region);
                cur = nd.next;
            } else {
                std::pop_heap(overflow.begin(), overflow.end(), std::greater<OverflowEntry>{});
                OverflowEntry ov = overflow.back();
                overflow.pop_back();
                dispatch(ov.item, ov.region);
            }
        }
    }

    return true;
}

void Scheduler::run(void* sim) {
    // 1. Drain start_q (time-0 _ivl_schedule_init initializers)
    while (!start_q.empty()) {
        SchedItem it = start_q.pop_val();
        it.fn(sim, it.id, it.aux);
        proc_abort = false;
    }

    // 2. Main stratified event loop
    for (;;) {
        // Drain active / inactive / nbassign regions at current timestamp `now`
        for (;;) {
            if (!active_q.empty()) {
                SchedItem it = active_q.pop_val();
                it.fn(sim, it.id, it.aux);
                proc_abort = false;
                continue;
            }
            if (!inactive_q.empty()) {
                // Move all pending inactive items into active_q in FIFO order
                while (!inactive_q.empty()) {
                    active_q.push(inactive_q.pop_val());
                }
                continue;
            }
            if (!nba_q.empty()) {
                // Drain current NBA batch by saved count (safe against mid-batch compaction)
                uint32_t count = nba_q.size();
                while (count--) {
                    NbaItem it = nba_q.pop_val();
                    if (it.fn64) it.fn64(sim, it.id, it.a, it.b);
                    else it.fn(sim, it.id, it.aux);
                    proc_abort = false;
                }
                if (nba_q.empty()) {
                    nba_now_len = 0;
                }
                continue;
            }
            break;
        }

        // 3. Read-Only Sync / Postponed region ($strobe, $monitor, waveform flush)
        while (!rosync_q.empty()) {
            SchedItem it = rosync_q.pop_val();
            it.fn(sim, it.id, it.aux);
            proc_abort = false;
        }
        if (monitor_hook) monitor_hook(sim);
        if (postponed_hook) postponed_hook(sim, now);

        if (finish_req) break;

        // 4. Advance to next scheduled simulation timestamp (inline L0-only fast path)
        if (__builtin_expect(overflow.empty(), 1)) {
            if (l0_count == 0) break;
            uint32_t l0_slot = find_next_l0_slot();
            WheelSlot& ws = l0[l0_slot];
            uint32_t cur = ws.head;
            now = nodes[cur].time;
            ws.head = ws.tail = NIL;
            clear_l0_slot_bit(l0_slot);
            while (cur != NIL) {
                WheelNode nd = nodes[cur];
                nodes[cur].next = free_node;
                free_node = cur;
                l0_count -= 1;
                if (nd.region == REG_ACTIVE) active_q.push(nd.item);
                else if (nd.region == REG_NBASSIGN) nba_q.push({nd.item.fn, nullptr, nd.item.id, nd.item.aux, 0, 0});
                else if (nd.region == REG_INACTIVE) inactive_q.push(nd.item);
                else rosync_q.push(nd.item);
                cur = nd.next;
            }
        } else {
            if (!advance_time()) break;
        }
    }

    finish_req = false;
    proc_abort = false;
    if (final_hook) final_hook(sim);
}

// ---------------------------------------------------------------------------
// Data-Driven 1-Bit Delayed Gate Engine (FastGate1Engine)
// ---------------------------------------------------------------------------
static constexpr uint8_t kBuf4Lut[4] = { BIT4_0, BIT4_1, BIT4_X, BIT4_X };
static constexpr uint8_t kNot4Lut[4] = { BIT4_1, BIT4_0, BIT4_X, BIT4_X };
static constexpr uint8_t kAnd4Lut[4][4] = {
    { BIT4_0, BIT4_0, BIT4_0, BIT4_0 },
    { BIT4_0, BIT4_1, BIT4_X, BIT4_X },
    { BIT4_0, BIT4_X, BIT4_X, BIT4_X },
    { BIT4_0, BIT4_X, BIT4_X, BIT4_X },
};
static constexpr uint8_t kOr4Lut[4][4] = {
    { BIT4_0, BIT4_1, BIT4_X, BIT4_X },
    { BIT4_1, BIT4_1, BIT4_1, BIT4_1 },
    { BIT4_X, BIT4_1, BIT4_X, BIT4_X },
    { BIT4_X, BIT4_1, BIT4_X, BIT4_X },
};
static constexpr uint8_t kXor4Lut[4][4] = {
    { BIT4_0, BIT4_1, BIT4_X, BIT4_X },
    { BIT4_1, BIT4_0, BIT4_X, BIT4_X },
    { BIT4_X, BIT4_X, BIT4_X, BIT4_X },
    { BIT4_X, BIT4_X, BIT4_X, BIT4_X },
};
static constexpr uint8_t kWand4Lut[4][4] = {
    { BIT4_0, BIT4_0, BIT4_0, BIT4_0 },
    { BIT4_0, BIT4_1, BIT4_1, BIT4_X },
    { BIT4_0, BIT4_1, BIT4_Z, BIT4_X },
    { BIT4_0, BIT4_X, BIT4_X, BIT4_X },
};
static constexpr uint8_t kWor4Lut[4][4] = {
    { BIT4_0, BIT4_1, BIT4_0, BIT4_X },
    { BIT4_1, BIT4_1, BIT4_1, BIT4_1 },
    { BIT4_0, BIT4_1, BIT4_Z, BIT4_X },
    { BIT4_X, BIT4_1, BIT4_X, BIT4_X },
};

static inline uint8_t fg1_read_in(const uint8_t* b1, uint32_t idx) noexcept {
    if (__builtin_expect(idx >= FG1_CONST_0, 0)) {
        return uint8_t(idx - FG1_CONST_0);
    }
    return b1[idx];
}

static inline uint8_t fg1_eval_gate_val(const Gate1Desc& g, const uint32_t* gate_in,
                                        const uint8_t* b1) noexcept {
    const uint32_t* gin = gate_in + g.in_off;
    uint8_t i0 = fg1_read_in(b1, gin[0]);
    uint8_t v = BIT4_X;
    switch (g.op) {
        case Gate1Op::BUF:
            v = kBuf4Lut[i0];
            break;
        case Gate1Op::BUFZ:
            v = i0;
            break;
        case Gate1Op::NOT:
            v = kNot4Lut[i0];
            break;
        case Gate1Op::AND: {
            v = kBuf4Lut[i0];
            for (uint16_t k = 1; k < g.n_in; ++k) v = kAnd4Lut[v][fg1_read_in(b1, gin[k])];
            break;
        }
        case Gate1Op::NAND: {
            v = kBuf4Lut[i0];
            for (uint16_t k = 1; k < g.n_in; ++k) v = kAnd4Lut[v][fg1_read_in(b1, gin[k])];
            v = kNot4Lut[v];
            break;
        }
        case Gate1Op::OR: {
            v = kBuf4Lut[i0];
            for (uint16_t k = 1; k < g.n_in; ++k) v = kOr4Lut[v][fg1_read_in(b1, gin[k])];
            break;
        }
        case Gate1Op::NOR: {
            v = kBuf4Lut[i0];
            for (uint16_t k = 1; k < g.n_in; ++k) v = kOr4Lut[v][fg1_read_in(b1, gin[k])];
            v = kNot4Lut[v];
            break;
        }
        case Gate1Op::XOR: {
            v = kBuf4Lut[i0];
            for (uint16_t k = 1; k < g.n_in; ++k) v = kXor4Lut[v][fg1_read_in(b1, gin[k])];
            break;
        }
        case Gate1Op::XNOR: {
            v = kBuf4Lut[i0];
            for (uint16_t k = 1; k < g.n_in; ++k) v = kXor4Lut[v][fg1_read_in(b1, gin[k])];
            v = kNot4Lut[v];
            break;
        }
        case Gate1Op::EQUIV: {
            uint8_t i1 = fg1_read_in(b1, gin[1]);
            v = kNot4Lut[kXor4Lut[i0][i1]];
            break;
        }
        case Gate1Op::IMPL: {
            uint8_t i1 = fg1_read_in(b1, gin[1]);
            v = kOr4Lut[kNot4Lut[i0]][i1];
            break;
        }
        case Gate1Op::BUFIF0:
        case Gate1Op::BUFIF1:
        case Gate1Op::NOTIF0:
        case Gate1Op::NOTIF1: {
            uint8_t en = fg1_read_in(b1, gin[1]);
            bool en_inv = (g.op == Gate1Op::BUFIF0 || g.op == Gate1Op::NOTIF0);
            bool out_inv = (g.op == Gate1Op::NOTIF0 || g.op == Gate1Op::NOTIF1);
            uint8_t s0 = g.is_strength ? g.str0 : 6;
            uint8_t s1 = g.is_strength ? g.str1 : 6;
            uint8_t s8 = bufif_scalar8(i0, en, en_inv, out_inv, s0, s1);
            return g.is_strength ? s8 : scalar8_to_bit4(s8);
        }
    }
    return g.is_strength ? make_scalar8(v, g.str0, g.str1) : v;
}

static inline uint8_t fg1_resolve_val(const Resolv1Desc& r, const uint8_t* drv_s8) noexcept {
    const uint8_t* dp = drv_s8 + r.drv_off;
    uint16_t cnt = r.drv_cnt;
    if (r.is_wired == 0) {
        uint8_t acc = 0x00;
        for (uint16_t k = 0; k < cnt; ++k) {
            acc = resolve_scalar8(acc, dp[k]);
        }
        if (r.hiz_default != 0) acc = resolve_scalar8(acc, r.hiz_default);
        return scalar8_to_bit4(acc);
    } else if (r.is_wired >= 3) {
        uint8_t acc = 0x00;
        for (uint16_t k = 0; k < cnt; ++k) {
            acc = resolve_wired_scalar8(acc, dp[k], r.is_wired == 3);
        }
        return scalar8_to_bit4(acc);
    } else if (r.is_wired == 1) {
        uint8_t acc = BIT4_Z;
        for (uint16_t k = 0; k < cnt; ++k) {
            acc = kWand4Lut[acc][dp[k]];
        }
        return acc;
    } else {
        uint8_t acc = BIT4_Z;
        for (uint16_t k = 0; k < cnt; ++k) {
            acc = kWor4Lut[acc][dp[k]];
        }
        return acc;
    }
}

void FastGate1Engine::init(const Gate1Desc* g, uint32_t ng, const uint32_t* gin,
                           const Resolv1Desc* r, uint32_t nr, uint32_t total_drv_slots,
                           const uint32_t* foff, const uint32_t* fgates,
                           const uint32_t* wbridge, uint32_t nw,
                           const uint8_t* init_b1, const uint8_t* init_drv_s8,
                           EventFn c_cb, EventFn s_cb, BridgeOutFn b_cb) {
    gates = g;
    n_gates = ng;
    gate_in = gin;
    resolv = r;
    n_resolv = nr;
    fan_off = foff;
    fan_gates = fgates;
    wire_bridge = wbridge;
    n_wires = nw;
    commit_cb = c_cb;
    sweep_cb = s_cb;
    bridge_out_cb = b_cb;

    b1.assign(nw, BIT4_Z);
    if (init_b1 && nw > 0) std::memcpy(b1.data(), init_b1, nw);

    drv_s8.assign(total_drv_slots, 0);
    if (init_drv_s8 && total_drv_slots > 0) std::memcpy(drv_s8.data(), init_drv_s8, total_drv_slots);

    gstate.assign(ng, Gate1State{});
    for (uint32_t i = 0; i < ng; ++i) {
        const Gate1Desc& gd = gates[i];
        if (gd.is_strength && gd.resolv_idx < 0) {
            uint8_t cur_b = b1[gd.out_wire];
            gstate[i].cur_s8 = (cur_b == BIT4_Z) ? 0x00 : make_scalar8(cur_b, gd.str0, gd.str1);
        }
    }

    dirty_gates.clear();
    dirty_gates.reserve(ng < 256 ? 256 : (ng > 4096 ? 4096 : ng));
    sweep_queued = false;
}

static inline void fg1_apply_wire(FastGate1Engine& eng, void* sim, Scheduler& sched,
                                  uint32_t w, uint8_t nv) {
    if (eng.b1[w] == nv) return;
    eng.b1[w] = nv;
    uint32_t beg = eng.fan_off[w];
    uint32_t end = eng.fan_off[w + 1];
    if (beg < end) {
        for (uint32_t i = beg; i < end; ++i) {
            uint32_t gid = eng.fan_gates[i];
            if (!eng.gstate[gid].dirty) {
                eng.gstate[gid].dirty = 1;
                eng.dirty_gates.push(gid);
            }
        }
        if (!eng.sweep_queued) {
            eng.sweep_queued = true;
            sched.push_active(eng.sweep_cb);
        }
    }
    uint32_t bid = eng.wire_bridge[w];
    if (bid != UINT32_MAX && eng.bridge_out_cb) {
        eng.bridge_out_cb(sim, bid, nv);
    }
}

static inline void fg1_apply_commit(FastGate1Engine& eng, void* sim, Scheduler& sched,
                                    const Gate1Desc& g, Gate1State& st, uint8_t val) {
    if (g.resolv_idx >= 0) {
        const Resolv1Desc& r = eng.resolv[g.resolv_idx];
        eng.drv_s8[r.drv_off + g.drv_slot] = val;
        uint8_t nb4 = fg1_resolve_val(r, eng.drv_s8.data());
        fg1_apply_wire(eng, sim, sched, r.wire, nb4);
    } else if (g.is_strength) {
        st.cur_s8 = val;
        fg1_apply_wire(eng, sim, sched, g.out_wire, scalar8_to_bit4(val));
    } else {
        fg1_apply_wire(eng, sim, sched, g.out_wire, val);
    }
}

static inline void fg1_eval_gate(FastGate1Engine& eng, void* sim, Scheduler& sched, uint32_t gid) {
    const Gate1Desc& g = eng.gates[gid];
    Gate1State& st = eng.gstate[gid];
    uint8_t nv = fg1_eval_gate_val(g, eng.gate_in, eng.b1.data());

    uint8_t cur_b4;
    if (g.resolv_idx >= 0) {
        const Resolv1Desc& r = eng.resolv[g.resolv_idx];
        uint8_t cur_val = eng.drv_s8[r.drv_off + g.drv_slot];
        if (nv == cur_val) {
            st.gen++;
            st.active = 0;
            return;
        }
        cur_b4 = g.is_strength ? scalar8_to_bit4(cur_val) : cur_val;
    } else if (g.is_strength) {
        cur_b4 = eng.b1[g.out_wire];
        if (scalar8_to_bit4(nv) == cur_b4) {
            st.gen++;
            st.active = 0;
            return;
        }
    } else {
        cur_b4 = eng.b1[g.out_wire];
        if (nv == cur_b4) {
            st.gen++;
            st.active = 0;
            return;
        }
    }

    if (st.active && nv == st.pending) return;

    uint64_t d;
    if (g.is_uniform) {
        d = g.d_rise;
    } else {
        uint8_t nb4 = g.is_strength ? scalar8_to_bit4(nv) : nv;
        d = bit_transition_delay(cur_b4, nb4, g.d_rise, g.d_fall, g.d_decay);
    }

    if (d == 0) {
        st.gen++;
        st.active = 0;
        fg1_apply_commit(eng, sim, sched, g, st, nv);
        return;
    }

    uint32_t gen = ++st.gen;
    st.pending = nv;
    st.active = 1;
    sched.schedule_at(d, eng.commit_cb, gid, gen, REG_ACTIVE);
}

void FastGate1Engine::sweep(void* sim, Scheduler& sched) {
    sweep_queued = true;
    uint32_t iters = 0;
    constexpr uint32_t kMaxSweepIters = 1000000U;
    while (!dirty_gates.empty()) {
        if (++iters > kMaxSweepIters) {
            sched.push_active(sweep_cb);
            return;
        }
        uint32_t gid = dirty_gates.pop_val();
        gstate[gid].dirty = 0;
        fg1_eval_gate(*this, sim, sched, gid);
    }
    sweep_queued = false;
}

void FastGate1Engine::eval_all_init(void* sim, Scheduler& sched) {
    for (uint32_t ri = 0; ri < n_resolv; ++ri) {
        const Resolv1Desc& r = resolv[ri];
        uint8_t nb4 = fg1_resolve_val(r, drv_s8.data());
        b1[r.wire] = nb4;
        uint32_t bid = wire_bridge[r.wire];
        if (bid != UINT32_MAX && bridge_out_cb) {
            bridge_out_cb(sim, bid, nb4);
        }
    }
    for (uint32_t gid = 0; gid < n_gates; ++gid) {
        fg1_eval_gate(*this, sim, sched, gid);
    }
}

void FastGate1Engine::commit(void* sim, Scheduler& sched, uint32_t gid, uint32_t gen) {
    Gate1State& st = gstate[gid];
    if (gen != st.gen) return;
    st.active = 0;
    fg1_apply_commit(*this, sim, sched, gates[gid], st, st.pending);
}

// ---------------------------------------------------------------------------
// Direct Postponed-Region VCD, LZ4 FST, LXT and LXT2 Waveform Dumper
// ---------------------------------------------------------------------------
static std::string make_vcd_id(uint32_t idx) {
    uint32_t v = idx + 1;
    char buf[12];
    int n = 0;
    while (v > 0 && n < 10) {
        buf[n++] = char((v % 94U) + 33U);
        v /= 94U;
    }
    buf[n] = '\0';
    return std::string(buf);
}

// The dumper flags of vpi/sys_table.c. -lx2* is a synonym for -lxt2*.
static bool parse_dump_flag(const char* a, DumpFormat& format, bool& lxt_space) {
    static const struct { const char* flag; DumpFormat format; } flags[] = {
        {"-fst", DumpFormat::FST_LZ4},              {"-fst-speed", DumpFormat::FST_LZ4},
        {"-fst-space", DumpFormat::FST_ZLIB},       {"-fst-space-speed", DumpFormat::FST_ZLIB},
        {"-fst-speed-space", DumpFormat::FST_ZLIB}, {"-fst-none", DumpFormat::NONE},
        {"-lxt", DumpFormat::LXT},                  {"-lxt-space", DumpFormat::LXT},
        {"-lxt-speed", DumpFormat::LXT},            {"-lxt-none", DumpFormat::NONE},
        {"-lxt2", DumpFormat::LXT2},                {"-lxt2-space", DumpFormat::LXT2},
        {"-lxt2-speed", DumpFormat::LXT2},          {"-lxt2-none", DumpFormat::NONE},
        {"-lx2", DumpFormat::LXT2},                 {"-lx2-space", DumpFormat::LXT2},
        {"-lx2-speed", DumpFormat::LXT2},           {"-lx2-none", DumpFormat::NONE},
        {"-vcd", DumpFormat::VCD},                  {"-vcd-off", DumpFormat::NONE},
        {"-vcd-none", DumpFormat::NONE},            {"-none", DumpFormat::NONE},
    };
    for (const auto& f : flags) {
        if (std::strcmp(a, f.flag) != 0) continue;
        format = f.format;
        // The last -lxt*-space or -lxt*-speed wins
        if (std::strstr(a, "-space") && a[1] == 'l') lxt_space = true;
        if (std::strstr(a, "-speed") && a[1] == 'l') lxt_space = false;
        return true;
    }
    return false;
}

// IVERILOG_DUMPER selects the format when no flag does.
static DumpFormat env_dump_format() {
    const char* d = std::getenv("IVERILOG_DUMPER");
    if (!d) return DumpFormat::VCD;
    if (const char* eq = std::strchr(d, '=')) d = eq + 1;
    static const struct { const char* name; DumpFormat format; } names[] = {
        {"vcd", DumpFormat::VCD},       {"VCD", DumpFormat::VCD},
        {"fst", DumpFormat::FST_LZ4},   {"FST", DumpFormat::FST_LZ4},
        {"lxt", DumpFormat::LXT},       {"LXT", DumpFormat::LXT},
        {"lxt2", DumpFormat::LXT2},     {"LXT2", DumpFormat::LXT2},
        {"lx2", DumpFormat::LXT2},      {"LX2", DumpFormat::LXT2},
        {"none", DumpFormat::NONE},     {"NONE", DumpFormat::NONE},
    };
    for (const auto& n : names) {
        if (std::strcmp(d, n.name) == 0) return n.format;
    }
    std::printf("system.vpi: Unknown dumper format: %s, using VCD instead.\n", d);
    return DumpFormat::VCD;
}

// Never write a different format than the one asked for.
static void require_dump_format(DumpFormat format) {
    const char* why = nullptr;
#ifndef IVL_RT_HAVE_LXT2
    if (format == DumpFormat::LXT2) why = "LXT2 support disabled since zlib not available";
#endif
#ifndef IVL_RT_HAVE_LXT
    if (format == DumpFormat::LXT)
#ifdef IVL_RT_HAVE_LXT2
        why = "LXT support disabled since libbzip2 not available";
#else
        why = "LXT support disabled since zlib not available";
#endif
#endif
#ifdef IVL_RT_FTLC
    if (format == DumpFormat::LXT) why = "LXT support is not available in executables built with FTLC";
    if (format == DumpFormat::LXT2) why = "LXT2 support is not available in executables built with FTLC";
#endif
    if (!why) return;
    std::fprintf(stderr, "%s\n", why);
    std::exit(1);
}

void WaveDumper::parse_args(int argc, char** argv) {
    format = env_dump_format();
    for (int i = 1; i < argc; ++i) {
        const char* a = argv[i];
        if (parse_dump_flag(a, format, lxt_space)) {
            continue;
        } else if (std::strncmp(a, "-dumpfile=", 10) == 0) {
            default_dump_path = a + 10;
        } else if (std::strcmp(a, "-no-date") == 0) {
            no_date = true;
        } else if (a[0] == '+') {
            plusargs.emplace_back(a + 1);
        }
    }
    require_dump_format(format);
}

bool WaveDumper::test_plusargs(const char* prefix) const {
    size_t len = std::strlen(prefix);
    for (const auto& s : plusargs) {
        if (s.compare(0, len, prefix) == 0) return true;
    }
    return false;
}

void WaveDumper::vcd_flush_buf() {
    if (vcd_fp && vcd_pos > 0) {
        std::fwrite(vcd_buf.data(), 1, vcd_pos, vcd_fp);
        vcd_pos = 0;
    }
}

void WaveDumper::vcd_write(const char* data, size_t len) {
    if (!vcd_fp) return;
    if (vcd_pos + len > vcd_buf.size()) {
        vcd_flush_buf();
        if (len >= vcd_buf.size()) {
            std::fwrite(data, 1, len, vcd_fp);
            return;
        }
    }
    std::memcpy(vcd_buf.data() + vcd_pos, data, len);
    vcd_pos += len;
}

void WaveDumper::vcd_putc(char c) {
    if (!vcd_fp) return;
    if (vcd_pos >= vcd_buf.size()) vcd_flush_buf();
    vcd_buf[vcd_pos++] = c;
}

void WaveDumper::vcd_puts(const char* s) {
    vcd_write(s, std::strlen(s));
}

static const char* vcd_scope_kind_str(uint8_t k) {
    switch (k) {
        case 1: return "task";
        case 2: return "function";
        case 3:
        case 5: return "begin";
        case 4: return "fork";
        default: return "module";
    }
}

static const char* vcd_var_kind_str(uint8_t k) {
    switch (k) {
        case 1: return "reg";
        case 2: return "integer";
        case 3: return "real";
        case 4: return "event";
        case 5: return "parameter";
        default: return "wire";
    }
}

#ifdef IVL_RT_HAVE_FST
static enum fstScopeType fst_scope_kind(uint8_t k) {
    switch (k) {
        case 1: return FST_ST_VCD_TASK;
        case 2: return FST_ST_VCD_FUNCTION;
        case 3: return FST_ST_VCD_BEGIN;
        case 4: return FST_ST_VCD_FORK;
        case 5: return FST_ST_VCD_GENERATE;
        case 6: return FST_ST_VCD_PACKAGE;
        default: return FST_ST_VCD_MODULE;
    }
}

static enum fstVarType fst_var_kind(uint8_t k) {
    switch (k) {
        case 1: return FST_VT_VCD_REG;
        case 2: return FST_VT_VCD_INTEGER;
        case 3: return FST_VT_VCD_REAL;
        case 4: return FST_VT_VCD_EVENT;
        case 5: return FST_VT_VCD_PARAMETER;
        default: return FST_VT_VCD_WIRE;
    }
}
#endif

static const char* dump_title(DumpFormat f) {
    switch (f) {
        case DumpFormat::VCD: return "VCD";
        case DumpFormat::LXT: return "LXT";
        case DumpFormat::LXT2: return "LXT2";
        default: return "FST";
    }
}

// Same rule as upstream attach_suffix_to_filename()
static std::string attach_suffix(std::string path, DumpFormat f) {
    if (path.find('.') == std::string::npos) {
        path += (f == DumpFormat::VCD) ? ".vcd" : (f == DumpFormat::LXT) ? ".lxt"
              : (f == DumpFormat::LXT2) ? ".lx2" : ".fst";
    }
    return path;
}

static std::string escaped_name(const char* name) {
    // is_escaped_id() in vpi/vcd_priv.c counts '$' as needing an escape
    bool esc = !(std::isalpha(static_cast<unsigned char>(*name)) || *name == '_');
    for (const char* p = name; *p && !esc; ++p)
        esc = !(std::isalnum(static_cast<unsigned char>(*p)) || *p == '_');
    return esc ? std::string("\\") + name : std::string(name);
}

void WaveDumper::set_dumpfile(const char* path, const char* file, unsigned line) {
    if (format == DumpFormat::NONE) return;
    if (status != 0) {
        char msg[64];
        std::snprintf(msg, sizeof(msg), "%s warning: %s:%u:", dump_title(format), file, line);
        std::printf("%s $dumpfile called after $dumpvars started,\n", msg);
        std::printf("%*s using existing file (%s).\n", int(std::strlen(msg)), " ", file_path.c_str());
        return;
    }
    std::string next = attach_suffix(path, format);
    if (!file_path.empty()) {
        std::printf("%s warning: %s:%u: Overriding dump file %s with %s.\n",
                    dump_title(format), file, line, file_path.c_str(), next.c_str());
    }
    file_path = next;
}

// Same settings as open_dumpfile() in vpi/sys_lxt.c and vpi/sys_lxt2.c
void WaveDumper::open_lxt(const char* file, unsigned line) {
#ifdef IVL_RT_HAVE_LXT
    if (format == DumpFormat::LXT) {
        lxt_ctx = lt_init(file_path.c_str());
        if (!lxt_ctx) return;
        std::printf("LXT info: dumpfile %s opened for output.\n", file_path.c_str());
        lt_set_timescale(lxt_ctx, time_precision);
        lt_set_initial_value(lxt_ctx, 'x');
        lt_set_clock_compress(lxt_ctx);
        opened = true;
    }
#endif
#ifdef IVL_RT_HAVE_LXT2
    if (format == DumpFormat::LXT2) {
        const off_t size_limit = 0x40000000UL;
        off_t use_size_limit = size_limit;
        lxt2_ctx = lxt2_wr_init(file_path.c_str());
        if (const char* text = std::getenv("LXT_FILE_SIZE_LIMIT")) {
            char* ep;
            use_size_limit = std::strtoul(text, &ep, 0);
            if (use_size_limit == 0 || ep[0] != 0) {
                std::printf("LXT2 Warning: %s:%u: LXT_FILE_SIZE_LIMIT is invalid: %s\n", file, line, text);
                use_size_limit = size_limit;
            }
        }
        if (!lxt2_ctx) return;
        std::printf("LXT2 info: dumpfile %s opened for output.\n", file_path.c_str());
        lxt2_wr_set_timescale(lxt2_ctx, time_precision);
        lxt2_wr_set_initial_value(lxt2_ctx, 'x');
        lxt2_wr_set_compression_depth(lxt2_ctx, 4);
        lxt2_wr_set_partial_on(lxt2_ctx, 1);
        lxt2_wr_set_break_size(lxt2_ctx, use_size_limit);
        opened = true;
    }
#endif
    (void)file;
    (void)line;
}

// The most effective compression, chosen once the signals are declared
void WaveDumper::set_lxt_space() {
    if (!lxt_space) return;
#ifdef IVL_RT_HAVE_LXT
    if (lxt_ctx) lt_set_no_interlace(lxt_ctx);
#endif
#ifdef IVL_RT_HAVE_LXT2
    if (lxt2_ctx) {
        lxt2_wr_set_compression_depth(lxt2_ctx, 9);
        lxt2_wr_set_partial_off(lxt2_ctx);
    }
#endif
}

void WaveDumper::open_file(const char* file, unsigned line) {
    if (file_path.empty()) file_path = attach_suffix(default_dump_path, format);

    static const char* units_names[] = {"s", "ms", "us", "ns", "ps", "fs"};
    int prec = time_precision;
    unsigned scale = 1, udx = 0;
    while (prec < 0 && udx < 5) { udx++; prec += 3; }
    while (prec > 0) { scale *= 10; prec--; }
    std::time_t wt = std::time(nullptr);

    if (is_lxt()) {
        open_lxt(file, line);
    } else if (format == DumpFormat::VCD) {
        vcd_fp = std::fopen(file_path.c_str(), "wb");
        if (!vcd_fp) {
            return;
        }
        vcd_buf.resize(1024 * 1024);
        vcd_pos = 0;
        std::printf("VCD info: dumpfile %s opened for output.\n", file_path.c_str());
        if (!no_date) {
            vcd_puts("$date\n\t");
            vcd_puts(std::asctime(std::localtime(&wt)));
            vcd_puts("$end\n");
        }
        char hdr[128];
        int n = std::snprintf(hdr, sizeof(hdr),
                              "$version\n\tIcarus Verilog\n$end\n$timescale\n\t%u%s\n$end\n",
                              scale, units_names[udx]);
        vcd_write(hdr, size_t(n));
        opened = true;
    }
#ifdef IVL_RT_HAVE_FST
    else {
        fst_ctx = fstWriterCreate(file_path.c_str(), 1);
        if (!fst_ctx) {
            return;
        }
        std::printf("FST info: dumpfile %s opened for output.\n", file_path.c_str());
        fstWriterSetDate(fst_ctx, no_date ? "" : std::asctime(std::localtime(&wt)));
        fstWriterSetVersion(fst_ctx, "Icarus Verilog");
        char ts[64];
        std::snprintf(ts, sizeof(ts), "\t%u%s\n", scale, units_names[udx]);
        fstWriterSetTimescaleFromString(fst_ctx, ts);
#ifdef IVL_RT_FTLC_NO_ZLIB
        if (format == DumpFormat::FST_ZLIB) {
            std::fprintf(stderr, "FST warning: -fst-space requires zlib; using LZ4 packing.\n");
            format = DumpFormat::FST_LZ4;
        }
#endif
        if (format == DumpFormat::FST_ZLIB) {
            fstWriterSetPackType(fst_ctx, FST_WR_PT_ZLIB);
            fstWriterSetRepackOnClose(fst_ctx, 1);
        } else {
            fstWriterSetPackType(fst_ctx, FST_WR_PT_LZ4);
#ifdef FST_WRITER_PARALLEL
            fstWriterSetParallelMode(fst_ctx, 1);
#endif
        }
        if (dump_limit > 0) fstWriterSetDumpSizeLimit(fst_ctx, uint64_t(dump_limit));
        opened = true;
    }
#endif
}

void WaveDumper::grow_item_state() {
    var_flags.resize(items.size(), 0);
    vcd_ids.resize(items.size());
    fst_handles.resize(items.size(), 0);
    polled_last.resize(items.size());
    lxt_syms.resize(items.size(), nullptr);
    lxt_names.resize(items.size());
    scope_seen.resize(scopes.size(), 0);
}

bool WaveDumper::begin_dumpvars(uint64_t now, const char* file, unsigned line) {
    if (format == DumpFormat::NONE) {
        if (!opened) std::printf("VCD info: dumping is suppressed.\n"); // vpi/sys_vcdoff.c
        opened = true;
        return false;
    }
    if (!opened) open_file(file, line);
    if (!opened) {
        std::printf("%s Error: %s:%u: Unable to open %s for output.\n",
                    dump_title(format), file, line, file_path.c_str());
        open_failed = true;
        return false;
    }
    if (status == 2) {
        std::printf("%s warning: $dumpvars ignored, previously called at simtime %llu\n",
                    dump_title(format), static_cast<unsigned long long>(dumpvars_time));
        return false;
    }
    status = 1;
    dumpvars_time = now;
    grow_item_state();
    return true;
}

std::string WaveDumper::full_name(int32_t sidx) const {
    const DumpScopeMeta& s = scopes[sidx];
    if (s.kind == 6) return std::string(s.name) + "::";
    if (s.parent < 0) return s.name;
    std::string p = full_name(s.parent);
    if (scopes[s.parent].kind != 6) p += '.';
    return p + s.name;
}

void WaveDumper::set_scope(int32_t sidx) {
    const DumpScopeMeta& s = scopes[sidx];
    if (is_lxt()) {
        lxt_prefix_len.push_back(lxt_prefix.size());
        lxt_prefix += s.name;
        lxt_prefix += '.';
    } else if (vcd_fp) {
        vcd_puts("$scope ");
        vcd_puts(vcd_scope_kind_str(s.kind));
        vcd_putc(' ');
        vcd_puts(s.name);
        vcd_puts(" $end\n");
    }
#ifdef IVL_RT_HAVE_FST
    else if (fst_ctx) {
        fstWriterSetScope(fst_ctx, fst_scope_kind(s.kind), s.name, s.defname);
    }
#endif
}

void WaveDumper::up_scope() {
    if (is_lxt()) {
        lxt_prefix.resize(lxt_prefix_len.back());
        lxt_prefix_len.pop_back();
    } else if (vcd_fp) vcd_puts("$upscope $end\n");
#ifdef IVL_RT_HAVE_FST
    else if (fst_ctx) fstWriterSetUpscope(fst_ctx);
#endif
}

// Open sidx and all its ancestors; return the number of scopes opened.
int WaveDumper::draw_scope(int32_t sidx) {
    if (sidx < 0) return 0;
    int depth = 1 + draw_scope(scopes[sidx].parent);
    set_scope(sidx);
    return depth;
}

// The symbol_add / symbol_alias calls of scan_item() in vpi/sys_lxt*.c
void WaveDumper::declare_lxt(uint32_t i, int32_t owner) {
    const DumpItem& v = items[i];
    std::string name = lxt_prefix + escaped_name(v.name);
    int msb = v.has_range ? v.msb : int(v.width) - 1;
    int lsb = v.has_range ? v.lsb : 0;
    if (v.kind == 3) msb = lsb = 0; // upstream passes vpiSize-1, and reals have size 1
#ifdef IVL_RT_HAVE_LXT
    if (lxt_ctx) {
        if (owner >= 0) lt_symbol_alias(lxt_ctx, lxt_names[owner].c_str(), name.c_str(), int(v.width) - 1, 0);
        else lxt_syms[i] = lt_symbol_add(lxt_ctx, name.c_str(), 0, msb, lsb,
                                         v.kind == 3 ? LT_SYM_F_DOUBLE : LT_SYM_F_BITS);
    }
#endif
#ifdef IVL_RT_HAVE_LXT2
    if (lxt2_ctx) {
        if (owner >= 0) lxt2_wr_symbol_alias(lxt2_ctx, lxt_names[owner].c_str(), name.c_str(), int(v.width) - 1, 0);
        else lxt_syms[i] = lxt2_wr_symbol_add(lxt2_ctx, name.c_str(), 0, msb, lsb,
                                              v.kind == 3 ? LXT2_WR_SYM_F_DOUBLE : LXT2_WR_SYM_F_BITS);
    }
#endif
    (void)msb;
    (void)lsb;
    if (owner < 0) lxt_names[i] = std::move(name);
}

void WaveDumper::declare(uint32_t i) {
    const DumpItem& v = items[i];
    bool is_word = v.group == 5;
    bool is_param = v.kind == 5 || (v.group == 2 && v.kind == 3);
    // LXT and LXT2 have no events or parameters, and never alias reals
    if (is_lxt() && (v.group == 0 || v.group == 2)) {
        std::printf("%s warning: $dumpvars: Unsupported parameter type (%s).\n",
                    dump_title(format), v.group == 0 ? "vpiNamedEvent" : "vpiParameter");
        return;
    }
    int32_t owner = -1;
    if (v.nex >= 0 && !(is_lxt() && v.kind == 3)) {
        if (size_t(v.nex) >= nex_owner.size()) nex_owner.resize(size_t(v.nex) + 1, -1);
        owner = nex_owner[v.nex];
        if (owner < 0) nex_owner[v.nex] = int32_t(i);
    }
    std::string name = escaped_name(v.name);
    if (is_lxt()) {
        declare_lxt(i, owner);
    } else if (vcd_fp) {
        vcd_ids[i] = (owner >= 0) ? vcd_ids[owner] : make_vcd_id(id_seq++);
        char buf[64];
        std::snprintf(buf, sizeof(buf), "$var %s %u ", vcd_var_kind_str(v.kind),
                      v.kind == 3 ? 1U : v.width);
        vcd_puts(buf);
        vcd_puts(vcd_ids[i].c_str());
        vcd_putc(' ');
        vcd_write(name.data(), name.size());
        if (v.has_range) {
            std::snprintf(buf, sizeof(buf), " [%d:%d]", v.msb, v.lsb);
            vcd_puts(buf);
        }
        vcd_puts(" $end\n");
    }
#ifdef IVL_RT_HAVE_FST
    else if (fst_ctx) {
        if (v.has_range) name += " [" + std::to_string(v.msb) + ":" + std::to_string(v.lsb) + "]";
        uint32_t alias = (owner >= 0) ? fst_handles[owner] : 0;
        uint32_t h = fstWriterCreateVar(fst_ctx, fst_var_kind(v.kind), FST_VD_IMPLICIT,
                                        v.kind == 3 ? 8U : v.width, name.c_str(), alias);
        fst_handles[i] = (owner >= 0) ? alias : h;
    }
#endif
    if (owner >= 0) return;
    if (is_param) consts.push_back(i);
    else {
        tracked.push_back(i);
        if (is_word) polled.push_back(i);
    }
}

void WaveDumper::scan_scope(uint32_t depth, int32_t sidx) {
    if (depth == 0) return;
    bool nskip = scope_seen[sidx] != 0;
    if (nskip) {
        std::printf("%s warning: ignoring signals in previously scanned scope %s%s\n",
                    dump_title(format), full_name(sidx).c_str(), is_lxt() ? "" : ".");
    }
    scope_seen[sidx] = 1;
    set_scope(sidx);
    for (uint8_t group = 0; group < 5 && !nskip; ++group) {
        for (size_t i = 0; i < items.size(); ++i) {
            const DumpItem& v = items[i];
            if (v.scope_idx == sidx && v.group == group && !is_listed(uint32_t(i)) &&
                !(is_lxt() && (group == 0 || group == 2))) declare(uint32_t(i));
        }
    }
    static constexpr uint8_t kOrder[] = {2, 5, 0, 3, 4, 1};
    for (uint8_t kind : kOrder) {
        for (size_t c = 0; c < scopes.size(); ++c) {
            if (scopes[c].parent == sidx && scopes[c].kind == kind)
                scan_scope(depth - 1, int32_t(c));
        }
    }
    up_scope();
}

static uint32_t dump_depth(int level) {
    return level == 0 ? 10000U : uint32_t(level);
}

void WaveDumper::dump_scope(int level, int32_t sidx) {
    if (sidx < 0) return;
    if (scopes[sidx].kind == 6 && (format == DumpFormat::VCD || is_lxt())) {
        for (const DumpItem& v : items) {
            if (v.scope_idx == sidx && !(is_lxt() && (v.group == 0 || v.group == 2))) {
                std::printf("%s warning: $dumpvars: Package (%s) is not dumpable with %s.\n",
                            dump_title(format), full_name(sidx).c_str(), dump_title(format));
                break;
            }
        }
        return;
    }
    int dep = draw_scope(scopes[sidx].parent);
    scan_scope(dump_depth(level), sidx);
    while (dep--) up_scope();
}

void WaveDumper::dump_all_roots(int level) {
    for (size_t s = 0; s < scopes.size(); ++s) {
        if (scopes[s].parent < 0) dump_scope(level, int32_t(s));
    }
}

bool WaveDumper::is_listed(uint32_t item) const {
    return !listed.empty() && listed.count({items[item].scope_idx, items[item].name}) > 0;
}

bool WaveDumper::listed_item_ok(uint32_t item, int32_t check_scope) {
    if ((check_scope >= 0 && scope_seen[check_scope]) || is_listed(item)) {
        std::string n = full_name(items[item].scope_idx) + "." + items[item].name;
        std::printf("%s warning: skipping signal %s, it was previously included.\n",
                    dump_title(format), n.c_str());
        return false;
    }
    return true;
}

void WaveDumper::dump_item(int level, uint32_t item) {
    (void)level;
    if (!is_lxt() && !listed_item_ok(item, items[item].scope_idx)) return;
    int dep = draw_scope(items[item].scope_idx);
    declare(item);
    while (dep--) up_scope();
    if (!is_lxt()) listed.insert({items[item].scope_idx, items[item].name});
}

void WaveDumper::dump_word(int level, uint32_t array, uint64_t word) {
    (void)level;
    const DumpArray& a = arrays[array];
    if (word >= a.count) return;
    uint32_t item = 0;
    for (size_t k = 0; k < word_items.size(); ++k) {
        if (word_arrays[k] == array && items[word_items[k]].word == word) item = word_items[k] + 1;
    }
    if (item == 0) {
        word_names.push_back(std::string(a.name) + "[" + std::to_string(int64_t(word) + a.base) + "]");
        item = uint32_t(items.size());
        items.push_back({"", a.scope_idx, 5, uint8_t(a.is_real ? 3 : (a.is_var ? 1 : 0)), a.width,
                         a.has_range, a.msb, a.lsb, a.word_nex ? a.word_nex[word] : -1,
                         a.emit_fn, uint32_t(word)});
        word_items.push_back(item);
        word_arrays.push_back(array);
        // word_names may have reallocated: refresh every word's name pointer
        for (size_t k = 0; k < word_items.size(); ++k) items[word_items[k]].name = word_names[k].c_str();
        grow_item_state();
    } else {
        item -= 1;
    }
    if (!is_lxt() && !listed_item_ok(item, -1)) return;
    if (a.is_var) {
        std::printf("%s warning: %sarray word %s.%s will conflict with an escaped identifier.\n",
                    dump_title(format), is_lxt() ? "dumping " : "", full_name(a.scope_idx).c_str(),
                    items[item].name);
    }
    int dep = draw_scope(a.scope_idx);
    declare(item);
    while (dep--) up_scope();
    if (!is_lxt()) listed.insert({items[item].scope_idx, items[item].name});
}

void WaveDumper::set_dumplimit(int64_t limit) {
    if (format == DumpFormat::NONE) return;
    dump_limit = limit;
#ifdef IVL_RT_HAVE_FST
    if (fst_ctx && limit > 0) fstWriterSetDumpSizeLimit(fst_ctx, uint64_t(limit));
#endif
}

bool WaveDumper::limit_reached() {
    if (dump_full) return true;
    if (vcd_fp) dump_full = std::ftell(vcd_fp) + long(vcd_pos) > dump_limit;
#ifdef IVL_RT_HAVE_LXT
    else if (lxt_ctx) dump_full = std::ftell(lxt_ctx->handle) > dump_limit;
#endif
#ifdef IVL_RT_HAVE_LXT2
    else if (lxt2_ctx) dump_full = std::ftell(lxt2_ctx->handle) > dump_limit;
#endif
#ifdef IVL_RT_HAVE_FST
    else if (fst_ctx) dump_full = fstWriterGetDumpSizeLimitReached(fst_ctx) != 0;
#endif
    if (dump_full) {
        std::printf("WARNING: Dump file limit (%lld bytes) exceeded.\n",
                    static_cast<long long>(dump_limit));
        if (vcd_fp) {
            char buf[96];
            int n = std::snprintf(buf, sizeof(buf), "$comment Dump file limit (%lld bytes) exceeded. $end\n",
                                  static_cast<long long>(dump_limit));
            vcd_write(buf, size_t(n));
        }
    }
    return dump_full;
}

static constexpr std::array<uint64_t, 256> make_byte_to_ascii_msb() noexcept {
    std::array<uint64_t, 256> tbl{};
    for (uint32_t v = 0; v < 256; ++v) {
        uint64_t packed = 0;
        for (uint32_t k = 0; k < 8; ++k) {
            uint64_t ch = ((v >> (7U - k)) & 1U) ? uint64_t('1') : uint64_t('0');
            packed |= (ch << (k * 8U));
        }
        tbl[v] = packed;
    }
    return tbl;
}

static constexpr auto k_byte_to_ascii_msb = make_byte_to_ascii_msb();

void WaveDumper::vcd_time(uint64_t t) {
    char tbuf[32];
    char* end = tbuf + sizeof(tbuf);
    char* q = end;
    *--q = '\n';
    do {
        *--q = char('0' + (t % 10ULL));
        t /= 10ULL;
    } while (t != 0);
    *--q = '#';
    vcd_write(q, size_t(end - q));
}

// Write the time record for cur_time if it has not been written yet.
void WaveDumper::stamp() {
    if (cur_time == last_time) return;
    last_time = cur_time;
    if (vcd_fp) vcd_time(cur_time);
#ifdef IVL_RT_HAVE_LXT
    else if (lxt_ctx) lt_set_time64(lxt_ctx, cur_time);
#endif
#ifdef IVL_RT_HAVE_LXT2
    else if (lxt2_ctx) lxt2_wr_set_time64(lxt2_ctx, cur_time);
#endif
#ifdef IVL_RT_HAVE_FST
    else if (fst_ctx) {
        if (format == DumpFormat::FST_LZ4 && fst_bytes_since_flush >= (4U << 20)) {
            fstWriterFlushContext(fst_ctx);
            fst_bytes_since_flush = 0;
        }
        fstWriterEmitTimeChange(fst_ctx, cur_time);
    }
#endif
}

void WaveDumper::emit_item(void* sim, uint32_t i) {
    items[i].emit_fn(sim, *this, i);
}

// Emit every tracked value (checkpoint); upstream walks newest first, except
// for LXT2.
void WaveDumper::emit_tracked(void* sim) {
    for (size_t k = tracked.size(); k > 0; --k) {
        uint32_t i = tracked[format == DumpFormat::LXT2 ? tracked.size() - k : k - 1];
        var_flags[i] = 1;
        polled_last[i].clear();
        emit_item(sim, i);
    }
    // LXT/LXT2 keep pending changes queued, so they are not queued twice
    if (is_lxt()) {
        for (uint32_t i : dirty_list) var_flags[i] = 2;
    }
}

// Array words are compared with the last value written instead of being marked.
bool WaveDumper::poll_changed(uint32_t i, const char* text) {
    if (items[i].group != 5) return true;
    if (polled_last[i] == text) return false;
    polled_last[i] = text;
    stamp();
    return true;
}

void WaveDumper::flush_rosync(void* sim, uint64_t now) {
    if (status == 0 || format == DumpFormat::NONE) return;
    cur_time = now;
    if (status == 1) {
        status = 2;
        dumpvars_time = now;
        last_time = now;
        if (vcd_fp) vcd_puts("$enddefinitions $end\n");
        set_lxt_space();
        for (uint32_t i : tracked) var_flags[i] = 1;
        if (!dump_off) {
            if (vcd_fp) {
                vcd_puts("$comment Show the parameter values. $end\n$dumpall\n");
                for (size_t k = consts.size(); k > 0; --k) emit_item(sim, consts[k - 1]);
                vcd_puts("$end\n");
                vcd_time(now);
                vcd_puts("$dumpvars\n");
                emit_tracked(sim);
                vcd_puts("$end\n");
            }
#ifdef IVL_RT_HAVE_FST
            else if (fst_ctx) {
                fstWriterEmitTimeChange(fst_ctx, now);
                for (size_t k = consts.size(); k > 0; --k) emit_item(sim, consts[k - 1]);
                emit_tracked(sim);
            }
#endif
            if (is_lxt()) {
#ifdef IVL_RT_HAVE_LXT
                if (lxt_ctx) lt_set_time64(lxt_ctx, now);
#endif
#ifdef IVL_RT_HAVE_LXT2
                if (lxt2_ctx && now != 0) lxt2_wr_set_time64(lxt2_ctx, now);
#endif
                emit_tracked(sim);
            }
        }
        dirty_list.clear();
        return;
    }

    if (!dirty_list.empty()) {
        stamp();
        // The LXT dumpers write the newest change first
        if (is_lxt()) std::reverse(dirty_list.begin(), dirty_list.end());
        for (uint32_t i : dirty_list) {
            var_flags[i] = 1;
            emit_item(sim, i);
        }
        dirty_list.clear();
    }
    if (!polled.empty() && !dump_off && !dump_full && !(dump_limit > 0 && limit_reached())) {
        for (uint32_t i : polled) emit_item(sim, i);
    }
}

void WaveDumper::emit_vec4_words(uint32_t vid, uint32_t width, const uint64_t* a, const uint64_t* b) {
    static constexpr char B4[4] = {'0', '1', 'z', 'x'};
    char stack_buf[512];
    std::string heap_buf;
    char* p = stack_buf;
    if (width + 4 > sizeof(stack_buf)) {
        heap_buf.resize(width + 4);
        p = heap_buf.data();
    }

    bool all_2state = true;
    uint32_t nw = (width + 63U) >> 6;
    for (uint32_t w = 0; w < nw; ++w) {
        if (b[w] != 0) {
            all_2state = false;
            break;
        }
    }

    if (all_2state) {
        uint32_t out_idx = 0;
        uint32_t rem = width & 7U;
        for (uint32_t i = 0; i < rem; ++i) {
            uint32_t bit = width - 1U - i;
            p[out_idx++] = char('0' + ((a[bit >> 6] >> (bit & 63U)) & 1ULL));
        }
        for (uint32_t bit = width - rem; bit > 0; bit -= 8U) {
            uint32_t lsb = bit - 8U;
            uint8_t byte = uint8_t((a[lsb >> 6] >> (lsb & 63U)) & 0xFFU);
            std::memcpy(p + out_idx, &k_byte_to_ascii_msb[byte], 8);
            out_idx += 8U;
        }
    } else {
        for (uint32_t i = 0; i < width; ++i) {
            uint32_t bit = width - 1U - i;
            uint32_t w = bit >> 6, sh = bit & 63U;
            uint8_t v = uint8_t(((a[w] >> sh) & 1ULL) | (((b[w] >> sh) & 1ULL) << 1));
            p[i] = B4[v];
        }
    }
    p[width] = '\0';
    if (!poll_changed(vid, p)) return;

    if (format == DumpFormat::VCD && vcd_fp) {
        const std::string& id = vcd_ids[vid];
        if (width == 1) {
            size_t need = 2 + id.size();
            if (vcd_pos + need > vcd_buf.size()) vcd_flush_buf();
            char* dst = vcd_buf.data() + vcd_pos;
            dst[0] = p[0];
            std::memcpy(dst + 1, id.data(), id.size());
            dst[1 + id.size()] = '\n';
            vcd_pos += need;
        } else {
            // Exact Icarus truncate_bitvec compression
            const char* s = p;
            char r = *s;
            if (r != '1') {
                s++;
                for (;; ++s) {
                    char l = r;
                    r = *s;
                    if (!r) { s -= 1; break; }
                    if (l != r) {
                        if (!(l == '0' && r == '1')) s -= 1;
                        break;
                    }
                }
            }
            size_t blen = size_t((p + width) - s);
            size_t need = blen + id.size() + 3;
            if (vcd_pos + need > vcd_buf.size()) vcd_flush_buf();
            if (need <= vcd_buf.size()) {
                char* dst = vcd_buf.data() + vcd_pos;
                *dst++ = 'b';
                std::memcpy(dst, s, blen); dst += blen;
                *dst++ = ' ';
                std::memcpy(dst, id.data(), id.size()); dst += id.size();
                *dst++ = '\n';
                vcd_pos += need;
            } else {
                vcd_putc('b');
                vcd_write(s, blen);
                vcd_putc(' ');
                vcd_write(id.data(), id.size());
                vcd_putc('\n');
            }
        }
    }
#ifdef IVL_RT_HAVE_FST
    else if (fst_ctx) {
        fstWriterEmitValueChange(fst_ctx, fst_handles[vid], p);
        fst_bytes_since_flush += width + 12;
    }
#endif
#ifdef IVL_RT_HAVE_LXT
    else if (lxt_ctx) {
        lt_emit_value_bit_string(lxt_ctx, static_cast<struct lt_symbol*>(lxt_syms[vid]), 0, p);
    }
#endif
#ifdef IVL_RT_HAVE_LXT2
    else if (lxt2_ctx) {
        lxt2_wr_emit_value_bit_string(lxt2_ctx, static_cast<struct lxt2_wr_symbol*>(lxt_syms[vid]), 0, p);
    }
#endif
}

void WaveDumper::emit_real(uint32_t vid, double val) {
    char buf[64];
    int n = std::snprintf(buf, sizeof(buf), "r%.16g ", val);
    if (!poll_changed(vid, buf)) return;
    if (vcd_fp) {
        vcd_write(buf, size_t(n));
        vcd_puts(vcd_ids[vid].c_str());
        vcd_putc('\n');
    }
#ifdef IVL_RT_HAVE_FST
    else if (fst_ctx) {
        fstWriterEmitValueChange(fst_ctx, fst_handles[vid], &val);
        fst_bytes_since_flush += 20;
    }
#endif
#ifdef IVL_RT_HAVE_LXT
    else if (lxt_ctx) {
        lt_emit_value_double(lxt_ctx, static_cast<struct lt_symbol*>(lxt_syms[vid]), 0, val);
    }
#endif
#ifdef IVL_RT_HAVE_LXT2
    else if (lxt2_ctx) {
        lxt2_wr_emit_value_double(lxt2_ctx, static_cast<struct lxt2_wr_symbol*>(lxt_syms[vid]), 0, val);
    }
#endif
}

void WaveDumper::emit_event(uint32_t vid) {
    if (vcd_fp) {
        vcd_putc('1');
        vcd_puts(vcd_ids[vid].c_str());
        vcd_putc('\n');
    }
#ifdef IVL_RT_HAVE_FST
    else if (fst_ctx) {
        fstWriterEmitValueChange(fst_ctx, fst_handles[vid], "1");
        fst_bytes_since_flush += 13;
    }
#endif
}

void WaveDumper::set_dumpoff(void* sim, uint64_t now) {
    (void)sim;
    if (format == DumpFormat::NONE || dump_off) return;
    dump_off = true;
    if (status != 2) return;
    cur_time = now;
    stamp();
    if (vcd_fp) {
        vcd_puts("$dumpoff\n");
        for (size_t k = tracked.size(); k > 0; --k) {
            uint32_t i = tracked[k - 1];
            if (items[i].kind == 4) continue;
            if (items[i].kind == 3) vcd_puts("rNaN ");
            else if (items[i].width == 1) vcd_putc('x');
            else vcd_puts("bx ");
            vcd_puts(vcd_ids[i].c_str());
            vcd_putc('\n');
        }
        vcd_puts("$end\n");
    }
    if (is_lxt()) {
#ifdef IVL_RT_HAVE_LXT
        if (lxt_ctx) lt_set_dumpoff(lxt_ctx);
#endif
#ifdef IVL_RT_HAVE_LXT2
        if (lxt2_ctx) lxt2_wr_set_dumpoff(lxt2_ctx);
#endif
        static char x[] = "x";
        for (size_t k = tracked.size(); k > 0; --k) {
            uint32_t i = tracked[format == DumpFormat::LXT2 ? tracked.size() - k : k - 1];
            if (items[i].kind == 3) continue;
#ifdef IVL_RT_HAVE_LXT
            if (lxt_ctx) lt_emit_value_bit_string(lxt_ctx, static_cast<struct lt_symbol*>(lxt_syms[i]), 0, x);
#endif
#ifdef IVL_RT_HAVE_LXT2
            if (lxt2_ctx) lxt2_wr_emit_value_bit_string(lxt2_ctx, static_cast<struct lxt2_wr_symbol*>(lxt_syms[i]), 0, x);
#endif
        }
        (void)x;
    }
#ifdef IVL_RT_HAVE_FST
    else if (fst_ctx) {
        fstWriterEmitDumpActive(fst_ctx, 0);
        std::string xs;
        double nan = std::strtod("NaN", nullptr);
        for (size_t k = tracked.size(); k > 0; --k) {
            uint32_t i = tracked[k - 1];
            if (items[i].kind == 4) continue;
            if (items[i].kind == 3) {
                fstWriterEmitValueChange(fst_ctx, fst_handles[i], &nan);
            } else {
                xs.assign(items[i].width, 'x');
                fstWriterEmitValueChange(fst_ctx, fst_handles[i], xs.c_str());
            }
        }
    }
#endif
}

void WaveDumper::set_dumpon(void* sim, uint64_t now) {
    if (format == DumpFormat::NONE || !dump_off) return;
    dump_off = false;
    if (status != 2) return;
    cur_time = now;
    stamp();
    if (!is_lxt()) dirty_list.clear();
#ifdef IVL_RT_HAVE_LXT
    if (lxt_ctx) lt_set_dumpon(lxt_ctx);
#endif
#ifdef IVL_RT_HAVE_LXT2
    if (lxt2_ctx) lxt2_wr_set_dumpon(lxt2_ctx);
#endif
    if (vcd_fp) vcd_puts("$dumpon\n");
#ifdef IVL_RT_HAVE_FST
    else if (fst_ctx) fstWriterEmitDumpActive(fst_ctx, 1);
#endif
    emit_tracked(sim);
    if (vcd_fp) vcd_puts("$end\n");
}

void WaveDumper::dumpall(void* sim, uint64_t now) {
    if (status != 2 || dump_off) return;
    cur_time = now;
    stamp();
    if (!is_lxt()) dirty_list.clear();
    if (vcd_fp) vcd_puts("$dumpall\n");
    emit_tracked(sim);
    if (vcd_fp) vcd_puts("$end\n");
}

void WaveDumper::dumpflush() {
    if (vcd_fp) {
        vcd_flush_buf();
        std::fflush(vcd_fp);
    }
#ifdef IVL_RT_HAVE_FST
    else if (fst_ctx) {
        // fstapi's parallel writer corrupts the file when flushed on demand
        // (small sections), so stay serial once $dumpflush has been used.
#ifdef FST_WRITER_PARALLEL
        fstWriterSetParallelMode(fst_ctx, 0);
#endif
        fstWriterFlushContext(fst_ctx);
    }
#endif
#ifdef IVL_RT_HAVE_LXT2
    if (lxt2_ctx) lxt2_wr_flush(lxt2_ctx);
#endif
}

void WaveDumper::close(uint64_t now) {
    if (status == 1) set_lxt_space();
    if (status == 2 && !dump_off && !dump_full) {
        cur_time = now;
        stamp();
    }
    if (vcd_fp) {
        vcd_flush_buf();
        std::fclose(vcd_fp);
        vcd_fp = nullptr;
    }
#ifdef IVL_RT_HAVE_FST
    if (fst_ctx) {
        fstWriterClose(fst_ctx);
        fst_ctx = nullptr;
    }
#endif
#ifdef IVL_RT_HAVE_LXT
    if (lxt_ctx) {
        lt_close(lxt_ctx);
        lxt_ctx = nullptr;
    }
#endif
#ifdef IVL_RT_HAVE_LXT2
    if (lxt2_ctx) {
        lxt2_wr_close(lxt2_ctx);
        lxt2_ctx = nullptr;
    }
#endif
}

// ---------------------------------------------------------------------------
// Formatting ($display / $write / $strobe / $monitor) & System Helpers
// ---------------------------------------------------------------------------
static uint8_t arg_get_bit(const FmtArg& arg, uint32_t idx) noexcept {
    if (arg.kind == FmtArg::TIME || arg.kind == FmtArg::STIME) {
        return (idx < arg.width && ((arg.tval >> idx) & 1ULL)) ? BIT4_1 : BIT4_0;
    }
    if (arg.kind != FmtArg::VEC4 || !arg.a || !arg.b || idx >= arg.width) return BIT4_0;
    uint32_t w = idx >> 6, sh = idx & 63;
    return uint8_t(((arg.a[w] >> sh) & 1ULL) | (((arg.b[w] >> sh) & 1ULL) << 1));
}

static int calc_dec_size(uint32_t wid, bool is_signed) noexcept {
    if (wid == 0) return 1;
    // Exact match to vpi/sys_display.c calc_dec_size
    uint32_t w = is_signed ? (wid - 1) : wid;
    int r = int((uint64_t(w) * 146ULL + 484ULL) / 485ULL);
    if (is_signed) r += 1;
    return r;
}

static std::string format_vec4_bin(const FmtArg& arg) {
    static constexpr char B4[4] = {'0', '1', 'z', 'x'};
    std::string s(arg.width, '0');
    for (uint32_t i = 0; i < arg.width; ++i) {
        s[arg.width - 1 - i] = B4[arg_get_bit(arg, i)];
    }
    return s;
}

static std::string format_vec4_hex(const FmtArg& arg, bool upper) {
    uint32_t ndig = (arg.width + 3) / 4;
    if (ndig == 0) return "0";
    std::string s(ndig, '0');
    const char* hex = upper ? "0123456789ABCDEF" : "0123456789abcdef";
    for (uint32_t d = 0; d < ndig; ++d) {
        uint32_t base = d * 4;
        uint32_t lim = std::min(4U, arg.width - base);
        unsigned val = 0;
        unsigned nx = 0, nz = 0;
        for (uint32_t b = 0; b < lim; ++b) {
            uint8_t bit = arg_get_bit(arg, base + b);
            if (bit == BIT4_1) val |= (1U << b);
            else if (bit == BIT4_X) nx++;
            else if (bit == BIT4_Z) nz++;
        }
        char ch;
        if (nx == lim) ch = 'x';
        else if (nz == lim) ch = 'z';
        else if (nx > 0) ch = 'X';
        else if (nz > 0) ch = 'Z';
        else ch = hex[val];
        s[ndig - 1 - d] = ch;
    }
    return s;
}

static std::string format_vec4_oct(const FmtArg& arg) {
    uint32_t ndig = (arg.width + 2) / 3;
    if (ndig == 0) return "0";
    std::string s(ndig, '0');
    for (uint32_t d = 0; d < ndig; ++d) {
        uint32_t base = d * 3;
        uint32_t lim = std::min(3U, arg.width - base);
        unsigned val = 0;
        unsigned nx = 0, nz = 0;
        for (uint32_t b = 0; b < lim; ++b) {
            uint8_t bit = arg_get_bit(arg, base + b);
            if (bit == BIT4_1) val |= (1U << b);
            else if (bit == BIT4_X) nx++;
            else if (bit == BIT4_Z) nz++;
        }
        char ch;
        if (nx == lim) ch = 'x';
        else if (nz == lim) ch = 'z';
        else if (nx > 0) ch = 'X';
        else if (nz > 0) ch = 'Z';
        else ch = char('0' + val);
        s[ndig - 1 - d] = ch;
    }
    return s;
}

static std::string format_vec4_dec(const FmtArg& arg) {
    uint32_t nx = 0, nz = 0;
    for (uint32_t i = 0; i < arg.width; ++i) {
        uint8_t bit = arg_get_bit(arg, i);
        if (bit == BIT4_X) nx++;
        else if (bit == BIT4_Z) nz++;
    }
    if (nx == arg.width) return "x";
    if (nz == arg.width) return "z";
    if (nx > 0) return "X";
    if (nz > 0) return "Z";

    char buf[32];
    if (arg.width <= 64) {
        uint64_t mask = (arg.width == 64) ? ~0ULL : ((1ULL << arg.width) - 1ULL);
        uint64_t v = arg.a[0] & mask;
        if (arg.is_signed && (v & (1ULL << (arg.width - 1)))) {
            if (arg.width < 64) v |= ~mask;
            std::snprintf(buf, sizeof(buf), "%lld", static_cast<long long>(static_cast<int64_t>(v)));
        } else {
            std::snprintf(buf, sizeof(buf), "%llu", static_cast<unsigned long long>(v));
        }
        return std::string(buf);
    }

    // Wide >64-bit decimal conversion
    uint32_t nw = (arg.width + 63) / 64;
    std::vector<uint64_t> tmp(arg.a, arg.a + nw);
    uint32_t top_bits = (arg.width % 64 == 0) ? 64 : (arg.width % 64);
    uint64_t top_mask = (top_bits == 64) ? ~0ULL : ((1ULL << top_bits) - 1ULL);
    tmp[nw - 1] &= top_mask;

    __extension__ using u128 = unsigned __int128;
    bool neg = arg.is_signed && ((tmp[nw - 1] & (1ULL << (top_bits - 1))) != 0);
    if (neg) {
        u128 carry = 1;
        for (uint32_t i = 0; i < nw; ++i) {
            uint64_t inv = ~tmp[i];
            if (i + 1 == nw) inv &= top_mask;
            u128 sum = u128(inv) + carry;
            tmp[i] = uint64_t(sum);
            carry = sum >> 64;
        }
        tmp[nw - 1] &= top_mask;
    }

    std::string digits;
    for (;;) {
        bool any = false;
        uint64_t rem = 0;
        for (int i = int(nw) - 1; i >= 0; --i) {
            u128 cur = (u128(rem) << 64) | tmp[i];
            tmp[i] = uint64_t(cur / 10);
            rem = uint64_t(cur % 10);
            if (tmp[i] != 0) any = true;
        }
        digits.push_back(char('0' + rem));
        if (!any) break;
    }
    if (neg) digits.push_back('-');
    std::reverse(digits.begin(), digits.end());
    return digits;
}

static std::string format_vec4_str(const FmtArg& arg) {
    uint32_t nbytes = (arg.width + 7) / 8;
    std::string s;
    s.reserve(nbytes);
    for (int b = int(nbytes) - 1; b >= 0; --b) {
        uint8_t ch = 0;
        for (uint32_t bit = 0; bit < 8; ++bit) {
            uint32_t idx = uint32_t(b) * 8 + bit;
            if (idx < arg.width && arg_get_bit(arg, idx) == BIT4_1) ch |= uint8_t(1U << bit);
        }
        if (ch == 0 && s.empty()) continue;
        s.push_back(ch ? char(ch) : ' ');
    }
    return s;
}

static std::string format_scalar8_str(uint8_t s8) {
    static constexpr char kStrChar1Table[257] =
        ".HS1M222" "W3333333" "L4444444" "44444444"
        "P5555555" "55555555" "55555555" "55555555"
        "S6666666" "66666666" "66666666" "66666666"
        "66666666" "66666666" "66666666" "66666666"
        "S7777777" "77777777" "77777777" "77777777"
        "77777777" "77777777" "77777777" "77777777"
        "77777777" "77777777" "77777777" "77777777"
        "77777777" "77777777" "77777777" "77777777";
    static constexpr char kStrChar2Table[257] =
        ".im0e010" "e0102010" "a0102010" "30102010"
        "u0102010" "30102010" "40102010" "30102010"
        "t0102010" "30102010" "40102010" "30102010"
        "50102010" "30102010" "40102010" "30102010"
        "u0102010" "30102010" "40102010" "30102010"
        "50102010" "30102010" "40102010" "30102010"
        "60102010" "30102010" "40102010" "30102010"
        "50102010" "30102010" "40102010" "30102010";

    uint8_t b4 = scalar8_to_bit4(s8);
    if (b4 == BIT4_Z) return "HiZ";

    unsigned s0_raw = s8 & 7U;
    unsigned s1_raw = (s8 >> 4) & 7U;
    unsigned s0_mask = 1U << s0_raw;
    unsigned s1_mask = 1U << s1_raw;

    char buf[4] = {'.', '.', '.', '\0'};
    if (b4 == BIT4_0) {
        unsigned sm = s0_mask | s1_mask;
        buf[0] = kStrChar1Table[sm];
        buf[1] = kStrChar2Table[sm];
        buf[2] = '0';
    } else if (b4 == BIT4_1) {
        unsigned sm = s0_mask | s1_mask;
        buf[0] = kStrChar1Table[sm];
        buf[1] = kStrChar2Table[sm];
        buf[2] = '1';
    } else {
        if (s0_raw == 0) {
            buf[0] = kStrChar1Table[s1_mask];
            buf[1] = kStrChar2Table[s1_mask];
            buf[2] = 'H';
        } else if (s1_raw == 0) {
            buf[0] = kStrChar1Table[s0_mask];
            buf[1] = kStrChar2Table[s0_mask];
            buf[2] = 'L';
        } else if (s0_raw == s1_raw) {
            buf[0] = kStrChar1Table[s0_mask];
            buf[1] = kStrChar2Table[s0_mask];
            buf[2] = 'X';
        } else {
            buf[0] = char('0' + s0_raw);
            buf[1] = char('0' + s1_raw);
            buf[2] = 'X';
        }
    }
    return std::string(buf, 3);
}

static double arg_vec4_to_real(const FmtArg& a) noexcept {
    if (a.width == 0 || !a.a || !a.b) return 0.0;
    bool is_signed = a.is_signed && (arg_get_bit(a, a.width - 1) == BIT4_1);
    double res = 0.0;
    if (is_signed) {
        uint8_t carry = BIT4_1;
        for (uint32_t idx = 0; idx < a.width; ++idx) {
            uint8_t b = arg_get_bit(a, idx);
            uint8_t inv = (b == BIT4_0) ? BIT4_1 : (b == BIT4_1 ? BIT4_0 : BIT4_X);
            if (inv >= 2 || carry >= 2) {
                carry = BIT4_X;
            } else {
                uint8_t sum = inv + carry;
                if (sum == 1) {
                    carry = BIT4_0;
                    res += std::ldexp(1.0, int(idx));
                } else if (sum == 2) {
                    carry = BIT4_1;
                }
            }
        }
        res *= -1.0;
    } else {
        for (uint32_t idx = 0; idx < a.width; ++idx) {
            if (arg_get_bit(a, idx) == BIT4_1) {
                res += std::ldexp(1.0, int(idx));
            }
        }
    }
    return res;
}

static uint64_t pow10_u64(int e) noexcept {
    uint64_t r = 1;
    while (e > 0) { r *= 10; --e; }
    return r;
}

struct TimeformatInfo {
    int units = 0;
    int prec = 0;
    std::string suff;
    int width = 20;
    bool initialized = false;
};

static TimeformatInfo g_timeformat;

void reset_timeformat(int design_prec) noexcept {
    g_timeformat.units = design_prec;
    g_timeformat.prec = 0;
    g_timeformat.suff.clear();
    g_timeformat.width = 20;
    g_timeformat.initialized = true;
}

void set_timeformat(int units, int prec, const char* suff, int width) noexcept {
    g_timeformat.units = units;
    g_timeformat.prec = prec;
    g_timeformat.suff = suff ? suff : "";
    g_timeformat.width = width;
    g_timeformat.initialized = true;
}

// Port of vpi/sys_display.c get_time()
static std::string get_time(const std::string& val_str, int prec, int time_units) {
    int shift = time_units - g_timeformat.units;
    const char* value = val_str.c_str();

    // Strip any leading zeros, but leave a single zero.
    while (value[0] == '0' && value[1] != '\0') value += 1;

    std::string rtn;
    if (shift >= 0) {
        rtn = value;
        // Shift only non-zero values.
        while (shift > 0 && value[0] != '0') {
            rtn.push_back('0');
            shift -= 1;
        }
        if (prec > 0) rtn.push_back('.');
        while (prec > 0) {
            rtn.push_back('0');
            prec -= 1;
        }
    } else {
        int len = int(std::strlen(value));
        int head = len + shift;
        if (head > 0) {
            rtn.assign(value, size_t(head));
            if (prec > 0) {
                rtn.push_back('.');
                int avail = len - head;
                int take = (prec < avail) ? prec : avail;
                if (take > 0) rtn.append(value + head, size_t(take));
                int tail = prec + shift;
                while (tail > 0) {
                    rtn.push_back('0');
                    tail -= 1;
                }
            }
        } else {
            rtn = "0";
            if (prec > 0) rtn.push_back('.');
            head = -head;
            if (head > prec) head = prec;
            while (head > 0) {
                rtn.push_back('0');
                head -= 1;
            }
            int tail = prec + len + shift;
            if (tail > 0) {
                int take = (tail < len) ? tail : len;
                rtn.append(value, size_t(take));
                int tz = prec + shift + 1 - len;
                while (tz > 0) {
                    rtn.push_back('0');
                    tz -= 1;
                }
            }
        }
    }

    rtn.append(g_timeformat.suff);
    return rtn;
}

// Port of vpi/sys_display.c get_time_real()
static std::string get_time_real(double value, int prec, int time_units) {
    if (time_units >= g_timeformat.units) {
        value *= std::pow(10.0, double(time_units - g_timeformat.units));
    } else {
        value /= std::pow(10.0, double(g_timeformat.units - time_units));
    }
    int len = std::snprintf(nullptr, 0, "%0.*f%s", prec, value, g_timeformat.suff.c_str());
    if (len < 0) return {};
    std::string rtn(size_t(len), '\0');
    std::snprintf(rtn.data(), size_t(len) + 1, "%0.*f%s", prec, value, g_timeformat.suff.c_str());
    return rtn;
}

static void emit_padded(std::string& out, const std::string& val, int width, bool ljust, char pad_ch = ' ') {
    if (width <= 0 || int(val.size()) >= width) {
        out.append(val);
        return;
    }
    size_t pad = size_t(width - int(val.size()));
    if (ljust) {
        out.append(val);
        out.append(pad, ' ');
    } else {
        out.append(pad, pad_ch);
        out.append(val);
    }
}

static inline bool is_real_kind(FmtArg::Kind k) noexcept {
    return k == FmtArg::REAL || k == FmtArg::REALTIME;
}

static inline bool is_time_kind(FmtArg::Kind k) noexcept {
    return k == FmtArg::TIME || k == FmtArg::STIME;
}

static std::string printf_str(const char* fmt, ...) {
    va_list ap, ap2;
    va_start(ap, fmt);
    va_copy(ap2, ap);
    int len = std::vsnprintf(nullptr, 0, fmt, ap);
    va_end(ap);
    std::string s(len > 0 ? size_t(len) : 0, '\0');
    if (len > 0) std::vsnprintf(s.data(), size_t(len) + 1, fmt, ap2);
    va_end(ap2);
    return s;
}

// vpi_printf-style diagnostics go to stdout, interleaved with the output.
static void fmt_warning(const char* file, unsigned line, const char* what,
                        const char* task, const std::string& spec) {
    std::fprintf(stdout, "WARNING: %s:%u: %s %s%s.\n", file, line, what, task, spec.c_str());
}

// One conversion specification of a format string. Mirrors get_format()
// and get_format_char() in vpi/sys_display.c.
struct FmtSpec {
    bool ljust = false, plus = false, ld_zero = false;
    int width = -1, prec = -1;
    char spec = '\0';

    std::string text() const {
        std::string t = "<%";
        if (ljust) t += '-';
        if (plus) t += '+';
        if (ld_zero) t += '0';
        if (width != -1) t += std::to_string(width);
        if (prec != -1) t += "." + std::to_string(prec);
        if (spec) t += spec;
        return t + ">";
    }
};

static const char* parse_spec(const char* p, FmtSpec& f) noexcept {
    auto digits = [&p]() {
        int v = 0;
        while (std::isdigit(static_cast<unsigned char>(*p))) v = v * 10 + (*p++ - '0');
        return v;
    };
    while (*p == '-' || *p == '+') {
        if (*p == '-') f.ljust = true;
        else f.plus = true;
        ++p;
    }
    if (*p == '0') { f.ld_zero = true; ++p; }
    if (std::isdigit(static_cast<unsigned char>(*p))) f.width = digits();
    if (*p == '.') { ++p; f.prec = digits(); }
    f.spec = *p;
    if (*p) ++p;
    return p;
}

static std::string strip_zeros(const std::string& s) {
    size_t pos = 0;
    while (pos + 1 < s.size() && s[pos] == '0') ++pos;
    return s.substr(pos);
}

// Format one argument for a specification that consumes one.
static void format_arg(std::string& out, const FmtSpec& f, char lspec, const FmtArg& arg,
                       int scope_units, int scope_prec,
                       const char* task, const char* file, unsigned line) {
    FmtArg a = arg;
    // Strings, strengths and times are plain vectors to most conversions.
    std::vector<uint64_t> wa, wb;
    if (a.kind == FmtArg::STR && lspec != 's') {
        size_t len = a.width > 0 ? size_t(a.width) : (a.sval ? std::strlen(a.sval) : 0);
        uint32_t sw = len ? uint32_t(len * 8) : 8U;
        wa.assign((sw + 63U) / 64U, 0ULL);
        wb.assign(wa.size(), 0ULL);
        for (size_t i = 0; i < len; ++i) {
            size_t bit = (len - 1 - i) * 8;
            wa[bit >> 6] |= uint64_t(static_cast<uint8_t>(a.sval[i])) << (bit & 63U);
        }
        a = FmtArg{FmtArg::VEC4, sw, false, wa.data(), wb.data(), 0.0, nullptr, 0, 0};
    } else if (is_time_kind(a.kind) && std::strchr("scvuz", lspec)) {
        wa.assign(1, a.tval);
        wb.assign(1, 0ULL);
        a = FmtArg{FmtArg::VEC4, a.width, false, wa.data(), wb.data(), 0.0, nullptr, 0, 0};
    } else if (a.kind == FmtArg::STRENGTH && lspec != 'v') {
        uint8_t bit = scalar8_to_bit4(a.s8);
        wa.assign(1, bit & 1U);
        wb.assign(1, (bit >> 1) & 1U);
        a = FmtArg{FmtArg::VEC4, 1, false, wa.data(), wb.data(), 0.0, nullptr, 0, 0};
    }

    bool real = is_real_kind(a.kind);
    bool ljust = f.ljust;
    int width = f.width;

    switch (lspec) {
    case 'b':
    case 'o':
    case 'h':
    case 'x': {
        std::string s;
        if (real) {
            // A real is rounded to an integer and printed without padding.
            unsigned long long v = static_cast<unsigned long long>(std::llround(a.dval));
            if (lspec == 'o') s = printf_str("%llo", v);
            else if (lspec != 'b') s = printf_str("%llx", v);
            else {
                Vec4<64> rv = real_to_vec4<64>(a.dval);
                s = format_vec4_bin(make_arg(rv, false));
                if (a.kind != FmtArg::REALTIME) s = strip_zeros(s);
            }
        } else if (is_time_kind(a.kind)) {
            unsigned long long v = a.tval;
            if (lspec == 'o') s = printf_str("%llo", v);
            else if (lspec != 'b') s = printf_str("%llx", v);
            else {
                Vec4<64> tv;
                tv.a = a.tval;
                tv.b = 0;
                s = format_vec4_bin(make_arg(tv, false));
            }
        } else {
            s = (lspec == 'b') ? format_vec4_bin(a)
              : (lspec == 'o') ? format_vec4_oct(a) : format_vec4_hex(a, false);
        }
        char pad = ' ';
        if (f.ld_zero) {
            if (width < 0 || ljust) s = strip_zeros(s);
            else pad = '0';
        }
        emit_padded(out, s, width, ljust, pad);
        break;
    }
    case 'c': {
        unsigned ch = 0;
        if (real) {
            ch = unsigned(std::llround(a.dval));
        } else {
            for (uint32_t i = 0; i < 8; ++i) {
                if (arg_get_bit(a, i) == BIT4_1) ch |= 1U << i;
            }
        }
        emit_padded(out, std::string(1, char(ch)), width, ljust, f.ld_zero ? '0' : ' ');
        break;
    }
    case 'd': {
        std::string s;
        int def_w = 0;
        if (is_time_kind(a.kind)) {
            s = std::to_string(a.tval);
            def_w = (a.kind == FmtArg::STIME) ? 10 : 20;
        } else if (real) {
            s = std::isnan(a.dval) ? std::string("nan") : printf_str("%0.0f", std::round(a.dval));
        } else {
            s = format_vec4_dec(a);
            def_w = calc_dec_size(a.width, a.is_signed);
        }
        if (width < 0) width = f.ld_zero ? 0 : def_w;
        bool neg = !s.empty() && s[0] == '-';
        if (f.plus && !neg) s.insert(0, 1, '+');
        if (f.ld_zero && !ljust && int(s.size()) < width) {
            s.insert((neg || f.plus) ? 1 : 0, size_t(width) - s.size(), '0');
        }
        emit_padded(out, s, width, ljust);
        break;
    }
    case 'e':
    case 'f':
    case 'g': {
        double dv = 0.0;
        if (real) dv = a.dval;
        else if (is_time_kind(a.kind)) dv = double(a.tval);
        else dv = arg_vec4_to_real(a);
        std::string cf = f.text();
        cf = cf.substr(1, cf.size() - 2);
        if (cf.back() == 'F') cf.back() = 'f';
        out.append(printf_str(cf.c_str(), dv));
        break;
    }
    case 's': {
        if (real) {
            fmt_warning(file, line, "incompatible value for", task, f.text());
            out.append(f.text());
            break;
        }
        std::string s;
        int def_w = 0;
        if (a.kind == FmtArg::STR) {
            size_t raw_len = (a.width > 0) ? size_t(a.width) : (a.sval ? std::strlen(a.sval) : 0);
            s.reserve(raw_len);
            for (size_t k = 0; k < raw_len; ++k) {
                char ch = a.sval[k];
                if (ch == '\0' && s.empty()) continue;
                s.push_back(ch ? ch : ' ');
            }
            def_w = int(raw_len);
        } else {
            s = format_vec4_str(a);
            def_w = int((a.width + 7) / 8);
        }
        if (width < 0) width = f.ld_zero ? 0 : def_w;
        emit_padded(out, s, width, ljust);
        break;
    }
    case 't': {
        // '+' is the Icarus extension that prints in the scope's time unit.
        std::string saved_suff;
        int units = scope_units;
        if (f.plus) {
            saved_suff = g_timeformat.suff;
            g_timeformat.suff = units < -12 ? " fs" : units < -9 ? " ps" : units < -6 ? " ns"
                              : units < -3 ? " us" : units < 0 ? " ms" : " s";
            units = scope_prec + (3 + (units % 3)) % 3;
        }
        int use_prec = (f.prec >= 0) ? f.prec : g_timeformat.prec;
        std::string tstr;
        if (real) tstr = get_time_real(a.dval, use_prec, units);
        else if (is_time_kind(a.kind)) tstr = get_time(std::to_string(a.tval), use_prec, units);
        else tstr = get_time(format_vec4_dec(a), use_prec, units);
        if (f.plus) g_timeformat.suff = saved_suff;

        if (width < 0) width = f.ld_zero ? 0 : g_timeformat.width;
        emit_padded(out, tstr, width, ljust, (f.ld_zero && f.width >= 0) ? '0' : ' ');
        break;
    }
    case 'u':
    case 'z': {
        // Raw 32-bit words: %u is the 2-state value, %z is aval/bval pairs.
        for (uint32_t word = 0; word < (a.width + 31) / 32; ++word) {
            uint32_t av = 0, bv = 0;
            for (uint32_t i = 0; i < 32; ++i) {
                uint8_t bit = arg_get_bit(a, word * 32 + i);
                av |= uint32_t(bit & 1U) << i;
                bv |= uint32_t(bit >> 1) << i;
            }
            if (lspec == 'u') av &= ~bv;
            out.append(reinterpret_cast<const char*>(&av), 4);
            if (lspec == 'z') out.append(reinterpret_cast<const char*>(&bv), 4);
        }
        break;
    }
    case 'v': {
        std::string s;
        if (a.kind == FmtArg::STRENGTH && a.s8v) {
            for (int bit = int(a.width) - 1; bit >= 0; --bit) {
                s.append(format_scalar8_str(a.s8v[bit]));
                if (bit > 0) s.push_back('_');
            }
        } else if (a.kind == FmtArg::STRENGTH) {
            s = format_scalar8_str(a.s8);
        } else if (real) {
            fmt_warning(file, line, "incompatible value for", task, f.text());
            out.append(f.text());
            break;
        } else {
            for (int bit = int(a.width) - 1; bit >= 0; --bit) {
                uint8_t s8 = make_scalar8(arg_get_bit(a, uint32_t(bit)), 6, 6);
                s.append(format_scalar8_str(s8));
                if (bit > 0) s.push_back('_');
            }
        }
        emit_padded(out, s, width, ljust);
        break;
    }
    }
}

void format_display(char default_fmt, bool newline, const char* scope_name,
                    int scope_units, int scope_prec, int design_prec,
                    const char* task, const char* file, unsigned line,
                    const FmtArg* args, size_t nargs) {
    if (!g_timeformat.initialized) {
        reset_timeformat(design_prec);
    }

    std::string out;
    out.reserve(256);

    size_t idx = 0;
    while (idx < nargs) {
        const FmtArg& cur = args[idx];
        if (cur.kind == FmtArg::STR) {
            const char* p = cur.sval;
            ++idx;
            while (*p) {
                if (*p != '%') {
                    out.push_back(*p++);
                    continue;
                }
                FmtSpec f;
                p = parse_spec(p + 1, f);
                char lspec = char(std::tolower(static_cast<unsigned char>(f.spec)));
                bool sized = f.ljust || f.plus || f.ld_zero || f.width != -1 || f.prec != -1;
                auto invalid = [&](bool bad) {
                    if (bad) fmt_warning(file, line, "invalid format", task, f.text());
                };

                switch (lspec) {
                case '\0':
                    fmt_warning(file, line, "a single % at the end of format string",
                                task, f.text() + " will be displayed as '%'");
                    [[fallthrough]];
                case '%':
                    invalid(sized);
                    out.push_back('%');
                    break;
                case 'm':
                    invalid(f.plus || f.prec != -1);
                    emit_padded(out, scope_name ? scope_name : "", f.width, f.ljust);
                    break;
                case 'l':
                    std::fprintf(stdout, "WARNING: %s:%u: %%%c currently unsupported %s%s.\n",
                                 file, line, f.spec, task, f.text().c_str());
                    out.append(f.text());
                    break;
                case 'b': case 'o': case 'h': case 'x': case 'c': case 'd':
                case 'e': case 'f': case 'g': case 's': case 't': case 'u':
                case 'v': case 'z': case 'p':
                    if (lspec == 'u' || lspec == 'z') invalid(sized);
                    else if (lspec == 'd') invalid(f.prec != -1);
                    else if (!std::strchr("efgt", lspec)) invalid(f.plus || f.prec != -1);
                    if (idx >= nargs) {
                        fmt_warning(file, line, "missing argument for", task, f.text());
                        out.append(f.text());
                        break;
                    }
                    format_arg(out, f, lspec, args[idx++], scope_units, scope_prec, task, file, line);
                    break;
                default:
                    fmt_warning(file, line, "unknown format", task, f.text());
                    out.append(f.text());
                    break;
                }
            }
        } else {
            ++idx;
            if (cur.kind == FmtArg::REALTIME) {
                int use_prec = scope_units - scope_prec;
                if (use_prec < 0) use_prec = 0;
                out.append(printf_str("%.*f", use_prec, cur.dval));
            } else if (cur.kind == FmtArg::REAL) {
                out.append(printf_str("%#g", cur.dval));
            } else if (cur.kind == FmtArg::STIME) {
                out.append(printf_str("%10llu", static_cast<unsigned long long>(cur.tval)));
            } else if (cur.kind == FmtArg::TIME) {
                out.append(printf_str("%20llu", static_cast<unsigned long long>(cur.tval)));
            } else if (cur.kind == FmtArg::STRENGTH) {
                out.append(format_scalar8_str(cur.s8));
            } else {
                if (default_fmt == 'h') out.append(format_vec4_hex(cur, false));
                else if (default_fmt == 'b') out.append(format_vec4_bin(cur));
                else if (default_fmt == 'o') out.append(format_vec4_oct(cur));
                else {
                    emit_padded(out, format_vec4_dec(cur), calc_dec_size(cur.width, cur.is_signed), false);
                }
            }
        }
    }

    if (newline) out.push_back('\n');
    std::fwrite(out.data(), 1, out.size(), stdout);
}

void warn_unhandled_case(const char* file, unsigned line, uint64_t now, const char* scope) noexcept {
    std::fprintf(stdout,
                 "WARNING: %s:%u: value is unhandled for priority or unique case statement\n"
                 "         Time: %llu  Scope: %s\n",
                 file, line, static_cast<unsigned long long>(now), scope);
}

uint64_t scale_time_u64(uint64_t now, int scope_units, int design_prec) noexcept {
    int diff = scope_units - design_prec;
    if (diff <= 0) return now;
    uint64_t scale = pow10_u64(diff);
    return (now + scale / 2) / scale;
}

double scale_time_real(uint64_t now, int scope_units, int design_prec) noexcept {
    int diff = scope_units - design_prec;
    if (diff <= 0) return double(now);
    return double(now) / double(pow10_u64(diff));
}

// Verbatim port of Icarus vpi/sys_random.c uniform(), rtl_dist_uniform(), urandom()
static double uniform(int32_t* seed, int32_t start, int32_t end) noexcept {
    double d = 0.00000011920928955078125;
    double a, b, c;
    uint32_t oldseed, newseed;

    oldseed = static_cast<uint32_t>(*seed);
    if (oldseed == 0)
        oldseed = 259341593U;

    if (start >= end) {
        a = 0.0;
        b = 2147483647.0;
    } else {
        a = static_cast<double>(start);
        b = static_cast<double>(end);
    }

    newseed = 69069U * oldseed + 1U;
    *seed = static_cast<int32_t>(newseed);

    c = 1.0 + (newseed >> 9) * 0.00000011920928955078125;
    c = c + (c * d);
    c = ((b - a) * (c - 1.0)) + a;

    return c;
}

static int32_t rtl_dist_uniform(int32_t* seed, int32_t start, int32_t end) noexcept {
    double r;
    int32_t i;

    if (start >= end) return start;

    if (end != INT32_MAX) {
        end++;
        r = uniform(seed, start, end);
        if (r >= 0) {
            i = static_cast<int32_t>(r);
        } else {
            i = static_cast<int32_t>(r - 1);
        }
        if (i < start) i = start;
        if (i >= end) i = end - 1;
    } else if (start != INT32_MIN) {
        start--;
        r = uniform(seed, start, end) + 1.0;
        if (r >= 0) {
            i = static_cast<int32_t>(r);
        } else {
            i = static_cast<int32_t>(r - 1);
        }
        if (i <= start) i = start + 1;
        if (i > end) i = end;
    } else {
        r = (uniform(seed, start, end) + 2147483648.0) / 4294967295.0;
        r = r * 4294967296.0 - 2147483648.0;

        if (r >= 0) {
            i = static_cast<int32_t>(r);
        } else {
            i = static_cast<int32_t>(r - 1);
        }
    }

    return i;
}

static uint32_t urandom(int32_t* seed, uint32_t max, uint32_t min) noexcept {
    static int32_t i_seed = 0;
    int32_t max_i, min_i;
    uint32_t result;

    max_i = static_cast<int32_t>(max + static_cast<uint32_t>(INT32_MIN));
    min_i = static_cast<int32_t>(min + static_cast<uint32_t>(INT32_MIN));
    if (seed != nullptr) i_seed = *seed;
    result = static_cast<uint32_t>(rtl_dist_uniform(&i_seed, min_i, max_i)) -
             static_cast<uint32_t>(INT32_MIN);
    if (seed != nullptr) *seed = i_seed;
    return result;
}

static int32_t g_random_seed = 0;

int32_t verilog_random(int32_t* seed) noexcept {
    int32_t& s = seed ? *seed : g_random_seed;
    return rtl_dist_uniform(&s, INT32_MIN, INT32_MAX);
}

uint32_t verilog_urandom(int32_t* seed) noexcept {
    return urandom(seed, UINT32_MAX, 0U);
}

uint32_t verilog_urandom_range(uint32_t maxval, uint32_t minval) noexcept {
    if (minval > maxval) {
        uint32_t tmp = maxval;
        maxval = minval;
        minval = tmp;
    }
    return urandom(nullptr, maxval, minval);
}

int32_t verilog_dist_uniform(int32_t* seed, int32_t start, int32_t end) noexcept {
    int32_t& s = seed ? *seed : g_random_seed;
    return rtl_dist_uniform(&s, start, end);
}

uint32_t verilog_clog2(const uint64_t* a, const uint64_t* b, uint32_t width) noexcept {
    uint32_t nw = (width + 63) / 64;
    for (uint32_t i = 0; i < nw; ++i) {
        if (b[i] != 0) return 0;
    }
    // Find highest set bit in (val - 1)
    std::vector<uint64_t> v(a, a + nw);
    bool nonzero = false;
    for (uint32_t i = 0; i < nw; ++i) if (v[i]) nonzero = true;
    if (!nonzero) return 0;
    // Subtract 1
    for (uint32_t i = 0; i < nw; ++i) {
        if (v[i] > 0) { v[i] -= 1; break; }
        v[i] = ~0ULL;
    }
    for (int i = int(nw) - 1; i >= 0; --i) {
        if (v[i] != 0) return uint32_t(i) * 64 + (64U - uint32_t(__builtin_clzll(v[i])));
    }
    return 0;
}

} // namespace ivl_rt
