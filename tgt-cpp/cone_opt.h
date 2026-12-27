#ifndef TGT_CPP_CONE_OPT_H
#define TGT_CPP_CONE_OPT_H

#include "design_ir.h"

#include <cstdint>
#include <vector>

namespace tgt_cpp {

enum class CombKind : uint8_t {
    LOGIC,
    LPM,
    RESOLV,
    LATCH,
};

struct CombNode {
    int32_t topo_id = -1;
    CombKind kind = CombKind::LOGIC;
    int32_t obj_id = -1;   // logic_id, lpm_id, or nex_id (for RESOLV)
    int32_t out_nex = -1;  // canonical output nexus
    int32_t drv_slot = -1; // >=0 if writing into multi-driver slot of out_nex
    bool in_cycle = false;
    bool inlined = false;
    std::vector<int32_t> in_nex; // canonical input nexuses
};

enum class DelayedKind : uint8_t {
    LOGIC,
    LPM,
    CONST,
};

struct DelayedNode {
    int32_t id = -1;
    DelayedKind kind = DelayedKind::LOGIC;
    int32_t obj_id = -1;
    int32_t out_nex = -1;
    int32_t drv_slot = -1; // >=0 if writing into multi-driver slot of out_nex
    DelaySpec delay;
    bool is_real = false;
    bool is_scalar_1bit = false;
    bool is_strength = false;
    std::vector<int32_t> in_nex;
};

struct Fg1GateIR {
    uint8_t op = 0;        // ivl_rt::Gate1Op
    uint8_t str0 = 6;
    uint8_t str1 = 6;
    uint8_t is_strength = 0;
    uint8_t is_uniform = 1;
    uint16_t n_in = 0;
    uint16_t drv_slot = 0;
    int32_t resolv_idx = -1;
    uint32_t out_wire = 0;
    uint32_t in_off = 0;   // offset into ConeOpt::fg1_gate_in
    uint64_t d_rise = 0;
    uint64_t d_fall = 0;
    uint64_t d_decay = 0;
};

struct Fg1ResolvIR {
    uint32_t wire = 0;
    uint32_t drv_off = 0;
    uint16_t drv_cnt = 0;
    uint8_t hiz_default = 0;
    uint8_t is_wired = 0; // 0=strength(scalar8), 1=WAND(bit4), 2=WOR(bit4)
};

enum class EdgeKind : uint8_t {
    ANY = 0,
    POS = 1,
    NEG = 2,
    EDG = 3,
};

struct NexEventWatch {
    int32_t event_id;
    EdgeKind kind;
};

struct ConeOpt {
    std::vector<CombNode> comb_nodes;       // sorted by topo_id (non-inlined only)
    std::vector<CombNode> inlined_nodes;    // indexed by NexInfo::inlined_comb_id
    std::vector<DelayedNode> delayed_nodes;

    // FastGate1Engine compact tables
    std::vector<Fg1GateIR> fg1_gates;
    std::vector<uint32_t> fg1_gate_in;      // flat input wire/const table indexed by Fg1GateIR::in_off
    std::vector<Fg1ResolvIR> fg1_resolv;
    std::vector<uint32_t> fg1_wire_nex;     // fg1_wire -> canonical nex_id
    std::vector<uint8_t> fg1_init_b1;       // length fg1_wire_nex.size()
    std::vector<uint8_t> fg1_init_drv_s8;   // length total_drv_slots
    std::vector<uint32_t> fg1_fan_off;      // length fg1_wire_nex.size() + 1
    std::vector<uint32_t> fg1_fan_gates;    // CSR gate indices
    std::vector<uint32_t> fg1_wire_bridge;  // length fg1_wire_nex.size() (UINT32_MAX if internal)
    std::vector<int32_t> fg1_bridge_nex;    // bridge_id -> canonical nex_id
    std::vector<bool> logic_in_fg1;         // indexed by logic_id
    std::vector<bool> nex_resolv_in_fg1;    // indexed by canonical nex_id

    // Map canonical nex_id -> its RESOLV comb_node topo_id (-1 if single-driver or fg1)
    std::vector<int32_t> nex_resolv_topo;

    // Fanout tables indexed by canonical nex_id
    std::vector<std::vector<int32_t>> nex_comb_fanout;
    std::vector<std::vector<int32_t>> nex_delayed_fanout;
    std::vector<std::vector<NexEventWatch>> nex_events;
    std::vector<std::vector<int32_t>> nex_dyn_links;

    // Unpacked array sig_id -> comb topo_ids of IVL_LPM_ARRAY reading it
    std::vector<std::vector<int32_t>> arr_comb_fanout;

    // Structural FF lpms
    std::vector<int32_t> ff_lpms;
    std::vector<std::vector<int32_t>> nex_ff_clk;
    std::vector<std::vector<int32_t>> nex_ff_async;

    void build(DesignIR& ir);
};

} // namespace tgt_cpp

#endif // TGT_CPP_CONE_OPT_H
