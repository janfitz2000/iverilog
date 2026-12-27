#ifndef TGT_CPP_DESIGN_IR_H
#define TGT_CPP_DESIGN_IR_H

#include "ivl_target.h"

#include <cstdint>
#include <cstdio>
#include <set>
#include <utility>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace tgt_cpp {

struct DelaySpec {
    bool has_delay = false;
    bool is_const = true;
    bool has_explicit_decay = false;
    int scope_units = 0;
    uint64_t rise = 0;
    uint64_t fall = 0;
    uint64_t decay = 0;
    ivl_expr_t rise_expr = nullptr;
    ivl_expr_t fall_expr = nullptr;
    ivl_expr_t decay_expr = nullptr;
    bool is_uniform() const { return is_const && rise == fall && fall == decay; }
};

enum class DriverKind : uint8_t {
    LOGIC,
    LPM,
    CONST,
    REG,
    PULLUP,
    PULLDOWN,
};

struct DriverRef {
    DriverKind kind;
    int32_t obj_id = -1; // index into logics/lpms/consts/sigs
    uint8_t str0 = 6;    // IVL_DR_STRONG
    uint8_t str1 = 6;
    bool is_partial = false; // IVL_LPM_PART_PV
    unsigned part_base = 0;
    unsigned part_width = 0;
};

struct ScopeInfo {
    int32_t id = -1;
    ivl_scope_t scope = nullptr;
    int32_t parent_id = -1;
    bool is_auto = false;
    int32_t auto_root_id = -1;
    std::vector<int32_t> auto_sigs; // non-array signals owned by this automatic scope
    std::vector<int32_t> auto_arrays;
};

// A $monitor argument watched for value changes: bits [lo, lo+width) of a
// nexus or array word; width 0 is the whole object.
struct MonWatch {
    int32_t mon_id = -1;
    uint64_t word = 0;
    unsigned lo = 0;
    unsigned width = 0;
};

struct SignalInfo {
    int32_t id = -1;
    ivl_signal_t sig = nullptr;
    int32_t scope_id = -1;
    int32_t nex_id = -1; // canonical nexus id (for non-array, non-auto signals)
    std::vector<int32_t> word_nex_ids; // per-word canonical nexus ids for unpacked net/wire arrays
    unsigned width = 1;
    unsigned array_count = 1;
    bool is_array = false;
    bool is_reg = false;
    bool is_real = false;
    bool is_bool = false;
    bool is_signed = false;
    bool is_local = false;
    bool is_auto = false;
    bool is_forced = false;
    bool is_cassigned = false;
    bool read_in_proc = false;
    bool used_in_fmt_v = false;
    int32_t dump_var_id = -1; // index in WaveDumper::vars if dumpable
    std::vector<MonWatch> mon_watch; // watched words of a variable array
};

struct NexInfo {
    int32_t id = -1;
    ivl_nexus_t raw_nex = nullptr;
    int32_t canon_id = -1; // union-find canonical id
    unsigned width = 1;
    ivl_variable_type_t vtype = IVL_VT_LOGIC;
    ivl_signal_type_t stype = IVL_SIT_TRI; // TRI, TRI0, TRI1, TRIAND, TRIOR, REG
    bool is_strength_aware = false;
    bool has_vec8 = false;
    bool store_vec8 = false;
    bool used_in_fmt_v = false;
    bool is_forced = false;
    bool is_cassigned = false;
    bool has_reg_driver = false;
    bool is_const = false;
    int32_t const_id = -1; // if single zero-delay constant driver and not forced
    bool is_inlined = false; // single-fanout unnamed comb node inlined in consumer
    int32_t inlined_comb_id = -1;
    bool read_in_proc = false;
    bool is_disjoint_part_pv = false;
    bool is_dead = false;
    int32_t fg1_wire = -1;
    bool fg1_driven = false;
    bool fg1_internal = false;
    std::vector<MonWatch> mon_watch;
    std::vector<DriverRef> drivers;
    std::vector<int32_t> sig_ids; // all signals attached to this canonical nexus
    std::vector<int32_t> dump_var_ids;
    bool wired_s8 = false; // wor/wand that needs strength resolution
    // wor/wand resolved on plain 4-state values
    bool wired4() const {
        return (stype == IVL_SIT_TRIAND || stype == IVL_SIT_TRIOR) && !wired_s8;
    }
};

struct LogicInfo {
    int32_t id = -1;
    ivl_net_logic_t log = nullptr;
    int32_t out_nex = -1;
    std::vector<int32_t> in_nex;
    DelaySpec delay;
    uint8_t str0 = 6;
    uint8_t str1 = 6;
    bool elided = false;
};

struct LpmInfo {
    int32_t id = -1;
    ivl_lpm_t lpm = nullptr;
    int32_t out_nex = -1;
    std::vector<int32_t> in_nex;
    int32_t sel_nex = -1;
    int32_t clk_nex = -1;
    int32_t en_nex = -1;
    int32_t aclr_nex = -1;
    int32_t aset_nex = -1;
    int32_t sclr_nex = -1;
    int32_t sset_nex = -1;
    int32_t array_sig_id = -1;
    DelaySpec delay;
    uint8_t str0 = 6;
    uint8_t str1 = 6;
    bool elided = false;
    unsigned part_base = 0;
    bool has_custom_base = false;
};

struct ConstInfo {
    int32_t id = -1;
    ivl_net_const_t con = nullptr;
    int32_t out_nex = -1;
    DelaySpec delay;
    uint8_t str0 = 6;
    uint8_t str1 = 6;
};

struct EventInfo {
    int32_t id = -1;
    ivl_event_t ev = nullptr;
    bool is_named = false;
    std::vector<int32_t> any_nex;
    std::vector<int32_t> pos_nex;
    std::vector<int32_t> neg_nex;
    std::vector<int32_t> edg_nex;
    // Listeners: Tier-0 proc ids and Tier-1 proc ids
    std::vector<int32_t> tier0_procs;
    bool has_tier1_waiters = false;
};

struct ProcInfo {
    int32_t id = -1;
    ivl_process_t proc = nullptr;
    int32_t scope_id = -1;
    ivl_process_type_t ptype = IVL_PR_INITIAL;
    bool init_flag = false;
    bool push_flag = false;
    bool is_tier0 = false;
    std::vector<int32_t> tier0_events;
    bool tier0_t0_trigger = false;
    ivl_statement_t tier0_body = nullptr;
};

// Dynamic force/cassign link: when src_nex changes, update dst_sig
struct DynLink {
    int32_t id = -1;
    int32_t src_nex = -1;
    int32_t dst_sig = -1;
    bool is_force = false; // false=cassign, true=force
};

struct DesignIR {
    ivl_design_t design = nullptr;
    int time_precision = -9;
    bool has_dumpvars = false;
    bool has_monitor = false;
    int errors = 0;

    std::vector<ScopeInfo> scopes;
    std::vector<SignalInfo> sigs;
    std::vector<NexInfo> nexuses;
    std::vector<LogicInfo> logics;
    std::vector<LpmInfo> lpms;
    std::vector<ConstInfo> consts;
    std::vector<EventInfo> events;
    std::vector<ProcInfo> procs;
    std::vector<DynLink> dyn_links;
    std::vector<ivl_statement_t> monitor_stmts; // indexed by monitor id

    // Waveform dump items are numbered: signals, then named events, then parameters.
    std::vector<int32_t> dump_sigs;
    std::vector<int32_t> dump_events;
    std::vector<std::pair<int32_t, ivl_parameter_t>> dump_params; // (scope id, parameter)
    std::set<int32_t> dump_arrays; // array sig ids named in $dumpvars
    std::vector<std::pair<std::string, unsigned>> dump_param_args; // parameter args of $dumpvars
    int32_t dump_item_of_sig(int32_t sig_id) const;
    int32_t dump_item_of_event(int32_t event_id) const;

    std::unordered_map<ivl_scope_t, int32_t> scope_map;
    std::unordered_map<ivl_signal_t, int32_t> sig_map;
    std::unordered_map<ivl_nexus_t, int32_t> nex_map;
    std::unordered_map<ivl_net_logic_t, int32_t> logic_map;
    std::unordered_map<ivl_lpm_t, int32_t> lpm_map;
    std::unordered_map<ivl_net_const_t, int32_t> const_map;
    std::unordered_map<ivl_event_t, int32_t> event_map;

    // Function & Task scopes
    std::vector<int32_t> func_scopes;
    std::vector<int32_t> task_scopes;

    // Helpers
    int32_t find_canon_nex(int32_t id) const;
    int32_t nex_id_of(ivl_nexus_t n) const;
    int32_t sig_id_of(ivl_signal_t s) const;
    int32_t scope_id_of(ivl_scope_t sc) const;
    int32_t event_id_of(ivl_event_t ev) const;

    bool build(ivl_design_t des);

private:
    int32_t get_or_add_nex(ivl_nexus_t n);
    void collect_scope(ivl_scope_t sc, int32_t parent_id);
    void check_array_assign(ivl_statement_t st);
    void prescan_stmt(ivl_statement_t st, int32_t scope_id);
    void prescan_expr(ivl_expr_t ex);
    std::vector<bool> weak_nets() const;
    void rebuild_nexus_metadata();
    void resolve_nexuses();
    void collect_monitor_watches();
    void classify_processes();
};

// Utility helpers shared across emitters
bool extract_const_u64(ivl_expr_t e, uint64_t& out);
DelaySpec extract_delay(ivl_expr_t r, ivl_expr_t f, ivl_expr_t d, int scope_units = 0);
bool stmt_can_suspend(ivl_statement_t st, const DesignIR& ir);
std::string escape_c_string(const char* s);
std::string escape_c_string_len(const std::string& s);
std::string unescape_ivl_string(const char* s);
// For each parameter of a format task, the lowercase conversion that consumes it, or 0.
std::vector<char> fmt_arg_specs(ivl_statement_t st);

} // namespace tgt_cpp

#endif // TGT_CPP_DESIGN_IR_H
