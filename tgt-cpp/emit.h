#ifndef TGT_CPP_EMIT_H
#define TGT_CPP_EMIT_H

#include "cone_opt.h"
#include "design_ir.h"

#include <cstdio>
#include <string>
#include <vector>

namespace tgt_cpp {

struct CodeBuf {
    FILE* fp = nullptr;
    int indent = 0;

    void line(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
    void raw(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
};

// Shared literal & type helpers (defined in emit_expr.cc)
std::string vec4_type(unsigned w);
std::string vec4_lit_from_bits(const char* bits, unsigned width);
std::string format_real_lit(double d);
std::string nex_read_expr(const DesignIR& ir, int32_t nex_id);
std::string sig_read_expr(const DesignIR& ir, int32_t sig_id, int32_t cur_func_scope = -1);

// Operand evaluation order (emit_expr.cc). C++ leaves the order of function
// arguments unspecified, so operands that can disturb each other are bound to
// temporaries in vvp's order. Pure expressions are emitted unchanged.
bool expr_has_side_effect(ivl_expr_t ex);
bool needs_ordering(const std::vector<ivl_expr_t>& ops);

struct Sequence {
    std::string pre;
    std::string bind(const std::string& e);   // returns the temporary's name
    std::string wrap(const std::string& body) const;
};

// Store the value `val` of a function's output or inout formal to the actual
// argument, a variable or a word of an unpacked array (emit_proc.cc).
std::string emit_ufunc_copy_out(const DesignIR& ir, ivl_expr_t actual, ivl_signal_t port,
                                const std::string& val, int32_t cur_scope_id,
                                int32_t cur_func_scope);

// Expression codegen (emit_expr.cc)
// Emits a C++ expression evaluating `ex` as Vec4<W> (or double if IVL_VT_REAL).
// `cur_func_scope` is the scope_id of the enclosing function (if any) so return var reads work.
std::string emit_expr_vec4(const DesignIR& ir, ivl_expr_t ex, int32_t cur_scope_id,
                           int32_t cur_func_scope = -1);
std::string emit_expr_real(const DesignIR& ir, ivl_expr_t ex, int32_t cur_scope_id,
                           int32_t cur_func_scope = -1);
std::string emit_expr_cond(const DesignIR& ir, ivl_expr_t ex, int32_t cur_scope_id,
                           int32_t cur_func_scope = -1);

// Structural & state emitter (emit_struct.cc)
void emit_sim_state_and_struct(CodeBuf& out, const DesignIR& ir, const ConeOpt& opt);

// Process, function & task emitter (emit_proc.cc)
void emit_funcs_tasks_and_procs(CodeBuf& out, const DesignIR& ir, const ConeOpt& opt);

} // namespace tgt_cpp

#endif // TGT_CPP_EMIT_H
