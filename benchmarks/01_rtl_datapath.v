`timescale 1ns/1ps
`ifndef CYCLES
`define CYCLES 30000
`endif

// Realistic synchronous 4-state RTL:
// - 4-stage pipelined 32-bit RISC-like datapath (regfile, ALU, forwarding muxes, FSM)
// - Parallel 4-stage SHA-256-style 256-bit compression datapath (wide vectors, rotates, NBA)
module sha_round (
    input  wire [31:0] a, b, c, d, e, f, g, h,
    input  wire [31:0] k, w,
    output wire [31:0] a_o, b_o, c_o, d_o, e_o, f_o, g_o, h_o
);
    wire [31:0] s1   = {e[5:0], e[31:6]} ^ {e[10:0], e[31:11]} ^ {e[24:0], e[31:25]};
    wire [31:0] ch   = (e & f) ^ ((~e) & g);
    wire [31:0] t1   = h + s1 + ch + k + w;
    wire [31:0] s0   = {a[1:0], a[31:2]} ^ {a[12:0], a[31:13]} ^ {a[21:0], a[31:22]};
    wire [31:0] maj  = (a & b) ^ (a & c) ^ (b & c);
    wire [31:0] t2   = s0 + maj;

    assign a_o = t1 + t2;
    assign b_o = a;
    assign c_o = b;
    assign d_o = c;
    assign e_o = d + t1;
    assign f_o = e;
    assign g_o = f;
    assign h_o = g;
endmodule

module risc_sha_core (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [31:0] ext_seed,
    output reg  [31:0] checksum
);
    // 32x32 register file
    reg [31:0] rf [0:31];
    integer idx;

    // Pipeline registers
    reg [31:0] pc;
    reg [31:0] if_id_instr;
    reg [3:0]  id_ex_op;
    reg [4:0]  id_ex_rs1, id_ex_rs2, id_ex_rd;
    reg [31:0] id_ex_v1, id_ex_v2, id_ex_imm;
    reg [4:0]  ex_mem_rd;
    reg [31:0] ex_mem_alu;
    reg        ex_mem_we;
    reg [4:0]  mem_wb_rd;
    reg [31:0] mem_wb_data;
    reg        mem_wb_we;

    // FSM state
    reg [2:0]  fsm_state;

    // 256-bit SHA state
    reg [255:0] sha_state;
    wire [31:0] ra, rb, rc, rd, re, rf_w, rg, rh;
    wire [31:0] na, nb, nc, nd, ne, nf, ng, nh;
    assign {ra, rb, rc, rd, re, rf_w, rg, rh} = sha_state;

    sha_round u_sha0 (
        .a(ra), .b(rb), .c(rc), .d(rd), .e(re), .f(rf_w), .g(rg), .h(rh),
        .k(32'h428a2f98 ^ pc), .w(ex_mem_alu ^ ext_seed),
        .a_o(na), .b_o(nb), .c_o(nc), .d_o(nd), .e_o(ne), .f_o(nf), .g_o(ng), .h_o(nh)
    );

    wire [31:0] na2, nb2, nc2, nd2, ne2, nf2, ng2, nh2;
    sha_round u_sha1 (
        .a(na), .b(nb), .c(nc), .d(nd), .e(ne), .f(nf), .g(ng), .h(nh),
        .k(32'h71374491 + {29'd0, fsm_state}), .w(mem_wb_data),
        .a_o(na2), .b_o(nb2), .c_o(nc2), .d_o(nd2), .e_o(ne2), .f_o(nf2), .g_o(ng2), .h_o(nh2)
    );

    // Forwarding muxes
    wire [31:0] fwd_v1 = (ex_mem_we && (ex_mem_rd != 5'd0) && (ex_mem_rd == id_ex_rs1)) ? ex_mem_alu :
                         (mem_wb_we && (mem_wb_rd != 5'd0) && (mem_wb_rd == id_ex_rs1)) ? mem_wb_data :
                         id_ex_v1;
    wire [31:0] fwd_v2 = (ex_mem_we && (ex_mem_rd != 5'd0) && (ex_mem_rd == id_ex_rs2)) ? ex_mem_alu :
                         (mem_wb_we && (mem_wb_rd != 5'd0) && (mem_wb_rd == id_ex_rs2)) ? mem_wb_data :
                         id_ex_v2;

    // Combinational ALU
    reg [31:0] alu_res;
    always @(*) begin
        case (id_ex_op)
            4'd0:  alu_res = fwd_v1 + fwd_v2;
            4'd1:  alu_res = fwd_v1 - fwd_v2;
            4'd2:  alu_res = fwd_v1 ^ fwd_v2;
            4'd3:  alu_res = fwd_v1 & fwd_v2;
            4'd4:  alu_res = fwd_v1 | fwd_v2;
            4'd5:  alu_res = fwd_v1 << fwd_v2[4:0];
            4'd6:  alu_res = fwd_v1 >> fwd_v2[4:0];
            4'd7:  alu_res = (fwd_v1 * fwd_v2) ^ id_ex_imm;
            4'd8:  alu_res = fwd_v1 + id_ex_imm;
            4'd9:  alu_res = (fwd_v1 < fwd_v2) ? 32'd1 : 32'd0;
            4'd10: alu_res = {fwd_v1[15:0], fwd_v2[31:16]} ^ id_ex_imm;
            4'd11: alu_res = ~(fwd_v1 | fwd_v2);
            4'd12: alu_res = fwd_v1 + (fwd_v2 ^ 32'ha5a55a5a);
            4'd13: alu_res = {fwd_v1[7:0], fwd_v1[31:8]} + fwd_v2;
            4'd14: alu_res = fwd_v1 ^ {id_ex_imm[15:0], id_ex_imm[31:16]};
            default: alu_res = fwd_v1 ^ na2;
        endcase
    end

    // Pseudo-instruction generator from PC + SHA feedback
    wire [31:0] next_instr = {pc[3:0] ^ na2[3:0], pc[8:4] ^ nb2[4:0], pc[13:9] ^ nc2[4:0],
                              pc[18:14] ^ nd2[4:0], pc[12:0] ^ ne2[12:0]};

    always @(posedge clk) begin
        if (!rst_n) begin
            pc          <= 32'h0000_0001;
            if_id_instr <= 32'h0;
            id_ex_op    <= 4'd0;
            id_ex_rs1   <= 5'd0;
            id_ex_rs2   <= 5'd0;
            id_ex_rd    <= 5'd0;
            id_ex_v1    <= 32'd0;
            id_ex_v2    <= 32'd0;
            id_ex_imm   <= 32'd0;
            ex_mem_rd   <= 5'd0;
            ex_mem_alu  <= 32'd0;
            ex_mem_we   <= 1'b0;
            mem_wb_rd   <= 5'd0;
            mem_wb_data <= 32'd0;
            mem_wb_we   <= 1'b0;
            fsm_state   <= 3'd0;
            sha_state   <= 256'h6a09e667_bb67ae85_3c6ef372_a54ff53a_510e527f_9b05688c_1f83d9ab_5be0cd19;
            checksum    <= 32'h0;
            for (idx = 0; idx < 32; idx = idx + 1)
                rf[idx] <= 32'h1234_5678 ^ (idx * 32'h0101_0101);
        end else begin
            // IF
            pc <= pc + 32'd4 + {29'd0, fsm_state};
            if_id_instr <= next_instr;

            // ID -> EX
            id_ex_op  <= if_id_instr[31:28];
            id_ex_rs1 <= if_id_instr[27:23];
            id_ex_rs2 <= if_id_instr[22:18];
            id_ex_rd  <= if_id_instr[17:13];
            id_ex_v1  <= rf[if_id_instr[27:23]];
            id_ex_v2  <= rf[if_id_instr[22:18]];
            id_ex_imm <= {{19{if_id_instr[12]}}, if_id_instr[12:0]};

            // EX -> MEM
            ex_mem_rd  <= id_ex_rd;
            ex_mem_alu <= alu_res;
            ex_mem_we  <= (id_ex_rd != 5'd0);

            // MEM -> WB
            mem_wb_rd   <= ex_mem_rd;
            mem_wb_data <= ex_mem_alu ^ {16'd0, pc[15:0]};
            mem_wb_we   <= ex_mem_we;

            // WB
            if (mem_wb_we && (mem_wb_rd != 5'd0))
                rf[mem_wb_rd] <= mem_wb_data;

            // FSM transition
            case (fsm_state)
                3'd0: fsm_state <= alu_res[0] ? 3'd1 : 3'd2;
                3'd1: fsm_state <= 3'd3;
                3'd2: fsm_state <= alu_res[1] ? 3'd4 : 3'd0;
                3'd3: fsm_state <= 3'd5;
                3'd4: fsm_state <= 3'd6;
                3'd5: fsm_state <= 3'd7;
                3'd6: fsm_state <= 3'd0;
                default: fsm_state <= 3'd1;
            endcase

            // SHA state update
            sha_state <= {na2, nb2, nc2, nd2, ne2, nf2, ng2, nh2};

            // Running checksum
            checksum <= checksum ^ alu_res ^ na2 ^ rf[pc[6:2]];
        end
    end
endmodule

module tb;
    reg clk = 1'b0;
    reg rst_n = 1'b0;
    reg [31:0] seed = 32'hdead_beef;
    wire [31:0] c0, c1, c2, c3;

    // 4 parallel cores to represent a realistic ~10k-gate RTL block
    risc_sha_core u0 (.clk(clk), .rst_n(rst_n), .ext_seed(seed),              .checksum(c0));
    risc_sha_core u1 (.clk(clk), .rst_n(rst_n), .ext_seed(seed ^ c0),         .checksum(c1));
    risc_sha_core u2 (.clk(clk), .rst_n(rst_n), .ext_seed(seed ^ c1 ^ 32'h5), .checksum(c2));
    risc_sha_core u3 (.clk(clk), .rst_n(rst_n), .ext_seed(seed ^ c2 ^ 32'ha), .checksum(c3));

    always #5 clk = ~clk;

    integer cyc;
    initial begin
        rst_n = 1'b0;
        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        for (cyc = 0; cyc < `CYCLES; cyc = cyc + 1) begin
            @(posedge clk);
            seed <= {seed[30:0], seed[31] ^ seed[21] ^ seed[1] ^ seed[0]};
        end
        $display("01_rtl_datapath CYCLES=%0d checksum=%08h", `CYCLES, c0 ^ c1 ^ c2 ^ c3);
        $finish;
    end
endmodule
