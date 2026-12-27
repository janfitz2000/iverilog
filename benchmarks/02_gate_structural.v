`timescale 1ns/1ps
`ifndef CYCLES
`define CYCLES 2500
`endif

// Dense structural/combinational netlist:
// - Gate primitives (and, or, xor, nand, nor, not, buf) with small #1 delays
// - Explicit drive strengths on multi-driver resolution nets
// - Continuous assigns, 16x16 structural array multiplier + 32-bit ripple/mux tree
module full_adder_gate (
    input  wire a, b, cin,
    output wire sum, cout
);
    wire x1, a1, a2, a3;
    xor #1 g_x1 (x1, a, b);
    xor #1 g_x2 (sum, x1, cin);
    and #1 g_a1 (a1, a, b);
    and #1 g_a2 (a2, b, cin);
    and #1 g_a3 (a3, a, cin);
    or  #1 g_o1 (cout, a1, a2, a3);
endmodule

module ripple_adder_16 (
    input  wire [15:0] a, b,
    input  wire        cin,
    output wire [15:0] sum,
    output wire        cout
);
    wire [16:0] c;
    assign c[0] = cin;
    assign cout = c[16];
    genvar i;
    generate
        for (i = 0; i < 16; i = i + 1) begin : fa
            full_adder_gate u_fa (a[i], b[i], c[i], sum[i], c[i+1]);
        end
    endgenerate
endmodule

module struct_mult_12 (
    input  wire [11:0] a, b,
    output wire [23:0] p
);
    wire [11:0] pp [0:11];
    wire [11:0] s  [0:11];
    wire [11:0] c  [0:11];

    genvar r, col;
    generate
        for (r = 0; r < 12; r = r + 1) begin : row
            for (col = 0; col < 12; col = col + 1) begin : bit_and
                and #1 g_pp (pp[r][col], a[col], b[r]);
            end
        end

        for (col = 0; col < 12; col = col + 1) begin : init_row
            assign s[0][col] = pp[0][col];
            assign c[0][col] = 1'b0;
        end
        assign p[0] = s[0][0];

        for (r = 1; r < 12; r = r + 1) begin : add_rows
            for (col = 0; col < 11; col = col + 1) begin : col_fa
                full_adder_gate u_fa (
                    .a(pp[r][col]),
                    .b(s[r-1][col+1]),
                    .cin(c[r-1][col]),
                    .sum(s[r][col]),
                    .cout(c[r][col])
                );
            end
            full_adder_gate u_fa_msb (
                .a(pp[r][11]),
                .b(c[r-1][11]),
                .cin(1'b0),
                .sum(s[r][11]),
                .cout(c[r][11])
            );
            assign p[r] = s[r][0];
        end
    endgenerate

    wire [15:0] final_sum;
    wire final_cout;
    ripple_adder_16 u_final (
        .a({4'b0, 1'b0, s[11][11:1]}),
        .b({4'b0, c[11][11:0]}),
        .cin(1'b0),
        .sum(final_sum),
        .cout(final_cout)
    );
    assign p[23:12] = final_sum[11:0];
endmodule

module strength_bus_slice (
    input  wire d0, d1, en0, en1,
    output wire y
);
    wire bus;
    bufif1 (strong0, strong1) #1 b0 (bus, d0, en0);
    bufif1 (pull0, pull1)     #1 b1 (bus, d1, en1);
    buf    (weak0, weak1)     #1 b2 (bus, 1'b0);
    buf    #1 b_out (y, bus);
endmodule

module tb;
    reg [31:0] lfsr = 32'h1357_9bdf;
    wire [23:0] prod0, prod1;
    wire [15:0] add_out;
    wire        add_cout;
    wire [15:0] bus_out;

    struct_mult_12 u_m0 (.a(lfsr[11:0]),  .b(lfsr[23:12]), .p(prod0));
    struct_mult_12 u_m1 (.a(lfsr[27:16]), .b(lfsr[15:4]),  .p(prod1));

    ripple_adder_16 u_add (
        .a(prod0[15:0] ^ prod1[23:8]),
        .b(prod1[15:0] ^ prod0[23:8]),
        .cin(lfsr[0]),
        .sum(add_out),
        .cout(add_cout)
    );

    genvar k;
    generate
        for (k = 0; k < 16; k = k + 1) begin : g_bus
            strength_bus_slice u_bs (
                .d0(add_out[k]),
                .d1(prod0[k] ^ prod1[k]),
                .en0(lfsr[k]),
                .en1(lfsr[k+16]),
                .y(bus_out[k])
            );
        end
    endgenerate

    // Mux tree via continuous assigns
    wire [15:0] mux0 = lfsr[28] ? add_out : bus_out;
    wire [15:0] mux1 = lfsr[29] ? (mux0 ^ prod0[15:0]) : (mux0 ^ prod1[15:0]);

    reg [31:0] acc = 32'h0;
    integer cyc;
    initial begin
        for (cyc = 0; cyc < `CYCLES; cyc = cyc + 1) begin
            #40;
            acc = acc ^ {prod0[15:0], mux1} ^ {31'd0, add_cout};
            lfsr = {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
        end
        #40;
        $display("02_gate_structural CYCLES=%0d acc=%08h", `CYCLES, acc);
        $finish;
    end
endmodule
