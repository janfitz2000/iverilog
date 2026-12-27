#!/usr/bin/env python3
"""Generate parameterized hierarchical Verilog netlists of N instances
to measure ivl compile/elaboration scaling, .vvp file size, and vvp parse time.
"""
import sys

def generate(n_instances: int, out_path: str, cycles: int = 10):
    clusters = max(1, n_instances // 64)
    per_cluster = n_instances // clusters
    assert clusters * per_cluster == n_instances, f"N={n_instances} must be divisible by 64"

    lines = [
        "`timescale 1ns/1ps",
        f"// Auto-generated scale benchmark: N={n_instances} ({clusters} clusters x {per_cluster} PEs)",
        "",
        "module pe_node #(parameter ID = 0) (",
        "    input  wire        clk,",
        "    input  wire        rst_n,",
        "    input  wire [15:0] din,",
        "    output reg  [15:0] dout",
        ");",
        "    reg  [15:0] acc;",
        "    wire [15:0] mixed = (din ^ acc) + ID[15:0];",
        "    wire [15:0] rot   = {mixed[12:0], mixed[15:13]};",
        "    always @(posedge clk) begin",
        "        if (!rst_n) begin",
        "            acc  <= ID[15:0] ^ 16'h5a5a;",
        "            dout <= 16'h0;",
        "        end else begin",
        "            acc  <= rot ^ (acc >> 1);",
        "            dout <= acc + din;",
        "        end",
        "    end",
        "endmodule",
        "",
        f"module pe_cluster #(parameter CID = 0) (",
        "    input  wire        clk,",
        "    input  wire        rst_n,",
        "    input  wire [15:0] cin,",
        "    output wire [15:0] cout",
        ");",
        f"    wire [15:0] chain [0:{per_cluster}];",
        "    assign chain[0] = cin;",
        f"    assign cout = chain[{per_cluster}];",
    ]
    for i in range(per_cluster):
        lines.append(
            f"    pe_node #(.ID(CID * {per_cluster} + {i})) u_pe_{i} "
            f"(.clk(clk), .rst_n(rst_n), .din(chain[{i}]), .dout(chain[{i+1}]));"
        )
    lines.append("endmodule\n")

    lines.extend([
        "module tb;",
        "    reg clk = 1'b0;",
        "    reg rst_n = 1'b0;",
        "    always #5 clk = ~clk;",
        f"    wire [15:0] bus [0:{clusters}];",
        "    assign bus[0] = bus[" + str(clusters) + "] ^ 16'h1357;",
    ])
    for c in range(clusters):
        lines.append(
            f"    pe_cluster #(.CID({c})) u_cl_{c} "
            f"(.clk(clk), .rst_n(rst_n), .cin(bus[{c}]), .cout(bus[{c+1}]));"
        )
    lines.extend([
        "    integer i;",
        "    initial begin",
        "        rst_n = 1'b0;",
        "        @(posedge clk);",
        "        rst_n = 1'b1;",
        f"        for (i = 0; i < {cycles}; i = i + 1) @(posedge clk);",
        f"        $display(\"06_scale N={n_instances} cycles={cycles} out=%04h\", bus[{clusters}]);",
        "        $finish;",
        "    end",
        "endmodule",
    ])
    with open(out_path, "w") as f:
        f.write("\n".join(lines) + "\n")

if __name__ == "__main__":
    n = int(sys.argv[1])
    out = sys.argv[2]
    cyc = int(sys.argv[3]) if len(sys.argv) > 3 else 10
    generate(n, out, cyc)
