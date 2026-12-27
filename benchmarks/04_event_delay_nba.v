`timescale 1ns/1ps
`ifndef CYCLES
`define CYCLES 80000
`endif

// High event-rate scheduler stress test:
// - 48 concurrent worker processes with varied #delay schedules
// - Inertial pulse cancellation (continuous assign with #7 delay driven every #3)
// - #0 inactive delta cycles
// - NBA bursts across concurrent always blocks
// - Named event triggers
module event_worker #(parameter ID = 0) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [7:0]  in_bus,
    output reg  [7:0]  out_bus
);
    reg [7:0] r0, r1, r2, r3;
    wire [7:0] inertial_w;
    event ev_ping;

    // Inertial delay > toggle period -> exercises frequent pulse cancellation
    assign #7 inertial_w = r0 ^ in_bus;

    always @(posedge clk) begin
        if (!rst_n) begin
            r0 <= ID[7:0];
            r1 <= ~ID[7:0];
            r2 <= 8'h5a;
            r3 <= 8'ha5;
            out_bus <= 8'h0;
        end else begin
            // NBA burst
            r0 <= r0 + 8'd1 + in_bus[3:0];
            r1 <= r0 ^ r2;
            r2 <= {r1[6:0], r1[7]} + r3;
            r3 <= inertial_w ^ r2;
            out_bus <= r3 ^ r1 ^ ((ID == 47) ? 8'h3c : 8'h00);
            if (r0[1:0] == 2'b00)
                -> ev_ping;
        end
    end

    // #0 inactive delta + short timed delay process
    reg [7:0] delta_acc = 8'h0;
    always @(ev_ping) begin
        #0;
        delta_acc = delta_acc ^ r0 ^ r1;
        #(1 + (ID % 5));
        out_bus <= out_bus ^ delta_acc;
    end
endmodule

module tb;
    reg clk = 1'b0;
    reg rst_n = 1'b0;

    // Fast clock (#3 half-period) so #7 inertial assigns cancel frequently
    always #3 clk = ~clk;

    wire [7:0] ring [0:48];
    assign ring[0] = ring[48];

    genvar g;
    generate
        for (g = 0; g < 48; g = g + 1) begin : w
            event_worker #(.ID(g)) u_w (
                .clk(clk),
                .rst_n(rst_n),
                .in_bus(ring[g]),
                .out_bus(ring[g+1])
            );
        end
    endgenerate

    reg [31:0] sig = 32'h0;
    integer cyc;
    initial begin
        rst_n = 1'b0;
        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        for (cyc = 0; cyc < `CYCLES; cyc = cyc + 1) begin
            @(posedge clk);
            sig <= {sig[23:0], sig[31:24]} ^ {ring[12], ring[24], ring[36], ring[48]};
        end
        $display("04_event_delay_nba CYCLES=%0d sig=%08h", `CYCLES, sig);
        $finish;
    end
endmodule
