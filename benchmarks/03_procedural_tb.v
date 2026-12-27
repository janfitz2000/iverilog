`timescale 1ns/1ps
`ifndef ITERS
`define ITERS 80000
`endif

// Heavy behavioral/testbench workload:
// - Nested for loops, tasks/functions, bit/part selects, array ops, wide arithmetic
module tb;
    reg [31:0] mem [0:255];
    reg [127:0] wide_acc;
    reg [31:0] crc;
    integer i, j, k;

    function [31:0] crc32_byte;
        input [31:0] c;
        input [7:0]  b;
        reg [31:0] tmp;
        integer bit_i;
        begin
            tmp = c ^ {24'd0, b};
            for (bit_i = 0; bit_i < 8; bit_i = bit_i + 1) begin
                if (tmp[0])
                    tmp = (tmp >> 1) ^ 32'hedb88320;
                else
                    tmp = tmp >> 1;
            end
            crc32_byte = tmp;
        end
    endfunction

    function [31:0] mix32;
        input [31:0] x;
        input [31:0] y;
        reg [31:0] t;
        begin
            t = (x ^ {y[15:0], y[31:16]}) + (y * 32'h0100_0193);
            t = t ^ (t >> 13);
            mix32 = {t[7:0], t[15:8], t[23:16], t[31:24]};
        end
    endfunction

    task automatic permute_block;
        input [7:0] base;
        inout [127:0] state;
        reg [31:0] v0, v1, v2, v3;
        integer idx;
        begin
            v0 = state[31:0];
            v1 = state[63:32];
            v2 = state[95:64];
            v3 = state[127:96];
            for (idx = 0; idx < 4; idx = idx + 1) begin
                v0 = mix32(v0 + mem[(base + idx) & 8'hff], v1);
                v1 = mix32(v1 ^ v2, v3 + idx);
                v2 = v2 + {v0[23:0], v0[31:24]};
                v3 = v3 ^ v1;
                mem[(base + idx) & 8'hff] = v0 ^ v3;
            end
            state = {v3, v2, v1, v0};
        end
    endtask

    reg [31:0] tmp_swap;
    reg [7:0]  sel_byte;
    initial begin
        for (i = 0; i < 256; i = i + 1)
            mem[i] = (i * 32'h9e37_79b9) ^ 32'h55aa_33cc;

        wide_acc = 128'h01234567_89abcdef_fedcba98_76543210;
        crc = 32'hffff_ffff;

        for (i = 0; i < `ITERS; i = i + 1) begin
            permute_block(i[7:0], wide_acc);

            // Part-selects and byte-level CRC32
            for (j = 0; j < 4; j = j + 1) begin
                sel_byte = wide_acc[(j * 8) +: 8] ^ wide_acc[(64 + j * 8) +: 8];
                crc = crc32_byte(crc, sel_byte);
            end

            // Array neighborhood bubble/XOR pass
            for (k = 0; k < 8; k = k + 1) begin
                if (mem[(i + k) & 8'hff] > mem[(i + k + 1) & 8'hff]) begin
                    tmp_swap = mem[(i + k) & 8'hff];
                    mem[(i + k) & 8'hff] = mem[(i + k + 1) & 8'hff];
                    mem[(i + k + 1) & 8'hff] = tmp_swap ^ crc;
                end
            end

            // Bit-select scatter
            wide_acc[i[6:0]] = wide_acc[i[6:0]] ^ crc[0];
        end

        $display("03_procedural_tb ITERS=%0d crc=%08h wide=%08h", `ITERS, crc, wide_acc[31:0] ^ wide_acc[127:96]);
        $finish;
    end
endmodule
