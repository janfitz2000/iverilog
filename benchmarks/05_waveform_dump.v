`timescale 1ns/1ps
`ifndef CYCLES
`define CYCLES 10000
`endif

// Waveform dump benchmark: identical RTL workload to 01_rtl_datapath.v
// Compile with -DDUMP_WAVE and pass -DDUMP_FILE=\"...\" to compare:
//   (a) no dump
//   (b) VCD (default vvp)
//   (c) FST (vvp -fst)
//   (d) LXT2 (vvp -lxt2)
`include "01_rtl_datapath.v"

module wave_ctrl;
`ifdef DUMP_WAVE
    initial begin
        $dumpfile(`DUMP_FILE);
        $dumpvars(0, tb);
    end
`endif
endmodule
