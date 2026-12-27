// Run with -lx2. The gold file checks that the requested format, and not
// VCD, is written. tgt-cpp used to ignore the flag.
module top;
  reg [7:0] a = 0;
  reg [7:0] mem [0:1];
  real r = 0.0;
  event e;

  initial begin
    $dumpfile("work/tgtcpp_lxt2");
    $dumpvars(0, top, mem[1]);
    $dumpvars(0, e);
    #1 a = 8'h5a; mem[1] = a; r = 1.5; -> e;
    #1 $dumpoff;
    #1 $dumpon;
    #1 $dumpall;
    $dumpflush;
    $dumpfile("work/late");
    if (a === 8'h5a && mem[1] === 8'h5a) $display("PASSED");
    else $display("FAILED");
  end
endmodule
