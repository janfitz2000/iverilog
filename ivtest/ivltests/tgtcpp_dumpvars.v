// Waveform dump diagnostics must appear in statement order, and the
// array words and scopes named in $dumpvars must be accepted.
module top;
  reg [7:0] mem [0:3];
  reg \mem[3] ;
  reg a;
  event ev;
  integer i;

  sub u1();

  initial begin
    $display("before");
    $dumpfile("work/tgtcpp_dumpvars.vcd");
    for (i = 2; i < 4; i = i + 1) $dumpvars(0, mem[i]);
    $dumpfile("work/unused.vcd");
    $dumpvars(0, u1, ev);
    $dumpvars(0, u1);
    $dumpvars(0, u1.r, mem[3]);
    $dumpvars(0, top);
    $display("after");
    a = 0;
    mem[3] = 8'h12;
    #1 -> ev;
    $dumpvars;
    a = 1;
    #1 $dumpflush;
    if (mem[3] === 8'h12) $display("PASSED");
    else $display("FAILED");
  end
endmodule

module sub;
  reg r;
  initial r = 1'b1;
endmodule
