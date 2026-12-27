// With "vvp -n", $stop reports and ends the run at once: pending $strobe and
// $monitor output is dropped, final blocks still run.
module t;
  integer i = 0;
  initial begin
    $monitor("m %0d", i);
    #1 i = 1;
    $strobe("FAILED: strobe after $stop");
    $display("PASSED");
    $stop;
    $display("FAILED: ran past $stop");
  end
  initial begin #1; #0 $display("FAILED: other process ran"); end
  final $display("final");
endmodule
