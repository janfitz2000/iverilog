// A new $monitor does not undo $monitoroff (IEEE 1364 17.1.3); its first
// display still happens.
module t;
  reg [3:0] a = 0;
  initial begin
    #1 $monitoroff;
    $monitor("m %0d", a);
    #1 a = 5;
    #1 a = 6;
    #1 $monitoron;
    #1 a = 7;
    #1 $display("PASSED");
  end
endmodule
