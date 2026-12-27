// $monitor displays when an argument changes, even if the value is restored in
// the same time step, or only its strength changes.
module t;
  reg a = 0;
  reg [3:0] r = 0;
  reg [3:0] m [0:1];
  wire y;
  assign (weak1, weak0) y = 1'b1;
  assign (pull1, pull0) y = a ? 1'b1 : 1'bz;

  initial begin
    m[0] = 0;
    m[1] = 0;
    $monitor("%0d %v r0=%b m1=%0d", $time, y, r[0], m[1]);
    #1 a = 1;                 // strength only
    #1 a = 0;                 // strength only
    #1 r = 1; r = 0;          // glitch
    #1 r = 4; r = 0;          // does not touch r[0]
    #1 m[0] = 1;              // another word
    #1 m[1] = 2; m[1] = 0;    // glitch
    #1 m[1] <= 3; m[1] <= 0;  // glitch
    #1 r = 2;                 // does not touch r[0]
    #1 $strobe("strobe first"); r = 3;
    #1 $display("PASSED");
  end
endmodule
