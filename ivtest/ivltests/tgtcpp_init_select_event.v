// Declaration initializers take effect before any process starts (IEEE 1800
// 6.8), so events on nets derived from those variables do not fire at time 0.
module t;
  reg [3:0] v = 0;
  reg a = 1, b = 0;
  wire s0 = v[0];
  wire inv = ~a;
  integer n = 0;

  always @(v[1]) n = n + 1;
  always @(v[3:2]) n = n + 1;
  always @({v[0], v[3]}) n = n + 1;
  always @(~a) n = n + 1;
  always @(a & b) n = n + 1;
  always @(s0) n = n + 1;
  always @(inv) n = n + 1;

  initial begin
    #1;
    if (n !== 0) $display("FAILED: %0d events at time 0", n);
    else begin
      v = 4'hf;
      #1;
      if (n !== 4) $display("FAILED: %0d events after a change", n);
      else $display("PASSED");
    end
  end
endmodule
