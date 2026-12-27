// A real going from -0.0 to 0.0 is not a value change, so @(r) does not wake.
module t;
  real r;
  integer n = 0;
  always @(r) n = n + 1;
  initial begin
    r = 1;
    #1 n = 0;
    r = -0.0;
    #1 r = 0.0;
    #1;
    if (n !== 1) $display("FAILED: %0d events", n);
    else if (1.0 / r < 0.0) $display("FAILED: 0.0 was not stored");
    else $display("PASSED");
  end
endmodule
