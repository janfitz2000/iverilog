// A negative signed delay is sign-extended to 64 bits, so it is very large
// and does not expire during the test (IEEE 1364 9.7.1).
`timescale 1ns/1ns
module t;
  reg signed [3:0] s = -2;
  reg signed [7:0] m = -1;
  reg signed [69:0] w = -3;
  real r = -2.0;
  reg [3:0] q1 = 0, q2 = 0, q3 = 0, q4 = 0;
  reg failed = 0;

  initial begin
    q1 <= #(s) 4'd1;
    q2 <= #(s + 4'sd0) 4'd1;
    q3 <= #(w) 4'd1;
    q4 <= #(r) 4'd1;
  end
  initial #(s) begin $display("FAILED: #(s) at %0t", $time); failed = 1; end
  initial #(m) begin $display("FAILED: #(m) at %0t", $time); failed = 1; end
  initial #(w) begin $display("FAILED: #(w) at %0t", $time); failed = 1; end
  initial #5 #(s) begin $display("FAILED: late #(s) at %0t", $time); failed = 1; end

  initial begin
    #100;
    if ({q1, q2, q3, q4} !== 16'h0) begin
      $display("FAILED: q=%h%h%h%h", q1, q2, q3, q4);
      failed = 1;
    end
    if (!failed) $display("PASSED");
    $finish(0);
  end
endmodule
