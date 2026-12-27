// An unnamed intermediate net whose first operand is a constant must still
// carry X/Z (e.g. 32'd77 / v), while declared 2-state variables stay 2-state.
module test;
  reg [31:0] v;
  reg [31:0] s = 32'hff;
  reg failed = 0;

  wire [31:0] xdiv = s ^ (32'd77 / v);
  wire [31:0] xmod = s ^ (32'd77 % v);
  wire [31:0] xshr = s >> (32'd77 / v);
  wire        xred = ^(32'd77 / v);
  wire [31:0] xmux = (32'd77 / v) ? 1 : 2;
  wire [31:0] xsdv = s ^ (32'sd77 / $signed(v));

  bit [31:0] b;
  assign b = v;
  wire [31:0] xbit = b + 32'd1;

  task check(input [31:0] got, input [31:0] expected, input [8*4:1] name);
    if (got !== expected) begin
      $display("FAILED: %0s = %h, expected %h", name, got, expected);
      failed = 1;
    end
  endtask

  initial begin
    v = 3;
    #1;
    check(xdiv, 32'he6, "xdiv");
    check(xmod, 32'hfd, "xmod");
    check(xbit, 32'd4, "xbit");

    v = 0;
    #1;
    check(xdiv, 32'bx, "xdiv");
    check(xmod, 32'bx, "xmod");
    check(xshr, 32'bx, "xshr");
    check({31'b0, xred}, {31'b0, 1'bx}, "xred");
    check(xmux, {30'b0, 2'bxx}, "xmux");
    check(xsdv, 32'bx, "xsdv");

    v = 'bx;
    #1;
    check(xdiv, 32'bx, "xdiv");
    check(xmod, 32'bx, "xmod");
    check(xshr, 32'bx, "xshr");
    check(b, 32'd0, "b");
    check(xbit, 32'd1, "xbit");

    if (!failed) $display("PASSED");
  end
endmodule
