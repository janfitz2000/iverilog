// $clog2 and the integer arguments of other system functions, on signals
// narrower and wider than 64 bits.
module tgtcpp_clog2;
  reg        a1;
  reg [31:0] a32;
  reg [63:0] a64;
  reg [64:0] a65;
  reg [127:0] a128;
  reg signed [7:0] s8;
  reg [7:0]  u8;
  integer    seed, r;
  reg        failed = 0;

  wire [31:0] y1 = $clog2(a1);
  wire [31:0] y32 = $clog2(a32);
  wire [31:0] y65 = $clog2(a65);
  wire [31:0] y128 = $clog2(a128);
  wire [99:0] yw = $clog2(s8);

  task check(input [31:0] got, input [31:0] exp, input integer line);
    if (got !== exp) begin
      $display("FAILED: line %0d got %h expected %h", line, got, exp);
      failed = 1;
    end
  endtask

  initial begin
    a1 = 0; a32 = 0; a64 = 0; a65 = 0; a128 = 0; s8 = 0;
    #1;
    check($clog2(a1), 0, `__LINE__);
    check($clog2(a32), 0, `__LINE__);
    check($clog2(a65), 0, `__LINE__);
    check(y128, 0, `__LINE__);
    a1 = 1; a32 = 1; a64 = 2; a65 = 1; a128 = 1; s8 = -1;
    #1;
    check($clog2(a1), 0, `__LINE__);
    check($clog2(a32), 0, `__LINE__);
    check($clog2(a64), 1, `__LINE__);
    check($clog2(a65), 0, `__LINE__);
    check($clog2(s8), 8, `__LINE__);
    check(y1, 0, `__LINE__);
    check(y32, 0, `__LINE__);
    check(yw, 8, `__LINE__);
    a32 = 1024; a64 = 64'h8000_0000_0000_0001; a65 = 65'h1_0000_0000_0000_0000;
    a128 = 128'd1 << 127; s8 = -128;
    #1;
    check($clog2(a32), 10, `__LINE__);
    check($clog2(a32 + 1), 11, `__LINE__);
    check($clog2(a64), 64, `__LINE__);
    check($clog2(a65), 64, `__LINE__);
    check($clog2(a128), 127, `__LINE__);
    check($clog2(s8), 7, `__LINE__);
    check(y32, 10, `__LINE__);
    check(y65, 64, `__LINE__);
    check(y128, 127, `__LINE__);
    a32 = 32'h0000_x001; a65 = 65'bz; a128[5] = 1'bx;
    #1;
    check($clog2(a32), 32'bx, `__LINE__);
    check(y32, 32'bx, `__LINE__);
    check(y65, 32'bx, `__LINE__);
    check(y128, 32'bx, `__LINE__);

    // Signed arguments are sign extended, unsigned ones are not.
    seed = 1; u8 = 200; s8 = -100;
    r = $dist_uniform(seed, 150, u8);
    check(r >= 150 && r <= 200, 1, `__LINE__);
    r = $dist_uniform(seed, s8, -50);
    check(r >= -100 && r <= -50, 1, `__LINE__);
    s8 = -1;
    r = $urandom_range(s8, 32'hffff_fff0);
    check(r >= -16 && r <= -1, 1, `__LINE__);

    a32 = 32'hffff_ffff; a65 = 65'h12_0000_0005;
    check($itor(a32) == -1.0, 1, `__LINE__);
    check($itor(a65) == 5.0, 1, `__LINE__);
    check($itor(u8) == 200.0, 1, `__LINE__);

    if (!failed) $display("PASSED");
  end
endmodule
