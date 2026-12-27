// Continuous assigns calling a function see declaration initializers and
// are evaluated at time 0 also if the inputs never change.
module t;
  int k = 4;
  logic [7:0] j = 4, i4 = 2, un;
  logic [3:0] p;
  function int f(int x); return x + 1; endfunction
  function logic [7:0] g(input [7:0] x); g = x * 2; endfunction
  function logic [7:0] isx(input [7:0] x); isx = (x === 8'bx) ? 8'd5 : x; endfunction
  function int px(input [3:0] x); px = (x === 4'bx) ? 100 : x; endfunction

  wire [7:0] w = g(j);
  wire [31:0] c = f(k) + 100;
  wire [7:0] d = isx(un);
  wire [7:0] e = g(g(i4));
  wire [31:0] h = px(p);

  initial begin
    p = 3;
    #1;
    if (w === 8 && c === 105 && d === 5 && e === 8 && h === 3) $display("PASSED");
    else $display("FAILED %0d %0d %0d %0d %0d", w, c, d, e, h);
  end
endmodule
