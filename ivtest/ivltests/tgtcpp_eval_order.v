// Operands with side effects must be evaluated in the same order as vvp.
module tgtcpp_eval_order;
  integer n, i, fails;
  integer mem [0:7];
  real x, rmem [0:7];
  reg [31:0] r, v, seed;
  reg [63:0] w;
  reg [23:0] c;
  reg [15:0] hi, lo;

  function integer f(input integer unused);
    begin
      n = n + 1;
      f = n;
    end
  endfunction

  function real rf(input integer unused);
    begin
      n = n + 1;
      rf = n;
    end
  endfunction

  function integer two(input integer a, input integer b);
    two = a*100 + b;
  endfunction

  task check(input [63:0] got, input [63:0] want, input [8*8:1] what);
    if (got !== want) begin
      $display("FAILED: %0s got %h want %h", what, got, want);
      fails = fails + 1;
    end
  endtask

  initial begin
    fails = 0;
    n = 0; c = {f(0), f(0), f(0)} ; check(c, 24'h000003, "concat");
    n = 0; w = {f(0), f(0)}; check(w, 64'h00000001_00000002, "concat2");
    n = 0; w = {{0{f(0)}}, f(0), f(0)}; check(w, 64'h00000002_00000003, "zrep");
    seed = 1; w = {$random(seed), $random(seed)};
    seed = 1; r = $random(seed); v = $random(seed); check(w, {r, v}, "random");
    n = 0; r = f(0) - f(0); check(r, 32'hffffffff, "sub");
    n = 5; r = n - f(0); check(r, 32'hffffffff, "read-sub");
    n = 0; r = f(0) < f(0); check(r, 1, "lt");
    n = 0; r = f(0) > f(0); check(r, 1, "gt");
    n = 0; r = f(0) >= f(0); check(r, 1, "ge");
    n = 0; r = f(0) << f(0); check(r, 4, "shl");
    n = 1; r = f(0) ** f(0); check(r, 8, "pow");
    n = 0; r = two(f(0), f(0)); check(r, 102, "args");
    n = 5; r = two(n, f(0)); check(r, 506, "read-arg");
    n = 0; x = rf(0) - rf(0); check($rtoi(-x), 1, "real-sub");
    n = 0; r = rf(0) > rf(0); check(r, 1, "real-gt");
    v = 32'h87654321; n = 0; r = v[f(0)*4 +: 8]; check(r, 8'h32, "select");
    r = 1'bx ? f(0) : f(0); check(n, 3, "blend");

    for (i = 0; i < 8; i = i + 1) begin mem[i] = 0; rmem[i] = 0; end
    n = 0; mem[f(0)] = f(0); check(mem[2], 1, "idx-rv");
    n = 0; mem[f(0)] += f(0); check(mem[1], 0 + mem[2] + 1, "idx-op");
    n = 0; r = 0; r[f(0) +: 4] = f(0); check(r, 4, "part-rv");
    n = 0; rmem[f(0)] = rf(0); check($rtoi(rmem[2]), 1, "real-idx");
    n = 0; mem[f(0)] <= f(0); #1 check(mem[2], 1, "nb-idx");
    r = 1; n = 0; r += f(0); check(r, 2, "comp");
    n = 10; n += f(0); check(n, 21, "comp-rd");

    // Plain signal arguments are read after the other arguments (see gold).
    n = 5; $display("args %0d %0d %0d", n, f(0), n + 0);

    if (fails == 0) $display("PASSED");
  end
endmodule
