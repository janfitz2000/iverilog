// Function output and inout arguments are copied back to the actuals.
module t;
  int r, v, acc = 1, i, errs = 0;
  logic [7:0] m [0:3];
  logic [3:0] narrow;
  logic [15:0] wide;
  bit [7:0] two;
  real rv, ro, rio, ra [0:1];
  logic [7:0] q, p, pio;
  integer ix;
  wire [7:0] wq = q;

  function int f(int n, output int rem); rem = n % 10; return n / 10; endfunction
  function int g(inout int a); a += 5; return 0; endfunction
  function int h(output logic [7:0] o, inout logic [7:0] io);
    o = 8'hx5; io = io + 1; return 1; endfunction
  function int hr(output real o, inout real io); o = 1.5; io = io * 2; return 2; endfunction
  // A static output formal keeps its value between calls.
  function int keep(int set, output int o);
    int saved;
    if (set) saved = set;
    o = saved;
    return 0; endfunction
  function automatic int fact(int n, output int depth);
    int d, sub;
    if (n <= 1) begin depth = 1; return 1; end
    sub = fact(n - 1, d);
    depth = d + 1;
    return n * sub;
  endfunction
  function automatic int untouched(output int a, output bit [3:0] b); return 3; endfunction
  function int two_outs(output int a, output int b); a = 1; b = 2; return 0; endfunction
  function int bump(inout int a, input int b); a++; return a * 100 + b; endfunction
  function int next_i(int x); i = i + 1; return x; endfunction
  function int out_then_next(output int a); i = 2; a = 9; return 0; endfunction

  always_comb begin
    pio = p;
    v = h(q, pio);
  end

  task check(int got, int exp, int id);
    if (got !== exp) begin $display("FAILED %0d: got %0d, expected %0d", id, got, exp); errs++; end
  endtask

  int x, y, arr [0:3];

  initial begin
    v = f(12, r); check(v, 1, 1); check(r, 2, 2);
    v = g(acc); check(acc, 6, 3);
    m[2] = 10; i = 2;
    v = h(m[1], m[i]); check(m[1] === 8'hx5, 1, 4); check(m[2], 11, 5);
    v = h(narrow, m[2]); check(narrow, 5 & narrow, 6);
    v = h(wide, m[2]); check(wide === 16'h00x5, 1, 7);
    rio = 4.0;
    v = hr(ro, rio); check(ro == 1.5, 1, 9); check(rio == 8.0, 1, 10);
    ra[1] = 2.0;
    v = hr(ra[0], ra[1]); check(ra[0] == 1.5 && ra[1] == 4.0, 1, 11);
    v = keep(7, x); v = keep(0, y); check(y, 7, 12);
    v = fact(5, x); check(v, 120, 13); check(x, 5, 14);
    x = 99; y = 15; v = untouched(x, narrow); check(x, 0, 15); check(v, 3, 16);
    v = two_outs(x, x); check(x, 2, 17);
    x = 1; v = bump(x, x) + x; check(v, 203, 18);
    x = 1; i = 0; v = bump(x, next_i(5)); check(x, 2, 19); check(v, 205, 20);
    // The word index of an output actual is evaluated after the call.
    i = 0; arr[0] = 0; arr[2] = 0;
    v = out_then_next(arr[i]); check(arr[2], 9, 21); check(arr[0], 0, 22);
    // An x index discards the copy.
    i = 'x; ix = 'x; v = out_then_next(arr[ix]); check(arr[0], 0, 23);
    p = 20; #1; check(pio, 21, 24); check(wq === 8'hx5, 1, 25);
    if (errs == 0) $display("PASSED");
  end
endmodule
