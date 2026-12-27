// Whole unpacked array assignment, blocking and non-blocking (IEEE 1800 7.6).
module t;
  logic [7:0] a [0:3], b [0:3], d [3:0], n [0:3];
  bit [7:0] two [0:3], tw [0:3];
  logic [99:0] wa [0:1], wb [0:1];
  real ra [0:1], rb [0:1];
  int m [1:0][0:2], mm [1:0][0:2];
  logic [7:0] q [0:3], qq [0:3], c [0:3];
  wire [7:0] w3 = b[3], wd = d[0], wn = n[1];
  logic [7:0] cq0;
  logic clk = 0;
  integer i, j, errs = 0;

  task check(input logic ok, input int id);
    if (ok !== 1'b1) begin $display("FAILED %0d", id); errs++; end
  endtask

  always_comb c = q;
  always @(posedge clk) qq <= q;

  function automatic int last(int seed);
    int x [0:2], y [0:2];
    for (int k = 0; k < 3; k++) x[k] = seed + k;
    y = x;
    return y[2];
  endfunction

  initial begin
    for (i = 0; i < 4; i++) a[i] = i + 1;
    a[2] = 8'hxz;
    b = a;
    check(b[0] === 1 && b[1] === 2 && b[2] === 8'hxz && b[3] === 4, 1);
    d = a;  // words correspond left to right
    check(d[3] === 1 && d[0] === 4, 2);
    for (i = 0; i < 4; i++) two[i] = i + 1;
    tw = two;
    check(tw[0] === 1 && tw[3] === 4, 3);
    n = d;
    check(n[0] === 1 && n[3] === 4, 4);
    #1 check(w3 === 4 && wd === 4 && wn === 2, 5);
    a = a;
    check(a[3] === 4, 6);

    wa[0] = 100'h9_0000_0000_0000_0001; wa[1] = 'x;
    wb = wa;
    check(wb[0] === wa[0] && wb[1] === wa[1], 7);
    ra[0] = 1.5; ra[1] = -2.0;
    rb = ra;
    check(rb[0] == 1.5 && rb[1] == -2.0, 8);
    for (i = 0; i < 2; i++) for (j = 0; j < 3; j++) m[i][j] = 10*i + j;
    mm = m;
    check(mm[1][2] === 12 && mm[0][0] === 0 && mm[1][0] === 10, 9);
    check(last(5) == 7, 10);

    b <= a;
    b[0] = 99;
    a[1] = 77;
    check(b[0] === 99, 11);
    #1 check(b[0] === 1 && b[1] === 2, 12);
    b <= #3 a;
    a[1] = 0;
    #2 check(b[1] === 2, 13);
    #2 check(b[1] === 77 && w3 === 4, 14);
    rb[0] = 0;
    rb <= ra;
    #1 check(rb[0] == 1.5, 15);
    a[3] = 40; d <= a;
    #1 check(d[0] === 40 && wd === 40, 16);

    for (i = 0; i < 4; i++) q[i] = 8'h10 + i;
    #1 check(c[3] === 8'h13, 17);
    clk = 1;
    #1 check(qq[2] === 8'h12, 18);
    if (errs == 0) $display("PASSED");
  end
endmodule
