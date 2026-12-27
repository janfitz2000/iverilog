// Drive strengths, including highz0/highz1, apply on wor/wand nets too.
module test;
  reg a = 0, b = 0, c = 1;
  wor o; not (highz1,strong0) (o, a); buf (o, b);
  wor p; assign (highz1,strong0) p = ~a; assign p = b;
  wand q; not (strong1,highz0) (q, c); buf (q, c);
  wor [1:0] r; assign (strong1,highz0) r = {a,c}; assign (highz1,strong0) r = {c,a};
  trior t; bufif1 (highz1,strong0) (t, c, c); buf (t, b);
  wor u; assign (weak1,weak0) u = a; assign (weak1,weak0) u = c;
  wand x; assign (pull1,pull0) #1 x = a; assign (pull1,pull0) x = c;
  reg failed = 0;

  initial begin
    #5 if ({o,p,q,r,t,u,x} !== 8'b001z1010) failed = 1;
    $display("%b %b %b %b %b %b %b", o, p, q, r, t, u, x);
    a = 1; b = 1; c = 0;
    #5 if ({o,p,q,r,t,u,x} !== 8'b1101z110) failed = 1;
    $display("%b %b %b %b %b %b %b", o, p, q, r, t, u, x);
    if (failed) $display("FAILED"); else $display("PASSED");
  end
endmodule
