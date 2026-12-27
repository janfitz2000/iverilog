// A continuous assign drives with its own strength (default strong). Only
// ports and nexus aliases keep the strength of the source (1364-2005 7.11).
module sub(input i, output o, inout io);
  assign o = i;
  initial #3 $display("sub %v %v %v", i, o, io);
endmodule

module test;
  reg a = 1, b = 0, s = 1;
  reg [3:0] v = 4'b1010;
  wire w; assign (weak1,weak0) w = a;
  wire [3:0] wv; assign (pull1,weak0) wv = v;
  wire m1 = w;
  wire m2; assign #1 m2 = w;
  wire m3; assign m3 = s ? w : b;
  wire m4 = wv[1];
  wire [1:0] m5 = wv[2:1];
  wire [3:0] m6 = wv;
  wire [1:0] m7 = {w, wv[0]};
  wire m8; assign (weak1,pull0) m8 = w;
  wire m9; assign m9 = w; assign (pull1,pull0) m9 = b;
  supply0 g;
  wire m10; assign m10 = g;
  wire e; bufif1 (e, a, 1'bx);
  wire m11 = e;
  wire po;
  sub u(w, po, w);

  initial #2 begin
    $display("%v %v %v %v %v", w, m1, m2, m3, m4);
    $display("%v %v %v %v", wv, m5, m6, m7);
    $display("%v %v %v %v %v %v %b", m8, m9, m10, e, m11, po, m9);
  end
endmodule
