// force drives strong whatever the drivers of the net drive, and release
// gives the driven strength back (1364-2005 9.3.2).
module test;
  wire w; pullup (w);
  wire m; assign m = w; assign (pull1,pull0) m = 1'b1;
  reg d = 0;
  wire [3:0] p; assign (pull1,weak0) p = {d, 3'b101};
  wire [1:0] c;
  assign c[0] = 1'b0;

  initial begin
    #1 $display("%v %v", w, m);
    force w = 1'b1; #1 $display("%v %v %b", w, m, m);
    force w = 1'b0; #1 $display("%v %v %b", w, m, m);
    release w; #1 $display("%v %v %b", w, m, m);

    force p[2:1] = 2'b10; #1 $display("%v %b", p, p);
    d = 1; #1 $display("%v %b", p, p);
    release p[1]; #1 $display("%v %b", p, p);
    force p = 4'b0z1x; #1 $display("%v %b", p, p);
    release p; #1 $display("%v %b", p, p);
  end
endmodule
