// $display conversion flags, format warnings and the priority case warning.
`timescale 1ns/1ps
module top;
  reg [7:0] n; reg signed [7:0] sg; reg [15:0] m; real r; integer i;
  wire (weak1, weak0) [3:0] w = 4'b10x1;
  initial begin
    n = 8'h0a; sg = -5; m = 16'bzzxx_1010_0100_0001; r = -2.5; i = 65;
    #1234.567;
    $display("[%+d][%+5d][%+05d][%-05d][%+d]", n, n, n, sg, sg);
    $display("[%-05h][%008h][%-0h][%03b]", n, n, n, 4'h1);
    $display("[%c][%5c][%-5c][%05c]", i, "xy", i, i);
    $display("[%+f][%+10.2f][%010.2f]", 2.0, r, r);
    $display("[%h][%o][%b][%c][%0h]", r, 2.5, r*2, r*-26.0, 1.0e10);
    $display("[%h][%o][%0d][%b]", $time, $stime, $time, $stime);
    $display("[%t][%+t][%0t][%t]", "AB", 7, $realtime, r);
    $display("[%u][%z]", 32'h41424344, 64'h0000_0041_0000_0000);
    $display("[%v][%v]", w, w[2:1]);
    $display("% v|%y|%-05.3y|", n);
    $display("%d %h %b %o %s %c %t %f %v %m %u %z");
    $display("%5d %-05h %+8.3f|", );
    $display("abc%");
    $display("abc%5");
    $display("%5%|%-%|");
    $display("[%.3d][%+h][%.2s][%+c][%.1b]", n, n, "abc", "d", n);
    $display("%0l %l", n);
    $write("w %d\n");
    priority case (n) 8'h00: $display("zero"); endcase
    priority casez (n) 8'h00: $display("zero"); default: $display("default"); endcase
    begin : blk
      priority casex (n) 8'h01: $display("one"); endcase
      #1 priority case (n) 8'h01: $display("one"); endcase
    end
    $strobe("strobe [%y] %d", n);
  end
endmodule
