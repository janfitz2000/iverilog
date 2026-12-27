// A delayed driver drives x until its first value matures.
module t;
  reg a = 0, en = 0;
  wire y1, y2, y3, y4;
  tri0 t0;
  tri1 t1;
  wand wa;
  bufif0 #5 g1(y1, a, en);
  buf #5 g2(y2, a);
  and #5 g3(y3, a, a);
  buf #5 g4(y3, a);
  assign #5 y4 = a;
  assign y4 = 1'bz;
  assign #5 t0 = a ? 1'b1 : 1'bz;
  assign #5 t1 = a;
  assign #5 wa = a;
  assign wa = 1'b1;

  initial begin
    #1;
    if ({y1, y2, y3, y4, t0, t1, wa} !== 7'bxxxxxxx)
      $display("FAILED: before delay %b%b%b%b%b%b%b", y1, y2, y3, y4, t0, t1, wa);
    else begin
      #10;
      if ({y1, y2, y3, y4, t0, t1, wa} !== 7'b0000000)
        $display("FAILED: after delay %b%b%b%b%b%b%b", y1, y2, y3, y4, t0, t1, wa);
      else
        $display("PASSED");
    end
  end
endmodule
