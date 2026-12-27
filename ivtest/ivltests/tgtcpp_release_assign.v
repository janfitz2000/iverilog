// release of a variable with an active procedural assign returns it to the
// assigned value (IEEE 1364 9.3.2).
module t;
  reg [7:0] r = 0, b = 7;
  reg failed = 0;

  task check(input [7:0] exp);
    if (r !== exp) begin
      $display("FAILED: at %0t r=%h expected %h", $time, r, exp);
      failed = 1;
    end
  endtask

  initial begin
    assign r = b;
    #1 force r = 8'd30;
    #1 check(8'd30);
    release r; check(8'd7);
    b = 9; #1 check(8'd9);

    force r = 8'hff;
    b = 8'h21;             // assign source changes while forced
    #1 check(8'hff);
    release r[3:0]; check(8'hf1);
    release r[7:4]; check(8'h21);

    r = 0; check(8'h21);   // still assigned
    force r = 8'd3; deassign r;
    #1 release r; check(8'd3);
    r = 8'd4; check(8'd4);

    if (!failed) $display("PASSED");
  end
endmodule
