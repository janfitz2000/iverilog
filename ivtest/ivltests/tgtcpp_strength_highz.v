// A lone highz0/highz1 driver turns the matching value into z.
module test;
  reg a = 0, c = 1;
  wire o1; not (highz1,strong0) (o1, a);
  wire o2; assign (highz1,strong0) o2 = c;
  wire [1:0] o3; assign (strong1,highz0) o3 = {a,c};
  wire o4; assign (highz1,strong0) o4 = ~a & c;
  wire o5; assign (highz1,strong0) #1 o5 = c;
  wor o6; not (highz1,strong0) (o6, a);
  reg failed = 0;

  initial begin
    #5 if ({o1,o2,o3,o4,o5,o6} !== 7'bzzz1zzz) failed = 1;
    a = 1; c = 0;
    #5 if ({o1,o2,o3,o4,o5,o6} !== 7'b001z000) failed = 1;
    if (failed) $display("FAILED"); else $display("PASSED");
  end
endmodule
