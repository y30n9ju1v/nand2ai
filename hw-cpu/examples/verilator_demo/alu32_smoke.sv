// alu32_smoke.sv — Minimal RV32I ALU subset for Verilator quick-start
module alu32_smoke (
  input  logic [31:0] a,
  input  logic [31:0] b,
  input  logic [2:0]  op,   // 0=ADD 1=SUB 2=AND 3=OR 4=XOR 5=SLL 6=SRL 7=SLT
  output logic [31:0] y,
  output logic        zero
);
  always_comb begin
    unique case (op)
      3'd0:    y = a + b;
      3'd1:    y = a - b;
      3'd2:    y = a & b;
      3'd3:    y = a | b;
      3'd4:    y = a ^ b;
      3'd5:    y = a << b[4:0];
      3'd6:    y = a >> b[4:0];
      3'd7:    y = ($signed(a) < $signed(b)) ? 32'd1 : 32'd0;
      default: y = 32'd0;
    endcase
    zero = (y == 32'd0);
  end
endmodule
