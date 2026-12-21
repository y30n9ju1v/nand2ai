// tb_alu32.cpp — Verilator C++ testbench for alu32_smoke.sv
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include "Valu32_smoke.h"
#include "verilated.h"
#include "verilated_vcd_c.h"

struct Vec {
  uint32_t a;
  uint32_t b;
  uint8_t  op;
  uint32_t expected;
  const char *name;
};

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  Verilated::traceEverOn(true);

  Valu32_smoke dut;
  VerilatedVcdC tfp;
  dut.trace(&tfp, 99);
  tfp.open("alu32_smoke.vcd");

  const Vec tests[] = {
      {10, 3, 0, 13, "ADD"},
      {10, 10, 1, 0, "SUB_ZERO"},
      {0xF0F0u, 0x0FF0u, 2, 0x00F0u, "AND"},
      {0xF000u, 0x000Fu, 3, 0xF00Fu, "OR"},
      {0xAAAAu, 0x5555u, 4, 0xFFFFu, "XOR"},
      {1u, 5, 5, 32u, "SLL"},
      {64u, 3, 6, 8u, "SRL"},
      {uint32_t(-5), 2, 7, 1u, "SLT_NEG"},
  };

  uint64_t t = 0;
  int failed = 0;
  for (const auto &v : tests) {
    dut.a = v.a;
    dut.b = v.b;
    dut.op = v.op;
    dut.eval();
    tfp.dump(t);
    t += 10;

    uint32_t exp_zero = (v.expected == 0) ? 1u : 0u;
    if (dut.y != v.expected || dut.zero != exp_zero) {
      std::fprintf(stderr, "FAIL %s: got y=0x%x zero=%u (exp 0x%x)\n",
                   v.name, dut.y, dut.zero, v.expected);
      failed++;
    }
  }

  tfp.close();
  if (failed > 0) {
    return EXIT_FAILURE;
  }
  std::printf("ALL 8 VERILATOR ALU SMOKE TESTS PASSED\n");
  return EXIT_SUCCESS;
}
