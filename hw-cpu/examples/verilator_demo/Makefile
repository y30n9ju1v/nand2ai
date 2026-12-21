.PHONY: lint sim clean

lint:
	verilator --lint-only -Wall alu32_smoke.sv

sim:
	verilator --cc --exe --build --trace -Wall \
	  alu32_smoke.sv tb_alu32.cpp -o sim_alu32
	./obj_dir/sim_alu32

clean:
	rm -rf obj_dir alu32_smoke.vcd
