.PHONY: sim debounce puente ascensor wave

sim: debounce puente ascensor

debounce:
	iverilog -g2012 -o sim_deb.out src/debounce.v tb/tb_debounce.v && vvp sim_deb.out

puente:
	iverilog -g2012 -o sim_puente.out src/puente_h.v tb/tb_puente_h.v && vvp sim_puente.out

ascensor:
	iverilog -g2012 -o sim_asc.out src/debounce.v src/puente_h.v src/ascensor_top.v tb/tb_ascensor.v && vvp sim_asc.out

wave:
	gtkwave tb_ascensor.vcd
