# ==============================================================================
# Makefile for the pointwise-delivery slave front-end
#
#   make sim       compile + run the self-checking testbench (Icarus Verilog)
#   make wave      same, plus a VCD dump (sim/wave.vcd)
#   make synth     yosys synthesis + hard no-latch gate check
#   make clean
# ==============================================================================
RTL   := rtl/slave_dispatch_frontend.v rtl/latency_slave.v
TB    := tb/tb_frontend.v
OUT   := sim/sim.out
GATE  := synth/slave_dispatch_frontend_gate.v

.PHONY: all sim wave synth clean

all: sim synth

sim: $(OUT)
	vvp $(OUT)

$(OUT): $(RTL) $(TB)
	@mkdir -p sim
	iverilog -g2001 -Wall -o $(OUT) $(RTL) $(TB)

wave: $(RTL) $(TB)
	@mkdir -p sim
	iverilog -g2001 -Wall -o $(OUT) $(RTL) $(TB)
	vvp $(OUT) +dump
	@echo "VCD written to sim/wave.vcd"

synth:
	@mkdir -p synth
	yosys -s synth/synth_frontend.ys > synth/synth.log
	@echo "--- latch gate (must print 0) ---"
	@l=$$(grep -c DLATCH $(GATE) || true); echo "DLATCH cells in gate netlist: $$l"; \
	if [ "$$l" != "0" ]; then echo "FAIL: latches inferred"; exit 1; fi
	@echo "Synthesis OK: no latches. Report in synth/cells.txt"

clean:
	rm -rf sim/*.out sim/*.vcd synth/*.txt synth/*.v synth/*.log
