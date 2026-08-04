# =====================================================================
# FPGA Accident Detector -- simulation makefile
#
#   make sim    build and run the 8-vector regression (Icarus Verilog)
#   make wave   run, then open the VCD in GTKWave
#   make lint   syntax/elaboration check with all warnings enabled
#   make clean  remove simulation products
# =====================================================================

RTL     := $(wildcard src/*.v)
TB      := tb/accident_detector_tb.v tb/adxl345_model.v
SIM_BIN := sim/accident_sim
VCD     := sim/wave.vcd

IVFLAGS := -Wall -g2005

.PHONY: sim wave lint clean

sim: $(SIM_BIN)
	@vvp $(SIM_BIN)

$(SIM_BIN): $(RTL) $(TB)
	@mkdir -p sim
	@iverilog $(IVFLAGS) -o $@ $(TB) $(RTL)

wave: $(SIM_BIN)
	@vvp $(SIM_BIN) +dump
	@gtkwave $(VCD) &

lint:
	@iverilog $(IVFLAGS) -o /dev/null $(TB) $(RTL) && echo "lint: clean"

clean:
	@rm -rf sim/*.vcd $(SIM_BIN)
	@echo "cleaned"
