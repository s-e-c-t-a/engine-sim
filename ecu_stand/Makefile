# Independent software-only prototype; no FPGA synthesis or hardware access.
FSOC_HOME ?= $(abspath ../../fsoc)
RTL := $(FSOC_HOME)/rtl
BUILD := build
SOURCES := $(addprefix $(RTL)/,trigger_36_1.v angle_clock.v spark_ch.v inj_ch.v ecu_csr.v ecu_core.v)

.PHONY: all test clean
all: $(BUILD)/obj/ecu_bridge

$(BUILD)/obj/ecu_bridge: bridge.cpp $(SOURCES)
	mkdir -p $(BUILD)
	verilator --cc --exe --build -Wno-fatal --top-module ecu_core \
		-GN_CH=4 -GCLK_HZ=1000000 --Mdir $(abspath $(BUILD)/obj) \
		-o ecu_bridge $(SOURCES) $(abspath bridge.cpp)

test: all
	python3 -m unittest discover -s tests -v

clean:
	rm -rf $(BUILD)
