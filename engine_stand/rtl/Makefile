VERILATOR ?= verilator
BUILD_DIR ?= ../../build/rtl
BUILD := $(abspath $(BUILD_DIR))
LIB := $(BUILD)/libstand-ckp.so

.PHONY: all
all: $(LIB)

$(LIB): ckp_decoder.sv decoder.cpp Makefile
	mkdir -p $(BUILD)/obj
	$(VERILATOR) --cc --exe --build --top-module ckp_decoder \
		--Mdir $(BUILD)/obj -CFLAGS "-fPIC" -LDFLAGS "-shared" \
		-o $(LIB) ckp_decoder.sv $(abspath decoder.cpp)
