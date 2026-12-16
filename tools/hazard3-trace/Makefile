# Builds the Hazard3 reference tracer used by
# `cargo test -p microsim-riscv -- --include-ignored`, with Verilator.
#
# HAZARD3 must point at a checkout of https://github.com/Wren6991/Hazard3 at
# 86fc4e3f, the revision in the RP2350. The default assumes the checkout
# sits next to this repository.
HAZARD3 ?= ../../../Hazard3
HDL := $(HAZARD3)/hdl
SOURCES = $(addprefix $(HDL)/,$(shell sed -n 's/^file //p' $(HDL)/hazard3.f))
OBJ := obj

# Hazard3's configuration header replicates by PMP_REGIONS, which some of
# its submodules leave at 0. That is legal inside a concatenation, which is
# where the header uses it.
VERILATOR_FLAGS := -O3 -Wno-fatal -Wno-lint -Wno-style -Wno-ZEROREPL --x-assign 0 --x-initial 0

hazard3-trace: top.v trace.cpp
	$(if $(wildcard $(HDL)/hazard3.f),,$(error no hazard3.f in $(HDL); set HAZARD3=))
	verilator --cc --exe --build -j 4 $(VERILATOR_FLAGS) --top-module top -Mdir $(OBJ) \
		-I$(HDL) top.v $(SOURCES) trace.cpp -o hazard3-trace
	cp $(OBJ)/hazard3-trace $@

clean:
	rm -rf $(OBJ) hazard3-trace
