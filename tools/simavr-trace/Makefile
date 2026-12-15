# Builds the simavr reference tracer used by `cargo test -p microsim-avr -- --include-ignored`.
#
# SIMAVR must point at a built checkout of https://github.com/buserror/simavr
# (run `make -C simavr` there first). The default assumes it sits next to
# this repository.
SIMAVR ?= ../../../simavr

LIB := $(firstword $(wildcard $(SIMAVR)/simavr/obj-*/libsimavr.a))

simavr-trace: trace.c $(LIB)
	$(if $(LIB),,$(error no libsimavr.a under $(SIMAVR)/simavr; build simavr or set SIMAVR=))
	$(CC) -O2 -Wall -Wextra -I$(SIMAVR)/simavr/sim -I$(SIMAVR)/simavr -o $@ trace.c $(LIB) -lelf -lm

clean:
	rm -f simavr-trace
