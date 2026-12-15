# Builds the Unicorn reference tracer used by `cargo test -p microsim-arm -- --include-ignored`.
#
# UNICORN must point at a checkout of https://github.com/unicorn-engine/unicorn,
# UNICORN_BUILD at its CMake build directory with the static library:
#
#   cmake -S unicorn -B unicorn/build -DUNICORN_ARCH=arm -DCMAKE_BUILD_TYPE=Release \
#       -DBUILD_SHARED_LIBS=OFF -DUNICORN_BUILD_TESTS=OFF
#   cmake --build unicorn/build
#
# The default assumes the checkout sits next to this repository.
UNICORN ?= ../../../unicorn
UNICORN_BUILD ?= $(UNICORN)/build

LIBS := $(UNICORN_BUILD)/libunicorn.a $(UNICORN_BUILD)/libarm-softmmu.a $(UNICORN_BUILD)/libunicorn-common.a

unicorn-trace: trace.c
	$(if $(wildcard $(UNICORN_BUILD)/libunicorn.a),,$(error no libunicorn.a in $(UNICORN_BUILD); build Unicorn or set UNICORN_BUILD=))
	$(CC) -O2 -Wall -Wextra -I$(UNICORN)/include -o $@ trace.c $(LIBS) -lm -lpthread

clean:
	rm -f unicorn-trace
