# rays.c as a shared library for ratasim/ir.py. No -march nor contraction into fused operations: its lengths are
# mj_ray's, bit for bit.
BUILD  ?= ../build
CFLAGS := -std=gnu11 -O2 -fPIC -ffp-contract=off -Wall -Wextra

$(BUILD)/librays.so: rays.c Makefile
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS) -shared -o $@ $< -lm
