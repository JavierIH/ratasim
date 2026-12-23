# A firmware written against ratasim's minimal HAL (hal.h) as a shared library for the simulator: its .c files
# (STARTER_FW_DIR: by default example/, a left wall follower) and hal_sim.c, the HAL on ratasim/chip/core.h.
# Its main() is built renamed (firmware_main), its printf is hal_printf.
# -Bsymbolic: its globals are its own (the robots' libraries share names).
STARTER_FW_DIR ?= $(abspath example)
RATASIM        ?= $(abspath ../..)
APP     := $(wildcard $(STARTER_FW_DIR)/*.c)
BUILD   := ../build
LIB     := $(BUILD)/libstarterfw.so
CFLAGS  := -std=gnu11 -O2 -g -fPIC -Wall -Wno-unused-function -I. -I$(RATASIM)/chip -I$(STARTER_FW_DIR) \
           -U_FORTIFY_SOURCE -D_FORTIFY_SOURCE=0 -Dmain=firmware_main -Dprintf=hal_printf

.PHONY: all clean
all: $(LIB)

$(LIB): $(APP) hal_sim.c hal.h $(wildcard $(RATASIM)/chip/*.h) $(wildcard $(STARTER_FW_DIR)/*.h) Makefile
	@test -n "$(APP)" || { echo "no .c files in $(STARTER_FW_DIR)"; exit 1; }
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS) -shared -Wl,-Bsymbolic -o $@ $(APP) hal_sim.c -lm

clean:
	rm -f $(LIB)
