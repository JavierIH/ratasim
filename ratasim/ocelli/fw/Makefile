# Ocelli's firmware (the submodule external/ocelli, or OCELLI_DIR) as a shared library for the simulator: all of its
# Core/Src, unchanged, but for what only its ARM build needs (system_stm32f4xx.c, syscalls.c, sysmem.c), on the
# simulated chip (ochip.c), whose include/stm32f4xx_hal.h stands for ST's HAL (its Drivers/ are not used).
# include/osim.h forced into each of its files: each pass of its loops takes time. Its main() built renamed
# (ocelli_main). -Bsymbolic: its globals are its own (the robots' libraries share names).
RATASIM    ?= $(abspath ../..)
OCELLI_DIR ?= $(abspath $(RATASIM)/../external/ocelli)
CORE  := $(OCELLI_DIR)/program/mouse_program/Core
BUILD := ../build
OBJ   := $(BUILD)/obj
LIB   := $(BUILD)/libocellifw.so
SKIP  := system_stm32f4xx.c syscalls.c sysmem.c
SRC   := $(filter-out $(addprefix $(CORE)/Src/,$(SKIP)),$(wildcard $(CORE)/Src/*.c))
OBJS  := $(patsubst $(CORE)/Src/%.c,$(OBJ)/%.o,$(SRC)) $(OBJ)/ochip.o
HEADERS := $(wildcard include/*.h) $(wildcard $(RATASIM)/koguma/fw/include/*.h) $(wildcard $(CORE)/Inc/*.h) Makefile
CFLAGS := -std=gnu11 -O2 -g -fPIC -w -fcommon -fno-builtin-printf -U_FORTIFY_SOURCE -D_FORTIFY_SOURCE=0 \
          -Wno-error=incompatible-pointer-types -Wno-error=int-conversion -Wno-error=implicit-function-declaration \
          -DSTM32F405xx -Iinclude -I$(RATASIM)/chip -I$(CORE)/Inc -I$(RATASIM)

.PHONY: all clean
all: $(LIB)

$(OBJ)/main.o: $(CORE)/Src/main.c $(HEADERS)
	@mkdir -p $(OBJ)
	@$(CC) $(CFLAGS) -include osim.h -Dmain=ocelli_main -c -o $@ $<

$(OBJ)/%.o: $(CORE)/Src/%.c $(HEADERS)
	@mkdir -p $(OBJ)
	@$(CC) $(CFLAGS) -include osim.h -c -o $@ $<

$(OBJ)/ochip.o: ochip.c $(wildcard $(RATASIM)/chip/*.h) $(HEADERS)
	@mkdir -p $(OBJ)
	@$(CC) $(CFLAGS) -c -o $@ $<

$(LIB): $(OBJS)
	@$(CC) -shared -Wl,-Bsymbolic -Wl,--no-undefined -o $@ $(OBJS) -lm

clean:
	rm -rf $(LIB) $(OBJ)
