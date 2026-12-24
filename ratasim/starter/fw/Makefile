# A firmware written against ratasim's minimal HAL (hal.h) as a shared library for the simulator: its .c and .cpp
# files (STARTER_FW_DIR, and its src/ if it has one: by default example/, a left wall follower; solver/ solves the
# maze) and hal_sim.c, the HAL on ratasim/chip/core.h. Its headers: in the same folders, its include/ and its inc/.
# An Arduino sketch: a .ino (its tabs too), or PlatformIO's src/ and lib/, with a wiring.h that says what is on each pin
# (sketch/ has one of each), on the Arduino core of ratasim/arduino/ and arduino/ (wired.cpp).
# An STM32CubeIDE or CubeMX project (its .ioc, or its Drivers/), with a wiring.h: its files on the simulated STM32 of
# cube/ (cube.cpp, the HAL's functions; cube.py finds its chip and its files).
# A file ratasim.mk in STARTER_FW_DIR, if there is one, is read here, for what is elsewhere or needs a flag:
#   SRC      += $(STARTER_FW_DIR)/lib/pid.c        # more files (SRC := $(filter-out ...) for fewer)
#   CPPFLAGS += -I$(STARTER_FW_DIR)/lib -DKP=3     # headers' folders, defines
#   CFLAGS, CXXFLAGS, LDLIBS                       # as in any Makefile
# Its main() keeps its name (hal_sim.c calls it); what it prints (printf, puts, putchar) goes to its serial port
# (hal_printf's: hal_sim.c's __wrap_*), and getchar() reads from it (hal_getchar: -1 if there is nothing);
# __NO_INLINE__: not glibc's inline ones.
# -Bsymbolic: its globals are its own (the robots' libraries share names).
STARTER_FW_DIR ?= $(abspath example)
RATASIM        ?= $(abspath ../..)
FOLDERS  := $(STARTER_FW_DIR) $(wildcard $(STARTER_FW_DIR)/src)
SRC      := $(foreach d,$(FOLDERS),$(wildcard $(d)/*.c $(d)/*.cpp $(d)/*.cc))
BUILD    := ../build
OBJ      := $(BUILD)/obj
LIB      := $(BUILD)/libstarterfw.so
CUBE     := $(strip $(wildcard $(STARTER_FW_DIR)/*.ioc $(STARTER_FW_DIR)/Drivers/STM32*_HAL_Driver))
ifneq ($(CUBE),)
CUBE     := $(abspath $(BUILD)/cube)
ifneq ($(shell RATASIM=$(RATASIM) python3 cube/cube.py $(STARTER_FW_DIR) $(CUBE) && echo ready),ready)
$(error its STM32Cube project is not ready to build: see above)
endif
include $(CUBE)/project.mk
CORE     := $(OBJ)/cube.o $(OBJ)/cube_nothing.o $(OBJ)/cube_vectors.o
endif
INO      := $(strip $(foreach d,$(FOLDERS),$(wildcard $(d)/*.ino)))
ARDUINO  := $(if $(CUBE),,$(strip $(INO) $(foreach d,$(FOLDERS),$(wildcard $(d)/wiring.h))))
ifneq ($(ARDUINO),)
SRC      += $(foreach d,$(wildcard $(STARTER_FW_DIR)/lib/*),$(wildcard $(d)/*.cpp $(d)/src/*.cpp $(d)/*.c $(d)/src/*.c))
WIRING   := $(firstword $(foreach d,$(FOLDERS),$(wildcard $(d)/wiring.h)))
INT16    := $(if $(shell grep -sE '^ *board\>' $(WIRING) /dev/null),,-include arduino/int16.h)
CORE     := $(OBJ)/wired.o $(if $(INO),$(OBJ)/ino.o)
# the tab with the folder's name first, as the IDE does
FIRST    := %/$(notdir $(STARTER_FW_DIR)).ino
INO      := $(sort $(filter $(FIRST),$(INO))) $(sort $(filter-out $(FIRST),$(INO)))
endif
CPPFLAGS := -I. $(addprefix -I,$(FOLDERS) $(wildcard $(STARTER_FW_DIR)/include $(STARTER_FW_DIR)/inc)) \
            $(if $(ARDUINO),-Iarduino -I$(RATASIM)/arduino -DARDUINO=10819 -DF_CPU=16000000L -fno-strict-aliasing \
            $(addprefix -I,$(wildcard $(STARTER_FW_DIR)/lib/* $(STARTER_FW_DIR)/lib/*/src))) \
            $(CUBE_INCLUDE) $(CUBE_DEFINES) -U_FORTIFY_SOURCE -D_FORTIFY_SOURCE=0 -D__NO_INLINE__
CFLAGS   := -std=gnu11 -O2 -g -fPIC -fno-builtin-printf -Wall -Wno-unused-function
CXXFLAGS := -std=gnu++17 -O2 -g -fPIC -fno-builtin-printf -Wall -Wno-unused-function
ifneq ($(CUBE),)     # what an ARM's compiler takes: pointers of 32 bits, its longs
CUBE_FLAGS := -w -fcommon -fno-strict-aliasing
CFLAGS   += $(CUBE_FLAGS) -Wno-error=incompatible-pointer-types -Wno-error=int-conversion \
            -Wno-error=implicit-function-declaration
CXXFLAGS += $(CUBE_FLAGS) -fpermissive
OWN      := -Dmain=cube_main -include cube/include/pass.h
endif
SERIAL   := printf vprintf puts putchar putc getchar
LDLIBS   := -lm

.PHONY: all clean FORCE
all: $(LIB)

-include $(STARTER_FW_DIR)/ratasim.mk

object = $(OBJ)/$(subst /,_,$(patsubst $(STARTER_FW_DIR)/%,%,$(1))).o
OBJS := $(foreach s,$(SRC),$(call object,$(s)))
LINK := $(if $(ARDUINO)$(CUBE)$(filter-out %.c,$(SRC)),$(CXX),$(CC))

# Built again when its files or its flags are others, not only when what is in them is.
export WHAT := $(SRC) $(INO) $(CPPFLAGS) $(CFLAGS) $(CXXFLAGS) $(INT16) $(OWN) $(LDLIBS)
$(OBJ)/.what: FORCE
	@test -n "$(SRC)$(INO)" || { echo "no .c, .cpp or .ino files in $(STARTER_FW_DIR)"; exit 1; }
	@test -z "$(ARDUINO)" -o -n "$(WIRING)" || { \
	  echo "a sketch needs a wiring.h beside it: what is on each pin. Copy $(abspath sketch)/wiring.h, put your pins in it"; \
	  exit 1; }
	@mkdir -p $(OBJ)
	@printenv WHAT | cmp -s - $@ || printenv WHAT > $@

define rule
$(call object,$(1)): $(1) $(OBJ)/.what Makefile
	$(if $(filter %.c,$(1)),$$(CC) $$(CFLAGS),$$(CXX) $$(CXXFLAGS) $$(INT16)) $$(OWN) $$(CPPFLAGS) -MMD -MP -c -o $$@ $$<
endef
$(foreach s,$(SRC),$(eval $(call rule,$(s))))

$(OBJ)/hal_sim.o: hal_sim.c hal.h $(wildcard $(RATASIM)/chip/*.h) $(OBJ)/.what Makefile
	$(CC) -std=gnu11 -O2 -g -fPIC -Wall -Wno-unused-function -I. -I$(RATASIM)/chip -c -o $@ $<

$(OBJ)/ino.cpp: $(INO) $(RATASIM)/arduino/ino.py $(OBJ)/.what
	python3 $(RATASIM)/arduino/ino.py $(INO) $@
$(OBJ)/ino.o: $(OBJ)/ino.cpp Makefile
	$(CXX) $(CXXFLAGS) $(INT16) $(CPPFLAGS) -MMD -MP -c -o $@ $<
$(OBJ)/wired.o: arduino/wired.cpp hal.h $(OBJ)/.what Makefile
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) -MMD -MP -c -o $@ $<

$(OBJ)/cube.o: cube/cube.cpp hal.h $(OBJ)/.what Makefile
	$(CXX) $(CXXFLAGS) -DWIRING_H='"$(WIRING)"' $(CPPFLAGS) -MMD -MP -c -o $@ $<
$(OBJ)/cube_nothing.o: cube/nothing.c $(OBJ)/.what Makefile
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJ)/cube_vectors.o: $(CUBE)/vectors.c $(OBJ)/.what Makefile
	$(CC) $(CFLAGS) -c -o $@ $<

$(LIB): $(OBJS) $(CORE) $(OBJ)/hal_sim.o
	$(LINK) -shared -Wl,-Bsymbolic -Wl,--no-undefined $(SERIAL:%=-Wl,--wrap=%) -o $@ $^ $(LDLIBS)

-include $(OBJS:.o=.d) $(CORE:.o=.d)

clean:
	rm -f $(LIB)
