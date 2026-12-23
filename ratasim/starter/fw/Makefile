# A firmware written against ratasim's minimal HAL (hal.h) as a shared library for the simulator: its .c and .cpp
# files (STARTER_FW_DIR, and its src/ if it has one: by default example/, a left wall follower; solver/ solves the
# maze) and hal_sim.c, the HAL on ratasim/chip/core.h. Its headers: in the same folders, its include/ and its inc/.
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
CPPFLAGS := -I. $(addprefix -I,$(FOLDERS) $(wildcard $(STARTER_FW_DIR)/include $(STARTER_FW_DIR)/inc)) \
            -U_FORTIFY_SOURCE -D_FORTIFY_SOURCE=0 -D__NO_INLINE__
CFLAGS   := -std=gnu11 -O2 -g -fPIC -fno-builtin-printf -Wall -Wno-unused-function
CXXFLAGS := -std=gnu++17 -O2 -g -fPIC -fno-builtin-printf -Wall -Wno-unused-function
SERIAL   := printf vprintf puts putchar putc getchar
LDLIBS   := -lm

.PHONY: all clean FORCE
all: $(LIB)

-include $(STARTER_FW_DIR)/ratasim.mk

object = $(OBJ)/$(subst /,_,$(patsubst $(STARTER_FW_DIR)/%,%,$(1))).o
OBJS := $(foreach s,$(SRC),$(call object,$(s)))
LINK := $(if $(filter-out %.c,$(SRC)),$(CXX),$(CC))

# Built again when its files or its flags are others, not only when what is in them is.
export WHAT := $(SRC) $(CPPFLAGS) $(CFLAGS) $(CXXFLAGS) $(LDLIBS)
$(OBJ)/.what: FORCE
	@test -n "$(SRC)" || { echo "no .c or .cpp files in $(STARTER_FW_DIR)"; exit 1; }
	@mkdir -p $(OBJ)
	@printenv WHAT | cmp -s - $@ || printenv WHAT > $@

define rule
$(call object,$(1)): $(1) $(OBJ)/.what Makefile
	$(if $(filter %.c,$(1)),$$(CC) $$(CFLAGS),$$(CXX) $$(CXXFLAGS)) $$(CPPFLAGS) -MMD -MP -c -o $$@ $$<
endef
$(foreach s,$(SRC),$(eval $(call rule,$(s))))

$(OBJ)/hal_sim.o: hal_sim.c hal.h $(wildcard $(RATASIM)/chip/*.h) $(OBJ)/.what Makefile
	$(CC) -std=gnu11 -O2 -g -fPIC -Wall -Wno-unused-function -I. -I$(RATASIM)/chip -c -o $@ $<

$(LIB): $(OBJS) $(OBJ)/hal_sim.o
	$(LINK) -shared -Wl,-Bsymbolic -Wl,--no-undefined $(SERIAL:%=-Wl,--wrap=%) -o $@ $^ $(LDLIBS)

-include $(OBJS:.o=.d)

clean:
	rm -f $(LIB)
