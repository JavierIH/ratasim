# Miniskybot's program (the sketch in MINISKYBOT_FW_DIR: by default miniskybot/miniskybot.ino) as a shared library for the simulator: built for
# its Skymega board (an ATmega328P at 16 MHz) on the simulated Arduino core of arduino/ and mchip.cpp.
# -Bsymbolic: its globals are its own (the robots' libraries share names).
RATASIM           ?= $(abspath ../..)
MINISKYBOT_FW_DIR ?= $(abspath miniskybot)
SKETCH   := $(firstword $(wildcard $(MINISKYBOT_FW_DIR)/*.ino))
BUILD    := ../build
LIB      := $(BUILD)/libminiskybotfw.so
DEFS     := -D__AVR_ATmega328P__ -DARDUINO=10819 -DARDUINO_ARCH_AVR -DF_CPU=16000000L
CXXFLAGS := -std=gnu++17 -O2 -g -fPIC -Wall -Wno-unused-parameter -U_FORTIFY_SOURCE $(DEFS) -Iarduino -I$(RATASIM)/chip -I$(MINISKYBOT_FW_DIR)

.PHONY: all clean
all: $(LIB)

$(LIB): $(SKETCH) mchip.cpp $(wildcard $(RATASIM)/chip/*.h) $(wildcard arduino/*.h) Makefile
	@test -n "$(SKETCH)" || { echo "no .ino in $(MINISKYBOT_FW_DIR)"; exit 1; }
	@mkdir -p $(BUILD)
	@$(CXX) $(CXXFLAGS) -shared -Wl,-Bsymbolic -o $@.tmp -x c++ $(SKETCH) -x none mchip.cpp -lm
	@mv $@.tmp $@

clean:
	rm -f $(LIB)
