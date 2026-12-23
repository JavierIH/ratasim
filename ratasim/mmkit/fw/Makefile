# The PORTed micromouse firmware (Peter Harrison, MIT; the submodule external/ported-micromouse, or PORTED_DIR) as a
# shared library for the simulator, on the simulated ATmega32U4 of mchip.cpp under the Arduino core of ratasim/arduino/ (its board: arduino/). Its
# src/ copied to the build first, its goal set there (maze.h's GOAL, 0x22 in its repository: its makers' test maze's;
# GOAL here, by default 0x77, the classic maze's centre), nothing else changed. include/msim.h forced into each of
# its files: each pass of its loops takes time. -Bsymbolic: its globals are its own.
RATASIM    ?= $(abspath ../..)
PORTED_DIR ?= $(abspath $(RATASIM)/../external/ported-micromouse)
GOAL  ?= 0x77
BUILD := ../build
GEN   := $(BUILD)/src-$(GOAL)
OBJ   := $(BUILD)/obj-$(GOAL)
LIB   := $(BUILD)/libmmkitfw-$(GOAL).so
SRCS  := $(notdir $(wildcard $(PORTED_DIR)/src/*.cpp))
OBJS  := $(addprefix $(OBJ)/,$(SRCS:.cpp=.o)) $(OBJ)/mchip.o
HEADERS := $(wildcard include/*.h arduino/*.h arduino/*/*.h $(RATASIM)/arduino/*.h $(RATASIM)/arduino/*/*.h) Makefile
CXXFLAGS := -std=gnu++17 -O2 -g -fPIC -w -fpermissive -DARDUINO=10819 -DARDUINO_AVR_LEONARDO -DARDUINO_ARCH_AVR -D__AVR_ATmega32U4__ \
            -Iinclude -Iarduino -I$(RATASIM)/arduino -I$(RATASIM)/chip -I$(GEN)

.PHONY: all clean
all: $(LIB)

$(GEN)/.copied: $(wildcard $(PORTED_DIR)/src/*) Makefile
	@mkdir -p $(GEN)
	@cp $(PORTED_DIR)/src/*.cpp $(PORTED_DIR)/src/*.h $(GEN)/
	@sed -i 's/^#define GOAL 0x[0-9a-fA-F]*/#define GOAL $(GOAL)/' $(GEN)/maze.h
	@grep -q '^#define GOAL $(GOAL)$$' $(GEN)/maze.h
	@touch $@

$(OBJ)/%.o: $(GEN)/.copied $(HEADERS)
	@mkdir -p $(OBJ)
	@$(CXX) $(CXXFLAGS) -include msim.h $(if $(filter mouse,$*),-DMSIM_NO_WHILE) -c -o $@ $(GEN)/$*.cpp

$(OBJ)/mchip.o: mchip.cpp $(wildcard $(RATASIM)/chip/*.h) $(HEADERS)
	@mkdir -p $(OBJ)
	@$(CXX) $(CXXFLAGS) -c -o $@ $<

$(LIB): $(OBJS)
	@$(CXX) -shared -Wl,-Bsymbolic -Wl,--no-undefined -o $@ $(OBJS) -lm

clean:
	rm -rf $(BUILD)/src-* $(BUILD)/obj-* $(BUILD)/libmmkitfw-*.so
