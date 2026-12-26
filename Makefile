# Host build: firmware core unit tests + simulation.
# The STM32 target build (HAL + FreeRTOS) is described in
# docs/porting.md; the portable core has no target dependency.

CC      ?= gcc
CFLAGS  := -std=c99 -Wall -Wextra -Werror -O2 -Ifirmware/include
LDLIBS  := -lm
BUILD   := build

CORE_SRC := $(wildcard firmware/src/*.c)
CORE_OBJ := $(patsubst firmware/src/%.c,$(BUILD)/%.o,$(CORE_SRC))

.PHONY: all test sim app-check clean

all: test sim

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/%.o: firmware/src/%.c | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/test_firmware: tests/test_firmware.c $(CORE_OBJ) | $(BUILD)
	$(CC) $(CFLAGS) $^ -o $@ $(LDLIBS)

# Syntax-check the STM32 application layer against its host stubs.
app-check: | $(BUILD)
	$(CC) $(CFLAGS) -c firmware/app/main_stm32f103.c \
		-o $(BUILD)/main_stm32f103.o
	@echo "application layer syntax OK"

test: $(BUILD)/test_firmware app-check
	./$(BUILD)/test_firmware
	python3 tests/test_simulation.py

sim:
	python3 sim/pmsm_sim.py

clean:
	rm -rf $(BUILD)
