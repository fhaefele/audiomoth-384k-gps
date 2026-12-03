UPSTREAM := vendor/AudioMoth-Project
ARM_PREFIX ?= arm-none-eabi-
ARM_CC := $(ARM_PREFIX)gcc
HOST_CC ?= cc
TARGET ?= EFM32WG390F256

UPSTREAM_DIRS := device emlib emusb drivers fatfs
INCLUDES := -Ifirmware -I$(UPSTREAM)/inc -I$(UPSTREAM)/cmsis $(addprefix -I,$(addsuffix /inc,$(addprefix $(UPSTREAM)/,$(UPSTREAM_DIRS))))
SOURCES := $(wildcard firmware/*.c) $(UPSTREAM)/src/audiomoth.c $(foreach directory,$(UPSTREAM_DIRS),$(wildcard $(UPSTREAM)/$(directory)/src/*.c)) $(UPSTREAM)/device/src/startup_efm32wg.s
OBJECTS := $(addprefix build/,$(addsuffix .o,$(SOURCES)))
ARCH := -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16
FLAGS := $(ARCH) -D$(TARGET)=1 -DARM_MATH_CM4=1 -O3 -g -ffunction-sections -fdata-sections -Wall
BINARY := build/audiomoth-384k-gps.bin

.PHONY: all test test-c test-python
all: $(BINARY)

build/%.c.o: %.c Makefile
	@mkdir -p $(dir $@)
	$(ARM_CC) $(FLAGS) -std=c99 -MMD -MP $(INCLUDES) -c $< -o $@

build/%.s.o: %.s Makefile
	@mkdir -p $(dir $@)
	$(ARM_CC) $(ARCH) -x assembler-with-cpp -c $< -o $@

build/audiomoth-384k-gps.elf: $(OBJECTS) $(UPSTREAM)/build/audiomoth.ld
	$(ARM_CC) $(ARCH) -T $(UPSTREAM)/build/audiomoth.ld --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections,-Map,$(@:.elf=.map) $(OBJECTS) -lm -o $@
	$(ARM_PREFIX)size $@

$(BINARY): build/audiomoth-384k-gps.elf
	$(ARM_PREFIX)objcopy -O binary $< $@

build/test-timing: firmware/timing.c firmware/timing.h tests/test_timing.c
	@mkdir -p $(dir $@)
	$(HOST_CC) -std=c99 -O2 -Wall -Wextra -Werror -pedantic -Ifirmware firmware/timing.c tests/test_timing.c -o $@

test-c: build/test-timing
	./build/test-timing

test-python: build/test-timing
	uv run --locked python -m unittest discover -s tests -v

test: test-c test-python

-include $(OBJECTS:.o=.d)
