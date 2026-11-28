# Polyend Community Edition Synth Plugin SDK (.psyn) Makefile
# Builds standalone relocatable SD-card synth plugins (/Synths/*.psyn)

SDK_DIR       := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
REPO_ROOT     := $(abspath $(SDK_DIR)/..)

ifneq ($(wildcard $(REPO_ROOT)/agt/10.3/bin/arm-none-eabi-g++),)
  TOOLCHAIN   ?= $(REPO_ROOT)/agt/10.3/bin/arm-none-eabi-
else ifneq ($(wildcard $(REPO_ROOT)/../tracker-ce/agt/10.3/bin/arm-none-eabi-g++),)
  TOOLCHAIN   ?= $(REPO_ROOT)/../tracker-ce/agt/10.3/bin/arm-none-eabi-
else
  TOOLCHAIN   ?= arm-none-eabi-
endif

CXX           := $(TOOLCHAIN)g++
PYTHON        ?= python3
BUILD_DIR     ?= $(SDK_DIR)/build

CXXFLAGS      := -std=c++20 -includecstdint -felide-constructors -Wno-psabi \
                 -fno-exceptions -fno-rtti -fno-use-cxa-atexit -fno-threadsafe-statics \
                 -fcheck-new -Wall -Wextra -fno-builtin -fno-common \
                 -ffunction-sections -fdata-sections -ffreestanding \
                 -fsingle-precision-constant -ffast-math -O3 -DNDEBUG \
                 -mcpu=cortex-m7 -mthumb -mfloat-abi=hard -mfpu=fpv5-sp-d16 \
                 -mfp16-format=ieee -mword-relocations \
                 -DPRODUCT=WAVE -DPRODUCT_WAVE \
                 -I$(SDK_DIR)/include \
                 -I$(REPO_ROOT)/synth/include \
                 -I$(REPO_ROOT)/synth/config \
                 -I$(REPO_ROOT)/util/include \
                 -I$(REPO_ROOT)/util/3rdparty \
                 -I$(REPO_ROOT)/thirdparty/boost/include \
                 -I$(REPO_ROOT)/thirdparty/enum_util/include

LDFLAGS       := -nostartfiles --specs=nano.specs \
                 -T$(SDK_DIR)/tools/psyn.ld \
                 -Wl,--gc-sections -Wl,--emit-relocs \
                 -Wl,--wrap=malloc -Wl,--wrap=free -Wl,--wrap=calloc \
                 -Wl,--wrap=_malloc_r -Wl,--wrap=_free_r -Wl,--wrap=_calloc_r

all: $(BUILD_DIR)/CHIP.psyn $(BUILD_DIR)/SIDECHAIN.psyn $(BUILD_DIR)/GLUE.psyn $(BUILD_DIR)/COLORS.psyn $(BUILD_DIR)/LICENSE-AIRWINDOWS.txt

$(BUILD_DIR)/LICENSE-AIRWINDOWS.txt: $(SDK_DIR)/LICENSE-AIRWINDOWS.txt
	@mkdir -p $(BUILD_DIR)
	cp $< $@

$(BUILD_DIR)/CHIP.elf: $(SDK_DIR)/engines/chip.cpp $(SDK_DIR)/include/psyn/psyn_plugin.h $(SDK_DIR)/include/psyn/psyn_cpp_bridge.h $(SDK_DIR)/tools/psyn.ld
	@mkdir -p $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) $< $(LDFLAGS) -o $@

HAS_SAMPLE_SLOTS ?= 0
SUPPORTS_IDLE_SLEEP ?= 1
HAS_VOICE_TICK_IDLE ?= 1
HAS_RANDOMIZE_PATCH ?= 1

$(BUILD_DIR)/CHIP.psyn: $(BUILD_DIR)/CHIP.elf $(SDK_DIR)/tools/psyn_builder.py
	$(PYTHON) $(SDK_DIR)/tools/psyn_builder.py \
		--elf $< \
		--out $@ \
		--code-name "CHIP" \
		--display-name "Chiptune" \
		--patch-folder "CHIP" \
		--type-id-wave 12 \
		--type-id-play-tracker 8 \
		--default-voices 4 \
		--max-voices 8 \
		--output-channels 1 \
		--renders-aux 0 \
		--has-sample-slots $(HAS_SAMPLE_SLOTS) \
		--supports-idle-sleep $(SUPPORTS_IDLE_SLEEP) \
		--has-voice-tick-idle $(HAS_VOICE_TICK_IDLE) \
		--has-randomize-patch $(HAS_RANDOMIZE_PATCH)

# Bus insert effect engines (engines/<file>.cpp on top of engines/bus_common.h).
# $(call BUS_ENGINE,CODE,file,Display name)
BUS_DEPS := $(SDK_DIR)/engines/bus_common.h $(SDK_DIR)/include/psyn/psyn_plugin.h $(SDK_DIR)/include/psyn/psyn_cpp_bridge.h $(SDK_DIR)/tools/psyn.ld

define BUS_ENGINE
$$(BUILD_DIR)/$(1).elf: $$(SDK_DIR)/engines/$(2).cpp $$(BUS_DEPS)
	@mkdir -p $$(BUILD_DIR)
	$$(CXX) $$(CXXFLAGS) $$< $$(LDFLAGS) -o $$@

$$(BUILD_DIR)/$(1).psyn: $$(BUILD_DIR)/$(1).elf $$(SDK_DIR)/tools/psyn_builder.py
	$$(PYTHON) $$(SDK_DIR)/tools/psyn_builder.py \
		--elf $$< \
		--out $$@ \
		--code-name "$(1)" \
		--display-name "$(3)" \
		--patch-folder "$(1)" \
		--type-id-wave 0 \
		--type-id-play-tracker 0 \
		--default-voices 1 \
		--max-voices 1 \
		--output-channels 2 \
		--renders-aux 0 \
		--has-sample-slots 0 \
		--audio-input 1
endef

$(eval $(call BUS_ENGINE,SIDECHAIN,sidechain,Bus Sidechain))
$(eval $(call BUS_ENGINE,GLUE,glue,Bus Glue))
$(eval $(call BUS_ENGINE,COLORS,colors,Bus Colors))

$(BUILD_DIR)/GLUE.psyn $(BUILD_DIR)/COLORS.psyn: | $(BUILD_DIR)/LICENSE-AIRWINDOWS.txt

clean:
	rm -rf $(BUILD_DIR)

.PHONY: all clean
