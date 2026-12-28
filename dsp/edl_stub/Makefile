# Build real Hexagon QDSP6v67 volatile SDR binaries using host Clang + rust-lld + llvm-objcopy.
#
# Outputs:
#   ../../packaging/out/bg95_dsp_edl.bin  -- Flat binary @ 0x08620000 (OCIMEM, <= 32 KiB)
#   ../../packaging/out/bg95_dsp_edl.elf  -- QEMU mdm9205 verification ELF @ 0x80000000

CLANG   ?= clang
OBJCOPY ?= llvm-objcopy
RUSTC   ?= rustc
SYSROOT := $(shell $(RUSTC) --print sysroot)
LLD     ?= $(SYSROOT)/lib/rustlib/x86_64-unknown-linux-gnu/bin/rust-lld

OUT_DIR := ../../packaging/out
BUILD   := build

CFLAGS  := --target=hexagon-unknown-none-elf -mv67 -O2 -G0 -ffreestanding -nostdlib \
           -fno-builtin -fno-stack-protector -Wall -Wextra -Werror
ASFLAGS := --target=hexagon-unknown-none-elf -mv67 -c

.PHONY: all clean

all: $(OUT_DIR)/bg95_dsp_edl.bin $(OUT_DIR)/bg95_dsp_edl.elf

$(BUILD) $(OUT_DIR):
	mkdir -p $@

# ---- 1. Real hardware volatile OCIMEM binary (base 0x08620000) ----
$(BUILD)/dsp_edl_ocimem.o: dsp_edl.S | $(BUILD)
	$(CLANG) $(ASFLAGS) $< -o $@

$(BUILD)/dsp_edl_engine_ocimem.o: dsp_edl_engine.c | $(BUILD)
	$(CLANG) $(CFLAGS) -c $< -o $@

$(BUILD)/bg95_dsp_edl_ocimem.elf: $(BUILD)/dsp_edl_ocimem.o $(BUILD)/dsp_edl_engine_ocimem.o link_ocimem.ld
	$(LLD) -flavor gnu -T link_ocimem.ld -nostdlib --gc-sections -o $@ \
		$(BUILD)/dsp_edl_ocimem.o $(BUILD)/dsp_edl_engine_ocimem.o

$(OUT_DIR)/bg95_dsp_edl.bin: $(BUILD)/bg95_dsp_edl_ocimem.elf | $(OUT_DIR)
	$(OBJCOPY) -O binary $< $@
	@ls -la $@

# ---- 2. QEMU mdm9205 verification ELF (base 0x80000000, DDR SMEM) ----
$(BUILD)/dsp_edl_qemu.o: dsp_edl.S | $(BUILD)
	$(CLANG) $(ASFLAGS) -DQEMU_DDR_SMEM $< -o $@

$(BUILD)/dsp_edl_engine_qemu.o: dsp_edl_engine.c | $(BUILD)
	$(CLANG) $(CFLAGS) -DQEMU_DDR_SMEM -c $< -o $@

$(OUT_DIR)/bg95_dsp_edl.elf: $(BUILD)/dsp_edl_qemu.o $(BUILD)/dsp_edl_engine_qemu.o link_qemu.ld | $(OUT_DIR)
	$(LLD) -flavor gnu -T link_qemu.ld -nostdlib --gc-sections -o $@ \
		$(BUILD)/dsp_edl_qemu.o $(BUILD)/dsp_edl_engine_qemu.o
	@ls -la $@

clean:
	rm -rf $(BUILD)
