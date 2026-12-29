# BG95SDR -- Build, Install, Uninstall & Arch Linux Package Makefile
#
# Usage:
#   make build                              # Build firmware ELF + SoapySDR plugin
#   sudo make install                       # Install plugin, firmware, CLI & udev rules
#   sudo make uninstall                     # Cleanly remove every installed file
#   make DESTDIR=/tmp/stage PREFIX=/usr install
#   make pkg                                # Build Arch Linux package (.pkg.tar.zst)
#   make test                               # Run Rust unit + SoapySDR mock/autoloader tests

PREFIX        ?= /usr
DESTDIR       ?=
SOAPY_ABI     ?= $(shell SoapySDRUtil --info 2>/dev/null | awk '/ABI Version:/ {sub(/^v/, "", $$3); print $$3; exit}')
SOAPY_MODDIR  ?= $(PREFIX)/lib/SoapySDR/modules$(if $(SOAPY_ABI),$(SOAPY_ABI),0.9)
DATADIR       ?= $(PREFIX)/share/bg95sdr
BINDIR        ?= $(PREFIX)/bin
UDEV_RULES_DIR ?= $(if $(filter /usr,$(PREFIX)),/usr/lib/udev/rules.d,/etc/udev/rules.d)

PLUGIN_SO     := soapy_bg95_usb/build/libbg95UsbSdrSupport.so
EDL_LOADER    := soapy_bg95_usb/build/bg95_edl_load
A7_EDL_ELF    := packaging/out/bg95_a7_edl.elf
DSP_EDL_BIN   := packaging/out/bg95_dsp_edl.bin
SOAK_SCRIPT   := tools/bg95sdr_soak_and_rf_test.py
UDEV_RULES    := 99-bg95sdr.rules

.PHONY: all build install uninstall pkg test clean

all: build

build:
	./packaging/build_edl.sh

install:
	@test -f "$(PLUGIN_SO)" || { echo "Missing $(PLUGIN_SO); run 'make build' first." >&2; exit 1; }
	@test -f "$(A7_EDL_ELF)" || { echo "Missing $(A7_EDL_ELF); run 'make build' first." >&2; exit 1; }
	install -Dm755 "$(PLUGIN_SO)"   "$(DESTDIR)$(SOAPY_MODDIR)/libbg95UsbSdrSupport.so"
	install -Dm644 "$(A7_EDL_ELF)"  "$(DESTDIR)$(DATADIR)/bg95_a7_edl.elf"
	@if [ -f "$(DSP_EDL_BIN)" ]; then \
		install -Dm644 "$(DSP_EDL_BIN)" "$(DESTDIR)$(DATADIR)/bg95_dsp_edl.bin"; \
	fi
	install -Dm755 "$(EDL_LOADER)"  "$(DESTDIR)$(BINDIR)/bg95_edl_load"
	install -Dm755 "$(SOAK_SCRIPT)" "$(DESTDIR)$(BINDIR)/bg95sdr-soak-test"
	install -Dm644 "$(UDEV_RULES)"  "$(DESTDIR)$(UDEV_RULES_DIR)/99-bg95sdr.rules"
	@if [ -z "$(DESTDIR)" ] && command -v udevadm >/dev/null 2>&1; then \
		udevadm control --reload-rules && udevadm trigger || true; \
	fi
	@echo ""
	@echo "BG95SDR installed:"
	@echo "  plugin   : $(DESTDIR)$(SOAPY_MODDIR)/libbg95UsbSdrSupport.so"
	@echo "  firmware : $(DESTDIR)$(DATADIR)/bg95_a7_edl.elf"
	@echo "  cli      : $(DESTDIR)$(BINDIR)/bg95_edl_load"
	@echo "  soak     : $(DESTDIR)$(BINDIR)/bg95sdr-soak-test"
	@echo "  udev     : $(DESTDIR)$(UDEV_RULES_DIR)/99-bg95sdr.rules"

uninstall:
	rm -f "$(DESTDIR)$(SOAPY_MODDIR)/libbg95UsbSdrSupport.so"
	rm -f "$(DESTDIR)$(DATADIR)/bg95_a7_edl.elf"
	rm -f "$(DESTDIR)$(DATADIR)/bg95_dsp_edl.bin"
	-rmdir "$(DESTDIR)$(DATADIR)" 2>/dev/null || true
	rm -f "$(DESTDIR)$(BINDIR)/bg95_edl_load"
	rm -f "$(DESTDIR)$(BINDIR)/bg95sdr-soak-test"
	rm -f "$(DESTDIR)$(UDEV_RULES_DIR)/99-bg95sdr.rules"
	@if [ -z "$(DESTDIR)" ] && command -v udevadm >/dev/null 2>&1; then \
		udevadm control --reload-rules && udevadm trigger || true; \
	fi
	@echo "BG95SDR uninstalled from $(DESTDIR)$(PREFIX)."

pkg: build
	cd packaging/arch && makepkg -f

test:
	cargo test --offline -p bg95-embassy-time -p bg95-embassy-usb -p bg95-sdr-proto -p bg95-hal -p bg95-rf
	python3 soapy_bg95_usb/tests/test_soapy_bg95_usb.py
	python3 soapy_bg95_usb/tests/test_edl_autoloader.py

clean:
	rm -rf soapy_bg95_usb/build packaging/arch/pkg packaging/arch/src packaging/arch/*.pkg.tar.*
