# Out-of-tree build of the C10 PlasmaC controller stack.
#
# Requires the LinuxCNC development package (halcompile, headers, and
# Makefile.modinc).  The modules are installed into LinuxCNC's RTLIBDIR so
# rtapi_app can load them.

HALCOMPILE ?= halcompile
MODINC ?= $(shell $(HALCOMPILE) --print-modinc)
RTLIBDIR ?= $(shell sed -n 's/^RTLIBDIR[[:space:]]*:=[[:space:]]*//p' "$(MODINC)" | tail -1)

COMPONENTS := plasma_arc plasma_program plasma_probe plasma_torch \
              plasma_pierce plasma_thc plasma_cut plasma_recovery \
              plasma_scribe plasma_controller

BUILD := build
MODULES := $(addprefix $(BUILD)/,$(addsuffix .so,$(COMPONENTS)))

.PHONY: all modules install links test clean

all: modules

modules: $(MODULES)
	@test -n "$(RTLIBDIR)" || { echo "RTLIBDIR not found in $(MODINC)" >&2; exit 1; }

$(BUILD)/%.so: src/%.comp
	@mkdir -p $(BUILD)
	cd $(BUILD) && $(HALCOMPILE) --compile ../src/$*.comp

links:
	python3 tools/gen_c10_links.py --thread servo-thread hal/plasmac_c10_links.hal

install: modules
	install -d "$(DESTDIR)$(RTLIBDIR)"
	install -m 755 $(MODULES) "$(DESTDIR)$(RTLIBDIR)/"

test: modules
	sh tests/smoke/run.sh

clean:
	rm -rf $(BUILD)
