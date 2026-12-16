#
# Copyright (C) 2026 Kamil Lulko <kamil.lulko@gmail.com>
#
# This file is part of DoubleTracker.
#
# DoubleTracker is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# DoubleTracker is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with DoubleTracker. If not, see <https://www.gnu.org/licenses/>.
#

PREFIX ?= $(HOME)/.lv2
BUNDLE = doubletracker.lv2
DSP    = dsp/doubletracker.dsp
# Local Faust libraries the DSP imports (found next to the .dsp file)
DSP_LIBS = dsp/sincdelay.lib

# Faust flags: -ftz 1 inserts fabs-based denormal flushing (works on all architectures)
# -ftz 2 (mask-based) is faster but has a Faust codegen bug with negated temps
FAUST_FLAGS = -ftz 1

# faust2lv2 only searches a few fixed paths for its architecture files, which
# misses e.g. Homebrew installs; ask faust where they are unless already set.
ifndef FAUSTLIB
FAUSTLIB := $(shell faust --archdir)
endif
export FAUSTLIB

# Build stamp: a file faust2lv2 always generates, so make can compare timestamps
# (a directory's mtime is unreliable). Rebuilds only when the DSP or this
# Makefile (e.g. FAUST_FLAGS) changes.
STAMP = $(BUNDLE)/manifest.ttl

.PHONY: all clean install uninstall test

all: $(STAMP)

# Newer faust2lv2 writes the bundle next to the .dsp file; move it to the
# top level, where install expects it.
# faust2lv2 has no preset support, so add the factory presets to the bundle.
$(STAMP): $(DSP) $(DSP_LIBS) lv2/presets.ttl lv2/manifest-presets.ttl Makefile
	rm -rf $(BUNDLE) $(dir $(DSP))$(BUNDLE)
	faust2lv2 $(FAUST_FLAGS) $(DSP)
	if [ -d $(dir $(DSP))$(BUNDLE) ]; then mv $(dir $(DSP))$(BUNDLE) .; fi
	cp lv2/presets.ttl $(BUNDLE)/
	cat lv2/manifest-presets.ttl >> $@

# Unit tests: compile the DSP to a plain C++ class and run the test program
# against it (see tests/test_doubletracker.cpp). TEST_FLAGS=-v prints every
# measurement.
TEST_BUILD = tests/build
TEST_FLAGS ?=

$(TEST_BUILD)/doubletracker_dsp.h: $(DSP) $(DSP_LIBS) Makefile
	mkdir -p $(TEST_BUILD)
	faust $(FAUST_FLAGS) -cn DoubleTrackerDSP $(DSP) -o $@

# The resampler (dsp/sincdelay.lib) alone, for direct tests of its accuracy
$(TEST_BUILD)/sincdelay_dsp.h: tests/sincdelay_test.dsp dsp/sincdelay.lib Makefile
	mkdir -p $(TEST_BUILD)
	faust $(FAUST_FLAGS) -I $(dir $(DSP)) -cn SincDelayDSP $< -o $@

$(TEST_BUILD)/run_tests: tests/test_doubletracker.cpp $(TEST_BUILD)/doubletracker_dsp.h $(TEST_BUILD)/sincdelay_dsp.h
	$(CXX) -std=c++17 -O2 -Wall -I$(TEST_BUILD) $< -o $@

test: $(TEST_BUILD)/run_tests
	$(TEST_BUILD)/run_tests $(TEST_FLAGS) lv2/presets.ttl

clean:
	rm -rf $(BUNDLE) $(dir $(DSP))$(BUNDLE) $(TEST_BUILD)

install: $(STAMP)
	mkdir -p $(PREFIX)
	cp -r $(BUNDLE) $(PREFIX)/

uninstall:
	rm -rf $(PREFIX)/$(BUNDLE)
