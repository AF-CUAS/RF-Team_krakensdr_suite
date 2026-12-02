# Decoder plugins: every directory with a decoder.cpp becomes
# <dir>/build/decoder (its .cpp files + sdk/plugin_host.cpp + the shared
# digital-radio library lib/, which the linker only pulls in where used). Run from
# kraken_doa_v2 (`make` builds the plugins too) or directly:
#
#   make -C plugins                 # all plugins
#   make -C plugins PLUGIN=pagers   # one plugin
#   make -C plugins clean
#
# Never more than -j3 on a Raspberry Pi (see kraken_doa_v2/CLAUDE.md).

CXX ?= g++
CC ?= gcc
# -O3: GCC's -O2 vectorizes only loops that need no epilogue (most DSP loops
# do). -fno-math-errno: sqrt & co. without an errno path (loops with them
# vectorize); -fcx-fortran-rules: kp::cf (std::complex<float>) * and /
# without C99's inf / NaN recovery - a __mulsc3 / __divsc3 call that keeps
# every mixer / dechirp / filter loop on complex samples from vectorizing
# (division keeps its range scaling). NOT -ffast-math: its finite-math part
# folds std::isfinite to true, and NaN marks unknown fields (kp::MapPoint)
CXXFLAGS = -std=c++20 -O3 -fno-math-errno -fcx-fortran-rules -Wall -Wextra -Wno-missing-field-initializers -pthread -Isdk -Ilib -I../external/pffft -isystem $(LIQUID_INC)
# + $(LIQUID_A): liquid-dsp built from source, static, without FFTW / libfec
# (../liquid.mk; built here too when kraken_doa's make hasn't yet)
LIBS = -lm -ldl

# FFT: pffft (kraken_doa_v2/external/pffft, through sdk/kraken_fft.hpp),
# compiled into lib/build/libkrakendig.a. It builds its scalar code unless
# told about NEON
PFFFT_DIR := ../external/pffft
PFFFT_CFLAGS = -O3 -Wno-unused-parameter

# the compiler flags everything was built with (rule further down)
FLAGS_STAMP := lib/build/.flags

ARCH := $(shell uname -m)
AARCH64_CPU = -mcpu=native
ifeq ($(ARCH),aarch64)
    # -mcpu=native: this CPU's instructions AND its tuning (-march=native alone
    # tunes for a generic ARMv8 core, not the Pi 5's Cortex-A76)
    CXXFLAGS += $(AARCH64_CPU)
    PFFFT_CFLAGS += $(AARCH64_CPU) -DPFFFT_ENABLE_NEON
else ifneq ($(filter armv7l x86_64,$(ARCH)),)
    CXXFLAGS += -march=native
    PFFFT_CFLAGS += -march=native
endif
ifeq ($(ARCH),armv7l)
    PFFFT_CFLAGS += -mfpu=neon -DPFFFT_ENABLE_NEON
endif

# libjpeg-turbo (IJG / BSD-3-Clause / zlib): the plugin host (sdk/plugin_host.cpp)
# compresses video frames to JPEG when it is present, which lets large (up to 4K)
# frames fit the 1 MB pipe and cuts a static screen to ~0 bandwidth. PLUGIN-ONLY
# and permissive, so it may link into any plugin including the own-licence GPL
# ones (ism / flarm) - the main kraken_doa app never links or includes it. Gated
# by pkg-config + -DHAVE_JPEG so a toolchain without libjpeg still builds the raw
# fallback. Found by pkg-config (apt libjpeg-dev); falls
# back to -ljpeg.
JPEG_CFLAGS :=
JPEG_LIBS :=
ifeq ($(shell pkg-config --exists libjpeg 2>/dev/null && echo 1),1)
JPEG_CFLAGS := -DHAVE_JPEG $(shell pkg-config --cflags libjpeg)
JPEG_LIBS := $(or $(shell pkg-config --libs libjpeg),-ljpeg)
else
$(info Note: libjpeg not found via pkg-config - decoder video frames will be sent UNCOMPRESSED (raw pixels, capped at 1 MB). Install libjpeg-dev / jpeg-turbo for JPEG compression.)
endif

ifdef PLUGIN
PLUGINS := $(PLUGIN)
else
PLUGINS := $(patsubst %/decoder.cpp,%,$(wildcard */decoder.cpp))
endif

TARGETS := $(addsuffix /build/decoder,$(PLUGINS))
HOST_OBJ := sdk/build/plugin_host.o
SDK_HDRS := sdk/kraken_plugin.hpp sdk/kraken_dsp.hpp sdk/kraken_fft.hpp
LIB_SRCS := $(wildcard lib/*.cpp)
PFFFT_OBJS := lib/build/pffft.o lib/build/pffft_common.o
# kraken_doa's child-process API (../include/utils/process.hpp) + file helpers:
# the TETRA codec helpers dig_vocoder.cpp starts
KPROC_SRC := ../src/utils/process_posix.cpp
KPROC_OBJS := lib/build/kproc.o lib/build/fs_compat.o
LIB_OBJS := $(patsubst lib/%.cpp,lib/build/%.o,$(LIB_SRCS)) $(PFFFT_OBJS) $(KPROC_OBJS)
LIB_HDRS := $(wildcard lib/*.hpp)
LIB_A := lib/build/libkrakendig.a

# codec check (kraken_doa's "Digital Decoders" box): what the plugins find.
# With the dab plugin folder here also its AAC library loader (DAB+ audio; a
# self-contained file); without the folder the tool builds without it
CODECS := lib/build/codecs
CODECS_AAC := $(wildcard dab/audio_aaclib.cpp)

.PHONY: all clean list
all: $(TARGETS) $(CODECS)

# liquid-dsp: LIQUID_A / LIQUID_INC (kraken_doa_v2/liquid-dsp/build-kraken)
LIQUID_ROOT := ..
include ../liquid.mk

$(CODECS): lib/tools/codecs.cpp $(CODECS_AAC) $(CODECS_AAC:.cpp=.hpp) $(LIB_A) $(LIB_HDRS) $(LIQUID_H) $(LIQUID_A) $(FLAGS_STAMP)
	$(CXX) $(CXXFLAGS) $(if $(CODECS_AAC),-DKRAKEN_CODECS_AAC) -o $@.tmp $< $(CODECS_AAC) $(LIB_A) $(LIQUID_A) $(LIBS)
	@mv -f $@.tmp $@

list:
	@echo $(PLUGINS)

# plugin_host.o is the only object that uses libjpeg (JPEG_CFLAGS adds
# -DHAVE_JPEG + its include path when present); every decoder links it, so the
# decoder link line adds JPEG_LIBS
$(HOST_OBJ): sdk/plugin_host.cpp $(SDK_HDRS) $(LIQUID_H) $(FLAGS_STAMP)
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $(JPEG_CFLAGS) -c $< -o $@

lib/build/%.o: lib/%.cpp $(LIB_HDRS) $(SDK_HDRS) $(LIQUID_H) $(FLAGS_STAMP)
	@mkdir -p lib/build
	$(CXX) $(CXXFLAGS) -c $< -o $@

lib/build/kproc.o: $(KPROC_SRC) ../include/utils/process.hpp $(FLAGS_STAMP)
	@mkdir -p lib/build
	$(CXX) $(CXXFLAGS) -I../include -c $< -o $@

lib/build/fs_compat.o: ../src/utils/fs_compat.cpp ../include/utils/fs_compat.hpp $(FLAGS_STAMP)
	@mkdir -p lib/build
	$(CXX) $(CXXFLAGS) -I../include -c $< -o $@

PFFFT_HDRS := $(PFFFT_DIR)/pffft.h $(PFFFT_DIR)/pffft_priv_impl.h $(wildcard $(PFFFT_DIR)/simd/*.h)
lib/build/pffft.o: $(PFFFT_DIR)/pffft.c $(PFFFT_HDRS) $(FLAGS_STAMP)
	@mkdir -p lib/build
	$(CC) $(PFFFT_CFLAGS) -c $< -o $@
lib/build/pffft_common.o: $(PFFFT_DIR)/pffft_common.c $(PFFFT_HDRS) $(FLAGS_STAMP)
	@mkdir -p lib/build
	$(CC) $(PFFFT_CFLAGS) -c $< -o $@

# The compiler flags the plugins were built with (every platform). Rewritten
# (and so newer than everything built) only when they differ, so a flags
# change rebuilds everything, not only what changed (new optimisation flags
# reaching an existing build). A plugin's own CXXFLAGS file is a prerequisite
# of that plugin instead
# "native" names no CPU: the same flags text stands for different instruction
# sets on a Pi 4 (Cortex-A72) and a Pi 5 (A76: LSE atomics, dot product), so a
# tree whose objects were built on another kind of CPU (a copied folder, an SD
# card moved to another Pi) looked up to date and died with "Illegal
# instruction" (status 132). The stamp therefore also names this machine's
# CPU(s) - /proc/cpuinfo's "CPU part" (ARM) / "model name" (x86) - whenever
# the flags say native
HOST_CPU :=
ifneq ($(findstring native,$(CXX) $(CXXFLAGS) | $(CC) $(PFFFT_CFLAGS)),)
HOST_CPU := $(shell sed -n -E 's/^(CPU part|model name)[[:space:]]*:[[:space:]]*//p' /proc/cpuinfo 2>/dev/null | LC_ALL=C sort -u | LC_ALL=C tr -c 'A-Za-z0-9._\n-' '_' | paste -sd+ -)
endif
# JPEG_CFLAGS / JPEG_LIBS are in the stamp too, so libjpeg appearing or
# disappearing (and so -DHAVE_JPEG) rebuilds plugin_host.o and relinks
FLAGS_TEXT = $(strip $(CXX) $(CXXFLAGS) | $(CC) $(PFFFT_CFLAGS) | jpeg $(JPEG_CFLAGS) $(JPEG_LIBS)$(if $(HOST_CPU), | cpu $(HOST_CPU)))
ifneq ($(shell cat $(FLAGS_STAMP) 2>/dev/null),$(FLAGS_TEXT))
$(FLAGS_STAMP): flags-changed
endif
$(FLAGS_STAMP):
	@mkdir -p $(dir $@)
	@echo '$(FLAGS_TEXT)' > $@

.PHONY: flags-changed
flags-changed:

$(LIB_A): $(LIB_OBJS)
	@rm -f $@
	ar rcs $@ $^

# plugins/<id>/CXXFLAGS: extra compiler flags for that plugin (e.g. -O3, last
# on the command line, so they win over the defaults)
# Only harmless flags are taken (optimisation, target, defines): a flag such as
# -B <dir> or -fplugin=... makes the compiler RUN programs - and the AI
# assistant may write plugin folders (its own builds are sandboxed, a later
# `make` by the user is not)
CXXFLAGS_ALLOWED = -O0 -O1 -O2 -O3 -Os -Ofast -ffast-math -funroll-loops -fno-math-errno -ftree-vectorize \
                   -fno-tree-vectorize -march=% -mtune=% -mcpu=% -D%
extra_flags = $(filter $(CXXFLAGS_ALLOWED),$(shell cat $(1)/CXXFLAGS 2>/dev/null))

# plugins/<id>/LICENSE: the plugin is under that licence instead of
# kraken_doa_v2's (e.g. ism: GPL-2.0-or-later). Such a plugin is built from
# the MIT plugin SDK (sdk/, sdk/LICENSE), pffft (BSD-style) and
# liquid-dsp (MIT) only - never lib/ (libkrakendig.a, KrakenRF's source-
# available library) or kraken_doa's headers (../include): no -Ilib /
# -I../include, pffft's objects instead of the library, and the build stops
# when one of its sources includes a header from anywhere else
own_licence = $(wildcard $(1)/LICENSE)
plugin_cxxflags = $(if $(call own_licence,$(1)),$(filter-out -Ilib -I../include,$(CXXFLAGS)),$(CXXFLAGS))
plugin_lib = $(if $(call own_licence,$(1)),$(PFFFT_OBJS),$(LIB_A))
# $(1) = the plugin, $(2) = its sources: every header they include (-MM, the
# system ones left out), normalised, must lie in the plugin, sdk/ or pffft
licence_check = $(if $(call own_licence,$(1)),@bad=$$($(CXX) $(call plugin_cxxflags,$(1)) -I$(1) -MM $(2) \
    | tr ' \\' '\n\n' | grep -v -e ':$$' -e '^$$' | xargs -r realpath -m --relative-to=. \
    | grep -v -E '^($(1)|sdk|\.\./external/pffft)/[^/]'); \
    if [ -n "$$bad" ]; then echo "plugin $(1) has its own LICENSE - it may include only its own files + the plugin SDK + pffft; not:" $$bad; exit 1; fi)

# Linked to a temporary name and renamed: a running copy (kraken_doa runs
# the plugin) keeps its old inode, and kraken_doa sees the new mtime and
# restarts the decoder on it.
.SECONDEXPANSION:
%/build/decoder: $$(wildcard $$*/*.cpp) $$(wildcard $$*/*.hpp) $$(wildcard $$*/*.h) $$(wildcard $$*/CXXFLAGS) $$(wildcard $$*/LICENSE) $(HOST_OBJ) $(SDK_HDRS) $(LIB_A) $(LIB_HDRS) $(LIQUID_H) $(LIQUID_A) $(FLAGS_STAMP)
	@test -f $*/decoder.cpp || { echo "no plugin '$*' (expected plugins/$*/decoder.cpp)"; exit 1; }
	@mkdir -p $*/build
	$(call licence_check,$*,$(wildcard $*/*.cpp))
	$(CXX) $(call plugin_cxxflags,$*) $(call extra_flags,$*) -I$* -o $*/build/decoder.tmp $(wildcard $*/*.cpp) $(HOST_OBJ) $(call plugin_lib,$*) $(LIQUID_A) $(JPEG_LIBS) $(LIBS)
	@mv -f $*/build/decoder.tmp $*/build/decoder
	@echo "built plugin $* -> $*/build/decoder$(if $(call own_licence,$*), (own licence: plugin SDK + pffft only))"

clean:
	rm -rf sdk/build lib/build */build
