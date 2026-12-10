# Shared build rules for the FIRE FMI harnesses.
#
# A harness directory's Makefile sets MODEL (the library class without the
# ModelicaCPSLibrary. prefix) and includes this file. Optional:
#   WRAPPER, WRAPPER_MODEL  compile a harness-local Modelica wrapper instead
#                           (for components that cannot stand alone)
#   EXPECT_REFUSAL          the model must be refused at export with a message
#                           containing this text (deliberately invalid models)
#   LIBRARY_SOURCES         ModelicaCPSLibrary source root to compile against
#                           instead of this checkout (the staged copy beside a
#                           fire-compose emitted model, compiled as WRAPPER)
#   FMU_DEPS                extra prerequisites of out/model.fmu
#   HARNESS_SOURCES         harness C sources (default harness.c); EXTRA_INCLUDES
#                           adds -I directories, HARNESS_DEPS extra prerequisites
#
# Targets: all (build), run (simulate + checks), view (trace observer), clean.
#
# Machine settings (MODELICA_LIBS, WORLD_ROOT, RUMOCA, PYTHON, ...) default to
# the pinned copies under third_party/ and build/venv (./setup.sh); the
# environment or tools/fmi/local.env can replace them (local.env.example).

FIRE_FMI := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
-include $(FIRE_FMI)/local.env
export MODELICA_LIBS RUMOCA FIRE_FMI_CACHE FMI3_HEADERS
# Defaults: the pinned world runtime and the repository's venv, set up by
# ./setup.sh at the library root (SETUP.md).
WORLD_ROOT ?= $(abspath $(FIRE_FMI)/../../third_party/world)
PYTHON ?= $(abspath $(FIRE_FMI)/../../build/venv/bin/python)
RUMOCA ?= $(abspath $(FIRE_FMI)/../../third_party/rumoca/target/release/rumoca)
CC ?= cc

OUT := out
FMU := $(OUT)/model.fmu
HARNESS := $(OUT)/harness
GENERATED := $(OUT)/.generated
WORLD_LIB := $(WORLD_ROOT)/build/libworld_model.so
HARNESS_SOURCES ?= harness.c
CFLAGS := -std=c17 -O2 -Wall -Wextra -Wpedantic -I$(WORLD_ROOT)/include -I$(FIRE_FMI)/lib -I$(OUT) \
  $(addprefix -I,$(EXTRA_INCLUDES))

.PHONY: all run view clean

ifdef EXPECT_REFUSAL
all:
run:
	@$(PYTHON) $(FIRE_FMI)/tools/expect_refusal.py $(MODEL) "$(EXPECT_REFUSAL)"
clean:
	rm -rf $(OUT)
else
all: $(HARNESS)

$(FMU): $(WRAPPER) $(FMU_DEPS) $(wildcard $(RUMOCA))
	@mkdir -p $(OUT)
	$(PYTHON) $(FIRE_FMI)/tools/make_fmu.py $(MODEL) $@ $(if $(WRAPPER),--wrapper $(WRAPPER) --wrapper-model $(WRAPPER_MODEL)) \
	  $(if $(LIBRARY_SOURCES),--library-root $(LIBRARY_SOURCES))

$(GENERATED): world.toml $(FMU)
	$(PYTHON) $(WORLD_ROOT)/tools/wm_generate.py world.toml
	@touch $@

$(OUT)/world_bindings.c $(OUT)/world_bindings.h: $(GENERATED)

$(HARNESS): $(HARNESS_SOURCES) $(HARNESS_DEPS) $(FIRE_FMI)/lib/fire_harness.c $(FIRE_FMI)/lib/fire_harness.h $(GENERATED)
	$(CC) $(CFLAGS) -o $@ $(HARNESS_SOURCES) $(FIRE_FMI)/lib/fire_harness.c $(OUT)/world_bindings.c \
	  -L$(dir $(WORLD_LIB)) -lworld_model -lm -Wl,-rpath,$(dir $(WORLD_LIB))

run: $(HARNESS)
	./$(HARNESS)
	$(PYTHON) $(FIRE_FMI)/tools/check_trace.py checks.toml $(OUT)/trace.csv

view: $(GENERATED)
	$(PYTHON) $(WORLD_ROOT)/tools/wm_view.py $(OUT)

clean:
	rm -rf $(OUT)
endif
