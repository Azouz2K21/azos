# AZOS build. Needs GNU make and a C99 compiler (on Windows: MinGW-w64 or MSYS2; works from
# cmd, PowerShell or Git Bash).
#
#   make            build the simulator and the unit tests
#   make test       run unit tests and closed-loop scenarios (scenarios in parallel)
#   make scenarios  closed-loop scenarios in parallel, one case per process (tools/run_scenarios.py;
#                   SCEN_JOBS=N sets the number of processes, default CPUs - 1)
#   make scenarios-serial   the same cases one after the other in one process
#   make scenarios-long     the long group, on demand: KLAX to KSFO over the real terrain (needs its
#                   terrain grids: AZOS_TERRAIN=<folder>, default terrain_cache)
#   make sitl       build the simulator only
#   make fdm        build the flight-model probe; make validate runs the model against EC135 data
#   make coverage   build with gcov instrumentation and run the tests (needs gcovr for the report)
#   make trace      check requirement traceability (needs Python 3)
#   make rules      check the coding rules (types, constants, fault reporting) against the baseline
#   make nosdl      build and run the unit tests with SDL3 switched off (build/nosdl)
#   make glossary   regenerate docs/design/glossary.md from the sources
#   make params     regenerate the parameter headers and fault catalogues from params/ and faults/,
#                   the alert advice table from advice/ and the robustness table from robustness/
#   make params-check  check them (in step with the databases, in range, unique; every crew alert
#                   has its advice) (CI)
#   make clean
#
# Native game controller: with SDL3 in third_party/SDL3 (sh tools/get_sdl3.sh, Windows MinGW-w64)
# the simulator reads the controller itself and drives its rumble, triggers and lights; SDL3.dll
# is copied next to azos_sitl. Without it (or with SDL=0) everything builds as before and the
# ground station reads the controller. The tests always use the backend without SDL.

ifeq ($(origin CC),default)
  CC := gcc
endif
BUILD   ?= build
OPT     ?= -O2 -g
COV     ?=

ifeq ($(OS),Windows_NT)
  EXE     := .exe
  SYSLIBS := -lws2_32 -lwinmm -lshell32 -lole32 -luser32
  # make runs recipes in cmd.exe when no sh.exe is on the PATH; cmd expands %OS%, sh does not.
  ifeq ($(shell echo %OS%),Windows_NT)
    CMD_SHELL := 1
  endif
else
  EXE     :=
  SYSLIBS := -lm
endif

# Python 3 for the tools: "python" on Windows (python3 may be the store stub), python3 elsewhere.
ifeq ($(OS),Windows_NT)
  PYTHON ?= python
else
  PYTHON ?= python3
endif
SCEN_JOBS ?=

ifdef CMD_SHELL
  winpath = $(subst /,\,$(1))
  MKDIR   = if not exist "$(call winpath,$(1))" mkdir "$(call winpath,$(1))"
  RMDIR   = if exist "$(call winpath,$(1))" rmdir /s /q "$(call winpath,$(1))"
else
  MKDIR   = mkdir -p $(1)
  RMDIR   = rm -rf $(1)
endif

STD      := -std=c99
DEFS     := -D_POSIX_C_SOURCE=200809L
# Airborne code: kernel, port, HAL and flight software.
WARN_AIR := -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wdouble-promotion \
            -Wstrict-prototypes -Wmissing-prototypes -Wcast-qual -Wundef -Wformat=2 -Werror
# Simulation environment and tests (verification tools, not airborne).
WARN_SIM := -Wall -Wextra -Wno-unused-parameter -Werror
INC      := -Ikernel/include -Ikernel/src -Ihal/include -Ihal/sitl -Iports/host -Iapps/fcs/include \
            -Iapps/vision/include -Iapps/backup -Iapps/monitor -Iapps/ecu -Iapps/demo -Isim -Itests -Ihal/drivers -Isim/devices

KERNEL_SRC := $(wildcard kernel/src/*.c)
PORT_SRC   := ports/host/azos_port_host.c
HAL_SRC    := $(wildcard hal/sitl/*.c) $(wildcard hal/drivers/*.c)
FCS_SRC    := $(wildcard apps/fcs/src/*.c) $(wildcard apps/fcs/lanes/*.c)
VIS_SRC    := $(wildcard apps/vision/src/*.c)
# Backup control unit: its own software, no source shared with apps/fcs, the kernel or the HAL.
BCU_SRC    := $(wildcard apps/backup/*.c)
# Lane monitor: its own software, no source shared with apps/fcs, the kernel, the HAL or the backup unit.
MON_SRC    := $(wildcard apps/monitor/*.c)
# Engine control units: their own software, no source shared with apps/fcs, the kernel, the HAL,
# the backup unit or the monitors.
ECU_SRC    := $(wildcard apps/ecu/*.c)
DEMO_SRC   := $(wildcard apps/demo/*.c)
SIM_LIB    := $(filter-out sim/sitl_main.c,$(wildcard sim/*.c)) $(wildcard sim/devices/*.c)
UNIT_SRC   := tests/ut.c tests/mon_watch.c $(wildcard tests/unit/*.c)
SCEN_SRC   := tests/ut.c tests/mon_watch.c $(wildcard tests/scenarios/*.c)
EVAL_SRC   := $(wildcard tests/eval/*.c)
FDM_SRC    := $(wildcard tests/fdm/*.c)

AIR_SRC := $(KERNEL_SRC) $(PORT_SRC) $(HAL_SRC) $(FCS_SRC) $(VIS_SRC) $(BCU_SRC) $(MON_SRC) $(ECU_SRC) $(DEMO_SRC)
AIR_OBJ := $(patsubst %.c,$(BUILD)/obj/%.o,$(AIR_SRC))
SIM_OBJ := $(patsubst %.c,$(BUILD)/obj/%.o,$(SIM_LIB))
UNIT_OBJ := $(patsubst %.c,$(BUILD)/obj/%.o,$(UNIT_SRC))
SCEN_OBJ := $(patsubst %.c,$(BUILD)/obj/%.o,$(SCEN_SRC))
EVAL_OBJ := $(patsubst %.c,$(BUILD)/obj/%.o,$(EVAL_SRC))
FDM_OBJ  := $(patsubst %.c,$(BUILD)/obj/%.o,$(FDM_SRC))

SITL     := $(BUILD)/azos_sitl$(EXE)
UNIT     := $(BUILD)/unit_tests$(EXE)
SCEN     := $(BUILD)/scenario_tests$(EXE)
VEVAL    := $(BUILD)/vis_eval$(EXE)
FDM      := $(BUILD)/fdm_probe$(EXE)

HAVE_SITL := $(wildcard sim/sitl_main.c)
HAVE_SCEN := $(wildcard tests/scenarios/*.c)
HAVE_EVAL := $(EVAL_SRC)

# SDL3 for the native game controller (simulator only; see the top of this file).
SDL     ?= 1
SDL_DIR := third_party/SDL3/x86_64-w64-mingw32
ifeq ($(OS),Windows_NT)
  ifneq ($(SDL),0)
    ifneq ($(wildcard $(SDL_DIR)/include/SDL3/SDL.h),)
      HAVE_SDL := 1
    endif
  endif
endif
ifdef HAVE_SDL
  PAD_SITL := $(BUILD)/obj/sim/pad_native_sdl.o
  SDL_LIBS := -L$(SDL_DIR)/lib -lSDL3
  SDL_DLL  := $(BUILD)/SDL3.dll
else
  PAD_SITL := $(filter $(BUILD)/obj/sim/pad_native.o,$(SIM_OBJ))
endif
SIM_OBJ_SITL := $(filter-out $(BUILD)/obj/sim/pad_native.o,$(SIM_OBJ)) $(PAD_SITL)

.PHONY: all sitl test unit scenarios scenarios-serial scenarios-long vision-eval fdm validate coverage trace rules glossary counts params params-check nosdl clean

all: $(UNIT) $(FDM) $(if $(HAVE_SITL),$(SITL) $(SDL_DLL)) $(if $(HAVE_SCEN),$(SCEN)) $(if $(HAVE_EVAL),$(VEVAL))

sitl: $(SITL) $(SDL_DLL)

$(BUILD)/obj/kernel/%.o $(BUILD)/obj/ports/%.o $(BUILD)/obj/hal/%.o $(BUILD)/obj/apps/%.o: CFLAGS_X = $(WARN_AIR)
$(BUILD)/obj/sim/%.o $(BUILD)/obj/tests/%.o: CFLAGS_X = $(WARN_SIM)

$(BUILD)/obj/%.o: %.c
	@$(call MKDIR,$(dir $@))
	$(CC) $(STD) $(DEFS) $(OPT) $(COV) $(CFLAGS_X) $(INC) -MMD -MP -c $< -o $@

# The controller backend with SDL3 (simulator only).
$(BUILD)/obj/sim/pad_native_sdl.o: sim/pad_native.c
	@$(call MKDIR,$(dir $@))
	$(CC) $(STD) $(DEFS) $(OPT) $(COV) $(WARN_SIM) $(INC) -isystem $(SDL_DIR)/include -DAZOS_HAVE_SDL -MMD -MP -c $< -o $@

$(SITL): $(AIR_OBJ) $(SIM_OBJ_SITL) $(BUILD)/obj/sim/sitl_main.o
	$(CC) $(OPT) $(COV) -o $@ $^ $(SDL_LIBS) $(SYSLIBS) -lm

ifdef HAVE_SDL
$(SDL_DLL): $(SDL_DIR)/bin/SDL3.dll
	@$(call MKDIR,$(dir $@))
ifdef CMD_SHELL
	copy /y "$(call winpath,$<)" "$(call winpath,$@)" >nul
else
	cp $< $@
endif
endif

$(UNIT): $(AIR_OBJ) $(SIM_OBJ) $(UNIT_OBJ)
	$(CC) $(OPT) $(COV) -o $@ $^ $(SYSLIBS) -lm

$(SCEN): $(AIR_OBJ) $(SIM_OBJ) $(SCEN_OBJ)
	$(CC) $(OPT) $(COV) -o $@ $^ $(SYSLIBS) -lm

# Evaluation of the vision computer on rendered pictures (docs/design/vision.md section 9).
$(VEVAL): $(AIR_OBJ) $(SIM_OBJ) $(EVAL_OBJ)
	$(CC) $(OPT) $(COV) -o $@ $^ $(SYSLIBS) -lm

unit: $(UNIT)
	$(UNIT)

scenarios: $(SCEN)
	$(PYTHON) tools/run_scenarios.py --exe $(SCEN) $(if $(SCEN_JOBS),-j $(SCEN_JOBS))

scenarios-serial: $(SCEN)
	$(SCEN)

# Flights that take tens of minutes of test time: not in the default suite (tests/scenarios/test_long_flights.c).
scenarios-long: export AZOS_LONG = 1
scenarios-long: $(SCEN)
	$(PYTHON) tools/run_scenarios.py --exe $(SCEN) --timeout 7200 long:

vision-eval: $(VEVAL)
	$(VEVAL)

fdm: $(FDM)

# Flight model against EC135 data (docs/design/flight-model-validation.md).
validate: $(FDM)
	$(PYTHON) tools/validate_flight_model.py --check --no-plots

$(FDM): $(AIR_OBJ) $(SIM_OBJ) $(FDM_OBJ)
	$(CC) $(OPT) $(COV) -o $@ $^ $(SYSLIBS) -lm

test: unit $(if $(HAVE_SCEN),scenarios)

# The scenarios run in one process here: parallel processes would write the same .gcda files.
coverage:
	$(MAKE) clean
	$(MAKE) BUILD=$(BUILD) OPT="-O0 -g" COV="--coverage" unit $(if $(HAVE_SCEN),scenarios-serial)

trace:
	$(PYTHON) tools/trace.py --check

rules:
	$(PYTHON) tools/check_rules.py --check

glossary:
	$(PYTHON) tools/gen_glossary.py

# The counts the documents quote (requirements, test cases, databases, lines): rewritten from the
# sources (tools/refresh_counts.py; CI runs it with --check).
counts:
	$(PYTHON) tools/refresh_counts.py

# Headers, tables and documents generated from the parameter database (params/*.ini), the fault
# catalogue database (faults/*.ini) and the alert advice database (advice/*.ini); 'make
# params-check' is the CI check (in step, in range, no duplicates, an advice entry for every crew
# alert) and also runs the tests of the tools.
params:
	$(PYTHON) tools/gen_faults.py
	$(PYTHON) tools/gen_params.py
	$(PYTHON) tools/gen_func_names.py
	$(PYTHON) tools/gen_advice.py
	$(PYTHON) tools/gen_robustness.py

params-check:
	$(PYTHON) tools/gen_faults.py --check
	$(PYTHON) tools/gen_params.py --check
	$(PYTHON) tools/gen_func_names.py --check
	$(PYTHON) tools/gen_aural.py --check
	$(PYTHON) tools/gen_advice.py --check
	$(PYTHON) tools/gen_robustness.py --check
	$(PYTHON) tests/tools/test_data_tools.py

# The simulator and the unit tests with SDL3 switched off, as CI and the WSL build see them.
nosdl:
	$(MAKE) BUILD=$(BUILD)/nosdl SDL=0 $(BUILD)/nosdl/azos_sitl$(EXE) $(BUILD)/nosdl/unit_tests$(EXE)
	$(BUILD)/nosdl/unit_tests$(EXE)

clean:
	$(call RMDIR,$(BUILD))

-include $(AIR_OBJ:.o=.d) $(SIM_OBJ:.o=.d) $(BUILD)/obj/sim/sitl_main.d $(BUILD)/obj/sim/pad_native_sdl.d \
         $(UNIT_OBJ:.o=.d) $(SCEN_OBJ:.o=.d) $(EVAL_OBJ:.o=.d) $(FDM_OBJ:.o=.d)
