# AZOS build. Needs GNU make and a C99 compiler (on Windows: MinGW-w64 or MSYS2; works from
# cmd, PowerShell or Git Bash).
#
#   make            build the simulator and the unit tests
#   make test       run unit tests and closed-loop scenarios
#   make sitl       build the simulator only
#   make coverage   build with gcov instrumentation and run the tests (needs gcovr for the report)
#   make trace      check requirement traceability (needs Python 3)
#   make rules      check the coding rules (types, constants, fault reporting) against the baseline
#   make glossary   regenerate docs/design/glossary.md from the sources
#   make clean

ifeq ($(origin CC),default)
  CC := gcc
endif
BUILD   ?= build
OPT     ?= -O2 -g
COV     ?=

ifeq ($(OS),Windows_NT)
  EXE     := .exe
  SYSLIBS := -lws2_32 -lwinmm -lshell32
  # make runs recipes in cmd.exe when no sh.exe is on the PATH; cmd expands %OS%, sh does not.
  ifeq ($(shell echo %OS%),Windows_NT)
    CMD_SHELL := 1
  endif
else
  EXE     :=
  SYSLIBS := -lm
endif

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
            -Iapps/demo -Isim -Itests -Ihal/drivers -Isim/devices

KERNEL_SRC := $(wildcard kernel/src/*.c)
PORT_SRC   := ports/host/azos_port_host.c
HAL_SRC    := $(wildcard hal/sitl/*.c) $(wildcard hal/drivers/*.c)
FCS_SRC    := $(wildcard apps/fcs/src/*.c) $(wildcard apps/fcs/lanes/*.c)
DEMO_SRC   := $(wildcard apps/demo/*.c)
SIM_LIB    := $(filter-out sim/sitl_main.c,$(wildcard sim/*.c)) $(wildcard sim/devices/*.c)
UNIT_SRC   := tests/ut.c $(wildcard tests/unit/*.c)
SCEN_SRC   := tests/ut.c $(wildcard tests/scenarios/*.c)

AIR_SRC := $(KERNEL_SRC) $(PORT_SRC) $(HAL_SRC) $(FCS_SRC) $(DEMO_SRC)
AIR_OBJ := $(patsubst %.c,$(BUILD)/obj/%.o,$(AIR_SRC))
SIM_OBJ := $(patsubst %.c,$(BUILD)/obj/%.o,$(SIM_LIB))
UNIT_OBJ := $(patsubst %.c,$(BUILD)/obj/%.o,$(UNIT_SRC))
SCEN_OBJ := $(patsubst %.c,$(BUILD)/obj/%.o,$(SCEN_SRC))

SITL     := $(BUILD)/azos_sitl$(EXE)
UNIT     := $(BUILD)/unit_tests$(EXE)
SCEN     := $(BUILD)/scenario_tests$(EXE)

HAVE_SITL := $(wildcard sim/sitl_main.c)
HAVE_SCEN := $(wildcard tests/scenarios/*.c)

.PHONY: all sitl test unit scenarios coverage trace rules glossary clean

all: $(UNIT) $(if $(HAVE_SITL),$(SITL)) $(if $(HAVE_SCEN),$(SCEN))

sitl: $(SITL)

$(BUILD)/obj/kernel/%.o $(BUILD)/obj/ports/%.o $(BUILD)/obj/hal/%.o $(BUILD)/obj/apps/%.o: CFLAGS_X = $(WARN_AIR)
$(BUILD)/obj/sim/%.o $(BUILD)/obj/tests/%.o: CFLAGS_X = $(WARN_SIM)

$(BUILD)/obj/%.o: %.c
	@$(call MKDIR,$(dir $@))
	$(CC) $(STD) $(DEFS) $(OPT) $(COV) $(CFLAGS_X) $(INC) -MMD -MP -c $< -o $@

$(SITL): $(AIR_OBJ) $(SIM_OBJ) $(BUILD)/obj/sim/sitl_main.o
	$(CC) $(OPT) $(COV) -o $@ $^ $(SYSLIBS) -lm

$(UNIT): $(AIR_OBJ) $(SIM_OBJ) $(UNIT_OBJ)
	$(CC) $(OPT) $(COV) -o $@ $^ $(SYSLIBS) -lm

$(SCEN): $(AIR_OBJ) $(SIM_OBJ) $(SCEN_OBJ)
	$(CC) $(OPT) $(COV) -o $@ $^ $(SYSLIBS) -lm

unit: $(UNIT)
	$(UNIT)

scenarios: $(SCEN)
	$(SCEN)

test: unit $(if $(HAVE_SCEN),scenarios)

coverage:
	$(MAKE) clean
	$(MAKE) BUILD=$(BUILD) OPT="-O0 -g" COV="--coverage" test

trace:
	python3 tools/trace.py --check

rules:
	python3 tools/check_rules.py --check

glossary:
	python3 tools/gen_glossary.py

clean:
	$(call RMDIR,$(BUILD))

-include $(AIR_OBJ:.o=.d) $(SIM_OBJ:.o=.d) $(BUILD)/obj/sim/sitl_main.d $(UNIT_OBJ:.o=.d) $(SCEN_OBJ:.o=.d)
