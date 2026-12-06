# ============================================================
# arctos — Project Makefile
# ============================================================
#
# TITLE: arctos — Contributor commands
# AUTHOR: Cole H. Shaigec
# DATE: November 2026
# MAINTAINERS: Boston University Robotics Club
# This Makefile provides a standardized command-line interface
# for developing, building, testing, and running BURC projects.
#
# Design principles:
#   - Contributors should not need detailed Docker knowledge.
#   - Commands should work both on the host and inside the
#     Launchpad Dev Container wherever practical.
#   - Complex implementation logic belongs in scripts/ rather
#     than directly in Makefile recipes.
#   - Shared infrastructure targets should remain consistent
#     across BURC projects.
#
# ============================================================


.DEFAULT_GOAL := help

.PHONY: help liftoff preflight setup format fix format-check \
        lint analyze check build test run sim run-hardware activate-hardware clean \
		update-platform ci


# ============================================================
# Launchpad branding
# ============================================================

ORANGE := \033[38;5;208m
BOLD   := \033[1m
RESET  := \033[0m

# ============================================================
# Application configuration
# ============================================================

APP_PACKAGE := arctos_bringup
APP_LAUNCH  := bringup_launch.py
RVIZ ?= 0
RVIZ_URL ?= http://localhost:6080/vnc.html?autoconnect=true&resize=scale&path=websockify
DISPLAY_BACKEND ?= auto
RVIZ_DISPLAY ?=
OPEN_BROWSER ?= 1
BACKEND ?= mock
SCENARIO ?= none
SIM_DOMAIN_ID ?= 67
CAN_INTERFACE ?=
EMULATOR_CONFIG ?=
SIM_OPTIONAL_ARGS = $(if $(strip $(EMULATOR_CONFIG)),emulator_config:="$(EMULATOR_CONFIG)")
HARDWARE_OPTIONAL_ARGS = $(if $(strip $(CAN_INTERFACE)),can_interface:="$(CAN_INTERFACE)")
RVIZ_REPEAT = $(if $(filter 1,$(RVIZ)),$(if $(filter joint_sweep multi_joint_sweep,$(SCENARIO)),true,false),false)



# ============================================================
# Static analysis configuration
# ============================================================

# Maximum concurrent C/C++ static analysis workers.
# Override on machines with sufficient CPU and memory.
LAUNCHPAD_ANALYSIS_JOBS ?= 2

# ============================================================
# Execution environment
# ============================================================

# Project commands execute inside the standardized Launchpad
# environment, irrespective of where Make is invoked.
#
# Liftoff establishes the ROS and Python execution environment
# before transferring control to the requested command.

ifeq ($(LAUNCHPAD_ENV),development)
    RUN := /usr/local/bin/liftoff
    RUN_APP := /usr/local/bin/liftoff
    IN_CONTAINER := true
else
    RUN := docker compose exec -T dev /usr/local/bin/liftoff
    # Keep a container TTY for interactive application targets so Ctrl+C reaches
    # ros2 launch. Noninteractive CI still uses -T and does not allocate a TTY.
    ifneq ($(shell test -t 0 && printf tty),tty)
        RUN_APP := docker compose exec -T dev /usr/local/bin/liftoff
    else
        RUN_APP := docker compose exec dev /usr/local/bin/liftoff
    endif
    IN_CONTAINER := false
endif

# ============================================================
# Developer guidance
# ============================================================

help:
	@printf '\n%b%s Command Reference%b\n' "$(BOLD)$(ORANGE)" '🦾 ARCTOS' "$(RESET)"
	@printf 'Powered by BURC Launchpad\n'
	@printf '%b=================%b\n' "$(ORANGE)" "$(RESET)"
	@printf '\n  make help             Show this command reference (default)\n'
	@printf '\nGetting started:\n'
	@printf '  make liftoff          One-time template initializer (already complete)\n'
	@printf '  make preflight        Check host or development container readiness\n'
	@printf '  make setup            Start the development container on the host and install dependencies\n'
	@printf '\nFormatting and quality checks:\n'
	@printf '  make format           Format Python and C/C++ source code\n'
	@printf '  make fix              Apply safe automatic Python lint fixes\n'
	@printf '  make format-check     Check Python and C/C++ formatting\n'
	@printf '  make lint             Run Ruff lint and Pyright\n'
	@printf '  make analyze          Run clang-tidy after building (two workers by default)\n'
	@printf '    make analyze LAUNCHPAD_ANALYSIS_JOBS=2\n'
	@printf '  make check            Run format-check and lint\n'
	@printf '\nBuilding and testing:\n'
	@printf '  make build            Build and install the ROS workspace\n'
	@printf '  make test             Run Python and CMake tests after building (excludes hardware pytest tests)\n'
	@printf '  make ci               Run build, check, analyze, and test in order\n'
	@printf '\nRunning the application:\n'
	@printf '  Launch file: %s/%s\n' "$(APP_PACKAGE)" "$(APP_LAUNCH)"
	@printf '  make run              Run in simulation mode (same as make sim)\n'
	@printf '  make sim              Run simulation (BACKEND=mock|can, SCENARIO=joint_sweep|multi_joint_sweep|moveit_sweep|pick_and_place)\n'
	@printf '                        RVIZ=1 selects DISPLAY_BACKEND=auto|native|browser|virtual (default auto).\n'
	@printf '                        Browser mode opens the host default browser; OPEN_BROWSER=0 disables this.\n'
	@printf '                        Set RVIZ_DISPLAY for a non-default native display.\n'
	@printf '                        Example: make sim BACKEND=can RVIZ=1 SCENARIO=pick_and_place\n'
	@printf '  make run-hardware     Stage physical hardware (requires CAN_INTERFACE=<interface>)\n'
	@printf '\nMaintenance:\n'
	@printf '  make clean            Remove generated build, install, and log directories\n'
	@printf '  make update-platform  Upgrade Launchpad and recreate the development container (host only)\n'
	@printf '\n'

# ============================================================
# One-time project initialization
# ============================================================

# Pass literal Make arguments through the environment to the host initializer.
override PROJECT := $(value PROJECT)
override DISPLAY_NAME := $(value DISPLAY_NAME)
override ICON := $(value ICON)
override DRY_RUN := $(value DRY_RUN)

liftoff: export PROJECT := $(PROJECT)
liftoff: export DISPLAY_NAME := $(DISPLAY_NAME)
liftoff: export ICON := $(ICON)
liftoff: export DRY_RUN := $(DRY_RUN)

liftoff:
	@python3 scripts/initialize_project.py

# ============================================================
# Environment diagnostics
# ============================================================

# Inspect the development environment and report configuration
# problems alongside actionable remediation instructions.
#
# This operation is non-destructive and does not modify the
# development environment.
preflight:
	@bash scripts/preflight.sh


# ============================================================
# Environment provisioning
# ============================================================

setup:
ifeq ($(IN_CONTAINER),false)
	@docker compose up -d --build dev
endif
	@$(RUN) bash scripts/setup.sh

# ============================================================
# Static analysis and code quality
# ============================================================

# Apply standardized Python and C/C++ formatting.
format:
	@$(RUN) ruff format src scripts tests
	@$(RUN) bash scripts/cpp-format.sh

# Apply safe automated Python linting fixes.
fix:
	@$(RUN) ruff check --fix src scripts tests

# Verify formatting without modifying source files.
format-check:
	@$(RUN) ruff format --check src scripts tests
	@$(RUN) bash scripts/cpp-format.sh --check

# Perform static analysis without modifying source files.
lint:
	@$(RUN) ruff check src scripts tests
	@$(RUN) pyright

# Computationally intensive C/C++ static analysis.
# Requires compilation databases generated by make build.
analyze:
	@$(RUN) env LAUNCHPAD_ANALYSIS_JOBS="$(LAUNCHPAD_ANALYSIS_JOBS)" \
		bash scripts/cpp-lint.sh

# Execute all static quality gates.
check: format-check lint

# ============================================================
# Workspace compilation
# ============================================================

# Compile and install all ROS 2 workspace packages.
build:
	@$(RUN) bash scripts/build.sh

# Remove generated workspace artifacts.
# Project source files and dependencies are preserved.
clean:
	@$(RUN) rm -rf build install log

# ============================================================
# Application execution
# ============================================================

# Simulation is the safe default execution mode.
run: sim

# Execute against emulated external dependencies.
sim:
	@printf '\n%b%s Application (simulation)%b\n' "$(BOLD)$(ORANGE)" '🦾 ARCTOS' "$(RESET)"
ifeq ($(RVIZ),1)
ifeq ($(IN_CONTAINER),false)
	@python3 scripts/visualization_host.py --backend "$(DISPLAY_BACKEND)" --display "$(RVIZ_DISPLAY)" --url "$(RVIZ_URL)" --open-browser "$(OPEN_BROWSER)" -- $(RUN_APP) ros2 launch $(APP_PACKAGE) $(APP_LAUNCH) mode:=sim backend:="$(BACKEND)" use_rviz:=true repeat_scenario:=$(RVIZ_REPEAT) scenario:="$(SCENARIO)" sim_domain_id:="$(SIM_DOMAIN_ID)" $(SIM_OPTIONAL_ARGS)
else
	@$(RUN_APP) env ARCTOS_RVIZ_URL="$(RVIZ_URL)" bash scripts/rviz-browser.sh ros2 launch $(APP_PACKAGE) $(APP_LAUNCH) mode:=sim backend:="$(BACKEND)" use_rviz:=true repeat_scenario:=$(RVIZ_REPEAT) scenario:="$(SCENARIO)" sim_domain_id:="$(SIM_DOMAIN_ID)" $(SIM_OPTIONAL_ARGS)
endif
else
	@$(RUN_APP) ros2 launch $(APP_PACKAGE) $(APP_LAUNCH) mode:=sim backend:="$(BACKEND)" use_rviz:=false repeat_scenario:=false scenario:="$(SCENARIO)" sim_domain_id:="$(SIM_DOMAIN_ID)" $(SIM_OPTIONAL_ARGS)
endif

# Explicitly opt into physical hardware execution.
run-hardware:
	@printf '\n%b%s Application (hardware)%b\n' "$(BOLD)$(ORANGE)" '🦾 ARCTOS' "$(RESET)"
ifeq ($(RVIZ),1)
ifeq ($(IN_CONTAINER),false)
	@python3 scripts/visualization_host.py --backend "$(DISPLAY_BACKEND)" --display "$(RVIZ_DISPLAY)" --url "$(RVIZ_URL)" --open-browser "$(OPEN_BROWSER)" -- $(RUN_APP) ros2 launch $(APP_PACKAGE) $(APP_LAUNCH) mode:=hardware use_rviz:=true $(HARDWARE_OPTIONAL_ARGS)
else
	@$(RUN_APP) env ARCTOS_RVIZ_URL="$(RVIZ_URL)" bash scripts/rviz-browser.sh ros2 launch $(APP_PACKAGE) $(APP_LAUNCH) mode:=hardware use_rviz:=true $(HARDWARE_OPTIONAL_ARGS)
endif
else
	@$(RUN_APP) ros2 launch $(APP_PACKAGE) $(APP_LAUNCH) mode:=hardware $(HARDWARE_OPTIONAL_ARGS)
endif

# Activate staged physical hardware and spawn ros2_control controllers for MoveIt 2.
activate-hardware:
	@printf '\n%b%s Activate Hardware%b\n' "$(BOLD)$(ORANGE)" '🦾 ARCTOS' "$(RESET)"
	@$(RUN) bash scripts/activate-hardware.sh

# ============================================================
# Automated testing
# ============================================================

# Execute Python and CMake-based package tests.
# Physical hardware tests are excluded by default in pytest.
test:
	@printf '\n%b%s Tests%b\n' "$(BOLD)$(ORANGE)" '🦾 ARCTOS' "$(RESET)"
	@$(RUN) launchpad-pytest -m "not hardware"
	@$(RUN) bash scripts/cpp-test.sh

# ============================================================
# Platform maintenance
# ============================================================

# Pull the latest shared Launchpad platform, rebuild the
# development image, recreate the container, and verify
# the resulting environment.
#
# HOST ONLY: This operation replaces the development container.
# Project source files and persistent volumes are preserved.
update-platform:
	@bash scripts/update-platform.sh

# ============================================================
# Continuous integration
# ============================================================

# Execute the complete software quality gate sequentially.
#
# Compilation precedes static analysis because clang-tidy
# requires the generated compilation databases.
#
# Compilation also ensures that tests execute against
# current application artifacts rather than stale binaries.
#
# Project-level repos can extend this command to integrate
# formal verification, simulation testing, and other
# quality/correctness/reliability gates in CI. 
ci:
	@$(MAKE) build
	@$(MAKE) check
	@$(MAKE) analyze
	@$(MAKE) test
