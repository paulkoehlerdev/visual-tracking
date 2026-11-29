# Benchmarks, reports, the submission and the viewer. Run `make` for the list of targets.
#
# Sequences are given as plain numbers after the target:
#
#   make bench                      track + score seq01-seq09
#   make bench 1 2 3                seq01, seq02, seq03   (also 4-7, 1,5,9, seq04, unlabeled, all)
#   make report 1-10 OUT=results/ensemble   table for existing outputs, without re-running
#   make view                       3D viewer on seq01 (tracks it first if needed)
#   make view 3                     3D viewer on seq03;  `make view 1 2 3` opens one window each
#   make submit TEAM_NAME=MyTeam    track seq11-seq20, validate, write the Task 1 ZIP
#   make submit 13 TEAM_NAME=MyTeam re-track seq13, then package all ten again
#   make submit TEAM_NAME=MyTeam FROM=data/submission   package existing outputs
#

SHELL := /bin/bash

DATA        ?= data/dataset_extracted
OUT         ?= data/results
SEQS        ?= scored
SEQ         ?= 1
VERBOSE     ?= 0
SUBMIT_OUT  ?= data/submission
TEAM_NAME   ?=
SUBMISSION  ?= $(if $(TEAM_NAME),data/submission_task1_$(TEAM_NAME).zip)
FROM        ?=
export TEAM_NAME SUBMISSION

CARGO         ?= cargo
CARGO_FLAGS   ?= --release --locked
VIEW_FEATURES ?= --no-default-features --features viewer
TRACK         := target/release/track
SCORE         := target/release/score
VIEW          := target/release/view

TARGETS := help build build-score build-view bench bench-all report view test seqs submit results

# Recordings in DATA. The labeled ones come with a reference trajectory.txt; the unlabeled ones
# are the task: the challenge wants a trajectory.txt for each of them.
ALL_SEQS       := $(sort $(notdir $(patsubst %/,%,$(wildcard $(DATA)/seq*/))))
LABELED_SEQS   := $(sort $(patsubst $(DATA)/%/trajectory.txt,%,$(wildcard $(DATA)/seq*/trajectory.txt)))
UNLABELED_SEQS := $(filter-out $(LABELED_SEQS),$(ALL_SEQS))
BENCHMARK_SEQS     := seq01 seq02 seq03 seq04 seq05 seq06 seq07 seq08 seq09

# Sequence specs: 3 → seq03, 4-7 → seq04 … seq07, commas separate like spaces, and names
# (seq04) and the sets labeled, unlabeled and all pass through and expand.
comma := ,
expand_nums = $(shell for a in $(subst $(comma), ,$(1)); do case $$a in \
	(*[0-9]-*[0-9]) seq -f 'seq%02g' $$(echo $$a | sed 's/^seq//; s/-.*//') $$(echo $$a | sed 's/.*-//; s/^seq//') ;; \
	([0-9]|[0-9][0-9]) seq -f 'seq%02g' $$a $$a ;; \
	(*) echo $$a ;; \
	esac; done)
expand_sets = $(patsubst scored,$(BENCHMARK_SEQS),$(patsubst all,$(ALL_SEQS),$(patsubst unlabeled,$(UNLABELED_SEQS),$(patsubst labeled,$(LABELED_SEQS),$(1)))))
expand_seqs = $(call expand_sets,$(call expand_nums,$(1)))

# Extra words after a target select the sequences: `make bench 1 2 3`, `make view 3`.
GOAL_ARGS := $(filter-out $(TARGETS),$(MAKECMDGOALS))
ifneq ($(GOAL_ARGS),)
ifeq ($(filter $(TARGETS),$(MAKECMDGOALS)),)
$(error Unknown target "$(firstword $(GOAL_ARGS))". Run `make` for the list of targets)
endif
GOAL_SEQS := $(call expand_seqs,$(GOAL_ARGS))
ifneq ($(filter-out $(ALL_SEQS),$(GOAL_SEQS)),)
$(error No recording in $(DATA) for: $(filter-out $(ALL_SEQS),$(GOAL_SEQS)). Run `make seqs` for the list)
endif
.PHONY: $(sort $(GOAL_ARGS))
$(sort $(GOAL_ARGS)): ; @:
endif

SEQ_LIST    := $(if $(GOAL_SEQS),$(GOAL_SEQS),$(call expand_seqs,$(SEQS)))
VIEW_SEQS   := $(if $(GOAL_SEQS),$(GOAL_SEQS),$(call expand_seqs,$(SEQ)))
TASK1_SEQS  := $(addprefix seq,11 12 13 14 15 16 17 18 19 20)
SUBMIT_SEQS := $(if $(GOAL_SEQS),$(GOAL_SEQS),$(TASK1_SEQS))
SUBMIT_FROM := $(or $(FROM),$(SUBMIT_OUT))

# Recordings the viewer needs that have no tracker output (trajectory + point cloud) in OUT yet.
VIEW_MISSING = $(foreach s,$(VIEW_SEQS),$(if $(and $(wildcard $(OUT)/$(s)/trajectory.txt),$(wildcard $(OUT)/$(s)/pointcloud.ply)),,$(s)))

# Fall back to the checkout's native build or Homebrew's keg-only OpenCV 4.
ifeq ($(shell pkg-config --exists opencv4 2>/dev/null && echo yes),)
ifneq ($(wildcard target/native/opencv/lib/pkgconfig/opencv4.pc),)
OPENCV_PC_DIR := $(CURDIR)/target/native/opencv/lib/pkgconfig
else ifeq ($(shell uname -s),Darwin)
OPENCV_PC_DIR := $(addsuffix /lib/pkgconfig,$(shell brew --prefix --installed opencv@4 2>/dev/null))
endif
ifneq ($(OPENCV_PC_DIR),)
export PKG_CONFIG_PATH := $(OPENCV_PC_DIR)$(if $(PKG_CONFIG_PATH),:$(PKG_CONFIG_PATH))
endif
endif

ifeq ($(shell uname -s),Darwin)
# The opencv crate prefers opencv5.pc when Homebrew's `opencv` (5.x) is installed next to opencv@4.
export OPENCV_PKGCONFIG_NAME ?= opencv4
# Newer Command Line Tools ship libc++ only inside the SDK, so `c++` and the binding generator
# cannot find <type_traits>. Add the SDK's libc++ headers and use Apple's matching libclang.
ifneq ($(shell printf '\043include <type_traits>\n' | c++ -x c++ -std=c++17 -fsyntax-only - 2>/dev/null && echo ok),ok)
MACOS_LIBCXX := $(shell xcrun --show-sdk-path 2>/dev/null)/usr/include/c++/v1
export CXXFLAGS := -I$(MACOS_LIBCXX)$(if $(CXXFLAGS), $(CXXFLAGS))
export OPENCV_CLANG_ARGS := -I$(MACOS_LIBCXX)$(if $(OPENCV_CLANG_ARGS), $(OPENCV_CLANG_ARGS))
ifneq ($(wildcard /Library/Developer/CommandLineTools/usr/lib/libclang.dylib),)
export LIBCLANG_PATH ?= /Library/Developer/CommandLineTools/usr/lib
endif
endif
endif

.DEFAULT_GOAL := help
.PHONY: $(TARGETS)

help: ## Show this help
	@echo "Usage: make TARGET [SEQUENCES] [VAR=value ...]"
	@echo
	@awk 'BEGIN { FS = ":.*## " } /^[a-z-]+:.*## / { printf "  \033[1m%-12s\033[0m %s\n", $$1, $$2 }' $(MAKEFILE_LIST)
	@echo
	@echo "SEQUENCES: numbers (1 2 3), ranges (4-7), names (seq04) or scored | labeled | unlabeled | all."
	@echo "Without them, bench/report use SEQS, view uses SEQ and submit tracks seq11-seq20."
	@echo
	@echo "Variables (current value):"
	@printf "  %-12s %-28s %s\n" \
		SEQS "$(SEQS)" "default sequences for bench and report" \
		SEQ "$(SEQ)" "default sequence for view" \
		OUT "$(OUT)" "tracker outputs, OUT/SEQ/..." \
		DATA "$(DATA)" "recordings and references" \
		VERBOSE "$(VERBOSE)" "1 streams the full tracker output instead of the progress line" \
		SUBMIT_OUT "$(SUBMIT_OUT)" "tracker outputs for 'make submit'" \
		TEAM_NAME "$$TEAM_NAME" "team name used for the Task 1 ZIP" \
		SUBMISSION "$$SUBMISSION" "override the Task 1 ZIP path" \
		FROM "$(FROM)" "package these outputs instead of tracking, e.g. results/ensemble"
	@echo
	@echo "Examples: make bench | make bench 1 2 3 | make view 3 | make submit TEAM_NAME=MyTeam"

build: ## Build the tracker and scorer (release)
	$(CARGO) build $(CARGO_FLAGS)

build-score: ## Build only the scorer (no OpenCV needed)
	@$(CARGO) build $(CARGO_FLAGS) --no-default-features --bin score

build-view: ## Build the 3D viewer
	@$(CARGO) build $(CARGO_FLAGS) $(VIEW_FEATURES) --bin view

bench: build ## Track and score seq01–seq09 by default
	@TRACK=$(TRACK) SCORE=$(SCORE) TRACK_FLAGS= VERBOSE=$(VERBOSE) \
		scripts/bench.sh "$(OUT)" "$(DATA)" $(SEQ_LIST)

bench-all: ## Same as bench for all 20 recordings (unlabeled ones get runtime only)
	@$(MAKE) --no-print-directory bench SEQS=all

report: build-score ## Print the table for existing outputs in OUT, without re-running
	@scripts/bench_report.sh $(OUT) $(DATA) $(SEQ_LIST)

view: build-view ## Open the 3D viewer: `make view 3`, `make view 1 2 3` (tracks first if needed)
	@missing="$(strip $(VIEW_MISSING))"; \
	if [[ -n $$missing ]]; then \
		echo "No tracker output in $(OUT) for $$missing yet, tracking first."; \
		$(MAKE) --no-print-directory bench SEQS="$$missing" || exit 1; \
		echo; \
	fi
	@pids=""; trap 'kill $$pids 2>/dev/null' INT TERM; \
	for s in $(VIEW_SEQS); do \
		echo "Viewer: $(OUT)/$$s"; \
		$(VIEW) $(OUT)/$$s $(DATA)/$$s & pids="$$pids $$!"; \
	done; \
	status=0; for p in $$pids; do wait $$p || status=$$?; done; exit $$status

submit: ## The deliverable: track seq11-20, check them against the rules, zip them
	@if [[ -z $$SUBMISSION ]]; then \
		echo 'Set TEAM_NAME or specify SUBMISSION=path/to/submission_task1_TEAM_NAME.zip.' >&2; \
		exit 2; \
	fi
ifeq ($(FROM),)
	@$(MAKE) --no-print-directory bench SEQS="$(SUBMIT_SEQS)" OUT="$(SUBMIT_OUT)"
	@echo
endif
	@echo "Checking $(SUBMIT_FROM) against timestamps.csv for $(TASK1_SEQS)"
	@scripts/package_submission.sh "$(SUBMIT_FROM)" "$(DATA)" "$$SUBMISSION"

results: submit ## Same as submit

test: ## Run the Rust tests
	$(CARGO) test $(CARGO_FLAGS)

seqs: ## List the recordings in DATA
	@echo "labeled:   $(LABELED_SEQS)"
	@echo "unlabeled: $(UNLABELED_SEQS)"
