# STM32F103 build and flash entry point.
#
# The C sources are not stored in this repository. `fetch` clones the XBOT fork
# at the pinned commit into ./xbot-fork, which is ignored by git. Flashing a
# frozen release needs no source and no network.

FORK_URL    ?= https://github.com/fobaty/hoverboard-firmware-hack-FOC.git
FORK_BRANCH ?= xbot
FORK_COMMIT ?= a6dda9c30069464b45e395063eb1a5add0e3d624
TREE        := xbot-fork
VARIANT     ?= VARIANT_USART
RELEASE_BIN ?= ../../releases/stm32f103/v0.03/hover-v0.03.bin

.DEFAULT_GOAL := build

.PHONY: fetch update build flash flash-release clean distclean

# Clone once at the pinned commit. No network is used when the tree exists.
fetch:
	@if [ ! -d $(TREE)/.git ]; then \
	  git clone --branch $(FORK_BRANCH) $(FORK_URL) $(TREE); \
	fi
	@git -C $(TREE) checkout --quiet $(FORK_COMMIT) || { \
	  echo "$(TREE): pinned commit is missing; run 'make update'" >&2; \
	  exit 1; \
	}
	@echo "STM32 tree: $$(git -C $(TREE) rev-parse --short HEAD)"

# Fetch the fork branch and move the clone to the pinned commit.
update:
	@if [ ! -d $(TREE)/.git ]; then \
	  git clone --branch $(FORK_BRANCH) $(FORK_URL) $(TREE); \
	fi
	git -C $(TREE) fetch origin $(FORK_BRANCH)
	git -C $(TREE) checkout $(FORK_COMMIT)

build: fetch
	$(MAKE) -C $(TREE) -e VARIANT=$(VARIANT)

flash: fetch
	$(MAKE) -C $(TREE) -e VARIANT=$(VARIANT) flash

# Write the frozen image; no source tree is required.
flash-release:
	@test -f $(RELEASE_BIN) || { echo "missing $(RELEASE_BIN)" >&2; exit 1; }
	st-flash --reset write $(RELEASE_BIN) 0x8000000

clean:
	@if [ -d $(TREE) ]; then $(MAKE) -C $(TREE) clean; fi

distclean:
	rm -rf $(TREE)
