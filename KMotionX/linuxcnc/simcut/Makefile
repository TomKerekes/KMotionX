# kmotion_simcut: KMotionCNC's material removal engine (SimCut.cpp) as a Python module, for the Stock
# in a LinuxCNC preview (kmotion_stock.py).  See README.md.
#
#   make           kmotion_simcut.<python tag>.so here, from simcut_module.cc and the engine in
#                  ../../../PC VC Examples/KMotionCNC (copied to build/ first: SimCut.cpp includes
#                  "stdafx.h", which must find this folder's stand-in and not KMotionCNC's)
#   make check     imports the module and cuts a slot (check.py), then every one of check_machine.py,
#                  check_poses.py, check_follow.py and check_kinscan.py that is here.  None of them needs
#                  LinuxCNC: numpy and, for the poses and the follower, the engine
#   make check-machine  the machine model (kmotion_machine.py) against frozen formulas of LinuxCNC's
#                  kinematics modules, numbers a running LinuxCNC gave, and wrong models it must catch
#   make check-poses    from the preview's record to the poses, and the shapes the engine cuts with them
#   make check-follow   the follower of a run, replayed on a run a real LinuxCNC made
#   make check-kinscan  the kinematics read from the text of ini and HAL files
#   make check-modules  the machine model against LinuxCNC's own kinematics modules, compiled unchanged from
#                  LINUXCNC_SRC (default ~/linuxcnc-master/src, a built tree) into tests/kins/build; skips
#                  when there is no gcc or no such tree.  Not part of make check
#   make check-feed stock-demo.ngc through LinuxCNC's interpreter and kmotion_stock into the engine
#   make check-ui   the gmoccapy buttons and the Create tool dialog with stand-ins (needs a display), and the
#                  executed path drawn in an offscreen GL context (Mesa's EGL, software rendering)
#   make clean
KMOTIONX_DIR ?= $(abspath $(CURDIR)/../../..)
ENGINE_DIR := $(KMOTIONX_DIR)/PC VC Examples/KMotionCNC
EMPTY :=
SPACE := $(EMPTY) $(EMPTY)
ENGINE_DEP := $(subst $(SPACE),\$(SPACE),$(ENGINE_DIR))

CXX ?= g++
OPT ?= -O2
CXXFLAGS ?= $(OPT) -std=gnu++17 -Wall -Wno-unknown-pragmas -fPIC -fvisibility=hidden -pthread
PY_INC := $(shell python3 -m pybind11 --includes)
EXT := $(shell python3-config --extension-suffix)
MODULE := kmotion_simcut$(EXT)

all: $(MODULE)

build/SimCut.cpp: $(ENGINE_DEP)/SimCut.cpp
	mkdir -p build
	cp "$(ENGINE_DIR)/SimCut.cpp" "$(ENGINE_DIR)/SimCut.h" "$(ENGINE_DIR)/SimCutPort.h" build/
build/SimCut.h build/SimCutPort.h: build/SimCut.cpp
	@test -f $@ || cp "$(ENGINE_DIR)/$(notdir $@)" build/
build/SimCut.o: build/SimCut.cpp build/SimCut.h build/SimCutPort.h stdafx.h $(ENGINE_DEP)/SimCut.h $(ENGINE_DEP)/SimCutPort.h
	cp "$(ENGINE_DIR)/SimCut.h" "$(ENGINE_DIR)/SimCutPort.h" build/
	$(CXX) $(CXXFLAGS) -D_FILE_OFFSET_BITS=64 -I$(CURDIR) -c -o $@ build/SimCut.cpp
build/simcut_module.o: simcut_module.cc build/SimCut.h
	$(CXX) $(CXXFLAGS) $(PY_INC) -Ibuild -c -o $@ simcut_module.cc
$(MODULE): build/simcut_module.o build/SimCut.o
	$(CXX) -shared -pthread -o $@ $^

# the checks that need no LinuxCNC; make check runs check.py and those of the others that are here
MORE_CHECKS := $(wildcard check_machine.py check_poses.py check_follow.py check_kinscan.py)
check: $(MODULE)
	python3 check.py
	@set -e; for f in $(MORE_CHECKS); do echo "python3 $$f"; python3 $$f; done
check-machine:
	python3 check_machine.py
check-poses: $(MODULE)
	python3 check_poses.py
check-follow: $(MODULE)
	python3 check_follow.py
check-kinscan:
	python3 check_kinscan.py
check-modules:
	python3 tests/kins/check_modules.py
# the dome demos of the head machines (demos/dome-holes-*.ngc) through the modules check-modules builds
check-domes:
	python3 tests/check_domes.py

LINUXCNC_DIR ?= $(HOME)/linuxcnc-dev
check-feed: $(MODULE)
	LINUXCNC_DIR=$(LINUXCNC_DIR) python3 check_feed.py
check-ui: $(MODULE)
	LINUXCNC_DIR=$(LINUXCNC_DIR) python3 check_ui.py

clean:
	rm -rf build $(MODULE) __pycache__ tests/__pycache__ tests/kins/__pycache__ tests/kins/build

.PHONY: all check check-machine check-poses check-follow check-kinscan check-modules check-feed check-ui clean
