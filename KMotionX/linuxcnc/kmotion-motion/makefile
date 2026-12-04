# kmotion-motion: LinuxCNC's motion module as a userspace process (see ../README.md).
# Builds against a LinuxCNC source tree (run-in-place build): headers from its src/ and
# include/, libraries from its lib/. Point LINUXCNC_DIR at it.
LINUXCNC_DIR ?= $(HOME)/linuxcnc-dev
CXX ?= g++
CC ?= gcc
OPT ?= -g -O2

INC = -I$(LINUXCNC_DIR)/src -I$(LINUXCNC_DIR)/include -I$(LINUXCNC_DIR)/src/emc \
      -I$(LINUXCNC_DIR)/src/emc/motion -I$(LINUXCNC_DIR)/src/rtapi
DEFS = -DULAPI
LDFLAGS += -L$(LINUXCNC_DIR)/lib -Wl,-rpath,$(LINUXCNC_DIR)/lib
# liblinuxcnc.a (the NML message classes), libtooldata and libposemath are for kmotion-pccomm,
# which talks to task as the linuxcnc Python module does
LIBS = -llinuxcnchal $(LINUXCNC_DIR)/lib/liblinuxcnc.a -lnml -ltooldata -llinuxcncini -lposemath -lm -lpthread

# motion's error ring buffer helpers come from LinuxCNC's tree; its libraries don't export them
LCNC_C_SRCS = $(LINUXCNC_DIR)/src/emc/motion/emcmotutil.c \
              $(LINUXCNC_DIR)/src/emc/motion/dbuf.c \
              $(LINUXCNC_DIR)/src/emc/motion/stashf.c

OBJS = build/kmotion-motion.o build/kmotion-backend.o build/kmotion-pccomm.o $(patsubst %.c,build/%.o,$(notdir $(LCNC_C_SRCS)))

# the KMotion side: KMotionX's headers and libraries (this file lives inside the KMotionX tree)
KMOTIONX_DIR ?= $(abspath $(CURDIR)/../../..)
KM_INC = -I$(KMOTIONX_DIR)/KMotionDLL -I$(KMOTIONX_DIR)/GCodeInterpreter -I$(KMOTIONX_DIR)/KMotionX/include \
         -I$(KMOTIONX_DIR)/DSP_KFLOP -I/usr/include/libftdi1
KM_DEFS = -D_KMOTIONX -DLIB_FTDI
KM_LIBS = -L$(KMOTIONX_DIR)/bin -Wl,-rpath,$(KMOTIONX_DIR)/bin -lGCodeInterpreter -lKMotion -lKMotionX

all: kmotion-motion kmotion-mcode

kmotion-motion: $(OBJS)
	$(CXX) -o $@ $(OBJS) $(LDFLAGS) -rdynamic $(LIBS) $(KM_LIBS)     # -rdynamic: names in the crash handler's backtrace

build/kmotion-motion.o: kmotion-motion.cc kmotion-backend.h kmotion-pccomm.h kmotion-joglimit.h | build
	$(CXX) $(OPT) $(DEFS) $(INC) -MMD -MP -Wall -Wextra -c -o $@ $<

# the board's commands to the PC: LinuxCNC's NML on one side, PC-DSP.h's codes on the other
build/kmotion-pccomm.o: kmotion-pccomm.cc kmotion-pccomm.h kmotion-backend.h | build
	$(CXX) $(OPT) -std=c++20 $(DEFS) $(INC) -I$(KMOTIONX_DIR)/DSP_KFLOP -MMD -MP -Wall -Wextra -Wno-unused-parameter -c -o $@ $<

build/kmotion-backend.o: kmotion-backend.cc kmotion-backend.h | build
	$(CXX) $(OPT) -std=c++20 $(KM_DEFS) $(KM_INC) -MMD -MP -Wall -Wno-unknown-pragmas -Wno-overloaded-virtual -c -o $@ $<

# the helper a config's M100-M199 wrappers run (see kmotion-mcode.c)
kmotion-mcode: kmotion-mcode.c
	$(CC) $(OPT) -Wall -Wextra -o $@ $<

build/%.o: $(LINUXCNC_DIR)/src/emc/motion/%.c | build
	$(CC) $(OPT) $(DEFS) $(INC) -std=gnu11 -c -o $@ $<

build:
	mkdir -p build

clean:
	rm -rf build kmotion-motion kmotion-mcode

.PHONY: all clean

# board-less check of the KMotion backend: the test program's moves through the planner
test: build/backend-test
	./build/backend-test program 2>/dev/null | tail -14
	./build/backend-test arcs 2>/dev/null | tail -16
	./build/backend-test abort 2>/dev/null | tail -14
	./build/backend-test order 2>/dev/null | tail -24
	./build/backend-test joglimit 2>/dev/null | tail -24
	./build/backend-test measure 2>/dev/null | tail -12
	./build/backend-test tap 2>/dev/null | tail -8
	./build/backend-test thread 2>/dev/null | tail -8
	./build/backend-test curve 2>/dev/null | tail -22
	KM_3LINK=1 ./build/backend-test curve 2>/dev/null | tail -22
	./build/backend-test zigzag 2>/dev/null | tail -12

build/backend-test: backend-test.cc build/kmotion-backend.o kmotion-backend.h kmotion-joglimit.h | build
	$(CXX) $(OPT) -std=c++20 $(KM_DEFS) -I. $(KM_INC) -Wno-unknown-pragmas -Wno-overloaded-virtual -o $@ backend-test.cc build/kmotion-backend.o $(KM_LIBS) -lpthread

.PHONY: test

# the 3 Link robot's servo zero offsets from one measured pose (see the source)
kins3link-offsets: kins3link-offsets.cc
	$(CXX) $(OPT) -std=c++20 $(KM_DEFS) $(KM_INC) -Wno-unknown-pragmas -Wno-overloaded-virtual -o $@ $< $(KM_LIBS) -lpthread

# the headers each object was compiled against (-MMD): a change in KMotionX's CoordMotion.h or
# LinuxCNC's headers rebuilds what uses them (without it a class that grew was read at old offsets)
-include $(wildcard build/*.d)
