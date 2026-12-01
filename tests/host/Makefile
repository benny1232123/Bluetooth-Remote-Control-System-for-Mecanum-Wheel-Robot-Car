# Host-side tests for the HAL-free logic layer (no cross compiler needed).
#
#   make -C tests/host        # build and run
#   make test                 # same, from the repository root

# GNU make predefines CC=cc, which MinGW does not ship as an alias.
ifeq ($(origin CC),default)
CC := gcc
endif

CFLAGS  ?= -std=c99 -Wall -Wextra -O2
LOGIC   := ../../logic

SRC := test_main.c \
       $(LOGIC)/mecanum.c \
       $(LOGIC)/bt_cmd.c \
       $(LOGIC)/servo_slew.c \
       $(LOGIC)/link_monitor.c \
       $(LOGIC)/wit_frame.c \
       $(LOGIC)/qr_frame.c \
       $(LOGIC)/pid.c \
       $(LOGIC)/odometry.c
HDR := $(wildcard $(LOGIC)/*.h)

ifeq ($(OS),Windows_NT)
EXE := .exe
endif

.PHONY: all run clean

all: run

run: tests$(EXE)
	./tests$(EXE)

tests$(EXE): $(SRC) $(HDR)
	$(CC) $(CFLAGS) -I$(LOGIC) $(SRC) -o tests$(EXE) -lm

clean:
	rm -f tests tests.exe
