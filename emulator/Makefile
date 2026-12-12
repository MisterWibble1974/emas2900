#!/bin/bash
# Build the basic emulator
CC = gcc
CFLAGS = -Wall -Wextra -O2 -Isrc/include
LDFLAGS = -lm -lncurses

SRC_DIR = src
OBJ_DIR = build

SOURCES = $(wildcard $(SRC_DIR)/*.c) $(wildcard $(SRC_DIR)/*/*.c)
SOURCES := $(filter-out $(SRC_DIR)/phase%.c,$(SOURCES))
OBJECTS = $(SOURCES:$(SRC_DIR)/%.c=$(OBJ_DIR)/%.o)
DEPS = $(OBJECTS:.o=.d)
TARGET = vme

$(TARGET): $(OBJECTS)
	$(CC) $(CFLAGS) -o $@ $^ $(LDFLAGS)

$(OBJ_DIR)/%.o: $(SRC_DIR)/%.c $(wildcard $(SRC_DIR)/*.h $(SRC_DIR)/*/*.h)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -MMD -MP -c -o $@ $<

$(OBJ_DIR):
	mkdir -p $(OBJ_DIR)

-include $(DEPS)

# Unit tests. The test binary links every subsystem except main.c, so it gets
# its own main() and its exit status is meaningful.
TEST_TARGET = mmu_tlb_test
# main.c also owns the --init globals and boot helpers the ftx callbacks use, so
# the test binaries link it with main() renamed; each test supplies its own main().
TEST_OBJECTS = $(filter-out $(OBJ_DIR)/main.o,$(OBJECTS)) $(OBJ_DIR)/test_main.o

$(OBJ_DIR)/test_main.o: $(SRC_DIR)/main.c | $(OBJ_DIR)
	$(CC) $(CFLAGS) -Dmain=vme_main_unused -c -o $@ $<
CONF_TARGET = decode_conformance
CPU_CONF_TARGET = cpu_confidence_test
SCU1_TEST_TARGET = scu1_test

$(TEST_TARGET): tests/mmu_tlb_test.c $(TEST_OBJECTS)
	$(CC) $(CFLAGS) -o $@ $^ $(LDFLAGS)

$(CONF_TARGET): tests/decode_conformance.c $(TEST_OBJECTS)
	$(CC) $(CFLAGS) -o $@ $^ $(LDFLAGS)

$(CPU_CONF_TARGET): tests/cpu_confidence_runner.c $(TEST_OBJECTS)
	$(CC) $(CFLAGS) -o $@ $^ $(LDFLAGS)

$(SCU1_TEST_TARGET): tests/scu1_test.c $(TEST_OBJECTS)
	$(CC) $(CFLAGS) -o $@ $^ $(LDFLAGS)

# The CPU confidence program, assembled from its SFL source.  The runner loads
# this path directly, so the file name is part of the contract.
cpu_confidence_test.img: tests/cpu_confidence_test.img
.PHONY: cpu_confidence_test.img
# Assembled by tools/emas_asm.py -- the same encoder the end-to-end and
# conformance suites use.  It emits a word dict keyed by byte address; sorted,
# that is the flat 32-bit hex stream --run consumes.
tests/cpu_confidence_test.img: tests/cpu_confidence_test.sfl tools/emas_asm.py
	python3 -c "import sys; sys.path.insert(0,'tools'); import emas_asm; w,s,d,e=emas_asm.assemble(sys.argv[1]); sys.exit('cpu_confidence_test.sfl did not assemble: %r %r'%(d,e)) if (d or e) else open(sys.argv[2],'w').write('\n'.join(emas_asm.image_tokens(w))+'\n')" $< $@

export EMAS_ROOT ?= $(abspath ..)

check: $(TEST_TARGET) $(CONF_TARGET) $(CPU_CONF_TARGET) $(SCU1_TEST_TARGET) $(TARGET) cpu_confidence_test.img
	./$(TEST_TARGET)
	./$(SCU1_TEST_TARGET)
	python3 tools/emas_conformance.py | ./$(CONF_TARGET)
	python3 tests/e2e_run_test.py
	python3 tests/emas_jcc_test.py
	python3 tests/cpu_confidence_sfl.py
	./cpu_confidence_test 2000 0

run: $(TARGET)
	./$(TARGET)

test: $(TARGET)
	./$(TARGET)

clean:
	rm -rf $(OBJ_DIR) $(TARGET) $(TEST_TARGET) $(CONF_TARGET) $(CPU_CONF_TARGET) $(SCU1_TEST_TARGET) foot_rom.bin sysgen.img empty_vol.img dev_disk.img dev_disk_multi.img *_category.cat ftx_screen.log tests/cpu_confidence_test.img

.PHONY: run test clean check

# Debug build
debug: CFLAGS += -g -O0
debug: $(TARGET)

# Valgrind check
valgrind: $(TARGET)
	valgrind --leak-check=full --error-exitcode=99 ./$(TARGET)

# Convenient: a normal build back after check-sanitize cleaned the tree.
sanitize-clean:
	$(MAKE) clean

# Run the unit and execution checks with AddressSanitizer and UndefinedBehaviorSanitizer
check-sanitize: clean
	$(MAKE) CC="gcc -fsanitize=address,undefined -g -O0" check
