# EMAS 2900 on the vme emulator.  See README.md.
#   make          build the emulator, the compilers and a formatted system disc (build/system)
#   make run      boot it and type commands at it (Ctrl-C stops); make run OPS=file takes them from a file
#   make test     compile and run the test programs on it
#   make s        build the S-series (SCU1/DCU1) system (build/system-s); make run-s boots it; make test-s tests it
#   make check    the emulator's own unit tests
#   make clean    remove everything built

all:
	tools/build_system.sh

build/system/vol.img:
	tools/build_system.sh

run: build/system/vol.img
	tools/run_system.sh $(OPS)

test: build/system/vol.img
	tools/imptest.py

check:
	$(MAKE) -C emulator check

clean:
	rm -rf build compiler/imp80c compiler/*.o emulator/build emulator/vme emulator/mmu_tlb_test \
	    emulator/decode_conformance emulator/cpu_confidence_test emulator/scu1_test emulator/tests/cpu_confidence_test.img
	find . -name __pycache__ -exec rm -rf {} +

s: build/system/vol.img
	tools/build_s.sh

run-s:
	tools/run_s.sh 100000000000 $(OPS)

test-s:
	IMPTEST_S=1 tools/imptest.py

.PHONY: all run test check clean s run-s test-s
