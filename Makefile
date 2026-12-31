POR     ?= por
CC      ?= gcc
PYTHON  ?= python3
CFLAGS  ?= -std=c11 -Wall -Wextra -Werror -O2 -g
LDFLAGS ?= -lm

BRIDGE_SRC := native/pooria_hw_bridge.c
BRIDGE_BIN := pooria-hw-bridge
TEST_C_BIN := test_bridge_unit
POORIA_SOURCES := $(wildcard src/*.por examples/*.por tests/*.por integration/lib/*.por)
POR_TESTS := $(wildcard tests/*_test.por)

.PHONY: all bridge test-c test-c-asan check examples test-por test-integration test-runtime validate fmt-check lint test clean

all: bridge

bridge: $(BRIDGE_SRC)
	$(CC) $(CFLAGS) -o $(BRIDGE_BIN) $(BRIDGE_SRC) $(LDFLAGS)

test-c: $(BRIDGE_SRC) tests/test_bridge_unit.c
	$(CC) $(CFLAGS) -o $(TEST_C_BIN) tests/test_bridge_unit.c $(LDFLAGS)
	./$(TEST_C_BIN)

test-c-asan: $(BRIDGE_SRC) tests/test_bridge_unit.c
	$(CC) -std=c11 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer \
		-o $(TEST_C_BIN)_asan tests/test_bridge_unit.c $(LDFLAGS) -fsanitize=address,undefined
	ASAN_OPTIONS=detect_leaks=1 UBSAN_OPTIONS=print_stacktrace=1 ./$(TEST_C_BIN)_asan

check:
	@for f in $(POORIA_SOURCES); do \
		$(POR) check "$$f" || exit 1; \
	done

examples:
	$(POR) run examples/01_led_control.por
	$(POR) run examples/02_sensor_reading.por
	$(POR) run examples/03_educational_robot.por
	$(POR) run examples/04_robotic_arm_sim.por
	$(POR) run examples/06_iot_mqtt_telemetry.por

test-por:
	$(POR) test $(POR_TESTS)

test-integration: bridge
	POR_BIN="$(POR)" BRIDGE_BIN="$(CURDIR)/$(BRIDGE_BIN)" $(PYTHON) tests/integration_bridge.py

validate:
	$(POR) validate pooria.json

fmt-check:
	$(POR) fmt --check $(POORIA_SOURCES)

lint:
	$(POR) lint $(POORIA_SOURCES)

test: bridge test-c check test-por examples test-integration validate

clean:
	rm -rf $(BRIDGE_BIN) $(TEST_C_BIN) $(TEST_C_BIN)_asan build dist *.pbc *.ppkg *.ppkg.sha256
