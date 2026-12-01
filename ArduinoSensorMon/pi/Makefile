CC = gcc
CFLAGS = -std=gnu11 -Wall -Wextra -Werror -O2 -pthread
LDLIBS = -lwiringPi -pthread -lrt -lm

TARGET = ardupi-trixie
OBJS = ardupi.o requests.o

.PHONY: all clean

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CC) $(LDFLAGS) -o $@ $^ $(LDLIBS)

ardupi.o: ardupi.c requests.h
requests.o: requests.c requests.h

clean:
	$(RM) $(OBJS) $(TARGET)

.PHONY: test
test:
	python3 tests/test_get_response.py
	python3 tests/test_interrupt_handling.py
	python3 tests/test_protocol_decode.py
	python3 tests/test_join_path.py
	python3 tests/test_logging.py
	python3 tests/test_persistent_counters.py
	python3 tests/test_counter_arithmetic.py
	python3 tests/test_request_queue.py
	python3 tests/test_initialization.py
	python3 tests/test_environment_scheduler.py
	python3 tests/test_outbound_i2c.py
	python3 tests/test_sensor_configuration.py
	python3 tests/test_record_formatting.py
