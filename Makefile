CFLAGS ?= -O2 -g
CFLAGS += -std=c11 -Wall -Wextra $(shell pkg-config --cflags gtk+-3.0)
LDLIBS += $(shell pkg-config --libs gtk+-3.0) -lm

CORE := src/kinematics.c src/motor.c src/trace.c src/document.c src/linkage.c src/json.c \
	src/length_text.c
HEADERS := src/kinematics.h src/motor.h src/trace.h src/document.h src/linkage.h src/json.h \
	src/length_text.h

build/linkage-view: src/main.c $(CORE) $(HEADERS)
	@mkdir -p build
	$(CC) $(CFLAGS) -o $@ src/main.c $(CORE) $(LDLIBS)

build/test-kinematics: tests/test_kinematics.c $(CORE) $(HEADERS)
	@mkdir -p build
	$(CC) $(CFLAGS) -Isrc -o $@ tests/test_kinematics.c $(CORE) $(LDLIBS)

.PHONY: run test clean
run: build/linkage-view
	./build/linkage-view

test: build/test-kinematics
	./build/test-kinematics

clean:
	rm -rf build
