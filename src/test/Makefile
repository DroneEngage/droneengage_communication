# Makefile for de_comm standalone tests (no de_comm objects, pure logic only)

CXX = g++
CXXFLAGS = -std=c++17 -Wall -Wextra -O2 -g
INCLUDES = -I..
SRCDIR = ..
TESTDIR = .

# Source files
SV_SOURCES = $(SRCDIR)/de_mission_supervisor/sv_package_model.cpp \
             $(SRCDIR)/de_mission_supervisor/sv_core.cpp
SV_CORE_TEST_SOURCES = test_sv_core.cpp

# Object files
SV_OBJECTS = sv_package_model.o sv_core.o
SV_CORE_TEST_OBJECTS = test_sv_core.o

# Target executables
SV_CORE_TARGET = test_sv_core

.PHONY: all sv-core run-sv-core clean help

all: sv-core

sv-core: $(SV_CORE_TARGET)

$(SV_CORE_TARGET): $(SV_OBJECTS) $(SV_CORE_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

$(SV_OBJECTS): $(SV_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(SV_SOURCES)

$(SV_CORE_TEST_OBJECTS): $(SV_CORE_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(SV_CORE_TEST_SOURCES)

run-sv-core: $(SV_CORE_TARGET)
	./$(SV_CORE_TARGET)

test: sv-core
	./$(SV_CORE_TARGET)

run: test

clean:
	rm -f $(SV_OBJECTS) $(SV_CORE_TEST_OBJECTS) $(SV_CORE_TARGET)

help:
	@echo "Available targets:"
	@echo "  all          - Build all test executables"
	@echo "  sv-core      - Build the supervisor core test"
	@echo "  run-sv-core  - Build and run the supervisor core test"
	@echo "  test         - Same as run-sv-core"
	@echo "  clean        - Remove built files"
	@echo "  help         - Show this help message"
