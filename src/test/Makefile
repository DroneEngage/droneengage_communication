# Makefile for de_comm standalone tests (no de_comm objects, pure logic only)

CXX = g++
CXXFLAGS = -std=c++17 -Wall -Wextra -O2 -g
INCLUDES = -I..
SRCDIR = ..
TESTDIR = .

# Source files
SV_SOURCES = $(SRCDIR)/de_mission_supervisor/sv_package_model.cpp \
             $(SRCDIR)/de_mission_supervisor/sv_core.cpp
SV_PKG_SOURCES = $(SRCDIR)/de_mission_supervisor/sv_package_model.cpp \
                 $(SRCDIR)/de_mission_supervisor/sv_package_io.cpp \
                 $(SRCDIR)/de_mission_supervisor/sv_action_bridge.cpp
SV_CORE_TEST_SOURCES = test_sv_core.cpp
SV_PKG_TEST_SOURCES = test_sv_package.cpp

# Object files
SV_OBJECTS = sv_package_model.o sv_core.o
SV_PKG_OBJECTS = sv_package_model_io.o sv_package_io.o sv_action_bridge.o
SV_CORE_TEST_OBJECTS = test_sv_core.o
SV_PKG_TEST_OBJECTS = test_sv_package.o

# Target executables
SV_CORE_TARGET = test_sv_core
SV_PKG_TARGET = test_sv_package

.PHONY: all sv-core sv-package run-sv-core run-sv-package clean help

all: sv-core sv-package

sv-core: $(SV_CORE_TARGET)

sv-package: $(SV_PKG_TARGET)

$(SV_CORE_TARGET): $(SV_OBJECTS) $(SV_CORE_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

$(SV_PKG_TARGET): $(SV_PKG_OBJECTS) $(SV_PKG_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^ -lcrypto

$(SV_OBJECTS): $(SV_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(SV_SOURCES)

$(SV_PKG_OBJECTS): $(SV_PKG_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(SV_PKG_SOURCES) && \
	mv sv_package_model.o sv_package_model_io.o

$(SV_CORE_TEST_OBJECTS): $(SV_CORE_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(SV_CORE_TEST_SOURCES)

$(SV_PKG_TEST_OBJECTS): $(SV_PKG_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(SV_PKG_TEST_SOURCES)

run-sv-core: $(SV_CORE_TARGET)
	./$(SV_CORE_TARGET)

run-sv-package: $(SV_PKG_TARGET)
	./$(SV_PKG_TARGET)

test: sv-core sv-package
	./$(SV_CORE_TARGET)
	./$(SV_PKG_TARGET)

run: test

clean:
	rm -f $(SV_OBJECTS) $(SV_PKG_OBJECTS) $(SV_CORE_TEST_OBJECTS) $(SV_PKG_TEST_OBJECTS) $(SV_CORE_TARGET) $(SV_PKG_TARGET)

help:
	@echo "Available targets:"
	@echo "  all            - Build all test executables"
	@echo "  sv-core        - Build the supervisor core test"
	@echo "  sv-package     - Build the package IO + action bridge test"
	@echo "  run-sv-core    - Build and run the supervisor core test"
	@echo "  run-sv-package - Build and run the package IO test"
	@echo "  test           - Build and run all tests"
	@echo "  clean          - Remove built files"
	@echo "  help           - Show this help message"
