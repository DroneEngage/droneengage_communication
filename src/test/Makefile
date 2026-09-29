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
CAP_SOURCES = $(SRCDIR)/de_broker/de_capability_registry.cpp \
              $(SRCDIR)/de_common/de_databus/cap_schema.cpp
SV_CORE_TEST_SOURCES = test_sv_core.cpp
SV_PKG_TEST_SOURCES = test_sv_package.cpp
CAP_TEST_SOURCES = test_cap_registry.cpp

# Object files
SV_OBJECTS = sv_package_model.o sv_core.o
SV_PKG_OBJECTS = sv_package_model_io.o sv_package_io.o sv_action_bridge.o
CAP_OBJECTS = de_capability_registry.o cap_schema.o
SV_CORE_TEST_OBJECTS = test_sv_core.o
SV_PKG_TEST_OBJECTS = test_sv_package.o
CAP_TEST_OBJECTS = test_cap_registry.o

# Target executables
SV_CORE_TARGET = test_sv_core
SV_PKG_TARGET = test_sv_package
CAP_TARGET = test_cap_registry

.PHONY: all sv-core sv-package cap-registry run-sv-core run-sv-package run-cap-registry clean help

all: sv-core sv-package cap-registry

sv-core: $(SV_CORE_TARGET)

sv-package: $(SV_PKG_TARGET)

cap-registry: $(CAP_TARGET)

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

$(CAP_TARGET): $(CAP_OBJECTS) $(CAP_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

$(CAP_OBJECTS): $(CAP_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(CAP_SOURCES)

$(CAP_TEST_OBJECTS): $(CAP_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(CAP_TEST_SOURCES)

run-sv-core: $(SV_CORE_TARGET)
	./$(SV_CORE_TARGET)

run-sv-package: $(SV_PKG_TARGET)
	./$(SV_PKG_TARGET)

run-cap-registry: $(CAP_TARGET)
	./$(CAP_TARGET)

test: sv-core sv-package cap-registry
	./$(SV_CORE_TARGET)
	./$(SV_PKG_TARGET)
	./$(CAP_TARGET)

run: test

clean:
	rm -f $(SV_OBJECTS) $(SV_PKG_OBJECTS) $(CAP_OBJECTS) $(SV_CORE_TEST_OBJECTS) $(SV_PKG_TEST_OBJECTS) $(CAP_TEST_OBJECTS) $(SV_CORE_TARGET) $(SV_PKG_TARGET) $(CAP_TARGET)

help:
	@echo "Available targets:"
	@echo "  all            - Build all test executables"
	@echo "  sv-core        - Build the supervisor core test"
	@echo "  sv-package     - Build the package IO + action bridge test"
	@echo "  cap-registry   - Build the capability registry test (P3-02)"
	@echo "  run-sv-core    - Build and run the supervisor core test"
	@echo "  run-sv-package - Build and run the package IO test"
	@echo "  run-cap-registry - Build and run the capability registry test"
	@echo "  test           - Build and run all tests"
	@echo "  clean          - Remove built files"
	@echo "  help           - Show this help message"
