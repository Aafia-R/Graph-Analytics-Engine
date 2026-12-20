# Graph Analytics & Network Optimization Engine
# Builds with: -std=c++17 -O2 -Wall -Wextra

CXX      ?= g++
CXXFLAGS := -std=c++17 -O2 -Wall -Wextra
INCLUDES := -Iinclude

# Add .exe on Windows (MinGW / MSYS2)
ifeq ($(OS),Windows_NT)
    EXE := .exe
    RM  := del /Q
    PY  ?= python
else
    EXE :=
    RM  := rm -f
    PY  ?= python3
endif

MAIN_BIN := graph_engine$(EXE)
TEST_BIN := unit_tests$(EXE)
HEADERS  := $(wildcard include/*.hpp)

.PHONY: all test run demo astar benchmark benchmark-quick plots clean

all: $(MAIN_BIN)

$(MAIN_BIN): src/main.cpp $(HEADERS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) $< -o $@

$(TEST_BIN): src/unit_tests.cpp $(HEADERS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) $< -o $@

test: $(TEST_BIN)
	./$(TEST_BIN)

run: $(MAIN_BIN)
	./$(MAIN_BIN)

demo: $(MAIN_BIN)
	./$(MAIN_BIN) --demo

astar: $(MAIN_BIN)
	./$(MAIN_BIN) --astar

benchmark: $(MAIN_BIN)
	./$(MAIN_BIN) --benchmark

benchmark-quick: $(MAIN_BIN)
	./$(MAIN_BIN) --benchmark-quick

plots:
	$(PY) report/plot_benchmarks.py

clean:
	$(RM) $(MAIN_BIN) $(TEST_BIN)
