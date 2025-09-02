# Makefile for Drift Physics Simulation
# Cross-platform build configuration

# Compiler selection (auto-detect or override)
CXX ?= g++

# Compiler flags
CXXFLAGS = -std=c++11 -I./include -Wall -Wextra
OPTIMFLAGS = -O2 -march=native
DEBUGFLAGS = -g -O0 -DDEBUG

# Target executable
TARGET = drift_sim
ifeq ($(OS),Windows_NT)
    TARGET := $(TARGET).exe
endif

# Source files
SOURCES = drift_simulation.cpp
OBJECTS = $(SOURCES:.cpp=.o)

# Default target
all: release

# Release build (optimized)
release: CXXFLAGS += $(OPTIMFLAGS)
release: $(TARGET)
	@echo "Release build complete: $(TARGET)"

# Debug build
debug: CXXFLAGS += $(DEBUGFLAGS)
debug: $(TARGET)
	@echo "Debug build complete: $(TARGET)"

# Link executable
$(TARGET): $(SOURCES)
	$(CXX) $(CXXFLAGS) -o $(TARGET) $(SOURCES)

# Clean build artifacts
clean:
	rm -f $(TARGET) $(OBJECTS) *.o drift_trajectory.csv

# Run the simulation
run: $(TARGET)
	./$(TARGET)

# Build and run
test: release run

# Platform-specific builds
windows:
	@echo "Building for Windows..."
	$(MAKE) CXX=g++ release

linux:
	@echo "Building for Linux..."
	$(MAKE) CXX=g++ release

macos:
	@echo "Building for macOS..."
	$(MAKE) CXX=clang++ release

# Show configuration
info:
	@echo "Compiler: $(CXX)"
	@echo "Flags: $(CXXFLAGS)"
	@echo "Target: $(TARGET)"
	@echo "Platform: $(OS)"

# Help target
help:
	@echo "Available targets:"
	@echo "  make          - Build release version"
	@echo "  make debug    - Build debug version"
	@echo "  make run      - Run the simulation"
	@echo "  make test     - Build and run"
	@echo "  make clean    - Remove build artifacts"
	@echo "  make info     - Show build configuration"
	@echo "  make help     - Show this help message"

.PHONY: all release debug clean run test windows linux macos info help
