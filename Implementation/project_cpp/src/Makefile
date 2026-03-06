# Makefile for building ROS nodes

# Compiler and flags
CXX = g++
CXX_FLAGS = `pkg-config --cflags --libs roscpp`

all: mapping localization

mapping: mapping.cpp
	$(CXX) mapping.cpp -o mapping $(CXX_FLAGS)

localization: localization.cpp
	$(CXX) localization.cpp -o localization $(CXX_FLAGS)

# Clean the build files
clean:
	rm -f mapping localization
