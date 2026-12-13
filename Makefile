CXX ?= g++
CXXFLAGS := -std=c++17 -Wall -Wextra -Werror -O2 -Iinclude

.PHONY: all test clean

all: build/mapper_demo

build/mapper_demo: src/occupancy_mapper.cpp src/demo_main.cpp include/maze_mapper/occupancy_mapper.hpp
	@mkdir -p build
	$(CXX) $(CXXFLAGS) src/occupancy_mapper.cpp src/demo_main.cpp -o $@

build/test_mapper: src/occupancy_mapper.cpp tests/test_mapper.cpp include/maze_mapper/occupancy_mapper.hpp
	@mkdir -p build
	$(CXX) $(CXXFLAGS) src/occupancy_mapper.cpp tests/test_mapper.cpp -o $@

test: build/test_mapper
	./build/test_mapper

clean:
	rm -rf build
