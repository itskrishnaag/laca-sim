CXX      ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Iinclude

SRC = src/controller.cpp src/simulator.cpp src/main.cpp
HDR = include/radio.hpp include/controller.hpp include/simulator.hpp

laca_sim: $(SRC) $(HDR)
	$(CXX) $(CXXFLAGS) -o $@ $(SRC)

clean:
	rm -f laca_sim

.PHONY: clean
