# Host tests for command tracking: the real driver (src/HeatPump.cpp) and the
# real control core (src/ac_decision.cpp) against a simulated AC. env/ holds the
# few Arduino names the driver needs.
CXX ?= g++
CXXFLAGS = -std=c++17 -Wall -Wextra -g -fsanitize=address,undefined \
           -DARDUINO=100 -DESP8266 -Ienv -I../../src
SRCS = test_control.cpp ../../src/HeatPump.cpp ../../src/HeatPumpCommon.cpp ../../src/ac_decision.cpp

test_control: $(SRCS) $(wildcard env/*.h ../../src/HeatPump.h ../../src/ac_decision.h)
	$(CXX) $(CXXFLAGS) $(SRCS) -o $@ -lm

.PHONY: run clean
run: test_control
	./test_control

clean:
	rm -f test_control
