CXX ?= g++
CXXFLAGS ?= -std=c++11 -O1 -Wall -Wextra -Wno-misleading-indentation -I../firmware/FlightComputer

host_sim: host_sim.cpp ../firmware/FlightComputer/*.h
	$(CXX) $(CXXFLAGS) host_sim.cpp -o host_sim

test: host_sim
	./host_sim

clean:
	rm -f host_sim
.PHONY: test clean
