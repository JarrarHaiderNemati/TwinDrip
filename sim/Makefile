CORE = ../firmware/lib/twindrip_core
CXX ?= g++
CXXFLAGS = -std=c++14 -O2 -Wall -Wextra -I$(CORE)

twindrip_sim: sim_main.cpp plant.h $(CORE)/*.cpp $(CORE)/*.h
	$(CXX) $(CXXFLAGS) -o $@ sim_main.cpp $(CORE)/twin.cpp $(CORE)/health.cpp $(CORE)/controller.cpp

virtual_device: virtual_device.cpp plant.h $(CORE)/*.cpp $(CORE)/*.h
	$(CXX) $(CXXFLAGS) -o $@ virtual_device.cpp $(CORE)/twin.cpp $(CORE)/health.cpp $(CORE)/controller.cpp

parity_dump: parity_dump.cpp plant.h $(CORE)/*.cpp $(CORE)/*.h
	$(CXX) $(CXXFLAGS) -o $@ parity_dump.cpp $(CORE)/twin.cpp $(CORE)/health.cpp $(CORE)/controller.cpp

run: twindrip_sim
	mkdir -p results && ./twindrip_sim results 5

clean:
	rm -rf twindrip_sim virtual_device parity_dump results

# extra tests for the report: ablation, sensitivity, drift speeds, twin limit
report_experiments: report_experiments.cpp sim_main.cpp plant.h $(CORE)/*.cpp $(CORE)/*.h
	$(CXX) $(CXXFLAGS) -o $@ report_experiments.cpp $(CORE)/twin.cpp $(CORE)/health.cpp $(CORE)/controller.cpp
