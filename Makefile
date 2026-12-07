# Kullanim:  make test      (mantik + tum firmware testleri, donanim gerekmez)
.PHONY: test logic firmware-sim sim-data clean

test: logic firmware-sim

logic:
	$(MAKE) -C test test

firmware-sim:
	python3 test/run_firmware_tests.py

# OpenRocket CSV'sini degistirdiysen:
sim-data:
	python3 tools/gen_sim_header.py sim/alesta_openrocket.csv firmware/FlightComputer/sim_data.h

clean:
	$(MAKE) -C test clean
	rm -f test/firmware_sim
