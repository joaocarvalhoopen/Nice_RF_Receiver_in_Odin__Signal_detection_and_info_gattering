# Nice RF Receiver in Odin -  Contact Detector and Info Gattering - Build and Run Makefile
# All code compiled with Odin using -o:speed for real-time 6 MSPS f64/complex128 DSP.

BIN := nice_rf_receiver.exe
ODIN := odin

.PHONY: all debug test self-test run-cb run-scan run-sim-cb run-sim-hf clean count-files

all:
	$(ODIN) build src -out:$(BIN) -o:speed -microarch:native -lto:thin

debug:
	$(ODIN) build src -out:$(BIN) -debug

test:
	$(ODIN) test src -o:speed

self-test: all
	./$(BIN) --self-test

# Live SDRplay RSP in Portugal Citizen Band (CB 27 MHz, 40 channels, 6 MSPS 14-bit) , after test with auto-gain  off
run-cb: all
	./$(BIN) --cb --auto-gain --refresh 1 --log cb_signals.log

# Live SDRplay RSP wideband archaeological scan (example: 26.8 to 27.6 MHz), after test with auto-gain  off
run-scan: all
	./$(BIN) --auto-gain --start 26.8 --stop 27.6 --refresh 1 --log scan_signals.log

# Calibrated RF Simulator in Portugal CB mode (includes sub-noise AM, FM, USB, LSB, CW signals)
run-sim-cb: all
	./$(BIN) --sim --cb --refresh 1 --log sim_cb.log

# Calibrated RF Simulator in HF Archaeological mode (includes -18 dB AM, -10 dB USB/LSB, FT8, WSPR, CW, RTTY)
run-sim-hf: all
	./$(BIN) --sim --start 14.000 --stop 14.350 --refresh 1 --log sim_hf.log

count-files:
	@echo "Project files (excluding executables and logs):"
	@find . -maxdepth 3 -type f ! -name "$(BIN)" ! -name "*.log" | sort
	@echo "Total:"
	@find . -maxdepth 3 -type f ! -name "$(BIN)" ! -name "*.log" | wc -l

clean:
	rm -f $(BIN) *.log
