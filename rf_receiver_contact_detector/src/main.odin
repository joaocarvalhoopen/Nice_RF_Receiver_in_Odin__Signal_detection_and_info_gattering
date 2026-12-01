// RF Receiver Contact Detector - Main Entry Point & Real-Time Pipeline
//
// Real-Time Architecture:
//   [SDRplay 6 MSPS 14-bit Port A] or [Calibrated RF Simulator]
//     -> Complex DC Blocker -> Blind Gram-Schmidt I/Q Balance -> RF Impulse Blanker
//     -> Working Baseband Decimator (600 kS/s narrow/CB, 3 MS/s med, 6 MS/s wide)
//     +-> Wideband 16384-pt Welch PSD + Spectral Kurtosis + OS-CFAR + Matched-BW
//     +-> Selected-Channel DDC (exact integer -> 24 kS/s complex128)
//           +-> 16384-pt QRSS Zoom FFT (1.46484375 Hz RBW!) + Deep IQ Archaeology
//           +-> Multi-Mode Demodulator (AM / Sync-AM / FM / USB / LSB / CW)
//           +-> 3-Level Audio Noise Reduction (Biquads + Ephraim-Malah MMSE-Wiener)
//           +-> vendor:miniaudio 48 kHz Stereo Playback
//     -> Signal Tracker (50 ms ON/OFF timeline, sorting) -> UTC Logger -> Braille TUI

package main

import "core:fmt"
import "core:math"
import "core:os"
import "core:strconv"
import "core:strings"
import "core:sync"
import "core:thread"
import "core:time"

SDR_MIN_FREQ_HZ    :: 50_000.0
SDR_MAX_FREQ_HZ    :: 2_000_000_000.0
VFO_MAX_EMPTY_HOPS :: 32

// Immutable snapshot of the known receiver state captured at program startup (restored via 'R').
Startup_Snapshot :: struct {
	valid             : bool,
	cfg               : App_Config,
	center_freq_hz    : f64,
	tuned_freq_hz     : f64,
	clarifier_hz      : f64,
	manual_tune_lock  : bool,
	active_demod      : Demod_Mode,
	tile_locked       : bool,
	vfo_free_tune     : bool,
	auto_gain_managed : bool,
}

// Top-level shared application state synchronized between UI loop and background real-time DSP worker.
App_State :: struct {
	cfg            : App_Config,
	mutex          : sync.Mutex,
	running        : bool,

	// Hardware or Simulator source
	sdr_dev        : SDR_Input,
	sim            : RF_Simulator,
	device_desc    : string,

	// Working baseband decimation (6 MSPS -> fs_work)
	fs_work        : f64,
	base_decim     : int,
	base_cic       : CIC3_Decimator,
	base_fir       : Complex_FIR,

	// Pre-FFT RF conditioning
	dc_blocker     : Complex_DC_Blocker,
	iq_bal         : IQ_Balance,
	blanker        : Impulse_Blanker,

	// Core analysis, audio DSP, decoders, recorders, logging & TOML 10,000-memory bank
	spec           : Spectrum_Engine,
	ddc            : Channel_DDC,
	zoom           : Zoom_Engine,
	demod          : Demodulator,
	morse          : Morse_Decoder,
	audio_nr       : Audio_NR, // Left / Mono 3-level Ephraim-Malah MMSE-Wiener NR
	audio_nr_r     : Audio_NR, // Right-channel 3-level MMSE-Wiener NR for true Stereo WBFM!
	audio_bpf      : Audio_Final_BPF,
	audio_out      : Audio_Output,
	iq_ring        : IQ_Ring_Recorder,
	iq_replay      : IQ_File_Replayer,
	aud_ring       : Audio_Ring_Recorder,
	rds_banner_buf : [256]u8,
	tracker        : Signal_Tracker,
	logger         : Signal_Logger,
	memories       : Memory_Bank,
	active_mem_slot: int,
	startup_snap   : Startup_Snapshot,
	cb_metrics     : [CB_NUM_CHANNELS]CB_Channel_Metrics,

	// Tuning, clarifier, peak-lock frequency seek & multi-hop scanning state
	center_freq_hz   : f64,
	tuned_freq_hz    : f64,
	clarifier_hz     : f64,  // Smooth phase-continuous RIT/Clarifier fine offset (-5000..+5000 Hz)
	manual_tune_lock : bool, // True when user tuned manually (CB ch, freq, < >, clarifier) so auto-tracker won't pull it away
	active_demod     : Demod_Mode,
	tile_locked      : bool,
	vfo_free_tune    : bool, // Continuous ICOM IC-R9500-style VFO mode (entered via 'g <freq>'): auto-retunes SDRplay to adjacent spectrum windows
	tile_index       : int,
	tile_total       : int,
	tile_start_ms    : i64,
	seek_dir         : int,  // -1 = backward peak-lock seek, 0 = idle, +1 = forward peak-lock seek
	seek_tiles_left  : int,  // Remaining wideband tiles / VFO hops to check before stopping seek
	seek_wait_ms     : i64,  // Earliest Unix ms to analyze freshly hopped tile/window during seek
	seek_skip_cur    : bool, // Whether to skip current lobe on active tile/window
	seek_origin_hz   : f64,  // Tuned frequency where current seek started (enforces strict monotonic VFO seek)
	seek_start_hz    : f64,  // Resume frequency inside newly hopped VFO window
	retune_settle_ms      : i64,  // Post-hardware-retune PLL/USB settle deadline (ms) before flushing stale IQ/PSD
	wb_ring_clear         : bool, // Requests DSP worker to flush rolling wideband IQ ring after synchronous retune
	auto_gain_managed     : bool, // True when --auto-gain or 'c' is active (auto-recalibrates fixed gain on band jumps)
	need_auto_gain_recal  : bool, // Signals UI loop to run fast non-blocking auto-gain calibration for new band
	last_cal_center_hz    : f64,  // LO center frequency where fixed gain was last auto-calibrated
	last_cal_fm_notch     : bool, // Hardware FM-notch state when fixed gain was last auto-calibrated
	iq_cal_post_reset_done: bool, // Ensures 1-time spectrum flush right after first I/Q mirror equalizer convergence
	rds_anchor_freq_hz    : f64,  // Frequency where current RDS decode session started (clears stale RDS >= 45 kHz away!)
	need_reset            : bool,
	status_msg            : string,
}

// Prints complete command-line usage instructions and options to stdout.
print_usage :: proc() {
	fmt.println("RF Receiver Contact Detector - Sub-Noise RF Archaeology & Portugal CB Terminal Receiver")
	fmt.println("Usage: nice_rf_receiver.exe [options]")
	fmt.println("")
	fmt.println("Operating Modes:")
	fmt.println("  --cb                  Portugal Citizen Band mode (26.965-27.405 MHz, 40 CEPT channels) [default]")
	fmt.println("  --band <name>         Load band preset: cb | 80m | 40m | 20m | 10m | fm | air | 2m | marine | pmr446")
	fmt.println("  --start <MHz>         Wideband scan start frequency in MHz (enables wideband scan mode)")
	fmt.println("  --stop <MHz>          Wideband scan stop frequency in MHz")
	fmt.println("  --freq <MHz>          Initial audio tune frequency in MHz (e.g. 27.185 or 97.4)")
	fmt.println("  --sim                 Use built-in calibrated RF simulator (includes -12..-5 dB sub-noise signals)")
	fmt.println("  --self-test           Run built-in DSP, sub-noise detection, classifier & NR self-test suite")
	fmt.println("  --bench-300s          Run full 300-second integration -dBm MDS benchmark across all 22 modulations")
	fmt.println("")
	fmt.println("SDRplay Hardware (Customizable 2.0-10.0 MSPS, Antenna Port A/B/C):")
	fmt.println("  --fs <2.0..10.0>      Custom SDR sample rate in MSPS (<=6.0:14b, <=8.0:12b, <=9.2:10b, 10.0:8b)")
	fmt.println("  --antenna <A|B|C>     Select SDRplay antenna port: A | B | C (default A)")
	fmt.println("  --filter-bw <BW|lo-hi>Enable Custom Filter on startup band (e.g. 300, 2.4k, 150k, or 300-2800)")
	fmt.println("  --auto-gain           Auto-calibrate optimal FIXED-LOCK IF GR + RF LNA with headroom margin on startup")
	fmt.println("  --gr <20..59>         Fixed IF gain reduction in dB (lower = higher gain, default 32)")
	fmt.println("  --lna <0..18>         Fixed LNA state (0 = max RF gain, default 1)")
	fmt.println("  --agc                 Enable hardware AGC (NOT recommended for sub-noise integration)")
	fmt.println("  --ppm <val>           Frequency correction in PPM (default 0.0)")
	fmt.println("  --cal-dbm <dB>        Optional dBm calibration trim offset (default 0.0)")
	fmt.println("  --fm-notch <a|on|off> Portugal FM Broadcast (87.5-108 MHz) notch: auto | on | off (default auto)")
	fmt.println("")
	fmt.println("Analysis, Audio, Recorders & Replay:")
	fmt.println("  --refresh <1|2>       Spectrum & waterfall refresh interval in seconds (default 1)")
	fmt.println("  --zoom <1|4|16|64>    Visual spectrum & waterfall zoom around tuned signal (default 1)")
	fmt.println("  --integ <1..300>      Radiometric integration window in seconds (2..300 s, default 10)")
	fmt.println("  --sort <mode>         Sort signal list: freq | power | mod (default freq)")
	fmt.println("  --nr <0..3>           Audio noise reduction level: 0=Off 1=Light 2=Medium 3=Heavy (default 1)")
	fmt.println("  --audio-bpf <lo-hi>   Enable final-stage Audio Bandpass filter in Hz (e.g. 300-2800)")
	fmt.println("  --squelch <dBm>       Enable RF power squelch at threshold in -dBm (e.g. -95; default OFF)")
	fmt.println("  --iq-ring <16|32>     Enable 16 GB or 32 GB circular RAM IQ recorder on startup")
	fmt.println("  --audio-ring          Enable 1 GB 48 kHz Stereo WAV circular RAM recorder on startup (max 93m12s)")
	fmt.println("  --replay <path>       Load and replay a recorded .iq_<fs>_<bits>bit file from disk / /dev/shm")
	fmt.println("  --memories <file>     TOML memory bank file path (up to 10000 slots; default rf_memories.toml)")
	fmt.println("  --mem <1..10000>      Recall saved TOML memory slot immediately on startup (alias: <num> M)")
	fmt.println("  <num> M               Quick CLI memory recall shortcut (e.g. nice_rf_receiver.exe 42 M)")
	fmt.println("  --threads <1..64>     CPU worker threads for parallel IQ classification (default: auto all cores)")
	fmt.println("  --no-audio            Disable miniaudio playback")
	fmt.println("  --log <file>          Enable signal & ON/OFF contact logging to file")
	fmt.println("  --plain               Plain output without terminal screen-clear control codes")
	fmt.println("  --headless <sec>      Run non-interactive capture for N seconds and print final report")
	fmt.println("  --help                Show this help message")
}

// Parses os.args into App_Config, returning (ok_to_run, optional initial tune frequency in Hz).
parse_cli_args :: proc(cfg: ^App_Config) -> (ok_run: bool, init_tune_hz: f64) {
	args := os.args
	i := 1
	has_range := false
	tune_hz := 0.0
	cli_filter_spec := ""
	for i < len(args) {
		a := args[i]
		switch a {
		case "--help", "-h":
			print_usage()
			return false, 0.0
		case "--cb":
			cfg.mode = .CB_Portugal
			cfg.active_band_idx = 0
			cfg.start_freq_hz = CB_PORTUGAL_START_HZ
			cfg.stop_freq_hz  = CB_PORTUGAL_STOP_HZ
			tune_hz = 27_185_000.0
		case "--band":
			if i + 1 < len(args) {
				i += 1
				bname := strings.to_lower(args[i], context.temp_allocator)
				if preset, idx, ok := find_band_preset_by_name(bname); ok {
					cfg.mode = preset.mode
					cfg.active_band_idx = idx
					cfg.start_freq_hz = preset.start_hz
					cfg.stop_freq_hz  = preset.stop_hz
					cfg.demod_mode    = preset.default_demod
					tune_hz = preset.default_tune
				} else {
					fmt.eprintfln("Unknown band preset '%s'. Valid: cb, 80m, 40m, 20m, 10m, fm, air, 2m, marine, pmr446", args[i])
					return false, 0.0
				}
			}
		case "--fs":
			if i + 1 < len(args) {
				i += 1
				if v, ok := strconv.parse_f64(args[i]); ok && v >= 2.0 && v <= 10.0 {
					cfg.sample_rate_hz = v * 1e6
				} else {
					fmt.eprintfln("Invalid sample rate '%s' (must be 2.0 .. 10.0 MSPS)", args[i])
					return false, 0.0
				}
			}
		case "--antenna":
			if i + 1 < len(args) {
				i += 1
				switch strings.to_upper(args[i], context.temp_allocator) {
				case "A", "PORT-A", "1": cfg.antenna_port = .Port_A
				case "B", "PORT-B", "2": cfg.antenna_port = .Port_B
				case "C", "PORT-C", "3": cfg.antenna_port = .Port_C
				case:
					fmt.eprintfln("Invalid antenna port '%s' (valid: A, B, C)", args[i])
					return false, 0.0
				}
			}
		case "--filter-bw":
			if i + 1 < len(args) {
				i += 1
				// Defer applying --filter-bw until AFTER --band and --start/--stop finalize active_band_idx!
				cli_filter_spec = args[i]
			}
		case "--cal-dbm":
			if i + 1 < len(args) {
				i += 1
				if v, ok := strconv.parse_f64(args[i]); ok {
					cfg.cal_dbm_offset = math.clamp(v, -60.0, 60.0)
				}
			}
		case "--fm-notch":
			if i + 1 < len(args) {
				i += 1
				switch strings.to_lower(args[i], context.temp_allocator) {
				case "auto", "a": cfg.fm_notch_mode = .Auto
				case "on", "1":   cfg.fm_notch_mode = .Force_On
				case "off", "0":  cfg.fm_notch_mode = .Force_Off
				}
			}
		case "--audio-bpf":
			if i + 1 < len(args) {
				i += 1
				s := args[i]
				if dash := strings.index(s, "-"); dash > 0 && dash + 1 < len(s) {
					v0, ok0 := strconv.parse_f64(strings.trim_space(s[:dash]))
					v1, ok1 := strconv.parse_f64(strings.trim_space(s[dash + 1:]))
					if ok0 && ok1 && v0 >= 20.0 && v1 > v0 + 40.0 && v1 <= 11_800.0 {
						cfg.audio_bpf_enabled  = true
						cfg.audio_bpf_start_hz = v0
						cfg.audio_bpf_end_hz   = v1
					}
				}
			}
		case "--iq-ring":
			if i + 1 < len(args) {
				i += 1
				if gb, ok := strconv.parse_int(args[i]); ok && gb >= 1 && gb <= 64 {
					cfg.iq_ring_init_gb = gb
				}
			}
		case "--audio-ring":
			cfg.audio_ring_init_on = true
		case "--replay":
			if i + 1 < len(args) {
				i += 1
				cfg.replay_file_path = args[i]
			}
		case "--memories":
			if i + 1 < len(args) {
				i += 1
				cfg.memories_file_path = args[i]
			}
		case "--mem", "-M":
			if i + 1 < len(args) {
				i += 1
				if slot, ok_m := parse_memory_recall_spec(args[i]); ok_m {
					cfg.startup_memory_slot = slot
				} else {
					fmt.eprintfln("Invalid memory slot '%s' (must be 1..%d)", args[i], MAX_MEMORIES)
					return false, 0.0
				}
			}
		case "--threads":
			if i + 1 < len(args) {
				i += 1
				if v, ok_t := strconv.parse_int(args[i]); ok_t && v >= 1 && v <= 64 {
					cfg.worker_threads = v
				} else {
					fmt.eprintfln("Invalid thread count '%s' (must be 1..64)", args[i])
					return false, 0.0
				}
			}
		case "--freq":
			if i + 1 < len(args) {
				i += 1
				if v, ok := strconv.parse_f64(args[i]); ok && v > 0.05 && v < 2000.0 {
					tune_hz = v * 1e6
				}
			}
		case "--auto-gain":
			cfg.auto_gain_on_start = true
			cfg.gain_policy = .Fixed_Locked
		case "--sim":
			cfg.use_simulator = true
		case "--self-test":
			cfg.run_self_test = true
		case "--bench-300s":
			cfg.run_bench_300s = true
		case "--agc":
			cfg.gain_policy = .Hardware_AGC
		case "--no-audio":
			cfg.audio_enabled = false
		case "--plain":
			cfg.plain_output = true
		case "--start":
			if i + 1 < len(args) {
				i += 1
				if v, ok := strconv.parse_f64(args[i]); ok {
					cfg.start_freq_hz = v * 1e6
					has_range = true
				}
			}
		case "--stop":
			if i + 1 < len(args) {
				i += 1
				if v, ok := strconv.parse_f64(args[i]); ok {
					cfg.stop_freq_hz = v * 1e6
					has_range = true
				}
			}
		case "--refresh":
			if i + 1 < len(args) {
				i += 1
				if v, ok := strconv.parse_f64(args[i]); ok {
					cfg.refresh_sec = math.clamp(v, 0.5, 5.0)
				}
			}
		case "--zoom":
			if i + 1 < len(args) {
				i += 1
				if v, ok := strconv.parse_f64(args[i]); ok {
					cfg.spectrum_zoom = math.clamp(v, 1.0, 64.0)
				}
			}
		case "--integ":
			if i + 1 < len(args) {
				i += 1
				if v, ok := strconv.parse_f64(args[i]); ok {
					cfg.integration_sec = math.clamp(v, 1.0, INTEGRATION_MAX_SEC)
				}
			}
		case "--gr":
			if i + 1 < len(args) {
				i += 1
				if v, ok := strconv.parse_int(args[i]); ok {
					cfg.if_gr_db = i32(math.clamp(v, 20, 59))
				}
			}
		case "--lna":
			if i + 1 < len(args) {
				i += 1
				if v, ok := strconv.parse_int(args[i]); ok {
					cfg.lna_state = u8(math.clamp(v, 0, 27))
				}
			}
		case "--ppm":
			if i + 1 < len(args) {
				i += 1
				if v, ok := strconv.parse_f64(args[i]); ok {
					cfg.ppm_correction = v
				}
			}
		case "--nr":
			if i + 1 < len(args) {
				i += 1
				if v, ok := strconv.parse_int(args[i]); ok {
					cfg.nr_level = Noise_Reduction_Level(math.clamp(v, 0, 3))
				}
			}
		case "--squelch":
			if i + 1 < len(args) {
				i += 1
				if v, ok := strconv.parse_f64(args[i]); ok && v >= -140.0 && v <= 0.0 {
					cfg.squelch_enabled = true
					cfg.squelch_dbm = v
				}
			}
		case "--sort":
			if i + 1 < len(args) {
				i += 1
				switch strings.to_lower(args[i], context.temp_allocator) {
				case "freq":  cfg.sort_mode = .By_Frequency
				case "power": cfg.sort_mode = .By_Power_SNR
				case "mod":   cfg.sort_mode = .By_Modulation
				}
			}
		case "--log":
			if i + 1 < len(args) {
				i += 1
				cfg.log_file_path = args[i]
				cfg.logging_enabled = true
			}
		case "--headless":
			if i + 1 < len(args) {
				i += 1
				if v, ok := strconv.parse_f64(args[i]); ok {
					cfg.headless_seconds = max(0.5, v)
					cfg.plain_output = true
				}
			}
		case:
			// Support direct CLI memory recall syntax: "<numero_da_memoria> M" (or "<num> m" / "<num>M")!
			if slot, ok_i := strconv.parse_int(a); ok_i && slot >= 1 && slot <= MAX_MEMORIES {
				if i + 1 < len(args) && (args[i + 1] == "M" || args[i + 1] == "m") {
					cfg.startup_memory_slot = slot
					i += 1
				}
			} else if len(a) >= 2 && (a[len(a) - 1] == 'M' || a[len(a) - 1] == 'm') {
				if slot, ok_m := parse_memory_recall_spec(a); ok_m {
					cfg.startup_memory_slot = slot
				}
			}
		}
		i += 1
	}

	if has_range {
		cfg.mode = .Wideband_Scan
		cfg.active_band_idx = CUSTOM_FILTER_BAND_SLOTS - 1
		if cfg.stop_freq_hz <= cfg.start_freq_hz + 10_000.0 {
			cfg.stop_freq_hz = cfg.start_freq_hz + 500_000.0
		}
	}

	// Apply --filter-bw onto the FINAL active band slot (works regardless of flag order with --band or --start/--stop!)
	if len(cli_filter_spec) > 0 {
		ref_tune := tune_hz if tune_hz > 0.0 else 0.5 * (cfg.start_freq_hz + cfg.stop_freq_hz)
		parsed_f := parse_custom_filter_input(cli_filter_spec, ref_tune)
		if !parsed_f.ok {
			fmt.eprintfln("Invalid custom filter '%s' (try 300, 2.4k, 3k, 150k, or 300-2800)", cli_filter_spec)
			return false, 0.0
		}
		flt := app_cfg_active_filter(cfg)
		flt.enabled       = true
		flt.is_passband   = parsed_f.is_passband
		flt.freq_start_hz = parsed_f.freq_start_hz
		flt.freq_end_hz   = parsed_f.freq_end_hz
		flt.bw_hz         = parsed_f.bw_hz
		flt.taps          = custom_filter_auto_taps(parsed_f.bw_hz)
		if parsed_f.is_passband && parsed_f.freq_start_hz >= 0.0 && parsed_f.freq_end_hz <= 11_800.0 {
			cfg.audio_bpf_enabled  = true
			cfg.audio_bpf_start_hz = math.clamp(parsed_f.freq_start_hz, 20.0, 11_400.0)
			cfg.audio_bpf_end_hz   = math.clamp(parsed_f.freq_end_hz, max(cfg.audio_bpf_start_hz + 50.0, 100.0), 11_800.0)
		}
	}
	return true, tune_hz
}

// Smart default demodulator for a given frequency when user is in AUTO mode and manually tuned.
default_demod_for_freq :: proc(freq_hz: f64) -> Demod_Mode {
	// FM Broadcast Portugal (87.5 - 108 MHz -> WBFM Stereo with auto-mono blend + live RDS!)
	if freq_hz >= 87_500_000.0 && freq_hz <= 108_000_000.0 {
		return .WBFM_Stereo
	}
	// Portugal CB 27 MHz channel conventions
	cb := cb_portugal_find_channel(freq_hz)
	if cb > 0 {
		if cb == 30 || cb == 31 { return .FM }
		if cb == 38             { return .LSB }
		if cb >= 34             { return .USB }
		return .AM
	}
	// HF Amateur bands (< 10 MHz -> LSB, 10..30 MHz -> USB)
	if freq_hz >= 1_800_000.0 && freq_hz < 10_000_000.0 {
		return .LSB
	}
	if freq_hz >= 10_000_000.0 && freq_hz < 30_000_000.0 {
		return .USB
	}
	// VHF Aviation Airband (118 - 137 MHz -> AM)
	if freq_hz >= 118_000_000.0 && freq_hz <= 137_000_000.0 {
		return .AM
	}
	// VHF / UHF Communications (2m, Marine, PMR446 -> NBFM)
	return .FM
}

// Parse direct user input string for 'g' prompt:
//   - "ch19", "c19", "#19"       -> CB Channel 19
//   - "14.0-14.35" or "26.5..28" -> Wideband Scan Range [start, stop] MHz
//   - "27185k" or "14074khz"     -> Single frequency in kHz
//   - "27.185" or "97.4"         -> Single frequency in MHz
Tune_Parse_Kind :: enum {
	Invalid,
	Single_Freq,
	CB_Channel,
	Scan_Range,
}

// Parsed result of direct user input: single frequency, Portugal CB channel, or scan range.
Tune_Parse_Result :: struct {
	kind     : Tune_Parse_Kind,
	freq_hz  : f64,
	stop_hz  : f64,
	cb_ch    : int,
}

// Parses user direct-entry string ('ch19', '14.0-14.35', '14074k', '97.4') into a Tune_Parse_Result.
parse_user_tune_input :: proc(raw_input: string) -> Tune_Parse_Result {
	s := strings.to_lower(strings.trim_space(raw_input), context.temp_allocator)
	if len(s) == 0 {
		return {}
	}

	// 1. CB channel shorthand: "ch19", "cb19", "c19", "#19"
	ch_num_str := ""
	if strings.has_prefix(s, "ch") {
		ch_num_str = strings.trim_space(s[2:])
	} else if strings.has_prefix(s, "cb") {
		ch_num_str = strings.trim_space(s[2:])
	} else if strings.has_prefix(s, "#") || strings.has_prefix(s, "c") {
		ch_num_str = strings.trim_space(s[1:])
	}
	if len(ch_num_str) > 0 {
		if ch, ok := strconv.parse_int(ch_num_str); ok && ch >= 1 && ch <= CB_NUM_CHANNELS {
			if info, ok2 := cb_portugal_channel_info(ch); ok2 {
				return Tune_Parse_Result{kind = .CB_Channel, cb_ch = ch, freq_hz = info.freq_hz}
			}
		}
	}

	// 2. Frequency range: "14.0-14.35" or "26.5..28.5"
	sep_idx := strings.index(s, "..")
	sep_len := 2
	if sep_idx < 0 {
		sep_idx = strings.index(s, "-")
		sep_len = 1
	}
	if sep_idx > 0 && sep_idx + sep_len < len(s) {
		p0 := strings.trim_space(s[:sep_idx])
		p1 := strings.trim_space(s[sep_idx + sep_len:])
		v0, ok0 := strconv.parse_f64(p0)
		v1, ok1 := strconv.parse_f64(p1)
		if ok0 && ok1 && v0 > 0.05 && v1 > v0 && v1 <= 2000.0 {
			return Tune_Parse_Result{kind = .Scan_Range, freq_hz = v0 * 1e6, stop_hz = v1 * 1e6}
		}
	}

	// 3. Single frequency in kHz ("27185k" / "14074khz") or Hz ("27185000hz") or MHz ("27.185")
	if strings.has_suffix(s, "khz") {
		if v, ok := strconv.parse_f64(strings.trim_space(s[:len(s) - 3])); ok && v >= 50.0 && v <= 2_000_000.0 {
			return Tune_Parse_Result{kind = .Single_Freq, freq_hz = v * 1e3}
		}
	} else if strings.has_suffix(s, "k") {
		if v, ok := strconv.parse_f64(strings.trim_space(s[:len(s) - 1])); ok && v >= 50.0 && v <= 2_000_000.0 {
			return Tune_Parse_Result{kind = .Single_Freq, freq_hz = v * 1e3}
		}
	} else if strings.has_suffix(s, "mhz") {
		if v, ok := strconv.parse_f64(strings.trim_space(s[:len(s) - 3])); ok && v >= 0.05 && v <= 2000.0 {
			return Tune_Parse_Result{kind = .Single_Freq, freq_hz = v * 1e6}
		}
	} else if strings.has_suffix(s, "hz") {
		if v, ok := strconv.parse_f64(strings.trim_space(s[:len(s) - 2])); ok && v >= 50_000.0 && v <= 2_000_000_000.0 {
			return Tune_Parse_Result{kind = .Single_Freq, freq_hz = v}
		}
	} else if v, ok := strconv.parse_f64(s); ok {
		// Values > 2000 are interpreted as kHz (e.g. 27185 -> 27.185 MHz), <= 2000 as MHz!
		hz := v * 1e3 if v > 2000.0 else v * 1e6
		if hz >= 50_000.0 && hz <= 2_000_000_000.0 {
			return Tune_Parse_Result{kind = .Single_Freq, freq_hz = hz}
		}
	}

	return {}
}

// Compute working baseband rate, integer decimation, & tile count for ANY custom sample rate (2..10 MSPS).
choose_baseband_plan :: proc(cfg: ^App_Config) -> (fs_work: f64, decim: int, center_hz: f64, tiles: int) {
	fs_adc := math.clamp(cfg.sample_rate_hz, SDR_MIN_RATE_HZ, SDR_MAX_RATE_HZ)
	usable_span := sdr_usable_span_for_rate(fs_adc)

	if cfg.mode == .CB_Portugal {
		// Target ~550..700 kS/s working baseband for fine ~36 Hz RBW across all 40 CB channels
		r := math.clamp(int(math.floor(fs_adc / 550_000.0)), 1, 20)
		return fs_adc / f64(r), r, CB_PORTUGAL_LO_HZ, 1
	}
	span := cfg.stop_freq_hz - cfg.start_freq_hz
	if span <= 480_000.0 {
		r := math.clamp(int(math.floor(fs_adc / 550_000.0)), 1, 20)
		return fs_adc / f64(r), r, 0.5 * (cfg.start_freq_hz + cfg.stop_freq_hz), 1
	}
	if span <= 0.40 * fs_adc && fs_adc >= 3_500_000.0 {
		return fs_adc / 2.0, 2, 0.5 * (cfg.start_freq_hz + cfg.stop_freq_hz), 1
	}
	if span <= usable_span + 1.0 {
		return fs_adc, 1, 0.5 * (cfg.start_freq_hz + cfg.stop_freq_hz), 1
	}
	// Multi-hop scanning across arbitrary wideband spans using usable tiles for current fs_adc
	n_tiles := max(1, int(math.ceil(span / usable_span)))
	first_center := cfg.start_freq_hz + 0.5 * usable_span
	return fs_adc, 1, first_center, n_tiles
}

// Synchronizes live hardware gain reduction into Spectrum_Engine and Demodulator -dBm calibration offsets.
app_sync_dbm_offset :: proc(app: ^App_State) {
	tot_gr := f64(app.cfg.if_gr_db) + f64(app.cfg.lna_state) * 3.0
	if !app.cfg.use_simulator && app.sdr_dev.streaming {
		tot_gr = sdr_input_total_gr_db(&app.sdr_dev)
	}
	app.spec.dbm_offset_db = compute_dbfs_to_dbm_offset(tot_gr, app.cfg.cal_dbm_offset)
	app.spec.noise_floor_dbm = app.spec.noise_floor_db + app.spec.dbm_offset_db
	app.demod.dbm_offset_db = app.spec.dbm_offset_db
	app.demod.squelch_enabled = app.cfg.squelch_enabled
	app.demod.squelch_dbm = app.cfg.squelch_dbm
}

// Applies the active band's optional Custom_Filter_Spec (centered BW or passband [freq_start..freq_end]) to Demodulator.
app_sync_custom_filter :: proc(app: ^App_State) {
	flt := app_cfg_active_filter(&app.cfg)
	flt.taps = custom_filter_auto_taps(flt.bw_hz)
	demod_set_custom_filter(&app.demod, flt.enabled, flt.bw_hz, flt.is_passband, flt.freq_start_hz, flt.freq_end_hz)
}

// Keeps an active audio-range Custom Passband synced when user nudges Audio BPF via 4/5/$/%/Z.
app_sync_audio_bpf_to_passband :: proc(app: ^App_State) {
	flt := app_cfg_active_filter(&app.cfg)
	if flt.enabled && flt.is_passband && flt.freq_start_hz >= 0.0 && flt.freq_end_hz <= 11_800.0 {
		flt.freq_start_hz = app.cfg.audio_bpf_start_hz
		flt.freq_end_hz   = app.cfg.audio_bpf_end_hz
		flt.bw_hz         = max(50.0, flt.freq_end_hz - flt.freq_start_hz)
		app_sync_custom_filter(app)
	}
}

// Recomputes baseband decimation plan, filters, FFT/DDC rates, and multi-hop tile bounds for current config.
app_configure_baseband :: proc(app: ^App_State) {
	fs_adc := math.clamp(app.cfg.sample_rate_hz, SDR_MIN_RATE_HZ, SDR_MAX_RATE_HZ)
	usable_span := sdr_usable_span_for_rate(fs_adc)
	fs_work, decim, center_hz, tiles := choose_baseband_plan(&app.cfg)
	app.fs_work = fs_work
	app.base_decim = decim
	app.center_freq_hz = center_hz
	app.tile_total = tiles
	app.tile_index = 0
	app.tile_start_ms = now_unix_ms()

	// Reconfigure working baseband decimator (ANY fs_adc -> fs_work)
	fir_destroy(&app.base_fir)
	if decim > 2 {
		// Drift-free 3-block Polyphase FIR decimation by R + 31-tap anti-alias FIR at 0.43 * fs_work
		app.base_cic = cic3_init(decim)
		app.base_fir = fir_init_lowpass(31, 0.43 * fs_work, fs_work, 1, 0)
	} else if decim == 2 {
		// Direct 31-tap decimating FIR by 2 (fs_adc -> fs_adc / 2)
		app.base_cic = cic3_init(1)
		app.base_fir = fir_init_lowpass(31, 0.225 * fs_adc, fs_adc, 2, 0)
	} else {
		app.base_cic = cic3_init(1)
		app.base_fir = fir_init_lowpass(5, 0.46 * fs_adc, fs_adc, 1, 0)
	}

	app_sync_dbm_offset(app)
	spectrum_reset_integration(&app.spec, fs_work, center_hz)
	ddc_reconfigure_rate(&app.ddc, fs_work, 65536)
	zoom_reset(&app.zoom)
	demod_reset(&app.demod)
	app.rds_anchor_freq_hz = app.tuned_freq_hz
	demod_trigger_tune_fade(&app.demod)
	audio_nr_reset(&app.audio_nr)
	audio_nr_reset(&app.audio_nr_r)

	if app.cfg.mode == .CB_Portugal {
		if cb_portugal_find_channel(app.tuned_freq_hz) == 0 {
			app.tuned_freq_hz = 27_185_000.0 // Default CB Ch 19 (Road / AM)
		}
	} else if app.tuned_freq_hz < app.cfg.start_freq_hz || app.tuned_freq_hz > app.cfg.stop_freq_hz {
		app.tuned_freq_hz = center_hz
	} else if tiles > 1 && math.abs(app.tuned_freq_hz - app.center_freq_hz) > 0.44 * fs_work {
		// In multi-hop wideband bands (e.g. FM Broadcast 87.5-108 MHz with tuned=97.4 MHz),
		// start immediately on the tile covering tuned_freq_hz instead of leaving it silent!
		half := 0.5 * usable_span
		c := math.clamp(app.tuned_freq_hz, app.cfg.start_freq_hz + half, max(app.cfg.start_freq_hz + half, app.cfg.stop_freq_hz - half))
		app.center_freq_hz = c
		app.tile_index = math.clamp(int(math.floor((app.tuned_freq_hz - app.cfg.start_freq_hz) / usable_span)), 0, tiles - 1)
		spectrum_reset_integration(&app.spec, fs_work, app.center_freq_hz)
	}
	ddc_set_offset(&app.ddc, (app.tuned_freq_hz + app.clarifier_hz) - app.center_freq_hz)
	demod_set_wbfm_params(&app.demod, fs_work, (app.tuned_freq_hz + app.clarifier_hz) - app.center_freq_hz)
	app_sync_custom_filter(app)
}

// Overlap / hysteresis edge margin for continuous VFO adjacent-window shifts (~5% of usable span, 50..250 kHz).
vfo_edge_margin_hz :: proc(usable_span: f64) -> f64 {
	return math.clamp(0.05 * usable_span, 50_000.0, 250_000.0)
}

// Computes a full usable-span VFO window around target_hz with a slight positive LO offset
// so target_hz sits cleanly clear of the Zero-IF DC blocker notch at center_freq_hz.
vfo_compute_centered_window :: proc(target_hz, sample_rate_hz: f64) -> (lo_hz, hi_hz, center_hz: f64) {
	fs_adc := math.clamp(sample_rate_hz, SDR_MIN_RATE_HZ, SDR_MAX_RATE_HZ)
	usable := sdr_usable_span_for_rate(fs_adc)
	t := math.clamp(target_hz, SDR_MIN_FREQ_HZ, SDR_MAX_FREQ_HZ)
	dc_off := min(120_000.0, 0.05 * usable)
	lo := t - 0.5 * usable + dc_off
	hi := lo + usable
	if lo < SDR_MIN_FREQ_HZ {
		lo = SDR_MIN_FREQ_HZ
		hi = min(SDR_MAX_FREQ_HZ, lo + usable)
	} else if hi > SDR_MAX_FREQ_HZ {
		hi = SDR_MAX_FREQ_HZ
		lo = max(SDR_MIN_FREQ_HZ, hi - usable)
	}
	return lo, hi, 0.5 * (lo + hi)
}

// Computes the exact contiguous next adjacent higher (dir >= 0) or lower (dir < 0) SDR spectrum window
// matching the active sample rate's usable span, anchored strictly at edge_hz (cur_hi for UP -> [cur_hi..cur_hi+usable],
// cur_lo for DOWN -> [cur_lo-usable..cur_lo]) so consecutive pages follow a strict monotonic sequence with zero jump-back!
vfo_compute_adjacent_window :: proc(edge_hz: f64, dir: int, sample_rate_hz: f64) -> (lo_hz, hi_hz, center_hz: f64) {
	fs_adc := math.clamp(sample_rate_hz, SDR_MIN_RATE_HZ, SDR_MAX_RATE_HZ)
	usable := sdr_usable_span_for_rate(fs_adc)
	e := math.clamp(edge_hz, SDR_MIN_FREQ_HZ, SDR_MAX_FREQ_HZ)
	lo, hi: f64
	if dir >= 0 {
		lo = e
		hi = lo + usable
	} else {
		hi = e
		lo = hi - usable
	}
	if lo < SDR_MIN_FREQ_HZ {
		lo = SDR_MIN_FREQ_HZ
		hi = min(SDR_MAX_FREQ_HZ, lo + usable)
	} else if hi > SDR_MAX_FREQ_HZ {
		hi = SDR_MAX_FREQ_HZ
		lo = max(SDR_MIN_FREQ_HZ, hi - usable)
	}
	return lo, hi, 0.5 * (lo + hi)
}

// Schedules fast automatic fixed-gain recalibration when moving across bands (e.g. 27 MHz <-> FM <-> Airband <-> HF)
// so the RSP never hard-clips into IMD ghosts on loud FM towers or goes deaf on quieter VHF/HF bands!
app_maybe_schedule_auto_gain :: proc(app: ^App_State) {
	if !app.auto_gain_managed || app.cfg.use_simulator || app.iq_replay.active || !app.sdr_dev.streaming {
		return
	}
	if app.cfg.gain_policy != .Fixed_Locked {
		return
	}
	cur_notch := app.sdr_dev.fm_notch_active
	notch_flipped := (cur_notch != app.last_cal_fm_notch)
	big_jump := (app.last_cal_center_hz <= 0.0) ||
	            (math.abs(app.center_freq_hz - app.last_cal_center_hz) > 12_000_000.0) ||
	            (app.center_freq_hz > app.last_cal_center_hz * 1.35) ||
	            (app.center_freq_hz < app.last_cal_center_hz * 0.74)
	if notch_flipped || big_jump {
		app.need_auto_gain_recal = true
	}
}

// Applies a continuous-VFO SDR window [lo_hz..hi_hz] centered at center_hz synchronously under app.mutex.
// Keeps clean flat working baseband (tiles=1), retunes SDRplay/simulator immediately, resets blanker &
// widely-linear I/Q mirror canceller, and schedules post-PLL settle flush & band auto-gain if needed.
app_apply_vfo_window :: proc(app: ^App_State, lo_hz, hi_hz, center_hz: f64) {
	app.cfg.mode            = .Wideband_Scan
	app.cfg.active_band_idx = CUSTOM_FILTER_BAND_SLOTS - 1
	app.cfg.start_freq_hz   = lo_hz
	app.cfg.stop_freq_hz    = hi_hz

	span := max(1000.0, hi_hz - lo_hz)
	exp_fs, exp_decim, _, _ := choose_baseband_plan(&app.cfg)
	need_reconfig := (app.base_decim != exp_decim) || (math.abs(app.fs_work - exp_fs) > 1.0) || (app.tile_total != 1)

	saved_tuned := app.tuned_freq_hz
	if need_reconfig {
		app_configure_baseband(app)
		app.center_freq_hz = center_hz
		app.tile_locked    = true
		app.tuned_freq_hz  = saved_tuned
		spectrum_reset_integration(&app.spec, app.fs_work, center_hz)
	} else {
		app.center_freq_hz = center_hz
		app.tile_index     = 0
		app.tile_total     = 1
		app.tile_locked    = true
		app.tile_start_ms  = now_unix_ms()
		app_sync_dbm_offset(app)
		spectrum_reset_integration(&app.spec, app.fs_work, center_hz)
		zoom_reset(&app.zoom)
		audio_nr_reset(&app.audio_nr)
		audio_nr_reset(&app.audio_nr_r)
	}

	eff_rx := app.tuned_freq_hz + app.clarifier_hz
	if eff_rx >= lo_hz && eff_rx <= hi_hz {
		off := eff_rx - app.center_freq_hz
		ddc_set_offset(&app.ddc, off)
		demod_set_wbfm_params(&app.demod, app.fs_work, off)
	}
	app_sync_custom_filter(app)

	impulse_blanker_reset(&app.blanker)
	iq_balance_reset(&app.iq_bal)
	app.iq_cal_post_reset_done = false
	morse_decoder_reset(&app.morse)
	tracker_clear(&app.tracker)
	app.wb_ring_clear = true
	app.need_reset    = false

	if app.cfg.use_simulator && !app.iq_replay.active {
		sim_destroy(&app.sim)
		app.sim = sim_init(app.fs_work, app.center_freq_hz, app.cfg.mode, app.cfg.start_freq_hz, app.cfg.stop_freq_hz)
		app.retune_settle_ms = 0
	} else if !app.cfg.use_simulator && !app.iq_replay.active && app.sdr_dev.streaming {
		_ = sdr_input_retune(&app.sdr_dev, app.center_freq_hz, span)
		app.retune_settle_ms = now_unix_ms() + 120
		app_maybe_schedule_auto_gain(app)
	}
}

// Ensures tuned_freq_hz sits cleanly inside the active VFO window (clamping to the nearest edge,
// never jumping across half a page to center when cancelling or finishing a multi-hop seek!).
app_vfo_snap_tuned_in_window :: proc(app: ^App_State) {
	if app.tuned_freq_hz >= app.cfg.start_freq_hz && app.tuned_freq_hz <= app.cfg.stop_freq_hz {
		return
	}
	safe_hz := math.clamp(app.tuned_freq_hz, app.cfg.start_freq_hz, app.cfg.stop_freq_hz)
	app.tuned_freq_hz = safe_hz
	app.clarifier_hz  = 0.0
	if app.cfg.demod_mode == .Auto {
		app.active_demod = default_demod_for_freq(safe_hz)
	}
	off := app.tuned_freq_hz - app.center_freq_hz
	ddc_set_offset(&app.ddc, off)
	demod_set_wbfm_params(&app.demod, app.fs_work, off)
	zoom_reset(&app.zoom)
	demod_reset(&app.demod)
	app.rds_anchor_freq_hz = app.tuned_freq_hz
	demod_trigger_tune_fade(&app.demod)
	audio_output_trigger_micro_fade(&app.audio_out)
}

// Enters continuous ICOM IC-R9500-style VFO mode at freq_hz (triggered by 'g <freq>').
// Frames the full active SDR sample rate's usable spectrum span so </> and Shift+</> tune seamlessly across adjacent windows.
app_enter_vfo_frequency :: proc(app: ^App_State, freq_hz: f64) {
	target := math.clamp(freq_hz, SDR_MIN_FREQ_HZ, SDR_MAX_FREQ_HZ)
	if app.iq_replay.active {
		app.vfo_free_tune = false
		app_tune_to_frequency(app, target, true)
		return
	}

	usable := sdr_usable_span_for_rate(app.cfg.sample_rate_hz)
	edge_guard := max(150_000.0, vfo_edge_margin_hz(usable))
	dc_guard := 100_000.0 if is_inside_pt_fm_band(target) else 20_000.0
	exp_fs, exp_decim, _, _ := choose_baseband_plan(&app.cfg)
	already_vfo_win := app.vfo_free_tune &&
	                   app.cfg.mode == .Wideband_Scan &&
	                   app.tile_total == 1 &&
	                   app.base_decim == exp_decim &&
	                   math.abs(app.fs_work - exp_fs) <= 1.0 &&
	                   math.abs((app.cfg.stop_freq_hz - app.cfg.start_freq_hz) - usable) <= 2000.0 &&
	                   target >= app.cfg.start_freq_hz + edge_guard &&
	                   target <= app.cfg.stop_freq_hz - edge_guard &&
	                   math.abs(target - app.center_freq_hz) >= dc_guard &&
	                   math.abs(target - app.center_freq_hz) <= 0.44 * app.fs_work

	app.vfo_free_tune = true
	if already_vfo_win {
		app_tune_to_frequency(app, target, true)
		return
	}

	app.tuned_freq_hz    = target
	app.clarifier_hz     = 0.0
	app.manual_tune_lock = true
	app.active_mem_slot  = 0
	app.seek_dir         = 0
	if app.cfg.demod_mode == .Auto {
		app.active_demod = default_demod_for_freq(target)
	}
	lo, hi, center := vfo_compute_centered_window(target, app.cfg.sample_rate_hz)
	app_apply_vfo_window(app, lo, hi, center)

	demod_reset(&app.demod)
	app.rds_anchor_freq_hz = app.tuned_freq_hz
	demod_trigger_tune_fade(&app.demod)
	audio_output_trigger_micro_fade(&app.audio_out)
}

// Tune audio & zoom DDC directly to any target frequency (works in CB, Bounded Scan, AND Continuous VFO!).
// Automatically retunes SDR hardware if target lies outside the current baseband capture span,
// and applies a soft anti-pop micro fade-out / fade-in (~18 ms) to eliminate clicks and booms.
app_tune_to_frequency :: proc(app: ^App_State, freq_hz: f64, manual_lock: bool) {
	prev_freq := app.tuned_freq_hz
	app.tuned_freq_hz = math.clamp(freq_hz, SDR_MIN_FREQ_HZ, SDR_MAX_FREQ_HZ)
	app.clarifier_hz = 0.0
	app.manual_tune_lock = manual_lock
	app.active_mem_slot = 0
	if manual_lock {
		app.seek_dir = 0
	}

	// If target frequency is outside current baseband view, shift LO & scan span cleanly!
	half_clean := 0.44 * app.fs_work
	lo_changed := false
	if app.vfo_free_tune && !app.iq_replay.active {
		if app.tuned_freq_hz > app.cfg.stop_freq_hz ||
		   app.tuned_freq_hz < app.cfg.start_freq_hz ||
		   math.abs(app.tuned_freq_hz - app.center_freq_hz) > half_clean {
			lo_changed = true
			usable := sdr_usable_span_for_rate(app.cfg.sample_rate_hz)
			new_lo, new_hi, new_c: f64
			if app.tuned_freq_hz > app.cfg.stop_freq_hz && (app.tuned_freq_hz - app.cfg.stop_freq_hz) <= usable {
				new_lo, new_hi, new_c = vfo_compute_adjacent_window(app.cfg.stop_freq_hz, +1, app.cfg.sample_rate_hz)
			} else if app.tuned_freq_hz < app.cfg.start_freq_hz && (app.cfg.start_freq_hz - app.tuned_freq_hz) <= usable {
				new_lo, new_hi, new_c = vfo_compute_adjacent_window(app.cfg.start_freq_hz, -1, app.cfg.sample_rate_hz)
			} else {
				new_lo, new_hi, new_c = vfo_compute_centered_window(app.tuned_freq_hz, app.cfg.sample_rate_hz)
			}
			app_apply_vfo_window(app, new_lo, new_hi, new_c)
		}
	} else if math.abs(app.tuned_freq_hz - app.center_freq_hz) > half_clean {
		lo_changed = true
		if app.cfg.mode == .CB_Portugal && (app.tuned_freq_hz < CB_PORTUGAL_START_HZ - 5000.0 || app.tuned_freq_hz > CB_PORTUGAL_STOP_HZ + 5000.0) {
			// User manually tuned outside CB while in CB mode -> seamlessly switch to Wideband Scan around target!
			app.cfg.mode = .Wideband_Scan
			app.cfg.start_freq_hz = max(SDR_MIN_FREQ_HZ, app.tuned_freq_hz - 240_000.0)
			app.cfg.stop_freq_hz  = app.tuned_freq_hz + 240_000.0
			app.need_reset = true
		} else if app.tuned_freq_hz < app.cfg.start_freq_hz || app.tuned_freq_hz > app.cfg.stop_freq_hz {
			// Outside current scan range -> center a clean window on target (preserving width up to 2 MHz)
			cur_span := math.clamp(app.cfg.stop_freq_hz - app.cfg.start_freq_hz, 450_000.0, 2_000_000.0)
			// If landing inside Portugal CB while in Scan mode, frame all 40 CB channels nicely!
			if cb_portugal_find_channel(app.tuned_freq_hz) > 0 {
				app.cfg.start_freq_hz = CB_PORTUGAL_START_HZ
				app.cfg.stop_freq_hz  = CB_PORTUGAL_STOP_HZ
			} else {
				app.cfg.start_freq_hz = max(SDR_MIN_FREQ_HZ, app.tuned_freq_hz - 0.5 * cur_span)
				app.cfg.stop_freq_hz  = app.tuned_freq_hz + 0.5 * cur_span
			}
			app.need_reset = true
		} else {
			// Inside multi-hop scan range -> jump hardware tile directly to target, sync tile_index & lock tile!
			usable := sdr_usable_span_for_rate(app.cfg.sample_rate_hz)
			app.center_freq_hz = app.tuned_freq_hz
			if app.tile_total > 1 {
				app.tile_index = math.clamp(int(math.floor((app.tuned_freq_hz - app.cfg.start_freq_hz) / usable)), 0, app.tile_total - 1)
			}
			app.tile_locked = true
			spectrum_reset_integration(&app.spec, app.fs_work, app.center_freq_hz)
			if !app.cfg.use_simulator && app.sdr_dev.streaming {
				_ = sdr_input_retune(&app.sdr_dev, app.center_freq_hz, app.cfg.stop_freq_hz - app.cfg.start_freq_hz)
				app.retune_settle_ms = now_unix_ms() + 120
			}
		}
	}

	hop_hz := math.abs(app.tuned_freq_hz - prev_freq)
	if app.cfg.demod_mode == .Auto && manual_lock {
		if lo_changed || hop_hz > 3000.0 || default_demod_for_freq(app.tuned_freq_hz) != default_demod_for_freq(prev_freq) {
			app.active_demod = default_demod_for_freq(app.tuned_freq_hz)
		}
	}

	off := app.tuned_freq_hz - app.center_freq_hz
	ddc_set_offset(&app.ddc, off)
	demod_set_wbfm_params(&app.demod, app.fs_work, off)
	zoom_reset(&app.zoom)

	// Trigger smooth anti-pop micro fade-out -> flush -> fade-in (~18 ms total)!
	if lo_changed || hop_hz > 50_000.0 {
		demod_reset(&app.demod)
		app.rds_anchor_freq_hz = app.tuned_freq_hz
	} else if hop_hz >= 25_000.0 || math.abs(app.tuned_freq_hz - app.rds_anchor_freq_hz) >= 45_000.0 {
		fm_stereo_rds_reset(&app.demod.fm_mpx)
		app.rds_anchor_freq_hz = app.tuned_freq_hz
	}
	demod_trigger_tune_fade(&app.demod)
	audio_output_trigger_micro_fade(&app.audio_out)
}

// Tunes the receiver directly to Portugal CB channel 1..40 and updates status message.
app_tune_cb_channel :: proc(app: ^App_State, channel: int) {
	ch := math.clamp(channel, 1, CB_NUM_CHANNELS)
	if info, ok := cb_portugal_channel_info(ch); ok {
		app.vfo_free_tune = false
		app_tune_to_frequency(app, info.freq_hz, true)
		app.status_msg = fmt.tprintf("Tuned Portugal CB CH%02d (%.3f MHz - %s)", info.number, info.freq_hz / 1e6, info.tag)
	}
}

// Smooth, click-free, phase-continuous Clarifier (RIT) fine frequency adjustment.
// Shifts the DDC/WBFM NCO WITHOUT resetting demodulator or clearing audio ring buffers
// so LSB/USB voices glide smoothly into natural speech pitch!
app_set_clarifier :: proc(app: ^App_State, new_clar_hz: f64) {
	app.clarifier_hz = math.clamp(new_clar_hz, -CLARIFIER_MAX_HZ, CLARIFIER_MAX_HZ)
	app.manual_tune_lock = true
	eff_rx := app.tuned_freq_hz + app.clarifier_hz
	off := eff_rx - app.center_freq_hz
	ddc_set_offset(&app.ddc, off)
	demod_set_wbfm_params(&app.demod, app.fs_work, off)
	app.status_msg = fmt.tprintf(
		"Clarifier: %+.0f Hz (step %.0f Hz) -> RX %.6f MHz [%s]",
		app.clarifier_hz, app.cfg.clarifier_step_hz, eff_rx / 1e6, demod_mode_name(app.active_demod),
	)
}

// Visually nudges the tuned RF filter's left wall (freq_start, is_end=false) or right wall (freq_end, is_end=true)
// LEFT (dir=-1) or RIGHT (dir=+1), updating the live complex FIR filter immediately and redrawing the spectrum!
app_nudge_rf_filter_edge :: proc(app: ^App_State, is_end: bool, dir: int) {
	eff_demod := app.active_demod
	if eff_demod == .Auto {
		eff_demod = default_demod_for_freq(app.tuned_freq_hz)
	}
	v_lo, v_hi := compute_spectrum_view_bounds(&app.cfg, app.center_freq_hz, app.fs_work, app.tuned_freq_hz, app.clarifier_hz)
	flt := app_cfg_active_filter(&app.cfg)
	lo, hi, bw, step := rf_filter_nudge_bounds(flt, eff_demod, v_hi - v_lo, is_end, dir)

	flt.enabled       = true
	flt.is_passband   = true
	flt.freq_start_hz = lo
	flt.freq_end_hz   = hi
	flt.bw_hz         = bw
	flt.taps          = custom_filter_auto_taps(bw)
	app_sync_custom_filter(app)

	eff_rx := app.tuned_freq_hz + app.clarifier_hz
	edge_lbl := "freq_end ']' " if is_end else "freq_start '['"
	dir_lbl  := "RIGHT" if dir > 0 else "LEFT"
	app.status_msg = fmt.tprintf(
		"RF Filter %s %s (%s): [%s] (%.4f..%.4f MHz | BW %s)",
		edge_lbl, dir_lbl, format_bw_short(step),
		format_custom_filter_short(flt),
		(eff_rx + lo) / 1e6, (eff_rx + hi) / 1e6, format_bw_short(bw),
	)
}

// Applies a selected Band_Preset (bounds, mode, default demod, tune freq) and restores its band custom filter.
app_apply_band_preset :: proc(app: ^App_State, preset: Band_Preset, band_idx: int) {
	app.cfg.mode            = preset.mode
	app.cfg.active_band_idx = band_idx
	app.cfg.start_freq_hz   = preset.start_hz
	app.cfg.stop_freq_hz    = preset.stop_hz
	app.cfg.demod_mode      = preset.default_demod
	app.tuned_freq_hz       = preset.default_tune
	app.clarifier_hz        = 0.0
	app.manual_tune_lock    = true
	app.active_mem_slot     = 0
	app.seek_dir            = 0
	app.vfo_free_tune       = false
	usable_span             := sdr_usable_span_for_rate(app.cfg.sample_rate_hz)
	app.tile_locked         = (preset.stop_hz - preset.start_hz) > usable_span
	app.need_reset          = true
	demod_trigger_tune_fade(&app.demod)
	audio_output_trigger_micro_fade(&app.audio_out)
	flt := app_cfg_active_filter(&app.cfg)
	flt_note := fmt.tprintf(" | CustomFilt:%s", format_custom_filter_short(flt)) if flt.enabled else ""
	app.status_msg = fmt.tprintf(
		"Band: %s (%.3f..%.3f MHz) | Tuned %.4f MHz [%s]%s",
		preset.description, preset.start_hz / 1e6, preset.stop_hz / 1e6,
		preset.default_tune / 1e6, demod_mode_name(preset.default_demod), flt_note,
	)
}

// Captures the exact known startup receiver state so pressing 'R' can restore it cleanly at any time.
app_capture_startup_snapshot :: proc(app: ^App_State) {
	app.startup_snap = Startup_Snapshot{
		valid             = true,
		cfg               = app.cfg,
		center_freq_hz    = app.center_freq_hz,
		tuned_freq_hz     = app.tuned_freq_hz,
		clarifier_hz      = app.clarifier_hz,
		manual_tune_lock  = app.manual_tune_lock,
		active_demod      = app.active_demod,
		tile_locked       = app.tile_locked,
		vfo_free_tune     = app.vfo_free_tune,
		auto_gain_managed = app.auto_gain_managed,
	}
}

// Applies hardware SDRplay settings (rate, antenna, gain, FM notch) if a live device is streaming.
app_sync_hardware_to_cfg :: proc(app: ^App_State) {
	if app.cfg.use_simulator || app.iq_replay.active || !app.sdr_dev.streaming {
		return
	}
	span := max(200_000.0, app.cfg.stop_freq_hz - app.cfg.start_freq_hz)
	if math.abs(app.sdr_dev.sample_rate_hz - app.cfg.sample_rate_hz) >= 1000.0 {
		_, _ = sdr_input_set_sample_rate(&app.sdr_dev, app.cfg.sample_rate_hz, span)
	}
	if app.sdr_dev.antenna_port != app.cfg.antenna_port {
		_, _ = sdr_input_set_antenna(&app.sdr_dev, app.cfg.antenna_port)
	}
	if app.sdr_dev.gain_policy != app.cfg.gain_policy ||
	   app.sdr_dev.if_gr_db != app.cfg.if_gr_db ||
	   app.sdr_dev.lna_state != app.cfg.lna_state {
		_ = sdr_input_update_gain(&app.sdr_dev, app.cfg.gain_policy, app.cfg.if_gr_db, app.cfg.lna_state)
	}
	if app.sdr_dev.fm_notch_mode != app.cfg.fm_notch_mode {
		_ = sdr_input_set_fm_notch_mode(&app.sdr_dev, app.cfg.fm_notch_mode)
	}
}

// Resets the receiver cleanly back to the exact known startup snapshot (freq, mode, filters, gain, hardware).
app_reset_to_startup_state :: proc(app: ^App_State) {
	if !app.startup_snap.valid {
		return
	}
	if app.iq_replay.active {
		iq_replay_close(&app.iq_replay)
	}
	// Preserve runtime-only transport/file paths while restoring all tuning/DSP/hardware settings
	keep_sim  := app.cfg.use_simulator
	keep_pln  := app.cfg.plain_output
	keep_hl   := app.cfg.headless_seconds
	keep_log  := app.cfg.log_file_path
	keep_memp := app.cfg.memories_file_path

	app.cfg                  = app.startup_snap.cfg
	app.cfg.use_simulator    = keep_sim
	app.cfg.plain_output     = keep_pln
	app.cfg.headless_seconds = keep_hl
	app.cfg.log_file_path    = keep_log
	app.cfg.memories_file_path = keep_memp

	app.tuned_freq_hz     = app.startup_snap.tuned_freq_hz
	app.clarifier_hz      = app.startup_snap.clarifier_hz
	app.manual_tune_lock  = app.startup_snap.manual_tune_lock
	app.active_demod      = app.startup_snap.active_demod
	app.tile_locked       = app.startup_snap.tile_locked
	app.vfo_free_tune     = app.startup_snap.vfo_free_tune
	app.auto_gain_managed = app.startup_snap.auto_gain_managed
	app.active_mem_slot   = 0
	app.seek_dir          = 0
	app.retune_settle_ms  = 0

	app_sync_hardware_to_cfg(app)
	audio_final_bpf_set(&app.audio_bpf, app.cfg.audio_bpf_enabled, app.cfg.audio_bpf_start_hz, app.cfg.audio_bpf_end_hz)
	audio_nr_reset(&app.audio_nr)
	audio_nr_reset(&app.audio_nr_r)
	morse_decoder_reset(&app.morse)
	demod_trigger_tune_fade(&app.demod)
	audio_output_trigger_micro_fade(&app.audio_out)
	app.need_reset = true
	app.status_msg = fmt.tprintf(
		"RESET: Restored known startup state (%.4f MHz | %s | %.1f MSPS %s)",
		app.tuned_freq_hz / 1e6, demod_mode_name(app.cfg.demod_mode),
		app.cfg.sample_rate_hz / 1e6, antenna_port_name(app.cfg.antenna_port),
	)
}

// Captures the receiver's current frequency, modulation, and every active setting into a Memory_Entry.
app_build_memory_entry :: proc(app: ^App_State, slot: int, name, desc: string) -> Memory_Entry {
	flt := app_cfg_active_filter(&app.cfg)
	saved_demod := app.cfg.demod_mode
	if saved_demod == .Auto && app.active_demod != .Auto {
		saved_demod = app.active_demod
	}
	return Memory_Entry{
		used                  = true,
		slot                  = slot,
		name                  = name,
		description           = desc,
		freq_hz               = app.tuned_freq_hz,
		clarifier_hz          = app.clarifier_hz,
		mode                  = app.cfg.mode,
		band_idx              = app.cfg.active_band_idx,
		start_freq_hz         = app.cfg.start_freq_hz,
		stop_freq_hz          = app.cfg.stop_freq_hz,
		demod                 = saved_demod,
		sample_rate_hz        = app.cfg.sample_rate_hz,
		antenna_port          = app.cfg.antenna_port,
		gain_policy           = app.cfg.gain_policy,
		lna_state             = app.cfg.lna_state,
		if_gr_db              = app.cfg.if_gr_db,
		fm_notch_mode         = app.cfg.fm_notch_mode,
		nr_level              = app.cfg.nr_level,
		squelch_enabled       = app.cfg.squelch_enabled,
		squelch_dbm           = app.cfg.squelch_dbm,
		clarifier_step_hz     = app.cfg.clarifier_step_hz,
		custom_filter_enabled     = flt.enabled,
		custom_filter_is_passband = flt.is_passband,
		custom_filter_start_hz    = flt.freq_start_hz,
		custom_filter_end_hz      = flt.freq_end_hz,
		custom_filter_bw_hz       = flt.bw_hz,
		audio_bpf_enabled     = app.cfg.audio_bpf_enabled,
		audio_bpf_start_hz    = app.cfg.audio_bpf_start_hz,
		audio_bpf_end_hz      = app.cfg.audio_bpf_end_hz,
		integration_sec       = app.cfg.integration_sec,
		impulse_blanker_on    = app.cfg.impulse_blanker_on,
	}
}

// Recalls saved TOML memory slot (1..10000), restoring its frequency, modulation, and every saved setting.
app_recall_memory_slot :: proc(app: ^App_State, slot: int) -> (bool, string) {
	e, ok := memory_bank_get(&app.memories, slot)
	if !ok {
		return false, fmt.tprintf("Memory #%d is empty (saved total: %d | press 'P' to save)", slot, app.memories.count)
	}

	app.seek_dir             = 0
	app.vfo_free_tune        = false
	app.retune_settle_ms     = 0
	app.cfg.mode             = e.mode
	app.cfg.active_band_idx  = math.clamp(e.band_idx, 0, CUSTOM_FILTER_BAND_SLOTS - 1)
	app.cfg.start_freq_hz    = e.start_freq_hz
	app.cfg.stop_freq_hz     = e.stop_freq_hz
	app.cfg.demod_mode       = e.demod
	app.cfg.sample_rate_hz   = math.clamp(e.sample_rate_hz, SDR_MIN_RATE_HZ, SDR_MAX_RATE_HZ)
	app.cfg.antenna_port     = e.antenna_port
	app.cfg.gain_policy      = e.gain_policy
	app.cfg.lna_state        = e.lna_state
	app.cfg.if_gr_db         = e.if_gr_db
	app.cfg.fm_notch_mode    = e.fm_notch_mode
	app.cfg.nr_level         = e.nr_level
	app.cfg.squelch_enabled  = e.squelch_enabled
	app.cfg.squelch_dbm      = e.squelch_dbm
	app.cfg.clarifier_step_hz= e.clarifier_step_hz
	app.cfg.audio_bpf_enabled  = e.audio_bpf_enabled
	app.cfg.audio_bpf_start_hz = e.audio_bpf_start_hz
	app.cfg.audio_bpf_end_hz   = e.audio_bpf_end_hz
	app.cfg.integration_sec    = e.integration_sec
	app.cfg.impulse_blanker_on = e.impulse_blanker_on

	flt := app_cfg_active_filter(&app.cfg)
	flt.enabled       = e.custom_filter_enabled
	flt.is_passband   = e.custom_filter_is_passband
	flt.freq_start_hz = e.custom_filter_start_hz
	flt.freq_end_hz   = e.custom_filter_end_hz
	flt.bw_hz         = e.custom_filter_bw_hz
	flt.taps          = custom_filter_auto_taps(e.custom_filter_bw_hz)

	app.tuned_freq_hz    = e.freq_hz
	app.clarifier_hz     = e.clarifier_hz
	app.active_demod     = e.demod if e.demod != .Auto else default_demod_for_freq(e.freq_hz)
	app.manual_tune_lock = true
	app.tile_locked      = true
	app.active_mem_slot  = slot

	app_sync_hardware_to_cfg(app)
	audio_final_bpf_set(&app.audio_bpf, app.cfg.audio_bpf_enabled, app.cfg.audio_bpf_start_hz, app.cfg.audio_bpf_end_hz)
	audio_nr_reset(&app.audio_nr)
	audio_nr_reset(&app.audio_nr_r)
	morse_decoder_reset(&app.morse)
	demod_trigger_tune_fade(&app.demod)
	audio_output_trigger_micro_fade(&app.audio_out)
	app.need_reset = true

	msg := fmt.tprintf("Recalled MEM #%d [%s]: %.5f MHz %s (LNA=%d GR=%ddB %s)",
		slot, e.name, e.freq_hz / 1e6, demod_mode_name(e.demod),
		e.lna_state, e.if_gr_db, antenna_port_name(e.antenna_port),
	)
	app.status_msg = msg
	return true, msg
}

// Hops hardware/simulator LO to tile_idx during multi-tile peak-lock frequency seeking.
// Tracks monotonic tile entry bounds (seek_start_hz) and keeps tuned_freq_hz strictly inside the new tile
// so overlapping multi-tile bands (e.g. FM 87.5-108 MHz) NEVER jump backwards when seeking DOWN or UP!
app_hop_seek_tile :: proc(app: ^App_State, next_tile: int, dir: int, now_ms: i64) {
	usable_span := sdr_usable_span_for_rate(app.cfg.sample_rate_hz)
	half_clean := 0.45 * app.fs_work
	prev_lo := math.max(app.cfg.start_freq_hz, app.center_freq_hz - half_clean)
	prev_hi := math.min(app.cfg.stop_freq_hz,  app.center_freq_hz + half_clean)
	wrapped := (next_tile < 0) || (next_tile >= app.tile_total)

	app.tile_index = (next_tile + app.tile_total) % max(1, app.tile_total)
	app.tile_start_ms = now_ms
	new_c := app.cfg.start_freq_hz + (f64(app.tile_index) + 0.5) * usable_span
	max_c := app.cfg.stop_freq_hz - 0.5 * usable_span
	if new_c > max_c && max_c > app.cfg.start_freq_hz {
		new_c = max_c
	}
	app.center_freq_hz = new_c
	app.tile_locked = true
	app.wb_ring_clear = true

	new_lo := math.max(app.cfg.start_freq_hz, new_c - half_clean)
	new_hi := math.min(app.cfg.stop_freq_hz,  new_c + half_clean)
	eff_d := app.cfg.demod_mode if app.cfg.demod_mode != .Auto else default_demod_for_freq(new_c)
	skip_guard := 135_000.0 if (eff_d == .WBFM || eff_d == .WBFM_Stereo) else 6_000.0
	if wrapped {
		app.seek_start_hz  = new_lo if dir > 0 else new_hi
		app.seek_origin_hz = (new_lo - 1000.0) if dir > 0 else (new_hi + 1000.0)
	} else if dir > 0 {
		app.seek_start_hz = math.clamp(max(new_lo, max(prev_hi, app.seek_origin_hz + skip_guard)), new_lo, new_hi)
	} else {
		app.seek_start_hz = math.clamp(min(new_hi, min(prev_lo, app.seek_origin_hz - skip_guard)), new_lo, new_hi)
	}
	app.seek_skip_cur = false
	app.tuned_freq_hz = app.seek_start_hz
	app.clarifier_hz  = 0.0
	app.rds_anchor_freq_hz = app.tuned_freq_hz
	off := app.tuned_freq_hz - new_c
	ddc_set_offset(&app.ddc, off)
	demod_set_wbfm_params(&app.demod, app.fs_work, off)

	impulse_blanker_reset(&app.blanker)
	iq_balance_reset(&app.iq_bal)
	app.iq_cal_post_reset_done = false
	spectrum_reset_integration(&app.spec, app.fs_work, new_c)
	if !app.cfg.use_simulator && !app.iq_replay.active && app.sdr_dev.streaming {
		_ = sdr_input_retune(&app.sdr_dev, new_c, app.cfg.stop_freq_hz - app.cfg.start_freq_hz)
		app.retune_settle_ms = now_ms + 120
		app_maybe_schedule_auto_gain(app)
	}
	demod_trigger_tune_fade(&app.demod)
	audio_output_trigger_micro_fade(&app.audio_out)
}

// Hops SDRplay/simulator LO to the exact contiguous next adjacent higher (dir > 0) or lower (dir < 0)
// usable SDR window during continuous-VFO peak-lock seek. Immediately advances tuned_freq_hz monotonically
// into the new window so pressing Arrow Left/Right or Esc mid-hop NEVER jumps backwards!
app_hop_vfo_seek_window :: proc(app: ^App_State, dir: int, now_ms: i64) -> bool {
	cur_lo := app.cfg.start_freq_hz
	cur_hi := app.cfg.stop_freq_hz
	if dir > 0 && cur_hi >= SDR_MAX_FREQ_HZ - 1000.0 {
		return false
	}
	if dir < 0 && cur_lo <= SDR_MIN_FREQ_HZ + 1000.0 {
		return false
	}
	edge := cur_hi if dir > 0 else cur_lo
	new_lo, new_hi, new_c := vfo_compute_adjacent_window(edge, dir, app.cfg.sample_rate_hz)
	if math.abs(new_c - app.center_freq_hz) < 1000.0 {
		return false
	}

	eff_d := app.cfg.demod_mode if app.cfg.demod_mode != .Auto else default_demod_for_freq(edge)
	skip_guard := 135_000.0 if (eff_d == .WBFM || eff_d == .WBFM_Stereo) else 6_000.0
	if dir > 0 {
		app.seek_start_hz = math.clamp(max(new_lo, app.seek_origin_hz + skip_guard), new_lo, new_hi)
	} else {
		app.seek_start_hz = math.clamp(min(new_hi, app.seek_origin_hz - skip_guard), new_lo, new_hi)
	}
	app.seek_skip_cur = false
	app.tuned_freq_hz = app.seek_start_hz
	app.clarifier_hz  = 0.0
	if app.cfg.demod_mode == .Auto {
		app.active_demod = default_demod_for_freq(app.tuned_freq_hz)
	}
	app.rds_anchor_freq_hz = app.tuned_freq_hz

	app_apply_vfo_window(app, new_lo, new_hi, new_c)
	app.tile_start_ms = now_ms
	demod_reset(&app.demod)
	demod_trigger_tune_fade(&app.demod)
	audio_output_trigger_micro_fade(&app.audio_out)
	return true
}

// Starts a forward (+1) or backward (-1) peak-lock frequency seek that finds the next signal,
// climbs to its exact strongest peak point, tunes cleanly with micro-fade, and stops there.
// In continuous VFO mode (entered via 'g <freq>'), reaching the window edge seamlessly retunes
// the SDRplay hardware to the exact contiguous next adjacent higher/lower SDR spectrum window.
app_start_frequency_seek :: proc(app: ^App_State, dir: int) {
	// If a seek in the SAME direction is already actively settling a freshly hopped window/tile,
	// let that monotonic hop finish instead of double-hopping or jumping out of sequence!
	if app.seek_dir == dir && (app.retune_settle_ms > 0 || app.spec.total_frames < 8) {
		return
	}
	if app.vfo_free_tune {
		app_vfo_snap_tuned_in_window(app)
	}
	if app.spec.total_frames >= 2 {
		spectrum_analyze(&app.spec)
	}
	half_clean := 0.45 * app.fs_work
	lo_hz := CB_PORTUGAL_START_HZ if app.cfg.mode == .CB_Portugal else math.max(app.cfg.start_freq_hz, app.center_freq_hz - half_clean)
	hi_hz := CB_PORTUGAL_STOP_HZ  if app.cfg.mode == .CB_Portugal else math.min(app.cfg.stop_freq_hz, app.center_freq_hz + half_clean)
	arrow := ">>" if dir > 0 else "<<"
	seek_demod := app.active_demod
	if app.cfg.demod_mode == .Auto && seek_demod == .Auto {
		seek_demod = default_demod_for_freq(app.tuned_freq_hz)
	}

	// 1. Search remaining portion of current baseband window/tile first
	found, pk_hz, pk_dbm, pk_snr, pk_z := spectrum_seek_peak_in_span(
		&app.spec, app.tuned_freq_hz, dir, lo_hz, hi_hz,
		seek_demod, app.cfg.squelch_enabled, app.cfg.squelch_dbm, true,
	)
	if found {
		app_tune_to_frequency(app, pk_hz, true)
		app.tile_locked = true
		app.seek_dir = 0
		ch := cb_portugal_find_channel(pk_hz)
		if ch > 0 {
			app.status_msg = fmt.tprintf("Seek %s PEAK LOCKED: %.5f MHz (CB CH%02d | %+.1fdBm SNR %+.1fdB Z=%.1f)", arrow, pk_hz / 1e6, ch, pk_dbm, pk_snr, pk_z)
		} else {
			app.status_msg = fmt.tprintf("Seek %s PEAK LOCKED: %.5f MHz (%+.1fdBm | SNR %+.1fdB | Z=%.1f)", arrow, pk_hz / 1e6, pk_dbm, pk_snr, pk_z)
		}
		return
	}

	// 2. Continuous VFO mode ('g <freq>'): advance SDRplay hardware to the exact contiguous adjacent higher/lower window!
	if app.vfo_free_tune && !app.iq_replay.active {
		now_ms := now_unix_ms()
		app.seek_origin_hz = app.tuned_freq_hz
		if app_hop_vfo_seek_window(app, dir, now_ms) {
			app.seek_dir        = dir
			app.seek_tiles_left = VFO_MAX_EMPTY_HOPS
			wait_ms: i64        = 620 if (!app.cfg.use_simulator && app.sdr_dev.streaming) else 350
			app.seek_wait_ms    = now_ms + wait_ms
			app.status_msg = fmt.tprintf(
				"VFO Seek %s retuned SDR -> %.3f..%.3f MHz (%.2f MSPS)... [Esc to cancel]",
				arrow, app.cfg.start_freq_hz / 1e6, app.cfg.stop_freq_hz / 1e6, app.cfg.sample_rate_hz / 1e6,
			)
		} else {
			app.seek_dir = 0
			lim_hz := SDR_MAX_FREQ_HZ if dir > 0 else SDR_MIN_FREQ_HZ
			app.status_msg = fmt.tprintf("VFO Seek %s: reached SDR hardware limit (%.3f MHz)", arrow, lim_hz / 1e6)
		}
		return
	}

	// 3. If bounded single-tile span, wrap around once from opposite edge
	if app.tile_total <= 1 {
		found2, pk2, dbm2, snr2, z2 := spectrum_seek_peak_in_span(
			&app.spec, lo_hz if dir > 0 else hi_hz, dir, lo_hz, hi_hz,
			seek_demod, app.cfg.squelch_enabled, app.cfg.squelch_dbm, false,
		)
		if found2 {
			app_tune_to_frequency(app, pk2, true)
			app.tile_locked = true
			app.seek_dir = 0
			app.status_msg = fmt.tprintf("Seek %s (wrapped) PEAK LOCKED: %.5f MHz (%+.1fdBm | SNR %+.1fdB | Z=%.1f)", arrow, pk2 / 1e6, dbm2, snr2, z2)
		} else {
			app.seek_dir = 0
			app.status_msg = fmt.tprintf("Seek %s: no signal above threshold in span", arrow)
		}
		return
	}

	// 4. Multi-tile bounded wideband span (e.g. FM 87.5-108 MHz): hop to next tile monotonically!
	now_ms := now_unix_ms()
	app.seek_origin_hz = app.tuned_freq_hz
	app_hop_seek_tile(app, app.tile_index + dir, dir, now_ms)
	app.seek_dir        = dir
	app.seek_tiles_left = app.tile_total
	app.seek_wait_ms    = now_ms + 620
	app.status_msg = fmt.tprintf(
		"Seek %s scanning Tile %d/%d (%.2f MHz)... [Esc to cancel]",
		arrow, app.tile_index + 1, app.tile_total, app.center_freq_hz / 1e6,
	)
}

// Snapshots live DSP, decoder, recorder, and tracker telemetry into a UI_Context for rendering.
app_make_ui_context :: proc(app: ^App_State) -> UI_Context {
	fm_notch_on := should_enable_fm_notch(app.cfg.fm_notch_mode, app.center_freq_hz)
	if !app.cfg.use_simulator && app.sdr_dev.streaming {
		fm_notch_on = app.sdr_dev.fm_notch_active
	}

	rds_s := ""
	if app.active_demod == .WBFM || app.active_demod == .WBFM_Stereo || is_inside_pt_fm_band(app.tuned_freq_hz) {
		rds_s = rds_format_banner(&app.demod.fm_mpx, app.rds_banner_buf[:])
	}

	sel := tracker_find_selected(&app.tracker)
	show_morse := (app.active_demod == .CW) || (sel != nil && sel.mod == .CW_Morse)
	iq_act, iq_gb, iq_rec_s, iq_max_s := iq_ring_stats(&app.iq_ring)
	aud_act, aud_rec_s, aud_max_s := audio_ring_stats(&app.aud_ring)

	rname := ""
	if app.iq_replay.active {
		rname = app.iq_replay.path
		if slash := strings.last_index(rname, "/"); slash >= 0 && slash + 1 < len(rname) {
			rname = rname[slash + 1:]
		}
	}

	mem_name := ""
	mem_desc := ""
	if app.active_mem_slot > 0 {
		if me, ok_me := memory_bank_get(&app.memories, app.active_mem_slot); ok_me {
			mem_name = me.name
			mem_desc = me.description
		}
	}

	return UI_Context{
		cfg             = &app.cfg,
		se              = &app.spec,
		tr              = &app.tracker,
		cb_metrics      = &app.cb_metrics,
		device_desc     = fmt.tprintf("REPLAY:%s", rname) if app.iq_replay.active else app.device_desc,
		adc_peak_dbfs   = -24.0 if (app.cfg.use_simulator || app.iq_replay.active) else app.sdr_dev.adc_peak_dbfs,
		overload_count  = 0 if (app.cfg.use_simulator || app.iq_replay.active) else app.sdr_dev.overload_count,
		tuned_freq_hz   = app.tuned_freq_hz,
		clarifier_hz    = app.clarifier_hz,
		squelch_open    = app.demod.squelch_open,
		squelch_rf_dbm  = app.demod.squelch_rf_dbm,
		manual_locked   = app.manual_tune_lock,
		active_demod    = app.active_demod,
		audio_active    = app.audio_out.initialized,
		audio_rms_dbfs  = app.demod.audio_rms_dbfs,
		log_enabled     = app.logger.enabled,
		log_entries     = app.logger.entry_count,
		tile_locked     = app.tile_locked,
		vfo_free_tune   = app.vfo_free_tune,
		tile_index      = app.tile_index,
		tile_total      = app.tile_total,
		fm_notch_on     = fm_notch_on,
		rds_banner      = rds_s,
		show_morse      = show_morse,
		morse_wpm       = app.morse.est_wpm,
		morse_text      = morse_decoder_tail_text(&app.morse, 200),
		morse_sym       = string(app.morse.sym_buf[:app.morse.sym_len]),
		iq_ring_active  = iq_act,
		iq_ring_gb      = iq_gb,
		iq_ring_rec_s   = iq_rec_s,
		iq_ring_max_s   = iq_max_s,
		aud_ring_active = aud_act,
		aud_ring_rec_s  = aud_rec_s,
		aud_ring_max_s  = aud_max_s,
		replay_active   = app.iq_replay.active,
		replay_name     = rname,
		active_mem_slot = app.active_mem_slot,
		active_mem_name = mem_name,
		active_mem_desc = mem_desc,
		mem_count       = app.memories.count,
		seek_dir        = app.seek_dir,
		worker_threads  = app.tracker.worker_threads,
		status_msg      = app.status_msg,
	}
}

// ---------------------------------------------------------------------------
// Background Real-Time DSP Worker Thread (All f64 & complex128)
// ---------------------------------------------------------------------------

// Real-time background thread driving RF ingress, pre-FFT conditioning, spectrum analysis, DDC, demod, decoders & recorders.
dsp_worker_proc :: proc(t: ^thread.Thread) {
	app := (^App_State)(t.data)

	// Working buffers (sized for up to 10.0 MSPS, allocated once outside real-time loop!)
	raw_chunk    :: 60_000 // ~6 ms at 10.0 MSPS, ~10 ms at 6.0 MSPS
	raw_iq       := make([]complex128, raw_chunk)
	defer delete(raw_iq)
	decim_tmp    := make([]complex128, raw_chunk)
	defer delete(decim_tmp)
	work_iq      := make([]complex128, raw_chunk)
	defer delete(work_iq)
	chan_iq      := make([]complex128, 4096)
	defer delete(chan_iq)
	audio_24k_l  := make([]f64, 4096)
	defer delete(audio_24k_l)
	audio_24k_r  := make([]f64, 4096)
	defer delete(audio_24k_r)

	// Rolling wideband baseband IQ ring (524,288 complex128 samples = 8 MB -> 0.87s @ 600 kS/s)
	// fed into the 24-core parallel per-signal modulation classifier on every 400 ms scan!
	wb_ring_cap  :: 524_288
	wb_iq_ring   := make([]complex128, wb_ring_cap)
	defer delete(wb_iq_ring)
	wb_iq_snap   := make([]complex128, wb_ring_cap)
	defer delete(wb_iq_snap)
	wb_ring_head := 0
	wb_ring_cnt  := 0

	last_fast_ms := now_unix_ms()
	last_scan_ms := now_unix_ms()
	last_wf_ms   := now_unix_ms()
	last_iqc_ms  := now_unix_ms()

	for sync.atomic_load_explicit(&app.running, .Acquire) {
		sync.mutex_lock(&app.mutex)

		if app.need_reset {
			app.need_reset = false
			app.wb_ring_clear = false
			wb_ring_head = 0
			wb_ring_cnt = 0
			span := app.cfg.stop_freq_hz - app.cfg.start_freq_hz
			app_configure_baseband(app)
			impulse_blanker_reset(&app.blanker)
			iq_balance_reset(&app.iq_bal)
			app.iq_cal_post_reset_done = false
			morse_decoder_reset(&app.morse)
			if app.cfg.use_simulator && !app.iq_replay.active {
				sim_destroy(&app.sim)
				app.sim = sim_init(app.fs_work, app.center_freq_hz, app.cfg.mode, app.cfg.start_freq_hz, app.cfg.stop_freq_hz)
				app.retune_settle_ms = 0
			} else if !app.cfg.use_simulator && !app.iq_replay.active && app.sdr_dev.streaming {
				_ = sdr_input_retune(&app.sdr_dev, app.center_freq_hz, span)
				app.retune_settle_ms = now_unix_ms() + 120
				app_maybe_schedule_auto_gain(app)
			}
			tracker_clear(&app.tracker)
		}
		if app.wb_ring_clear {
			app.wb_ring_clear = false
			wb_ring_head = 0
			wb_ring_cnt = 0
		}

		// Pull next chunk of complex128 baseband samples (IQ Replay File, Simulator, or Live SDRplay)
		work_n := 0
		replay_pace_ms := 0
		if app.iq_replay.active {
			read_n := math.clamp(int(app.iq_replay.sample_rate_hz * 0.010), 4096, len(raw_iq))
			got := iq_replay_read_complex(&app.iq_replay, raw_iq[:read_n])
			if got > 0 {
				dc_blocker_process_block(&app.dc_blocker, raw_iq[:got])
				app.blanker.enabled = app.cfg.impulse_blanker_on
				impulse_blanker_process_block(&app.blanker, raw_iq[:got])
				if app.base_decim > 2 {
					n1 := cic3_process_block(&app.base_cic, raw_iq[:got], decim_tmp)
					work_n = fir_process_block(&app.base_fir, decim_tmp[:n1], work_iq)
				} else if app.base_decim == 2 {
					work_n = fir_process_block(&app.base_fir, raw_iq[:got], work_iq)
				} else {
					copy(work_iq[:got], raw_iq[:got])
					work_n = got
				}
				replay_pace_ms = max(2, int(math.round(1000.0 * f64(got) / max(1.0, app.iq_replay.sample_rate_hz))))
			}
		} else if app.cfg.use_simulator {
			// Generate ~15 ms of calibrated complex128 RF at working baseband rate
			sim_n := min(len(work_iq), max(512, int(app.fs_work * 0.015)))
			app.sim.sample_rate_hz = app.fs_work
			app.sim.center_freq_hz = app.center_freq_hz
			sim_generate_block(&app.sim, work_iq[:sim_n])
			if app.iq_ring.active {
				iq_ring_push_complex(&app.iq_ring, work_iq[:sim_n], app.fs_work, app.center_freq_hz)
			}
			work_n = sim_n
		} else {
			// Live SDRplay (2..10 MSPS) hardware path
			if sdr_input_check_overload_guard(&app.sdr_dev) {
				app.cfg.if_gr_db = app.sdr_dev.if_gr_db
				app.cfg.lna_state = app.sdr_dev.lna_state
				impulse_blanker_reset(&app.blanker)
				iq_balance_reset(&app.iq_bal)
				app.iq_cal_post_reset_done = false
				spectrum_reset_integration(&app.spec, app.fs_work, app.center_freq_hz)
				zoom_reset(&app.zoom)
				fm_stereo_rds_reset(&app.demod.fm_mpx)
				app.status_msg = fmt.tprintf("ADC overload guard stepped to LNA=%d GR=%ddB (baseline reset)", app.cfg.lna_state, app.cfg.if_gr_db)
			}

			read_n := math.clamp(int(app.cfg.sample_rate_hz * 0.006), 12_000, len(raw_iq))
			got := sdr_input_read_complex(&app.sdr_dev, raw_iq[:read_n])
			if got > 0 {
				// Record raw full-bandwidth IQ into 16/32 GB circular RAM buffer if enabled!
				if app.iq_ring.active {
					iq_ring_push_complex(&app.iq_ring, raw_iq[:got], app.cfg.sample_rate_hz, app.center_freq_hz)
				}
				// Pre-FFT RF noise conditioning in complex128
				dc_blocker_process_block(&app.dc_blocker, raw_iq[:got])
				app.blanker.enabled = app.cfg.impulse_blanker_on
				impulse_blanker_process_block(&app.blanker, raw_iq[:got])

				// Decimate custom fs_adc (2..10 MSPS) -> fs_work
				if app.base_decim > 2 {
					n1 := cic3_process_block(&app.base_cic, raw_iq[:got], decim_tmp)
					work_n = fir_process_block(&app.base_fir, decim_tmp[:n1], work_iq)
				} else if app.base_decim == 2 {
					work_n = fir_process_block(&app.base_fir, raw_iq[:got], work_iq)
				} else {
					copy(work_iq[:got], raw_iq[:got])
					work_n = got
				}

				// Apply 5-tap frequency-dependent widely-linear I/Q mirror canceller at exact fs_work!
				// Cancels MSi001 analog Zero-IF mirror ghosts (e.g. 97.4 -> 99.64 MHz) across full 2..10 MSPS!
				if work_n > 0 {
					iq_balance_process_block(&app.iq_bal, work_iq[:work_n])
				}
			}
		}

		if work_n > 0 {
			app_sync_dbm_offset(app)
			// After live SDRplay LO retune, flush stale pre-PLL-lock USB samples once settle time elapses
			// so phantom peaks from the previous window never contaminate PSD integration or Peak-Lock Seek!
			if app.retune_settle_ms > 0 && now_unix_ms() >= app.retune_settle_ms {
				app.retune_settle_ms = 0
				wb_ring_head = 0
				wb_ring_cnt = 0
				impulse_blanker_reset(&app.blanker)
				spectrum_reset_integration(&app.spec, app.fs_work, app.center_freq_hz)
				zoom_reset(&app.zoom)
			}
			// Append working baseband IQ chunk into rolling wideband ring for 24-core parallel classification
			for i in 0 ..< work_n {
				wb_iq_ring[wb_ring_head] = work_iq[i]
				wb_ring_head = (wb_ring_head + 1) & (wb_ring_cap - 1)
			}
			wb_ring_cnt = min(wb_ring_cap, wb_ring_cnt + work_n)

			// 1. Feed wideband 16384-pt Welch PSD + Spectral Kurtosis engine (syncing QRSS window too!)
			app.spec.integration_s = app.cfg.integration_sec
			app.zoom.integration_s = app.cfg.integration_sec
			_ = spectrum_push_samples(&app.spec, work_iq[:work_n])

			// 1b. Adapt 5-tap widely-linear Zero-IF I/Q mirror equalizer from coherent FFT frames on live hardware!
			if !app.cfg.use_simulator && !app.iq_replay.active && app.iq_bal.enabled &&
			   app.retune_settle_ms == 0 && app.spec.coh_count >= 16 {
				now_iqc := now_unix_ms()
				cadence_iqc: i64 = 90 if !app.iq_cal_post_reset_done else 450
				if now_iqc - last_iqc_ms >= cadence_iqc {
					last_iqc_ms = now_iqc
					if app.spec.noise_floor[app.spec.fft_size / 2] <= 0.0 {
						spectrum_analyze(&app.spec)
					}
					updated_iq := iq_balance_adapt_from_coh_frames(
						&app.iq_bal, app.spec.coh_frames, app.spec.coh_count,
						app.spec.noise_floor, app.spec.win.norm_tone,
					)
					if updated_iq {
						// Clear pre-update coherent snapshots so the next adaptation only measures post-correction residuals!
						app.spec.coh_count = 0
						app.spec.coh_head  = 0
					}
					if !app.iq_cal_post_reset_done && app.iq_bal.update_count >= 2 {
						// Flush the first ~180 ms of pre-cancellation mirror ghost history from Welch PSD once!
						app.iq_cal_post_reset_done = true
						wb_ring_head = 0
						wb_ring_cnt = 0
						spectrum_reset_integration(&app.spec, app.fs_work, app.center_freq_hz)
						tracker_clear(&app.tracker)
					}
				}
			}

			// 2. Feed selected-channel DDC (fs_work -> 24 kS/s complex128) & Audio Demodulator
			//    Uses effective RX frequency = tuned_freq_hz + clarifier_hz (smooth RIT fine tune!)
			eff_rx_hz := app.tuned_freq_hz + app.clarifier_hz
			ddc_offset := eff_rx_hz - app.center_freq_hz
			if math.abs(ddc_offset) < 0.48 * app.fs_work {
				off_delta := math.abs(ddc_offset - app.ddc.offset_hz)
				if off_delta > 0.5 {
					ddc_set_offset(&app.ddc, ddc_offset)
					demod_set_wbfm_params(&app.demod, app.fs_work, ddc_offset)
					if off_delta > 150.0 {
						zoom_reset(&app.zoom)
					}
				}

				// Choose effective demodulator:
				//   - If user chose explicit demod (AM/FM/WBFM/USB/LSB/CW/Sync-AM), obey strictly!
				//   - In AUTO mode: only follow selected track's classification if it matches the
				//     currently tuned frequency (within +/-3 kHz), and NEVER auto-select WBFM Broadcast
				//     outside 64..110 MHz (prevents wideband HF/CB QRN from engaging +/-75 kHz WBFM!).
				eff_demod := app.cfg.demod_mode
				if eff_demod == .Auto {
					sel := tracker_find_selected(&app.tracker)
					if sel != nil && (!app.manual_tune_lock || math.abs(sel.f_center_hz - app.tuned_freq_hz) <= 3000.0) {
						cand := recommended_demod_for_mod(sel.mod)
						if (cand == .WBFM || cand == .WBFM_Stereo) && (app.tuned_freq_hz < 64_000_000.0 || app.tuned_freq_hz > 110_000_000.0) {
							eff_demod = default_demod_for_freq(app.tuned_freq_hz)
						} else {
							eff_demod = cand
						}
					} else {
						eff_demod = default_demod_for_freq(app.tuned_freq_hz)
					}
				}
				prev_demod := app.active_demod
				app.active_demod = eff_demod
				if prev_demod != eff_demod && prev_demod != .Auto {
					// Smooth anti-pop micro-fade whenever effective modulation changes (even in AUTO!)
					demod_trigger_tune_fade(&app.demod)
					audio_output_trigger_micro_fade(&app.audio_out)
				}

				n_ch := ddc_process_block(&app.ddc, work_iq[:work_n], chan_iq)
				if n_ch > 0 {
					// Deep 24 kS/s QRSS Zoom FFT (1.4648 Hz RBW) + I/Q archaeology ring
					zoom_push_samples(&app.zoom, chan_iq[:n_ch])
				}

				n_aud := 0
				bypass_nr_bpf := app_cfg_active_filter(&app.cfg).enabled || app.cfg.audio_bpf_enabled
				if eff_demod == .WBFM || eff_demod == .WBFM_Stereo {
					demod_set_wbfm_params(&app.demod, app.fs_work, ddc_offset)
					want_st := (eff_demod == .WBFM_Stereo)
					n_aud = demod_process_wbfm_stereo_block(&app.demod, work_iq[:work_n], audio_24k_l, audio_24k_r, want_st)
					if n_aud > 0 {
						// Run true Stereo 3-level Ephraim-Malah MMSE-Wiener NR on WBFM too (fixes NR doing nothing in FM!)
						audio_nr_process_block(&app.audio_nr, audio_24k_l[:n_aud], app.cfg.nr_level, bypass_nr_bpf, true)
						if want_st {
							audio_nr_process_block(&app.audio_nr_r, audio_24k_r[:n_aud], app.cfg.nr_level, bypass_nr_bpf, true)
						} else {
							copy(audio_24k_r[:n_aud], audio_24k_l[:n_aud])
						}
					}
				} else if n_ch > 0 {
					n_aud = demod_process_block(&app.demod, eff_demod, chan_iq[:n_ch], audio_24k_l)
					if n_aud > 0 {
						// Preserve user Custom Filter or Final Audio BPF passband by skipping NR's fixed 250..3200 Hz voice biquads!
						audio_nr_process_block(&app.audio_nr, audio_24k_l[:n_aud], app.cfg.nr_level, bypass_nr_bpf, false)
						// Live CW Morse Code decoder when demodulating CW!
						if eff_demod == .CW {
							morse_decoder_process_block(&app.morse, audio_24k_l[:n_aud])
						}
						copy(audio_24k_r[:n_aud], audio_24k_l[:n_aud])
					}
				}

				if n_aud > 0 {
					// FINAL AUDIO STAGE (immediately before output & 1 GB WAV ring):
					// User-adjustable 6th-order Butterworth Audio Bandpass (-36 dB/oct, [freq_start .. freq_end Hz])!
					audio_final_bpf_set(&app.audio_bpf, app.cfg.audio_bpf_enabled, app.cfg.audio_bpf_start_hz, app.cfg.audio_bpf_end_hz)
					audio_final_bpf_process_stereo(&app.audio_bpf, audio_24k_l[:n_aud], audio_24k_r[:n_aud])

					// Feed 1 GB 48 kHz Stereo WAV circular RAM recorder if enabled
					if app.aud_ring.active {
						audio_ring_push_24k_stereo(&app.aud_ring, audio_24k_l[:n_aud], audio_24k_r[:n_aud])
					}

					// Feed real-time 48 kHz Stereo vendor:miniaudio output
					app.audio_out.volume = app.cfg.audio_volume
					app.audio_out.muted  = app.cfg.audio_muted
					audio_output_push_24k_stereo(&app.audio_out, audio_24k_l[:n_aud], audio_24k_r[:n_aud])
				}
			}

			now_ms := now_unix_ms()

			// 3. Fast 50 ms ON/OFF activity timeline update
			if now_ms - last_fast_ms >= 50 {
				last_fast_ms = now_ms
				tracker_update_fast_activity(&app.tracker, &app.spec, now_ms)
			}

			// 4. Periodic archaeological spectrum analysis & 24-core parallel IQ classification (every 400 ms)
			if app.retune_settle_ms == 0 && now_ms - last_scan_ms >= 400 {
				last_scan_ms = now_ms
				spectrum_analyze(&app.spec)
				half_clean := 0.45 * app.fs_work
				scan_lo := math.max(app.cfg.start_freq_hz, app.center_freq_hz - half_clean)
				scan_hi := math.min(app.cfg.stop_freq_hz, app.center_freq_hz + half_clean)
				// Linearize rolling wideband IQ snapshot chronologically for parallel per-signal classification
				wb_slice: []complex128 = nil
				if wb_ring_cnt >= 2048 {
					start_r := (wb_ring_head - wb_ring_cnt + wb_ring_cap) & (wb_ring_cap - 1)
					first_p := min(wb_ring_cnt, wb_ring_cap - start_r)
					copy(wb_iq_snap[:first_p], wb_iq_ring[start_r:start_r + first_p])
					if first_p < wb_ring_cnt {
						copy(wb_iq_snap[first_p:wb_ring_cnt], wb_iq_ring[:wb_ring_cnt - first_p])
					}
					wb_slice = wb_iq_snap[:wb_ring_cnt]
				}
				tracker_scan_spectrum(&app.tracker, &app.spec, &app.zoom, scan_lo, scan_hi, now_ms, wb_slice, app.fs_work, app.center_freq_hz)

				// Update Portugal CB 40-channel strip whenever CB band overlaps current view
				if app.cfg.mode == .CB_Portugal || (scan_lo <= CB_PORTUGAL_STOP_HZ && scan_hi >= CB_PORTUGAL_START_HZ) {
					cb_portugal_measure_all(&app.spec, &app.cb_metrics)
				}

				// Only auto-track narrowband selected signal center when NOT manually tuned
				// (never pull WBFM broadcast stations toward a modulating audio centroid!)
				if !app.manual_tune_lock && app.active_demod != .WBFM && app.active_demod != .WBFM_Stereo {
					if sel := tracker_find_selected(&app.tracker); sel != nil && sel.bw_hz <= 20_000.0 {
						diff := math.abs(sel.f_center_hz - app.tuned_freq_hz)
						if diff < 4000.0 && diff > 300.0 {
							app.tuned_freq_hz = sel.f_center_hz
						}
					}
				}

				// Flush any tracker events to log file
				for &ev in app.tracker.events {
					logger_log_event(&app.logger, &ev)
				}
				clear(&app.tracker.events)
			}

			// 5. Waterfall row capture at exact user refresh cadence (1 s or 2 s), matching active Spectrum Zoom!
			wf_period_ms := i64(math.round(app.cfg.refresh_sec * 1000.0))
			if now_ms - last_wf_ms >= wf_period_ms {
				last_wf_ms = now_ms
				v_lo, v_hi := compute_spectrum_view_bounds(&app.cfg, app.center_freq_hz, app.fs_work, app.tuned_freq_hz, app.clarifier_hz)
				spectrum_push_waterfall(&app.spec, now_ms, v_lo, v_hi, MAX_WATERFALL_COLS)
			}

			// 6. Continuous-VFO / Multi-tile Peak-Lock Seek continuation OR normal auto-hop tile advance
			if app.seek_dir != 0 {
				if app.retune_settle_ms == 0 && now_ms >= app.seek_wait_ms && app.spec.total_frames >= 8 {
					spectrum_analyze(&app.spec)
					half_clean := 0.45 * app.fs_work
					lo_hz := math.max(app.cfg.start_freq_hz, app.center_freq_hz - half_clean)
					hi_hz := math.min(app.cfg.stop_freq_hz, app.center_freq_hz + half_clean)
					arrow := ">>" if app.seek_dir > 0 else "<<"
					if app.vfo_free_tune && !app.iq_replay.active {
						// Continuous VFO seek across adjacent SDRplay windows (strictly monotonic from seek_origin_hz!)
						if !app.seek_skip_cur {
							if app.seek_dir > 0 {
								lo_hz = math.clamp(app.seek_start_hz, lo_hz, hi_hz)
							} else {
								hi_hz = math.clamp(app.seek_start_hz, lo_hz, hi_hz)
							}
						}
						start_f := app.seek_start_hz if app.seek_skip_cur else (lo_hz if app.seek_dir > 0 else hi_hz)
						seek_demod := app.cfg.demod_mode if app.cfg.demod_mode != .Auto else default_demod_for_freq(app.center_freq_hz)
						found, pk_hz, pk_dbm, pk_snr, pk_z := spectrum_seek_peak_in_span(
							&app.spec, start_f, app.seek_dir, lo_hz, hi_hz,
							seek_demod, app.cfg.squelch_enabled, app.cfg.squelch_dbm, app.seek_skip_cur,
						)
						if found && ((app.seek_dir > 0 && pk_hz <= app.seek_origin_hz + 250.0) || (app.seek_dir < 0 && pk_hz >= app.seek_origin_hz - 250.0)) {
							found = false
						}
						if found {
							app_tune_to_frequency(app, pk_hz, true)
							app.tile_locked = true
							app.seek_dir = 0
							app.status_msg = fmt.tprintf(
								"VFO Seek %s PEAK LOCKED: %.5f MHz (%+.1fdBm | SNR %+.1fdB | Z=%.1f) [Win %.2f-%.2f MHz]",
								arrow, pk_hz / 1e6, pk_dbm, pk_snr, pk_z,
								app.cfg.start_freq_hz / 1e6, app.cfg.stop_freq_hz / 1e6,
							)
						} else if app.seek_tiles_left > 1 {
							app.seek_tiles_left -= 1
							if app_hop_vfo_seek_window(app, app.seek_dir, now_ms) {
								wait_ms: i64 = 620 if (!app.cfg.use_simulator && app.sdr_dev.streaming) else 350
								app.seek_wait_ms = now_ms + wait_ms
								hop_num := VFO_MAX_EMPTY_HOPS - app.seek_tiles_left + 1
								app.status_msg = fmt.tprintf(
									"VFO Seek %s retuned SDR -> %.3f..%.3f MHz (hop %d/%d)... [Esc to cancel]",
									arrow, app.cfg.start_freq_hz / 1e6, app.cfg.stop_freq_hz / 1e6, hop_num, VFO_MAX_EMPTY_HOPS,
								)
							} else {
								lim_hz := SDR_MAX_FREQ_HZ if app.seek_dir > 0 else SDR_MIN_FREQ_HZ
								app.seek_dir = 0
								app_vfo_snap_tuned_in_window(app)
								app.status_msg = fmt.tprintf("VFO Seek %s: reached SDR hardware limit (%.3f MHz)", arrow, lim_hz / 1e6)
							}
						} else {
							app.seek_dir = 0
							app_vfo_snap_tuned_in_window(app)
							app.status_msg = fmt.tprintf(
								"VFO Seek %s: scanned %d adjacent windows to %.2f..%.2f MHz, no signal above threshold",
								arrow, VFO_MAX_EMPTY_HOPS, app.cfg.start_freq_hz / 1e6, app.cfg.stop_freq_hz / 1e6,
							)
						}
					} else {
						// Multi-tile bounded span seek: enforce monotonic bounds across overlapping tiles!
						if app.seek_dir > 0 {
							lo_hz = math.clamp(app.seek_start_hz, lo_hz, hi_hz)
						} else {
							hi_hz = math.clamp(app.seek_start_hz, lo_hz, hi_hz)
						}
						start_f := lo_hz if app.seek_dir > 0 else hi_hz
						found, pk_hz, pk_dbm, pk_snr, pk_z := spectrum_seek_peak_in_span(
							&app.spec, start_f, app.seek_dir, lo_hz, hi_hz,
							app.active_demod, app.cfg.squelch_enabled, app.cfg.squelch_dbm, app.seek_skip_cur,
						)
						if found && ((app.seek_dir > 0 && pk_hz <= app.seek_origin_hz + 250.0) || (app.seek_dir < 0 && pk_hz >= app.seek_origin_hz - 250.0)) {
							found = false
						}
						if found {
							app_tune_to_frequency(app, pk_hz, true)
							app.tile_locked = true
							app.seek_dir = 0
							app.status_msg = fmt.tprintf(
								"Seek %s PEAK LOCKED: %.5f MHz (%+.1fdBm | SNR %+.1fdB | Z=%.1f)",
								arrow, pk_hz / 1e6, pk_dbm, pk_snr, pk_z,
							)
						} else if app.seek_tiles_left > 1 {
							app.seek_tiles_left -= 1
							app_hop_seek_tile(app, app.tile_index + app.seek_dir, app.seek_dir, now_ms)
							app.seek_wait_ms = now_ms + 620
							app.status_msg = fmt.tprintf(
								"Seek %s scanning Tile %d/%d (%.2f MHz)... [Esc to cancel]",
								arrow, app.tile_index + 1, app.tile_total, app.center_freq_hz / 1e6,
							)
						} else {
							app.seek_dir = 0
							app.status_msg = fmt.tprintf("Seek %s: full span scanned, no signal above threshold", arrow)
						}
					}
				}
			} else if app.tile_total > 1 && !app.tile_locked {
				dwell_ms := i64(math.round(app.cfg.dwell_sec * 1000.0))
				if now_ms - app.tile_start_ms >= dwell_ms {
					usable_span := sdr_usable_span_for_rate(app.cfg.sample_rate_hz)
					app.tile_index = (app.tile_index + 1) % app.tile_total
					app.tile_start_ms = now_ms
					new_c := app.cfg.start_freq_hz + (f64(app.tile_index) + 0.5) * usable_span
					max_c := app.cfg.stop_freq_hz - 0.5 * usable_span
					if new_c > max_c && max_c > app.cfg.start_freq_hz {
						new_c = max_c
					}
					app.center_freq_hz = new_c
					impulse_blanker_reset(&app.blanker)
					iq_balance_reset(&app.iq_bal)
					app.iq_cal_post_reset_done = false
					spectrum_reset_integration(&app.spec, app.fs_work, new_c)
					if !app.cfg.use_simulator && app.sdr_dev.streaming {
						_ = sdr_input_retune(&app.sdr_dev, new_c, app.cfg.stop_freq_hz - app.cfg.start_freq_hz)
						app.retune_settle_ms = now_ms + 120
					}
				}
			}
		}

		sync.mutex_unlock(&app.mutex)

		// Pace IQ replay & simulator cleanly to real time; yield briefly when hardware ring is empty
		if replay_pace_ms > 0 {
			time.sleep(time.Duration(replay_pace_ms) * time.Millisecond)
		} else if app.cfg.use_simulator {
			time.sleep(14 * time.Millisecond)
		} else if work_n == 0 {
			time.sleep(2 * time.Millisecond)
		}
	}
}

// Perform one-button optimal Fixed Gain + RF LNA calibration (with headroom margin).
app_run_auto_gain_calibration :: proc(app: ^App_State) {
	if app.cfg.use_simulator {
		sync.mutex_lock(&app.mutex)
		app.auto_gain_managed = true
		app.cfg.gain_policy = .Fixed_Locked
		app.cfg.lna_state = 0 if app.center_freq_hz >= 60_000_000.0 else 1
		app.cfg.if_gr_db = 28
		app.last_cal_center_hz = app.center_freq_hz
		app.last_cal_fm_notch = should_enable_fm_notch(app.cfg.fm_notch_mode, app.center_freq_hz)
		app_sync_dbm_offset(app)
		impulse_blanker_reset(&app.blanker)
		spectrum_reset_integration(&app.spec, app.fs_work, app.center_freq_hz)
		zoom_reset(&app.zoom)
		pk_dbm := -20.0 + app.spec.dbm_offset_db
		app.status_msg = fmt.tprintf("AUTO-CAL FIXED-LOCK (Sim): LNA=%d GR=%ddB (Peak=%.1fdBm, Hdr=20dB)", app.cfg.lna_state, app.cfg.if_gr_db, pk_dbm)
		sync.mutex_unlock(&app.mutex)
		return
	}

	// Run closed-loop hardware ADC peak calibration OUTSIDE the DSP mutex so streaming stays alive!
	lna, gr, peak_db, margin_db := sdr_input_auto_calibrate_gain(&app.sdr_dev)
	sync.mutex_lock(&app.mutex)
	app.auto_gain_managed  = true
	app.cfg.gain_policy    = .Fixed_Locked
	app.cfg.lna_state      = lna
	app.cfg.if_gr_db       = gr
	app.last_cal_center_hz = app.center_freq_hz
	app.last_cal_fm_notch  = app.sdr_dev.fm_notch_active
	app_sync_dbm_offset(app)
	impulse_blanker_reset(&app.blanker)
	iq_balance_reset(&app.iq_bal)
	app.iq_cal_post_reset_done = false
	app.wb_ring_clear = true
	app.retune_settle_ms = now_unix_ms() + 80
	spectrum_reset_integration(&app.spec, app.fs_work, app.center_freq_hz)
	zoom_reset(&app.zoom)
	fm_stereo_rds_reset(&app.demod.fm_mpx)
	tracker_clear(&app.tracker)
	pk_dbm := peak_db + app.spec.dbm_offset_db
	if app.vfo_free_tune {
		app.status_msg = fmt.tprintf(
			"AUTO-CAL: LNA=%d GR=%ddB (Hdr=%.0fdB) | VFO %.5f MHz [%.3f-%.3f MHz]",
			lna, gr, margin_db, app.tuned_freq_hz / 1e6,
			app.cfg.start_freq_hz / 1e6, app.cfg.stop_freq_hz / 1e6,
		)
	} else {
		app.status_msg = fmt.tprintf(
			"AUTO-CAL FIXED-LOCK: LNA=%d GR=%ddB (Peak=%.1fdBm, Headroom=%.1fdB; baseline reset)",
			lna, gr, pk_dbm, margin_db,
		)
	}
	sync.mutex_unlock(&app.mutex)
}

// Handle single-key interactive command; returns false to quit.
handle_keypress :: proc(app: ^App_State, ts: ^Terminal_State, key: u8) -> bool {
	// Interactive prompts, full-screen help, and auto-gain run OUTSIDE app.mutex so DSP keeps streaming!
	switch key {
	case 'h', 'H', '?': // Full-Screen Help & Complete Keybindings Guide
		sync.mutex_lock(&app.mutex)
		ui_ctx := app_make_ui_context(app)
		sync.mutex_unlock(&app.mutex)
		term_show_full_help(ts, &ui_ctx)
		return true

	case 'F': // Custom Filter & Passband [freq_start .. freq_end] Designer (per band + Audio BPF!)
		sync.mutex_lock(&app.mutex)
		cfg_copy := app.cfg
		cur_demod := app.active_demod
		cur_tune  := app.tuned_freq_hz
		sync.mutex_unlock(&app.mutex)

		res := term_prompt_custom_filter(ts, &cfg_copy, cur_demod, cur_tune)
		sync.mutex_lock(&app.mutex)
		bname := app_cfg_active_band_name(&app.cfg)
		switch res.action {
		case .Set_RF_Centered:
			flt := app_cfg_active_filter(&app.cfg)
			flt.enabled       = res.enabled
			flt.is_passband   = false
			flt.freq_start_hz = -0.5 * res.bw_hz
			flt.freq_end_hz   = +0.5 * res.bw_hz
			flt.bw_hz         = res.bw_hz
			flt.taps          = custom_filter_auto_taps(res.bw_hz)
			app_sync_custom_filter(app)
			if res.enabled {
				app.status_msg = fmt.tprintf("Custom Filter [%s]: ON (BW=%s, %d-tap BH-FIR centered on tune)", bname, format_bw_short(res.bw_hz), flt.taps)
			} else {
				app.status_msg = fmt.tprintf("Custom Filter [%s]: OFF (using default demodulator filter)", bname)
			}

		case .Set_Passband:
			flt := app_cfg_active_filter(&app.cfg)
			flt.enabled       = true
			flt.is_passband   = true
			flt.freq_start_hz = res.freq_start_hz
			flt.freq_end_hz   = res.freq_end_hz
			flt.bw_hz         = res.bw_hz
			flt.taps          = custom_filter_auto_taps(res.bw_hz)
			app_sync_custom_filter(app)
			// When user specifies a positive audio/SSB passband (0 .. 11800 Hz), ALSO enable & sync
			// the Final-Stage 4th-order Butterworth Audio Bandpass so the sound changes IMMEDIATELY in ALL modes (including WBFM/AM/FM)!
			if res.freq_start_hz >= 0.0 && res.freq_end_hz <= 11_800.0 {
				a_lo := math.clamp(res.freq_start_hz, 20.0, 11_400.0)
				a_hi := math.clamp(res.freq_end_hz, max(a_lo + 50.0, 100.0), 11_800.0)
				app.cfg.audio_bpf_enabled  = true
				app.cfg.audio_bpf_start_hz = a_lo
				app.cfg.audio_bpf_end_hz   = a_hi
				audio_final_bpf_set(&app.audio_bpf, true, a_lo, a_hi)
				app.status_msg = fmt.tprintf(
					"Custom Passband [%s]: ON [%.0f .. %.0f Hz] (BW=%s | RF FIR + Final Audio BPF synced!)",
					bname, a_lo, a_hi, format_bw_short(res.bw_hz),
				)
			} else {
				app.status_msg = fmt.tprintf(
					"Custom RF Passband [%s]: ON [%s] (BW=%s, %d-tap complex bandpass FIR)",
					bname, format_custom_filter_short(flt), format_bw_short(res.bw_hz), flt.taps,
				)
			}

		case .Toggle_Audio_BPF:
			app.cfg.audio_bpf_enabled = !app.cfg.audio_bpf_enabled
			audio_final_bpf_set(&app.audio_bpf, app.cfg.audio_bpf_enabled, app.cfg.audio_bpf_start_hz, app.cfg.audio_bpf_end_hz)
			st := "ON" if app.cfg.audio_bpf_enabled else "OFF"
			app.status_msg = fmt.tprintf("Final Audio BPF: %s [%.0f .. %.0f Hz]", st, app.cfg.audio_bpf_start_hz, app.cfg.audio_bpf_end_hz)

		case .Disable_All:
			flt := app_cfg_active_filter(&app.cfg)
			flt.enabled     = false
			flt.is_passband = false
			app_sync_custom_filter(app)
			app.cfg.audio_bpf_enabled = false
			audio_final_bpf_set(&app.audio_bpf, false, app.cfg.audio_bpf_start_hz, app.cfg.audio_bpf_end_hz)
			app.status_msg = fmt.tprintf("All Filters [%s]: OFF (RF Custom Filter & Final Audio BPF disabled)", bname)

		case .Invalid_Input:
			app.status_msg = res.err_msg

		case .Cancel:
		}
		sync.mutex_unlock(&app.mutex)
		return true

	case 'S': // Custom Sample Rate & ADC Bit-Depth Selector (2.0 .. 10.0 MSPS)
		sync.mutex_lock(&app.mutex)
		cur_fs := app.cfg.sample_rate_hz
		cur_span := app.cfg.stop_freq_hz - app.cfg.start_freq_hz
		is_vfo := app.vfo_free_tune && !app.iq_replay.active
		use_sim := app.cfg.use_simulator
		sync.mutex_unlock(&app.mutex)
		new_fs, changed := term_prompt_sample_rate(ts, cur_fs)
		if changed && math.abs(new_fs - cur_fs) >= 1000.0 {
			req_span := sdr_usable_span_for_rate(new_fs) if is_vfo else cur_span
			ok_hw := true
			err_s := ""
			if !use_sim {
				ok_hw, err_s = sdr_input_set_sample_rate(&app.sdr_dev, new_fs, req_span)
			}
			sync.mutex_lock(&app.mutex)
			if ok_hw {
				app.cfg.sample_rate_hz = new_fs
				if app.vfo_free_tune && !app.iq_replay.active {
					new_lo, new_hi, new_c := vfo_compute_centered_window(app.tuned_freq_hz, new_fs)
					app_apply_vfo_window(app, new_lo, new_hi, new_c)
					app.status_msg = fmt.tprintf(
						"VFO Sample Rate: %.2f MSPS (%d-bit ADC | Window %.3f-%.3f MHz, span %.2f MHz)",
						new_fs / 1e6, sdr_adc_bit_depth(new_fs),
						new_lo / 1e6, new_hi / 1e6, (new_hi - new_lo) / 1e6,
					)
				} else {
					app.need_reset = true
					app.status_msg = fmt.tprintf(
						"Sample Rate set to %.2f MSPS (%d-bit ADC, usable span %.2f MHz)",
						new_fs / 1e6, sdr_adc_bit_depth(new_fs), sdr_usable_span_for_rate(new_fs) / 1e6,
					)
				}
			} else {
				app.status_msg = err_s
			}
			sync.mutex_unlock(&app.mutex)
		}
		return true

	case 'A': // Switch Antenna Port Live: Port-A -> Port-B -> Port-C -> Port-A
		sync.mutex_lock(&app.mutex)
		next_port := Antenna_Port((int(app.cfg.antenna_port) + 1) % len(Antenna_Port))
		app.cfg.antenna_port = next_port
		use_sim := app.cfg.use_simulator
		sync.mutex_unlock(&app.mutex)
		ok_ant := true
		ant_msg := ""
		if !use_sim {
			ok_ant, ant_msg = sdr_input_set_antenna(&app.sdr_dev, next_port)
		}
		sync.mutex_lock(&app.mutex)
		spectrum_reset_integration(&app.spec, app.fs_work, app.center_freq_hz)
		zoom_reset(&app.zoom)
		if !ok_ant {
			app.status_msg = ant_msg
		} else if len(ant_msg) > 0 {
			app.status_msg = fmt.tprintf("Antenna: %s (%s)", antenna_port_name(next_port), ant_msg)
		} else {
			app.status_msg = fmt.tprintf("Switched Antenna to %s (integration baseline reset)", antenna_port_name(next_port))
		}
		sync.mutex_unlock(&app.mutex)
		return true

	case 'D': // Cycle 16 GB / 32 GB IQ Circular RAM Buffer: OFF -> 16 GB -> 32 GB -> OFF
		sync.mutex_lock(&app.mutex)
		cur_gb := app.iq_ring.size_gb
		fs_now := app.fs_work if app.cfg.use_simulator else app.cfg.sample_rate_hz
		fc_now := app.center_freq_hz
		sync.mutex_unlock(&app.mutex)
		next_gb := 16 if cur_gb == 0 else (32 if cur_gb == 16 else 0)
		_, msg := iq_ring_enable_gb(&app.iq_ring, next_gb, fs_now, fc_now)
		sync.mutex_lock(&app.mutex)
		app.status_msg = msg
		sync.mutex_unlock(&app.mutex)
		return true

	case 'd': // Dump IQ Circular RAM Buffer to /dev/shm/<name>.iq_<samp_rate>_<bits>bit
		buf: [128]u8
		sync.mutex_lock(&app.mutex)
		fs_now := app.iq_ring.sample_rate_hz if app.iq_ring.active else app.cfg.sample_rate_hz
		bits_now := sdr_adc_bit_depth(fs_now)
		sync.mutex_unlock(&app.mutex)
		prompt := fmt.tprintf("Dump IQ ring to /dev/shm/ (name -> <name>.iq_%d_%dbit): ", i64(math.round(fs_now)), bits_now)
		if line, ok := term_read_line(ts, prompt, buf[:]); ok {
			_, _, msg := iq_ring_dump_to_file(&app.iq_ring, line)
			sync.mutex_lock(&app.mutex)
			app.status_msg = msg
			sync.mutex_unlock(&app.mutex)
		}
		return true

	case 'e', 'E': // Load & Replay recorded .iq_* file from disk / /dev/shm (empty stops replay)
		buf: [256]u8
		if line, ok := term_read_line(ts, "Replay IQ file path (e.g. /dev/shm/cap.iq_6000000_14bit; empty=stop replay): ", buf[:]); ok {
			sync.mutex_lock(&app.mutex)
			ok_rp, msg := iq_replay_open(&app.iq_replay, line, app.cfg.sample_rate_hz, app.center_freq_hz)
			if ok_rp {
				app.cfg.sample_rate_hz = math.clamp(app.iq_replay.sample_rate_hz, SDR_MIN_RATE_HZ, SDR_MAX_RATE_HZ)
				app.cfg.mode = .Wideband_Scan
				span_h := 0.45 * app.iq_replay.sample_rate_hz
				app.cfg.start_freq_hz = max(50_000.0, app.iq_replay.center_freq_hz - span_h)
				app.cfg.stop_freq_hz  = app.iq_replay.center_freq_hz + span_h
				app.tuned_freq_hz     = app.iq_replay.center_freq_hz
				app.tile_locked       = true
				app.vfo_free_tune     = false
				app.need_reset        = true
			}
			app.status_msg = msg
			sync.mutex_unlock(&app.mutex)
		} else {
			sync.mutex_lock(&app.mutex)
			if app.iq_replay.active {
				iq_replay_close(&app.iq_replay)
				app.need_reset = true
				app.status_msg = "IQ Replay STOPPED -> returned to live RF input"
			}
			sync.mutex_unlock(&app.mutex)
		}
		return true

	case 'V': // Toggle 1 GB 48 kHz Stereo Audio Circular RAM Buffer ON / OFF (max 93m12s!)
		if app.aud_ring.active {
			audio_ring_disable(&app.aud_ring)
			sync.mutex_lock(&app.mutex)
			app.status_msg = "Audio 1 GB 48 kHz WAV Circular RAM Buffer: OFF (memory released)"
			sync.mutex_unlock(&app.mutex)
		} else {
			_, msg := audio_ring_enable_bytes(&app.aud_ring, AUDIO_REC_DEFAULT_BYTES)
			sync.mutex_lock(&app.mutex)
			app.status_msg = msg
			sync.mutex_unlock(&app.mutex)
		}
		return true

	case 'v': // Dump 1 GB 48 kHz Stereo Audio Circular Buffer to .wav (/dev/shm/ or custom disk path)
		buf: [256]u8
		if line, ok := term_read_line(ts, "Save 48kHz Stereo WAV path (name -> /dev/shm/<name>.wav, or full /path/file.wav): ", buf[:]); ok {
			_, _, msg := audio_ring_dump_wav(&app.aud_ring, line)
			sync.mutex_lock(&app.mutex)
			app.status_msg = msg
			sync.mutex_unlock(&app.mutex)
		}
		return true

	case 'N': // Cycle FM Broadcast Band-Stop Notch: AUTO (ON outside PT 87.5-108 MHz) -> ON -> OFF
		sync.mutex_lock(&app.mutex)
		next_m := FM_Notch_Mode((int(app.cfg.fm_notch_mode) + 1) % len(FM_Notch_Mode))
		app.cfg.fm_notch_mode = next_m
		use_sim := app.cfg.use_simulator
		fc := app.center_freq_hz
		sync.mutex_unlock(&app.mutex)
		if !use_sim {
			_ = sdr_input_set_fm_notch_mode(&app.sdr_dev, next_m)
		}
		sync.mutex_lock(&app.mutex)
		active_str := "ON" if should_enable_fm_notch(next_m, fc) else "OFF"
		app.status_msg = fmt.tprintf("FM Broadcast Notch (87.5-108 MHz): %s (currently %s)", fm_notch_mode_name(next_m), active_str)
		sync.mutex_unlock(&app.mutex)
		return true

	case 'c': // One-button Auto-Optimal Fixed Gain + RF LNA Calibration (with headroom margin!)
		app_run_auto_gain_calibration(app)
		return true

	case 'B': // Interactive Band Preset Menu (CB, 80m, 40m, 20m, 10m, FM, Airband, 2m, Marine, PMR446)
		sync.mutex_lock(&app.mutex)
		cfg_copy := app.cfg
		sync.mutex_unlock(&app.mutex)
		if preset, idx, ok := term_prompt_band_preset(ts, &cfg_copy); ok {
			sync.mutex_lock(&app.mutex)
			app_apply_band_preset(app, preset, idx)
			sync.mutex_unlock(&app.mutex)
		}
		return true

	case 'M': // Recall Memory (type slot 1..10000 e.g. "42" or "42 M", or press Enter to Browse All!)
		buf: [48]u8
		sync.mutex_lock(&app.mutex)
		mcnt := app.memories.count
		sync.mutex_unlock(&app.mutex)
		prompt := fmt.tprintf("Recall Memory [1..%d] (%d saved | e.g. 42 or 42 M | Enter=Browse): ", MAX_MEMORIES, mcnt)
		if line, ok := term_read_line(ts, prompt, buf[:]); ok {
			if slot, ok_s := parse_memory_recall_spec(line); ok_s {
				sync.mutex_lock(&app.mutex)
				_, msg := app_recall_memory_slot(app, slot)
				app.status_msg = msg
				sync.mutex_unlock(&app.mutex)
			} else {
				sync.mutex_lock(&app.mutex)
				app.status_msg = fmt.tprintf("Invalid memory '%s' (enter slot 1..%d or '<num> M')", line, MAX_MEMORIES)
				sync.mutex_unlock(&app.mutex)
			}
		} else {
			// Empty Enter -> open Full-Screen Scrollable Memory Bank Browser!
			act, slot := term_browse_memories(ts, &app.memories)
			if act == 1 && slot > 0 {
				sync.mutex_lock(&app.mutex)
				_, msg := app_recall_memory_slot(app, slot)
				app.status_msg = msg
				sync.mutex_unlock(&app.mutex)
			} else if act == 2 && slot > 0 {
				sync.mutex_lock(&app.mutex)
				if memory_bank_delete(&app.memories, slot) {
					if app.active_mem_slot == slot { app.active_mem_slot = 0 }
					_, smsg := memory_bank_save_toml(&app.memories)
					app.status_msg = fmt.tprintf("Deleted Memory #%d (%s)", slot, smsg)
				}
				sync.mutex_unlock(&app.mutex)
			}
		}
		return true

	case 'P', 'y', 'Y': // Save / Program Current Frequency, Modulation & ALL Settings to TOML Memory (1..10000)
		sync.mutex_lock(&app.mutex)
		def_slot := app.active_mem_slot if app.active_mem_slot > 0 else memory_bank_next_free_slot(&app.memories)
		cur_freq := app.tuned_freq_hz
		cur_mod  := app.active_demod if app.cfg.demod_mode == .Auto else app.cfg.demod_mode
		sync.mutex_unlock(&app.mutex)

		sbuf: [32]u8
		slot := def_slot
		sprompt := fmt.tprintf("Save Memory Slot [1..%d] for %.5f MHz %s (Enter=%d): ", MAX_MEMORIES, cur_freq / 1e6, demod_mode_name(cur_mod), def_slot)
		if sline, ok_sl := term_read_line(ts, sprompt, sbuf[:]); ok_sl {
			if parsed_slot, ok_ps := parse_memory_recall_spec(sline); ok_ps {
				slot = parsed_slot
			} else {
				sync.mutex_lock(&app.mutex)
				app.status_msg = fmt.tprintf("Save cancelled: invalid slot '%s' (must be 1..%d)", sline, MAX_MEMORIES)
				sync.mutex_unlock(&app.mutex)
				return true
			}
		}

		nbuf: [128]u8
		name_s := fmt.tprintf("Mem_%05d", slot)
		if nline, ok_n := term_read_line(ts, fmt.tprintf("Memory #%d Name (1 line, Enter='%s'): ", slot, name_s), nbuf[:]); ok_n {
			name_s = nline
		}

		dbuf: [256]u8
		desc_s := ""
		if dline, ok_d := term_read_line(ts, fmt.tprintf("Memory #%d Description (1 line, optional): ", slot), dbuf[:]); ok_d {
			desc_s = dline
		}

		sync.mutex_lock(&app.mutex)
		entry := app_build_memory_entry(app, slot, name_s, desc_s)
		if memory_bank_set(&app.memories, entry) {
			app.active_mem_slot = slot
			ok_sv, smsg := memory_bank_save_toml(&app.memories)
			if ok_sv {
				app.status_msg = fmt.tprintf("Saved MEM #%d [%s] (%.5f MHz %s) -> %s", slot, name_s, entry.freq_hz / 1e6, demod_mode_name(entry.demod), app.memories.path)
			} else {
				app.status_msg = smsg
			}
		} else {
			app.status_msg = fmt.tprintf("ERROR: failed to store memory slot #%d", slot)
		}
		sync.mutex_unlock(&app.mutex)
		return true

	case ':': // Quick Command Line inside TUI: '<num> M', 'reset', 'list', 'seek+', 'seek-'
		cbuf: [128]u8
		if line, ok := term_read_line(ts, "Cmd ('42 M' recall mem | 'list' | 'reset' | 'seek+' | 'seek-'): ", cbuf[:]); ok {
			low := strings.to_lower(strings.trim_space(line), context.temp_allocator)
			switch low {
			case "reset", "rst":
				sync.mutex_lock(&app.mutex)
				app_reset_to_startup_state(app)
				sync.mutex_unlock(&app.mutex)
			case "list", "ls", "mem", "mems":
				act, slot := term_browse_memories(ts, &app.memories)
				if act == 1 && slot > 0 {
					sync.mutex_lock(&app.mutex)
					_, msg := app_recall_memory_slot(app, slot)
					app.status_msg = msg
					sync.mutex_unlock(&app.mutex)
				}
			case "seek+", "seek>", "seek":
				sync.mutex_lock(&app.mutex)
				app_start_frequency_seek(app, +1)
				sync.mutex_unlock(&app.mutex)
			case "seek-", "seek<":
				sync.mutex_lock(&app.mutex)
				app_start_frequency_seek(app, -1)
				sync.mutex_unlock(&app.mutex)
			case:
				if slot, ok_s := parse_memory_recall_spec(line); ok_s {
					sync.mutex_lock(&app.mutex)
					_, msg := app_recall_memory_slot(app, slot)
					app.status_msg = msg
					sync.mutex_unlock(&app.mutex)
				} else {
					sync.mutex_lock(&app.mutex)
					app.status_msg = fmt.tprintf("Unknown command '%s' (try '42 M', 'list', 'reset', 'seek+', 'seek-')", line)
					sync.mutex_unlock(&app.mutex)
				}
			}
		}
		return true

	case 'g', 'G': // Direct Frequency / CB Channel / Scan Range / Memory Entry!
		buf: [96]u8
		if line, ok := term_read_line(ts, "Go to Freq (27.185, 14074k), CB (ch19), Range (14.0-14.35), or Mem (42 M): ", buf[:]); ok {
			low := strings.to_lower(strings.trim_space(line), context.temp_allocator)
			if strings.has_suffix(low, "m") || strings.has_prefix(low, "m") {
				if slot, ok_m := parse_memory_recall_spec(line); ok_m {
					sync.mutex_lock(&app.mutex)
					_, msg := app_recall_memory_slot(app, slot)
					app.status_msg = msg
					sync.mutex_unlock(&app.mutex)
					return true
				}
			}
			parsed := parse_user_tune_input(line)
			sync.mutex_lock(&app.mutex)
			switch parsed.kind {
			case .CB_Channel:
				app_tune_cb_channel(app, parsed.cb_ch)
			case .Single_Freq:
				app_enter_vfo_frequency(app, parsed.freq_hz)
				ch := cb_portugal_find_channel(app.tuned_freq_hz)
				if app.vfo_free_tune {
					if ch > 0 {
						app.status_msg = fmt.tprintf(
							"VFO Tuned %.5f MHz (CB CH%02d) | Window %.3f-%.3f MHz (%.2f MSPS)",
							app.tuned_freq_hz / 1e6, ch,
							app.cfg.start_freq_hz / 1e6, app.cfg.stop_freq_hz / 1e6,
							app.cfg.sample_rate_hz / 1e6,
						)
					} else {
						app.status_msg = fmt.tprintf(
							"VFO Tuned %.5f MHz | Window %.3f-%.3f MHz (%.2f MSPS)",
							app.tuned_freq_hz / 1e6,
							app.cfg.start_freq_hz / 1e6, app.cfg.stop_freq_hz / 1e6,
							app.cfg.sample_rate_hz / 1e6,
						)
					}
				} else if ch > 0 {
					app.status_msg = fmt.tprintf("Tuned %.5f MHz (Portugal CB CH%02d)", app.tuned_freq_hz / 1e6, ch)
				} else {
					app.status_msg = fmt.tprintf("Tuned directly to %.5f MHz", app.tuned_freq_hz / 1e6)
				}
			case .Scan_Range:
				app.vfo_free_tune = false
				app.seek_dir      = 0
				app.cfg.mode = .Wideband_Scan
				app.cfg.active_band_idx = CUSTOM_FILTER_BAND_SLOTS - 1
				app.cfg.start_freq_hz = parsed.freq_hz
				app.cfg.stop_freq_hz  = parsed.stop_hz
				app.tuned_freq_hz     = 0.5 * (parsed.freq_hz + parsed.stop_hz)
				app.manual_tune_lock  = false
				app.tile_locked       = false
				app.need_reset        = true
				app.status_msg = fmt.tprintf("Wideband scan range set: %.4f .. %.4f MHz", parsed.freq_hz / 1e6, parsed.stop_hz / 1e6)
			case .Invalid:
				app.status_msg = fmt.tprintf("Could not parse '%s' (try 27.185, ch19, 14074k, or 14.0-14.35)", line)
			}
			sync.mutex_unlock(&app.mutex)
		}
		return true

	case '#': // Direct Portugal CB Channel jump (1..40) in EITHER CB mode OR Scan mode!
		buf: [32]u8
		if line, ok := term_read_line(ts, "Enter Portugal CB Channel (1-40): ", buf[:]); ok {
			if ch, ok2 := strconv.parse_int(line); ok2 && ch >= 1 && ch <= CB_NUM_CHANNELS {
				sync.mutex_lock(&app.mutex)
				app_tune_cb_channel(app, ch)
				sync.mutex_unlock(&app.mutex)
			} else {
				sync.mutex_lock(&app.mutex)
				app.status_msg = fmt.tprintf("Invalid CB channel '%s' (must be 1..40)", line)
				sync.mutex_unlock(&app.mutex)
			}
		}
		return true
	}

	sync.mutex_lock(&app.mutex)
	defer sync.mutex_unlock(&app.mutex)

	switch key {
	case 'q', 'Q', 0x03: // q or Ctrl-C
		return false

	case 'j', 'n': // Jump to Next detected signal
		if sel := tracker_step_selection(&app.tracker, app.cfg.sort_mode, +1); sel != nil {
			app_tune_to_frequency(app, sel.f_center_hz, false)
			app.status_msg = fmt.tprintf("Jumped to #%02d %s @ %.5f MHz", sel.id, modulation_name(sel.mod), sel.f_center_hz / 1e6)
		}

	case 'k', 'p': // Jump to Previous detected signal
		if sel := tracker_step_selection(&app.tracker, app.cfg.sort_mode, -1); sel != nil {
			app_tune_to_frequency(app, sel.f_center_hz, false)
			app.status_msg = fmt.tprintf("Jumped to #%02d %s @ %.5f MHz", sel.id, modulation_name(sel.mod), sel.f_center_hz / 1e6)
		}

	case 0x1b: // Bare Esc cancels active multi-tile / VFO frequency seek cleanly
		if app.seek_dir != 0 {
			app.seek_dir = 0
			if app.vfo_free_tune {
				app_vfo_snap_tuned_in_window(app)
			}
			app.status_msg = "Peak-lock frequency seek CANCELLED"
		}

	case '(', '\\': // Peak-Lock Frequency Seek BACKWARD (finds next signal left & stops on strongest peak!)
		app_start_frequency_seek(app, -1)

	case ')', '/': // Peak-Lock Frequency Seek FORWARD (finds next signal right & stops on strongest peak!)
		app_start_frequency_seek(app, +1)

	case 'm': // Cycle Demodulator Mode with smooth anti-pop micro-fade [Shift+M = Memory Bank!]
		app.cfg.demod_mode = Demod_Mode((int(app.cfg.demod_mode) + 1) % len(Demod_Mode))
		demod_reset(&app.demod)
		demod_trigger_tune_fade(&app.demod)
		audio_nr_reset(&app.audio_nr)
		audio_nr_reset(&app.audio_nr_r)
		audio_output_trigger_micro_fade(&app.audio_out)
		app.status_msg = fmt.tprintf("Demodulator set to %s", demod_mode_name(app.cfg.demod_mode))

	case 'f': // Cycle 3-Level Audio Noise Reduction (OFF -> L1 -> L2 -> L3) [Shift+F = Custom Filter!]
		app.cfg.nr_level = Noise_Reduction_Level((int(app.cfg.nr_level) + 1) % 4)
		audio_nr_reset(&app.audio_nr)
		audio_nr_reset(&app.audio_nr_r)
		app.status_msg = fmt.tprintf("Audio Noise Reduction: %s (active on WBFM Stereo & narrowband!)", nr_level_name(app.cfg.nr_level))

	case 'u', 'U', ' ': // Mute / Unmute Audio
		app.cfg.audio_muted = !app.cfg.audio_muted
		app.status_msg = "Audio MUTED" if app.cfg.audio_muted else "Audio UNMUTED"

	case '+', '=':
		app.cfg.audio_volume = math.min(3.0, app.cfg.audio_volume + 0.15)
		app.cfg.audio_muted = false
		app.status_msg = fmt.tprintf("Audio volume: %d%%", int(math.round(app.cfg.audio_volume * 100.0)))

	case '-', '_':
		app.cfg.audio_volume = math.max(0.0, app.cfg.audio_volume - 0.15)
		app.status_msg = fmt.tprintf("Audio volume: %d%%", int(math.round(app.cfg.audio_volume * 100.0)))

	case 's': // Cycle Signal Sort Mode [Shift+S = Sample Rate Selector!]
		app.cfg.sort_mode = Sort_Mode((int(app.cfg.sort_mode) + 1) % len(Sort_Mode))
		app.status_msg = fmt.tprintf("Signal list sorted by: %s", sort_mode_name(app.cfg.sort_mode))

	case 'r': // Toggle Refresh Rate: 1s <-> 2s [Shift+R = Reset to Known Startup State!]
		app.cfg.refresh_sec = 2.0 if app.cfg.refresh_sec < 1.5 else 1.0
		app.status_msg = fmt.tprintf("Display & waterfall refresh interval: %.0f s", app.cfg.refresh_sec)

	case 'R': // Easy One-Key RESET back to exact known Startup State!
		app_reset_to_startup_state(app)

	case 't': // Cycle Integration Window FORWARD: 2->5->10->30->60->90->120->150->180->240->300 s
		app.cfg.integration_sec = integration_next_step(app.cfg.integration_sec)
		bt_db := 5.0 * math.log10(max(1.0, 2400.0 * app.cfg.integration_sec))
		app.status_msg = fmt.tprintf("Radiometric integration window: %.0f s (+%.1f dB BT gain @ 2.4 kHz; Shift+T=prev)", app.cfg.integration_sec, bt_db)

	case 'T': // Cycle Integration Window BACKWARD: 300->240->180->150->120->90->60->30->10->5->2 s
		app.cfg.integration_sec = integration_prev_step(app.cfg.integration_sec)
		bt_db := 5.0 * math.log10(max(1.0, 2400.0 * app.cfg.integration_sec))
		app.status_msg = fmt.tprintf("Radiometric integration window: %.0f s (+%.1f dB BT gain @ 2.4 kHz; t=next)", app.cfg.integration_sec, bt_db)

	case 'w', 'W': // Toggle Waterfall Mode (Hybrid Sub-Noise+dBm <-> Pure Linear dBm)
		app.cfg.waterfall_mode = .Raw_Power_dB if app.cfg.waterfall_mode == .Excess_ZScore else .Excess_ZScore
		app.status_msg = "Waterfall: LINEAR FULL dBm SCALE" if app.cfg.waterfall_mode == .Raw_Power_dB else "Waterfall: SUB-NOISE + FULL dBm SCALE"

	case 'b': // Toggle RF Impulse Noise Blanker
		app.cfg.impulse_blanker_on = !app.cfg.impulse_blanker_on
		app.status_msg = "RF Impulse Noise Blanker: ON" if app.cfg.impulse_blanker_on else "RF Impulse Noise Blanker: OFF"

	case 'a': // Toggle Gain Policy: Fixed-Locked (optimal) <-> Hardware AGC [Shift+A = Antenna A/B/C!]
		app.auto_gain_managed = false
		app.cfg.gain_policy = .Hardware_AGC if app.cfg.gain_policy == .Fixed_Locked else .Fixed_Locked
		if !app.cfg.use_simulator && app.sdr_dev.streaming {
			_ = sdr_input_update_gain(&app.sdr_dev, app.cfg.gain_policy, app.cfg.if_gr_db, app.cfg.lna_state)
		}
		impulse_blanker_reset(&app.blanker)
		spectrum_reset_integration(&app.spec, app.fs_work, app.center_freq_hz)
		app.status_msg = "Gain: FIXED-LOCK (optimal for sub-noise!)" if app.cfg.gain_policy == .Fixed_Locked else "Gain: HW-AGC (caution: shifts radiometric baseline!)"

	case '[': // Decrease IF Gain Reduction (= higher gain)
		app.auto_gain_managed = false
		app.cfg.if_gr_db = max(i32(20), app.cfg.if_gr_db - 2)
		app.cfg.gain_policy = .Fixed_Locked
		if !app.cfg.use_simulator && app.sdr_dev.streaming {
			_ = sdr_input_update_gain(&app.sdr_dev, .Fixed_Locked, app.cfg.if_gr_db, app.cfg.lna_state)
		}
		impulse_blanker_reset(&app.blanker)
		spectrum_reset_integration(&app.spec, app.fs_work, app.center_freq_hz)
		app.status_msg = fmt.tprintf("Fixed IF GR=%d dB (higher gain; integration reset)", app.cfg.if_gr_db)

	case ']': // Increase IF Gain Reduction (= lower gain / more headroom)
		app.auto_gain_managed = false
		app.cfg.if_gr_db = min(i32(59), app.cfg.if_gr_db + 2)
		app.cfg.gain_policy = .Fixed_Locked
		if !app.cfg.use_simulator && app.sdr_dev.streaming {
			_ = sdr_input_update_gain(&app.sdr_dev, .Fixed_Locked, app.cfg.if_gr_db, app.cfg.lna_state)
		}
		impulse_blanker_reset(&app.blanker)
		spectrum_reset_integration(&app.spec, app.fs_work, app.center_freq_hz)
		app.status_msg = fmt.tprintf("Fixed IF GR=%d dB (more headroom; integration reset)", app.cfg.if_gr_db)

	case '{': // Decrease LNA state (= higher RF sensitivity)
		app.auto_gain_managed = false
		if app.cfg.lna_state > 0 { app.cfg.lna_state -= 1 }
		app.cfg.gain_policy = .Fixed_Locked
		if !app.cfg.use_simulator && app.sdr_dev.streaming {
			_ = sdr_input_update_gain(&app.sdr_dev, .Fixed_Locked, app.cfg.if_gr_db, app.cfg.lna_state)
		}
		impulse_blanker_reset(&app.blanker)
		spectrum_reset_integration(&app.spec, app.fs_work, app.center_freq_hz)
		app.status_msg = fmt.tprintf("Fixed LNAstate=%d (higher RF gain; integration reset)", app.cfg.lna_state)

	case '}': // Increase LNA state (= more RF attenuation)
		app.auto_gain_managed = false
		max_lna := sdr_max_lna_state_for_freq(app.sdr_dev.dev.hwVer, app.center_freq_hz) if (!app.cfg.use_simulator && app.sdr_dev.opened) else u8(18)
		app.cfg.lna_state = min(max_lna, app.cfg.lna_state + 1)
		app.cfg.gain_policy = .Fixed_Locked
		if !app.cfg.use_simulator && app.sdr_dev.streaming {
			_ = sdr_input_update_gain(&app.sdr_dev, .Fixed_Locked, app.cfg.if_gr_db, app.cfg.lna_state)
		}
		impulse_blanker_reset(&app.blanker)
		spectrum_reset_integration(&app.spec, app.fs_work, app.center_freq_hz)
		app.status_msg = fmt.tprintf("Fixed LNAstate=%d (more RF atten; integration reset)", app.cfg.lna_state)

	case 'C': // Reset integration baseline only (without changing gain)
		spectrum_reset_integration(&app.spec, app.fs_work, app.center_freq_hz)
		zoom_reset(&app.zoom)
		app.status_msg = "Radiometric integration & zoom baseline reset"

	case 'l': // Toggle signal logging
		if app.logger.enabled {
			logger_log_snapshot(&app.logger, &app.tracker, app.cfg.sort_mode)
			logger_close(&app.logger)
			app.status_msg = "Signal logging STOPPED"
		} else {
			if logger_open(&app.logger, app.cfg.log_file_path, &app.cfg, app.device_desc) {
				logger_log_snapshot(&app.logger, &app.tracker, app.cfg.sort_mode)
				app.status_msg = fmt.tprintf("Logging active -> %s", app.cfg.log_file_path)
			} else {
				app.status_msg = fmt.tprintf("ERROR: failed to open log file %s", app.cfg.log_file_path)
			}
		}

	case 'L': // Lock/unlock tile hopping in wideband multi-hop scan
		app.tile_locked = !app.tile_locked
		app.status_msg = "Wideband tile hopping LOCKED" if app.tile_locked else "Wideband tile hopping RESUMED"

	case '\t': // Tab: switch between Portugal CB and Wideband Scan
		app.vfo_free_tune = false
		app.seek_dir = 0
		if app.cfg.mode == .CB_Portugal {
			app.cfg.mode = .Wideband_Scan
			app.cfg.active_band_idx = CUSTOM_FILTER_BAND_SLOTS - 1
			app.cfg.start_freq_hz = 26_500_000.0
			app.cfg.stop_freq_hz  = 28_500_000.0
			app.status_msg = "Switched to WIDEBAND SCAN (26.5 - 28.5 MHz)"
		} else {
			app.cfg.mode = .CB_Portugal
			app.cfg.active_band_idx = 0
			app.cfg.start_freq_hz = CB_PORTUGAL_START_HZ
			app.cfg.stop_freq_hz  = CB_PORTUGAL_STOP_HZ
			app.status_msg = "Switched to PORTUGAL CB (26.965 - 27.405 MHz, 40 CH)"
		}
		app.need_reset = true

	case 'i': // Adjacent Squelch DOWN (-2 dB; turns OFF below noise floor)
		if !app.cfg.squelch_enabled {
			app.status_msg = "Squelch is already OFF (press 'o' to engage & raise threshold)"
		} else {
			app.cfg.squelch_dbm -= SQUELCH_STEP_DB
			floor_cut := math.min(-138.0, app.spec.noise_floor_dbm - 8.0)
			if app.cfg.squelch_dbm <= floor_cut || app.cfg.squelch_dbm <= -138.0 {
				app.cfg.squelch_enabled = false
				app.demod.squelch_enabled = false
				app.demod.squelch_open = true
				app.status_msg = "Squelch: OFF (audio OPEN)"
			} else {
				app.demod.squelch_dbm = app.cfg.squelch_dbm
				st := "OPEN" if app.demod.squelch_open else "SHUT"
				app.status_msg = fmt.tprintf("Squelch: %.0f dBm (%s | Channel=%.1f dBm)", app.cfg.squelch_dbm, st, app.demod.squelch_rf_dbm)
			}
		}

	case 'o': // Adjacent Squelch UP (+2 dB; smart-starts at channel floor + 2 dBm when OFF!)
		if !app.cfg.squelch_enabled {
			ref := app.demod.squelch_rf_dbm if app.demod.squelch_rf_dbm > -119.0 else app.spec.noise_floor_dbm
			start_thr := math.clamp(math.round((ref + 2.0) / 2.0) * 2.0, -136.0, -10.0)
			app.cfg.squelch_enabled = true
			app.cfg.squelch_dbm = start_thr
		} else {
			app.cfg.squelch_dbm = math.min(-10.0, app.cfg.squelch_dbm + SQUELCH_STEP_DB)
		}
		app.demod.squelch_enabled = true
		app.demod.squelch_dbm = app.cfg.squelch_dbm
		st := "OPEN" if app.demod.squelch_open else "SHUT"
		app.status_msg = fmt.tprintf("Squelch: %.0f dBm (%s | Channel=%.1f dBm)", app.cfg.squelch_dbm, st, app.demod.squelch_rf_dbm)

	case 'I', 'O': // Quick Toggle Squelch ON / OFF (remembers your last threshold)
		app.cfg.squelch_enabled = !app.cfg.squelch_enabled
		app.demod.squelch_enabled = app.cfg.squelch_enabled
		app.demod.squelch_dbm = app.cfg.squelch_dbm
		if app.cfg.squelch_enabled {
			app.status_msg = fmt.tprintf("Squelch: ON at %.0f dBm (i/o to adjust)", app.cfg.squelch_dbm)
		} else {
			app.demod.squelch_open = true
			app.status_msg = "Squelch: OFF (audio OPEN)"
		}

	case '1': // Clarifier Fine-Tune DOWN (-step Hz; smooth zero-glitch RIT for LSB/USB & all bands!)
		app_set_clarifier(app, app.clarifier_hz - app.cfg.clarifier_step_hz)

	case '2': // Clarifier Fine-Tune UP (+step Hz; smooth zero-glitch RIT for LSB/USB & all bands!)
		app_set_clarifier(app, app.clarifier_hz + app.cfg.clarifier_step_hz)

	case '3': // Cycle Clarifier Fine Step (10 -> 25 -> 50 -> 100 -> 250 -> 1000 Hz)
		app.cfg.clarifier_step_hz = clarifier_next_step(app.cfg.clarifier_step_hz)
		app.status_msg = fmt.tprintf("Clarifier fine step set to %.0f Hz (use 1/2 to tune, 0 to reset)", app.cfg.clarifier_step_hz)

	case '0': // Reset Clarifier offset smoothly back to 0 Hz
		app_set_clarifier(app, 0.0)

	case '4': // Final Audio Bandpass freq_start DOWN (adjacent pair 4/5; Shift+4/5 = freq_end!)
		step := 25.0 if app.cfg.audio_bpf_start_hz <= 500.0 else (50.0 if app.cfg.audio_bpf_start_hz <= 2000.0 else 100.0)
		app.cfg.audio_bpf_enabled = true
		app.cfg.audio_bpf_start_hz = math.clamp(app.cfg.audio_bpf_start_hz - step, 20.0, app.cfg.audio_bpf_end_hz - 50.0)
		audio_final_bpf_set(&app.audio_bpf, true, app.cfg.audio_bpf_start_hz, app.cfg.audio_bpf_end_hz)
		app_sync_audio_bpf_to_passband(app)
		app.status_msg = fmt.tprintf("Final Audio BPF: ON [%.0f .. %.0f Hz] (4/5 Lo, $/%% Hi, 6 Toggle)", app.cfg.audio_bpf_start_hz, app.cfg.audio_bpf_end_hz)

	case '5': // Final Audio Bandpass freq_start UP
		step := 25.0 if app.cfg.audio_bpf_start_hz < 500.0 else (50.0 if app.cfg.audio_bpf_start_hz < 2000.0 else 100.0)
		app.cfg.audio_bpf_enabled = true
		app.cfg.audio_bpf_start_hz = math.clamp(app.cfg.audio_bpf_start_hz + step, 20.0, app.cfg.audio_bpf_end_hz - 50.0)
		audio_final_bpf_set(&app.audio_bpf, true, app.cfg.audio_bpf_start_hz, app.cfg.audio_bpf_end_hz)
		app_sync_audio_bpf_to_passband(app)
		app.status_msg = fmt.tprintf("Final Audio BPF: ON [%.0f .. %.0f Hz] (4/5 Lo, $/%% Hi, 6 Toggle)", app.cfg.audio_bpf_start_hz, app.cfg.audio_bpf_end_hz)

	case '$': // Shift+4: Final Audio Bandpass freq_end DOWN
		step := 50.0 if app.cfg.audio_bpf_end_hz <= 1000.0 else (100.0 if app.cfg.audio_bpf_end_hz <= 4000.0 else 250.0)
		app.cfg.audio_bpf_enabled = true
		app.cfg.audio_bpf_end_hz = math.clamp(app.cfg.audio_bpf_end_hz - step, app.cfg.audio_bpf_start_hz + 50.0, 11_800.0)
		audio_final_bpf_set(&app.audio_bpf, true, app.cfg.audio_bpf_start_hz, app.cfg.audio_bpf_end_hz)
		app_sync_audio_bpf_to_passband(app)
		app.status_msg = fmt.tprintf("Final Audio BPF: ON [%.0f .. %.0f Hz] (4/5 Lo, $/%% Hi, 6 Toggle)", app.cfg.audio_bpf_start_hz, app.cfg.audio_bpf_end_hz)

	case '%': // Shift+5: Final Audio Bandpass freq_end UP
		step := 50.0 if app.cfg.audio_bpf_end_hz < 1000.0 else (100.0 if app.cfg.audio_bpf_end_hz < 4000.0 else 250.0)
		app.cfg.audio_bpf_enabled = true
		app.cfg.audio_bpf_end_hz = math.clamp(app.cfg.audio_bpf_end_hz + step, app.cfg.audio_bpf_start_hz + 50.0, 11_800.0)
		audio_final_bpf_set(&app.audio_bpf, true, app.cfg.audio_bpf_start_hz, app.cfg.audio_bpf_end_hz)
		app_sync_audio_bpf_to_passband(app)
		app.status_msg = fmt.tprintf("Final Audio BPF: ON [%.0f .. %.0f Hz] (4/5 Lo, $/%% Hi, 6 Toggle)", app.cfg.audio_bpf_start_hz, app.cfg.audio_bpf_end_hz)

	case '6': // Toggle Final Audio Bandpass Filter ON / OFF
		app.cfg.audio_bpf_enabled = !app.cfg.audio_bpf_enabled
		audio_final_bpf_set(&app.audio_bpf, app.cfg.audio_bpf_enabled, app.cfg.audio_bpf_start_hz, app.cfg.audio_bpf_end_hz)
		st := "ON" if app.cfg.audio_bpf_enabled else "OFF"
		app.status_msg = fmt.tprintf("Final Audio BPF: %s [%.0f .. %.0f Hz]", st, app.cfg.audio_bpf_start_hz, app.cfg.audio_bpf_end_hz)

	case 'Z': // Reset Final Audio Bandpass Filter bounds to 250 .. 3200 Hz
		app.cfg.audio_bpf_start_hz = 250.0
		app.cfg.audio_bpf_end_hz   = 3200.0
		audio_final_bpf_set(&app.audio_bpf, app.cfg.audio_bpf_enabled, 250.0, 3200.0)
		app_sync_audio_bpf_to_passband(app)
		app.status_msg = "Final Audio BPF limits reset to [250 .. 3200 Hz]"

	case 'z': // Clear CW Morse decoded character tape
		morse_decoder_clear_tape(&app.morse)
		app.status_msg = "CW Morse decoded tape cleared"

	case '7': // Visually slide Tuned RF Filter freq_start (Left wall '[') LEFT (wider left)
		app_nudge_rf_filter_edge(app, false, -1)

	case '8': // Visually slide Tuned RF Filter freq_start (Left wall '[') RIGHT (tighter left / cut left neighbor)
		app_nudge_rf_filter_edge(app, false, +1)

	case 'J', '&': // Visually slide Tuned RF Filter freq_end (Right wall ']') LEFT (tighter right / cut right neighbor!)
		app_nudge_rf_filter_edge(app, true, -1)

	case 'K', '*': // Visually slide Tuned RF Filter freq_end (Right wall ']') RIGHT (wider right)
		app_nudge_rf_filter_edge(app, true, +1)

	case '9': // Toggle Tuned RF Custom Filter ON / OFF (remembers your adjusted freq_start..freq_end!)
		flt := app_cfg_active_filter(&app.cfg)
		flt.enabled = !flt.enabled
		app_sync_custom_filter(app)
		bname := app_cfg_active_band_name(&app.cfg)
		if flt.enabled {
			app.status_msg = fmt.tprintf("RF Custom Filter [%s]: ON (%s, %d-tap FIR)", bname, format_custom_filter_short(flt), flt.taps)
		} else {
			app.status_msg = fmt.tprintf("RF Custom Filter [%s]: OFF (restored demodulator default walls)", bname)
		}

	case '!', '|', '~', '`': // Cycle Visual Spectrum & Waterfall Zoom around Tuned (1x -> 4x -> 16x -> 64x)
		app.cfg.spectrum_zoom = spectrum_zoom_next(app.cfg.spectrum_zoom)
		v_lo, v_hi := compute_spectrum_view_bounds(&app.cfg, app.center_freq_hz, app.fs_work, app.tuned_freq_hz, app.clarifier_hz)
		app.status_msg = fmt.tprintf(
			"Spectrum & Waterfall Zoom: %.0fx (View %.4f .. %.4f MHz | Span %s)",
			app.cfg.spectrum_zoom, v_lo / 1e6, v_hi / 1e6, format_bw_short(v_hi - v_lo),
		)

	case '<': // Coarse tune down (-1 kHz; or -10 kHz in WBFM broadcast band; continuous VFO auto-shifts adjacent lower SDR window!)
		step := 10_000.0 if (app.active_demod == .WBFM || app.active_demod == .WBFM_Stereo) else 1000.0
		prev_c := app.center_freq_hz
		app_tune_to_frequency(app, app.tuned_freq_hz - step, true)
		if app.vfo_free_tune && math.abs(app.center_freq_hz - prev_c) > 1.0 {
			app.status_msg = fmt.tprintf(
				"VFO << SDR retuned %.5f MHz | Window %.3f-%.3f MHz (%.2f MSPS)",
				app.tuned_freq_hz / 1e6, app.cfg.start_freq_hz / 1e6, app.cfg.stop_freq_hz / 1e6, app.cfg.sample_rate_hz / 1e6,
			)
		} else {
			app.status_msg = fmt.tprintf("Tuned DDC to %.5f MHz", app.tuned_freq_hz / 1e6)
		}

	case '>': // Coarse tune up (+1 kHz; or +10 kHz in WBFM broadcast band; continuous VFO auto-shifts adjacent higher SDR window!)
		step := 10_000.0 if (app.active_demod == .WBFM || app.active_demod == .WBFM_Stereo) else 1000.0
		prev_c := app.center_freq_hz
		app_tune_to_frequency(app, app.tuned_freq_hz + step, true)
		if app.vfo_free_tune && math.abs(app.center_freq_hz - prev_c) > 1.0 {
			app.status_msg = fmt.tprintf(
				"VFO >> SDR retuned %.5f MHz | Window %.3f-%.3f MHz (%.2f MSPS)",
				app.tuned_freq_hz / 1e6, app.cfg.start_freq_hz / 1e6, app.cfg.stop_freq_hz / 1e6, app.cfg.sample_rate_hz / 1e6,
			)
		} else {
			app.status_msg = fmt.tprintf("Tuned DDC to %.5f MHz", app.tuned_freq_hz / 1e6)
		}

	case ',': // Step Portugal CB channel DOWN (works in BOTH CB mode and Wideband Scan mode!)
		cur := cb_portugal_find_channel(app.tuned_freq_hz)
		nxt := cur - 1 if cur > 1 else (CB_NUM_CHANNELS if cur == 1 else 19)
		app_tune_cb_channel(app, nxt)

	case '.': // Step Portugal CB channel UP (works in BOTH CB mode and Wideband Scan mode!)
		cur := cb_portugal_find_channel(app.tuned_freq_hz)
		nxt := cur + 1 if (cur >= 1 && cur < CB_NUM_CHANNELS) else (1 if cur == CB_NUM_CHANNELS else 19)
		app_tune_cb_channel(app, nxt)

	case 'x', 'X': // Clear detections & restart fresh integration
		tracker_clear(&app.tracker)
		spectrum_reset_integration(&app.spec, app.fs_work, app.center_freq_hz)
		zoom_reset(&app.zoom)
		app.status_msg = "Cleared signal list & restarted integration"
	}

	return true
}

// Application entry point: parses CLI, initializes engines/hardware/audio/worker, and runs interactive TUI loop.
main :: proc() {
	cfg := default_config()
	ok_cli, init_tune_hz := parse_cli_args(&cfg)
	if !ok_cli {
		return
	}

	if cfg.run_self_test {
		ok := run_all_self_tests()
		if !ok {
			os.exit(1)
		}
		return
	}
	if cfg.run_bench_300s {
		ok := run_300s_mds_benchmark()
		if !ok {
			os.exit(1)
		}
		return
	}

	app := new(App_State)
	defer free(app)
	app.cfg = cfg
	app.running = true

	// Initialize core DSP engines
	fs_work, _, init_center, _ := choose_baseband_plan(&app.cfg)
	app.dc_blocker        = dc_blocker_init(0.9995)
	app.iq_bal            = iq_balance_init(1e-4, !app.cfg.use_simulator && len(app.cfg.replay_file_path) == 0)
	app.blanker           = impulse_blanker_init(6.5, app.cfg.impulse_blanker_on)
	app.auto_gain_managed = app.cfg.auto_gain_on_start
	app.spec       = spectrum_init(MAIN_FFT_SIZE, fs_work, init_center, app.cfg.integration_sec)
	app.ddc        = ddc_init(fs_work, 65536)
	app.zoom       = zoom_init()
	app.demod      = demod_init()
	app.morse      = morse_decoder_init(CHANNEL_RATE_HZ, 700.0)
	app.audio_nr   = audio_nr_init(app.cfg.nr_level)
	app.audio_nr_r = audio_nr_init(app.cfg.nr_level)
	app.audio_bpf  = audio_final_bpf_init(CHANNEL_RATE_HZ, app.cfg.audio_bpf_enabled, app.cfg.audio_bpf_start_hz, app.cfg.audio_bpf_end_hz)
	app.tracker    = tracker_init()
	tracker_init_pool(&app.tracker, app.cfg.worker_threads)
	app.memories   = memory_bank_init(app.cfg.memories_file_path)
	_, mem_loaded, _ := memory_bank_load_toml(&app.memories)
	if init_tune_hz > 0.0 {
		app.tuned_freq_hz = init_tune_hz
		app.manual_tune_lock = true
		app.tile_locked = true
	}
	app_configure_baseband(app)
	app.active_demod = app.cfg.demod_mode if app.cfg.demod_mode != .Auto else default_demod_for_freq(app.tuned_freq_hz)
	// Capture exact known startup state BEFORE recalling any CLI --mem / <num> M memory so 'R' resets cleanly!
	app_capture_startup_snapshot(app)

	defer {
		memory_bank_destroy(&app.memories)
		iq_ring_disable(&app.iq_ring)
		iq_replay_close(&app.iq_replay)
		audio_ring_disable(&app.aud_ring)
		fir_destroy(&app.base_fir)
		spectrum_destroy(&app.spec)
		ddc_destroy(&app.ddc)
		zoom_destroy(&app.zoom)
		demod_destroy(&app.demod)
		audio_nr_destroy(&app.audio_nr)
		audio_nr_destroy(&app.audio_nr_r)
		tracker_destroy(&app.tracker)
	}

	// Open IQ Replay File, Calibrated RF Simulator, OR Live SDRplay Hardware
	if len(app.cfg.replay_file_path) > 0 {
		ok_rp, rp_msg := iq_replay_open(&app.iq_replay, app.cfg.replay_file_path, app.cfg.sample_rate_hz, app.center_freq_hz)
		if !ok_rp {
			fmt.eprintfln("ERROR: %s", rp_msg)
			os.exit(1)
		}
		app.cfg.sample_rate_hz = math.clamp(app.iq_replay.sample_rate_hz, SDR_MIN_RATE_HZ, SDR_MAX_RATE_HZ)
		app.cfg.mode = .Wideband_Scan
		span_h := 0.45 * app.iq_replay.sample_rate_hz
		app.cfg.start_freq_hz = max(50_000.0, app.iq_replay.center_freq_hz - span_h)
		app.cfg.stop_freq_hz  = app.iq_replay.center_freq_hz + span_h
		if init_tune_hz <= 0.0 {
			app.tuned_freq_hz = app.iq_replay.center_freq_hz
		}
		app.tile_locked = true
		app_configure_baseband(app)
		app.device_desc = "IQ-REPLAY"
		app.status_msg = rp_msg
	} else if app.cfg.use_simulator {
		app.sim = sim_init(app.fs_work, app.center_freq_hz, app.cfg.mode, app.cfg.start_freq_hz, app.cfg.stop_freq_hz)
		app.device_desc = "CALIBRATED-SIM"
	} else {
		ok, err_msg := sdr_input_open(&app.sdr_dev, &app.cfg, app.center_freq_hz, app.cfg.stop_freq_hz - app.cfg.start_freq_hz)
		if !ok {
			fmt.eprintfln("ERROR: %s", err_msg)
			fmt.eprintln("Tip: Run with --sim to launch the built-in calibrated sub-noise RF simulator.")
			os.exit(1)
		}
		app.device_desc = fmt.tprintf("SDRplay %s (%s)", app.sdr_dev.device_name, app.sdr_dev.serial_no)
	}
	defer {
		if app.cfg.use_simulator && !app.iq_replay.active {
			sim_destroy(&app.sim)
		} else if app.sdr_dev.opened {
			sdr_input_close(&app.sdr_dev)
		}
	}

	// Optional startup Circular RAM Recorders (16/32 GB IQ & 1 GB 48 kHz WAV)
	if app.cfg.iq_ring_init_gb > 0 {
		_, rmsg := iq_ring_enable_gb(&app.iq_ring, app.cfg.iq_ring_init_gb, app.cfg.sample_rate_hz, app.center_freq_hz)
		app.status_msg = rmsg
	}
	if app.cfg.audio_ring_init_on {
		_, amsg := audio_ring_enable_bytes(&app.aud_ring, AUDIO_REC_DEFAULT_BYTES)
		app.status_msg = amsg
	}

	// Recall startup memory slot immediately if requested on command line (`rf_detector 42 M` or `--mem 42`)
	if app.cfg.startup_memory_slot > 0 {
		ok_rm, rm_msg := app_recall_memory_slot(app, app.cfg.startup_memory_slot)
		app.status_msg = rm_msg
		if ok_rm {
			// Apply recalled baseband right away before worker launches
			app.need_reset = false
			app_configure_baseband(app)
			if app.cfg.use_simulator && !app.iq_replay.active {
				sim_destroy(&app.sim)
				app.sim = sim_init(app.fs_work, app.center_freq_hz, app.cfg.mode, app.cfg.start_freq_hz, app.cfg.stop_freq_hz)
			} else if !app.cfg.use_simulator && !app.iq_replay.active && app.sdr_dev.streaming {
				_ = sdr_input_retune(&app.sdr_dev, app.center_freq_hz, app.cfg.stop_freq_hz - app.cfg.start_freq_hz)
			}
		}
	} else if mem_loaded > 0 && len(app.status_msg) == 0 {
		app.status_msg = fmt.tprintf("Loaded %d TOML memories from %s (press 'M' to recall, 'P' to save, 'R' to reset)", mem_loaded, app.memories.path)
	}

	// Open Odin vendor:miniaudio audio output (graceful fallback if unavailable)
	if app.cfg.audio_enabled {
		if !audio_output_init(&app.audio_out, app.cfg.audio_volume, app.cfg.audio_muted) {
			app.status_msg = "Audio device unavailable (running visual/logging only)"
		}
	}
	defer audio_output_destroy(&app.audio_out)

	// Open optional signal log file
	if app.cfg.logging_enabled {
		if !logger_open(&app.logger, app.cfg.log_file_path, &app.cfg, app.device_desc) {
			app.status_msg = fmt.tprintf("Warning: could not open log file %s", app.cfg.log_file_path)
		}
	}
	defer {
		if app.logger.enabled {
			logger_log_snapshot(&app.logger, &app.tracker, app.cfg.sort_mode)
			logger_close(&app.logger)
		}
	}

	// Launch background DSP worker thread
	worker := thread.create(dsp_worker_proc)
	worker.data = app
	thread.start(worker)
	defer {
		sync.atomic_store_explicit(&app.running, false, .Release)
		thread.join(worker)
		thread.destroy(worker)
	}

	// Optional automatic optimal Fixed-Gain + RF LNA calibration right at startup
	if app.cfg.auto_gain_on_start {
		app_run_auto_gain_calibration(app)
		// Update startup snapshot's calibrated gain so pressing 'R' restores optimal startup gain cleanly!
		if app.cfg.startup_memory_slot <= 0 {
			sync.mutex_lock(&app.mutex)
			app.startup_snap.cfg.lna_state = app.cfg.lna_state
			app.startup_snap.cfg.if_gr_db  = app.cfg.if_gr_db
			sync.mutex_unlock(&app.mutex)
		}
	}

	// Non-interactive headless diagnostic capture mode (great for automated verification!)
	if app.cfg.headless_seconds > 0.0 {
		end_ms := now_unix_ms() + i64(math.round(app.cfg.headless_seconds * 1000.0))
		for now_unix_ms() < end_ms {
			time.sleep(100 * time.Millisecond)
		}
		ts := Terminal_State{is_tty = false, cols = 140, rows = 44}
		sync.mutex_lock(&app.mutex)
		ui_ctx := app_make_ui_context(app)
		ui_render_frame(&ts, &ui_ctx)
		sync.mutex_unlock(&app.mutex)
		return
	}

	// Interactive Terminal UI Loop (updates at 1s or 2s + immediately on keypress!)
	ts: Terminal_State
	term_init(&ts, app.cfg.plain_output)
	defer term_restore(&ts)

	last_render_ms: i64 = 0
	for {
		key := term_poll_key(50) // 50 ms non-blocking poll
		force_redraw := false
		should_quit := false
		if key != 0 {
			for step_k := 0; step_k < 12 && key != 0; step_k += 1 {
				if !handle_keypress(app, &ts, key) {
					should_quit = true
					break
				}
				force_redraw = true
				// Stop batching immediately if a key scheduled cross-band auto-gain recalibration
				sync.mutex_lock(&app.mutex)
				recal_p := app.need_auto_gain_recal
				sync.mutex_unlock(&app.mutex)
				if recal_p {
					break
				}
				if step_k + 1 < 12 {
					key = term_poll_key(0)
				}
			}
			if should_quit {
				break
			}
		}

		// Execute deferred cross-band auto-gain recalibration OUTSIDE app.mutex so DSP keeps streaming!
		do_recal := false
		sync.mutex_lock(&app.mutex)
		if app.need_auto_gain_recal {
			app.need_auto_gain_recal = false
			do_recal = true
		}
		sync.mutex_unlock(&app.mutex)
		if do_recal {
			app_run_auto_gain_calibration(app)
			sync.mutex_lock(&app.mutex)
			if app.seek_dir != 0 {
				app.seek_wait_ms = now_unix_ms() + 650
			}
			sync.mutex_unlock(&app.mutex)
			force_redraw = true
		}

		if !app.cfg.use_simulator && sync.atomic_load_explicit(&app.sdr_dev.device_removed, .Acquire) {
			app.status_msg = "ERROR: SDRplay USB device disconnected!"
			force_redraw = true
		}

		now_ms := now_unix_ms()
		refresh_ms := i64(math.round(app.cfg.refresh_sec * 1000.0))
		if force_redraw || (now_ms - last_render_ms >= refresh_ms) {
			last_render_ms = now_ms
			sync.mutex_lock(&app.mutex)
			ui_ctx := app_make_ui_context(app)
			ui_render_frame(&ts, &ui_ctx)
			sync.mutex_unlock(&app.mutex)
		}
	}
}
