// RF Receiver Contact Detector - Global Configuration and Types
//
// Precision Policy:
//   All DSP, FFT, filter, statistical, demodulation, and audio noise reduction
//   computations use f64 and complex128 exclusively. Hardware ADC samples (i16)
//   are converted to f64/complex128 at ingestion, and audio output is converted
//   from f64 to f32 only at the final vendor:miniaudio hardware callback boundary.
//
// Gain Policy (Fixed High Gain vs Hardware AGC):
//   Hardware AGC is DISABLED by default for sub-noise archaeological detection.
//   Sub-noise radiometric integration depends on a stationary noise floor over
//   seconds or minutes: Gain_dB = 5 * log10(B * T). Hardware AGC changes IF/LNA
//   gain whenever a strong nearby signal keys up, shifting the entire noise
//   floor and destroying signals at -10 to -20 dB SNR. Instead, we lock a
//   constant high-sensitivity (LNAstate, gRdB) setting with an automatic ADC
//   overload guard that only backs off gRdB if clipping occurs.

package main

import "core:math"

// ---------------------------------------------------------------------------
// Hardware and Sample Rate Constants (SDRplay 6 MSPS = 14-bit ADC mode)
// ---------------------------------------------------------------------------

SDR_SAMPLE_RATE_HZ :: f64(6_000_000.0) // Default 6.0 MSPS -> max 14-bit ADC bandwidth on RSP
SDR_MIN_RATE_HZ    :: f64(2_000_000.0) // Minimum SDRplay RSP ADC sample rate
SDR_MAX_RATE_HZ    :: f64(10_000_000.0)// Maximum standard wideband SDRplay RSP sample rate
SDR_USABLE_SPAN_HZ :: f64(4_800_000.0) // Default clean passband at 6.0 MSPS
SDR_FULL_SCALE     :: f64(32768.0)     // Signed 16-bit container scale from SDRplay API
DBM_REF_0GR_DBM    :: f64(-45.0)       // Calibrated 0 dBFS antenna reference at 0 dB total GR (50 ohm)

// Working baseband reference rates (6.0 MSPS defaults; custom rates compute optimal divisors dynamically)
BASEBAND_NARROW_HZ :: f64(600_000.0)
BASEBAND_MED_HZ    :: f64(3_000_000.0)
BASEBAND_WIDE_HZ   :: f64(6_000_000.0)

// Selected-channel audio and high-resolution zoom DDC rate
CHANNEL_RATE_HZ    :: f64(24_000.0)    // 24 kS/s complex I/Q (+/-12 kHz channel window)
AUDIO_OUT_RATE_HZ  :: f64(48_000.0)    // 48 kS/s stereo output to vendor:miniaudio (exact 2x upsample)

// FFT sizes (powers of two for from-scratch Radix-2 Cooley-Tukey FFT)
MAIN_FFT_SIZE      :: 16384 // 36.62 Hz RBW at 600 kS/s; 183.1 Hz at 3 MS/s; 366.2 Hz at 6 MS/s
ZOOM_FFT_FAST_SIZE :: 4096  // 5.86 Hz RBW at 24 kS/s (fast ~6 Hz update)
ZOOM_FFT_QRSS_SIZE :: 16384 // 1.46484375 Hz RBW at 24 kS/s (exact WSPR grid & -25 dB AM carrier)
AUDIO_NR_FFT_SIZE  :: 512   // 46.875 Hz bin width at 24 kS/s (~21.3 ms speech STFT frame)

// Display and tracking limits
MAX_SIGNALS           :: 128
MAX_WATERFALL_ROWS    :: 64
MAX_WATERFALL_COLS    :: 512
TIMELINE_SLOTS        :: 48  // Rolling ON/OFF history slots per signal (50-100 ms each)
CAPTURE_RING_SAMPLES  :: 1 << 20 // 1,048,576 raw I/Q sample pairs (~174 ms at 6 MSPS)
AUDIO_RING_SAMPLES    :: 1 << 16 // 65,536 f64 audio frames (~1.36 s at 48 kHz)

// Mathematical constants
TWO_PI :: f64(6.28318530717958647692528676655900576839433879875021)

// ---------------------------------------------------------------------------
// Enumerations
// ---------------------------------------------------------------------------

// Top-level receiver operating mode: Portugal 40-CH CB band or arbitrary wideband archaeological scan.
Operating_Mode :: enum {
	CB_Portugal,   // Dedicated Portugal / CEPT 40-channel 27 MHz Citizen Band
	Wideband_Scan, // Arbitrary [f_start, f_stop] archaeological spectrum scanner
}

// Active sort order for the interactive detected-signal table.
Sort_Mode :: enum {
	By_Frequency,
	By_Power_SNR,
	By_Modulation,
}

// Blindly classified analog, voice, Morse, digital, or sub-noise signal categories.
// Existing modulations appear first, followed strictly by PM, FSK, ASK, APSK, BPSK, GFSK, OFDM, DSSS, FHSS, QAM.
Modulation_Type :: enum {
	Unknown_SubNoise,
	AM,
	Sync_AM,
	NBFM,
	WBFM,
	USB,
	LSB,
	SSB_Unknown,
	CW_Morse,
	FT8,
	WSPR,
	RTTY,
	PSK31,
	Digital_Other,
	Carrier_Beacon,
	// Extended digital / spread-spectrum / phase-amplitude modulations (exact requested order)
	PM,
	FSK,
	ASK,
	APSK,
	BPSK,
	GFSK,
	OFDM,
	DSSS,
	FHSS,
	QAM,
}

// User-selectable or AUTO-selected audio demodulator modes.
// Existing modes appear first, followed strictly by PM, FSK, ASK, APSK, BPSK, GFSK, OFDM, DSSS, FHSS, QAM.
Demod_Mode :: enum {
	Auto,        // Automatically match classified modulation of selected signal
	AM,          // Envelope AM detector (CB, Airband, MW/SW broadcast)
	Sync_AM,     // Coherent carrier-PLL Synchronous AM detector
	FM,          // Narrowband FM phase discriminator (CB, PMR446, 2m, Marine)
	WBFM,        // Wideband FM broadcast Mono (87.5-108 MHz, 50 us EU de-emphasis + RDS)
	WBFM_Stereo, // Wideband FM broadcast Stereo (19 kHz Pilot PLL + 38 kHz L-R + RDS)
	USB,         // Upper Sideband Weaver complex bandpass demodulator
	LSB,         // Lower Sideband Weaver complex bandpass demodulator
	CW,          // Narrow 400 Hz CW filter centered at 700 Hz pitch + Morse Decoder
	// Extended demodulation modes (exact requested order)
	PM,          // Coherent carrier-PLL Phase Modulation demodulator
	FSK,         // Frequency-Shift Keying discriminator + baseband slicer/monitor
	ASK,         // Amplitude-Shift Keying / OOK envelope demodulator
	APSK,        // Amplitude-Phase Shift Keying (concentric ring) coherent demodulator
	BPSK,        // Binary Phase-Shift Keying 2nd-order Costas Loop demodulator
	GFSK,        // Gaussian Frequency-Shift Keying matched continuous-phase demodulator
	OFDM,        // Orthogonal Frequency-Division Multiplexing 64-pt FFT subcarrier monitor
	DSSS,        // Direct-Sequence Spread Spectrum chip delay-and-multiply despreader
	FHSS,        // Frequency-Hopping Spread Spectrum wideband hop-tracking discriminator
	QAM,         // Quadrature Amplitude Modulation 4-quadrant Costas Loop demodulator
}

// Control policy for the SDRplay hardware FM Broadcast (87.5-108 MHz) band-stop notch filter.
FM_Notch_Mode :: enum {
	Auto,      // Automatically ON whenever outside Portugal FM Broadcast (87.5 - 108.0 MHz)
	Force_On,  // Always ON
	Force_Off, // Always OFF
}

// Audio noise reduction intensity levels from OFF to heavy L3 MMSE-Wiener + speech gate.
Noise_Reduction_Level :: enum {
	Off    = 0, // Bypass noise reduction (raw demodulated audio)
	Light  = 1, // Level 1: Gentle voice BPF + mild MMSE-Wiener (~12 dB NR)
	Medium = 2, // Level 2: Tight voice BPF + 50/100 Hz notch + medium Wiener (~20 dB NR)
	Heavy  = 3, // Level 3: Archaeological formant BPF + notch + aggressive Wiener + speech gate (~30 dB NR)
}

// Braille waterfall scaling mode: Hybrid Sub-Noise + Full dBm or Linear Full dBm.
Waterfall_View_Mode :: enum {
	Excess_ZScore, // Archaeological view: highlights sub-noise excess energy above noise floor
	Raw_Power_dB,  // Classical power waterfall in dBFS
}

// Receiver front-end gain policy: Fixed-Locked constant gain (optimal for sub-noise) or Hardware AGC.
Gain_Policy :: enum {
	Fixed_Locked, // Optimal for sub-noise detection: constant LNA + constant IF gRdB + overload guard
	Hardware_AGC, // Optional SDRplay hardware AGC (warns user: shifts radiometric baseline)
}

// Selectable physical SDRplay antenna input ports (A, B, or C/BNC).
Antenna_Port :: enum {
	Port_A, // RSPdx/RSPdx-R2 SMA Port A (1 kHz - 2 GHz) / RSP2 Ant A
	Port_B, // RSPdx/RSPdx-R2 SMA Port B (1 kHz - 2 GHz) / RSP2 Ant B
	Port_C, // RSPdx/RSPdx-R2 BNC Port C (1 kHz - 200 MHz) / RSP2 Hi-Z
}

// Optional per-band Custom Filter with Bandwidth or Passband [freq_start .. freq_end] Selection
Custom_Filter_Spec :: struct {
	enabled       : bool,
	is_passband   : bool, // True when user explicitly set [freq_start_hz .. freq_end_hz]
	freq_start_hz : f64,  // Lower passband cutoff Hz (positive audio/SSB or negative RF offset)
	freq_end_hz   : f64,  // Upper passband cutoff Hz
	bw_hz         : f64,  // Total filter passband bandwidth in Hz (e.g. 300, 2400, 3000, 6000, 150000)
	taps          : int,  // Sharp Blackman-Harris linear-phase FIR tap count
}

CUSTOM_FILTER_BAND_SLOTS :: 11 // 0..9 = BAND_PRESETS, 10 = Custom Wideband Scan

// ---------------------------------------------------------------------------
// Application Configuration
// ---------------------------------------------------------------------------

// Complete runtime configuration for hardware, DSP, filters, decoders, recorders, UI, and logging.
App_Config :: struct {
	mode               : Operating_Mode,
	use_simulator      : bool,
	run_self_test      : bool,
	run_bench_300s     : bool, // Run full 300-second integration -dBm MDS benchmark across all 22 modulations
	headless_seconds   : f64, // > 0 runs non-interactive diagnostic capture for N seconds
	plain_output       : bool, // Disable screen clear escape sequences for pipes/logs

	// Frequency interval [start_freq_hz, stop_freq_hz]
	start_freq_hz      : f64,
	stop_freq_hz       : f64,

	// SDRplay hardware settings (customizable 2..10 MSPS, Port A/B/C)
	sample_rate_hz     : f64,
	antenna_port       : Antenna_Port,
	gain_policy        : Gain_Policy,
	auto_gain_on_start : bool, // Run one-shot optimal fixed gain + LNA calibration on startup
	if_gr_db           : i32, // IF gain reduction (20..59 dB; lower = higher gain)
	lna_state          : u8,  // LNA state (0 = max RF gain; higher = more attenuation)
	ppm_correction     : f64,
	cal_dbm_offset     : f64, // Optional user dBm calibration trim (default 0.0 dB)
	rf_notch_auto      : bool,
	fm_notch_mode      : FM_Notch_Mode, // Auto ON outside Portugal FM band (87.5-108 MHz)

	// Per-band Custom Filter with Bandwidth Selection (OFF by default unless user enables it)
	active_band_idx    : int,
	band_filters       : [CUSTOM_FILTER_BAND_SLOTS]Custom_Filter_Spec,

	// Final-stage output Audio Bandpass Filter (freq_start .. freq_end Hz, immediately before output)
	audio_bpf_enabled  : bool,
	audio_bpf_start_hz : f64,
	audio_bpf_end_hz   : f64,

	// Circular RAM Recorders & IQ File Replay startup options
	iq_ring_init_gb    : int,    // 0=OFF, 16=16GB, 32=32GB circular IQ RAM buffer
	audio_ring_init_on : bool,   // Enable 1 GB 48 kHz Stereo WAV circular RAM buffer on startup
	replay_file_path   : string, // Optional IQ file path to replay on startup

	// Spectrum integration & UI refresh
	refresh_sec        : f64, // 1.0 or 2.0 seconds (configurable live)
	integration_sec    : f64, // Sliding integration window (2, 5, 10, 30, 60 s)
	dwell_sec          : f64, // Dwell time per tile in multi-hop wideband scan
	impulse_blanker_on : bool,

	// Audio, demodulation, squelch & clarifier (fine frequency adjustment)
	audio_enabled      : bool,
	audio_muted        : bool,
	audio_volume       : f64, // 0.0 .. 3.0
	demod_mode         : Demod_Mode,
	nr_level           : Noise_Reduction_Level,
	squelch_enabled    : bool,
	squelch_dbm        : f64, // RF power squelch threshold in -dBm (-140..0)
	clarifier_step_hz  : f64, // Fine clarifier step in Hz (10, 25, 50, 100, 250, 1000)

	// Display, logging, multi-core analysis & TOML 10,000-Memory Bank
	sort_mode           : Sort_Mode,
	waterfall_mode      : Waterfall_View_Mode,
	spectrum_zoom       : f64,    // Visual spectrum/waterfall zoom centered on tuned signal (1, 4, 16, 64)
	log_file_path       : string,
	logging_enabled     : bool,
	memories_file_path  : string, // Persistent TOML memory bank file (up to 10,000 slots)
	startup_memory_slot : int,    // Optional memory slot (1..10000) recalled on launch via CLI
	worker_threads      : int,    // CPU worker threads for parallel IQ classification (0 = auto all cores)
}

// Constructs the default App_Config initialized to Portugal CB, 6.0 MSPS 14-bit, Port-A, Fixed-Lock gain.
default_config :: proc() -> App_Config {
	cfg := App_Config{
		mode               = .CB_Portugal,
		use_simulator      = false,
		run_self_test      = false,
		headless_seconds   = 0.0,
		plain_output       = false,

		start_freq_hz      = 26_960_000.0,
		stop_freq_hz       = 27_410_000.0,

		sample_rate_hz     = SDR_SAMPLE_RATE_HZ,
		antenna_port       = .Port_A,
		gain_policy        = .Fixed_Locked,
		if_gr_db           = 32, // High constant gain with ~55 dB 14-bit headroom
		lna_state          = 1,  // High LNA sensitivity without HF front-end overload
		ppm_correction     = 0.0,
		cal_dbm_offset     = 0.0,
		rf_notch_auto      = true,
		fm_notch_mode      = .Auto,

		active_band_idx    = 0, // CB Portugal slot
		audio_bpf_enabled  = false,
		audio_bpf_start_hz = 250.0,
		audio_bpf_end_hz   = 3200.0,

		refresh_sec        = 1.0,
		integration_sec    = 10.0,
		dwell_sec          = 2.5,
		impulse_blanker_on = true,

		audio_enabled      = true,
		audio_muted        = false,
		audio_volume       = 1.0,
		demod_mode         = .Auto,
		nr_level           = .Light,
		squelch_enabled    = false,
		squelch_dbm        = -100.0,
		clarifier_step_hz  = 25.0, // Ideal fine step for LSB/USB voice tuning!

		sort_mode           = .By_Frequency,
		waterfall_mode      = .Excess_ZScore,
		spectrum_zoom       = 1.0,
		log_file_path       = "rf_contacts.log",
		logging_enabled     = false,
		memories_file_path  = "rf_memories.toml",
		startup_memory_slot = 0,
	}
	// Pre-seed sensible default bandwidths per band (all DISABLED until user enables them!)
	default_bws := [CUSTOM_FILTER_BAND_SLOTS]f64{
		6000.0,   // 0: CB Portugal
		2400.0,   // 1: 80m HF
		2400.0,   // 2: 40m HF
		2400.0,   // 3: 20m HF
		2400.0,   // 4: 10m HF
		150000.0, // 5: FM Broadcast
		6000.0,   // 6: Airband AM
		12500.0,  // 7: 2m VHF
		12500.0,  // 8: Marine VHF
		12500.0,  // 9: PMR446
		2400.0,   // 10: Custom Scan Span
	}
	for i in 0 ..< CUSTOM_FILTER_BAND_SLOTS {
		cfg.band_filters[i] = Custom_Filter_Spec{
			enabled = false,
			bw_hz   = default_bws[i],
			taps    = custom_filter_auto_taps(default_bws[i]),
		}
	}
	return cfg
}

// Returns the short display label for a Modulation_Type value.
modulation_name :: proc(m: Modulation_Type) -> string {
	switch m {
	case .Unknown_SubNoise: return "SUB-NOISE"
	case .AM:               return "AM"
	case .Sync_AM:          return "SYNC-AM"
	case .NBFM:             return "NBFM"
	case .WBFM:             return "WBFM"
	case .USB:              return "USB"
	case .LSB:              return "LSB"
	case .SSB_Unknown:      return "SSB(?)"
	case .CW_Morse:         return "CW-MORSE"
	case .FT8:              return "FT8"
	case .WSPR:             return "WSPR"
	case .RTTY:             return "RTTY"
	case .PSK31:            return "PSK31"
	case .Digital_Other:    return "DIGITAL"
	case .Carrier_Beacon:   return "CARRIER"
	case .PM:               return "PM"
	case .FSK:              return "FSK"
	case .ASK:              return "ASK"
	case .APSK:             return "APSK"
	case .BPSK:             return "BPSK"
	case .GFSK:             return "GFSK"
	case .OFDM:             return "OFDM"
	case .DSSS:             return "DSSS"
	case .FHSS:             return "FHSS"
	case .QAM:              return "QAM"
	}
	return "UNKNOWN"
}

// Returns the short display label for a Demod_Mode value.
demod_mode_name :: proc(d: Demod_Mode) -> string {
	switch d {
	case .Auto:        return "AUTO"
	case .AM:          return "AM"
	case .Sync_AM:     return "SYNC-AM"
	case .FM:          return "NBFM"
	case .WBFM:        return "WBFM-MONO"
	case .WBFM_Stereo: return "WBFM-STEREO"
	case .USB:         return "USB"
	case .LSB:         return "LSB"
	case .CW:          return "CW"
	case .PM:          return "PM"
	case .FSK:         return "FSK"
	case .ASK:         return "ASK"
	case .APSK:        return "APSK"
	case .BPSK:        return "BPSK"
	case .GFSK:        return "GFSK"
	case .OFDM:        return "OFDM"
	case .DSSS:        return "DSSS"
	case .FHSS:        return "FHSS"
	case .QAM:         return "QAM"
	}
	return "AUTO"
}

// Returns the short display label for an FM_Notch_Mode value.
fm_notch_mode_name :: proc(m: FM_Notch_Mode) -> string {
	switch m {
	case .Auto:      return "AUTO"
	case .Force_On:  return "ON"
	case .Force_Off: return "OFF"
	}
	return "AUTO"
}

// Portugal FM Broadcast Band boundaries (87.5 - 108.0 MHz, with clean filter guard margin)
PT_FM_BAND_START_HZ :: f64(87_500_000.0)
PT_FM_BAND_STOP_HZ  :: f64(108_000_000.0)

// Returns true when freq_hz lies inside Portugal FM Broadcast band (87.5-108 MHz plus guard margin).
is_inside_pt_fm_band :: proc(freq_hz: f64) -> bool {
	return freq_hz >= 84_000_000.0 && freq_hz <= 111_500_000.0
}

// Evaluates whether the hardware FM Broadcast notch should be active for mode and center_freq_hz.
should_enable_fm_notch :: proc(mode: FM_Notch_Mode, center_freq_hz: f64) -> bool {
	switch mode {
	case .Auto:      return !is_inside_pt_fm_band(center_freq_hz)
	case .Force_On:  return true
	case .Force_Off: return false
	}
	return !is_inside_pt_fm_band(center_freq_hz)
}

// ---------------------------------------------------------------------------
// Band Presets (Portugal / Europe / Global HF-VHF-UHF Bands)
// ---------------------------------------------------------------------------

// Preset definition for a standard HF/VHF/UHF radio band (bounds, default tune, default demodulator).
Band_Preset :: struct {
	key          : u8,
	short_name   : string,
	description  : string,
	mode         : Operating_Mode,
	start_hz     : f64,
	stop_hz      : f64,
	default_tune : f64,
	default_demod: Demod_Mode,
}

BAND_PRESETS :: [10]Band_Preset{
	{'1', "cb",     "CB Portugal 27 MHz (40 CEPT Ch)",    .CB_Portugal,   26_960_000.0,  27_410_000.0,  27_185_000.0, .AM},
	{'2', "80m",    "HF 80m Amateur (LSB/CW/FT8)",        .Wideband_Scan,  3_500_000.0,   3_800_000.0,   3_650_000.0, .LSB},
	{'3', "40m",    "HF 40m Amateur (LSB/CW/FT8/WSPR)",   .Wideband_Scan,  7_000_000.0,   7_200_000.0,   7_100_000.0, .LSB},
	{'4', "20m",    "HF 20m Amateur (USB/CW/FT8/WSPR)",   .Wideband_Scan, 14_000_000.0,  14_350_000.0,  14_200_000.0, .USB},
	{'5', "10m",    "HF 10m Amateur (USB/FM/CW/FT8)",     .Wideband_Scan, 28_000_000.0,  29_700_000.0,  28_400_000.0, .USB},
	{'6', "fm",     "FM Broadcast Portugal (87.5-108)",   .Wideband_Scan, 87_500_000.0, 108_000_000.0,  97_400_000.0, .WBFM_Stereo},
	{'7', "air",    "Airband VHF Aviation (AM Voice)",    .Wideband_Scan,118_000_000.0, 137_000_000.0, 118_100_000.0, .AM},
	{'8', "2m",     "VHF 2m Amateur (NBFM/SSB/CW)",       .Wideband_Scan,144_000_000.0, 146_000_000.0, 145_500_000.0, .FM},
	{'9', "marine", "Marine VHF Portugal (Ch16 156.8)",   .Wideband_Scan,156_000_000.0, 162_050_000.0, 156_800_000.0, .FM},
	{'0', "pmr446", "PMR446 EU Walkie-Talkie (16 Ch FM)", .Wideband_Scan,446_000_000.0, 446_200_000.0, 446_006_250.0, .FM},
}

// Looks up a Band_Preset and its slot index by interactive menu hotkey ('0'..'9').
find_band_preset_by_key :: proc(key: u8) -> (Band_Preset, int, bool) {
	presets := BAND_PRESETS
	for p, idx in presets {
		if p.key == key {
			return p, idx, true
		}
	}
	return {}, 10, false
}

// Looks up a Band_Preset and its slot index by CLI short name (e.g. 'cb', '40m', 'fm').
find_band_preset_by_name :: proc(name: string) -> (Band_Preset, int, bool) {
	presets := BAND_PRESETS
	for p, idx in presets {
		if p.short_name == name {
			return p, idx, true
		}
	}
	return {}, 10, false
}

// ---------------------------------------------------------------------------
// SDRplay RSP ADC Bit-Depth, Sample Rate Presets, Antenna & Custom Filter
// ---------------------------------------------------------------------------

// Exact Mirics MSi2500 / SDRplay RSP ADC resolution vs sample rate:
//   <= 6.048 MSPS -> 14-bit (~86 dB SQNR)
//   <= 8.064 MSPS -> 12-bit (~74 dB SQNR)
//   <= 9.216 MSPS -> 10-bit (~62 dB SQNR)
//    > 9.216 MSPS ->  8-bit (~50 dB SQNR)
sdr_adc_bit_depth :: proc(fs_hz: f64) -> int {
	if fs_hz <= 6_048_000.0 { return 14 }
	if fs_hz <= 8_064_000.0 { return 12 }
	if fs_hz <= 9_216_000.0 { return 10 }
	return 8
}

// Clean flat usable spectrum span (Hz) for a given SDRplay ADC sample rate.
// Respects BOTH 80% Nyquist anti-aliasing margin AND the hardware MSi001 analog IF filter passband
// so the outer edges of the VFO window never sit in the analog IF stopband!
sdr_usable_span_for_rate :: proc(fs_hz: f64) -> f64 {
	if fs_hz < 5_000_000.0 {
		// Hardware analog IF filter is BW_1_536 for 2.0..4.8 MSPS (MSi001 has no 2..4 MHz IF step)
		return min(0.80 * fs_hz, 1_536_000.0)
	}
	if fs_hz < 7_000_000.0 {
		return min(0.80 * fs_hz, 4_800_000.0) // Flat inside BW_5_000
	}
	if fs_hz < 8_500_000.0 {
		return min(0.80 * fs_hz, 5_800_000.0) // Flat inside BW_6_000
	}
	if fs_hz < 9_500_000.0 {
		return min(0.80 * fs_hz, 6_800_000.0) // Flat inside BW_7_000
	}
	return min(0.80 * fs_hz, 7_800_000.0)     // Flat inside BW_8_000
}

// Preset entry pairing an SDRplay sample rate (Hz) with exact ADC bit depth and analog IF bandwidth.
Sample_Rate_Preset :: struct {
	key         : u8,
	fs_hz       : f64,
	bits        : int,
	if_bw_label : string,
	note        : string,
}

SAMPLE_RATE_PRESETS :: [10]Sample_Rate_Preset{
	{'1',  2_000_000.0, 14, "1.536 MHz", "Lowest CPU / narrow HF & CB monitoring (1.54 MHz flat)"},
	{'2',  2_400_000.0, 14, "1.536 MHz", "Exact 100x24kHz / ultra-clean 14-bit (1.54 MHz flat)"},
	{'3',  3_000_000.0, 14, "1.536 MHz", "Exact 125x24kHz / oversampled 14-bit (1.54 MHz flat)"},
	{'4',  4_000_000.0, 14, "1.536 MHz", "High-oversample 14-bit / ultra-clean IF (1.54 MHz flat)"},
	{'5',  4_800_000.0, 14, "1.536 MHz", "Exact 200x24kHz / max-oversample 14-bit (1.54 MHz flat)"},
	{'6',  6_000_000.0, 14, "5.000 MHz", "Recommended max 14-bit wideband (4.80 MHz flat)"},
	{'7',  7_200_000.0, 12, "6.000 MHz", "Wideband 12-bit (5.76 MHz flat)"},
	{'8',  8_000_000.0, 12, "6.000 MHz", "Wideband 12-bit (5.80 MHz flat inside 6 MHz IF)"},
	{'9',  9_000_000.0, 10, "7.000 MHz", "Ultra-wide 10-bit (6.80 MHz flat inside 7 MHz IF)"},
	{'0', 10_000_000.0,  8, "8.000 MHz", "Max 8-bit wideband (7.80 MHz flat inside 8 MHz IF)"},
}

// Quick bandwidth preset entry for the per-band centered Custom Filter menu.
Custom_Filter_Preset :: struct {
	key   : u8,
	bw_hz : f64,
	label : string,
}

CUSTOM_FILTER_PRESETS :: [9]Custom_Filter_Preset{
	{'1',    300.0, "300 Hz   (Ultra-narrow CW / QRSS / Weak Carrier)"},
	{'2',    500.0, "500 Hz   (Narrow CW / RTTY / Digital)"},
	{'3',   1800.0, "1.8 kHz  (Tight Contest SSB Voice)"},
	{'4',   2400.0, "2.4 kHz  (Standard SSB Voice)"},
	{'5',   3000.0, "3.0 kHz  (Wide SSB / FT8-WSPR Sub-Band)"},
	{'6',   6000.0, "6.0 kHz  (AM Communications / Portugal CB)"},
	{'7',   9000.0, "9.0 kHz  (Wide Broadcast AM)"},
	{'8',  12500.0, "12.5 kHz (NBFM Channel / 2m / Marine / PMR446)"},
	{'9', 150000.0, "150 kHz  (WBFM Broadcast Station)"},
}

// Selects an appropriate odd Blackman-Harris FIR tap count (129..255) for 24 kS/s brick-wall channel filters.
custom_filter_auto_taps :: proc(bw_hz: f64) -> int {
	if bw_hz <= 2000.0 { return 255 }
	if bw_hz <= 4500.0 { return 191 }
	return 129
}

// Selects an appropriate odd Blackman-Harris FIR tap count (191..255) for ~250 kS/s WBFM RF custom filter.
custom_filter_wbfm_taps :: proc(bw_hz: f64) -> int {
	if bw_hz <= 145_000.0 { return 255 } // +/-3.9 kHz brick-wall skirt for tight adjacent-channel FM separation!
	return 191
}

// Returns the human-readable label ('Port-A', 'Port-B', or 'Port-C') for an Antenna_Port.
antenna_port_name :: proc(p: Antenna_Port) -> string {
	switch p {
	case .Port_A: return "Port-A"
	case .Port_B: return "Port-B"
	case .Port_C: return "Port-C"
	}
	return "Port-A"
}

// Returns a pointer to the active band's independent Custom_Filter_Spec slot.
app_cfg_active_filter :: proc(cfg: ^App_Config) -> ^Custom_Filter_Spec {
	idx := cfg.active_band_idx
	if idx < 0 || idx >= CUSTOM_FILTER_BAND_SLOTS {
		idx = CUSTOM_FILTER_BAND_SLOTS - 1
	}
	return &cfg.band_filters[idx]
}

// Returns the short name of the currently active RF band slot.
app_cfg_active_band_name :: proc(cfg: ^App_Config) -> string {
	presets := BAND_PRESETS
	if cfg.active_band_idx >= 0 && cfg.active_band_idx < len(presets) {
		return presets[cfg.active_band_idx].short_name
	}
	return "custom"
}

// Compute calibrated dBFS -> dBm additive offset from total RF+IF gain reduction:
//   P_dBm = P_dBFS + total_gr_db + DBM_REF_0GR_DBM + user_cal_offset
// Invariant to manual/auto gain changes: raising GR by +10 dB drops ADC dBFS by -10 dB
// while raising total_gr_db by +10 dB, keeping antenna P_dBm constant!
compute_dbfs_to_dbm_offset :: proc(total_gr_db: f64, user_cal_offset: f64) -> f64 {
	return total_gr_db + DBM_REF_0GR_DBM + user_cal_offset
}

CLARIFIER_STEPS_HZ    :: [6]f64{10.0, 25.0, 50.0, 100.0, 250.0, 1000.0}
CLARIFIER_MAX_HZ      :: f64(5000.0) // +/-5.0 kHz continuous fine RIT/Clarifier range
SQUELCH_STEP_DB       :: f64(2.0)    // 2 dB per keypress increment/decrement
SQUELCH_HYST_DB       :: f64(2.0)    // 2 dB open/close hysteresis to prevent chatter
INTEGRATION_STEPS_SEC :: [11]f64{2.0, 5.0, 10.0, 30.0, 60.0, 90.0, 120.0, 150.0, 180.0, 240.0, 300.0}
INTEGRATION_MAX_SEC   :: f64(300.0)  // Maximum radiometric Welch + QRSS integration window (5 minutes!)

// Advances the radiometric integration window forward across 2..300 s (wraps 300 s -> 2 s).
integration_next_step :: proc(cur_sec: f64) -> f64 {
	steps := INTEGRATION_STEPS_SEC
	for s in steps {
		if s > cur_sec + 0.5 {
			return s
		}
	}
	return steps[0]
}

// Steps the radiometric integration window backward across 300..2 s (wraps 2 s -> 300 s).
integration_prev_step :: proc(cur_sec: f64) -> f64 {
	steps := INTEGRATION_STEPS_SEC
	for i := len(steps) - 1; i >= 0; i -= 1 {
		if steps[i] < cur_sec - 0.5 {
			return steps[i]
		}
	}
	return steps[len(steps) - 1]
}

// Advances the Clarifier fine-tuning step cyclically across 10, 25, 50, 100, 250, and 1000 Hz.
clarifier_next_step :: proc(cur_step_hz: f64) -> f64 {
	steps := CLARIFIER_STEPS_HZ
	for s, i in steps {
		if math.abs(s - cur_step_hz) < 1.0 {
			return steps[(i + 1) % len(steps)]
		}
	}
	return 25.0
}

// Returns the short display label for a Noise_Reduction_Level value.
nr_level_name :: proc(nr: Noise_Reduction_Level) -> string {
	switch nr {
	case .Off:    return "OFF"
	case .Light:  return "L1-LIGHT"
	case .Medium: return "L2-MEDIUM"
	case .Heavy:  return "L3-HEAVY"
	}
	return "OFF"
}

// Returns the short display label for a Sort_Mode value.
sort_mode_name :: proc(s: Sort_Mode) -> string {
	switch s {
	case .By_Frequency:  return "FREQ"
	case .By_Power_SNR:  return "POWER/SNR"
	case .By_Modulation: return "MODULATION"
	}
	return "FREQ"
}

SPECTRUM_ZOOM_LEVELS :: [4]f64{1.0, 4.0, 16.0, 64.0}

// Cycles visual spectrum & waterfall zoom factor around tuned frequency: 1x -> 4x -> 16x -> 64x -> 1x.
spectrum_zoom_next :: proc(cur_zoom: f64) -> f64 {
	levels := SPECTRUM_ZOOM_LEVELS
	for z, i in levels {
		if math.abs(cur_zoom - z) < 0.5 {
			return levels[(i + 1) % len(levels)]
		}
	}
	return 1.0
}

// Returns the true active RF passband limits [rf_lo_hz .. rf_hi_hz] relative to the tuned frequency
// for either the active Custom Filter OR the current demodulator's default channel filter.
active_rf_filter_bounds :: proc(flt: ^Custom_Filter_Spec, demod: Demod_Mode) -> (rf_lo_hz: f64, rf_hi_hz: f64, is_custom: bool) {
	if flt != nil && flt.enabled {
		if flt.is_passband {
			is_pos_audio := flt.freq_start_hz >= 0.0 && flt.freq_end_hz <= 11_800.0
			if is_pos_audio {
				switch demod {
				case .USB:
					return flt.freq_start_hz, flt.freq_end_hz, true
				case .LSB:
					return -flt.freq_end_hz, -flt.freq_start_hz, true
				case .WBFM, .WBFM_Stereo:
					// Positive audio passband leaves WBFM RF IF at default +/-85 kHz (audio trimmed via Audio_Final_BPF)
					return -85_000.0, +85_000.0, false
				case .Auto, .AM, .Sync_AM, .FM, .CW, .PM, .FSK, .ASK, .APSK, .BPSK, .GFSK, .OFDM, .DSSS, .FHSS, .QAM:
					return -flt.freq_end_hz, +flt.freq_end_hz, true
				}
			}
			lo := min(flt.freq_start_hz, flt.freq_end_hz)
			hi := max(flt.freq_start_hz, flt.freq_end_hz)
			return lo, hi, true
		}
		bw := math.clamp(flt.bw_hz, 80.0, 240_000.0)
		switch demod {
		case .USB:
			if bw < 500.0 { return 700.0 - 0.5 * bw, 700.0 + 0.5 * bw, true }
			return 300.0, min(11_000.0, 300.0 + bw), true
		case .LSB:
			if bw < 500.0 { return -(700.0 + 0.5 * bw), -(700.0 - 0.5 * bw), true }
			return -min(11_000.0, 300.0 + bw), -300.0, true
		case .Auto, .AM, .Sync_AM, .FM, .WBFM, .WBFM_Stereo, .CW, .PM, .FSK, .ASK, .APSK, .BPSK, .GFSK, .OFDM, .DSSS, .FHSS, .QAM:
			return -0.5 * bw, +0.5 * bw, true
		}
	}

	// Default demodulator RF filter passband limits (when Custom Filter is OFF)
	switch demod {
	case .WBFM, .WBFM_Stereo:
		return -85_000.0, +85_000.0, false
	case .FM:
		return -6_000.0, +6_000.0, false
	case .AM, .Sync_AM, .Auto:
		return -3_000.0, +3_000.0, false
	case .USB:
		return +300.0, +2_700.0, false
	case .LSB:
		return -2_700.0, -300.0, false
	case .CW:
		return -250.0, +250.0, false
	case .PM, .FSK, .ASK, .APSK, .BPSK, .GFSK, .OFDM, .DSSS, .FHSS, .QAM:
		return -5_000.0, +5_000.0, false
	}
	return -3_000.0, +3_000.0, false
}

// Chooses a smooth, visually responsive frequency step (Hz) when nudging RF filter freq_start or freq_end.
rf_filter_edge_step_hz :: proc(demod: Demod_Mode, cur_bw_hz: f64, view_span_hz: f64) -> f64 {
	switch demod {
	case .WBFM, .WBFM_Stereo:
		if view_span_hz > 0.0 && view_span_hz <= 450_000.0 && cur_bw_hz <= 60_000.0 {
			return 2_000.0
		}
		return 5_000.0
	case .USB, .LSB:
		return 100.0 if cur_bw_hz <= 3_500.0 else 250.0
	case .CW:
		return 50.0 if cur_bw_hz <= 1_000.0 else 100.0
	case .AM, .Sync_AM, .Auto, .FM, .PM, .FSK, .ASK, .APSK, .BPSK, .GFSK, .OFDM, .DSSS, .FHSS, .QAM:
		if cur_bw_hz <= 4_000.0 { return 250.0 }
		if cur_bw_hz <= 12_000.0 { return 500.0 }
		return 1_000.0
	}
	return 500.0
}

// Nudges either the left (freq_start, is_end=false) or right (freq_end, is_end=true) edge of the tuned RF
// filter Left (dir=-1) or Right (dir=+1), seamlessly starting from the current active demodulator/custom limits!
rf_filter_nudge_bounds :: proc(
	flt          : ^Custom_Filter_Spec,
	demod        : Demod_Mode,
	view_span_hz : f64,
	is_end       : bool,
	dir          : int,
) -> (f_lo_hz: f64, f_hi_hz: f64, bw_hz: f64, step_hz: f64) {
	lo, hi, _ := active_rf_filter_bounds(flt, demod)
	step := rf_filter_edge_step_hz(demod, hi - lo, view_span_hz)
	delta := step * (1.0 if dir > 0 else -1.0)

	min_lo, max_lo, min_hi, max_hi, min_bw: f64
	switch demod {
	case .WBFM, .WBFM_Stereo:
		min_lo = -120_000.0; max_lo = -1_000.0
		min_hi = +1_000.0;   max_hi = +120_000.0
		min_bw = 2_000.0
	case .USB:
		min_lo = +50.0;      max_lo = +10_850.0
		min_hi = +200.0;     max_hi = +11_000.0
		min_bw = 150.0
	case .LSB:
		min_lo = -11_000.0;  max_lo = -200.0
		min_hi = -10_850.0;  max_hi = -50.0
		min_bw = 150.0
	case .CW:
		min_lo = -6_000.0;   max_lo = -40.0
		min_hi = +40.0;      max_hi = +6_000.0
		min_bw = 80.0
	case .AM, .Sync_AM, .Auto, .FM, .PM, .FSK, .ASK, .APSK, .BPSK, .GFSK, .OFDM, .DSSS, .FHSS, .QAM:
		min_lo = -11_000.0;  max_lo = -100.0
		min_hi = +100.0;     max_hi = +11_000.0
		min_bw = 200.0
	}

	if !is_end {
		lo = math.clamp(lo + delta, min_lo, min(max_lo, hi - min_bw))
	} else {
		hi = math.clamp(hi + delta, max(min_hi, lo + min_bw), max_hi)
	}
	return lo, hi, max(min_bw, hi - lo), step
}
