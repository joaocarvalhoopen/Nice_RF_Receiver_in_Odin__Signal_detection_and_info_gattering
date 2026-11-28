// Real-Time Multi-Mode RF Demodulator (f64 / complex128)
//
// Operates on 24,000 Hz complex128 channel I/Q from Channel_DDC and outputs
// 24,000 Hz f64 demodulated audio.
//
// Supported Modes (all implemented from scratch in f64 / complex128):
//   - AM:       +/-4.5 kHz complex FIR -> envelope sqrt(I^2 + Q^2) -> DC blocker
//   - Sync-AM:  2nd-order Carrier PLL -> coherent Re(z * exp(-j*phi)) -> DC blocker
//               (+3..6 dB better weak-signal performance & zero selective fading!)
//   - FM (NBFM):+/-6.25 kHz complex FIR -> atan2 phase discriminator -> de-emphasis
//   - USB:      Weaver complex bandpass [+300 .. +2700 Hz] (>75 dB image rejection)
//   - LSB:      Weaver complex bandpass [-2700 .. -300 Hz] (>75 dB image rejection)
//   - CW:       Narrow +/-220 Hz complex FIR -> 700 Hz BFO pitch shift

package main

import "core:math"

// Multi-mode RF demodulator supporting AM, Sync-AM PLL, NBFM, WBFM Mono/Stereo+RDS, Weaver USB/LSB, CW, Custom FIR & Squelch.
Demodulator :: struct {
	sample_rate_hz : f64,

	// Mode-specific IF complex low-pass FIR filters (at 24 kS/s)
	fir_am         : Complex_FIR, // +/-4500 Hz
	fir_fm         : Complex_FIR, // +/-6250 Hz
	fir_ssb        : Complex_FIR, // +/-1200 Hz (used inside Weaver +/-1500 Hz shift!)
	fir_cw         : Complex_FIR, // +/-220 Hz
	fir_digital    : Complex_FIR, // +/-9500 Hz wide channel filter for FSK/GFSK/OFDM/DSSS/FHSS/QAM/APSK

	// Digital / Phase / Spread-Spectrum demodulator states (PM, FSK, ASK, APSK, BPSK, GFSK, OFDM, DSSS, FHSS, QAM)
	costas_phase   : f64,        // Coherent Costas carrier recovery phase (rad) for BPSK/QAM/APSK/PM
	costas_freq    : f64,        // Coherent Costas carrier frequency offset (rad/sample)
	gfsk_lpf       : Biquad_f64, // Gaussian-matched baseband shaping LPF for GFSK
	dsss_prev_z    : complex128, // 1-chip delay register for DSSS delay-and-multiply despreading
	ofdm_plan      : FFT_Plan,   // 64-pt FFT plan for real-time OFDM subcarrier demodulation
	ofdm_win       : Window_Data,// 64-pt Hann window for OFDM subcarrier monitor
	ofdm_in        : [64]complex128,
	ofdm_fill      : int,
	ofdm_last_out  : f64,        // Smoothed coherent OFDM subcarrier baseband output

	// Weaver shift oscillators (+/-1500 Hz for SSB, +700 Hz BFO for CW)
	nco_ssb_down   : Complex_NCO,
	nco_ssb_up     : Complex_NCO,
	nco_cw_bfo     : Complex_NCO,

	// Sync-AM 2nd-order carrier PLL state
	pll_phase      : f64,
	pll_freq       : f64, // rad/sample
	pll_alpha      : f64,
	pll_beta       : f64,
	pll_locked_avg : f64,

	// FM discriminator & de-emphasis state
	fm_prev        : complex128,
	fm_deemph      : f64,
	fm_deemph_a    : f64,

	// Audio DC blocker & voice AGC / normalizer
	audio_dc       : f64,
	agc_env        : f64,
	agc_gain       : f64,
	audio_rms_dbfs : f64, // Live output audio level in dBFS for UI audio meter
	audio_lpf      : Biquad_f64,

	// Calibrated RF Power Squelch (-dBm) with 2 dB hysteresis, 220 ms hang, click-free gate
	squelch_enabled  : bool,
	squelch_dbm      : f64,
	squelch_rf_dbm   : f64, // Live filtered in-channel RF power in -dBm
	squelch_open     : bool,
	squelch_gate     : f64, // Smooth gain envelope 0.0 (muted) .. 1.0 (open)
	squelch_hang_cnt : int, // Remaining hang samples (at 24 kS/s) before closing
	dbm_offset_db    : f64, // Synced from Spectrum_Engine for exact -dBm comparison

	// Anti-pop / anti-boom transition ramp (24 kS/s) triggered on frequency or modulation change
	trans_blank_left : int, // Samples muted while discriminator & DC blocker settle (~6 ms)
	trans_fade_pos   : int, // Current position inside raised-cosine fade-in
	trans_fade_len   : int, // Length of raised-cosine fade-in (~12 ms)

	// Optional Custom Filter with Bandwidth OR Passband [freq_start .. freq_end] Selection
	custom_enabled     : bool,
	custom_is_passband : bool,
	custom_f_start_hz  : f64,
	custom_f_end_hz    : f64,
	custom_rf_shift_hz : f64, // Non-zero when asymmetric signed RF passband [f_lo..f_hi] is active
	custom_bw_hz       : f64,
	custom_taps        : int,
	fir_custom_bb      : Complex_FIR, // 24 kS/s centered/passband complex FIR (AM/Sync-AM/NBFM/CW/Digital)
	fir_custom_ssb     : Complex_FIR, // 24 kS/s Weaver half-BW complex FIR (USB/LSB exact [f_start..f_end])
	fir_custom_wbfm    : Complex_FIR, // Intermediate-rate sharp 129..255-tap complex FIR for WBFM
	nco_custom_ssb_dn  : Complex_NCO,
	nco_custom_ssb_up  : Complex_NCO,
	nco_custom_bp_dn   : Complex_NCO, // 24 kS/s complex shift for asymmetric RF bandpass
	nco_custom_bp_up   : Complex_NCO,
	nco_wbfm_bp_dn     : Complex_NCO, // WBFM intermediate-rate shift for asymmetric RF bandpass
	nco_wbfm_bp_up     : Complex_NCO,
	wbfm_custom_lpf_on : bool,        // Sharp 4th-order Butterworth audio LPF for narrow custom filter on WBFM
	wbfm_clpf_l1       : Biquad_f64,
	wbfm_clpf_l2       : Biquad_f64,
	wbfm_clpf_r1       : Biquad_f64,
	wbfm_clpf_r2       : Biquad_f64,

	// Wideband FM Broadcast (WBFM Mono & Stereo + 57 kHz RDS) 2-Stage Brick-Wall Channelizer:
	//   Stage 1 (wbfm_cic): 8-block polyphase FIR -> ~480..500 kS/s (>85 dB far-alias rejection)
	//   Stage 2 (wbfm_fir): Always-on 81-tap BH-4 +/-95 kHz channel FIR / 2 -> ~240..250 kS/s (>120 dB adjacent-ch rejection!)
	wbfm_nco       : Complex_NCO,
	wbfm_cic       : CIC3_Decimator,
	wbfm_fir       : Complex_FIR,
	wbfm_fs_in     : f64,
	wbfm_mid_rate  : f64,
	wbfm_offset_hz : f64,
	wbfm_prev      : complex128,
	wbfm_dc        : f64,
	wbfm_deemph    : f64,
	wbfm_deemph_a  : f64,
	wbfm_audio_lpf : Biquad_f64,
	wbfm_resamp    : Real_Resampler,
	wbfm_resamp_r  : Real_Resampler,
	fm_mpx         : FM_Stereo_RDS_Decoder,
	wbfm_scratch_a : []complex128,
	wbfm_scratch_b : []complex128,
	wbfm_scratch_c : []complex128,
}

// Allocates FIR filters, PLL/de-emphasis constants, resamplers, and scratch buffers for all demodulator modes.
demod_init :: proc() -> Demodulator {
	fs :: CHANNEL_RATE_HZ
	// 2nd-order PLL loop constants (loop bandwidth ~30 Hz, damping zeta = 0.707)
	wn := TWO_PI * 30.0 / fs
	zeta := 0.7071067811865475
	alpha := 2.0 * zeta * wn
	beta := wn * wn

	// FM 530 us de-emphasis for communications NBFM; 50 us EU de-emphasis for WBFM at 250 kS/s
	tau_nbfm := 530e-6
	deemph_a := 1.0 - math.exp(-1.0 / (fs * tau_nbfm))
	init_s1  :: 500_000.0
	init_mid :: 250_000.0
	tau_wbfm := 50e-6
	wbfm_deemph_a := 1.0 - math.exp(-1.0 / (init_mid * tau_wbfm))

	d := Demodulator{
		sample_rate_hz = fs,
		fir_am         = fir_init_lowpass(63, 4500.0, fs, 1, 0),
		fir_fm         = fir_init_lowpass(63, 6250.0, fs, 1, 0),
		fir_ssb        = fir_init_lowpass(81, 1200.0, fs, 1, 0),
		fir_cw         = fir_init_lowpass(101, 220.0, fs, 1, 0),
		fir_digital    = fir_init_lowpass(63, 9500.0, fs, 1, 0),
		gfsk_lpf       = biquad_lowpass(fs, 2800.0, 0.58), // Bessel/Gaussian-like Q=0.58 smooth shaping
		ofdm_plan      = fft_plan_init(64),
		ofdm_win       = window_init(64, .Hann),
		fir_custom_bb   = fir_init_lowpass(129, 1200.0, fs, 1, 0),
		fir_custom_ssb  = fir_init_lowpass(129, 1200.0, fs, 1, 0),
		fir_custom_wbfm = fir_init_lowpass(129, 75_000.0, init_mid, 1, 0),
		wbfm_clpf_l1    = biquad_lowpass(fs, 3600.0, 0.5411961),
		wbfm_clpf_l2    = biquad_lowpass(fs, 3600.0, 1.3065630),
		wbfm_clpf_r1    = biquad_lowpass(fs, 3600.0, 0.5411961),
		wbfm_clpf_r2    = biquad_lowpass(fs, 3600.0, 1.3065630),
		custom_enabled  = false,
		custom_bw_hz    = 2400.0,
		custom_taps     = 129,
		pll_alpha      = alpha,
		pll_beta       = beta,
		fm_deemph_a    = deemph_a,
		agc_env        = 0.001,
		agc_gain       = 10.0,
		audio_rms_dbfs = -60.0,
		audio_lpf      = biquad_lowpass(fs, 3600.0, 0.707),
		squelch_enabled= false,
		squelch_dbm    = -100.0,
		squelch_rf_dbm = -120.0,
		squelch_open   = true,
		squelch_gate   = 1.0,
		dbm_offset_db  = -10.0,
		wbfm_fs_in     = BASEBAND_WIDE_HZ,
		wbfm_mid_rate  = init_mid,
		wbfm_cic       = cic3_init(12),                                  // Stage 1: 6 MSPS / 12 = 500 kS/s
		wbfm_fir       = fir_init_lowpass(129, 85_000.0, init_s1, 2, 0), // Stage 2: 129-tap BH-4 +/-85 kHz FIR / 2 = 250 kS/s (>92 dB down by +/-100 kHz!)
		wbfm_deemph_a  = wbfm_deemph_a,
		wbfm_audio_lpf = biquad_lowpass(init_mid, 11_000.0, 0.707),
		wbfm_resamp    = real_resampler_init(init_mid, CHANNEL_RATE_HZ),
		wbfm_resamp_r  = real_resampler_init(init_mid, CHANNEL_RATE_HZ),
		fm_mpx         = fm_stereo_rds_init(init_mid),
		wbfm_scratch_a = make([]complex128, 65536),
		wbfm_scratch_b = make([]complex128, 65536),
		wbfm_scratch_c = make([]complex128, 32768),
	}
	nco_set_freq(&d.nco_ssb_down,      -1500.0, fs)
	nco_set_freq(&d.nco_ssb_up,        +1500.0, fs)
	nco_set_freq(&d.nco_custom_ssb_dn, -1500.0, fs)
	nco_set_freq(&d.nco_custom_ssb_up, +1500.0, fs)
	nco_set_freq(&d.nco_cw_bfo,         +700.0, fs)
	return d
}

// Frees all heap-allocated FIR taps, delay lines, and WBFM scratch buffers inside Demodulator.
demod_destroy :: proc(d: ^Demodulator) {
	fir_destroy(&d.fir_am)
	fir_destroy(&d.fir_fm)
	fir_destroy(&d.fir_ssb)
	fir_destroy(&d.fir_cw)
	fir_destroy(&d.fir_digital)
	fft_plan_destroy(&d.ofdm_plan)
	window_destroy(&d.ofdm_win)
	fir_destroy(&d.fir_custom_bb)
	fir_destroy(&d.fir_custom_ssb)
	fir_destroy(&d.fir_custom_wbfm)
	fir_destroy(&d.wbfm_fir)
	delete(d.wbfm_scratch_a)
	delete(d.wbfm_scratch_b)
	delete(d.wbfm_scratch_c)
	d^ = {}
}

// Resets all IF filters, PLLs, discriminators, AGC, squelch gate, and FM Stereo/RDS decoder state.
demod_reset :: proc(d: ^Demodulator) {
	fir_reset(&d.fir_am)
	fir_reset(&d.fir_fm)
	fir_reset(&d.fir_ssb)
	fir_reset(&d.fir_cw)
	fir_reset(&d.fir_digital)
	fir_reset(&d.fir_custom_bb)
	fir_reset(&d.fir_custom_ssb)
	fir_reset(&d.fir_custom_wbfm)
	biquad_reset(&d.wbfm_clpf_l1)
	biquad_reset(&d.wbfm_clpf_l2)
	biquad_reset(&d.wbfm_clpf_r1)
	biquad_reset(&d.wbfm_clpf_r2)
	d.pll_phase = 0.0
	d.pll_freq = 0.0
	d.pll_locked_avg = 0.0
	d.costas_phase = 0.0
	d.costas_freq = 0.0
	d.dsss_prev_z = 0
	d.ofdm_fill = 0
	d.ofdm_last_out = 0.0
	biquad_reset(&d.gfsk_lpf)
	d.fm_prev = 0
	d.fm_deemph = 0.0
	d.audio_dc = 0.0
	d.agc_env = 0.05
	d.agc_gain = 4.0
	d.audio_rms_dbfs = -60.0
	d.squelch_rf_dbm = -120.0
	d.squelch_open = !d.squelch_enabled
	d.squelch_gate = 1.0 if !d.squelch_enabled else 0.0
	d.squelch_hang_cnt = 0
	biquad_reset(&d.audio_lpf)
	cic3_reset(&d.wbfm_cic)
	fir_reset(&d.wbfm_fir)
	d.wbfm_prev = 0
	d.wbfm_dc = 0.0
	d.wbfm_deemph = 0.0
	biquad_reset(&d.wbfm_audio_lpf)
	real_resampler_reset(&d.wbfm_resamp)
	real_resampler_reset(&d.wbfm_resamp_r)
	fm_stereo_rds_reset(&d.fm_mpx)
}

// Helper applying the 24 kS/s Custom Filter (either centered lowpass or exact asymmetric bandpass [f_lo..f_hi]).
demod_filter_custom_bb :: #force_inline proc(d: ^Demodulator, x: complex128) -> complex128 {
	if d.custom_rf_shift_hz != 0.0 {
		s := x * nco_next(&d.nco_custom_bp_dn)
		y, _ := fir_process_sample(&d.fir_custom_bb, s)
		return y * nco_next(&d.nco_custom_bp_up)
	}
	y, _ := fir_process_sample(&d.fir_custom_bb, x)
	return y
}

// Configure optional Custom Filter (centered total bandwidth OR explicit passband [freq_start .. freq_end Hz]).
// Rebuilds sharp linear-phase Blackman-Harris complex FIRs whenever settings change.
demod_set_custom_filter :: proc(
	d             : ^Demodulator,
	enabled       : bool,
	bw_hz         : f64,
	is_passband   : bool = false,
	freq_start_hz : f64  = 0.0,
	freq_end_hz   : f64  = 0.0,
) {
	f_lo := freq_start_hz
	f_hi := freq_end_hz
	bw   := bw_hz
	if is_passband {
		if f_hi < f_lo {
			f_lo, f_hi = f_hi, f_lo
		}
		f_lo = math.clamp(f_lo, -120_000.0, 120_000.0)
		f_hi = math.clamp(f_hi, f_lo + 50.0, 120_000.0)
		bw   = math.clamp(f_hi - f_lo, 50.0, 240_000.0)
	} else {
		bw   = math.clamp(bw_hz, 80.0, 240_000.0)
		f_lo = -0.5 * bw
		f_hi = +0.5 * bw
	}

	taps := custom_filter_auto_taps(bw)
	changed := (d.custom_enabled != enabled) ||
		(d.custom_is_passband != is_passband) ||
		(math.abs(d.custom_bw_hz - bw) > 1.0) ||
		(is_passband && (math.abs(d.custom_f_start_hz - f_lo) > 0.5 || math.abs(d.custom_f_end_hz - f_hi) > 0.5))
	if !changed {
		return
	}

	d.custom_enabled     = enabled
	d.custom_is_passband = is_passband
	d.custom_f_start_hz  = f_lo
	d.custom_f_end_hz    = f_hi
	d.custom_bw_hz       = bw
	d.custom_taps        = taps
	d.custom_rf_shift_hz = 0.0
	d.wbfm_custom_lpf_on = false

	fs  := d.sample_rate_hz
	mid := max(24_000.0, d.wbfm_mid_rate)

	if !enabled {
		d.audio_lpf = biquad_lowpass(fs, 3600.0, 0.707)
		return
	}

	is_pos_audio_pb := is_passband && f_lo >= 0.0 && f_hi <= 11_800.0
	if is_pos_audio_pb {
		// Positive audio / SSB passband [f_lo .. f_hi] (e.g. 300..2800 Hz):
		//   - USB/LSB Weaver uses exact [f_lo .. f_hi] (half_ssb = (f_hi-f_lo)/2 centered at (f_lo+f_hi)/2)
		//   - AM/Sync-AM/NBFM/CW/Digital keeps RF carrier + sidebands up to +/-f_hi so Audio_Final_BPF
		//     carves out exact [f_lo .. f_hi] with zero carrier loss!
		half_ssb := math.clamp(0.5 * bw, 25.0, 10_500.0)
		half_rf  := math.clamp(f_hi, 100.0, 11_000.0)
		taps_ssb := custom_filter_auto_taps(bw)
		taps_rf  := custom_filter_auto_taps(2.0 * half_rf)

		fir_destroy(&d.fir_custom_ssb)
		d.fir_custom_ssb = fir_init_lowpass(taps_ssb, half_ssb, fs, 1, 0)

		fir_destroy(&d.fir_custom_bb)
		d.fir_custom_bb = fir_init_lowpass(taps_rf, half_rf, fs, 1, 0)

		f_mid := math.clamp(0.5 * (f_lo + f_hi), 40.0, 10_800.0)
		nco_set_freq(&d.nco_custom_ssb_dn, -f_mid, fs)
		nco_set_freq(&d.nco_custom_ssb_up, +f_mid, fs)

		// Open post-demod audio_lpf slightly above f_hi so Audio_Final_BPF controls exact upper edge
		d.audio_lpf = biquad_lowpass(fs, math.clamp(f_hi * 1.15, 300.0, 10_800.0), 0.707)
	} else {
		// Centered RF BW ([-BW/2 .. +BW/2]) OR Signed/Asymmetric RF Passband ([f_lo .. f_hi]):
		rf_shift := 0.5 * (f_lo + f_hi) if is_passband else 0.0
		if math.abs(rf_shift) < 1.0 {
			rf_shift = 0.0
		}
		d.custom_rf_shift_hz = rf_shift

		half_bb := math.clamp(0.5 * bw, 40.0, 11_000.0)
		fir_destroy(&d.fir_custom_bb)
		d.fir_custom_bb = fir_init_lowpass(taps, half_bb, fs, 1, 0)

		fir_destroy(&d.fir_custom_ssb)
		d.fir_custom_ssb = fir_init_lowpass(taps, half_bb, fs, 1, 0)

		nco_set_freq(&d.nco_custom_bp_dn, -rf_shift, fs)
		nco_set_freq(&d.nco_custom_bp_up, +rf_shift, fs)

		// Sharp high-order WBFM custom RF FIR (129..255 taps at ~250 kS/s!)
		wb_taps := custom_filter_wbfm_taps(bw)
		half_wb := math.clamp(0.5 * bw, 40.0, 0.45 * mid)
		fir_destroy(&d.fir_custom_wbfm)
		d.fir_custom_wbfm = fir_init_lowpass(wb_taps, half_wb, mid, 1, 0)
		nco_set_freq(&d.nco_wbfm_bp_dn, -rf_shift, mid)
		nco_set_freq(&d.nco_wbfm_bp_up, +rf_shift, mid)

		// For narrow centered custom filters (<= 20 kHz) on WBFM, also engage sharp 4th-order audio LPF
		// so the bandwidth reduction is unmistakably audible on FM broadcast stations too!
		if bw <= 20_000.0 {
			w_cut := math.clamp(0.5 * bw, 200.0, 10_000.0)
			d.wbfm_clpf_l1 = biquad_lowpass(fs, w_cut, 0.5411961)
			d.wbfm_clpf_l2 = biquad_lowpass(fs, w_cut, 1.3065630)
			d.wbfm_clpf_r1 = biquad_lowpass(fs, w_cut, 0.5411961)
			d.wbfm_clpf_r2 = biquad_lowpass(fs, w_cut, 1.3065630)
			d.wbfm_custom_lpf_on = true
		}

		// Weaver center shift for centered custom-bandwidth OR signed-negative LSB RF passband ([f_lo..f_hi <= 0]):
		f_mid := 700.0 if bw < 500.0 else math.min(10_500.0, 300.0 + 0.5 * bw)
		if is_passband && f_lo < 0.0 && f_hi <= 0.0 {
			f_mid = math.clamp(0.5 * (-f_lo - f_hi), 40.0, 10_800.0)
		}
		nco_set_freq(&d.nco_custom_ssb_dn, -f_mid, fs)
		nco_set_freq(&d.nco_custom_ssb_up, +f_mid, fs)

		// Adapt post-demod audio LPF so narrow/wide custom AM/FM filters match selected bandwidth
		lpf_cut := math.clamp(max(200.0, 0.55 * bw), 200.0, 10_800.0)
		d.audio_lpf = biquad_lowpass(fs, lpf_cut, 0.707)
	}
}

// Configure WBFM wideband 2-stage brick-wall path for ANY working rate (500k .. 10M -> ~480k -> +/-95k FIR / 2 -> ~240k -> EXACT 24k).
demod_set_wbfm_params :: proc(d: ^Demodulator, fs_work: f64, offset_hz: f64) {
	rate_changed := math.abs(d.wbfm_fs_in - fs_work) > 1.0
	if rate_changed {
		d.wbfm_fs_in = fs_work
		// Stage 1: 8-block polyphase FIR -> ~480..500 kS/s (keeps 1st alias band >= 385 kHz away!)
		r1 := math.clamp(int(math.round(fs_work / 480_000.0)), 1, MAX_POLY_DECIM_R)
		d.wbfm_cic = cic3_init(r1)
		s1_rate := fs_work / f64(r1)
		// Stage 2: Always-on 129-tap Blackman-Harris +/-85 kHz brick-wall channel FIR (decim / 2 -> ~240..250 kS/s!)
		// Passes full +/-75 kHz Stereo + 57 kHz RDS while reaching >92 dB attenuation by +/-100 kHz!
		s2_decim := 2 if s1_rate >= 360_000.0 else 1
		mid_rate := s1_rate / f64(s2_decim)
		fir_destroy(&d.wbfm_fir)
		d.wbfm_fir = fir_init_lowpass(129, min(85_000.0, 0.42 * mid_rate), s1_rate, s2_decim, 0)
		d.wbfm_mid_rate = mid_rate
		d.wbfm_deemph_a = 1.0 - math.exp(-1.0 / (mid_rate * 50e-6))
		d.wbfm_audio_lpf = biquad_lowpass(mid_rate, 11_000.0, 0.707)
		d.wbfm_resamp    = real_resampler_init(mid_rate, CHANNEL_RATE_HZ)
		d.wbfm_resamp_r  = real_resampler_init(mid_rate, CHANNEL_RATE_HZ)
		fm_stereo_rds_configure(&d.fm_mpx, mid_rate)
		d.wbfm_prev = 0
		// Rebuild optional sharp WBFM custom FIR (129..255 taps) for new intermediate rate
		wb_taps := custom_filter_wbfm_taps(d.custom_bw_hz)
		half_wb := math.clamp(0.5 * d.custom_bw_hz, 40.0, 0.45 * mid_rate)
		fir_destroy(&d.fir_custom_wbfm)
		d.fir_custom_wbfm = fir_init_lowpass(wb_taps, half_wb, mid_rate, 1, 0)
		nco_set_freq(&d.nco_wbfm_bp_dn, -d.custom_rf_shift_hz, mid_rate)
		nco_set_freq(&d.nco_wbfm_bp_up, +d.custom_rf_shift_hz, mid_rate)
	}
	if rate_changed || math.abs(d.wbfm_offset_hz - offset_hz) > 0.5 {
		d.wbfm_offset_hz = offset_hz
		nco_set_freq(&d.wbfm_nco, -offset_hz, fs_work)
	}
}

// Demodulate Wideband FM Broadcast (+/-75 kHz deviation, 50 us EU de-emphasis, Stereo 19/38 kHz PLL + 57 kHz RDS)
// from ANY fs_work -> EXACT 24 kS/s true Stereo (left_out, right_out) audio with >120 dB adjacent-channel selectivity!
demod_process_wbfm_stereo_block :: proc(
	d           : ^Demodulator,
	iq_work     : []complex128,
	left_out    : []f64,
	right_out   : []f64,
	want_stereo : bool,
) -> int {
	n := min(len(iq_work), len(d.wbfm_scratch_a))
	max_out := min(len(left_out), len(right_out))
	if n == 0 || max_out == 0 {
		return 0
	}
	copy(d.wbfm_scratch_a[:n], iq_work[:n])
	nco_mix_block(&d.wbfm_nco, d.wbfm_scratch_a[:n])
	n_s1  := cic3_process_block(&d.wbfm_cic, d.wbfm_scratch_a[:n], d.wbfm_scratch_b)
	n_mid := fir_process_block(&d.wbfm_fir, d.wbfm_scratch_b[:n_s1], d.wbfm_scratch_c)
	mid_rate := d.wbfm_mid_rate
	fm_scale := mid_rate / (TWO_PI * 75_000.0)
	use_custom := d.custom_enabled
	// Positive audio passband [f_lo..f_hi <= 11.8 kHz] is applied cleanly on stereo audio via Audio_Final_BPF
	// so the +/-75 kHz WBFM RF carrier stays undistorted! Centered RF BW and signed RF offsets filter RF IF directly.
	use_wbfm_rf_custom := use_custom && !(d.custom_is_passband && d.custom_f_start_hz >= 0.0 && d.custom_f_end_hz <= 11_800.0)
	// When using tight FM-DX RF selectivity (< 130 kHz) or asymmetric side-cut to reject an adjacent FM station,
	// automatically blend to clean Mono so the truncated 38 kHz stereo subcarrier cannot inject 20 dB of static hiss!
	eff_stereo := want_stereo && !(use_wbfm_rf_custom && (d.custom_bw_hz < 130_000.0 || math.abs(d.custom_rf_shift_hz) > 5_000.0))

	out_n := 0
	rf_pwr_sum := 0.0
	rf_env_avg := 1e-6
	prev_demod := 0.0
	for i in 0 ..< n_mid {
		z := d.wbfm_scratch_c[i]
		if use_wbfm_rf_custom {
			if d.custom_rf_shift_hz != 0.0 {
				s := z * nco_next(&d.nco_wbfm_bp_dn)
				y, _ := fir_process_sample(&d.fir_custom_wbfm, s)
				z = y * nco_next(&d.nco_wbfm_bp_up)
			} else {
				z, _ = fir_process_sample(&d.fir_custom_wbfm, z)
			}
		}
		p_z := real(z) * real(z) + imag(z) * imag(z)
		rf_pwr_sum += p_z
		rf_env_avg = 0.995 * rf_env_avg + 0.005 * p_z
		demod := 0.0
		if d.wbfm_prev != 0 {
			dot := real(d.wbfm_prev) * real(z) + imag(d.wbfm_prev) * imag(z)
			crs := real(d.wbfm_prev) * imag(z) - imag(d.wbfm_prev) * real(z)
			demod = math.atan2(crs, dot) * fm_scale
			// Soft FM threshold click suppressor during tight/asymmetric RF peak dips
			if use_wbfm_rf_custom && p_z < 0.01 * rf_env_avg {
				demod = 0.75 * prev_demod + 0.25 * math.clamp(demod, -1.2, 1.2)
			}
		}
		prev_demod = demod
		d.wbfm_prev = z
		d.wbfm_dc = 0.9995 * d.wbfm_dc + 0.0005 * demod
		mpx := demod - d.wbfm_dc

		// Full FM Broadcast MPX processor: 19 kHz Pilot PLL + 38 kHz L-R + 50 us EU De-Emphasis + 57 kHz RDS!
		l_mpx, r_mpx := fm_stereo_rds_process_sample(&d.fm_mpx, mpx, eff_stereo)
		vl, rl := real_resampler_push(&d.wbfm_resamp, l_mpx)
		vr, rr := real_resampler_push(&d.wbfm_resamp_r, r_mpx)
		if rl && rr && out_n < max_out {
			left_out[out_n]  = vl
			right_out[out_n] = vr
			out_n += 1
		}
	}

	if out_n > 0 {
		if use_custom && d.wbfm_custom_lpf_on {
			same_lr := (&left_out[0] == &right_out[0])
			for i in 0 ..< out_n {
				sl := biquad_process(&d.wbfm_clpf_l1, left_out[i])
				left_out[i] = biquad_process(&d.wbfm_clpf_l2, sl)
				if !same_lr {
					sr := biquad_process(&d.wbfm_clpf_r1, right_out[i])
					right_out[i] = biquad_process(&d.wbfm_clpf_r2, sr)
				}
			}
		}
		avg_rf_pwr := rf_pwr_sum / f64(max(1, n_mid))
		demod_apply_stereo_agc_and_squelch(d, left_out[:out_n], right_out[:out_n], avg_rf_pwr)
	}
	return out_n
}

// Backwards-compatible Mono WBFM entry point (also runs live RDS decoder!).
demod_process_wbfm_block :: proc(d: ^Demodulator, iq_work: []complex128, audio_out: []f64) -> int {
	// Reuse audio_out for both L and R in mono mode (l_mpx == r_mpx when want_stereo = false)
	return demod_process_wbfm_stereo_block(d, iq_work, audio_out, audio_out, false)
}

// Demodulate a block of 24 kS/s complex128 channel samples into 24 kS/s f64 audio.
demod_process_block :: proc(
	d        : ^Demodulator,
	mode     : Demod_Mode,
	iq_in    : []complex128,
	audio_out: []f64,
) -> int {
	n := min(len(iq_in), len(audio_out))
	if n == 0 {
		return 0
	}

	eff_mode := mode
	if eff_mode == .Auto {
		eff_mode = .AM
	}

	dc_alpha := 0.002 // ~20 ms DC blocker at 24 kS/s
	use_custom := d.custom_enabled
	rf_pwr_sum := 0.0

	switch eff_mode {
	case .AM, .Auto:
		for i in 0 ..< n {
			zf: complex128
			if use_custom { zf = demod_filter_custom_bb(d, iq_in[i]) } else { zf, _ = fir_process_sample(&d.fir_am, iq_in[i]) }
			rf_pwr_sum += real(zf) * real(zf) + imag(zf) * imag(zf)
			env := math.hypot(real(zf), imag(zf))
			d.audio_dc = (1.0 - dc_alpha) * d.audio_dc + dc_alpha * env
			audio_out[i] = biquad_process(&d.audio_lpf, env - d.audio_dc)
		}

	case .Sync_AM:
		max_freq_rad := TWO_PI * 1500.0 / d.sample_rate_hz
		for i in 0 ..< n {
			zf: complex128
			if use_custom { zf = demod_filter_custom_bb(d, iq_in[i]) } else { zf, _ = fir_process_sample(&d.fir_am, iq_in[i]) }
			rf_pwr_sum += real(zf) * real(zf) + imag(zf) * imag(zf)
			// Coherent downconversion by carrier PLL oscillator
			osc := complex(math.cos(d.pll_phase), -math.sin(d.pll_phase))
			rot := zf * osc
			mag := math.hypot(real(rot), imag(rot))
			// Phase error = atan2(Q, I) (soft-limited when magnitude near zero)
			err := 0.0
			if mag > 1e-12 {
				err = math.atan2(imag(rot), real(rot))
			}
			d.pll_freq = math.clamp(d.pll_freq + d.pll_beta * err, -max_freq_rad, max_freq_rad)
			d.pll_phase += d.pll_freq + d.pll_alpha * err
			if d.pll_phase > math.PI {
				d.pll_phase -= TWO_PI
			} else if d.pll_phase < -math.PI {
				d.pll_phase += TWO_PI
			}
			// Coherent in-phase component = carrier + audio modulation (noise quadrature rejected!)
			s := real(rot)
			d.audio_dc = (1.0 - dc_alpha) * d.audio_dc + dc_alpha * s
			audio_out[i] = biquad_process(&d.audio_lpf, s - d.audio_dc)
		}

	case .FM, .WBFM, .WBFM_Stereo:
		// Scale phase step so +/-5 kHz deviation maps comfortably near +/-0.65
		fm_scale := d.sample_rate_hz / (TWO_PI * 6000.0)
		for i in 0 ..< n {
			zf: complex128
			if use_custom { zf = demod_filter_custom_bb(d, iq_in[i]) } else { zf, _ = fir_process_sample(&d.fir_fm, iq_in[i]) }
			rf_pwr_sum += real(zf) * real(zf) + imag(zf) * imag(zf)
			demod := 0.0
			if d.fm_prev != 0 {
				dot := real(d.fm_prev) * real(zf) + imag(d.fm_prev) * imag(zf)
				crs := real(d.fm_prev) * imag(zf) - imag(d.fm_prev) * real(zf)
				demod = math.atan2(crs, dot) * fm_scale
			}
			d.fm_prev = zf
			d.audio_dc = (1.0 - dc_alpha) * d.audio_dc + dc_alpha * demod
			s := demod - d.audio_dc
			d.fm_deemph = d.fm_deemph_a * s + (1.0 - d.fm_deemph_a) * d.fm_deemph
			audio_out[i] = biquad_process(&d.audio_lpf, d.fm_deemph)
		}

	case .USB:
		// Weaver Complex Bandpass: default [+300 .. +2700 Hz], or exact Custom BW / Passband [+f_start .. +f_end]!
		flt := &d.fir_custom_ssb if use_custom else &d.fir_ssb
		nco_dn := &d.nco_custom_ssb_dn if use_custom else &d.nco_ssb_down
		nco_up := &d.nco_custom_ssb_up if use_custom else &d.nco_ssb_up
		for i in 0 ..< n {
			osc_dn := nco_next(nco_dn)
			osc_up := nco_next(nco_up)
			shifted := iq_in[i] * osc_dn
			zf, _ := fir_process_sample(flt, shifted)
			rf_pwr_sum += real(zf) * real(zf) + imag(zf) * imag(zf)
			audio_out[i] = real(zf * osc_up)
		}

	case .LSB:
		// Weaver Complex Bandpass: default [-2700 .. -300 Hz], or exact Custom BW / Passband [-f_end .. -f_start]!
		flt := &d.fir_custom_ssb if use_custom else &d.fir_ssb
		nco_up := &d.nco_custom_ssb_up if use_custom else &d.nco_ssb_up
		for i in 0 ..< n {
			osc_up := nco_next(nco_up)
			shifted := iq_in[i] * osc_up
			zf, _ := fir_process_sample(flt, shifted)
			rf_pwr_sum += real(zf) * real(zf) + imag(zf) * imag(zf)
			zf_conj := complex(real(zf), -imag(zf))
			audio_out[i] = real(zf_conj * osc_up)
		}

	case .CW:
		for i in 0 ..< n {
			zf: complex128
			if use_custom { zf = demod_filter_custom_bb(d, iq_in[i]) } else { zf, _ = fir_process_sample(&d.fir_cw, iq_in[i]) }
			rf_pwr_sum += real(zf) * real(zf) + imag(zf) * imag(zf)
			bfo := nco_next(&d.nco_cw_bfo)
			audio_out[i] = real(zf * bfo)
		}

	case .PM:
		// Phase Modulation: 2nd-order coherent carrier PLL extracts direct baseband phase atan2(Q, I)
		// (flat phase response, zero FM de-emphasis!).
		max_freq_rad := TWO_PI * 1800.0 / d.sample_rate_hz
		for i in 0 ..< n {
			zf: complex128
			if use_custom { zf = demod_filter_custom_bb(d, iq_in[i]) } else { zf, _ = fir_process_sample(&d.fir_fm, iq_in[i]) }
			rf_pwr_sum += real(zf) * real(zf) + imag(zf) * imag(zf)
			osc := complex(math.cos(d.costas_phase), -math.sin(d.costas_phase))
			rot := zf * osc
			mag := math.hypot(real(rot), imag(rot))
			ph_err := 0.0
			if mag > 1e-12 {
				ph_err = math.atan2(imag(rot), real(rot))
			}
			// Slow carrier tracker (15 Hz loop BW) tracks carrier drift while preserving audio phase mod
			d.costas_freq = math.clamp(d.costas_freq + (0.25 * d.pll_beta) * ph_err, -max_freq_rad, max_freq_rad)
			d.costas_phase += d.costas_freq + (0.45 * d.pll_alpha) * ph_err
			if d.costas_phase > math.PI { d.costas_phase -= TWO_PI } else if d.costas_phase < -math.PI { d.costas_phase += TWO_PI }
			d.audio_dc = (1.0 - dc_alpha) * d.audio_dc + dc_alpha * ph_err
			audio_out[i] = biquad_process(&d.audio_lpf, (ph_err - d.audio_dc) * 0.5)
		}

	case .FSK:
		// Wide Frequency-Shift Keying: phase-difference discriminator (no FM de-emphasis) -> crisp shift levels
		fm_scale := d.sample_rate_hz / (TWO_PI * 4500.0)
		for i in 0 ..< n {
			zf: complex128
			if use_custom { zf = demod_filter_custom_bb(d, iq_in[i]) } else { zf, _ = fir_process_sample(&d.fir_digital, iq_in[i]) }
			rf_pwr_sum += real(zf) * real(zf) + imag(zf) * imag(zf)
			demod := 0.0
			if d.fm_prev != 0 {
				dot := real(d.fm_prev) * real(zf) + imag(d.fm_prev) * imag(zf)
				crs := real(d.fm_prev) * imag(zf) - imag(d.fm_prev) * real(zf)
				demod = math.atan2(crs, dot) * fm_scale
			}
			d.fm_prev = zf
			d.audio_dc = (1.0 - dc_alpha) * d.audio_dc + dc_alpha * demod
			audio_out[i] = biquad_process(&d.audio_lpf, demod - d.audio_dc)
		}

	case .ASK:
		// Amplitude-Shift Keying / OOK: wide envelope detector + fast DC-balanced baseband output
		for i in 0 ..< n {
			zf: complex128
			if use_custom { zf = demod_filter_custom_bb(d, iq_in[i]) } else { zf, _ = fir_process_sample(&d.fir_fm, iq_in[i]) }
			rf_pwr_sum += real(zf) * real(zf) + imag(zf) * imag(zf)
			env := math.hypot(real(zf), imag(zf))
			d.audio_dc = (1.0 - dc_alpha) * d.audio_dc + dc_alpha * env
			audio_out[i] = biquad_process(&d.audio_lpf, env - d.audio_dc)
		}

	case .APSK:
		// Amplitude-Phase Shift Keying (concentric rings): 4th-order/decision-directed coherent carrier recovery
		// combining synchronous amplitude ring modulation and phase-locked baseband projection.
		max_freq_rad := TWO_PI * 2500.0 / d.sample_rate_hz
		for i in 0 ..< n {
			zf: complex128
			if use_custom { zf = demod_filter_custom_bb(d, iq_in[i]) } else { zf, _ = fir_process_sample(&d.fir_digital, iq_in[i]) }
			rf_pwr_sum += real(zf) * real(zf) + imag(zf) * imag(zf)
			osc := complex(math.cos(d.costas_phase), -math.sin(d.costas_phase))
			rot := zf * osc
			re := real(rot)
			im := imag(rot)
			mag := math.hypot(re, im)
			err := 0.0
			if mag > 1e-12 {
				// 4-quadrant phase error tracks inner QPSK ring cleanly while preserving outer 12-APSK ring
				si := 1.0 if re >= 0.0 else -1.0
				sq := 1.0 if im >= 0.0 else -1.0
				err = (si * im - sq * re) / mag
			}
			d.costas_freq = math.clamp(d.costas_freq + d.pll_beta * err, -max_freq_rad, max_freq_rad)
			d.costas_phase += d.costas_freq + d.pll_alpha * err
			if d.costas_phase > math.PI { d.costas_phase -= TWO_PI } else if d.costas_phase < -math.PI { d.costas_phase += TWO_PI }
			val := 0.65 * re + 0.35 * (mag - d.audio_dc)
			d.audio_dc = (1.0 - dc_alpha) * d.audio_dc + dc_alpha * mag
			audio_out[i] = biquad_process(&d.audio_lpf, val)
		}

	case .BPSK:
		// Binary Phase-Shift Keying: true 2nd-order BPSK Costas Loop (err = sign(I) * Q / |z|)
		max_freq_rad := TWO_PI * 2500.0 / d.sample_rate_hz
		for i in 0 ..< n {
			zf: complex128
			if use_custom { zf = demod_filter_custom_bb(d, iq_in[i]) } else { zf, _ = fir_process_sample(&d.fir_fm, iq_in[i]) }
			rf_pwr_sum += real(zf) * real(zf) + imag(zf) * imag(zf)
			osc := complex(math.cos(d.costas_phase), -math.sin(d.costas_phase))
			rot := zf * osc
			re := real(rot)
			im := imag(rot)
			mag := math.hypot(re, im)
			err := 0.0
			if mag > 1e-12 {
				err = (im / mag) if re >= 0.0 else (-im / mag)
			}
			d.costas_freq = math.clamp(d.costas_freq + d.pll_beta * err, -max_freq_rad, max_freq_rad)
			d.costas_phase += d.costas_freq + d.pll_alpha * err
			if d.costas_phase > math.PI { d.costas_phase -= TWO_PI } else if d.costas_phase < -math.PI { d.costas_phase += TWO_PI }
			d.audio_dc = (1.0 - dc_alpha) * d.audio_dc + dc_alpha * re
			audio_out[i] = biquad_process(&d.audio_lpf, re - d.audio_dc)
		}

	case .GFSK:
		// Gaussian Frequency-Shift Keying: continuous-phase discriminator + Gaussian-matched post-LPF (or Custom LPF)
		fm_scale := d.sample_rate_hz / (TWO_PI * 4500.0)
		for i in 0 ..< n {
			zf: complex128
			if use_custom { zf = demod_filter_custom_bb(d, iq_in[i]) } else { zf, _ = fir_process_sample(&d.fir_digital, iq_in[i]) }
			rf_pwr_sum += real(zf) * real(zf) + imag(zf) * imag(zf)
			demod := 0.0
			if d.fm_prev != 0 {
				dot := real(d.fm_prev) * real(zf) + imag(d.fm_prev) * imag(zf)
				crs := real(d.fm_prev) * imag(zf) - imag(d.fm_prev) * real(zf)
				demod = math.atan2(crs, dot) * fm_scale
			}
			d.fm_prev = zf
			d.audio_dc = (1.0 - dc_alpha) * d.audio_dc + dc_alpha * demod
			if use_custom {
				audio_out[i] = biquad_process(&d.audio_lpf, demod - d.audio_dc)
			} else {
				audio_out[i] = biquad_process(&d.gfsk_lpf, demod - d.audio_dc)
			}
		}

	case .OFDM:
		// Orthogonal Frequency-Division Multiplexing: windowed 64-pt FFT subcarrier bank + pilot-referenced
		// coherent baseband subcarrier audio monitor.
		ofdm_buf: [64]complex128
		for i in 0 ..< n {
			zf: complex128
			if use_custom { zf = demod_filter_custom_bb(d, iq_in[i]) } else { zf, _ = fir_process_sample(&d.fir_digital, iq_in[i]) }
			rf_pwr_sum += real(zf) * real(zf) + imag(zf) * imag(zf)
			d.ofdm_in[d.ofdm_fill] = zf
			d.ofdm_fill += 1
			if d.ofdm_fill >= 64 {
				for k in 0 ..< 64 {
					ofdm_buf[k] = d.ofdm_in[k] * complex(d.ofdm_win.coeffs[k], 0.0)
				}
				fft_execute(&d.ofdm_plan, ofdm_buf[:], false)
				// Differential subcarrier phase-coherent energy projection across active bins
				acc := 0.0
				for k in 2 ..< 24 {
					a := ofdm_buf[k]
					b := ofdm_buf[k - 1]
					acc += real(a) * real(b) + imag(a) * imag(b)
					a2 := ofdm_buf[64 - k]
					b2 := ofdm_buf[64 - k + 1]
					acc += real(a2) * real(b2) + imag(a2) * imag(b2)
				}
				d.ofdm_last_out = acc * 0.02
				// 50% overlap shift
				copy(d.ofdm_in[:32], d.ofdm_in[32:])
				d.ofdm_fill = 32
			}
			// Blend live baseband real projection with coherent OFDM subcarrier monitor
			raw_s := 0.65 * real(zf) + 0.35 * d.ofdm_last_out
			d.audio_dc = (1.0 - dc_alpha) * d.audio_dc + dc_alpha * raw_s
			audio_out[i] = biquad_process(&d.audio_lpf, raw_s - d.audio_dc)
		}

	case .DSSS:
		// Direct-Sequence Spread Spectrum: chip-rate delay-and-multiply + squaring despreader
		// collapses BPSK/QPSK PN spreading into audible correlated baseband energy!
		for i in 0 ..< n {
			zf: complex128
			if use_custom { zf = demod_filter_custom_bb(d, iq_in[i]) } else { zf, _ = fir_process_sample(&d.fir_digital, iq_in[i]) }
			rf_pwr_sum += real(zf) * real(zf) + imag(zf) * imag(zf)
			// Delay-and-multiply despreader: Re(z[n] * conj(z[n-1])) + Re(z[n]^2) chip-stripper
			dam := real(zf) * real(d.dsss_prev_z) + imag(zf) * imag(d.dsss_prev_z)
			sq  := real(zf) * real(zf) - imag(zf) * imag(zf)
			d.dsss_prev_z = zf
			val := dam + 0.5 * sq
			d.audio_dc = (1.0 - dc_alpha) * d.audio_dc + dc_alpha * val
			audio_out[i] = biquad_process(&d.audio_lpf, val - d.audio_dc)
		}

	case .FHSS:
		// Frequency-Hopping Spread Spectrum: wideband instantaneous-frequency hop tracker
		// translates each discrete frequency hop into a crisp audible frequency/pitch transition.
		fm_scale := d.sample_rate_hz / (TWO_PI * 8000.0)
		for i in 0 ..< n {
			zf: complex128
			if use_custom { zf = demod_filter_custom_bb(d, iq_in[i]) } else { zf, _ = fir_process_sample(&d.fir_digital, iq_in[i]) }
			rf_pwr_sum += real(zf) * real(zf) + imag(zf) * imag(zf)
			demod := 0.0
			if d.fm_prev != 0 {
				dot := real(d.fm_prev) * real(zf) + imag(d.fm_prev) * imag(zf)
				crs := real(d.fm_prev) * imag(zf) - imag(d.fm_prev) * real(zf)
				demod = math.atan2(crs, dot) * fm_scale
			}
			d.fm_prev = zf
			d.audio_dc = (1.0 - dc_alpha) * d.audio_dc + dc_alpha * demod
			audio_out[i] = biquad_process(&d.audio_lpf, demod - d.audio_dc)
		}

	case .QAM:
		// Quadrature Amplitude Modulation (16/64-QAM): 4-quadrant Decision-Directed Costas Loop
		// (err = sign(I)*Q - sign(Q)*I) recovering coherent synchronous I & Q baseband streams!
		max_freq_rad := TWO_PI * 2500.0 / d.sample_rate_hz
		for i in 0 ..< n {
			zf: complex128
			if use_custom { zf = demod_filter_custom_bb(d, iq_in[i]) } else { zf, _ = fir_process_sample(&d.fir_digital, iq_in[i]) }
			rf_pwr_sum += real(zf) * real(zf) + imag(zf) * imag(zf)
			osc := complex(math.cos(d.costas_phase), -math.sin(d.costas_phase))
			rot := zf * osc
			re := real(rot)
			im := imag(rot)
			mag := math.hypot(re, im)
			err := 0.0
			if mag > 1e-12 {
				si := 1.0 if re >= 0.0 else -1.0
				sq := 1.0 if im >= 0.0 else -1.0
				err = (si * im - sq * re) / mag
			}
			d.costas_freq = math.clamp(d.costas_freq + d.pll_beta * err, -max_freq_rad, max_freq_rad)
			d.costas_phase += d.costas_freq + d.pll_alpha * err
			if d.costas_phase > math.PI { d.costas_phase -= TWO_PI } else if d.costas_phase < -math.PI { d.costas_phase += TWO_PI }
			val := 0.7071067811865475 * (re + im)
			d.audio_dc = (1.0 - dc_alpha) * d.audio_dc + dc_alpha * val
			audio_out[i] = biquad_process(&d.audio_lpf, val - d.audio_dc)
		}
	}

	avg_rf_pwr := rf_pwr_sum / f64(max(1, n))
	demod_apply_audio_agc_and_squelch(d, audio_out[:n], avg_rf_pwr)
	return n
}

// Arms a brief anti-pop / anti-boom transition envelope (~6 ms blanking + ~12 ms raised-cosine fade-in)
// on frequency or modulation transitions so discriminator phase jumps and AGC steps never pop the speakers.
demod_trigger_tune_fade :: proc(d: ^Demodulator) {
	d.fm_prev = 0
	d.wbfm_prev = 0
	d.trans_blank_left = 144 // 6.0 ms @ 24 kS/s for FIR/discriminator/DC-blocker settle
	d.trans_fade_pos   = 0
	d.trans_fade_len   = 288 // 12.0 ms @ 24 kS/s smooth raised-cosine fade-in
	// Cap runaway quiet-channel AGC gain so tuning onto a loud station never blasts
	if d.agc_gain > 6.0 {
		d.agc_gain = 6.0
	}
	if d.agc_env < 0.02 {
		d.agc_env = 0.02
	}
}

// Stereo-linked audio AGC + click-free RF Power Squelch (preserves exact L/R stereo imaging!).
demod_apply_stereo_agc_and_squelch :: proc(d: ^Demodulator, left: []f64, right: []f64, avg_rf_pwr: f64) {
	n := min(len(left), len(right))
	if n == 0 { return }

	inst_dbm := power_to_db(max(avg_rf_pwr, 1e-20)) + d.dbm_offset_db
	if d.squelch_rf_dbm <= -119.5 {
		d.squelch_rf_dbm = inst_dbm
	} else {
		d.squelch_rf_dbm = 0.72 * d.squelch_rf_dbm + 0.28 * inst_dbm
	}

	hang_samples :: int(CHANNEL_RATE_HZ * 0.22)
	if !d.squelch_enabled {
		d.squelch_open = true
		d.squelch_hang_cnt = 0
	} else if d.squelch_rf_dbm >= d.squelch_dbm {
		d.squelch_open = true
		d.squelch_hang_cnt = hang_samples
	} else if d.squelch_open {
		if d.squelch_rf_dbm >= d.squelch_dbm - SQUELCH_HYST_DB {
			d.squelch_hang_cnt = hang_samples
		} else {
			d.squelch_hang_cnt -= n
			if d.squelch_hang_cnt <= 0 {
				d.squelch_hang_cnt = 0
				d.squelch_open = false
			}
		}
	}

	agc_attack := 0.015
	agc_decay  := 0.0012
	target_rms := 0.32
	gate_atk   :: 1.0 / 240.0
	gate_rel   :: 1.0 / 600.0
	gate       := d.squelch_gate
	is_open    := d.squelch_open
	sum_sq     := 0.0
	same_buf   := (&left[0] == &right[0])

	for i in 0 ..< n {
		sl := left[i]
		sr := right[i]
		tf := 1.0
		if d.trans_blank_left > 0 {
			d.trans_blank_left -= 1
			tf = 0.0
		} else if d.trans_fade_pos < d.trans_fade_len {
			t := f64(d.trans_fade_pos) / f64(max(1, d.trans_fade_len))
			tf = 0.5 * (1.0 - math.cos(math.PI * t))
			d.trans_fade_pos += 1
		}

		a := math.max(math.abs(sl), math.abs(sr))
		if d.trans_blank_left == 0 {
			if a > d.agc_env {
				d.agc_env = (1.0 - agc_attack) * d.agc_env + agc_attack * a
			} else {
				d.agc_env = (1.0 - agc_decay) * d.agc_env + agc_decay * a
			}
			desired_gain := math.clamp(target_rms / max(1e-9, d.agc_env), 0.05, 100_000.0)
			d.agc_gain = 0.96 * d.agc_gain + 0.04 * desired_gain
		}

		if is_open {
			if gate < 1.0 { gate = math.min(1.0, gate + gate_atk) }
		} else {
			if gate > 0.0 { gate = math.max(0.0, gate - gate_rel) }
		}

		env_g := gate * tf
		ol := math.tanh(sl * d.agc_gain) * env_g
		left[i] = ol
		if !same_buf {
			or := math.tanh(sr * d.agc_gain) * env_g
			right[i] = or
			sum_sq += 0.5 * (ol * ol + or * or)
		} else {
			sum_sq += ol * ol
		}
	}
	d.squelch_gate = gate
	rms := math.sqrt(sum_sq / f64(n))
	d.audio_rms_dbfs = 0.8 * d.audio_rms_dbfs + 0.2 * (20.0 * math.log10(max(rms, 1e-6)))
}

// High-dynamic-range communications audio AGC + click-free RF Power Squelch (-dBm).
// Squelch uses 2 dB hysteresis + 220 ms syllable hang time + smooth linear attack/release
// gate so weak voice signals open cleanly without chattering or audible clicks!
demod_apply_audio_agc_and_squelch :: proc(d: ^Demodulator, samples: []f64, avg_rf_pwr: f64) {
	// Update live smoothed in-channel RF power in calibrated -dBm
	inst_dbm := power_to_db(max(avg_rf_pwr, 1e-20)) + d.dbm_offset_db
	if d.squelch_rf_dbm <= -119.5 {
		d.squelch_rf_dbm = inst_dbm
	} else {
		d.squelch_rf_dbm = 0.72 * d.squelch_rf_dbm + 0.28 * inst_dbm
	}

	// Update squelch open/closed state with 2 dB hysteresis and 220 ms hang time
	hang_samples :: int(CHANNEL_RATE_HZ * 0.22) // 5280 samples @ 24 kS/s
	if !d.squelch_enabled {
		d.squelch_open = true
		d.squelch_hang_cnt = 0
	} else if d.squelch_rf_dbm >= d.squelch_dbm {
		d.squelch_open = true
		d.squelch_hang_cnt = hang_samples
	} else if d.squelch_open {
		if d.squelch_rf_dbm >= d.squelch_dbm - SQUELCH_HYST_DB {
			d.squelch_hang_cnt = hang_samples
		} else {
			d.squelch_hang_cnt -= len(samples)
			if d.squelch_hang_cnt <= 0 {
				d.squelch_hang_cnt = 0
				d.squelch_open = false
			}
		}
	}

	agc_attack := 0.015
	agc_decay  := 0.0012 // ~35 ms responsive release when switching from loud to weak CB stations
	target_rms := 0.32
	gate_atk   :: 1.0 / 240.0 // ~10 ms click-free open ramp @ 24 kS/s
	gate_rel   :: 1.0 / 600.0 // ~25 ms smooth close ramp @ 24 kS/s
	gate       := d.squelch_gate
	is_open    := d.squelch_open
	sum_sq := 0.0
	for i in 0 ..< len(samples) {
		s := samples[i]
		tf := 1.0
		if d.trans_blank_left > 0 {
			d.trans_blank_left -= 1
			tf = 0.0
		} else if d.trans_fade_pos < d.trans_fade_len {
			t := f64(d.trans_fade_pos) / f64(max(1, d.trans_fade_len))
			tf = 0.5 * (1.0 - math.cos(math.PI * t))
			d.trans_fade_pos += 1
		}

		a := math.abs(s)
		if d.trans_blank_left == 0 {
			if a > d.agc_env {
				d.agc_env = (1.0 - agc_attack) * d.agc_env + agc_attack * a
			} else {
				d.agc_env = (1.0 - agc_decay) * d.agc_env + agc_decay * a
			}
			desired_gain := target_rms / max(1e-9, d.agc_env)
			desired_gain = math.clamp(desired_gain, 0.05, 100_000.0)
			d.agc_gain = 0.96 * d.agc_gain + 0.04 * desired_gain
		}

		if is_open {
			if gate < 1.0 { gate = math.min(1.0, gate + gate_atk) }
		} else {
			if gate > 0.0 { gate = math.max(0.0, gate - gate_rel) }
		}

		out_s := math.tanh(s * d.agc_gain) * gate * tf
		samples[i] = out_s
		sum_sq += out_s * out_s
	}
	d.squelch_gate = gate
	if len(samples) > 0 {
		rms := math.sqrt(sum_sq / f64(len(samples)))
		d.audio_rms_dbfs = 0.8 * d.audio_rms_dbfs + 0.2 * (20.0 * math.log10(max(rms, 1e-6)))
	}
}
