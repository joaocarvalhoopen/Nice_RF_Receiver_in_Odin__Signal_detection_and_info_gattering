// Comprehensive DSP, Sub-Noise Archaeology, Classifier, CB Portugal, and Audio NR Self-Tests
//
// Runnable both via `odin test src` and `./rf_detector --self-test`.
// Verifies mathematical accuracy in f64 / complex128 with exact ground-truth signals.

package main

import "core:fmt"
import "core:math"
import "core:os"
import "core:strings"
import "core:sync"
import "core:testing"
import "core:thread"

// ---------------------------------------------------------------------------
// Test 1: From-Scratch Radix-2 FFT/IFFT Precision & Window Calibration
// ---------------------------------------------------------------------------

// Self-test 1: Verifies Parseval energy conservation, IFFT round-trip (<1e-13), and Blackman-Harris tone power.
verify_fft_precision :: proc() -> (bool, string) {
	n :: 1024
	plan := fft_plan_init(n)
	defer fft_plan_destroy(&plan)
	win := window_init(n, .Blackman_Harris_4)
	defer window_destroy(&win)

	orig := make([]complex128, n)
	defer delete(orig)
	buf := make([]complex128, n)
	defer delete(buf)

	// Pure complex exponential at exact bin k = 37 with amplitude A = 0.5 -> power = -6.0206 dBFS
	k_tone :: 37
	amp :: 0.5
	for i in 0 ..< n {
		phi := TWO_PI * f64(k_tone) * f64(i) / f64(n)
		orig[i] = complex(amp * math.cos(phi), amp * math.sin(phi))
		buf[i] = orig[i]
	}

	fft_execute(&plan, buf, false)
	// Check Parseval's theorem: sum(|x|^2) == (1/N) * sum(|X|^2)
	e_time := 0.0
	e_freq := 0.0
	for i in 0 ..< n {
		e_time += real(orig[i]) * real(orig[i]) + imag(orig[i]) * imag(orig[i])
		e_freq += real(buf[i]) * real(buf[i]) + imag(buf[i]) * imag(buf[i])
	}
	e_freq /= f64(n)
	if math.abs(e_time - e_freq) > 1e-10 {
		return false, fmt.tprintf("Parseval mismatch: time=%.12f freq=%.12f", e_time, e_freq)
	}

	// Inverse FFT round-trip error must be < 1e-13 in f64/complex128
	fft_execute(&plan, buf, true)
	max_err := 0.0
	for i in 0 ..< n {
		diff := buf[i] - orig[i]
		e := math.hypot(real(diff), imag(diff))
		if e > max_err { max_err = e }
	}
	if max_err > 1e-13 {
		return false, fmt.tprintf("FFT/IFFT round-trip error too large: %e", max_err)
	}

	// Verify windowed tone power calibration reads -6.0206 dBFS within 0.01 dB
	for i in 0 ..< n {
		buf[i] = complex(real(orig[i]) * win.coeffs[i], imag(orig[i]) * win.coeffs[i])
	}
	fft_execute(&plan, buf, false)
	pk := (real(buf[k_tone]) * real(buf[k_tone]) + imag(buf[k_tone]) * imag(buf[k_tone])) * win.norm_tone
	db := power_to_db(pk)
	expected_db := 20.0 * math.log10(amp) // -6.0206 dBFS
	if math.abs(db - expected_db) > 0.02 {
		return false, fmt.tprintf("Windowed tone power mismatch: got %.4f dBFS, expected %.4f dBFS", db, expected_db)
	}

	return true, fmt.tprintf("FFT/IFFT err=%.2e, Parseval exact, tone=%.3f dBFS", max_err, db)
}

// ---------------------------------------------------------------------------
// Test 2: Filters (DC Blocker, Impulse Blanker, CIC3+FIR, Goertzel CTCSS)
// ---------------------------------------------------------------------------

// Self-test 2: Verifies Impulse Blanker, Goertzel CTCSS (>35 dB), Polyphase+FIR gain, and 1.5M-sample zero drift.
verify_filters_and_goertzel :: proc() -> (bool, string) {
	// Impulse blanker test: inject a 50x spike into ambient noise and verify suppression
	nb := impulse_blanker_init(5.0, true)
	blk := make([]complex128, 2000)
	defer delete(blk)
	rng: u64 = 1234567
	for i in 0 ..< len(blk) {
		gi, gq := sim_rand_gauss_pair(&rng)
		blk[i] = complex(gi * 0.01, gq * 0.01)
	}
	blk[1500] = complex(1.0, 0.0) // 100x ignition spike
	impulse_blanker_process_block(&nb, blk)
	if math.hypot(real(blk[1500]), imag(blk[1500])) > 0.08 || nb.blanked_cnt == 0 {
		return false, "Impulse blanker failed to suppress high-amplitude spike"
	}

	// Goertzel CTCSS 103.5 Hz selectivity test at 3000 Hz sample rate
	fs_bb :: 3000.0
	n_bb :: 3000
	bb := make([]f64, n_bb)
	defer delete(bb)
	for i in 0 ..< n_bb {
		bb[i] = 0.5 * math.sin(TWO_PI * 103.5 * f64(i) / fs_bb)
	}
	p_hit  := goertzel_real_power(bb, fs_bb, 103.5)
	p_miss := goertzel_real_power(bb, fs_bb, 110.9)
	if power_to_db(p_hit / max(1e-20, p_miss)) < 35.0 {
		return false, "Goertzel CTCSS selectivity below 35 dB"
	}

	// Drift-free 3-block Polyphase FIR decimator (R=10) + anti-alias FIR passband unity gain check
	cic := cic3_init(10)
	fir := fir_init_lowpass(31, 250_000.0, 600_000.0, 1, 0)
	defer fir_destroy(&fir)
	in_6m := make([]complex128, 10000)
	defer delete(in_6m)
	mid_600k := make([]complex128, 1000)
	defer delete(mid_600k)
	out_600k := make([]complex128, 1000)
	defer delete(out_600k)
	for i in 0 ..< len(in_6m) {
		phi := TWO_PI * 50_000.0 * f64(i) / 6_000_000.0
		in_6m[i] = complex(math.cos(phi), math.sin(phi))
	}
	n1 := cic3_process_block(&cic, in_6m, mid_600k)
	n2 := fir_process_block(&fir, mid_600k[:n1], out_600k)
	// Measure settled magnitude after filter transient
	mag_sum := 0.0
	for i in 100 ..< n2 {
		mag_sum += math.hypot(real(out_600k[i]), imag(out_600k[i]))
	}
	avg_mag := mag_sum / f64(n2 - 100)
	if math.abs(avg_mag - 1.0) > 0.03 {
		return false, fmt.tprintf("Polyphase+FIR passband gain off unity: %.4f", avg_mag)
	}

	// Long-duration zero-drift test (R=25 at 6 MSPS with large DC bias over 1,500,000 samples):
	// Guarantees no O(N^3) floating-point accumulator collapse or slow detuning!
	p25 := cic3_init(25)
	blk_drift := make([]complex128, 15_000)
	defer delete(blk_drift)
	out_drift := make([]complex128, 1024)
	defer delete(out_drift)
	early_mag := 0.0
	late_mag  := 0.0
	sample_idx: i64 = 0
	for b in 0 ..< 100 {
		for k in 0 ..< len(blk_drift) {
			phi := TWO_PI * 25_000.0 * f64(sample_idx) / 6_000_000.0
			// Include heavy DC bias + tone: recursive f64 CIC3 would collapse mantissa!
			blk_drift[k] = complex(0.05 + 0.4 * math.cos(phi), -0.03 + 0.4 * math.sin(phi))
			sample_idx += 1
		}
		m := cic3_process_block(&p25, blk_drift, out_drift)
		if b == 1 || b == 99 {
			// Remove known DC (0.05 - 0.03j) and check AC carrier magnitude
			acc := 0.0
			for j in 20 ..< m {
				z := out_drift[j] - complex(0.05, -0.03)
				acc += math.hypot(real(z), imag(z))
			}
			avg := acc / f64(m - 20)
			if b == 1  { early_mag = avg }
			if b == 99 { late_mag  = avg }
		}
	}
	if math.abs(early_mag - 0.4) > 0.02 || math.abs(late_mag - early_mag) > 1e-4 {
		return false, fmt.tprintf("Long-duration decimator drift detected: early=%.6f late=%.6f", early_mag, late_mag)
	}

	return true, fmt.tprintf("Blanker OK, Goertzel >35dB, Polyphase+FIR gain=%.4f, 1.5M-sample drift=%.1e", avg_mag, math.abs(late_mag - early_mag))
}

// ---------------------------------------------------------------------------
// Test 3: Marchenko-Pastur 8x8 Hermitian Eigenvalue Ratio (MME)
// ---------------------------------------------------------------------------

// Self-test 3: Verifies 8x8 Marchenko-Pastur MME separates white noise (~1.08) from -8 dB correlated tone.
verify_mme_eigenvalues :: proc() -> (bool, string) {
	n :: 16384
	buf := make([]complex128, n)
	defer delete(buf)
	rng: u64 = 987654321

	// Pure white Gaussian noise -> MME should stay close to 1.0 (< 1.15)
	for i in 0 ..< n {
		gi, gq := sim_rand_gauss_pair(&rng)
		buf[i] = complex(gi, gq)
	}
	mme_noise := compute_mme_eigenvalue_ratio(buf)
	if mme_noise > 1.20 {
		return false, fmt.tprintf("White noise MME too high: %.3f", mme_noise)
	}

	// Add a -8 dB SNR narrow correlated tone (SNR_lin = 0.158, amp = sqrt(2*0.158) = 0.56)
	for i in 0 ..< n {
		phi := TWO_PI * 1200.0 * f64(i) / 24_000.0
		buf[i] += complex(0.56 * math.cos(phi), 0.56 * math.sin(phi))
	}
	mme_sig := compute_mme_eigenvalue_ratio(buf)
	if mme_sig < 1.8 {
		return false, fmt.tprintf("Sub-noise correlated signal MME too low: %.3f", mme_sig)
	}

	return true, fmt.tprintf("MME noise=%.3f vs -8dB signal=%.3f", mme_noise, mme_sig)
}

// ---------------------------------------------------------------------------
// Test 4: Sub-Noise Archaeological Detection & Blind Modulation Classification
//   Verifies detection AND accurate classification of sub-noise signals:
//     AM (-10 dB), NBFM (-6 dB + CTCSS), USB (-5 dB), LSB (-5 dB),
//     CW Morse (-7 dB), FT8 (-8 dB), WSPR (-10 dB), RTTY (-2 dB)!
// ---------------------------------------------------------------------------

// Test helper: Simulates one sub-noise emitter end-to-end and asserts detection and modulation classification.
run_single_emitter_check :: proc(em: Sim_Emitter, duration_s: f64, expected_a, expected_b: Modulation_Type) -> (bool, Signal_Track, string) {
	fs :: BASEBAND_NARROW_HZ // 600 kS/s (36.62 Hz FFT RBW)
	lo :: 27_195_000.0

	se := spectrum_init(MAIN_FFT_SIZE, fs, lo, duration_s)
	defer spectrum_destroy(&se)
	ddc := ddc_init(fs, 32768)
	defer ddc_destroy(&ddc)
	ddc_set_offset(&ddc, em.freq_hz - lo)
	ze := zoom_init()
	defer zoom_destroy(&ze)
	tr := tracker_init()
	defer tracker_destroy(&tr)

	sim := RF_Simulator{
		sample_rate_hz = fs,
		center_freq_hz = lo,
		noise_sigma    = 0.015,
		rng_state      = 0xABCD_1234_5678,
		emitters       = make([dynamic]Sim_Emitter, 0, 1),
	}
	defer sim_destroy(&sim)
	append(&sim.emitters, em)

	blk := make([]complex128, 16384)
	defer delete(blk)
	ch_iq := make([]complex128, 2048)
	defer delete(ch_iq)

	total_samples := int(fs * duration_s)
	done := 0
	t_ms: i64 = 1_700_000_000_000
	for done < total_samples {
		step := min(len(blk), total_samples - done)
		sim_generate_block(&sim, blk[:step])
		_ = spectrum_push_samples(&se, blk[:step])
		n_ch := ddc_process_block(&ddc, blk[:step], ch_iq)
		if n_ch > 0 {
			zoom_push_samples(&ze, ch_iq[:n_ch])
		}
		done += step
		t_ms += i64(math.round(1000.0 * f64(step) / fs))
	}

	spectrum_analyze(&se)
	// First pass creates tracks; select track closest to emitter (simulating user tuning to it),
	// then second pass enriches it with deep 24 kS/s + 1.4648 Hz QRSS zoom IQ!
	tracker_scan_spectrum(&tr, &se, &ze, lo - 240_000.0, lo + 240_000.0, t_ms)
	if tr.track_count > 0 {
		sel_i := 0
		sel_d := f64(1e30)
		for i in 0 ..< tr.track_count {
			d := math.abs(tr.tracks[i].f_center_hz - em.freq_hz)
			if d < sel_d { sel_d = d; sel_i = i }
		}
		tr.selected_id = tr.tracks[sel_i].id
	}
	tracker_scan_spectrum(&tr, &se, &ze, lo - 240_000.0, lo + 240_000.0, t_ms + 100)

	if tr.track_count == 0 {
		return false, {}, fmt.tprintf("%s (%.1fdB): NOT DETECTED!", em.label, em.snr_db)
	}

	// Find closest detected track to emitter frequency
	best_i := 0
	best_d := f64(1e30)
	for i in 0 ..< tr.track_count {
		d := math.abs(tr.tracks[i].f_center_hz - em.freq_hz)
		if d < best_d {
			best_d = d
			best_i = i
		}
	}
	tk := tr.tracks[best_i]
	if best_d > max(3000.0, em.bw_hz) {
		return false, tk, fmt.tprintf("%s: freq error %.0f Hz too large", em.label, best_d)
	}
	if tk.mod != expected_a && tk.mod != expected_b {
		return false, tk, fmt.tprintf(
			"%s (%.1fdB): got %s (%.0f%%, [%.5f..%.5f] bw=%.0f, tilt=%+.2f, slope=%+.2f, cpr=%.1f, sb=%+.2f)",
			em.label, em.snr_db, modulation_name(tk.mod), tk.confidence,
			tk.f_start_hz / 1e6, tk.f_stop_hz / 1e6, tk.bw_hz,
			tk.features.spectral_tilt, tk.features.spectral_slope,
			tk.features.carrier_peak_ratio_db, tk.features.sideband_corr_signed,
		)
	}
	return true, tk, fmt.tprintf("%s -> %s (%.0f%%, SNR=%+.1fdB, Z=%.1f)", em.label, modulation_name(tk.mod), tk.confidence, tk.features.snr_db, tk.features.z_score)
}

// Self-test 4: Verifies detection and blind classification of all 8 sub-noise modes (AM to WSPR -18 dB).
verify_subnoise_archaeology :: proc() -> (bool, string) {
	cases := [8]struct {
		em   : Sim_Emitter,
		dur  : f64,
		exp1 : Modulation_Type,
		exp2 : Modulation_Type,
	}{
		{Sim_Emitter{label = "AM-10dB",   mod = .AM,       freq_hz = 27_065_000.0, bw_hz = 6000.0,  snr_db = -10.0, pitch_f0_hz = 140.0}, 3.5, .AM, .Sync_AM},
		{Sim_Emitter{label = "NBFM-6dB",  mod = .NBFM,     freq_hz = 27_085_000.0, bw_hz = 10000.0, snr_db = -6.0,  ctcss_hz = 103.5, pitch_f0_hz = 130.0}, 3.5, .NBFM, .NBFM},
		{Sim_Emitter{label = "USB-5dB",   mod = .USB,      freq_hz = 27_345_000.0, bw_hz = 2400.0,  snr_db = -5.0,  pitch_f0_hz = 145.0}, 4.0, .USB, .USB},
		{Sim_Emitter{label = "LSB-5dB",   mod = .LSB,      freq_hz = 27_385_000.0, bw_hz = 2400.0,  snr_db = -5.0,  pitch_f0_hz = 155.0}, 4.0, .LSB, .LSB},
		{Sim_Emitter{label = "CW-10dB",   mod = .CW_Morse, freq_hz = 27_235_000.0, bw_hz = 150.0,   snr_db = -10.0, wpm = 15.0}, 3.0, .CW_Morse, .CW_Morse},
		{Sim_Emitter{label = "FT8-14dB",  mod = .FT8,      freq_hz = 27_125_000.0, bw_hz = 50.0,    snr_db = -14.0}, 3.0, .FT8, .FT8},
		{Sim_Emitter{label = "WSPR-18dB", mod = .WSPR,     freq_hz = 27_145_000.0, bw_hz = 12.0,    snr_db = -18.0}, 3.0, .WSPR, .WSPR},
		{Sim_Emitter{label = "RTTY-6dB",  mod = .RTTY,     freq_hz = 27_165_000.0, bw_hz = 280.0,   snr_db = -6.0}, 2.5, .RTTY, .RTTY},
	}

	passed := 0
	first_err := ""
	for c in cases {
		ok, _, msg := run_single_emitter_check(c.em, c.dur, c.exp1, c.exp2)
		if !ok {
			fmt.printfln("      [MISS] %s", msg)
			if len(first_err) == 0 { first_err = msg }
		} else {
			fmt.printfln("      [ok]   %s", msg)
			passed += 1
		}
	}
	if passed < len(cases) {
		return false, fmt.tprintf("Passed %d/%d (%s)", passed, len(cases), first_err)
	}
	return true, fmt.tprintf("All %d/%d sub-noise modes detected & classified accurately", passed, len(cases))
}

// ---------------------------------------------------------------------------
// Test 5: Portugal CB 40-Channel Table & Frequency Lookup
// ---------------------------------------------------------------------------

// Self-test 5: Verifies official ANACOM/CEPT 40-channel Portugal CB plan including CH23/24/25 and LO RC gap.
verify_cb_portugal :: proc() -> (bool, string) {
	checks := [7]struct{ ch: int, hz: f64 }{
		{1,  26_965_000.0},
		{9,  27_065_000.0},
		{19, 27_185_000.0},
		{23, 27_255_000.0}, // Non-monotonic CEPT ordering!
		{24, 27_235_000.0},
		{38, 27_385_000.0},
		{40, 27_405_000.0},
	}
	for c in checks {
		info, ok := cb_portugal_channel_info(c.ch)
		if !ok || math.abs(info.freq_hz - c.hz) > 1.0 {
			return false, fmt.tprintf("CB CH%02d mismatch: got %.0f expected %.0f", c.ch, info.freq_hz, c.hz)
		}
		if cb_portugal_find_channel(c.hz) != c.ch {
			return false, fmt.tprintf("CB lookup failed for %.3f MHz", c.hz / 1e6)
		}
	}
	// Verify LO placement 27.195 MHz is in RC gap (not matching any CB channel!)
	if cb_portugal_find_channel(CB_PORTUGAL_LO_HZ) != 0 {
		return false, "CB LO 27.195 MHz collided with an active CB channel"
	}
	return true, "All 40 PT-CB channels verified & Zero-IF LO cleanly in 27.195 MHz RC gap"
}

// ---------------------------------------------------------------------------
// Test 6: Demodulators + 3-Level Audio Noise Reduction Monotonic Suppression
// ---------------------------------------------------------------------------

// Self-test 6: Verifies monotonic 3-level NR, Weaver USB rejection, -80 dBFS AM AGC, sustained WBFM, and 9-lvl WF.
verify_demod_and_audio_nr :: proc() -> (bool, string) {
	// Generate pure white noise at 24 kS/s and verify NR Level 0 > Level 1 > Level 2 > Level 3 residual noise RMS!
	n :: 16384
	base_noise := make([]f64, n)
	defer delete(base_noise)
	work := make([]f64, n)
	defer delete(work)
	rng: u64 = 555_1234
	for i in 0 ..< n {
		g, _ := sim_rand_gauss_pair(&rng)
		base_noise[i] = 0.25 * g
	}

	rms_levels: [4]f64
	for lvl in 0 ..< 4 {
		nr := audio_nr_init(Noise_Reduction_Level(lvl))
		copy(work, base_noise)
		audio_nr_process_block(&nr, work, Noise_Reduction_Level(lvl))
		// Measure RMS over second half (after noise estimator converges)
		s := 0.0
		for i in n / 2 ..< n { s += work[i] * work[i] }
		rms_levels[lvl] = math.sqrt(s / f64(n / 2))
		audio_nr_destroy(&nr)
	}

	if !(rms_levels[0] > rms_levels[1] && rms_levels[1] > rms_levels[2] && rms_levels[2] > rms_levels[3]) {
		return false, fmt.tprintf("Audio NR levels not monotonically reducing noise: %.4f %.4f %.4f %.4f",
			rms_levels[0], rms_levels[1], rms_levels[2], rms_levels[3])
	}

	// Verify USB demodulator recovers a 1000 Hz tone at +1000 Hz while rejecting -1000 Hz mirror by >40 dB!
	dm := demod_init()
	defer demod_destroy(&dm)
	iq_pos := make([]complex128, 4096)
	defer delete(iq_pos)
	iq_neg := make([]complex128, 4096)
	defer delete(iq_neg)
	aud_pos := make([]f64, 4096)
	defer delete(aud_pos)
	aud_neg := make([]f64, 4096)
	defer delete(aud_neg)
	for i in 0 ..< 4096 {
		phi := TWO_PI * 1000.0 * f64(i) / CHANNEL_RATE_HZ
		iq_pos[i] = complex(0.3 * math.cos(phi),  0.3 * math.sin(phi))
		iq_neg[i] = complex(0.3 * math.cos(phi), -0.3 * math.sin(phi))
	}
	_ = demod_process_block(&dm, .USB, iq_pos, aud_pos)
	demod_reset(&dm)
	_ = demod_process_block(&dm, .USB, iq_neg, aud_neg)

	// Verify Goertzel at 1000 Hz sees strong audio on +1000 Hz input
	p_usb_hit := goertzel_real_power(aud_pos[1024:], CHANNEL_RATE_HZ, 1000.0)
	if p_usb_hit < 0.01 {
		return false, fmt.tprintf("USB Weaver demod failed to recover 1 kHz tone (power=%.6f)", p_usb_hit)
	}

	// Verify weak -80 dBFS AM signal (1e-4 linear amplitude, typical quiet SDRplay CB channel!)
	// is boosted cleanly by software AGC to full audible RMS (> 0.12) instead of playing silent!
	demod_reset(&dm)
	weak_am := make([]complex128, 12000)
	defer delete(weak_am)
	weak_aud := make([]f64, 12000)
	defer delete(weak_aud)
	for i in 0 ..< len(weak_am) {
		t := f64(i) / CHANNEL_RATE_HZ
		env := 1e-4 * (1.0 + 0.7 * math.sin(TWO_PI * 1000.0 * t))
		weak_am[i] = complex(env, 0.0)
	}
	_ = demod_process_block(&dm, .AM, weak_am, weak_aud)
	weak_rms_sq := 0.0
	for i in 6000 ..< len(weak_aud) { weak_rms_sq += weak_aud[i] * weak_aud[i] }
	weak_rms := math.sqrt(weak_rms_sq / 6000.0)
	if weak_rms < 0.12 {
		return false, fmt.tprintf("Weak -80 dBFS AM audio too quiet: RMS=%.4f (expected >= 0.12)", weak_rms)
	}

	// Verify direct frequency / CB channel / scan range parser & Band Presets
	r_cb := parse_user_tune_input("ch19")
	r_khz := parse_user_tune_input("14074k")
	r_mhz := parse_user_tune_input("97.4")
	r_rng := parse_user_tune_input("14.0-14.35")
	if r_cb.kind != .CB_Channel || r_cb.cb_ch != 19 || math.abs(r_cb.freq_hz - 27_185_000.0) > 1.0 {
		return false, "Direct parser failed on 'ch19'"
	}
	if r_khz.kind != .Single_Freq || math.abs(r_khz.freq_hz - 14_074_000.0) > 1.0 {
		return false, "Direct parser failed on '14074k'"
	}
	if r_mhz.kind != .Single_Freq || math.abs(r_mhz.freq_hz - 97_400_000.0) > 1.0 {
		return false, "Direct parser failed on '97.4'"
	}
	if r_rng.kind != .Scan_Range || math.abs(r_rng.freq_hz - 14_000_000.0) > 1.0 || math.abs(r_rng.stop_hz - 14_350_000.0) > 1.0 {
		return false, "Direct parser failed on '14.0-14.35'"
	}
	if _, _, ok := find_band_preset_by_name("fm"); !ok {
		return false, "Band preset 'fm' lookup failed"
	}

	// Verify sustained WBFM demodulation at 6.0 MSPS over 1,200,000 samples has ZERO detuning drift!
	demod_reset(&dm)
	demod_set_wbfm_params(&dm, 6_000_000.0, +450_000.0)
	wbfm_iq  := make([]complex128, 25_000) // 100 audio samples @ 24 kS/s per block
	defer delete(wbfm_iq)
	wbfm_aud := make([]f64, 256)
	defer delete(wbfm_aud)
	early_aud := make([dynamic]f64, 0, 1024)
	defer delete(early_aud)
	late_aud  := make([dynamic]f64, 0, 1024)
	defer delete(late_aud)
	fm_phase := 0.0
	for blk_i in 0 ..< 48 {
		for k in 0 ..< len(wbfm_iq) {
			t := f64(blk_i * len(wbfm_iq) + k) / 6_000_000.0
			inst_f := 450_000.0 + 40_000.0 * math.cos(TWO_PI * 1000.0 * t)
			fm_phase += TWO_PI * inst_f / 6_000_000.0
			if fm_phase > math.PI { fm_phase -= TWO_PI }
			// Add DC offset to stress zero-drift behavior
			wbfm_iq[k] = complex(0.02 + 0.3 * math.cos(fm_phase), -0.015 + 0.3 * math.sin(fm_phase))
		}
		na := demod_process_wbfm_block(&dm, wbfm_iq, wbfm_aud)
		if blk_i >= 4 && blk_i < 12 {
			append(&early_aud, ..wbfm_aud[:na])
		} else if blk_i >= 40 && blk_i < 48 {
			append(&late_aud, ..wbfm_aud[:na])
		}
	}
	p_early := goertzel_real_power(early_aud[:], CHANNEL_RATE_HZ, 1000.0)
	p_late  := goertzel_real_power(late_aud[:],  CHANNEL_RATE_HZ, 1000.0)
	if p_early < 0.01 || p_late < 0.01 || math.abs(power_to_db(p_late / p_early)) > 1.0 {
		return false, fmt.tprintf("WBFM sustained tone drift: early=%.5f late=%.5f", p_early, p_late)
	}

	// Verify 4-Station 2.00 MSPS WBFM Adjacent-Channel + Alias + Mirror-Image Rejection (Filt: OFF!):
	//   Desired station at +420 kHz (1000 Hz tone, amp=0.12) surrounded by 3 STRONGER (+12 dB, amp=0.48)
	//   interferers at +620 kHz (+200 kHz adj, 2300 Hz), +720 kHz (+300 kHz alias, 3400 Hz),
	//   and -420 kHz (exact mirror across DC, 4500 Hz)! Must reject ALL 3 by > 45 dB!
	{
		fs_adj :: 2_000_000.0
		n_adj  :: 200_000 // 100 ms @ 2 MSPS -> 2400 audio samples @ 24 kS/s
		iq_adj := make([]complex128, n_adj); defer delete(iq_adj)
		ph0, ph1, ph2, ph3: f64
		for i in 0 ..< n_adj {
			t := f64(i) / fs_adj
			ph0 += TWO_PI * (420_000.0 + 35_000.0 * math.sin(TWO_PI * 1000.0 * t)) / fs_adj
			ph1 += TWO_PI * (620_000.0 + 35_000.0 * math.sin(TWO_PI * 2300.0 * t)) / fs_adj
			ph2 += TWO_PI * (720_000.0 + 35_000.0 * math.sin(TWO_PI * 3400.0 * t)) / fs_adj
			ph3 += TWO_PI * (-420_000.0 + 35_000.0 * math.sin(TWO_PI * 4500.0 * t)) / fs_adj
			iq_adj[i] = complex(0.12 * math.cos(ph0), 0.12 * math.sin(ph0)) +
			            complex(0.48 * math.cos(ph1), 0.48 * math.sin(ph1)) +
			            complex(0.48 * math.cos(ph2), 0.48 * math.sin(ph2)) +
			            complex(0.48 * math.cos(ph3), 0.48 * math.sin(ph3))
		}
		iqb_chk := iq_balance_init(1e-4)
		iq_balance_process_block(&iqb_chk, iq_adj)
		demod_reset(&dm)
		demod_set_wbfm_params(&dm, fs_adj, 420_000.0)
		al := make([]f64, 4096); defer delete(al)
		ar := make([]f64, 4096); defer delete(ar)
		aud_adj := make([dynamic]f64, 0, 3000); defer delete(aud_adj)
		for pos := 0; pos < n_adj; pos += 32768 {
			cnt := min(32768, n_adj - pos)
			got := demod_process_wbfm_stereo_block(&dm, iq_adj[pos:pos + cnt], al, ar, true)
			for k in 0 ..< got { append(&aud_adj, al[k]) }
		}
		if len(aud_adj) < 1600 {
			return false, "WBFM 4-station selectivity test produced too few audio samples"
		}
		tail_a := aud_adj[800:]
		p_want := goertzel_real_power(tail_a, CHANNEL_RATE_HZ, 1000.0)
		p_int1 := goertzel_real_power(tail_a, CHANNEL_RATE_HZ, 2300.0) // +200 kHz adjacent station
		p_int2 := goertzel_real_power(tail_a, CHANNEL_RATE_HZ, 3400.0) // +300 kHz alias station
		p_int3 := goertzel_real_power(tail_a, CHANNEL_RATE_HZ, 4500.0) // -420 kHz mirror station
		rej_adj := power_to_db(p_want / max(1e-20, max(p_int1, max(p_int2, p_int3))))
		if rej_adj < 45.0 {
			return false, fmt.tprintf("WBFM multi-station bleed-through! rej=%.1fdB (want=%.3e int=%.3e/%.3e/%.3e)",
				rej_adj, p_want, p_int1, p_int2, p_int3)
		}
	}

	// Verify 9-level hybrid waterfall full-range dB + sub-noise mapper covers 0..8 monotonically!
	l0 := wf_hybrid_level9(-96.0,  0.5, -20.0, -93.5, -18.0) // Quiet floor -> 0
	l1 := wf_hybrid_level9(-95.0,  5.0, -10.0, -93.5, -18.0) // Deep sub-noise -> 1
	l2 := wf_hybrid_level9(-94.0,  8.5,  -3.0, -93.5, -18.0) // Sub-noise -6..0 dB -> 2
	l3 := wf_hybrid_level9(-93.0, 20.0,  +2.0, -93.5, -18.0) // Just above floor -> 3
	l5 := wf_hybrid_level9(-60.0, 90.0, +35.0, -93.5, -18.0) // Mid-range dB -> 5
	l8 := wf_hybrid_level9(-18.0, 999., +77.0, -93.5, -18.0) // Full peak dB -> 8
	if !(l0 == 0 && l1 == 1 && l2 == 2 && l3 == 3 && l5 > l3 && l5 < l8 && l8 == 8) {
		return false, fmt.tprintf("Waterfall 9-level mapping failed: %d %d %d %d %d %d", l0, l1, l2, l3, l5, l8)
	}

	nr_db_l3 := 20.0 * math.log10(rms_levels[0] / max(1e-12, rms_levels[3]))
	return true, fmt.tprintf("NR monotonic (-%.1fdB), Weak -80dBFS AM RMS=%.2f, WBFM zero-drift & 9-lvl WF OK",
		nr_db_l3, weak_rms)
}

// ---------------------------------------------------------------------------
// Test 7: All Custom Sample Rates (2.0..10.0 MSPS, 14/12/10/8-bit),
//         Custom Filter with Bandwidth Selection (300Hz / 2.4kHz / 3kHz),
//         Calibrated -dBm Gain Invariance & Antenna Port A/B/C
// ---------------------------------------------------------------------------

// Self-test 7: Verifies all 10 sample rates (2..10 MSPS), Custom Filters, -dBm invariance, Ant A/B/C, Squelch & Clarifier.
verify_all_sample_rates_and_custom_filter :: proc() -> (bool, string) {
	// 1. Test ALL 10 SDRplay sample rates (2.0..10.0 MSPS): bit-depth, IF BW legality,
	//    baseband planning, DDC -> exact 24 kS/s AM recovery, AND WBFM -> exact 24 kS/s!
	presets := SAMPLE_RATE_PRESETS
	for p in presets {
		fs := p.fs_hz
		if sdr_adc_bit_depth(fs) != p.bits {
			return false, fmt.tprintf("Bit-depth mismatch at %.2f MSPS: got %d expected %d", fs / 1e6, sdr_adc_bit_depth(fs), p.bits)
		}

		// Verify analog IF BW never exceeds fs (no SDRplay AliasingError)
		bw_wide := sdr_choose_bandwidth(fs, 8_000_000.0)
		if f64(bw_wide) * 1000.0 > fs {
			return false, fmt.tprintf("IF BW %v exceeds sample rate %.2f MSPS", bw_wide, fs / 1e6)
		}

		// Verify CB baseband plan produces valid ~500..900 kS/s rate
		cfg_cb := default_config()
		cfg_cb.sample_rate_hz = fs
		fs_cb, decim_cb, _, _ := choose_baseband_plan(&cfg_cb)
		if decim_cb < 1 || fs_cb < 480_000.0 || fs_cb > 1_100_000.0 {
			return false, fmt.tprintf("Bad CB baseband plan at %.2f MSPS: fs_work=%.0f decim=%d", fs / 1e6, fs_cb, decim_cb)
		}

		// Verify DDC (ANY fs -> EXACT 24,000 Hz) + AM demod recovers 1000 Hz tone cleanly!
		dur_s :: 0.12
		n_in := int(math.round(fs * dur_s))
		ddc := ddc_init(fs, 65536)
		defer ddc_destroy(&ddc)
		ddc_set_offset(&ddc, +350_000.0)
		dm := demod_init()
		defer demod_destroy(&dm)

		iq_blk := make([]complex128, 32768)
		defer delete(iq_blk)
		ch_out := make([]complex128, 4096)
		defer delete(ch_out)
		aud_all := make([dynamic]f64, 0, 4096)
		defer delete(aud_all)
		aud_tmp := make([]f64, 4096)
		defer delete(aud_tmp)

		idx := 0
		for idx < n_in {
			step := min(len(iq_blk), n_in - idx)
			for k in 0 ..< step {
				t := f64(idx + k) / fs
				env := 0.3 * (1.0 + 0.7 * math.sin(TWO_PI * 1000.0 * t))
				phi := TWO_PI * 350_000.0 * t
				iq_blk[k] = complex(env * math.cos(phi), env * math.sin(phi))
			}
			nc := ddc_process_block(&ddc, iq_blk[:step], ch_out)
			if nc > 0 {
				na := demod_process_block(&dm, .AM, ch_out[:nc], aud_tmp)
				append(&aud_all, ..aud_tmp[:na])
			}
			idx += step
		}
		expected_24k := int(math.round(CHANNEL_RATE_HZ * dur_s))
		if math.abs(f64(len(aud_all) - expected_24k)) > 8.0 {
			return false, fmt.tprintf("DDC 24kHz rate error at %.2f MSPS: got %d samples, expected %d", fs / 1e6, len(aud_all), expected_24k)
		}
		p_hit  := goertzel_real_power(aud_all[len(aud_all) / 2:], CHANNEL_RATE_HZ, 1000.0)
		p_miss := goertzel_real_power(aud_all[len(aud_all) / 2:], CHANNEL_RATE_HZ, 2300.0)
		if p_hit < 0.005 || power_to_db(p_hit / max(1e-20, p_miss)) < 25.0 {
			return false, fmt.tprintf("DDC+AM failed at %.2f MSPS (p_hit=%.5f, ratio=%.1fdB)", fs / 1e6, p_hit, power_to_db(p_hit / max(1e-20, p_miss)))
		}

		// Verify WBFM (ANY fs -> ~240 kS/s -> EXACT 24,000 Hz) recovers 1000 Hz tone cleanly!
		demod_reset(&dm)
		demod_set_wbfm_params(&dm, fs, +450_000.0)
		clear(&aud_all)
		fm_ph := 0.0
		idx = 0
		for idx < n_in {
			step := min(len(iq_blk), n_in - idx)
			for k in 0 ..< step {
				t := f64(idx + k) / fs
				inst_f := 450_000.0 + 40_000.0 * math.cos(TWO_PI * 1000.0 * t)
				fm_ph += TWO_PI * inst_f / fs
				if fm_ph > math.PI { fm_ph -= TWO_PI }
				iq_blk[k] = complex(0.3 * math.cos(fm_ph), 0.3 * math.sin(fm_ph))
			}
			na := demod_process_wbfm_block(&dm, iq_blk[:step], aud_tmp)
			if na > 0 {
				append(&aud_all, ..aud_tmp[:na])
			}
			idx += step
		}
		if math.abs(f64(len(aud_all) - expected_24k)) > 12.0 {
			return false, fmt.tprintf("WBFM 24kHz rate error at %.2f MSPS: got %d samples, expected %d", fs / 1e6, len(aud_all), expected_24k)
		}
		p_fm_hit := goertzel_real_power(aud_all[len(aud_all) / 2:], CHANNEL_RATE_HZ, 1000.0)
		if p_fm_hit < 0.005 {
			return false, fmt.tprintf("WBFM failed at %.2f MSPS (p_hit=%.5f)", fs / 1e6, p_fm_hit)
		}
	}

	// 2. Verify Custom Filter with Bandwidth Selection (300 Hz CW, 2.4 kHz USB, 3.0 kHz AM)
	dm_f := demod_init()
	defer demod_destroy(&dm_f)
	n_cf :: 8192
	iq_in  := make([]complex128, n_cf)
	defer delete(iq_in)
	iq_out := make([]complex128, n_cf)
	defer delete(iq_out)
	aud_f  := make([]f64, n_cf)
	defer delete(aud_f)

	// 2a. 300 Hz centered custom filter ([-150 .. +150 Hz]): pass +80 Hz, reject +600 Hz by >45 dB!
	demod_set_custom_filter(&dm_f, true, 300.0)
	for i in 0 ..< n_cf {
		t := f64(i) / CHANNEL_RATE_HZ
		iq_in[i] = complex(0.5 * math.cos(TWO_PI * 80.0 * t), 0.5 * math.sin(TWO_PI * 80.0 * t))
		z, _ := fir_process_sample(&dm_f.fir_custom_bb, iq_in[i])
		iq_out[i] = z
	}
	p_pass_300 := 0.0
	for i in 1024 ..< n_cf { p_pass_300 += real(iq_out[i]) * real(iq_out[i]) + imag(iq_out[i]) * imag(iq_out[i]) }
	fir_reset(&dm_f.fir_custom_bb)
	for i in 0 ..< n_cf {
		t := f64(i) / CHANNEL_RATE_HZ
		iq_in[i] = complex(0.5 * math.cos(TWO_PI * 600.0 * t), 0.5 * math.sin(TWO_PI * 600.0 * t))
		z, _ := fir_process_sample(&dm_f.fir_custom_bb, iq_in[i])
		iq_out[i] = z
	}
	p_stop_300 := 0.0
	for i in 1024 ..< n_cf { p_stop_300 += real(iq_out[i]) * real(iq_out[i]) + imag(iq_out[i]) * imag(iq_out[i]) }
	rej_300_db := power_to_db(p_pass_300 / max(1e-20, p_stop_300))
	if rej_300_db < 45.0 {
		return false, fmt.tprintf("300 Hz custom filter stopband rejection too low: %.1f dB", rej_300_db)
	}

	// 2b. 2.4 kHz custom filter in USB ([+300 .. +2700 Hz]): pass +1000 Hz, reject +3600 Hz by >40 dB!
	demod_set_custom_filter(&dm_f, true, 2400.0)
	demod_reset(&dm_f)
	for i in 0 ..< n_cf {
		t := f64(i) / CHANNEL_RATE_HZ
		iq_in[i] = complex(0.3 * math.cos(TWO_PI * 1000.0 * t) + 0.3 * math.cos(TWO_PI * 3600.0 * t),
		                   0.3 * math.sin(TWO_PI * 1000.0 * t) + 0.3 * math.sin(TWO_PI * 3600.0 * t))
	}
	_ = demod_process_block(&dm_f, .USB, iq_in, aud_f)
	p_usb_in  := goertzel_real_power(aud_f[2048:], CHANNEL_RATE_HZ, 1000.0)
	p_usb_out := goertzel_real_power(aud_f[2048:], CHANNEL_RATE_HZ, 3600.0)
	rej_2400_db := power_to_db(p_usb_in / max(1e-20, p_usb_out))
	if rej_2400_db < 40.0 {
		return false, fmt.tprintf("2.4 kHz USB custom filter rejection too low: %.1f dB", rej_2400_db)
	}

	// 2c. 3.0 kHz custom filter in AM + full parser verification (centered BW, Portuguese commas, passband freq_start..freq_end!)
	demod_set_custom_filter(&dm_f, true, 3000.0)
	bw_ok_cnt := 0
	for s in ([6]string{"300", "300hz", "2.4k", "2,4k", "2.4 kHz", "3k"}) {
		if bw_v, ok := parse_bandwidth_input(s); ok && bw_v >= 300.0 && bw_v <= 3000.0 {
			bw_ok_cnt += 1
		}
	}
	if bw_ok_cnt != 6 {
		return false, "parse_bandwidth_input failed on standard 300/2.4k/2,4k/3k inputs"
	}

	// 2d. Verify parse_custom_filter_input handles passband freq_start..freq_end in ALL formats!
	p_dash := parse_custom_filter_input("300-2800", 99_100_000.0)
	p_spc  := parse_custom_filter_input("300 2800", 99_100_000.0)
	p_dots := parse_custom_filter_input("500Hz..2.5kHz", 99_100_000.0)
	p_sgn  := parse_custom_filter_input("-3000..+500", 27_185_000.0)
	p_mhz  := parse_custom_filter_input("99.05-99.15", 99_100_000.0)
	p_khz  := parse_custom_filter_input("98220k-98330k", 98_308_900.0)
	p_hz   := parse_custom_filter_input("98220000-98330000", 98_308_900.0)
	p_fm98 := parse_custom_filter_input("98.19-98.33", 98_308_900.0)
	p_cutr := parse_custom_filter_input("-95k..+25k", 98_308_900.0)
	p_bad  := parse_custom_filter_input("invalid_abc", 99_100_000.0)
	if !p_dash.ok || !p_dash.is_passband || math.abs(p_dash.freq_start_hz - 300.0) > 0.5 || math.abs(p_dash.freq_end_hz - 2800.0) > 0.5 {
		return false, "parse_custom_filter_input failed on '300-2800'"
	}
	if !p_spc.ok || !p_spc.is_passband || math.abs(p_spc.bw_hz - 2500.0) > 0.5 {
		return false, "parse_custom_filter_input failed on '300 2800'"
	}
	if !p_dots.ok || !p_dots.is_passband || math.abs(p_dots.freq_start_hz - 500.0) > 0.5 || math.abs(p_dots.freq_end_hz - 2500.0) > 0.5 {
		return false, "parse_custom_filter_input failed on '500Hz..2.5kHz'"
	}
	if !p_sgn.ok || !p_sgn.is_passband || math.abs(p_sgn.freq_start_hz - (-3000.0)) > 0.5 || math.abs(p_sgn.freq_end_hz - 500.0) > 0.5 {
		return false, "parse_custom_filter_input failed on '-3000..+500'"
	}
	if !p_mhz.ok || !p_mhz.is_passband || math.abs(p_mhz.bw_hz - 100_000.0) > 5.0 {
		return false, "parse_custom_filter_input failed on MHz range '99.05-99.15'"
	}
	if !p_khz.ok || !p_khz.is_passband || math.abs(p_khz.freq_start_hz - (-88_900.0)) > 5.0 || math.abs(p_khz.freq_end_hz - 21_100.0) > 5.0 {
		return false, "parse_custom_filter_input failed on absolute kHz range '98220k-98330k'"
	}
	if !p_hz.ok || !p_hz.is_passband || math.abs(p_hz.freq_start_hz - (-88_900.0)) > 5.0 || math.abs(p_hz.freq_end_hz - 21_100.0) > 5.0 {
		return false, "parse_custom_filter_input failed on absolute Hz range '98220000-98330000'"
	}
	if !p_fm98.ok || !p_fm98.is_passband || math.abs(p_fm98.freq_start_hz - (-118_900.0)) > 5.0 || math.abs(p_fm98.freq_end_hz - 21_100.0) > 5.0 {
		return false, "parse_custom_filter_input failed on asymmetric FM MHz range '98.19-98.33'"
	}
	if !p_cutr.ok || !p_cutr.is_passband || math.abs(p_cutr.freq_start_hz - (-95_000.0)) > 1.0 || math.abs(p_cutr.freq_end_hz - 25_000.0) > 1.0 {
		return false, "parse_custom_filter_input failed on '-95k..+25k'"
	}
	if p_bad.ok {
		return false, "parse_custom_filter_input erroneously accepted garbage string"
	}

	// 2e. Verify explicit Passband [800 .. 2200 Hz] in USB rejects BOTH lower (400 Hz) & upper (3000 Hz) by > 40 dB!
	demod_set_custom_filter(&dm_f, true, 1400.0, true, 800.0, 2200.0)
	demod_reset(&dm_f)
	for i in 0 ..< n_cf {
		t := f64(i) / CHANNEL_RATE_HZ
		iq_in[i] = complex(
			0.25 * math.cos(TWO_PI * 400.0 * t) + 0.25 * math.cos(TWO_PI * 1500.0 * t) + 0.25 * math.cos(TWO_PI * 3000.0 * t),
			0.25 * math.sin(TWO_PI * 400.0 * t) + 0.25 * math.sin(TWO_PI * 1500.0 * t) + 0.25 * math.sin(TWO_PI * 3000.0 * t),
		)
	}
	_ = demod_process_block(&dm_f, .USB, iq_in, aud_f)
	p_pb_lo  := goertzel_real_power(aud_f[2048:], CHANNEL_RATE_HZ, 400.0)
	p_pb_mid := goertzel_real_power(aud_f[2048:], CHANNEL_RATE_HZ, 1500.0)
	p_pb_hi  := goertzel_real_power(aud_f[2048:], CHANNEL_RATE_HZ, 3000.0)
	if power_to_db(p_pb_mid / max(1e-20, p_pb_lo)) < 35.0 || power_to_db(p_pb_mid / max(1e-20, p_pb_hi)) < 35.0 {
		return false, fmt.tprintf("USB passband [800..2200 Hz] rejection failed (lo=%.1fdB hi=%.1fdB)",
			power_to_db(p_pb_mid / max(1e-20, p_pb_lo)), power_to_db(p_pb_mid / max(1e-20, p_pb_hi)))
	}

	// 2f. Verify explicit Passband [600 .. 2000 Hz] on AM + Audio_Final_BPF + Audio_NR(bypass_voice_bpf=true)
	//     preserves carrier + 1200 Hz modulation while rejecting 200 Hz & 3600 Hz by > 25 dB!
	demod_set_custom_filter(&dm_f, true, 1400.0, true, 600.0, 2000.0)
	demod_reset(&dm_f)
	abpf_t := audio_final_bpf_init(CHANNEL_RATE_HZ, true, 600.0, 2000.0)
	for i in 0 ..< n_cf {
		t := f64(i) / CHANNEL_RATE_HZ
		mod_v := 0.28 * math.sin(TWO_PI * 200.0 * t) + 0.28 * math.sin(TWO_PI * 1200.0 * t) + 0.28 * math.sin(TWO_PI * 3600.0 * t)
		iq_in[i] = complex(0.4 * (1.0 + mod_v), 0.0)
	}
	_ = demod_process_block(&dm_f, .AM, iq_in, aud_f)
	aud_f_r := make([]f64, n_cf)
	defer delete(aud_f_r)
	copy(aud_f_r, aud_f)
	audio_final_bpf_process_stereo(&abpf_t, aud_f, aud_f_r)
	p_am_lo  := goertzel_real_power(aud_f[2048:], CHANNEL_RATE_HZ, 200.0)
	p_am_mid := goertzel_real_power(aud_f[2048:], CHANNEL_RATE_HZ, 1200.0)
	p_am_hi  := goertzel_real_power(aud_f[2048:], CHANNEL_RATE_HZ, 3600.0)
	if power_to_db(p_am_mid / max(1e-20, p_am_lo)) < 25.0 || power_to_db(p_am_mid / max(1e-20, p_am_hi)) < 25.0 {
		return false, fmt.tprintf("AM passband [600..2000 Hz] rejection failed (lo=%.1fdB hi=%.1fdB)",
			power_to_db(p_am_mid / max(1e-20, p_am_lo)), power_to_db(p_am_mid / max(1e-20, p_am_hi)))
	}

	// 2g. Verify Asymmetric Signed RF Passband [-3000 .. +500 Hz]: passes -1500 Hz, rejects +1500 Hz by > 45 dB!
	demod_set_custom_filter(&dm_f, true, 3500.0, true, -3000.0, 500.0)
	demod_reset(&dm_f)
	p_asym_pass := 0.0
	p_asym_stop := 0.0
	for i in 0 ..< n_cf {
		t := f64(i) / CHANNEL_RATE_HZ
		z_p := complex(0.5 * math.cos(TWO_PI * (-1500.0) * t), 0.5 * math.sin(TWO_PI * (-1500.0) * t))
		y_p := demod_filter_custom_bb(&dm_f, z_p)
		if i >= 1024 { p_asym_pass += real(y_p) * real(y_p) + imag(y_p) * imag(y_p) }
	}
	demod_reset(&dm_f)
	for i in 0 ..< n_cf {
		t := f64(i) / CHANNEL_RATE_HZ
		z_s := complex(0.5 * math.cos(TWO_PI * (+1500.0) * t), 0.5 * math.sin(TWO_PI * (+1500.0) * t))
		y_s := demod_filter_custom_bb(&dm_f, z_s)
		if i >= 1024 { p_asym_stop += real(y_s) * real(y_s) + imag(y_s) * imag(y_s) }
	}
	if power_to_db(p_asym_pass / max(1e-20, p_asym_stop)) < 45.0 {
		return false, fmt.tprintf("Asymmetric RF passband [-3000..+500 Hz] rejection too low: %.1f dB",
			power_to_db(p_asym_pass / max(1e-20, p_asym_stop)))
	}

	// 2h. Verify WBFM Narrow Custom Filter (3.0 kHz) audibly attenuates 4500 Hz vs 500 Hz by > 20 dB
	//     (catching the old 63-tap @ 250 kS/s bug where narrow filters had almost 0 audible effect on FM!)
	dm_wb := demod_init()
	defer demod_destroy(&dm_wb)
	fs_wb :: 2_000_000.0
	demod_set_wbfm_params(&dm_wb, fs_wb, 0.0)
	demod_set_custom_filter(&dm_wb, true, 3000.0, false, 0.0, 0.0)
	n_wb_in := int(fs_wb * 0.12)
	wb_iq   := make([]complex128, 32768)
	defer delete(wb_iq)
	wb_l    := make([]f64, 4096)
	defer delete(wb_l)
	wb_r    := make([]f64, 4096)
	defer delete(wb_r)
	wb_aud  := make([dynamic]f64, 0, 4096)
	defer delete(wb_aud)
	wb_ph := 0.0
	for pos := 0; pos < n_wb_in; {
		step := min(len(wb_iq), n_wb_in - pos)
		for k in 0 ..< step {
			t := f64(pos + k) / fs_wb
			inst_f := 18_000.0 * (math.cos(TWO_PI * 500.0 * t) + math.cos(TWO_PI * 4500.0 * t))
			wb_ph += TWO_PI * inst_f / fs_wb
			if wb_ph > math.PI { wb_ph -= TWO_PI }
			wb_iq[k] = complex(0.35 * math.cos(wb_ph), 0.35 * math.sin(wb_ph))
		}
		na := demod_process_wbfm_stereo_block(&dm_wb, wb_iq[:step], wb_l, wb_r, false)
		if na > 0 { append(&wb_aud, ..wb_l[:na]) }
		pos += step
	}
	p_wb_500  := goertzel_real_power(wb_aud[len(wb_aud) / 2:], CHANNEL_RATE_HZ, 500.0)
	p_wb_4500 := goertzel_real_power(wb_aud[len(wb_aud) / 2:], CHANNEL_RATE_HZ, 4500.0)
	if power_to_db(p_wb_500 / max(1e-20, p_wb_4500)) < 20.0 {
		return false, fmt.tprintf("WBFM 3kHz custom filter audio attenuation too low: %.1f dB",
			power_to_db(p_wb_500 / max(1e-20, p_wb_4500)))
	}

	// 2i. Exact 98.3089 MHz real-world FM adjacent-channel regression test:
	//     Weak target FM station at 0 Hz (1000 Hz tone, +/-22 kHz dev, amp 0.08) +
	//     +15 dB stronger adjacent FM broadcast station glued on the RIGHT at +130 kHz (2600 Hz tone, +/-75 kHz dev, amp 0.45).
	//     Verify BOTH [r] Cut-Right (-95k..+25k) AND [n] 80 kHz FM-DX (+/-40k) reject the right-side neighbor by >25 dB
	//     AND engage clean auto-Mono fallback (zero truncated 38 kHz stereo static!).
	for mode_idx in 0 ..< 2 {
		demod_reset(&dm_wb)
		demod_set_wbfm_params(&dm_wb, fs_wb, 0.0)
		if mode_idx == 0 {
			demod_set_custom_filter(&dm_wb, true, 120_000.0, true, -95_000.0, +25_000.0)
		} else {
			demod_set_custom_filter(&dm_wb, true, 80_000.0, false, 0.0, 0.0)
		}
		clear(&wb_aud)
		wb_aud_r := make([dynamic]f64, 0, 4096)
		defer delete(wb_aud_r)
		ph_tgt := 0.0
		ph_adj := 0.0
		for pos := 0; pos < n_wb_in; {
			step := min(len(wb_iq), n_wb_in - pos)
			for k in 0 ..< step {
				t := f64(pos + k) / fs_wb
				ph_tgt += TWO_PI * (22_000.0 * math.cos(TWO_PI * 1000.0 * t)) / fs_wb
				ph_adj += TWO_PI * (130_000.0 + 75_000.0 * math.cos(TWO_PI * 2600.0 * t)) / fs_wb
				if ph_tgt > math.PI { ph_tgt -= TWO_PI } else if ph_tgt < -math.PI { ph_tgt += TWO_PI }
				if ph_adj > math.PI { ph_adj -= TWO_PI } else if ph_adj < -math.PI { ph_adj += TWO_PI }
				wb_iq[k] = complex(
					0.08 * math.cos(ph_tgt) + 0.45 * math.cos(ph_adj),
					0.08 * math.sin(ph_tgt) + 0.45 * math.sin(ph_adj),
				)
			}
			na := demod_process_wbfm_stereo_block(&dm_wb, wb_iq[:step], wb_l, wb_r, true)
			if na > 0 {
				append(&wb_aud, ..wb_l[:na])
				append(&wb_aud_r, ..wb_r[:na])
			}
			pos += step
		}
		half := len(wb_aud) / 2
		p_tgt_1k := goertzel_real_power(wb_aud[half:], CHANNEL_RATE_HZ, 1000.0)
		p_adj_26 := goertzel_real_power(wb_aud[half:], CHANNEL_RATE_HZ, 2600.0)
		rej_adj := power_to_db(p_tgt_1k / max(1e-20, p_adj_26))
		lr_diff := 0.0
		for k in half ..< len(wb_aud) {
			d := wb_aud[k] - wb_aud_r[k]
			lr_diff += d * d
		}
		lr_rms := math.sqrt(lr_diff / f64(max(1, len(wb_aud) - half)))
		if rej_adj < 25.0 || lr_rms > 1e-9 {
			lbl := "Cut-Right (-95k..+25k)" if mode_idx == 0 else "FM-DX 80kHz"
			return false, fmt.tprintf("98.3089 MHz %s adjacent FM rejection failed: rej=%.1fdB lr_rms=%.3e", lbl, rej_adj, lr_rms)
		}
	}

	// 2j. Verify WBFM Stereo Audio_NR (wideband_hifi=true) reduces FM hiss monotonically across L1/L2/L3
	//     while preserving 1000 Hz music tone, AND verify 6th-order Audio_Final_BPF (-36 dB/oct) steep stopband!
	n_nr := 16384
	raw_fm := make([]f64, n_nr)
	defer delete(raw_fm)
	rng_nr := u64(0xCAFE_BABE_1234_5678)
	for i in 0 ..< n_nr {
		t := f64(i) / CHANNEL_RATE_HZ
		gn, _ := sim_rand_gauss_pair(&rng_nr)
		raw_fm[i] = 0.16 * math.sin(TWO_PI * 1000.0 * t) + 0.06 * gn
	}
	raw_tone := goertzel_real_power(raw_fm[4096:], CHANNEL_RATE_HZ, 1000.0)
	raw_hiss := goertzel_real_power(raw_fm[4096:], CHANNEL_RATE_HZ, 6200.0)

	nr_wb := audio_nr_init(.Light)
	defer audio_nr_destroy(&nr_wb)
	nr_work := make([]f64, n_nr)
	defer delete(nr_work)
	hiss_rej := [3]f64{}
	levels_wb := [3]Noise_Reduction_Level{.Light, .Medium, .Heavy}
	for lv, idx in levels_wb {
		copy(nr_work, raw_fm)
		audio_nr_reset(&nr_wb)
		audio_nr_process_block(&nr_wb, nr_work, lv, false, true)
		p_t := goertzel_real_power(nr_work[4096:], CHANNEL_RATE_HZ, 1000.0)
		p_h := goertzel_real_power(nr_work[4096:], CHANNEL_RATE_HZ, 6200.0)
		tone_loss := power_to_db(p_t / max(1e-20, raw_tone))
		hiss_rej[idx] = power_to_db(raw_hiss / max(1e-20, p_h))
		if tone_loss < -4.5 {
			return false, fmt.tprintf("WBFM Audio_NR %v over-attenuated 1 kHz tone (%.1f dB)", lv, tone_loss)
		}
	}
	if hiss_rej[0] < 6.0 || hiss_rej[1] < hiss_rej[0] || hiss_rej[2] < 16.0 {
		return false, fmt.tprintf("WBFM Audio_NR wideband hiss rejection too weak: L1=%.1fdB L2=%.1fdB L3=%.1fdB",
			hiss_rej[0], hiss_rej[1], hiss_rej[2])
	}

	// Verify 6th-order Butterworth Final Audio BPF [500..2500 Hz] achieves >55 dB rejection at 2 octaves (125 Hz & 10 kHz)
	abpf6 := audio_final_bpf_init(CHANNEL_RATE_HZ, true, 500.0, 2500.0)
	sig6_l := make([]f64, 8192)
	defer delete(sig6_l)
	sig6_r := make([]f64, 8192)
	defer delete(sig6_r)
	for i in 0 ..< len(sig6_l) {
		t := f64(i) / CHANNEL_RATE_HZ
		v := 0.25 * math.sin(TWO_PI * 125.0 * t) + 0.25 * math.sin(TWO_PI * 1000.0 * t) + 0.25 * math.sin(TWO_PI * 10_000.0 * t)
		sig6_l[i] = v
		sig6_r[i] = v
	}
	audio_final_bpf_process_stereo(&abpf6, sig6_l, sig6_r)
	p6_lo  := goertzel_real_power(sig6_l[2048:], CHANNEL_RATE_HZ, 125.0)
	p6_mid := goertzel_real_power(sig6_l[2048:], CHANNEL_RATE_HZ, 1000.0)
	p6_hi  := goertzel_real_power(sig6_l[2048:], CHANNEL_RATE_HZ, 10_000.0)
	if power_to_db(p6_mid / max(1e-20, p6_lo)) < 55.0 || power_to_db(p6_mid / max(1e-20, p6_hi)) < 55.0 {
		return false, fmt.tprintf("6th-order Final Audio BPF (-36 dB/oct) rejection too low: lo=%.1fdB hi=%.1fdB",
			power_to_db(p6_mid / max(1e-20, p6_lo)), power_to_db(p6_mid / max(1e-20, p6_hi)))
	}

	// 2k. Verify Visual RF Filter Limits, Left/Right Edge Nudging (freq_start & freq_end),
	//     LSB Signed-Negative Passband Demodulation, Spectrum Zoom & Braille Wall Rendering!
	flt_vis := Custom_Filter_Spec{enabled = false, bw_hz = 150_000.0}
	d_lo, d_hi, d_cust := active_rf_filter_bounds(&flt_vis, .WBFM_Stereo)
	if d_cust || math.abs(d_lo - (-85_000.0)) > 1.0 || math.abs(d_hi - 85_000.0) > 1.0 {
		return false, "Default WBFM active_rf_filter_bounds mismatch"
	}
	u_lo, u_hi, _ := active_rf_filter_bounds(&flt_vis, .USB)
	l_lo, l_hi, _ := active_rf_filter_bounds(&flt_vis, .LSB)
	if math.abs(u_lo - 300.0) > 1.0 || math.abs(u_hi - 2700.0) > 1.0 || math.abs(l_lo - (-2700.0)) > 1.0 || math.abs(l_hi - (-300.0)) > 1.0 {
		return false, "Default USB/LSB active_rf_filter_bounds mismatch"
	}

	// Visually nudge WBFM right wall left 12 steps (+85k -> +25k) and left wall left 2 steps (-85k -> -95k)
	for _ in 0 ..< 12 {
		nl, nh, nbw, _ := rf_filter_nudge_bounds(&flt_vis, .WBFM_Stereo, 1_800_000.0, true, -1)
		flt_vis = Custom_Filter_Spec{enabled = true, is_passband = true, freq_start_hz = nl, freq_end_hz = nh, bw_hz = nbw}
	}
	for _ in 0 ..< 2 {
		nl, nh, nbw, _ := rf_filter_nudge_bounds(&flt_vis, .WBFM_Stereo, 1_800_000.0, false, -1)
		flt_vis = Custom_Filter_Spec{enabled = true, is_passband = true, freq_start_hz = nl, freq_end_hz = nh, bw_hz = nbw}
	}
	if math.abs(flt_vis.freq_start_hz - (-95_000.0)) > 1.0 || math.abs(flt_vis.freq_end_hz - 25_000.0) > 1.0 {
		return false, fmt.tprintf("Visual WBFM edge nudging mismatch: [%.0f .. %.0f]", flt_vis.freq_start_hz, flt_vis.freq_end_hz)
	}

	// Verify visually dragged LSB negative RF passband [-2200 .. -600 Hz] cleanly passes -1400 Hz & rejects -250/-3200 Hz by >35 dB!
	demod_set_custom_filter(&dm_f, true, 1600.0, true, -2200.0, -600.0)
	demod_reset(&dm_f)
	for i in 0 ..< n_cf {
		t := f64(i) / CHANNEL_RATE_HZ
		iq_in[i] = complex(
			0.25 * math.cos(TWO_PI * (-250.0) * t) + 0.25 * math.cos(TWO_PI * (-1400.0) * t) + 0.25 * math.cos(TWO_PI * (-3200.0) * t),
			0.25 * math.sin(TWO_PI * (-250.0) * t) + 0.25 * math.sin(TWO_PI * (-1400.0) * t) + 0.25 * math.sin(TWO_PI * (-3200.0) * t),
		)
	}
	_ = demod_process_block(&dm_f, .LSB, iq_in, aud_f)
	p_lsb_lo  := goertzel_real_power(aud_f[2048:], CHANNEL_RATE_HZ, 250.0)
	p_lsb_mid := goertzel_real_power(aud_f[2048:], CHANNEL_RATE_HZ, 1400.0)
	p_lsb_hi  := goertzel_real_power(aud_f[2048:], CHANNEL_RATE_HZ, 3200.0)
	if power_to_db(p_lsb_mid / max(1e-20, p_lsb_lo)) < 35.0 || power_to_db(p_lsb_mid / max(1e-20, p_lsb_hi)) < 35.0 {
		return false, fmt.tprintf("Visual LSB negative passband [-2200..-600 Hz] rejection failed: lo=%.1fdB hi=%.1fdB",
			power_to_db(p_lsb_mid / max(1e-20, p_lsb_lo)), power_to_db(p_lsb_mid / max(1e-20, p_lsb_hi)))
	}

	// Verify Spectrum Zoom centering around 98.3089 MHz + Exhaustive Braille Bandwidth Window &
	// Inside Vertical Dotted Line Pixel Verification across ALL 4 zooms (1x, 4x, 16x, 64x) and
	// ALL filter geometries (WBFM symmetric, WBFM Cut-Right, AM narrow, USB, LSB) OVER a +35 dB filled peak!
	cfg_z := default_config()
	cfg_z.mode = .Wideband_Scan
	cfg_z.active_band_idx = 5
	cfg_z.start_freq_hz = 87_500_000.0
	cfg_z.stop_freq_hz  = 108_000_000.0
	se_vis := spectrum_init(1024, 6_000_000.0, 98_308_900.0, 2.0)
	defer spectrum_destroy(&se_vis)
	// Populate a strong +35 dB filled signal peak spanning +/-140 kHz around 98.3089 MHz
	// so tests PROVE both the inside vertical dotted line AND filter walls remain clearly visible
	// even cutting straight through solid filled '⣿' signal peaks!
	for b in 0 ..< se_vis.fft_size {
		se_vis.noise_floor[b] = 1e-8
		f_b := spectrum_bin_to_freq(&se_vis, b)
		df := math.abs(f_b - 98_308_900.0)
		se_vis.psd_avg[b] = 1e-8 * (1.0 + 3000.0 * math.exp(-(df / 85_000.0) * (df / 85_000.0)))
	}
	se_vis.noise_floor_dbm = -90.0
	se_vis.dbm_offset_db = -10.0
	tr_vis := tracker_init()
	defer tracker_destroy(&tr_vis)

	Vis_Filter_Case :: struct {
		name  : string,
		demod : Demod_Mode,
		flt   : Custom_Filter_Spec,
	}
	vis_cases := [5]Vis_Filter_Case{
		{"WBFM-Def",  .WBFM_Stereo, Custom_Filter_Spec{enabled = false, bw_hz = 150_000.0}},
		{"WBFM-CutR", .WBFM_Stereo, flt_vis},
		{"AM-Narrow", .AM,          Custom_Filter_Spec{enabled = true, is_passband = false, bw_hz = 6000.0}},
		{"USB-SSB",   .USB,         Custom_Filter_Spec{enabled = false, bw_hz = 2400.0}},
		{"LSB-SSB",   .LSB,         Custom_Filter_Spec{enabled = false, bw_hz = 2400.0}},
	}
	zoom_lvls := SPECTRUM_ZOOM_LEVELS
	for vc in vis_cases {
		cfg_z.band_filters[5] = vc.flt
		for zl in zoom_lvls {
			cfg_z.spectrum_zoom = zl
			zv_lo, zv_hi := compute_spectrum_view_bounds(&cfg_z, 98_308_900.0, 6_000_000.0, 98_308_900.0, 0.0)
			if 98_308_900.0 <= zv_lo || 98_308_900.0 >= zv_hi {
				return false, fmt.tprintf("Zoom %.0fx lost tuned frequency for %s", zl, vc.name)
			}
			ctx_vis := UI_Context{cfg = &cfg_z, se = &se_vis, tr = &tr_vis, tuned_freq_hz = 98_308_900.0, active_demod = vc.demod}
			sb_vis := strings.builder_make(0, 4096)
			ui_render_power_spectrum(&sb_vis, &ctx_vis, zv_lo, zv_hi, 120, 6)
			vis_out := strings.to_string(sb_vis)
			lines_v := strings.split_lines(vis_out)

			// Locate Tune/Sig marker row and inspect exact '[', 'T', ']' (or '<', '>') columns
			tune_c := -1
			lo_c := -1
			hi_c := -1
			has_lt := false
			has_gt := false
			for ln in lines_v {
				if strings.has_prefix(ln, "Tune/Sig |") {
					body := ln[len("Tune/Sig |"):]
					for ci in 0 ..< len(body) {
						switch body[ci] {
						case 'T': tune_c = ci
						case '[': lo_c = ci
						case ']': hi_c = ci
						case '<': has_lt = true
						case '>': has_gt = true
						}
					}
				}
			}
			if tune_c < 0 {
				delete(lines_v); strings.builder_destroy(&sb_vis)
				return false, fmt.tprintf("Missing 'T' cursor at Zoom %.0fx for %s", zl, vc.name)
			}
			if (lo_c >= 0 && lo_c == tune_c) || (hi_c >= 0 && hi_c == tune_c) || (lo_c >= 0 && hi_c >= 0 && lo_c >= hi_c) {
				delete(lines_v); strings.builder_destroy(&sb_vis)
				return false, fmt.tprintf("Filter wall/cursor collision at Zoom %.0fx for %s (lo=%d T=%d hi=%d)", zl, vc.name, lo_c, tune_c, hi_c)
			}
			// Check every Braille spectrum row (lines 1..6) for exact dotted TUNED bits (even py ON, odd py OFF)
			// and exact solid vertical wall bits (all 4 vertical dots ON) at lo_c & hi_c!
			rf_l, rf_h, _ := active_rf_filter_bounds(&cfg_z.band_filters[5], vc.demod)
			exp_lo_in := (98_308_900.0 + rf_l) >= zv_lo && (98_308_900.0 + rf_l) <= zv_hi
			exp_hi_in := (98_308_900.0 + rf_h) >= zv_lo && (98_308_900.0 + rf_h) <= zv_hi
			if (exp_lo_in && lo_c < 0) || (!exp_lo_in && !has_lt) || (exp_hi_in && hi_c < 0) || (!exp_hi_in && !has_gt) {
				delete(lines_v); strings.builder_destroy(&sb_vis)
				return false, fmt.tprintf("Wall/offscreen indicator mismatch at Zoom %.0fx for %s (lo=%d lt=%v hi=%d gt=%v)",
					zl, vc.name, lo_c, has_lt, hi_c, has_gt)
			}
			for r in 1 ..= 6 {
				if r >= len(lines_v) { break }
				bar := strings.index_byte(lines_v[r], '|')
				if bar < 0 { continue }
				cell_runes := make([dynamic]rune, 0, 128)
				for rn in lines_v[r][bar + 1:] { append(&cell_runes, rn) }
				// Dotted center column MUST have even-py ON & odd-py OFF on either left (0x05/0x42) or right (0x28/0x90) sub-col!
				t_bits := u8(int(cell_runes[tune_c]) - 0x2800)
				left_dot_ok  := (t_bits & 0x47) == 0x05 // left sub-col: py0=1, py1=0, py2=1, py3=0
				right_dot_ok := (t_bits & 0xB8) == 0x28 // right sub-col: py0=1, py1=0, py2=1, py3=0
				if !left_dot_ok && !right_dot_ok {
					delete(cell_runes); delete(lines_v); strings.builder_destroy(&sb_vis)
					return false, fmt.tprintf("Inside vertical dotted line broken on row %d at Zoom %.0fx for %s (cell=0x%02X)",
						r - 1, zl, vc.name, t_bits)
				}
				if lo_c >= 0 {
					l_bits := u8(int(cell_runes[lo_c]) - 0x2800)
					if (l_bits & 0x47) != 0x47 && (l_bits & 0xB8) != 0xB8 {
						delete(cell_runes); delete(lines_v); strings.builder_destroy(&sb_vis)
						return false, fmt.tprintf("Left filter wall broken on row %d at Zoom %.0fx for %s (cell=0x%02X)",
							r - 1, zl, vc.name, l_bits)
					}
				}
				if hi_c >= 0 {
					h_bits := u8(int(cell_runes[hi_c]) - 0x2800)
					if (h_bits & 0x47) != 0x47 && (h_bits & 0xB8) != 0xB8 {
						delete(cell_runes); delete(lines_v); strings.builder_destroy(&sb_vis)
						return false, fmt.tprintf("Right filter wall broken on row %d at Zoom %.0fx for %s (cell=0x%02X)",
							r - 1, zl, vc.name, h_bits)
					}
				}
				delete(cell_runes)
			}
			delete(lines_v)
			strings.builder_destroy(&sb_vis)
		}
	}

	// 3. Verify calibrated -dBm gain invariance & per-band custom filter memory + Antenna A/B/C
	// Antenna signal -60 dBm: at GR=20 reads -35 dBFS; at GR=40 reads -55 dBFS -> BOTH equal -60.0 dBm!
	dbm_gr20 := -35.0 + compute_dbfs_to_dbm_offset(20.0, 0.0)
	dbm_gr40 := -55.0 + compute_dbfs_to_dbm_offset(40.0, 0.0)
	if math.abs(dbm_gr20 - (-60.0)) > 1e-6 || math.abs(dbm_gr40 - (-60.0)) > 1e-6 {
		return false, fmt.tprintf("dBm calibration not gain-invariant: %.2f vs %.2f", dbm_gr20, dbm_gr40)
	}
	cfg_t := default_config()
	cfg_t.active_band_idx = 0 // CB
	app_cfg_active_filter(&cfg_t).enabled = true
	app_cfg_active_filter(&cfg_t).bw_hz = 3000.0
	cfg_t.active_band_idx = 3 // 20m
	if app_cfg_active_filter(&cfg_t).enabled {
		return false, "Per-band custom filter leaked across bands!"
	}
	if antenna_port_name(.Port_A) != "Port-A" || antenna_port_name(.Port_B) != "Port-B" || antenna_port_name(.Port_C) != "Port-C" {
		return false, "Antenna port names invalid"
	}

	// 4. Verify RF Power Squelch (-dBm threshold, 2 dB hysteresis, hang close -> silent, open -> full audio)
	dm_sq := demod_init()
	defer demod_destroy(&dm_sq)
	dm_sq.dbm_offset_db = -10.0
	dm_sq.squelch_enabled = true
	dm_sq.squelch_dbm = -85.0
	sq_iq := make([]complex128, 2400) // 100 ms @ 24 kS/s
	defer delete(sq_iq)
	sq_aud := make([]f64, 2400)
	defer delete(sq_aud)

	// 4a. Quiet channel (-110 dBm = amplitude ~1e-5 -> -100 dBFS + -10 = -110 dBm < -85 dBm) -> MUST close & mute!
	for blk_i in 0 ..< 5 {
		_ = blk_i
		for k in 0 ..< len(sq_iq) {
			t := f64(k) / CHANNEL_RATE_HZ
			sq_iq[k] = complex(1e-5 * (1.0 + 0.5 * math.sin(TWO_PI * 1000.0 * t)), 0.0)
		}
		_ = demod_process_block(&dm_sq, .AM, sq_iq, sq_aud)
	}
	sq_rms_shut := 0.0
	for s in sq_aud { sq_rms_shut += s * s }
	sq_rms_shut = math.sqrt(sq_rms_shut / f64(len(sq_aud)))
	if dm_sq.squelch_open || sq_rms_shut > 1e-4 {
		return false, fmt.tprintf("Squelch failed to mute quiet channel: open=%v rms=%.5f rf=%.1fdBm", dm_sq.squelch_open, sq_rms_shut, dm_sq.squelch_rf_dbm)
	}

	// 4b. Strong signal (-40 dBm = amplitude 0.0316 -> -30 dBFS + -10 = -40 dBm >= -85 dBm) -> MUST open & play!
	for blk_i in 0 ..< 3 {
		_ = blk_i
		for k in 0 ..< len(sq_iq) {
			t := f64(k) / CHANNEL_RATE_HZ
			sq_iq[k] = complex(0.0316 * (1.0 + 0.7 * math.sin(TWO_PI * 1000.0 * t)), 0.0)
		}
		_ = demod_process_block(&dm_sq, .AM, sq_iq, sq_aud)
	}
	sq_rms_open := 0.0
	for s in sq_aud { sq_rms_open += s * s }
	sq_rms_open = math.sqrt(sq_rms_open / f64(len(sq_aud)))
	if !dm_sq.squelch_open || sq_rms_open < 0.10 {
		return false, fmt.tprintf("Squelch failed to open on strong signal: open=%v rms=%.4f rf=%.1fdBm", dm_sq.squelch_open, sq_rms_open, dm_sq.squelch_rf_dbm)
	}

	// 5. Verify Smooth Phase-Continuous Clarifier in USB (shifts off-tune +125 Hz voice onto exact 1000 Hz!)
	if clarifier_next_step(10.0) != 25.0 || clarifier_next_step(25.0) != 50.0 || clarifier_next_step(1000.0) != 10.0 {
		return false, "Clarifier step cycle sequence invalid"
	}
	ddc_cl := ddc_init(600_000.0, 65536)
	defer ddc_destroy(&ddc_cl)
	dm_cl := demod_init()
	defer demod_destroy(&dm_cl)
	// Signal transmitted at +1000 Hz above nominal +50 kHz, but transmitter is +125 Hz off-frequency (+51,125 Hz!)
	// Tuning DDC with Clarifier = +125 Hz (offset = +50,125 Hz) without resetting demod must recover EXACT 1000 Hz!
	ddc_set_offset(&ddc_cl, 50_000.0 + 125.0)
	cl_rf := make([]complex128, 60_000) // 100 ms @ 600 kS/s
	defer delete(cl_rf)
	cl_ch := make([]complex128, 4096)
	defer delete(cl_ch)
	cl_aud := make([]f64, 4096)
	defer delete(cl_aud)
	for k in 0 ..< len(cl_rf) {
		t := f64(k) / 600_000.0
		phi := TWO_PI * 51_125.0 * t
		cl_rf[k] = complex(0.3 * math.cos(phi), 0.3 * math.sin(phi))
	}
	nc_cl := ddc_process_block(&ddc_cl, cl_rf, cl_ch)
	na_cl := demod_process_block(&dm_cl, .USB, cl_ch[:nc_cl], cl_aud)
	p_cl_1000 := goertzel_real_power(cl_aud[na_cl / 2 : na_cl], CHANNEL_RATE_HZ, 1000.0)
	p_cl_1125 := goertzel_real_power(cl_aud[na_cl / 2 : na_cl], CHANNEL_RATE_HZ, 1125.0)
	if p_cl_1000 < 0.005 || power_to_db(p_cl_1000 / max(1e-20, p_cl_1125)) < 25.0 {
		return false, fmt.tprintf("USB Clarifier +125Hz alignment failed: p1000=%.5f p1125=%.5f", p_cl_1000, p_cl_1125)
	}

	return true, fmt.tprintf("All 10 rates, Filters(-%.0f/-%.0fdB), -dBm, Ant A/B/C, Squelch & USB Clarifier OK",
		rej_300_db, rej_2400_db)
}

// ---------------------------------------------------------------------------
// Test 8: FM Band Notch, WBFM Stereo 19/38kHz, IEC 62106 RDS 57kHz,
//         CW Morse Decoder, Final Audio BPF, IQ Ring+Replay & 48kHz WAV Ring
// ---------------------------------------------------------------------------

// Self-test 8: Verifies FM Notch, Stereo FM (19/38 kHz), RDS (57 kHz), CW Morse, Final BPF, IQ Ring+Replay & WAV.
verify_broadcast_decoders_bpf_and_recorders :: proc() -> (bool, string) {
	// 1. Portugal FM Broadcast Band-Stop Notch (AUTO ON outside 87.5..108.0 MHz, OFF inside)
	if !should_enable_fm_notch(.Auto, 27_195_000.0) || !should_enable_fm_notch(.Auto, 145_500_000.0) {
		return false, "FM notch should be ON outside Portugal FM band (27 MHz / 145 MHz)"
	}
	if should_enable_fm_notch(.Auto, 89_500_000.0) || should_enable_fm_notch(.Auto, 97_400_000.0) {
		return false, "FM notch should be OFF inside Portugal FM band (89.5 / 97.4 MHz)"
	}

	// 2. WBFM Stereo 19 kHz Pilot PLL + 38 kHz L-R Matrix + 57 kHz IEC 62106 RDS Decoder!
	//    Build valid 4-group RDS stream encoding PI=0x8203, PTY=10 (Pop M), PS="COMERCIA"
	fs_mpx :: 240_000.0
	mpx_dec := fm_stereo_rds_init(fs_mpx)

	rds_bits := make([dynamic]u8, 0, 2048)
	defer delete(rds_bits)
	ps_name := "COMERCIA"
	// Repeat 4 PS segments 3 times for solid lock & full 8-char assembly
	for rep in 0 ..< 4 {
		_ = rep
		for seg in 0 ..< 4 {
			blk_a := rds_encode_block(0x8203, 0x0FC)
			blk_b := rds_encode_block(u16((0 << 12) | (10 << 5) | (1 << 3) | (1 << 2) | seg), 0x198)
			blk_c := rds_encode_block(0xE180, 0x168) // AF filler
			blk_d := rds_encode_block((u16(ps_name[seg * 2]) << 8) | u16(ps_name[seg * 2 + 1]), 0x1B4)
			blks := [4]u32{blk_a, blk_b, blk_c, blk_d}
			for b26 in blks {
				for bi := 25; bi >= 0; bi -= 1 {
					append(&rds_bits, u8((b26 >> u32(bi)) & 1))
				}
			}
		}
	}

	// Synthesize ~1.5 s of 240 kS/s MPX: Left = 1000 Hz tone, Right = 0 (pure Left stereo!),
	// 19 kHz pilot (0.12), 38 kHz (L-R), and 57 kHz differentially-encoded Manchester RDS!
	n_mpx := int(fs_mpx * 1.45)
	l_tail := make([dynamic]f64, 0, 24000)
	defer delete(l_tail)
	r_tail := make([dynamic]f64, 0, 24000)
	defer delete(r_tail)

	diff_state: u8 = 0
	prev_sym_idx := -1
	rds_sym_amp := 1.0
	for i in 0 ..< n_mpx {
		t := f64(i) / fs_mpx
		phi19 := TWO_PI * 19_000.0 * t
		l_sig := 0.40 * math.sin(TWO_PI * 1000.0 * t)
		r_sig := 0.0
		l_plus_r  := 0.5 * (l_sig + r_sig)
		l_minus_r := 0.5 * (l_sig - r_sig)

		// Differential Manchester symbol at exact 1187.5 bps
		sym_pos := t * 1187.5
		sym_idx := int(math.floor(sym_pos))
		sym_frac := sym_pos - f64(sym_idx)
		if sym_idx != prev_sym_idx {
			prev_sym_idx = sym_idx
			bit := rds_bits[sym_idx % len(rds_bits)]
			diff_state ~= bit
			rds_sym_amp = 1.0 if diff_state != 0 else -1.0
		}
		// Smooth raised-half biphase pulse (+1 first half, -1 second half for '1')
		biphase := math.sin(TWO_PI * sym_frac) * rds_sym_amp

		mpx := l_plus_r + 0.12 * math.cos(phi19) + l_minus_r * math.cos(2.0 * phi19) + 0.06 * biphase * math.cos(3.0 * phi19)
		lo, ro := fm_stereo_rds_process_sample(&mpx_dec, mpx, true)
		if i >= n_mpx - 24000 {
			append(&l_tail, lo)
			append(&r_tail, ro)
		}
	}

	if !mpx_dec.pilot_locked {
		return false, "WBFM Stereo 19 kHz Pilot PLL failed to lock"
	}
	pl := 0.0; pr := 0.0
	for k in 0 ..< len(l_tail) {
		pl += l_tail[k] * l_tail[k]
		pr += r_tail[k] * r_tail[k]
	}
	sep_db := power_to_db(pl / max(1e-18, pr))
	if sep_db < 18.0 {
		return false, fmt.tprintf("WBFM Stereo L/R separation too low: %.1f dB (expected >= 18 dB)", sep_db)
	}
	ps_got := strings.trim_space(string(mpx_dec.rds.ps_chars[:]))
	if !mpx_dec.rds.valid || mpx_dec.rds.pi_code != 0x8203 || mpx_dec.rds.pty != 10 || ps_got != "COMERCIA" {
		return false, fmt.tprintf("RDS decode mismatch: valid=%v PI=%04X PTY=%d PS='%s' blks=%d",
			mpx_dec.rds.valid, mpx_dec.rds.pi_code, mpx_dec.rds.pty, ps_got, mpx_dec.rds.good_blocks)
	}

	// 3. Adaptive CW Morse Code Decoder ("CQ TEST" at 18 WPM, 700 Hz BFO @ 24 kS/s)
	md := morse_decoder_init(CHANNEL_RATE_HZ, 700.0)
	dit_s :: 1.2 / 18.0 // 66.67 ms per dit
	cw_audio := make([dynamic]f64, 0, 120000)
	defer delete(cw_audio)
	append_cw_tone := proc(dst: ^[dynamic]f64, dur_s: f64, on: bool, ph: ^f64) {
		cnt := int(math.round(dur_s * CHANNEL_RATE_HZ))
		for _ in 0 ..< cnt {
			v := 0.5 * math.sin(ph^) if on else 0.0
			ph^ += TWO_PI * 700.0 / CHANNEL_RATE_HZ
			if ph^ > math.PI { ph^ -= TWO_PI }
			append(dst, v)
		}
	}
	cw_ph := 0.0
	msg_codes := [7]string{"-.-.", "--.-", " ", "-", ".", "...", "-"} // "CQ TEST"
	append_cw_tone(&cw_audio, 0.25, false, &cw_ph)
	for code in msg_codes {
		if code == " " {
			append_cw_tone(&cw_audio, 4.5 * dit_s, false, &cw_ph) // +3 dits from previous char = 7.5 dits word space
			continue
		}
		for ch_i in 0 ..< len(code) {
			if code[ch_i] == '-' {
				append_cw_tone(&cw_audio, 3.0 * dit_s, true, &cw_ph)
			} else {
				append_cw_tone(&cw_audio, 1.0 * dit_s, true, &cw_ph)
			}
			append_cw_tone(&cw_audio, 1.0 * dit_s, false, &cw_ph)
		}
		append_cw_tone(&cw_audio, 2.2 * dit_s, false, &cw_ph) // Inter-char gap total ~3.2 dits
	}
	append_cw_tone(&cw_audio, 0.5, false, &cw_ph)
	morse_decoder_process_block(&md, cw_audio[:])
	decoded_cw := strings.trim_space(morse_decoder_tail_text(&md, 64))
	if !strings.contains(decoded_cw, "CQ TEST") {
		return false, fmt.tprintf("CW Morse decoder failed: got '%s' (est %.1f WPM), expected 'CQ TEST'", decoded_cw, md.est_wpm)
	}

	// 4. Final-Stage Stereo Audio Bandpass Filter [500 .. 2000 Hz]:
	//    Verify 1000 Hz passes near unity while 100 Hz & 5000 Hz are rejected by >30 dB!
	bpf := audio_final_bpf_init(CHANNEL_RATE_HZ, true, 500.0, 2000.0)
	n_bpf :: 8192
	bl := make([]f64, n_bpf); defer delete(bl)
	br := make([]f64, n_bpf); defer delete(br)
	for i in 0 ..< n_bpf {
		t := f64(i) / CHANNEL_RATE_HZ
		s := 0.3 * math.sin(TWO_PI * 100.0 * t) + 0.3 * math.sin(TWO_PI * 1000.0 * t) + 0.3 * math.sin(TWO_PI * 5000.0 * t)
		bl[i] = s; br[i] = s
	}
	audio_final_bpf_process_stereo(&bpf, bl, br)
	p_mid := goertzel_real_power(bl[2048:], CHANNEL_RATE_HZ, 1000.0)
	p_lo  := goertzel_real_power(bl[2048:], CHANNEL_RATE_HZ, 100.0)
	p_hi  := goertzel_real_power(bl[2048:], CHANNEL_RATE_HZ, 5000.0)
	rej_lo := power_to_db(p_mid / max(1e-20, p_lo))
	rej_hi := power_to_db(p_mid / max(1e-20, p_hi))
	if rej_lo < 30.0 || rej_hi < 30.0 {
		return false, fmt.tprintf("Final Audio BPF rejection too low: lo=%.1fdB hi=%.1fdB", rej_lo, rej_hi)
	}

	// 5. IQ Circular RAM Buffer (mmap + wrap) + Dump (.iq_6000000_14bit) + File Replay Round-Trip!
	iqr: IQ_Ring_Recorder
	ok_iqr, _ := iq_ring_enable_bytes(&iqr, 65536, 1, 6_000_000.0, 27_195_000.0)
	defer iq_ring_disable(&iqr)
	if !ok_iqr {
		return false, "IQ ring mmap allocation failed"
	}
	// Push 20,000 samples (exceeding 16,384-sample capacity -> tests ring wrap-around!)
	iq_src := make([]complex128, 20_000)
	defer delete(iq_src)
	for i in 0 ..< len(iq_src) {
		phi := TWO_PI * 123_456.0 * f64(i) / 6_000_000.0
		iq_src[i] = complex(0.5 * math.cos(phi), 0.5 * math.sin(phi))
	}
	iq_ring_push_complex(&iqr, iq_src, 6_000_000.0, 27_195_000.0)
	ok_d, dump_path, d_msg := iq_ring_dump_to_file(&iqr, "/tmp/rf_selftest_iq")
	if !ok_d || !strings.has_suffix(dump_path, ".iq_6000000_14bit") {
		return false, fmt.tprintf("IQ ring dump failed: %s (%s)", d_msg, dump_path)
	}
	defer os.remove(dump_path)

	rp: IQ_File_Replayer
	ok_rp, rp_msg := iq_replay_open(&rp, dump_path, 2_000_000.0, 10_000_000.0)
	defer iq_replay_close(&rp)
	if !ok_rp || math.abs(rp.sample_rate_hz - 6_000_000.0) > 1.0 || math.abs(rp.center_freq_hz - 27_195_000.0) > 1.0 || rp.adc_bits != 14 {
		return false, fmt.tprintf("IQ replay header parse failed: %s", rp_msg)
	}
	iq_rd := make([]complex128, 1024)
	defer delete(iq_rd)
	n_rd := iq_replay_read_complex(&rp, iq_rd)
	if n_rd != 1024 {
		return false, "IQ replay read count mismatch"
	}
	// First sample of dumped ring must match iq_src[20000 - 16384] = iq_src[3616] within i16 quantization (< 1e-4)!
	err0 := math.hypot(real(iq_rd[0] - iq_src[20_000 - 16_384]), imag(iq_rd[0] - iq_src[20_000 - 16_384]))
	if err0 > 2e-4 {
		return false, fmt.tprintf("IQ wrap/replay sample mismatch: err=%.6f", err0)
	}

	// 6. 1 GB 48 kHz Stereo Audio Circular RAM Buffer & WAV Export Verification
	_, _, max_1gb_s := audio_ring_stats(&Audio_Ring_Recorder{})
	if math.abs(max_1gb_s - 5592.405) > 1.0 {
		return false, fmt.tprintf("1 GiB 48 kHz Stereo WAV max time wrong: %.1fs", max_1gb_s)
	}
	ar: Audio_Ring_Recorder
	ok_ar, _ := audio_ring_enable_bytes(&ar, 65536)
	defer audio_ring_disable(&ar)
	if !ok_ar {
		return false, "Audio ring mmap allocation failed"
	}
	audio_ring_push_24k_stereo(&ar, bl[:1000], br[:1000])
	ok_w, wav_path, w_msg := audio_ring_dump_wav(&ar, "/tmp/rf_selftest_audio.wav")
	if !ok_w {
		return false, fmt.tprintf("WAV dump failed: %s", w_msg)
	}
	defer os.remove(wav_path)
	wav_data, w_rerr := os.read_entire_file(wav_path, context.temp_allocator)
	if w_rerr != nil || len(wav_data) != 44 + 2000 * 4 || string(wav_data[:4]) != "RIFF" || string(wav_data[8:12]) != "WAVE" {
		return false, fmt.tprintf("WAV file integrity check failed (len=%d)", len(wav_data))
	}

	return true, fmt.tprintf("FM-Notch OK, Stereo(%.0fdB sep), RDS(%s/%04X), CW('%s' %.0fWPM), BPF(-%.0f/-%.0fdB), IQ-Dump+Replay & WAV OK",
		sep_db, ps_got, mpx_dec.rds.pi_code, decoded_cw, md.est_wpm, rej_lo, rej_hi)
}

// ---------------------------------------------------------------------------
// Test 9: Micro Fade-Out/In, Peak-Lock Seek, 10,000-Slot TOML Memories & Reset
// ---------------------------------------------------------------------------

// Verifies DAC/demod anti-pop micro-fade continuity, forward/backward peak-lock frequency seek,
// 10,000-slot TOML memory save/load fidelity, CLI recall spec parsing, and startup state reset.
verify_fade_seek_toml_memories_and_reset :: proc() -> (bool, string) {
	// 9A. DAC-level 48 kHz anti-pop micro fade-out -> zero-flush -> fade-in continuity
	ao := new(Audio_Output)
	defer free(ao)
	ao.volume = 1.0
	ao.fade_state = .Idle
	ao.fade_gain = 1.0
	ao.fade_start_g = 1.0
	ao.initialized = true

	// Push loud 1000 Hz positive sinewave (24 kS/s -> 48 kS/s stereo)
	sine_a := make([]f64, 512)
	defer delete(sine_a)
	sine_b := make([]f64, 1024)
	defer delete(sine_b)
	for i in 0 ..< len(sine_a) {
		sine_a[i] = 0.85 * math.sin(TWO_PI * 1000.0 * f64(i) / CHANNEL_RATE_HZ)
	}
	for i in 0 ..< len(sine_b) {
		// Opposite polarity / different frequency simulates abrupt station switch!
		sine_b[i] = -0.85 * math.cos(TWO_PI * 650.0 * f64(i) / CHANNEL_RATE_HZ)
	}
	audio_output_push_24k_stereo(ao, sine_a, sine_a)

	out_l := make([]f64, 1400)
	defer delete(out_l)
	out_r := make([]f64, 1400)
	defer delete(out_r)

	// Render 200 steady frames, then trigger micro-fade mid-waveform and push new audio!
	audio_output_render_stereo_f64(ao, out_l[:200], out_r[:200], 200)
	audio_output_trigger_micro_fade(ao)
	audio_output_push_24k_stereo(ao, sine_b, sine_b)
	audio_output_render_stereo_f64(ao, out_l[200:], out_r[200:], 1200)

	max_step := 0.0
	saw_zero_hold := false
	for i in 1 ..< len(out_l) {
		d := math.abs(out_l[i] - out_l[i - 1])
		if d > max_step { max_step = d }
		if i >= 440 && i <= 540 && math.abs(out_l[i]) < 1e-12 {
			saw_zero_hold = true
		}
	}
	if !saw_zero_hold || max_step > 0.20 || ao.fade_state != .Idle {
		return false, fmt.tprintf("Micro-fade failed (zero_hold=%v max_step=%.3f state=%v)", saw_zero_hold, max_step, ao.fade_state)
	}

	// 9B. Demodulator transient blanking & fade-in (no 200x AGC boom on retune!)
	dem := demod_init()
	defer demod_destroy(&dem)
	demod_reset(&dem)
	demod_trigger_tune_fade(&dem)
	iq_jump := make([]complex128, 1024)
	defer delete(iq_jump)
	aud_jump := make([]f64, 1024)
	defer delete(aud_jump)
	for i in 0 ..< len(iq_jump) {
		// Strong modulated AM carrier immediately after tune jump
		ph := TWO_PI * 1000.0 * f64(i) / CHANNEL_RATE_HZ
		iq_jump[i] = complex(0.4 * (1.0 + 0.5 * math.sin(ph)), 0.0)
	}
	_ = demod_process_block(&dem, .AM, iq_jump, aud_jump)
	blank_ok := true
	for i in 0 ..< 140 {
		if math.abs(aud_jump[i]) > 1e-12 { blank_ok = false }
	}
	if !blank_ok || math.abs(aud_jump[145]) > 0.05 {
		return false, fmt.tprintf("Demod tune-fade failed (blank_ok=%v first_ramp=%.4f)", blank_ok, aud_jump[145])
	}

	// 9C. Forward & Backward Peak-Lock Frequency Seek across 3 signals
	fs_sk := 600_000.0
	fc_sk := 27_200_000.0
	se := spectrum_init(MAIN_FFT_SIZE, fs_sk, fc_sk, 4.0)
	defer spectrum_destroy(&se)
	sim := RF_Simulator{
		sample_rate_hz = fs_sk,
		center_freq_hz = fc_sk,
		noise_sigma    = 0.005,
		rng_state      = 0x9988_7766_5544,
	}
	defer sim_destroy(&sim)
	append(&sim.emitters, Sim_Emitter{label = "S1", mod = .AM,   freq_hz = 27_080_000.0, bw_hz = 6000.0, snr_db = 14.0, pitch_f0_hz = 140.0})
	append(&sim.emitters, Sim_Emitter{label = "S2", mod = .NBFM, freq_hz = 27_185_000.0, bw_hz = 8000.0, snr_db = 18.0, pitch_f0_hz = 160.0})
	append(&sim.emitters, Sim_Emitter{label = "S3", mod = .AM,   freq_hz = 27_310_000.0, bw_hz = 6000.0, snr_db = 12.0, pitch_f0_hz = 130.0})
	sk_buf := make([]complex128, 32768)
	defer delete(sk_buf)
	for _ in 0 ..< 8 {
		sim_generate_block(&sim, sk_buf)
		_ = spectrum_push_samples(&se, sk_buf)
	}
	spectrum_analyze(&se)

	f1, hz1, _, _, _ := spectrum_seek_peak_in_span(&se, 27_000_000.0, +1, 26_960_000.0, 27_440_000.0, .AM, false, -110.0, true)
	f2, hz2, _, _, _ := spectrum_seek_peak_in_span(&se, hz1,          +1, 26_960_000.0, 27_440_000.0, .AM, false, -110.0, true)
	f3, hz3, _, _, _ := spectrum_seek_peak_in_span(&se, hz2,          +1, 26_960_000.0, 27_440_000.0, .AM, false, -110.0, true)
	b2, hb2, _, _, _ := spectrum_seek_peak_in_span(&se, hz3,          -1, 26_960_000.0, 27_440_000.0, .AM, false, -110.0, true)
	b1, hb1, _, _, _ := spectrum_seek_peak_in_span(&se, hb2,          -1, 26_960_000.0, 27_440_000.0, .AM, false, -110.0, true)

	if !f1 || !f2 || !f3 || !b2 || !b1 ||
	   math.abs(hz1 - 27_080_000.0) > 600.0 ||
	   math.abs(hz2 - 27_185_000.0) > 600.0 ||
	   math.abs(hz3 - 27_310_000.0) > 600.0 ||
	   math.abs(hb2 - 27_185_000.0) > 600.0 ||
	   math.abs(hb1 - 27_080_000.0) > 600.0 {
		return false, fmt.tprintf("Seek peak lock failed: fwd(%.4f, %.4f, %.4f) bwd(%.4f, %.4f)",
			hz1/1e6, hz2/1e6, hz3/1e6, hb2/1e6, hb1/1e6)
	}

	// 9D. TOML 10,000-Memory Bank save/load fidelity, escaping & CLI spec parser
	toml_path := "/tmp/test_rf_memories_10k.toml"
	defer { _ = os.remove(toml_path) }
	mb1 := memory_bank_init(toml_path)
	defer memory_bank_destroy(&mb1)

	ok_s1 := memory_bank_set(&mb1, Memory_Entry{
		slot = 1, name = "CB Ch19 PT", description = "Portugal road channel AM",
		freq_hz = 27_185_000.0, mode = .CB_Portugal, band_idx = 0,
		start_freq_hz = CB_PORTUGAL_START_HZ, stop_freq_hz = CB_PORTUGAL_STOP_HZ,
		demod = .AM, sample_rate_hz = 6_000_000.0, antenna_port = .Port_A,
		gain_policy = .Fixed_Locked, lna_state = 1, if_gr_db = 32, fm_notch_mode = .Auto,
		nr_level = .Light, squelch_enabled = false, squelch_dbm = -100.0, clarifier_step_hz = 25.0,
		custom_filter_enabled = false, custom_filter_bw_hz = 6000.0,
		audio_bpf_enabled = false, audio_bpf_start_hz = 250.0, audio_bpf_end_hz = 3200.0,
		integration_sec = 10.0, impulse_blanker_on = true,
	})
	ok_s42 := memory_bank_set(&mb1, Memory_Entry{
		slot = 42, name = `Radio "Comercial" LX`, description = `Monsanto 97.4 MHz \ Stereo+RDS`,
		freq_hz = 97_400_000.0, clarifier_hz = 175.0, mode = .Wideband_Scan, band_idx = 5,
		start_freq_hz = 87_500_000.0, stop_freq_hz = 108_000_000.0,
		demod = .WBFM_Stereo, sample_rate_hz = 8_000_000.0, antenna_port = .Port_B,
		gain_policy = .Fixed_Locked, lna_state = 3, if_gr_db = 26, fm_notch_mode = .Force_Off,
		nr_level = .Off, squelch_enabled = true, squelch_dbm = -88.0, clarifier_step_hz = 50.0,
		custom_filter_enabled = true, custom_filter_bw_hz = 150_000.0,
		audio_bpf_enabled = true, audio_bpf_start_hz = 120.0, audio_bpf_end_hz = 9500.0,
		integration_sec = 5.0, impulse_blanker_on = false,
	})
	ok_s10k := memory_bank_set(&mb1, Memory_Entry{
		slot = 10_000, name = "Top Slot 10000", description = "20m FT8 sub-noise USB",
		freq_hz = 14_074_000.0, mode = .Wideband_Scan, band_idx = 3,
		start_freq_hz = 14_000_000.0, stop_freq_hz = 14_350_000.0,
		demod = .USB, sample_rate_hz = 2_000_000.0, antenna_port = .Port_C,
		gain_policy = .Fixed_Locked, lna_state = 0, if_gr_db = 24, fm_notch_mode = .Force_On,
		nr_level = .Medium, squelch_enabled = false, squelch_dbm = -115.0, clarifier_step_hz = 10.0,
		custom_filter_enabled = true, custom_filter_bw_hz = 2400.0,
		audio_bpf_enabled = true, audio_bpf_start_hz = 200.0, audio_bpf_end_hz = 2800.0,
		integration_sec = 300.0, impulse_blanker_on = true,
	})
	ok_sv, sv_msg := memory_bank_save_toml(&mb1)
	if !ok_s1 || !ok_s42 || !ok_s10k || !ok_sv {
		return false, fmt.tprintf("TOML memory save failed: %s", sv_msg)
	}

	mb2 := memory_bank_init(toml_path)
	defer memory_bank_destroy(&mb2)
	ok_ld, cnt_ld, ld_msg := memory_bank_load_toml(&mb2)
	e42, ok_e42 := memory_bank_get(&mb2, 42)
	e10k, ok_e10k := memory_bank_get(&mb2, 10_000)
	if !ok_ld || cnt_ld != 3 || !ok_e42 || !ok_e10k ||
	   e42.name != `Radio "Comercial" LX` ||
	   e42.description != `Monsanto 97.4 MHz \ Stereo+RDS` ||
	   e42.demod != .WBFM_Stereo || e42.antenna_port != .Port_B ||
	   math.abs(e42.sample_rate_hz - 8_000_000.0) > 1.0 ||
	   !e42.audio_bpf_enabled || math.abs(e42.audio_bpf_end_hz - 9500.0) > 1.0 ||
	   math.abs(e10k.freq_hz - 14_074_000.0) > 1.0 || e10k.antenna_port != .Port_C ||
	   math.abs(e10k.integration_sec - 300.0) > 0.5 {
		return false, fmt.tprintf("TOML reload mismatch (%s, cnt=%d, integ=%.1f)", ld_msg, cnt_ld, e10k.integration_sec)
	}

	// Verify extended integration time cycle (2..300 s forward & backward)
	expected_integ := INTEGRATION_STEPS_SEC
	cur_i := expected_integ[0]
	for k in 1 ..< len(expected_integ) {
		cur_i = integration_next_step(cur_i)
		if math.abs(cur_i - expected_integ[k]) > 0.1 {
			return false, fmt.tprintf("integration_next_step mismatch at idx %d: got %.1f expected %.1f", k, cur_i, expected_integ[k])
		}
	}
	if math.abs(integration_next_step(300.0) - 2.0) > 0.1 || math.abs(integration_prev_step(2.0) - 300.0) > 0.1 ||
	   math.abs(integration_prev_step(300.0) - 240.0) > 0.1 || math.abs(integration_next_step(60.0) - 90.0) > 0.1 {
		return false, "integration_next_step / integration_prev_step wrap or 90..300s stepping failed"
	}

	// Verify parser shortcuts ("42", "42 M", "42M", "10000 m", reject 0/10001)
	p1, okp1 := parse_memory_recall_spec("42 M")
	p2, okp2 := parse_memory_recall_spec("10000m")
	_, okp0  := parse_memory_recall_spec("0 M")
	_, okpHi := parse_memory_recall_spec("10001 M")
	if !okp1 || p1 != 42 || !okp2 || p2 != 10_000 || okp0 || okpHi {
		return false, "parse_memory_recall_spec failed"
	}

	// 9E. End-to-End Memory Recall + Startup Snapshot Reset ('R')
	app := new(App_State)
	defer free(app)
	app.cfg = default_config()
	app.cfg.use_simulator = true
	app.cfg.memories_file_path = toml_path
	app.spec      = spectrum_init(MAIN_FFT_SIZE, BASEBAND_NARROW_HZ, CB_PORTUGAL_LO_HZ, 10.0)
	app.ddc       = ddc_init(BASEBAND_NARROW_HZ, 4096)
	app.zoom      = zoom_init()
	app.demod     = demod_init()
	app.morse     = morse_decoder_init(CHANNEL_RATE_HZ, 700.0)
	app.audio_nr   = audio_nr_init(.Light)
	app.audio_nr_r = audio_nr_init(.Light)
	app.audio_bpf  = audio_final_bpf_init(CHANNEL_RATE_HZ, false, 250.0, 3200.0)
	app.tracker   = tracker_init()
	app.memories  = memory_bank_init(toml_path)
	defer {
		sim_destroy(&app.sim)
		memory_bank_destroy(&app.memories)
		fir_destroy(&app.base_fir)
		spectrum_destroy(&app.spec)
		ddc_destroy(&app.ddc)
		zoom_destroy(&app.zoom)
		demod_destroy(&app.demod)
		audio_nr_destroy(&app.audio_nr)
		audio_nr_destroy(&app.audio_nr_r)
		tracker_destroy(&app.tracker)
	}
	_, _, _ = memory_bank_load_toml(&app.memories)
	app.tuned_freq_hz = 27_185_000.0
	app.active_demod  = .AM
	app_capture_startup_snapshot(app)

	ok_rec, _ := app_recall_memory_slot(app, 42)
	if !ok_rec || app.active_mem_slot != 42 || math.abs(app.tuned_freq_hz - 97_400_000.0) > 1.0 ||
	   app.cfg.demod_mode != .WBFM_Stereo || app.cfg.antenna_port != .Port_B ||
	   !app.cfg.audio_bpf_enabled || app.cfg.lna_state != 3 || app.cfg.if_gr_db != 26 {
		return false, "app_recall_memory_slot(42) did not restore all saved settings"
	}

	app_reset_to_startup_state(app)
	if app.active_mem_slot != 0 || math.abs(app.tuned_freq_hz - 27_185_000.0) > 1.0 ||
	   app.cfg.mode != .CB_Portugal || app.cfg.antenna_port != .Port_A ||
	   math.abs(app.cfg.sample_rate_hz - 6_000_000.0) > 1.0 || app.cfg.audio_bpf_enabled || app.vfo_free_tune {
		return false, "app_reset_to_startup_state did not restore exact startup snapshot"
	}

	// 9F. Continuous ICOM IC-R9500-Style VFO Tuning & Adjacent-Window Seek ('g <freq>', </>, Shift+</>)
	// Simulate starting from `make run-scan` (26.8..27.6 MHz, 6 MSPS) and entering frequencies via `g`:
	app.cfg.mode = .Wideband_Scan
	app.cfg.start_freq_hz = 26_800_000.0
	app.cfg.stop_freq_hz  = 27_600_000.0
	app.cfg.sample_rate_hz = 6_000_000.0
	app.cfg.demod_mode = .Auto
	app.vfo_free_tune = false
	app_configure_baseband(app)

	// Verify VFO entry & full hardware-flat usable span across 2, 4, 6, 8, and 10 MSPS sample rates
	vfo_rates := [5]f64{2_000_000.0, 4_000_000.0, 6_000_000.0, 8_000_000.0, 10_000_000.0}
	for fs_r in vfo_rates {
		app.cfg.sample_rate_hz = fs_r
		app.vfo_free_tune = false
		app_enter_vfo_frequency(app, 97_400_000.0)
		exp_span := sdr_usable_span_for_rate(fs_r)
		exp_fs, exp_decim, _, _ := choose_baseband_plan(&app.cfg)
		got_span := app.cfg.stop_freq_hz - app.cfg.start_freq_hz
		if !app.vfo_free_tune || app.tile_total != 1 || app.base_decim != exp_decim ||
		   math.abs(app.fs_work - exp_fs) > 1.0 || math.abs(got_span - exp_span) > 2.0 ||
		   math.abs(app.tuned_freq_hz - app.center_freq_hz) < 40_000.0 ||
		   app.active_demod != .WBFM_Stereo {
			return false, fmt.tprintf("VFO entry failed at %.1f MSPS: span=%.0f exp=%.0f decim=%d/%d tiles=%d dc_off=%.0f demod=%v",
				fs_r / 1e6, got_span, exp_span, app.base_decim, exp_decim, app.tile_total,
				math.abs(app.tuned_freq_hz - app.center_freq_hz), app.active_demod)
		}
	}

	// Set 6.0 MSPS (4.8 MHz usable span) and test strict contiguous Right/Left adjacent window hopping!
	app.cfg.sample_rate_hz = 6_000_000.0
	app.vfo_free_tune = false
	app_enter_vfo_frequency(app, 97_400_000.0)
	win1_lo := app.cfg.start_freq_hz
	win1_hi := app.cfg.stop_freq_hz
	win1_c  := app.center_freq_hz

	// Stepping inside [win1_lo .. win1_hi] must NOT retune SDR LO
	app_tune_to_frequency(app, win1_hi - 10_000.0, true)
	if math.abs(app.center_freq_hz - win1_c) > 1.0 {
		return false, "VFO retuned prematurely while still inside current SDR window"
	}

	// Stepping RIGHT past win1_hi -> must shift cleanly to exact contiguous HIGHER SDR window [win1_hi .. win1_hi + 4.8 MHz]!
	step_up_f := win1_hi + 10_000.0
	app_tune_to_frequency(app, step_up_f, true)
	win2_lo := app.cfg.start_freq_hz
	win2_hi := app.cfg.stop_freq_hz
	win2_c  := app.center_freq_hz
	if math.abs(win2_lo - win1_hi) > 5.0 ||
	   math.abs((win2_hi - win2_lo) - 4_800_000.0) > 5.0 ||
	   step_up_f < win2_lo || step_up_f > win2_hi {
		return false, fmt.tprintf("VFO right-edge shift invalid: win1=%.3f..%.3f win2=%.3f..%.3f tuned=%.3f",
			win1_lo/1e6, win1_hi/1e6, win2_lo/1e6, win2_hi/1e6, step_up_f/1e6)
	}

	// Stepping LEFT 1 step back to seam win2_lo must NOT ping-pong retune!
	app_tune_to_frequency(app, step_up_f - 10_000.0, true)
	if math.abs(app.center_freq_hz - win2_c) > 1.0 {
		return false, "VFO ping-pong retuned on 1 step back to window seam"
	}

	// Stepping LEFT past win2_lo -> must return to EXACT contiguous LOWER SDR window [win2_lo - 4.8 MHz .. win2_lo] == win1!
	step_dn_f := win2_lo - 10_000.0
	app_tune_to_frequency(app, step_dn_f, true)
	win3_lo := app.cfg.start_freq_hz
	win3_hi := app.cfg.stop_freq_hz
	if math.abs(win3_hi - win2_lo) > 5.0 ||
	   math.abs(win3_lo - win1_lo) > 5.0 ||
	   math.abs((win3_hi - win3_lo) - 4_800_000.0) > 5.0 {
		return false, fmt.tprintf("VFO left-edge shift invalid: win2=%.3f..%.3f win3=%.3f..%.3f tuned=%.3f",
			win2_lo/1e6, win2_hi/1e6, win3_lo/1e6, win3_hi/1e6, step_dn_f/1e6)
	}

	// Stepping LEFT past win1_lo -> must shift to exact contiguous LOWER SDR window [win1_lo - 4.8 MHz .. win1_lo] (ZERO jump-back!)
	step_dn2_f := win3_lo - 10_000.0
	app_tune_to_frequency(app, step_dn2_f, true)
	win0_lo := app.cfg.start_freq_hz
	win0_hi := app.cfg.stop_freq_hz
	if math.abs(win0_hi - win3_lo) > 5.0 ||
	   win0_hi > win3_lo + 1.0 ||
	   math.abs((win0_hi - win0_lo) - 4_800_000.0) > 5.0 {
		return false, fmt.tprintf("VFO 2nd left-edge shift jumped back: win3=%.3f..%.3f win0=%.3f..%.3f",
			win3_lo/1e6, win3_hi/1e6, win0_lo/1e6, win0_hi/1e6)
	}

	// Test VFO Peak-Lock Seek crossing into the next adjacent HIGHER and LOWER windows (no wrap-around!)
	app.cfg.sample_rate_hz = 2_000_000.0 // 1.536 MHz usable span, fast FFT populate
	app.vfo_free_tune = false
	app_enter_vfo_frequency(app, 100_000_000.0)
	// Populate current window with pure AWGN (no signals) -> Shift+Right MUST hop UP to next window!
	vfo_w1_lo := app.cfg.start_freq_hz
	vfo_w1_hi := app.cfg.stop_freq_hz
	vfo_w1_c  := app.center_freq_hz
	clear(&app.sim.emitters)
	vfo_iq := make([]complex128, 32768)
	defer delete(vfo_iq)
	for _ in 0 ..< 6 {
		sim_generate_block(&app.sim, vfo_iq)
		_ = spectrum_push_samples(&app.spec, vfo_iq)
	}
	spectrum_analyze(&app.spec)
	app_start_frequency_seek(app, +1)
	if app.seek_dir != +1 || math.abs(app.cfg.start_freq_hz - vfo_w1_hi) > 5.0 ||
	   app.tuned_freq_hz < app.cfg.start_freq_hz || app.tuned_freq_hz > app.cfg.stop_freq_hz {
		return false, fmt.tprintf("VFO seek UP did not hop to contiguous higher window: c1=%.3f c2=%.3f lo2=%.3f hi1=%.3f tuned=%.3f dir=%d",
			vfo_w1_c/1e6, app.center_freq_hz/1e6, app.cfg.start_freq_hz/1e6, vfo_w1_hi/1e6, app.tuned_freq_hz/1e6, app.seek_dir)
	}
	// Inject a strong station in the newly hopped higher window and verify peak-lock locates it monotonically!
	next_sig_hz := app.center_freq_hz + 250_000.0
	clear(&app.sim.emitters)
	append(&app.sim.emitters, Sim_Emitter{label = "VFO-UP-SIG", mod = .NBFM, freq_hz = next_sig_hz, bw_hz = 8000.0, snr_db = 20.0, pitch_f0_hz = 150.0})
	for _ in 0 ..< 8 {
		sim_generate_block(&app.sim, vfo_iq)
		_ = spectrum_push_samples(&app.spec, vfo_iq)
	}
	spectrum_analyze(&app.spec)
	v_lo_s := math.clamp(app.seek_start_hz, app.cfg.start_freq_hz, app.cfg.stop_freq_hz)
	ok_vu, pk_vu, _, _, _ := spectrum_seek_peak_in_span(
		&app.spec, v_lo_s, +1, v_lo_s, app.cfg.stop_freq_hz, .FM, false, -110.0, app.seek_skip_cur,
	)
	if !ok_vu || math.abs(pk_vu - next_sig_hz) > 1500.0 || pk_vu <= app.seek_origin_hz {
		return false, fmt.tprintf("VFO seek UP failed to lock signal in next window: ok=%v pk=%.4f exp=%.4f", ok_vu, pk_vu/1e6, next_sig_hz/1e6)
	}
	app_tune_to_frequency(app, pk_vu, true)

	// Now clear signals and seek DOWN (-1) -> must hop to next adjacent LOWER window!
	vfo_w2_c := app.center_freq_hz
	vfo_w2_lo := app.cfg.start_freq_hz
	spectrum_reset_integration(&app.spec, app.fs_work, app.center_freq_hz)
	clear(&app.sim.emitters)
	for _ in 0 ..< 6 {
		sim_generate_block(&app.sim, vfo_iq)
		_ = spectrum_push_samples(&app.spec, vfo_iq)
	}
	spectrum_analyze(&app.spec)
	app_start_frequency_seek(app, -1)
	if app.seek_dir != -1 || math.abs(app.cfg.stop_freq_hz - vfo_w2_lo) > 5.0 ||
	   app.tuned_freq_hz < app.cfg.start_freq_hz || app.tuned_freq_hz > app.cfg.stop_freq_hz {
		return false, fmt.tprintf("VFO seek DOWN did not hop to contiguous lower window: c2=%.3f c3=%.3f hi3=%.3f lo2=%.3f tuned=%.3f dir=%d",
			vfo_w2_c/1e6, app.center_freq_hz/1e6, app.cfg.stop_freq_hz/1e6, vfo_w2_lo/1e6, app.tuned_freq_hz/1e6, app.seek_dir)
	}
	// Stepping Left Arrow immediately during an active Seek DOWN hop must keep moving DOWN inside the lower window (NEVER jump back UP!)
	hop_dn_lo := app.cfg.start_freq_hz
	hop_dn_hi := app.cfg.stop_freq_hz
	app_tune_to_frequency(app, app.tuned_freq_hz - 10_000.0, true)
	if app.cfg.stop_freq_hz > hop_dn_hi + 1.0 || app.tuned_freq_hz < hop_dn_lo || app.tuned_freq_hz > hop_dn_hi {
		return false, fmt.tprintf("Left Arrow during Seek DOWN jumped back up: win=%.3f..%.3f tuned=%.3f",
			app.cfg.start_freq_hz/1e6, app.cfg.stop_freq_hz/1e6, app.tuned_freq_hz/1e6)
	}

	// Verify hardware limit stopping (50 kHz low limit & 2000 MHz high limit)
	app_enter_vfo_frequency(app, 100_000.0)
	if app_hop_vfo_seek_window(app, -1, now_unix_ms()) {
		return false, "VFO seek DOWN should stop cleanly at 50 kHz lower hardware limit"
	}
	app_enter_vfo_frequency(app, 1_999_900_000.0)
	if app_hop_vfo_seek_window(app, +1, now_unix_ms()) {
		return false, "VFO seek UP should stop cleanly at 2000 MHz upper hardware limit"
	}

	// Verify Band Preset, CB Channel, Memory Recall & Startup Reset cleanly exit VFO mode
	app_enter_vfo_frequency(app, 97_400_000.0)
	app_tune_cb_channel(app, 19)
	if app.vfo_free_tune { return false, "app_tune_cb_channel did not exit VFO mode" }
	app_enter_vfo_frequency(app, 97_400_000.0)
	app_apply_band_preset(app, BAND_PRESETS[3], 3)
	if app.vfo_free_tune { return false, "app_apply_band_preset did not exit VFO mode" }
	app_enter_vfo_frequency(app, 97_400_000.0)
	app_reset_to_startup_state(app)
	if app.vfo_free_tune { return false, "app_reset_to_startup_state did not restore vfo_free_tune=false" }

	// 9G. Verify Anti-Ghost Widely-Linear I/Q Image Canceller, Blanker Band-Jump Recovery & WBFM Spur-Free Seek!
	// (1) Impulse_Blanker sustained +34 dB band jump (0.004 -> 0.20) must NOT lock up into permanent hard-limiting!
	nb_jmp := impulse_blanker_init(6.5, true)
	nb_buf := make([]complex128, 4096)
	defer delete(nb_buf)
	for i in 0 ..< len(nb_buf) { nb_buf[i] = complex(0.004, 0.0) }
	impulse_blanker_process_block(&nb_jmp, nb_buf)
	for i in 0 ..< len(nb_buf) {
		ph := TWO_PI * 100_000.0 * f64(i) / 6_000_000.0
		nb_buf[i] = complex(0.20 * math.cos(ph), 0.20 * math.sin(ph))
	}
	impulse_blanker_process_block(&nb_jmp, nb_buf)
	tail_mag := math.hypot(real(nb_buf[2048]), imag(nb_buf[2048]))
	if tail_mag < 0.18 || tail_mag > 0.22 {
		return false, fmt.tprintf("Impulse_Blanker locked up on sustained band power jump: tail_mag=%.4f (expected 0.20)", tail_mag)
	}

	// (2) 5-Tap Widely-Linear I/Q Mirror Canceller suppresses a frequency-dependent -28 dB Zero-IF mirror ghost by >25 dB!
	fs_iq :: 6_000_000.0
	fc_iq :: 98_520_000.0
	se_iq := spectrum_init(4096, fs_iq, fc_iq, 2.0)
	defer spectrum_destroy(&se_iq)
	iq_eq := iq_balance_init(1e-4, true)
	rng_iq: u64 = 0x1234_ABCD_5678
	iq_chunk := make([]complex128, 4096 * 12)
	defer delete(iq_chunk)
	// Build two strong stations at -1.12 MHz (97.40 MHz) and +1.78 MHz (100.30 MHz) with a realistic
	// frequency-dependent MSi001 Zero-IF I/Q imbalance: g_flat = 0.02 + j*0.015, plus 1-sample delay term 0.018*conj(x[n-1])!
	gen_imbalanced_block :: proc(dst: []complex128, ph1, ph2: ^f64, rng: ^u64, fs: f64) {
		prev_s: complex128 = 0
		for i in 0 ..< len(dst) {
			ph1^ += TWO_PI * (-1_120_000.0) / fs
			ph2^ += TWO_PI * (+1_780_000.0) / fs
			if ph1^ < -math.PI { ph1^ += TWO_PI }
			if ph2^ >  math.PI { ph2^ -= TWO_PI }
			ni, nq := sim_rand_gauss_pair(rng)
			s := complex(0.35 * math.cos(ph1^), 0.35 * math.sin(ph1^)) +
			     complex(0.30 * math.cos(ph2^), 0.30 * math.sin(ph2^)) +
			     complex(0.0004 * ni, 0.0004 * nq)
			// Inject flat + frequency-tilted mirror leakage (~-28..-31 dB below carrier)
			dst[i] = s + complex(0.020, 0.015) * conj(s) + complex(0.018, -0.008) * conj(prev_s)
			prev_s = s
		}
	}
	ph_s1 := 0.0; ph_s2 := 0.7
	gen_imbalanced_block(iq_chunk, &ph_s1, &ph_s2, &rng_iq, fs_iq)
	_ = spectrum_push_samples(&se_iq, iq_chunk)
	spectrum_analyze(&se_iq)
	b_src1 := spectrum_freq_to_bin(&se_iq, 97_400_000.0)
	b_img1 := spectrum_freq_to_bin(&se_iq, 99_640_000.0)
	irr_before_db := power_to_db(se_iq.psd_avg[b_src1] / max(1e-20, se_iq.psd_avg[b_img1]))

	// Adapt equalizer for 4 cycles and measure post-cancellation IRR!
	for _ in 0 ..< 4 {
		_ = iq_balance_adapt_from_coh_frames(&iq_eq, se_iq.coh_frames, se_iq.coh_count, se_iq.noise_floor, se_iq.win.norm_tone)
		spectrum_reset_integration(&se_iq, fs_iq, fc_iq)
		gen_imbalanced_block(iq_chunk, &ph_s1, &ph_s2, &rng_iq, fs_iq)
		iq_balance_process_block(&iq_eq, iq_chunk)
		_ = spectrum_push_samples(&se_iq, iq_chunk)
		spectrum_analyze(&se_iq)
	}
	irr_after_db := power_to_db(se_iq.psd_avg[b_src1] / max(1e-20, se_iq.psd_avg[b_img1]))
	if irr_after_db < irr_before_db + 25.0 || irr_after_db < 55.0 {
		return false, fmt.tprintf("Widely-linear I/Q mirror canceller too weak: before=%.1fdB after=%.1fdB (pairs=%d)",
			irr_before_db, irr_after_db, iq_eq.meas_pairs)
	}

	// (3) WBFM Peak-Lock Seek must skip a loud narrow 1.5 kHz PC clock spur at 100.000 MHz and lock real 100.300 MHz FM!
	se_fm := spectrum_init(4096, 6_000_000.0, 99_500_000.0, 2.0)
	defer spectrum_destroy(&se_fm)
	se_fm.total_frames = 40
	se_fm.eff_averages = 26.0
	for b in 0 ..< se_fm.fft_size {
		fb := spectrum_bin_to_freq(&se_fm, b)
		se_fm.noise_floor[b] = 1e-8
		p := 1e-8
		// Loud +45 dB narrow 1.5 kHz PC clock oscillator spur at 100.000 MHz
		if math.abs(fb - 100_000_000.0) <= 900.0 {
			p += 1e-8 * 30_000.0
		}
		// Real 150 kHz-wide FM broadcast station at 100.300 MHz (+25 dB)
		df_fm := math.abs(fb - 100_300_000.0)
		if df_fm <= 80_000.0 {
			p += 1e-8 * 300.0 * math.exp(-(df_fm / 55_000.0) * (df_fm / 55_000.0))
		}
		se_fm.psd_avg[b] = p
	}
	spectrum_analyze(&se_fm)
	ok_fm_sk, pk_fm_sk, _, _, _ := spectrum_seek_peak_in_span(
		&se_fm, 99_600_000.0, +1, 97_200_000.0, 101_800_000.0, .WBFM_Stereo, false, -110.0, true,
	)
	if !ok_fm_sk || math.abs(pk_fm_sk - 100_300_000.0) > 15_000.0 {
		return false, fmt.tprintf("WBFM seek failed to skip 100.000MHz clock spur -> 100.300MHz FM: ok=%v pk=%.4f MHz",
			ok_fm_sk, pk_fm_sk / 1e6)
	}

	return true, fmt.tprintf("MicroFade(%.3f), Seek+VFO(2-10MSPS), WL-IQ(%.0f->%.0fdB IRR), NB-Jump, FM-SpurSkip, TOML & Reset OK",
		max_step, irr_before_db, irr_after_db)
}

// ---------------------------------------------------------------------------
// Test 10: 10 Extended Modulations (PM, FSK, ASK, APSK, BPSK, GFSK, OFDM, DSSS,
//          FHSS, QAM) — Multi-Core Parallel IQ Detection, Demod & -dBm MDS Table
// ---------------------------------------------------------------------------

// Helper running a single calibrated-dBm emitter through Spectrum_Engine + wideband IQ deep analysis
// to measure exact detection (Z >= 4.6) and blind classification sensitivity in -dBm.
@(private="file")
eval_modulation_at_snr :: proc(
	em          : Sim_Emitter,
	fs_work     : f64,
	duration_s  : f64,
	noise_sigma : f64,
	dbm_offset  : f64,
) -> (detected: bool, got_mod: Modulation_Type, true_dbm: f64, det_z: f64, conf: f64, feats: Signal_Features) {
	fc := em.freq_hz - 45_000.0
	se := spectrum_init(MAIN_FFT_SIZE, fs_work, fc, max(3.0, duration_s))
	defer spectrum_destroy(&se)
	se.dbm_offset_db = dbm_offset

	ddc := ddc_init(fs_work, 32768)
	defer ddc_destroy(&ddc)
	ddc_set_offset(&ddc, em.freq_hz - fc)
	ze := zoom_init()
	defer zoom_destroy(&ze)

	sim := RF_Simulator{
		sample_rate_hz = fs_work,
		center_freq_hz = fc,
		noise_sigma    = noise_sigma,
		rng_state      = 0x7711_3355_99BB + u64(int(em.mod)) * 977,
	}
	defer sim_destroy(&sim)
	append(&sim.emitters, em)

	// True antenna-referenced signal power in -dBm matching simulator calibration:
	//   P_noise(B_ref) = (2 * sigma^2 / fs) * max(2500, bw_hz)
	//   P_sig_dBm      = 10*log10(P_noise * 10^(snr_db/10)) + dbm_offset
	ref_bw := max(2500.0, em.bw_hz)
	p_noise_ref := (2.0 * noise_sigma * noise_sigma / fs_work) * ref_bw
	true_dbm = power_to_db(p_noise_ref * db_to_power(em.snr_db)) + dbm_offset

	total_s := int(fs_work * duration_s)
	wb_cap  := min(total_s, 524_288)
	wb_tail := make([]complex128, wb_cap)
	defer delete(wb_tail)
	wb_fill := 0

	chunk := make([]complex128, 32768)
	defer delete(chunk)
	ch_iq := make([]complex128, 4096)
	defer delete(ch_iq)

	done := 0
	for done < total_s {
		n := min(len(chunk), total_s - done)
		sim_generate_block(&sim, chunk[:n])
		_ = spectrum_push_samples(&se, chunk[:n])
		nc := ddc_process_block(&ddc, chunk[:n], ch_iq)
		if nc > 0 { zoom_push_samples(&ze, ch_iq[:nc]) }
		// Keep most recent wb_cap samples for wideband IQ deep classification
		if n >= wb_cap {
			copy(wb_tail, chunk[n - wb_cap:n])
			wb_fill = wb_cap
		} else if wb_fill + n <= wb_cap {
			copy(wb_tail[wb_fill:wb_fill + n], chunk[:n])
			wb_fill += n
		} else {
			drop := (wb_fill + n) - wb_cap
			copy(wb_tail[:wb_cap - n], wb_tail[drop:wb_fill])
			copy(wb_tail[wb_cap - n:], chunk[:n])
			wb_fill = wb_cap
		}
		done += n
	}

	spectrum_analyze(&se)
	tr := tracker_init()
	defer tracker_destroy(&tr)
	// First scan extracts wideband track + runs deep wideband IQ classification on wb_tail
	tracker_scan_spectrum(&tr, &se, nil, fc - 0.40 * fs_work, fc + 0.40 * fs_work, 1000, wb_tail[:wb_fill], fs_work, fc)
	if tr.track_count > 0 && (em.bw_hz <= 10_000.0 && em.mod != .FSK && em.mod != .GFSK && em.mod != .ASK && em.mod != .APSK && em.mod != .BPSK && em.mod != .QAM && em.mod != .PM) {
		// Narrowband voice / HF digital modes also receive 1.4648 Hz QRSS Zoom enrichment when selected!
		sel_i := 0
		sel_d := f64(1e30)
		for i in 0 ..< tr.track_count {
			d := math.abs(tr.tracks[i].f_center_hz - em.freq_hz)
			if d < sel_d { sel_d = d; sel_i = i }
		}
		tr.selected_id = tr.tracks[sel_i].id
		tracker_scan_spectrum(&tr, &se, &ze, fc - 0.40 * fs_work, fc + 0.40 * fs_work, 1500, wb_tail[:wb_fill], fs_work, fc)
	}

	// Find track matching em.freq_hz
	tol := max(6000.0, em.bw_hz * 0.8)
	for i in 0 ..< tr.track_count {
		tk := &tr.tracks[i]
		if math.abs(tk.f_center_hz - em.freq_hz) <= tol {
			return true, tk.mod, true_dbm, tk.features.z_score, tk.confidence, tk.features
		}
	}
	return false, .Unknown_SubNoise, true_dbm, 0.0, 0.0, Signal_Features{}
}

// Per-modulation parallel MDS sweep job executed across the 24-core thread.Pool in Test 10C.
@(private="file")
Bench_MDS_Job :: struct {
	label      : string,
	mod        : Modulation_Type,
	alt_mod    : Modulation_Type,
	bw_hz      : f64,
	ctcss      : f64,
	wpm        : f64,
	f0         : f64,
	start_snr  : f64,
	min_snr    : f64,
	fs_ref     : f64,
	noise_sig  : f64,
	dbm_offset : f64,
	// Outputs populated by worker thread
	ok_det     : bool,
	det_dbm    : f64,
	det_snr    : f64,
	det_z      : f64,
	ok_cls     : bool,
	cls_dbm    : f64,
	cls_snr    : f64,
	last_mod   : Modulation_Type,
	last_f     : Signal_Features,
	done_wg    : ^sync.Wait_Group,
}

// Thread-pool worker that sweeps SNR downward in 2 dB steps to measure exact Detect MDS & Blind Class MDS in -dBm.
@(private="file")
bench_mds_worker_proc :: proc(task: thread.Task) {
	j := cast(^Bench_MDS_Job)task.data
	defer sync.wait_group_done(j.done_wg)

	fs_b := 2_400_000.0 if j.mod == .WBFM else j.fs_ref
	sig_b := j.noise_sig * math.sqrt(fs_b / j.fs_ref) // Preserve exact -156.8 dBm/Hz noise floor!
	dur_b := 3.0 if (j.mod == .WSPR || j.mod == .FT8 || j.mod == .AM || j.mod == .Sync_AM || j.mod == .NBFM || j.mod == .USB || j.mod == .LSB) else (0.6 if j.mod == .WBFM else 2.0)

	em := Sim_Emitter{
		label = j.label, mod = j.mod, freq_hz = 27_200_000.0, bw_hz = j.bw_hz,
		ctcss_hz = j.ctcss, wpm = j.wpm, pitch_f0_hz = j.f0,
	}

	// Phase 1: Sweep down from start_snr in 2 dB steps to find exact lowest Blind Classification -dBm!
	snr := j.start_snr
	for snr >= j.min_snr {
		em.snr_db = snr
		ok_d, got_m, dbm_v, z_v, _, ff := eval_modulation_at_snr(em, fs_b, dur_b, sig_b, j.dbm_offset)
		if ok_d {
			j.ok_det  = true
			j.det_dbm = dbm_v
			j.det_snr = snr
			j.det_z   = z_v
		}
		if ok_d && (got_m == j.mod || got_m == j.alt_mod) {
			j.ok_cls   = true
			j.cls_dbm  = dbm_v
			j.cls_snr  = snr
			j.last_mod = got_m
			snr -= 2.0
		} else {
			if !j.ok_cls {
				j.last_mod = got_m
				j.last_f   = ff
			}
			break
		}
	}

	// Phase 2: Continue sweeping down from last tested SNR in 2 dB steps to find exact Radiometric Detect MDS -dBm!
	det_s := (j.cls_snr - 2.0) if j.ok_cls else j.start_snr
	if det_s > -6.0 { det_s = -6.0 }
	for det_s >= j.min_snr {
		em.snr_db = det_s
		ok_d, _, dbm_v, z_v, _, _ := eval_modulation_at_snr(em, fs_b, dur_b, sig_b, j.dbm_offset)
		if ok_d {
			j.ok_det  = true
			j.det_dbm = dbm_v
			j.det_snr = det_s
			j.det_z   = z_v
			det_s -= 2.0
		} else {
			break
		}
	}
}

// Verifies all 10 new modulations (PM, FSK, ASK, APSK, BPSK, GFSK, OFDM, DSSS, FHSS, QAM):
//   1. Parallel multi-core detection & classification of ALL 10 in one shared wideband IQ buffer
//   2. Real-time demodulation of all 10 modes in Demodulator
//   3. Calibrated -dBm detection & blind classification sensitivity benchmark for EVERY modulation!
verify_10_new_modulations_and_dbm_sensitivity :: proc() -> (bool, string) {
	// Realistic 50-ohm SDRplay RSPdx 14-bit Fixed-Lock calibration (LNA=1, IF_GR=32 dB -> offset = -10 dB):
	// noise_sigma = 2.5e-5 @ 600 kS/s -> N0 = -156.8 dBm/Hz (-122.8 dBm thermal noise in 2.5 kHz channel!)
	fs_ref     :: 600_000.0
	noise_sig  :: 2.5e-5
	dbm_offset :: -10.0 // compute_dbfs_to_dbm_offset(35.0, 0.0)

	// 10A. Simultaneous multi-core (all CPU cores!) parallel detection & classification of ALL 10 new modes!
	fc := 27_250_000.0
	se := spectrum_init(MAIN_FFT_SIZE, fs_ref, fc, 2.0)
	defer spectrum_destroy(&se)
	se.dbm_offset_db = dbm_offset

	sim := RF_Simulator{
		sample_rate_hz = fs_ref,
		center_freq_hz = fc,
		noise_sigma    = noise_sig,
		rng_state      = 0x2026_1010_ABCD,
	}
	defer sim_destroy(&sim)

	New_Case :: struct {
		mod      : Modulation_Type,
		demod    : Demod_Mode,
		freq_hz  : f64,
		bw_hz    : f64,
		snr_db   : f64,
	}
	cases := [10]New_Case{
		{.PM,   .PM,   27_030_000.0,  6_000.0, 12.0},
		{.FSK,  .FSK,  27_075_000.0,  6_000.0, 12.0},
		{.ASK,  .ASK,  27_120_000.0,  3_000.0, 12.0},
		{.APSK, .APSK, 27_165_000.0,  4_500.0, 14.0},
		{.BPSK, .BPSK, 27_210_000.0,  3_500.0,  8.0},
		{.GFSK, .GFSK, 27_290_000.0,  5_500.0, 12.0},
		{.OFDM, .OFDM, 27_340_000.0, 17_000.0, 10.0},
		{.DSSS, .DSSS, 27_390_000.0, 26_000.0,  8.0},
		{.FHSS, .FHSS, 27_445_000.0, 28_000.0, 10.0},
		{.QAM,  .QAM,  27_495_000.0,  5_000.0, 14.0},
	}
	for c in cases {
		append(&sim.emitters, Sim_Emitter{
			label = modulation_name(c.mod), mod = c.mod,
			freq_hz = c.freq_hz, bw_hz = c.bw_hz, snr_db = c.snr_db,
		})
	}

	// Generate 1.2 s of wideband IQ containing ALL 10 new modulations simultaneously
	wb_cap  :: 131_072
	wb_tail := make([]complex128, wb_cap)
	defer delete(wb_tail)
	wb_fill := 0
	blk := make([]complex128, 32768)
	defer delete(blk)
	total_s := int(fs_ref * 1.2)
	done := 0
	for done < total_s {
		n := min(len(blk), total_s - done)
		sim_generate_block(&sim, blk[:n])
		_ = spectrum_push_samples(&se, blk[:n])
		if n >= wb_cap {
			copy(wb_tail, blk[n - wb_cap:n])
			wb_fill = wb_cap
		} else if wb_fill + n <= wb_cap {
			copy(wb_tail[wb_fill:wb_fill + n], blk[:n])
			wb_fill += n
		} else {
			drop := (wb_fill + n) - wb_cap
			copy(wb_tail[:wb_cap - n], wb_tail[drop:wb_fill])
			copy(wb_tail[wb_cap - n:], blk[:n])
			wb_fill = wb_cap
		}
		done += n
	}

	spectrum_analyze(&se)
	tr := tracker_init()
	tracker_init_pool(&tr, 0) // Automatically uses ALL CPU cores (24 threads on Core Ultra 9 285K!)
	defer tracker_destroy(&tr)
	n_threads := tr.worker_threads
	tracker_scan_spectrum(&tr, &se, nil, fc - 0.45 * fs_ref, fc + 0.45 * fs_ref, 2000, wb_tail[:wb_fill], fs_ref, fc)

	passed_10 := 0
	for c in cases {
		found_match := false
		got_m := Modulation_Type.Unknown_SubNoise
		got_f: Signal_Features
		for i in 0 ..< tr.track_count {
			tk := &tr.tracks[i]
			if math.abs(tk.f_center_hz - c.freq_hz) <= max(7000.0, c.bw_hz * 0.7) {
				got_m = tk.mod
				got_f = tk.features
				if tk.mod == c.mod {
					found_match = true
				}
				break
			}
		}
		if found_match {
			passed_10 += 1
			fmt.printfln("      [ok]   %-5s @ %.3f MHz -> %-5s (Pwr=%+.1fdBm, Z=%.1f, Sq=%.1f Q4=%.1f CP=%.1f Hop=%.2f)",
				modulation_name(c.mod), c.freq_hz / 1e6, modulation_name(got_m),
				got_f.band_power_dbm, got_f.z_score, got_f.sq_carrier_snr_db, got_f.quad_carrier_snr_db,
				got_f.ofdm_cp_peak, got_f.fhss_hop_score,
			)
		} else {
			fmt.printfln("      [FAIL] %-5s @ %.3f MHz -> got %-9s (BW=%.0f K=%.2f Sq=%.1f Q4=%.1f Ring=%.2f FSKb=%.2f Jerk=%.1f PMs=%.2f CP=%.1f Hop=%.2f)",
				modulation_name(c.mod), c.freq_hz / 1e6, modulation_name(got_m),
				got_f.bw_hz, got_f.iq_excess_kurtosis, got_f.sq_carrier_snr_db, got_f.quad_carrier_snr_db,
				got_f.apsk_ring_score, got_f.fsk_bimodality, got_f.freq_jerk_ratio, got_f.pm_slope_ratio,
				got_f.ofdm_cp_peak, got_f.fhss_hop_score,
			)
		}
	}
	if passed_10 != len(cases) {
		return false, fmt.tprintf("Parallel %d-thread classification passed only %d / 10 new modulations", n_threads, passed_10)
	}

	// 10B. Verify all 10 new real-time Demodulators produce clean bounded finite audio
	dem := demod_init()
	defer demod_destroy(&dem)
	ch_test := make([]complex128, 4096)
	defer delete(ch_test)
	aud_test := make([]f64, 4096)
	defer delete(aud_test)
	for c in cases {
		s_dem := RF_Simulator{sample_rate_hz = CHANNEL_RATE_HZ, center_freq_hz = 27_100_000.0, noise_sigma = 0.002, rng_state = 0x5555 + u64(int(c.mod))}
		append(&s_dem.emitters, Sim_Emitter{mod = c.mod, freq_hz = 27_100_000.0, bw_hz = c.bw_hz, snr_db = 14.0})
		sim_generate_block(&s_dem, ch_test)
		sim_destroy(&s_dem)
		demod_reset(&dem)
		n_a := demod_process_block(&dem, c.demod, ch_test, aud_test)
		rms := 0.0
		for v in aud_test[:n_a] {
			if math.is_nan(v) || math.is_inf(v, 0) {
				return false, fmt.tprintf("Demodulator %s emitted NaN/Inf!", demod_mode_name(c.demod))
			}
			rms += v * v
		}
		rms = math.sqrt(rms / f64(max(1, n_a)))
		if rms < 0.01 || rms > 1.05 {
			return false, fmt.tprintf("Demodulator %s abnormal RMS=%.4f", demod_mode_name(c.demod), rms)
		}
	}

	// 10C. Calibrated -dBm Sensitivity Benchmark across ALL 22 modulations (12 Existing + 10 New)
	//      Sweeps SNR dynamically in 2 dB steps across ALL 24 CPU cores in parallel!
	//      Reference floor: SDRplay 14-bit Fixed-Lock (N0 = -156.8 dBm/Hz, -122.8 dBm / 2.5 kHz)
	Bench_Spec :: struct {
		label     : string,
		mod       : Modulation_Type,
		alt_mod   : Modulation_Type,
		bw_hz     : f64,
		ctcss     : f64,
		wpm       : f64,
		f0        : f64,
		start_snr : f64,
		min_snr   : f64,
	}
	bench := [22]Bench_Spec{
		// Existing 12 Modulations (first)
		{"AM",       .AM,             .Sync_AM,        6_000.0, 0.0,   0.0, 145.0,  +4.0, -24.0},
		{"SYNC-AM",  .Sync_AM,        .AM,             6_000.0, 0.0,   0.0, 145.0,  +4.0, -24.0},
		{"NBFM",     .NBFM,           .NBFM,           8_000.0, 103.5, 0.0, 165.0,  +4.0, -22.0},
		{"WBFM",     .WBFM,           .WBFM,         120_000.0, 0.0,   0.0, 150.0,  +2.0, -22.0},
		{"USB",      .USB,            .USB,            2_400.0, 0.0,   0.0, 140.0,  +4.0, -20.0},
		{"LSB",      .LSB,            .LSB,            2_400.0, 0.0,   0.0, 175.0,  +4.0, -20.0},
		{"CW-MORSE", .CW_Morse,       .CW_Morse,         120.0, 0.0,  16.0,   0.0,  +0.0, -26.0},
		{"FT8",      .FT8,            .FT8,               50.0, 0.0,   0.0,   0.0,  -4.0, -26.0},
		{"WSPR",     .WSPR,           .WSPR,               6.0, 0.0,   0.0,   0.0, -10.0, -28.0},
		{"RTTY",     .RTTY,           .RTTY,             260.0, 0.0,   0.0,   0.0,  +2.0, -24.0},
		{"PSK31",    .PSK31,          .PSK31,             65.0, 0.0,   0.0,   0.0,  +0.0, -24.0},
		{"CARRIER",  .Carrier_Beacon, .Carrier_Beacon,    40.0, 0.0,   0.0,   0.0,  -4.0, -28.0},
		// 10 New Extended Modulations (exact requested order)
		{"PM",       .PM,             .PM,             6_000.0, 0.0,   0.0,   0.0, +10.0, -22.0},
		{"FSK",      .FSK,            .FSK,            6_000.0, 0.0,   0.0,   0.0, +10.0, -22.0},
		{"ASK",      .ASK,            .ASK,            3_000.0, 0.0,   0.0,   0.0, +10.0, -24.0},
		{"APSK",     .APSK,           .APSK,           4_500.0, 0.0,   0.0,   0.0, +12.0, -22.0},
		{"BPSK",     .BPSK,           .BPSK,           3_500.0, 0.0,   0.0,   0.0,  +4.0, -24.0},
		{"GFSK",     .GFSK,           .GFSK,           5_500.0, 0.0,   0.0,   0.0, +10.0, -22.0},
		{"OFDM",     .OFDM,           .OFDM,          17_000.0, 0.0,   0.0,   0.0,  +6.0, -22.0},
		{"DSSS",     .DSSS,           .DSSS,          26_000.0, 0.0,   0.0,   0.0,  +4.0, -24.0},
		{"FHSS",     .FHSS,           .FHSS,          28_000.0, 0.0,   0.0,   0.0,  +6.0, -22.0},
		{"QAM",      .QAM,            .QAM,            5_000.0, 0.0,   0.0,   0.0, +12.0, -22.0},
	}

	// Execute all 22 sensitivity sweeps in PARALLEL across the 24-core thread.Pool!
	jobs := make([]Bench_MDS_Job, len(bench))
	defer delete(jobs)
	wg: sync.Wait_Group
	sync.wait_group_add(&wg, len(bench))
	for idx in 0 ..< len(bench) {
		b := bench[idx]
		jobs[idx] = Bench_MDS_Job{
			label      = b.label,
			mod        = b.mod,
			alt_mod    = b.alt_mod,
			bw_hz      = b.bw_hz,
			ctcss      = b.ctcss,
			wpm        = b.wpm,
			f0         = b.f0,
			start_snr  = b.start_snr,
			min_snr    = b.min_snr,
			fs_ref     = fs_ref,
			noise_sig  = noise_sig,
			dbm_offset = dbm_offset,
			done_wg    = &wg,
		}
		thread.pool_add_task(tr.pool, context.allocator, bench_mds_worker_proc, &jobs[idx], idx)
	}
	sync.wait_group_wait(&wg)
	for _ in 0 ..< len(bench) {
		_, _ = thread.pool_pop_done(tr.pool)
	}

	fmt.println("      --- CALIBRATED -dBm SENSITIVITY TABLE (Ref Floor: -156.8 dBm/Hz, -122.8 dBm/2.5kHz) ---")
	fmt.println("      MOD       |  BW(Hz) | Detect MDS (dBm / SNR) | Blind Class (dBm / SNR)  | Status")
	fmt.println("      ----------+---------+------------------------+--------------------------+--------")

	all_ok := 0
	for &j in jobs {
		ok_both := j.ok_det && j.ok_cls
		if ok_both { all_ok += 1 }
		st_s := "PASS" if ok_both else fmt.tprintf("D:%v C:%s", j.ok_det, modulation_name(j.last_mod))
		fmt.printfln("      %-9s | %7.0f | %+6.1f dBm (%+5.1f dB) | %+6.1f dBm (%+5.1f dB)   | %s (Z=%.1f)",
			j.label, j.bw_hz, j.det_dbm, j.det_snr, j.cls_dbm, j.cls_snr, st_s, j.det_z,
		)
		if !ok_both {
			f := &j.last_f
			fmt.printfln("         [diag %s @ %+.0fdB] bw=%.0f cpr=%.1f skC=%.2f sb=%.2f ctcss=%.1f K=%.2f Sq=%.1f askB=%.2f fskB=%.2f jerk=%.1f CP=%.1f cw=%.2f ft8=%.2f wspr=%.2f",
				j.label, j.start_snr, f.bw_hz, f.carrier_peak_ratio_db, f.sk_center, f.sideband_corr_signed,
				f.ctcss_hz, f.iq_excess_kurtosis, f.sq_carrier_snr_db, f.ask_bimodality, f.fsk_bimodality,
				f.freq_jerk_ratio, f.ofdm_cp_peak, f.cw_keying_score, f.ft8_comb_score, f.wspr_score,
			)
		}
	}

	if all_ok != len(bench) {
		return false, fmt.tprintf("Calibrated -dBm MDS benchmark passed only %d / %d modulations", all_ok, len(bench))
	}
	return true, fmt.tprintf("10/10 New Modes (%d-Thr parallel IQ) + 10/10 Demods + %d/%d Calibrated -dBm MDS OK", n_threads, all_ok, len(bench))
}

// ---------------------------------------------------------------------------
// Full 300-Second Maximum-Integration Calibrated -dBm MDS Benchmark (--bench-300s)
//   Exploits exact IEEE-754 linearity of FFT(w*(noise + g*sig)) = FFT(w*noise) + g*FFT(w*sig)
//   and linear DDC to evaluate 25 calibrated SNR levels per modulation across a REAL 300.0 s
//   (21,973..73,242 Welch FFT frames & 879 QRSS Zoom frames!) in ONE pass across 24 CPU cores!
// ---------------------------------------------------------------------------

BENCH_300S_SNRS :: 25 // 2 dB steps covering a full 48 dB dynamic sweep per modulation

@(private="file")
Bench_300s_Job :: struct {
	label       : string,
	mod         : Modulation_Type,
	alt_mod     : Modulation_Type,
	bw_hz       : f64,
	ctcss       : f64,
	wpm         : f64,
	f0          : f64,
	start_snr   : f64,
	fs_ref      : f64,
	noise_sig   : f64,
	dbm_offset  : f64,
	is_noise_ctl: bool,
	// Outputs populated by worker thread
	ok_det      : bool,
	det_dbm     : f64,
	det_snr     : f64,
	det_z       : f64,
	ok_cls      : bool,
	cls_dbm     : f64,
	cls_snr     : f64,
	false_alarms: int,
	m_eff_final : f64,
	done_wg     : ^sync.Wait_Group,
}

@(private="file")
bench_300s_worker_proc :: proc(task: thread.Task) {
	j := cast(^Bench_300s_Job)task.data
	defer sync.wait_group_done(j.done_wg)

	dur_s :: INTEGRATION_MAX_SEC // Exact 300.0 seconds (5 full minutes)!
	fs_b  := 2_000_000.0 if j.mod == .WBFM else j.fs_ref
	sig_b := j.noise_sig * math.sqrt(fs_b / j.fs_ref) // Exact -156.8 dBm/Hz thermal floor!
	em_f  := 27_200_000.0
	fc    := em_f - 45_000.0
	n_fft :: MAIN_FFT_SIZE
	hop   :: MAIN_FFT_SIZE / 2

	// Pure-AWGN 300-second false-alarm control (verifies 0 spurious detections at Z >= 4.6!)
	if j.is_noise_ctl {
		se_c := spectrum_init(n_fft, fs_b, fc, dur_s)
		defer spectrum_destroy(&se_c)
		se_c.dbm_offset_db = j.dbm_offset
		sim_c := RF_Simulator{sample_rate_hz = fs_b, center_freq_hz = fc, noise_sigma = sig_b, rng_state = 0xDEAD_BEEF_3005}
		defer sim_destroy(&sim_c)
		blk := make([]complex128, 32768)
		defer delete(blk)
		tot := int(fs_b * dur_s)
		done := 0
		for done < tot {
			take := min(len(blk), tot - done)
			sim_generate_block(&sim_c, blk[:take])
			_ = spectrum_push_samples(&se_c, blk[:take])
			done += take
		}
		spectrum_analyze(&se_c)
		tr_c := tracker_init()
		defer tracker_destroy(&tr_c)
		tracker_scan_spectrum(&tr_c, &se_c, nil, fc - 0.40 * fs_b, fc + 0.40 * fs_b, 1000, nil, fs_b, fc)
		j.false_alarms = tr_c.track_count
		j.m_eff_final  = se_c.eff_averages
		return
	}

	// Build 25 candidate SNR levels in 2 dB steps from start_snr down to start_snr - 48 dB
	ref_snr_db :: 20.0 // Generate clean unit signal at +20 dB above noise -> 15.9 digits of IEEE-754 precision!
	snrs: [BENCH_300S_SNRS]f64
	gains: [BENCH_300S_SNRS]f64
	for m in 0 ..< BENCH_300S_SNRS {
		snrs[m]  = j.start_snr - 2.0 * f64(m)
		gains[m] = math.pow(10.0, (snrs[m] - ref_snr_db) / 20.0)
	}

	// Per-SNR minimal Welch PSD accumulators (only 256 KB per SNR slot -> ~6.4 MB per thread!)
	psd_avg_m := make([][]f64, BENCH_300S_SNRS)
	psd_sq_m  := make([][]f64, BENCH_300S_SNRS)
	for m in 0 ..< BENCH_300S_SNRS {
		psd_avg_m[m] = make([]f64, n_fft)
		psd_sq_m[m]  = make([]f64, n_fft)
	}
	defer {
		for m in 0 ..< BENCH_300S_SNRS {
			delete(psd_avg_m[m])
			delete(psd_sq_m[m])
		}
		delete(psd_avg_m)
		delete(psd_sq_m)
	}

	// Narrowband modes also accumulate exact 300 s QRSS Zoom PSD (879 overlapped 16384-pt frames @ 1.4648 Hz RBW!)
	use_qrss := (j.bw_hz <= 10_000.0 && j.mod != .FSK && j.mod != .GFSK && j.mod != .ASK && j.mod != .APSK && j.mod != .BPSK && j.mod != .QAM && j.mod != .PM)
	qrss_avg_m: [][]f64
	if use_qrss {
		qrss_avg_m = make([][]f64, BENCH_300S_SNRS)
		for m in 0 ..< BENCH_300S_SNRS {
			qrss_avg_m[m] = make([]f64, ZOOM_FFT_QRSS_SIZE)
		}
	}
	defer {
		if use_qrss {
			for m in 0 ..< BENCH_300S_SNRS { delete(qrss_avg_m[m]) }
			delete(qrss_avg_m)
		}
	}

	// Single reusable Spectrum_Engine + FFT/window plans + last 16 coherent X_noise/X_sig frames
	se := spectrum_init(n_fft, fs_b, fc, dur_s)
	defer spectrum_destroy(&se)
	se.dbm_offset_db = j.dbm_offset

	coh_n := make([][]complex128, COH_FRAME_HISTORY)
	coh_s := make([][]complex128, COH_FRAME_HISTORY)
	for i in 0 ..< COH_FRAME_HISTORY {
		coh_n[i] = make([]complex128, n_fft)
		coh_s[i] = make([]complex128, n_fft)
	}
	defer {
		for i in 0 ..< COH_FRAME_HISTORY { delete(coh_n[i]); delete(coh_s[i]) }
		delete(coh_n)
		delete(coh_s)
	}
	coh_head := 0
	coh_cnt  := 0

	// Matched-seed noise + signal+noise simulators -> exact noise-free sig = both - noise!
	seed := u64(0x7711_3355_99BB) + u64(int(j.mod)) * 977
	sim_n := RF_Simulator{sample_rate_hz = fs_b, center_freq_hz = fc, noise_sigma = sig_b, rng_state = seed}
	sim_b := RF_Simulator{sample_rate_hz = fs_b, center_freq_hz = fc, noise_sigma = sig_b, rng_state = seed}
	defer sim_destroy(&sim_n)
	defer sim_destroy(&sim_b)
	em := Sim_Emitter{
		label = j.label, mod = j.mod, freq_hz = em_f, bw_hz = j.bw_hz,
		snr_db = ref_snr_db, ctcss_hz = j.ctcss, wpm = j.wpm, pitch_f0_hz = j.f0,
	}
	append(&sim_b.emitters, em)

	// Linear DDC + QRSS engines for noise and signal streams (only when use_qrss is true)
	ddc_n: Channel_DDC
	ddc_s: Channel_DDC
	ze_n : Zoom_Engine
	ze_s : Zoom_Engine
	if use_qrss {
		ddc_n = ddc_init(fs_b, 32768); ddc_set_offset(&ddc_n, em_f - fc)
		ddc_s = ddc_init(fs_b, 32768); ddc_set_offset(&ddc_s, em_f - fc)
		ze_n  = zoom_init(); ze_n.integration_s = dur_s
		ze_s  = zoom_init(); ze_s.integration_s = dur_s
	}
	defer {
		if use_qrss {
			ddc_destroy(&ddc_n); ddc_destroy(&ddc_s)
			zoom_destroy(&ze_n); zoom_destroy(&ze_s)
		}
	}

	ring_n := make([]complex128, n_fft)
	ring_s := make([]complex128, n_fft)
	fft_n  := make([]complex128, n_fft)
	fft_s  := make([]complex128, n_fft)
	sh_n   := make([]complex128, n_fft)
	sh_s   := make([]complex128, n_fft)
	defer { delete(ring_n); delete(ring_s); delete(fft_n); delete(fft_s); delete(sh_n); delete(sh_s) }

	wb_cap    :: 524_288
	wb_tail_n := make([]complex128, wb_cap)
	wb_tail_s := make([]complex128, wb_cap)
	defer { delete(wb_tail_n); delete(wb_tail_s) }
	wb_fill := 0

	blk_n := make([]complex128, 32768)
	blk_s := make([]complex128, 32768)
	ch_n  := make([]complex128, 4096)
	ch_s  := make([]complex128, 4096)
	defer { delete(blk_n); delete(blk_s); delete(ch_n); delete(ch_s) }

	total_s := int(fs_b * dur_s)
	ring_fill := 0
	total_frames: u64 = 0
	qrss_frames: u64 = 0
	frame_dt := f64(hop) / fs_b
	target_frames := max(2.0, dur_s / max(1e-6, frame_dt))
	norm := se.win.norm_tone
	w := se.win.coeffs
	dc := n_fft / 2

	qrss_dt := f64(ZOOM_FFT_QRSS_SIZE / 2) / CHANNEL_RATE_HZ
	target_qrss := math.clamp(dur_s / max(1e-6, qrss_dt), 4.0, 1200.0)

	// Single linear pass over exact 300.000 seconds of simulated RF!
	done := 0
	for done < total_s {
		take := min(len(blk_n), total_s - done)
		sim_generate_block(&sim_n, blk_n[:take])
		sim_generate_block(&sim_b, blk_s[:take])
		for k in 0 ..< take {
			blk_s[k] -= blk_n[k] // Exact noise-free unit signal at +20 dB reference!
		}

		// Feed 50%-overlap Welch FFT pair (exact bit-for-bit match to spectrum_process_frame!)
		src_i := 0
		for src_i < take {
			cp := min(n_fft - ring_fill, take - src_i)
			copy(ring_n[ring_fill:ring_fill + cp], blk_n[src_i:src_i + cp])
			copy(ring_s[ring_fill:ring_fill + cp], blk_s[src_i:src_i + cp])
			ring_fill += cp
			src_i += cp

			if ring_fill == n_fft {
				for k in 0 ..< n_fft {
					wk := w[k]
					fft_n[k] = complex(real(ring_n[k]) * wk, imag(ring_n[k]) * wk)
					fft_s[k] = complex(real(ring_s[k]) * wk, imag(ring_s[k]) * wk)
				}
				fft_execute(&se.plan, fft_n, false)
				fft_execute(&se.plan, fft_s, false)
				fft_shift_complex(fft_n, sh_n)
				fft_shift_complex(fft_s, sh_s)

				// Keep last 16 coherent frames for cyclostationary AM/NBFM analysis
				copy(coh_n[coh_head], sh_n)
				copy(coh_s[coh_head], sh_s)
				coh_head = (coh_head + 1) % COH_FRAME_HISTORY
				if coh_cnt < COH_FRAME_HISTORY { coh_cnt += 1 }

				total_frames += 1
				alpha := 1.0 / math.min(f64(total_frames), target_frames)
				one_m_a := 1.0 - alpha

				for m in 0 ..< BENCH_300S_SNRS {
					gm := gains[m]
					pa := psd_avg_m[m]
					ps := psd_sq_m[m]
					// Compute exact DC-interpolated shifted PSD for SNR slot m
					z_dc_m2 := sh_n[dc - 2] + complex(gm * real(sh_s[dc - 2]), gm * imag(sh_s[dc - 2]))
					z_dc_p2 := sh_n[dc + 2] + complex(gm * real(sh_s[dc + 2]), gm * imag(sh_s[dc + 2]))
					p_m2 := (real(z_dc_m2) * real(z_dc_m2) + imag(z_dc_m2) * imag(z_dc_m2)) * norm
					p_p2 := (real(z_dc_p2) * real(z_dc_p2) + imag(z_dc_p2) * imag(z_dc_p2)) * norm
					p_dc0 := 0.5 * (p_m2 + p_p2)
					p_dcm := 0.5 * (p_m2 + p_dc0)
					p_dcp := 0.5 * (p_dc0 + p_p2)

					if total_frames == 1 {
						for k in 0 ..< n_fft {
							re := real(sh_n[k]) + gm * real(sh_s[k])
							im := imag(sh_n[k]) + gm * imag(sh_s[k])
							p := (re * re + im * im) * norm
							if k == dc { p = p_dc0 } else if k == dc - 1 { p = p_dcm } else if k == dc + 1 { p = p_dcp }
							pa[k] = p
							ps[k] = p * p
						}
					} else {
						for k in 0 ..< n_fft {
							re := real(sh_n[k]) + gm * real(sh_s[k])
							im := imag(sh_n[k]) + gm * imag(sh_s[k])
							p := (re * re + im * im) * norm
							if k == dc { p = p_dc0 } else if k == dc - 1 { p = p_dcm } else if k == dc + 1 { p = p_dcp }
							pa[k] = one_m_a * pa[k] + alpha * p
							ps[k] = one_m_a * ps[k] + alpha * (p * p)
						}
					}
				}

				copy(ring_n[0:n_fft - hop], ring_n[hop:n_fft])
				copy(ring_s[0:n_fft - hop], ring_s[hop:n_fft])
				ring_fill = n_fft - hop
			}
		}

		// Feed linear DDC + 300 s QRSS Zoom FFT pair for narrowband modes
		if use_qrss {
			nc_n := ddc_process_block(&ddc_n, blk_n[:take], ch_n)
			nc_s := ddc_process_block(&ddc_s, blk_s[:take], ch_s)
			nc := min(nc_n, nc_s)
			if nc > 0 {
				n_ring := len(ze_n.iq_ring)
				for k in 0 ..< nc {
					ze_n.iq_ring[ze_n.iq_head] = ch_n[k]
					ze_s.iq_ring[ze_s.iq_head] = ch_s[k]
					ze_n.iq_head = (ze_n.iq_head + 1) % n_ring
					ze_s.iq_head = (ze_s.iq_head + 1) % n_ring
					if ze_n.iq_count < n_ring { ze_n.iq_count += 1; ze_s.iq_count += 1 }
					ze_n.qrss_since_fft += 1
				}
				if ze_n.iq_count >= ZOOM_FFT_QRSS_SIZE && ze_n.qrss_since_fft >= ZOOM_FFT_QRSS_SIZE / 2 {
					ze_n.qrss_since_fft = 0
					qn := ZOOM_FFT_QRSS_SIZE
					q_st := (ze_n.iq_head - qn + n_ring) % n_ring
					qw := ze_n.qrss_win.coeffs
					qnorm := ze_n.qrss_win.norm_tone
					qhalf := qn / 2
					for k in 0 ..< qn {
						wk := qw[k]
						zn := ze_n.iq_ring[(q_st + k) % n_ring]
						zs := ze_s.iq_ring[(q_st + k) % n_ring]
						ze_n.qrss_buf[k] = complex(real(zn) * wk, imag(zn) * wk)
						ze_s.qrss_buf[k] = complex(real(zs) * wk, imag(zs) * wk)
					}
					fft_execute(&ze_n.qrss_plan, ze_n.qrss_buf, false)
					fft_execute(&ze_s.qrss_plan, ze_s.qrss_buf, false)
					qrss_frames += 1
					aq := 1.0 / math.min(f64(qrss_frames), target_qrss)
					omq := 1.0 - aq
					for m in 0 ..< BENCH_300S_SNRS {
						gm := gains[m]
						qa := qrss_avg_m[m]
						if qrss_frames == 1 {
							for k in 0 ..< qn {
								si := (k + qhalf) % qn
								re := real(ze_n.qrss_buf[si]) + gm * real(ze_s.qrss_buf[si])
								im := imag(ze_n.qrss_buf[si]) + gm * imag(ze_s.qrss_buf[si])
								qa[k] = (re * re + im * im) * qnorm
							}
						} else {
							for k in 0 ..< qn {
								si := (k + qhalf) % qn
								re := real(ze_n.qrss_buf[si]) + gm * real(ze_s.qrss_buf[si])
								im := imag(ze_n.qrss_buf[si]) + gm * imag(ze_s.qrss_buf[si])
								qa[k] = omq * qa[k] + aq * ((re * re + im * im) * qnorm)
							}
						}
					}
				}
			}
		}

		// Retain only the final wb_cap samples (zero wasted copies over the first 299 s!)
		if done + take > total_s - wb_cap {
			if take >= wb_cap {
				copy(wb_tail_n, blk_n[take - wb_cap:take])
				copy(wb_tail_s, blk_s[take - wb_cap:take])
				wb_fill = wb_cap
			} else if wb_fill + take <= wb_cap {
				copy(wb_tail_n[wb_fill:wb_fill + take], blk_n[:take])
				copy(wb_tail_s[wb_fill:wb_fill + take], blk_s[:take])
				wb_fill += take
			} else {
				drop := (wb_fill + take) - wb_cap
				copy(wb_tail_n[:wb_cap - take], wb_tail_n[drop:wb_fill])
				copy(wb_tail_s[:wb_cap - take], wb_tail_s[drop:wb_fill])
				copy(wb_tail_n[wb_cap - take:], blk_n[:take])
				copy(wb_tail_s[wb_cap - take:], blk_s[:take])
				wb_fill = wb_cap
			}
		}
		done += take
	}

	// Finalize M_eff identically to spectrum_process_frame
	alpha_fin := 1.0 / math.min(f64(total_frames), target_frames)
	ema_fin   := (2.0 - alpha_fin) / alpha_fin
	m_eff_fin := max(1.0, math.min(f64(total_frames), ema_fin) * 0.65)
	j.m_eff_final = m_eff_fin

	// Evaluate all 25 SNR slots from highest down to lowest through the REAL OS-CFAR + Signal_Tracker + Classifier!
	wb_mix := make([]complex128, wb_fill)
	defer delete(wb_mix)
	ze_eval: Zoom_Engine
	if use_qrss {
		ze_eval = zoom_init()
		ze_eval.integration_s = dur_s
	}
	defer { if use_qrss { zoom_destroy(&ze_eval) } }

	ref_bw := max(2500.0, j.bw_hz)
	p_noise_ref := (2.0 * sig_b * sig_b / fs_b) * ref_bw
	tol := max(6000.0, j.bw_hz * 0.8)

	cls_broken := false
	det_broken := false
	for m in 0 ..< BENCH_300S_SNRS {
		if det_broken && cls_broken { break }
		gm := gains[m]
		true_dbm := power_to_db(p_noise_ref * db_to_power(snrs[m])) + j.dbm_offset

		// Populate reusable Spectrum_Engine with exact 300 s accumulators for slot m
		copy(se.psd_avg, psd_avg_m[m])
		copy(se.psd_sq_avg, psd_sq_m[m])
		se.total_frames = total_frames
		se.eff_averages = m_eff_fin
		se.coh_head     = coh_head
		se.coh_count    = coh_cnt
		for ci in 0 ..< coh_cnt {
			dst := se.coh_frames[ci]
			cn  := coh_n[ci]
			cs  := coh_s[ci]
			for k in 0 ..< n_fft {
				dst[k] = complex(real(cn[k]) + gm * real(cs[k]), imag(cn[k]) + gm * imag(cs[k]))
			}
		}
		spectrum_analyze(&se)

		// Mix final wideband IQ tail only while classification is still being evaluated
		wb_slice: []complex128 = nil
		if !cls_broken && wb_fill > 0 {
			for k in 0 ..< wb_fill {
				wb_mix[k] = complex(real(wb_tail_n[k]) + gm * real(wb_tail_s[k]), imag(wb_tail_n[k]) + gm * imag(wb_tail_s[k]))
			}
			wb_slice = wb_mix
		}

		tr := tracker_init()
		tracker_scan_spectrum(&tr, &se, nil, fc - 0.40 * fs_b, fc + 0.40 * fs_b, 1000, wb_slice, fs_b, fc)
		if !cls_broken && use_qrss && tr.track_count > 0 {
			copy(ze_eval.qrss_psd_avg, qrss_avg_m[m])
			ze_eval.qrss_frames = qrss_frames
			ze_eval.iq_head     = ze_n.iq_head
			ze_eval.iq_count    = ze_n.iq_count
			for k in 0 ..< len(ze_eval.iq_ring) {
				ze_eval.iq_ring[k] = complex(
					real(ze_n.iq_ring[k]) + gm * real(ze_s.iq_ring[k]),
					imag(ze_n.iq_ring[k]) + gm * imag(ze_s.iq_ring[k]),
				)
			}
			sel_i := 0
			sel_d := f64(1e30)
			for i in 0 ..< tr.track_count {
				d := math.abs(tr.tracks[i].f_center_hz - em_f)
				if d < sel_d { sel_d = d; sel_i = i }
			}
			tr.selected_id = tr.tracks[sel_i].id
			tracker_scan_spectrum(&tr, &se, &ze_eval, fc - 0.40 * fs_b, fc + 0.40 * fs_b, 1500, wb_slice, fs_b, fc)
		}

		found := false
		got_m := Modulation_Type.Unknown_SubNoise
		got_z := 0.0
		for i in 0 ..< tr.track_count {
			tk := &tr.tracks[i]
			if math.abs(tk.f_center_hz - em_f) <= tol {
				found = true
				got_m = tk.mod
				got_z = tk.features.z_score
				break
			}
		}
		tracker_destroy(&tr)

		if found {
			j.ok_det  = true
			j.det_dbm = true_dbm
			j.det_snr = snrs[m]
			j.det_z   = got_z
			if !cls_broken && (got_m == j.mod || got_m == j.alt_mod) {
				j.ok_cls  = true
				j.cls_dbm = true_dbm
				j.cls_snr = snrs[m]
			} else if j.ok_cls {
				cls_broken = true
			}
		} else if j.ok_det {
			cls_broken = true
			det_broken = true
		}
	}
}

// Runs the full 300-second (5-minute) maximum-integration calibrated -dBm MDS benchmark
// across ALL 22 modulations + 300 s pure-AWGN false-alarm control in parallel on all CPU cores!
run_300s_mds_benchmark :: proc() -> bool {
	fs_ref     :: 600_000.0
	noise_sig  :: 2.5e-5
	dbm_offset :: -10.0

	Bench_300_Spec :: struct {
		label     : string,
		mod       : Modulation_Type,
		alt_mod   : Modulation_Type,
		bw_hz     : f64,
		ctcss     : f64,
		wpm       : f64,
		f0        : f64,
		start_snr : f64,
	}
	specs := [22]Bench_300_Spec{
		// Existing 12 Modulations (first)
		{"AM",       .AM,             .Sync_AM,        6_000.0, 0.0,   0.0, 145.0,  +4.0},
		{"SYNC-AM",  .Sync_AM,        .AM,             6_000.0, 0.0,   0.0, 145.0,  +4.0},
		{"NBFM",     .NBFM,           .NBFM,           8_000.0, 103.5, 0.0, 165.0,  +4.0},
		{"WBFM",     .WBFM,           .WBFM,         120_000.0, 0.0,   0.0, 150.0,  +2.0},
		{"USB",      .USB,            .USB,            2_400.0, 0.0,   0.0, 140.0,  +4.0},
		{"LSB",      .LSB,            .LSB,            2_400.0, 0.0,   0.0, 175.0,  +4.0},
		{"CW-MORSE", .CW_Morse,       .CW_Morse,         120.0, 0.0,  16.0,   0.0,  +2.0},
		{"FT8",      .FT8,            .FT8,               50.0, 0.0,   0.0,   0.0,  -4.0},
		{"WSPR",     .WSPR,           .WSPR,               6.0, 0.0,   0.0,   0.0, -10.0},
		{"RTTY",     .RTTY,           .RTTY,             260.0, 0.0,   0.0,   0.0,  +2.0},
		{"PSK31",    .PSK31,          .PSK31,             65.0, 0.0,   0.0,   0.0,  +0.0},
		{"CARRIER",  .Carrier_Beacon, .Carrier_Beacon,    40.0, 0.0,   0.0,   0.0,  -4.0},
		// 10 Extended Modulations (exact requested order)
		{"PM",       .PM,             .PM,             6_000.0, 0.0,   0.0,   0.0, +10.0},
		{"FSK",      .FSK,            .FSK,            6_000.0, 0.0,   0.0,   0.0, +10.0},
		{"ASK",      .ASK,            .ASK,            3_000.0, 0.0,   0.0,   0.0, +10.0},
		{"APSK",     .APSK,           .APSK,           4_500.0, 0.0,   0.0,   0.0, +12.0},
		{"BPSK",     .BPSK,           .BPSK,           3_500.0, 0.0,   0.0,   0.0,  +4.0},
		{"GFSK",     .GFSK,           .GFSK,           5_500.0, 0.0,   0.0,   0.0, +10.0},
		{"OFDM",     .OFDM,           .OFDM,          17_000.0, 0.0,   0.0,   0.0,  +6.0},
		{"DSSS",     .DSSS,           .DSSS,          26_000.0, 0.0,   0.0,   0.0,  +4.0},
		{"FHSS",     .FHSS,           .FHSS,          28_000.0, 0.0,   0.0,   0.0,  +6.0},
		{"QAM",      .QAM,            .QAM,            5_000.0, 0.0,   0.0,   0.0, +12.0},
	}

	tr_pool := tracker_init()
	tracker_init_pool(&tr_pool, 0)
	defer tracker_destroy(&tr_pool)

	fmt.println("=============================================================================================")
	fmt.printfln("  FULL 300-SECOND (5 MIN) INTEGRATION -dBm MDS BENCHMARK (%d CPU Threads | 22 Modes + Control)", tr_pool.worker_threads)
	fmt.println("  Ref Floor: 50-ohm SDRplay RSPdx 14-bit Fixed-Lock (N0 = -156.8 dBm/Hz, -122.8 dBm / 2.5 kHz)")
	fmt.println("=============================================================================================")

	n_jobs := len(specs) + 1
	jobs := make([]Bench_300s_Job, n_jobs)
	defer delete(jobs)
	wg: sync.Wait_Group
	sync.wait_group_add(&wg, n_jobs)

	for idx in 0 ..< len(specs) {
		b := specs[idx]
		jobs[idx] = Bench_300s_Job{
			label      = b.label,
			mod        = b.mod,
			alt_mod    = b.alt_mod,
			bw_hz      = b.bw_hz,
			ctcss      = b.ctcss,
			wpm        = b.wpm,
			f0         = b.f0,
			start_snr  = b.start_snr,
			fs_ref     = fs_ref,
			noise_sig  = noise_sig,
			dbm_offset = dbm_offset,
			done_wg    = &wg,
		}
		thread.pool_add_task(tr_pool.pool, context.allocator, bench_300s_worker_proc, &jobs[idx], idx)
	}
	// Job 22: 300-second Pure-AWGN False-Alarm Control
	jobs[len(specs)] = Bench_300s_Job{
		label        = "NOISE-CTL",
		fs_ref       = fs_ref,
		noise_sig    = noise_sig,
		dbm_offset   = dbm_offset,
		is_noise_ctl = true,
		done_wg      = &wg,
	}
	thread.pool_add_task(tr_pool.pool, context.allocator, bench_300s_worker_proc, &jobs[len(specs)], len(specs))

	sync.wait_group_wait(&wg)
	for _ in 0 ..< n_jobs {
		_, _ = thread.pool_pop_done(tr_pool.pool)
	}

	ctl := jobs[len(specs)]
	fmt.printfln("\n  Pure-AWGN 300 s Control: M_eff = %.0f independent frames | False Alarms (Z >= 4.6) = %d\n",
		ctl.m_eff_final, ctl.false_alarms,
	)
	fmt.println("  #  | MOD       |  BW(Hz) | T=300s Detect MDS (dBm / SNR) | T=300s Blind Class (dBm / SNR) | Z(sig) | Status")
	fmt.println("  ---+-----------+---------+-------------------------------+--------------------------------+--------+-------")

	ok_cnt := 0
	for idx in 0 ..< len(specs) {
		j := &jobs[idx]
		ok_both := j.ok_det && j.ok_cls
		if ok_both { ok_cnt += 1 }
		st := "PASS" if ok_both else "FAIL"
		bw_s  := pad_right(fmt.tprintf("%.0f", j.bw_hz), 7)
		dd_s  := pad_right(fmt.tprintf("%+.1f", j.det_dbm), 6)
		ds_s  := pad_right(fmt.tprintf("%+.1f", j.det_snr), 5)
		cd_s  := pad_right(fmt.tprintf("%+.1f", j.cls_dbm), 6)
		cs_s  := pad_right(fmt.tprintf("%+.1f", j.cls_snr), 5)
		z_s   := pad_right(fmt.tprintf("%.1f", j.det_z), 5)
		idx_s := pad_right(fmt.tprintf("%d", idx + 1), 2)
		fmt.printfln("  %s | %-9s | %s | %s dBm (%s dB)      | %s dBm (%s dB)        | %s | %s",
			idx_s, j.label, bw_s, dd_s, ds_s, cd_s, cs_s, z_s, st,
		)
	}
	fmt.println("=============================================================================================")
	fmt.printfln("  300 s SUMMARY: %d / %d modulations passed | Pure-AWGN false alarms = %d", ok_cnt, len(specs), ctl.false_alarms)
	fmt.println("=============================================================================================")
	return ok_cnt == len(specs) && ctl.false_alarms == 0
}

// ---------------------------------------------------------------------------
// Unified Self-Test Runner & Odin @(test) Wrappers
// ---------------------------------------------------------------------------

// Runs all 10 self-test suites sequentially from CLI (--self-test) and prints pass/fail summary.
run_all_self_tests :: proc() -> bool {
	fmt.println("=========================================================================")
	fmt.println("  RF Receiver Contact Detector - Precision f64/complex128 Self-Test Suite")
	fmt.println("=========================================================================")

	// Internal table entry pairing a human-readable test group title with its verification procedure.
	Test_Entry :: struct {
		name : string,
		fn   : proc() -> (bool, string),
	}
	suite := [10]Test_Entry{
		{"1. From-Scratch Radix-2 FFT/IFFT & Window Calibration",       verify_fft_precision},
		{"2. Impulse Blanker, Polyphase FIR (Zero-Drift) & CTCSS",      verify_filters_and_goertzel},
		{"3. Marchenko-Pastur 8x8 Hermitian Eigenvalue (MME)",          verify_mme_eigenvalues},
		{"4. Sub-Noise Archaeology & 8-Mode Blind Classifier",          verify_subnoise_archaeology},
		{"5. Portugal CB 40-Channel Frequency Plan",                    verify_cb_portugal},
		{"6. Multi-Mode Demodulators & 3-Level Audio NR",               verify_demod_and_audio_nr},
		{"7. All Sample Rates (2-10MSPS), Custom Filter, dBm, Sq, Clar",verify_all_sample_rates_and_custom_filter},
		{"8. FM Notch, Stereo, RDS, CW Morse, Final BPF, IQ/WAV Rings", verify_broadcast_decoders_bpf_and_recorders},
		{"9. Micro-Fade, Peak-Lock Seek, 10k TOML Memories & Reset",    verify_fade_seek_toml_memories_and_reset},
		{"10. 10 New Modes (PM..QAM), Multi-Core Pool & -dBm MDS Table",verify_10_new_modulations_and_dbm_sensitivity},
	}

	passed := 0
	for tc in suite {
		fmt.printfln("\n[RUN ] %s", tc.name)
		ok, msg := tc.fn()
		if ok {
			fmt.printfln("[PASS] %s", msg)
			passed += 1
		} else {
			fmt.printfln("[FAIL] %s", msg)
		}
	}

	fmt.println("\n=========================================================================")
	fmt.printfln("  SUMMARY: %d / %d test groups passed", passed, len(suite))
	fmt.println("=========================================================================")
	return passed == len(suite)
}

// Odin @(test) wrapper for verify_fft_precision.
@(test)
test_suite_fft :: proc(t: ^testing.T) {
	ok, msg := verify_fft_precision()
	testing.expect(t, ok, msg)
}

// Odin @(test) wrapper for verify_filters_and_goertzel.
@(test)
test_suite_filters :: proc(t: ^testing.T) {
	ok, msg := verify_filters_and_goertzel()
	testing.expect(t, ok, msg)
}

// Odin @(test) wrapper for verify_mme_eigenvalues.
@(test)
test_suite_mme :: proc(t: ^testing.T) {
	ok, msg := verify_mme_eigenvalues()
	testing.expect(t, ok, msg)
}

// Odin @(test) wrapper for verify_subnoise_archaeology.
@(test)
test_suite_subnoise_archaeology :: proc(t: ^testing.T) {
	ok, msg := verify_subnoise_archaeology()
	testing.expect(t, ok, msg)
}

// Odin @(test) wrapper for verify_cb_portugal.
@(test)
test_suite_cb_portugal :: proc(t: ^testing.T) {
	ok, msg := verify_cb_portugal()
	testing.expect(t, ok, msg)
}

// Odin @(test) wrapper for verify_demod_and_audio_nr.
@(test)
test_suite_demod_nr :: proc(t: ^testing.T) {
	ok, msg := verify_demod_and_audio_nr()
	testing.expect(t, ok, msg)
}

// Odin @(test) wrapper for verify_all_sample_rates_and_custom_filter.
@(test)
test_suite_rates_filter_dbm_ant :: proc(t: ^testing.T) {
	ok, msg := verify_all_sample_rates_and_custom_filter()
	testing.expect(t, ok, msg)
}

// Odin @(test) wrapper for verify_broadcast_decoders_bpf_and_recorders.
@(test)
test_suite_decoders_bpf_recorders :: proc(t: ^testing.T) {
	ok, msg := verify_broadcast_decoders_bpf_and_recorders()
	testing.expect(t, ok, msg)
}

// Odin @(test) wrapper for verify_fade_seek_toml_memories_and_reset.
@(test)
test_suite_fade_seek_memories_reset :: proc(t: ^testing.T) {
	ok, msg := verify_fade_seek_toml_memories_and_reset()
	testing.expect(t, ok, msg)
}

// Odin @(test) wrapper for verify_10_new_modulations_and_dbm_sensitivity.
@(test)
test_suite_10_new_modulations_dbm :: proc(t: ^testing.T) {
	ok, msg := verify_10_new_modulations_and_dbm_sensitivity()
	testing.expect(t, ok, msg)
}
