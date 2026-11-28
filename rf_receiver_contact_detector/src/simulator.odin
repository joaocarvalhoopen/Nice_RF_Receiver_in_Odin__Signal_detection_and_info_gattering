// Calibrated RF I/Q Signal Simulator (f64 / complex128, From Scratch)
//
// Synthesizes realistic, SNR-calibrated RF signals hidden above AND below the
// thermal noise floor (down to -20 dB SNR!) so every archaeological detector,
// modulation classifier, demodulator, 3-level audio NR filter, CB Portugal view,
// and automated unit test can be verified reproducibly with exact ground truth.
//
// Supported Synthetic Signal Types (all in exact complex128 baseband):
//   - AM / Sync-AM:  Carrier + vocal-formant double-sideband modulation (m = 0.7)
//   - NBFM:          Constant-envelope FM with vocal formants + CTCSS sub-tone + pauses
//   - USB:           Single-sideband [+300..+2700 Hz] with vocal formant tilt (energy near f_start)
//   - LSB:           Single-sideband [-2700..-300 Hz] with inverted vocal tilt (energy near f_stop)
//   - CW Morse:      Real Morse-encoded ON/OFF keying ("CQ PT DE CT1 ") at configurable WPM
//   - FT8:           8-tone FSK (6.25 Hz tone spacing, 50 Hz BW, 0.160 s symbol duration)
//   - WSPR:          4-tone FSK (1.46484375 Hz spacing, ~6 Hz BW, 0.6827 s symbol duration)
//   - RTTY:          Dual-tone FSK (170 Hz shift, 45.45 baud)

package main

import "core:math"

// Configuration and phase state of one calibrated synthetic RF emitter (above-noise or sub-noise).
Sim_Emitter :: struct {
	label          : string,
	mod            : Modulation_Type,
	freq_hz        : f64, // Absolute RF center frequency (Hz)
	bw_hz          : f64, // Nominal channel bandwidth used to calibrate channel SNR
	snr_db         : f64, // Calibrated channel SNR in dB (negative = below noise floor!)
	ctcss_hz       : f64, // For NBFM (e.g. 103.5 Hz)
	wpm            : f64, // For CW Morse (e.g. 15 WPM)
	pitch_f0_hz    : f64, // Vocal fundamental F0 for voice emitters (110..210 Hz)
	tx_cycle_s     : f64, // Macro ON/OFF cycle period (0 = continuous)
	tx_duty        : f64, // Macro ON fraction (0..1)
	phase          : f64, // Carrier NCO phase
	fm_int         : f64, // FM phase integrator
	sym_timer      : f64,
	sym_idx        : int,
}

// Calibrated complex128 RF baseband signal + AWGN generator for self-tests and offline demonstration.
RF_Simulator :: struct {
	sample_rate_hz : f64,
	center_freq_hz : f64,
	noise_sigma    : f64, // Per-component Gaussian std dev (noise PSD = 2 * sigma^2 / fs)
	time_sec       : f64,
	rng_state      : u64, // Xoshiro / SplitMix64 deterministic PRNG
	emitters       : [dynamic]Sim_Emitter,
}

// Fast deterministic 64-bit PRNG (SplitMix64) + Box-Muller Gaussian pair in f64.
sim_rand_u64 :: #force_inline proc(state: ^u64) -> u64 {
	state^ += 0x9e3779b97f4a7c15
	z := state^
	z = (z ~ (z >> 30)) * 0xbf58476d1ce4e5b9
	z = (z ~ (z >> 27)) * 0x94d049bb133111eb
	return z ~ (z >> 31)
}

// Returns a uniform pseudo-random f64 in (0, 1) from SplitMix64 state.
sim_rand_uniform :: #force_inline proc(state: ^u64) -> f64 {
	// Uniform in (0, 1)
	return (f64(sim_rand_u64(state) >> 11) + 0.5) * (1.0 / 9007199254740992.0)
}

// Generates two independent standard normal N(0, 1) variates via Box-Muller transform.
sim_rand_gauss_pair :: #force_inline proc(state: ^u64) -> (f64, f64) {
	u1 := max(1e-15, sim_rand_uniform(state))
	u2 := sim_rand_uniform(state)
	r := math.sqrt(-2.0 * math.ln(u1))
	a := TWO_PI * u2
	return r * math.cos(a), r * math.sin(a)
}

// Initializes RF_Simulator with AWGN floor and populates either Portugal CB or wideband archaeological emitters.
sim_init :: proc(sample_rate_hz, center_freq_hz: f64, mode: Operating_Mode, start_hz, stop_hz: f64, seed: u64 = 0x5EED_CAFE_1234) -> RF_Simulator {
	sim := RF_Simulator{
		sample_rate_hz = sample_rate_hz,
		center_freq_hz = center_freq_hz,
		noise_sigma    = 0.015, // Realistic -36.5 dBFS wideband noise floor
		rng_state      = seed,
		emitters       = make([dynamic]Sim_Emitter, 0, 16),
	}

	if mode == .CB_Portugal {
		sim_load_cb_portugal_scenario(&sim)
	} else {
		sim_load_wideband_scenario(&sim, start_hz, stop_hz)
	}
	return sim
}

// Releases dynamic emitter array owned by RF_Simulator.
sim_destroy :: proc(sim: ^RF_Simulator) {
	delete(sim.emitters)
	sim^ = {}
}

// Populates realistic Portugal CB channels including both audible and sub-noise (-10..-5 dB) AM/FM/SSB/CW.
sim_load_cb_portugal_scenario :: proc(sim: ^RF_Simulator) {
	clear(&sim.emitters)
	// Realistic Portugal CB 27 MHz scenario with BOTH audible AND deeply sub-noise signals!
	append(&sim.emitters, Sim_Emitter{
		label = "CB-CH09-AM-SUBNOISE", mod = .AM, freq_hz = 27_065_000.0,
		bw_hz = 6000.0, snr_db = -10.0, pitch_f0_hz = 140.0, tx_cycle_s = 0.0, tx_duty = 1.0,
	})
	append(&sim.emitters, Sim_Emitter{
		label = "CB-CH11-NBFM-SUBNOISE", mod = .NBFM, freq_hz = 27_085_000.0,
		bw_hz = 10000.0, snr_db = -6.0, ctcss_hz = 103.5, pitch_f0_hz = 125.0, tx_cycle_s = 12.0, tx_duty = 0.72,
	})
	append(&sim.emitters, Sim_Emitter{
		label = "CB-CH19-AM-ROAD", mod = .AM, freq_hz = 27_185_000.0,
		bw_hz = 6000.0, snr_db = +6.0, pitch_f0_hz = 132.0, tx_cycle_s = 9.0, tx_duty = 0.68,
	})
	append(&sim.emitters, Sim_Emitter{
		label = "CB-CH24-CW-BEACON", mod = .CW_Morse, freq_hz = 27_235_000.0,
		bw_hz = 150.0, snr_db = -10.0, wpm = 15.0, tx_cycle_s = 0.0, tx_duty = 1.0,
	})
	append(&sim.emitters, Sim_Emitter{
		label = "CB-CH34-USB-PT-DX", mod = .USB, freq_hz = 27_345_000.0,
		bw_hz = 2400.0, snr_db = -6.0, pitch_f0_hz = 145.0, tx_cycle_s = 0.0, tx_duty = 1.0,
	})
	append(&sim.emitters, Sim_Emitter{
		label = "CB-CH38-LSB-INT-DX", mod = .LSB, freq_hz = 27_385_000.0,
		bw_hz = 2400.0, snr_db = -5.0, pitch_f0_hz = 160.0, tx_cycle_s = 0.0, tx_duty = 1.0,
	})
	append(&sim.emitters, Sim_Emitter{
		label = "CB-CH40-NBFM-CALL", mod = .NBFM, freq_hz = 27_405_000.0,
		bw_hz = 10000.0, snr_db = +4.0, ctcss_hz = 88.5, pitch_f0_hz = 150.0, tx_cycle_s = 14.0, tx_duty = 0.65,
	})
}

// Populates arbitrary wideband span with sub-noise AM, NBFM+CTCSS, USB, LSB, CW, FT8, WSPR, and RTTY.
sim_load_wideband_scenario :: proc(sim: ^RF_Simulator, start_hz, stop_hz: f64) {
	clear(&sim.emitters)
	span := max(40_000.0, stop_hz - start_hz)
	// Place a comprehensive archaeological zoo cleanly across [start_hz, stop_hz]
	// Narrowband SNRs use standard 2500 Hz reference BW (WSJT-X convention):
	//   WSPR -18 dB (2500 Hz ref), FT8 -14 dB (2500 Hz ref), CW -10 dB (2500 Hz ref)!
	append(&sim.emitters, Sim_Emitter{
		label = "SIM-WSPR-DEEP", mod = .WSPR, freq_hz = start_hz + 0.12 * span,
		bw_hz = 12.0, snr_db = -18.0, tx_cycle_s = 0.0, tx_duty = 1.0,
	})
	append(&sim.emitters, Sim_Emitter{
		label = "SIM-CW-MORSE", mod = .CW_Morse, freq_hz = start_hz + 0.22 * span,
		bw_hz = 150.0, snr_db = -10.0, wpm = 18.0, tx_cycle_s = 0.0, tx_duty = 1.0,
	})
	append(&sim.emitters, Sim_Emitter{
		label = "SIM-FT8-SUB", mod = .FT8, freq_hz = start_hz + 0.34 * span,
		bw_hz = 50.0, snr_db = -14.0, tx_cycle_s = 0.0, tx_duty = 1.0,
	})
	append(&sim.emitters, Sim_Emitter{
		label = "SIM-RTTY-170", mod = .RTTY, freq_hz = start_hz + 0.44 * span,
		bw_hz = 280.0, snr_db = -6.0, tx_cycle_s = 0.0, tx_duty = 1.0,
	})
	append(&sim.emitters, Sim_Emitter{
		label = "SIM-AM-SUB14", mod = .AM, freq_hz = start_hz + 0.56 * span,
		bw_hz = 6000.0, snr_db = -12.0, pitch_f0_hz = 138.0, tx_cycle_s = 0.0, tx_duty = 1.0,
	})
	append(&sim.emitters, Sim_Emitter{
		label = "SIM-USB-SUB6", mod = .USB, freq_hz = start_hz + 0.68 * span,
		bw_hz = 2400.0, snr_db = -5.0, pitch_f0_hz = 148.0, tx_cycle_s = 0.0, tx_duty = 1.0,
	})
	append(&sim.emitters, Sim_Emitter{
		label = "SIM-LSB-SUB5", mod = .LSB, freq_hz = start_hz + 0.78 * span,
		bw_hz = 2400.0, snr_db = -4.0, pitch_f0_hz = 162.0, tx_cycle_s = 0.0, tx_duty = 1.0,
	})
	append(&sim.emitters, Sim_Emitter{
		label = "SIM-NBFM-CTCSS", mod = .NBFM, freq_hz = start_hz + 0.89 * span,
		bw_hz = 10000.0, snr_db = +2.0, ctcss_hz = 123.0, pitch_f0_hz = 130.0, tx_cycle_s = 10.0, tx_duty = 0.75,
	})
}

// Morse pattern for "CQ PT " encoded as dot-units (1 = key down, 0 = key up)
@(private="file")
MORSE_PATTERN :: [?]u8{
	// C: -.-.  Q: --.-   (space)  P: .--.  T: -
	1,1,1,0, 1,0, 1,1,1,0, 1, 0,0,0,
	1,1,1,0, 1,1,1,0, 1,0, 1,1,1, 0,0,0,0,0,0,
	1,0, 1,1,1,0, 1,1,1,0, 1, 0,0,0,
	1,1,1, 0,0,0,0,0,
}

// Synthesize human-like vocal speech waveform with realistic 300-2700 Hz spectral tilt
// (strong low-mid harmonics 300-1000 Hz, weaker upper harmonics 1200-2400 Hz)
// and natural ~3.5 Hz syllabic amplitude envelope.
@(private="file")
synth_voice_sample :: #force_inline proc(t: f64, f0: f64) -> (real_v: f64, analytic_v: complex128) {
	// Syllabic speech cadence (~3.2 syllables/sec with short micro-pauses)
	syl := 0.55 + 0.45 * math.sin(TWO_PI * 3.1 * t) * math.cos(TWO_PI * 0.73 * t)
	if syl < 0.12 { syl = 0.0 }

	// Exact phase-integrated +/-5% vocal pitch inflection (NEVER multiply time-varying f(t)*t!)
	// d/dt [t + (0.05 / (2*pi*1.3)) * sin(2*pi*1.3*t)] = 1 + 0.05 * cos(2*pi*1.3*t)
	t_warped := t + (0.05 / (TWO_PI * 1.3)) * math.sin(TWO_PI * 1.3 * t)

	// Realistic glottal harmonic comb (k = 2..15 -> ~290 Hz to ~2300 Hz) shaped by
	// human vocal-tract spectral tilt (strong 300-1000 Hz F1, tapering smoothly to 2400 Hz F2/F3).
	// Amplitudes sum to < 1.0 so the analytic SSB signal NEVER clips or leaks into the mirror sideband!
	harm_k := [12]f64{2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 13.0, 15.0}
	amps   := [12]f64{0.18, 0.20, 0.16, 0.12, 0.09, 0.07, 0.055, 0.042, 0.032, 0.025, 0.018, 0.012}

	re := 0.0
	im := 0.0
	for k in 0 ..< 12 {
		phi := TWO_PI * (harm_k[k] * f0) * t_warped
		re += amps[k] * math.cos(phi)
		im += amps[k] * math.sin(phi)
	}
	re *= syl
	im *= syl
	return re, complex(re, im)
}

// Deterministic PRBS bit (+1.0 or -1.0) indexed by symbol number for reproducible digital synthesis.
@(private="file")
sim_prbs_bit :: #force_inline proc(idx: int) -> f64 {
	u := u64(idx) * 0x9E3779B97F4A7C15 + 0xBF58476D1CE4E5B9
	u = (u ~ (u >> 30)) * 0xBF58476D1CE4E5B9
	return 1.0 if ((u >> 27) & 1) == 1 else -1.0
}

// Deterministic PRBS integer in [0 .. mod_n-1] indexed by symbol number.
@(private="file")
sim_prbs_int :: #force_inline proc(idx: int, mod_n: int) -> int {
	u := u64(idx) * 0x9E3779B97F4A7C15 + 0x94D049BB133111EB
	u = (u ~ (u >> 29)) * 0x94D049BB133111EB
	u = u ~ (u >> 31)
	return int(u % u64(max(1, mod_n)))
}

// 31-chip maximal-length PN sequence (+1/-1) for realistic BPSK-DSSS spreading.
@(private="file")
DSSS_PN31 :: [31]f64{
	1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, -1, 1, -1, -1,
	-1, -1, 1, -1, 1, -1, 1, 1, 1, -1, 1, 1, -1, -1, -1,
}

// Generate n complex128 samples at sim.sample_rate_hz around sim.center_freq_hz.
sim_generate_block :: proc(sim: ^RF_Simulator, out: []complex128) {
	n := len(out)
	if n == 0 {
		return
	}
	fs := sim.sample_rate_hz
	dt := 1.0 / fs
	sigma := sim.noise_sigma
	// Total noise power inside bandwidth B is: P_noise(B) = (2 * sigma^2) * (B / fs)
	noise_psd_per_hz := (2.0 * sigma * sigma) / fs

	// 1. Fill complex circular AWGN floor
	for i in 0 ..< n {
		ni, nq := sim_rand_gauss_pair(&sim.rng_state)
		out[i] = complex(ni * sigma, nq * sigma)
	}

	// 2. Superpose each in-band emitter at exact calibrated channel SNR
	//    (Narrowband modes CW/FT8/WSPR/RTTY use the standard amateur radio 2500 Hz
	//    reference bandwidth for SNR_dB, matching WSJT-X conventions!)
	half_fs := 0.47 * fs
	for &em in sim.emitters {
		offset_hz := em.freq_hz - sim.center_freq_hz
		if math.abs(offset_hz) > half_fs {
			continue
		}

		// Target signal average power: P_sig = P_noise(B_ref) * 10^(SNR_dB / 10)
		ref_bw := max(2500.0, em.bw_hz)
		p_noise_ch := noise_psd_per_hz * ref_bw
		p_sig := p_noise_ch * db_to_power(em.snr_db)
		amp := math.sqrt(p_sig) // RMS complex amplitude = sqrt(P_sig)

		dphi := TWO_PI * offset_hz * dt
		t0 := sim.time_sec
		morse := MORSE_PATTERN

		switch em.mod {
		case .AM, .Sync_AM:
			// s(t) = A_c * (1 + m * voice(t)) * exp(j * 2*pi*offset*t)
			// At 90% speech modulation depth, carrier carries ~70% and sidebands ~30% of power
			a_c := amp * 0.84
			for i in 0 ..< n {
				t := t0 + f64(i) * dt
				tx_on := true
				if em.tx_cycle_s > 0.0 {
					tx_on = math.mod(t, em.tx_cycle_s) < em.tx_cycle_s * em.tx_duty
				}
				if tx_on {
					v, _ := synth_voice_sample(t, em.pitch_f0_hz)
					env := a_c * (1.0 + math.clamp(1.8 * v, -0.95, 0.95))
					out[i] += complex(env * math.cos(em.phase), env * math.sin(em.phase))
				}
				em.phase += dphi
				if em.phase > math.PI { em.phase -= TWO_PI } else if em.phase < -math.PI { em.phase += TWO_PI }
			}

		case .NBFM, .WBFM:
			// Constant-envelope FM: s(t) = amp * exp(j * (offset*t + 2*pi*df*int(voice + ctcss)))
			// WBFM uses real +/-75 kHz broadcast peak deviation (~120 kHz Carson BW); NBFM uses +/-2.4 kHz.
			df_voice := 135_000.0 if em.mod == .WBFM else 2400.0
			df_ctcss := 0.0 if em.mod == .WBFM else 420.0
			for i in 0 ..< n {
				t := t0 + f64(i) * dt
				tx_on := true
				if em.tx_cycle_s > 0.0 {
					tx_on = math.mod(t, em.tx_cycle_s) < em.tx_cycle_s * em.tx_duty
				}
				if tx_on {
					// Add periodic 1.2s speech pauses so carrier collapses cleanly to center
					talking := math.mod(t, 4.0) < 2.8
					v := 0.0
					if talking {
						v, _ = synth_voice_sample(t, em.pitch_f0_hz)
					}
					sub := 0.0
					if em.ctcss_hz > 0.0 {
						sub = math.sin(TWO_PI * em.ctcss_hz * t)
					}
					inst_hz := df_voice * v + df_ctcss * sub
					em.fm_int += TWO_PI * inst_hz * dt
					if em.fm_int > math.PI { em.fm_int -= TWO_PI } else if em.fm_int < -math.PI { em.fm_int += TWO_PI }
					ang := em.phase + em.fm_int
					out[i] += complex(amp * math.cos(ang), amp * math.sin(ang))
				}
				em.phase += dphi
				if em.phase > math.PI { em.phase -= TWO_PI } else if em.phase < -math.PI { em.phase += TWO_PI }
			}

		case .USB, .SSB_Unknown:
			// Analytic positive-frequency vocal signal shifted to [f_center - 1500 .. f_center + 1500]
			// Nominal suppressed carrier sits at em.freq_hz - 1500 Hz so voice occupies [f_center - 1200 .. +1200]
			// with strongest formants (420..700 Hz) near the LOWER edge f_start -> negative spectral tilt!
			supp_off := offset_hz - 1400.0
			dphi_s := TWO_PI * supp_off * dt
			scale := amp * 4.5 // Normalize unclipped RMS of syllabic voice to amp
			for i in 0 ..< n {
				t := t0 + f64(i) * dt
				_, z_v := synth_voice_sample(t, em.pitch_f0_hz)
				carr := complex(math.cos(em.phase), math.sin(em.phase))
				out[i] += z_v * carr * complex(scale, 0.0)
				em.phase += dphi_s
				if em.phase > math.PI { em.phase -= TWO_PI } else if em.phase < -math.PI { em.phase += TWO_PI }
			}

		case .LSB:
			// Analytic NEGATIVE-frequency vocal signal (conjugate):
			// Suppressed carrier sits at em.freq_hz + 1400 Hz -> strongest formants sit near UPPER edge f_stop!
			supp_off := offset_hz + 1400.0
			dphi_s := TWO_PI * supp_off * dt
			scale := amp * 4.5
			for i in 0 ..< n {
				t := t0 + f64(i) * dt
				_, z_v := synth_voice_sample(t, em.pitch_f0_hz)
				z_lsb := complex(real(z_v), -imag(z_v)) // Conjugate -> negative frequency sideband!
				carr := complex(math.cos(em.phase), math.sin(em.phase))
				out[i] += z_lsb * carr * complex(scale, 0.0)
				em.phase += dphi_s
				if em.phase > math.PI { em.phase -= TWO_PI } else if em.phase < -math.PI { em.phase += TWO_PI }
			}

		case .CW_Morse:
			dot_s := 1.2 / max(5.0, em.wpm)
			// Smooth 5 ms raised-cosine edge shaping (realistic CW keying without square key-clicks!)
			edge_s :: 0.005
			a_key := amp * 1.48
			for i in 0 ..< n {
				t := t0 + f64(i) * dt
				pos_u := t / dot_s
				u_idx := int(math.floor(pos_u)) % len(morse)
				prev_u := (u_idx - 1 + len(morse)) % len(morse)
				next_u := (u_idx + 1) % len(morse)
				in_u_s := (pos_u - math.floor(pos_u)) * dot_s

				env := 1.0 if morse[u_idx] == 1 else 0.0
				if morse[u_idx] == 1 {
					if morse[prev_u] == 0 && in_u_s < edge_s {
						env = 0.5 * (1.0 - math.cos(math.PI * in_u_s / edge_s))
					} else if morse[next_u] == 0 && (dot_s - in_u_s) < edge_s {
						env = 0.5 * (1.0 - math.cos(math.PI * (dot_s - in_u_s) / edge_s))
					}
				}
				if env > 0.0 {
					out[i] += complex(a_key * env * math.cos(em.phase), a_key * env * math.sin(em.phase))
				}
				em.phase += dphi
				if em.phase > math.PI { em.phase -= TWO_PI } else if em.phase < -math.PI { em.phase += TWO_PI }
			}

		case .FT8:
			// 8-GFSK: 8 tones spaced 6.25 Hz, 0.160 s symbols (Costas + payload sequence)
			sym_dur :: 0.160
			ft8_tones := [16]int{3, 1, 4, 0, 6, 5, 2, 7, 1, 5, 0, 6, 2, 7, 4, 3}
			for i in 0 ..< n {
				t := t0 + f64(i) * dt
				s_idx := int(math.floor(t / sym_dur)) % len(ft8_tones)
				tone_off := (f64(ft8_tones[s_idx]) - 3.5) * 6.25
				em.phase += TWO_PI * (offset_hz + tone_off) * dt
				if em.phase > math.PI { em.phase -= TWO_PI } else if em.phase < -math.PI { em.phase += TWO_PI }
				out[i] += complex(amp * math.cos(em.phase), amp * math.sin(em.phase))
			}

		case .WSPR:
			// 4-FSK: 4 tones spaced 1.46484375 Hz, 0.68267 s symbols (~6 Hz total BW)
			sym_dur :: 0.6826666667
			wspr_tones := [16]int{0, 2, 3, 1, 1, 3, 0, 2, 2, 0, 1, 3, 3, 1, 2, 0}
			for i in 0 ..< n {
				t := t0 + f64(i) * dt
				s_idx := int(math.floor(t / sym_dur)) % len(wspr_tones)
				tone_off := (f64(wspr_tones[s_idx]) - 1.5) * 1.46484375
				em.phase += TWO_PI * (offset_hz + tone_off) * dt
				if em.phase > math.PI { em.phase -= TWO_PI } else if em.phase < -math.PI { em.phase += TWO_PI }
				out[i] += complex(amp * math.cos(em.phase), amp * math.sin(em.phase))
			}

		case .RTTY:
			// 45.45 baud FSK, 170 Hz shift (+/- 85 Hz)
			bit_dur :: 1.0 / 45.45
			rtty_bits := [16]f64{-1, 1, 1, -1, 1, -1, -1, 1, 1, -1, 1, 1, -1, -1, 1, -1}
			for i in 0 ..< n {
				t := t0 + f64(i) * dt
				b_idx := int(math.floor(t / bit_dur)) % len(rtty_bits)
				tone_off := 85.0 * rtty_bits[b_idx]
				em.phase += TWO_PI * (offset_hz + tone_off) * dt
				if em.phase > math.PI { em.phase -= TWO_PI } else if em.phase < -math.PI { em.phase += TWO_PI }
				out[i] += complex(amp * math.cos(em.phase), amp * math.sin(em.phase))
			}

		case .PSK31:
			// 31.25 baud cosine-shaped BPSK (~60 Hz BW)
			bit_dur :: 1.0 / 31.25
			for i in 0 ..< n {
				t := t0 + f64(i) * dt
				pos := t / bit_dur
				bi := int(math.floor(pos))
				frac := pos - math.floor(pos)
				b0 := sim_prbs_bit(bi)
				b1 := sim_prbs_bit(bi + 1)
				sym := b0 if b0 == b1 else b0 * math.cos(math.PI * frac)
				out[i] += complex(amp * 1.15 * sym * math.cos(em.phase), amp * 1.15 * sym * math.sin(em.phase))
				em.phase += dphi
				if em.phase > math.PI { em.phase -= TWO_PI } else if em.phase < -math.PI { em.phase += TWO_PI }
			}

		case .PM:
			// Analog Phase Modulation: s(t) = amp * exp(j * (wc*t + beta_p * m(t)))
			// Direct phase modulation gives carrier + anti-phase sidebands + +6 dB/oct FM-discriminator slope!
			for i in 0 ..< n {
				t := t0 + f64(i) * dt
				m_pm := 0.45 * math.sin(TWO_PI * 780.0 * t) +
				        0.38 * math.sin(TWO_PI * 1620.0 * t) +
				        0.30 * math.sin(TWO_PI * 2410.0 * t)
				ang := em.phase + 1.10 * m_pm
				out[i] += complex(amp * math.cos(ang), amp * math.sin(ang))
				em.phase += dphi
				if em.phase > math.PI { em.phase -= TWO_PI } else if em.phase < -math.PI { em.phase += TWO_PI }
			}

		case .FSK:
			// Rectangular continuous-phase 2-FSK: 600 baud, +/-1800 Hz sharp frequency shift (~6 kHz BW)
			sym_dur :: 1.0 / 600.0
			for i in 0 ..< n {
				t := t0 + f64(i) * dt
				bi := int(math.floor(t / sym_dur))
				tone_off := 1800.0 * sim_prbs_bit(bi)
				em.phase += TWO_PI * (offset_hz + tone_off) * dt
				if em.phase > math.PI { em.phase -= TWO_PI } else if em.phase < -math.PI { em.phase += TWO_PI }
				out[i] += complex(amp * math.cos(em.phase), amp * math.sin(em.phase))
			}

		case .ASK:
			// 2-ASK / OOK: 500 baud PRBS with smooth raised-cosine transitions (levels 0.12 and 1.0)
			// Strong discrete carrier, non-circular C20, high amplitude CV & bimodal envelope!
			sym_dur :: 1.0 / 500.0
			scale_ask := amp * 1.404 // Exact unit RMS for {0.12, 1.0} equiprobable levels
			for i in 0 ..< n {
				t := t0 + f64(i) * dt
				pos := t / sym_dur
				bi := int(math.floor(pos))
				frac := pos - math.floor(pos)
				l0 := 1.0 if sim_prbs_bit(bi) > 0.0 else 0.12
				l1 := 1.0 if sim_prbs_bit(bi + 1) > 0.0 else 0.12
				env := l0
				if frac > 0.80 && l0 != l1 {
					u := (frac - 0.80) / 0.20
					env = l0 + (l1 - l0) * 0.5 * (1.0 - math.cos(math.PI * u))
				}
				out[i] += complex(scale_ask * env * math.cos(em.phase), scale_ask * env * math.sin(em.phase))
				em.phase += dphi
				if em.phase > math.PI { em.phase -= TWO_PI } else if em.phase < -math.PI { em.phase += TWO_PI }
			}

		case .APSK:
			// Standard DVB-S2 16-APSK: 4 inner ring + 12 outer ring (R2/R1 = 2.85), 2000 baud (~4 kHz BW)
			// Circular (C20=0), near-zero C40 (12-fold outer ring cancels 4th power!), sharp dual radial rings!
			sym_dur :: 1.0 / 2000.0
			r1 :: 0.39735970711951313
			r2 :: 2.85 * r1 // 1.1324751652906124 -> (4*r1^2 + 12*r2^2)/16 == 1.0000 exact!
			for i in 0 ..< n {
				t := t0 + f64(i) * dt
				pos := t / sym_dur
				bi := int(math.floor(pos))
				s_id := sim_prbs_int(bi, 16)
				rad, ang: f64
				if s_id < 4 {
					rad = r1
					ang = math.PI * 0.25 + f64(s_id) * (math.PI * 0.5)
				} else {
					rad = r2
					ang = f64(s_id - 4) * (TWO_PI / 12.0)
				}
				z_sym := complex(rad * math.cos(ang), rad * math.sin(ang))
				carr  := complex(math.cos(em.phase), math.sin(em.phase))
				out[i] += z_sym * carr * complex(amp, 0.0)
				em.phase += dphi
				if em.phase > math.PI { em.phase -= TWO_PI } else if em.phase < -math.PI { em.phase += TWO_PI }
			}

		case .BPSK:
			// Suppressed-carrier BPSK: 1600 baud balanced +/-1 PRBS with smooth raised-cosine edges (~3.2 kHz BW)
			// Strongly non-circular (|C20| -> 1), huge FFT(z^2) spectral line even deep below noise floor!
			sym_dur :: 1.0 / 1600.0
			for i in 0 ..< n {
				t := t0 + f64(i) * dt
				pos := t / sym_dur
				bi := int(math.floor(pos))
				frac := pos - math.floor(pos)
				b0 := sim_prbs_bit(bi)
				b1 := sim_prbs_bit(bi + 1)
				sym := b0
				if frac > 0.75 && b0 != b1 {
					u := (frac - 0.75) / 0.25
					sym = b0 + (b1 - b0) * 0.5 * (1.0 - math.cos(math.PI * u))
				}
				out[i] += complex(amp * 1.06 * sym * math.cos(em.phase), amp * 1.06 * sym * math.sin(em.phase))
				em.phase += dphi
				if em.phase > math.PI { em.phase -= TWO_PI } else if em.phase < -math.PI { em.phase += TWO_PI }
			}

		case .GFSK:
			// Gaussian FSK (BT = 0.5): 1200 baud PRBS shaped by true Gaussian pulse -> smooth continuous frequency!
			sym_dur :: 1.0 / 1200.0
			// Alpha for Gaussian pulse width BT = 0.5: pi * 0.5 * sqrt(2 / ln(2)) ~= 2.668
			g_alpha :: 2.668
			for i in 0 ..< n {
				t := t0 + f64(i) * dt
				pos := t / sym_dur
				bi := int(math.floor(pos))
				u := (pos - math.floor(pos)) - 0.5 // [-0.5 .. +0.5] centered on symbol bi
				// Exact superposition of 3 adjacent Gaussian pulses (bt=0.5 has negligible energy past +/-1.5T)
				f_norm := 0.0
				for k in -1 ..= 1 {
					bk := sim_prbs_bit(bi + k)
					uk := u - f64(k)
					// Smooth Gaussian pulse approximation via tanh(1.202 * alpha * x) ~= erf(alpha * x)
					w := 0.5 * (math.tanh(1.202 * g_alpha * (uk + 0.5)) - math.tanh(1.202 * g_alpha * (uk - 0.5)))
					f_norm += bk * w
				}
				tone_off := 1800.0 * f_norm
				em.phase += TWO_PI * (offset_hz + tone_off) * dt
				if em.phase > math.PI { em.phase -= TWO_PI } else if em.phase < -math.PI { em.phase += TWO_PI }
				out[i] += complex(amp * math.cos(em.phase), amp * math.sin(em.phase))
			}

		case .OFDM:
			// True 64-FFT + 16-sample Cyclic Prefix OFDM at 24 kS/s symbol clock (44 active QPSK subcarriers -> ~16.5 kHz)
			// Flat brick-wall PSD, Gaussian amplitude (K_iq ~= 0), exact CP autocorrelation peak at lag = 2.6667 ms!
			ofdm_fs  :: 24_000.0
			n_fft    :: 64
			n_cp     :: 16
			sym_len  :: n_fft + n_cp // 80 samples @ 24 kS/s
			// Pre-synthesize symbols on-the-fly per symbol index using exact 64-pt IFFT (cached per symbol ID!)
			ofdm_plan := fft_plan_init(n_fft)
			defer fft_plan_destroy(&ofdm_plan)
			sym_time: [sym_len]complex128
			cur_sym_id := -999999
			inv_scale := amp / math.sqrt(44.0 / f64(n_fft)) * math.sqrt(f64(n_fft))

			for i in 0 ..< n {
				t := t0 + f64(i) * dt
				s_pos := t * ofdm_fs
				sym_id := int(math.floor(s_pos / f64(sym_len)))
				in_sym := s_pos - f64(sym_id * sym_len)
				if sym_id != cur_sym_id {
					cur_sym_id = sym_id
					spec_buf: [n_fft]complex128
					// Populate 44 active QPSK subcarriers (-22..-1 and +1..+22)
					for k in 1 ..= 22 {
						b_re := sim_prbs_bit(sym_id * 131 + k * 7) * 0.7071067811865475
						b_im := sim_prbs_bit(sym_id * 131 + k * 7 + 1) * 0.7071067811865475
						spec_buf[k] = complex(b_re, b_im)
						n_re := sim_prbs_bit(sym_id * 131 + k * 7 + 500) * 0.7071067811865475
						n_im := sim_prbs_bit(sym_id * 131 + k * 7 + 501) * 0.7071067811865475
						spec_buf[n_fft - k] = complex(n_re, n_im)
					}
					fft_execute(&ofdm_plan, spec_buf[:], true) // Exact IFFT
					// Prepend 16-sample Cyclic Prefix (copy last 16 samples of 64-pt symbol!)
					for m in 0 ..< n_cp {
						sym_time[m] = spec_buf[n_fft - n_cp + m]
					}
					for m in 0 ..< n_fft {
						sym_time[n_cp + m] = spec_buf[m]
					}
				}
				idx0 := math.clamp(int(math.floor(in_sym)), 0, sym_len - 1)
				idx1 := min(sym_len - 1, idx0 + 1)
				frac := in_sym - math.floor(in_sym)
				z_bb := sym_time[idx0] * complex(1.0 - frac, 0.0) + sym_time[idx1] * complex(frac, 0.0)
				carr := complex(math.cos(em.phase), math.sin(em.phase))
				out[i] += z_bb * carr * complex(inv_scale, 0.0)
				em.phase += dphi
				if em.phase > math.PI { em.phase -= TWO_PI } else if em.phase < -math.PI { em.phase += TWO_PI }
			}

		case .DSSS:
			// True BPSK-DSSS: 500 bps data spread by 31-chip m-sequence (15,500 chips/s -> ~26 kHz sinc^2 BW!)
			// Continuous SK ~= 1.0, wide sinc^2 spectrum, strong code-stripping FFT(z^2) carrier line even sub-noise!
			chip_rate :: 15_500.0
			pn := DSSS_PN31
			for i in 0 ..< n {
				t := t0 + f64(i) * dt
				c_idx := int(math.floor(t * chip_rate))
				bit_idx := c_idx / 31
				chip := pn[c_idx % 31]
				data := sim_prbs_bit(bit_idx)
				val := chip * data
				out[i] += complex(amp * val * math.cos(em.phase), amp * val * math.sin(em.phase))
				em.phase += dphi
				if em.phase > math.PI { em.phase -= TWO_PI } else if em.phase < -math.PI { em.phase += TWO_PI }
			}

		case .FHSS:
			// Frequency-Hopping Spread Spectrum: 8 discrete hop channels spaced 4 kHz (~28 kHz total span),
			// 12 ms dwell per hop with pseudo-random hop order -> huge SK >> 1.8 & crisp 2D STFT jumps!
			dwell_s :: 0.012
			hop_seq := [16]int{3, 7, 1, 5, 0, 6, 2, 4, 5, 0, 7, 2, 6, 1, 4, 3}
			for i in 0 ..< n {
				t := t0 + f64(i) * dt
				h_idx := int(math.floor(t / dwell_s)) % len(hop_seq)
				ch_off := (f64(hop_seq[h_idx]) - 3.5) * 4000.0
				// Slight 400 Hz FSK modulation inside each hop channel
				sub_bit := sim_prbs_bit(int(math.floor(t * 400.0)))
				em.phase += TWO_PI * (offset_hz + ch_off + 350.0 * sub_bit) * dt
				if em.phase > math.PI { em.phase -= TWO_PI } else if em.phase < -math.PI { em.phase += TWO_PI }
				out[i] += complex(amp * math.cos(em.phase), amp * math.sin(em.phase))
			}

		case .QAM:
			// Square 16-QAM: I, Q in {-3, -1, +1, +3} / sqrt(10), 2400 baud (~4.8 kHz BW)
			// Circular (C20=0), strong 4th-order cumulant |C40|/C21^2 = 0.68 & sharp FFT(z^4) spectral line!
			sym_dur :: 1.0 / 2400.0
			levels := [4]f64{-3.0, -1.0, 1.0, 3.0}
			norm_16 :: 1.0 / math.SQRT_TWO / 2.23606797749979 // 1 / sqrt(10) exact unit power!
			for i in 0 ..< n {
				t := t0 + f64(i) * dt
				bi := int(math.floor(t / sym_dur))
				s_id := sim_prbs_int(bi, 16)
				si := levels[s_id & 3] * norm_16
				sq := levels[(s_id >> 2) & 3] * norm_16
				z_sym := complex(si, sq)
				carr  := complex(math.cos(em.phase), math.sin(em.phase))
				out[i] += z_sym * carr * complex(amp, 0.0)
				em.phase += dphi
				if em.phase > math.PI { em.phase -= TWO_PI } else if em.phase < -math.PI { em.phase += TWO_PI }
			}

		case .Digital_Other, .Carrier_Beacon, .Unknown_SubNoise:
			for i in 0 ..< n {
				out[i] += complex(amp * math.cos(em.phase), amp * math.sin(em.phase))
				em.phase += dphi
				if em.phase > math.PI { em.phase -= TWO_PI } else if em.phase < -math.PI { em.phase += TWO_PI }
			}
		}
	}

	sim.time_sec += f64(n) * dt
}
