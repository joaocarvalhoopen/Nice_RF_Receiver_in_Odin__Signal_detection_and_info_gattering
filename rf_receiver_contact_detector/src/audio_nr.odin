// 3-Level Audio Noise Reduction Engine (f64 / complex128, From Scratch)
//
// Operates on 24,000 Hz f64 demodulated audio to extract intelligible speech
// and Morse code from heavy radio static:
//
//   Level 0 (OFF):    Bypass (raw demodulated audio)
//   Level 1 (LIGHT):  Gentle voice BPF (250-3200 Hz) + mild Ephraim-Malah
//                     decision-directed MMSE-Wiener spectral denoiser (~12 dB NR)
//   Level 2 (MEDIUM): Tight voice BPF (300-2700 Hz) + 50/100 Hz mains hum notch
//                     + medium Wiener spectral denoiser (~20 dB NR)
//   Level 3 (HEAVY):  Archaeological vocal formant BPF (320-2350 Hz) + 50/100 Hz
//                     notch + aggressive Wiener denoiser + smooth speech-presence
//                     energy gate (~30 dB NR)
//
// Mathematical Formulation (plain ASCII):
//   Overlap-Add STFT (N = 512, 50% Hann overlap, bin width = 46.875 Hz):
//     gamma[k] = |Y[k]|^2 / P_noise[k]                      (a posteriori SNR)
//     xi[k]    = beta * (|X_prev[k]|^2 / P_noise[k])        (decision-directed
//                + (1 - beta) * max(gamma[k] - 1, 0)         a priori SNR)
//     G[k]     = max(G_min, xi[k] / (xi[k] + alpha_nr))     (Wiener gain)
//   Decision-directed smoothing (beta = 0.96) suppresses "musical noise" artifacts!

package main

import "core:math"

// Holds state for the two-stage 24 kS/s voice noise reduction engine (biquad cascade + 512-pt MMSE-Wiener STFT).
Audio_NR :: struct {
	sample_rate_hz : f64,
	level          : Noise_Reduction_Level,

	// Stage 1: Voice bandpass (narrowband), hi-fi FM rolloff (WBFM), & European 50/100 Hz mains hum notches
	hpf_l1, lpf_l1       : Biquad_f64,
	hpf_l2, lpf_l2       : Biquad_f64,
	hpf_l3, lpf_l3       : Biquad_f64,
	hpf_wb_l2, lpf_wb_l2 : Biquad_f64, // WBFM L2 hi-fi rolloff (80..7500 Hz)
	hpf_wb_l3, lpf_wb_l3 : Biquad_f64, // WBFM L3 adjacent-splatter rolloff (150..4500 Hz)
	notch_50             : Biquad_f64,
	notch_100            : Biquad_f64,

	// Stage 2: 50% overlap-add 512-pt STFT Ephraim-Malah MMSE-Wiener denoiser
	plan           : FFT_Plan,
	win            : Window_Data,
	hop            : int,

	in_buf         : [AUDIO_NR_FFT_SIZE]f64,
	in_fill        : int,
	ola_tail       : [AUDIO_NR_FFT_SIZE / 2]f64,
	out_queue      : [AUDIO_NR_FFT_SIZE * 2]f64,
	out_read       : int,
	out_write      : int,

	fft_buf        : [AUDIO_NR_FFT_SIZE]complex128,
	noise_psd      : [AUDIO_NR_FFT_SIZE]f64,
	prev_clean_psd : [AUDIO_NR_FFT_SIZE]f64,
	frame_count    : u64,
	speech_gate    : f64, // Smoothed speech presence gain for Level 3
}

// Allocates FFT/window plans and initializes voice bandpass, 50/100 Hz hum notches, and STFT buffers.
audio_nr_init :: proc(initial_level: Noise_Reduction_Level = .Light) -> Audio_NR {
	fs :: CHANNEL_RATE_HZ
	nr := Audio_NR{
		sample_rate_hz = fs,
		level          = initial_level,
		hpf_l1         = biquad_highpass(fs, 250.0, 0.707),
		lpf_l1         = biquad_lowpass(fs, 3200.0, 0.707),
		hpf_l2         = biquad_highpass(fs, 300.0, 0.85),
		lpf_l2         = biquad_lowpass(fs, 2700.0, 0.85),
		hpf_l3         = biquad_highpass(fs, 330.0, 1.0),
		lpf_l3         = biquad_lowpass(fs, 2350.0, 1.0),
		hpf_wb_l2      = biquad_highpass(fs, 80.0, 0.707),
		lpf_wb_l2      = biquad_lowpass(fs, 7500.0, 0.707),
		hpf_wb_l3      = biquad_highpass(fs, 150.0, 0.80),
		lpf_wb_l3      = biquad_lowpass(fs, 4500.0, 0.80),
		notch_50       = biquad_notch(fs, 50.0, 8.0),
		notch_100      = biquad_notch(fs, 100.0, 8.0),
		plan           = fft_plan_init(AUDIO_NR_FFT_SIZE),
		win            = window_init(AUDIO_NR_FFT_SIZE, .Hann),
		hop            = AUDIO_NR_FFT_SIZE / 2,
		speech_gate    = 1.0,
	}
	for i in 0 ..< AUDIO_NR_FFT_SIZE {
		nr.noise_psd[i] = 1e-6
		nr.prev_clean_psd[i] = 1e-6
	}
	return nr
}

// Releases heap allocations owned by Audio_NR and zeroes the structure.
audio_nr_destroy :: proc(nr: ^Audio_NR) {
	fft_plan_destroy(&nr.plan)
	window_destroy(&nr.win)
	nr^ = {}
}

// Resets all biquad delay registers, overlap-add queues, and noise PSD estimates to clean defaults.
audio_nr_reset :: proc(nr: ^Audio_NR) {
	biquad_reset(&nr.hpf_l1); biquad_reset(&nr.lpf_l1)
	biquad_reset(&nr.hpf_l2); biquad_reset(&nr.lpf_l2)
	biquad_reset(&nr.hpf_l3); biquad_reset(&nr.lpf_l3)
	biquad_reset(&nr.hpf_wb_l2); biquad_reset(&nr.lpf_wb_l2)
	biquad_reset(&nr.hpf_wb_l3); biquad_reset(&nr.lpf_wb_l3)
	biquad_reset(&nr.notch_50); biquad_reset(&nr.notch_100)
	nr.in_fill = 0
	nr.out_read = 0
	nr.out_write = 0
	nr.frame_count = 0
	nr.speech_gate = 1.0
	for i in 0 ..< AUDIO_NR_FFT_SIZE / 2 { nr.ola_tail[i] = 0.0 }
	for i in 0 ..< AUDIO_NR_FFT_SIZE {
		nr.noise_psd[i] = 1e-6
		nr.prev_clean_psd[i] = 1e-6
	}
}

// Process block of 24 kS/s f64 audio in-place with currently selected NR level.
//   - bypass_voice_bpf: skips fixed Stage 1 bandpass when user Custom Filter or Final Audio BPF is active!
//   - wideband_hifi:    uses full-band/hi-fi curves tailored for WBFM Broadcast Stereo & Mono!
audio_nr_process_block :: proc(
	nr               : ^Audio_NR,
	samples          : []f64,
	level            : Noise_Reduction_Level,
	bypass_voice_bpf : bool = false,
	wideband_hifi    : bool = false,
) {
	nr.level = level
	if level == .Off || len(samples) == 0 {
		return
	}

	// Stage 1: Time-domain voice/hi-fi bandpass & mains hum notch cascade
	switch level {
	case .Off:
		return
	case .Light:
		// In WBFM hi-fi mode, L1-LIGHT preserves full 20..11800 Hz music bandwidth and relies purely on MMSE-Wiener STFT!
		if !bypass_voice_bpf && !wideband_hifi {
			for i in 0 ..< len(samples) {
				s := biquad_process(&nr.hpf_l1, samples[i])
				samples[i] = biquad_process(&nr.lpf_l1, s)
			}
		}
	case .Medium:
		for i in 0 ..< len(samples) {
			s := biquad_process(&nr.notch_50, samples[i])
			s = biquad_process(&nr.notch_100, s)
			if !bypass_voice_bpf {
				if wideband_hifi {
					s = biquad_process(&nr.hpf_wb_l2, s)
					s = biquad_process(&nr.lpf_wb_l2, s)
				} else {
					s = biquad_process(&nr.hpf_l2, s)
					s = biquad_process(&nr.lpf_l2, s)
				}
			}
			samples[i] = s
		}
	case .Heavy:
		for i in 0 ..< len(samples) {
			s := biquad_process(&nr.notch_50, samples[i])
			s = biquad_process(&nr.notch_100, s)
			if !bypass_voice_bpf {
				if wideband_hifi {
					s = biquad_process(&nr.hpf_wb_l3, s)
					s = biquad_process(&nr.lpf_wb_l3, s)
				} else {
					s = biquad_process(&nr.hpf_l3, s)
					s = biquad_process(&nr.lpf_l3, s)
				}
			}
			samples[i] = s
		}
	}

	// Stage 2: Overlap-Add STFT Ephraim-Malah MMSE-Wiener Spectral Denoiser
	q_mask := len(nr.out_queue) - 1
	hop := nr.hop
	n_fft := AUDIO_NR_FFT_SIZE

	for i in 0 ..< len(samples) {
		nr.in_buf[nr.in_fill] = samples[i]
		nr.in_fill += 1

		if nr.in_fill == n_fft {
			audio_nr_process_stft_frame(nr, level)
			// Shift input buffer by hop (50% overlap)
			copy(nr.in_buf[0:n_fft - hop], nr.in_buf[hop:n_fft])
			nr.in_fill = n_fft - hop
		}

		// Pull one sample from OLA output queue (256-sample latency = 10.6 ms)
		if nr.out_read != nr.out_write {
			samples[i] = nr.out_queue[nr.out_read]
			nr.out_read = (nr.out_read + 1) & q_mask
		}
	}
}

// Executes one 512-pt Hann-windowed STFT frame using decision-directed Ephraim-Malah MMSE-Wiener gain.
audio_nr_process_stft_frame :: proc(nr: ^Audio_NR, level: Noise_Reduction_Level) {
	n := AUDIO_NR_FFT_SIZE
	hop := nr.hop
	w := nr.win.coeffs

	// Apply analysis Hann window (note: sqrt-Hann or analysis-only Hann with 50% overlap sums to 1.0!)
	for i in 0 ..< n {
		nr.fft_buf[i] = complex(nr.in_buf[i] * w[i], 0.0)
	}
	fft_execute(&nr.plan, nr.fft_buf[:], false)

	nr.frame_count += 1

	// Level-dependent Wiener parameters
	alpha_over : f64 // Oversubtraction / Wiener aggressiveness
	g_min      : f64 // Spectral floor (prevents dead silence / robotic artifacts)
	beta_dd    : f64 // Decision-directed smoothing (higher = less musical noise)
	switch level {
	case .Off:
		alpha_over = 0.0; g_min = 1.0; beta_dd = 0.90
	case .Light:
		alpha_over = 1.1; g_min = 0.25; beta_dd = 0.94
	case .Medium:
		alpha_over = 2.2; g_min = 0.10; beta_dd = 0.96
	case .Heavy:
		alpha_over = 3.8; g_min = 0.03; beta_dd = 0.97
	}

	// Compute per-bin GO-OS-CFAR broadband noise floor across [0 .. N/2] (12-bin left/right wings, +/-1 guard).
	// Prevents continuous music, tones, or speech present when NR starts from poisoning nr.noise_psd[k]!
	half_n := n / 2
	p_half: [AUDIO_NR_FFT_SIZE / 2 + 1]f64
	go_floor: [AUDIO_NR_FFT_SIZE / 2 + 1]f64
	for k in 0 ..< half_n + 1 {
		z := nr.fft_buf[k]
		p_half[k] = real(z) * real(z) + imag(z) * imag(z)
	}
	os_wing_est :: proc(arr: []f64, lo, hi: int) -> (f64, bool) {
		cnt := hi - lo + 1
		if cnt < 4 {
			return 0.0, false
		}
		tmp: [16]f64
		m := min(cnt, 16)
		for idx in 0 ..< m {
			v := arr[lo + idx]
			j := idx
			for j > 0 && tmp[j - 1] > v {
				tmp[j] = tmp[j - 1]
				j -= 1
			}
			tmp[j] = v
		}
		// 37.5th percentile of Exp(1) is -ln(1 - 0.375) = 0.4700 -> scale by 2.13 for unbiased mean noise PSD
		pos := (m * 3) / 8
		return tmp[pos] * 2.13, true
	}
	for k in 0 ..< half_n + 1 {
		l_est, ok_l := os_wing_est(p_half[:], max(1, k - 13), min(half_n, k - 2))
		r_est, ok_r := os_wing_est(p_half[:], max(1, k + 2),  min(half_n, k + 13))
		if ok_l && ok_r {
			go_floor[k] = max(l_est, r_est)
		} else if ok_l {
			go_floor[k] = l_est
		} else if ok_r {
			go_floor[k] = r_est
		} else {
			go_floor[k] = p_half[k]
		}
		if go_floor[k] < 1e-18 { go_floor[k] = 1e-18 }
	}

	// Track per-bin noise floor and compute Wiener gain
	voice_snr_sum := 0.0
	voice_bins := 0
	bin_hz := nr.sample_rate_hz / f64(n)

	for k in 0 ..< n {
		km := k if k <= half_n else n - k
		z := nr.fft_buf[k]
		p := p_half[km]
		fl := go_floor[km]

		if nr.frame_count <= 6 {
			// Rapid initial noise floor bootstrap (first ~60 ms), capped by GO-OS-CFAR broadband floor
			// so live music/voice/tones at NR start are never mistaken for background static!
			p_boot := min(p, 1.5 * fl)
			nr.noise_psd[k] = (nr.noise_psd[k] * f64(nr.frame_count - 1) + p_boot) / f64(nr.frame_count)
			nr.prev_clean_psd[k] = p
		} else {
			// Asymmetric minimum-statistics noise tracker with GO-OS-CFAR upper guard:
			// Tracks downward rapidly when noise drops, upward very slowly during pauses,
			// and freezes upward adaptation when bin is clearly speech/music (> 2.2x noise floor).
			np := nr.noise_psd[k]
			if p < np {
				nr.noise_psd[k] = 0.85 * np + 0.15 * p
			} else if p < np * 2.2 {
				nr.noise_psd[k] = min(0.992 * np + 0.008 * p, 1.8 * fl)
			} else {
				// Very gentle drift tracking, strictly capped by broadband local floor
				nr.noise_psd[k] = min(0.9993 * np + 0.0007 * p, 1.8 * fl)
			}
		}

		np := max(1e-18, nr.noise_psd[k])
		gamma := p / np
		xi_inst := max(0.0, gamma - 1.0)
		xi := beta_dd * (nr.prev_clean_psd[k] / np) + (1.0 - beta_dd) * xi_inst

		// Generalized Ephraim-Malah / Wiener gain
		g := xi / (xi + alpha_over)
		if g < g_min { g = g_min }
		if g > 1.0   { g = 1.0 }

		// Track voice-band SNR (300 .. 2500 Hz) for Level 3 speech-presence gate
		fk := f64(k) * bin_hz
		if fk >= 300.0 && fk <= 2500.0 {
			voice_snr_sum += gamma
			voice_bins += 1
		}

		nr.fft_buf[k] = complex(real(z) * g, imag(z) * g)
		nr.prev_clean_psd[k] = p * g * g
	}

	// Level 3 smooth broadband speech-presence gate (attenuates dead inter-syllable hiss)
	gate_mult := 1.0
	if level == .Heavy && voice_bins > 0 {
		avg_gamma := voice_snr_sum / f64(voice_bins)
		target_gate := 1.0 if avg_gamma > 1.65 else 0.18
		if target_gate > nr.speech_gate {
			nr.speech_gate = 0.55 * nr.speech_gate + 0.45 * target_gate // Fast open on speech onset
		} else {
			nr.speech_gate = 0.92 * nr.speech_gate + 0.08 * target_gate // Smooth close on pause
		}
		gate_mult = nr.speech_gate
	}

	// Inverse FFT back to time domain
	fft_execute(&nr.plan, nr.fft_buf[:], true)

	// 50% overlap-add with analysis-only Hann window: w[n] + w[n + N/2] = 1.0 exactly!
	q_mask := len(nr.out_queue) - 1
	for i in 0 ..< hop {
		s := (real(nr.fft_buf[i]) + nr.ola_tail[i]) * gate_mult
		s = math.clamp(s, -1.0, 1.0)
		nr.out_queue[nr.out_write] = s
		nr.out_write = (nr.out_write + 1) & q_mask
		nr.ola_tail[i] = real(nr.fft_buf[i + hop])
	}
}
