// Wideband Welch PSD, OS-CFAR Noise Floor, Spectral Kurtosis,
// Matched-Bandwidth Sub-Noise Integrator, and QRSS Zoom Engine (f64 / complex128)
//
// Core Mathematical Principles (plain ASCII):
//
// 1. Radiometric Energy Integration:
//      Gain_dB = 5 * log10(B * T)
//    Over M_eff independent time averages and L_indep = L / ENBW_bins
//    independent frequency bins, the noise floor standard deviation drops as:
//      sigma_noise = N_band / sqrt(L_indep * M_eff)
//    Thus a weak signal with channel SNR_lin = P_sig / P_noise << 1 produces:
//      Z = (E_band - N_band) / sigma_noise = SNR_lin * sqrt(L_indep * M_eff)
//    Example: SSB (B = 2400 Hz), T = 10 s -> B*T = 24000, sqrt(B*T) = 155.
//    At SNR = -12 dB (SNR_lin = 0.0631), Z = 0.0631 * 155 = 9.8 sigma!
//
// 2. Nita-Gary Spectral Kurtosis (SNR-Wall Immune!):
//      SK[k] = ((M + 1) / (M - 1)) * (M * sum(P_m[k]^2) / (sum(P_m[k]))^2 - 1)
//    For circular complex Gaussian noise, P_m[k] is exponentially distributed,
//    so E[SK[k]] = 1.0 regardless of noise floor level or drift.
//      SK[k] < 0.75  -> constant-amplitude discrete carrier (AM / FM pause / beacon)
//      SK[k] > 1.25  -> non-Gaussian intermittent energy (SSB voice / CW / FT8)
//
// 3. OS-CFAR Noise Floor Estimator:
//    Uses a sliding 35th-percentile order statistic across frequency with
//    chi-squared bias correction for M_eff averaged frames, preventing strong
//    signals from contaminating the baseline while tracking IF filter shape.

package main

import "core:math"
import "core:slice"

// Matched-filter bandwidth templates (Hz) for archaeological band sweeping (narrow CW/FT8 through wide OFDM/DSSS/FHSS & WBFM)
MATCHED_BW_TEMPLATES :: [7]f64{150.0, 500.0, 2400.0, 6000.0, 12500.0, 28_000.0, 150_000.0}

// One compressed history row storing excess Z-score, calibrated power (dBm), and SNR (dB) per column.
Waterfall_Row :: struct {
	timestamp_ms : i64,
	center_hz    : f64,
	span_hz      : f64,
	cols         : int,
	excess_z     : [MAX_WATERFALL_COLS]f64,
	power_db     : [MAX_WATERFALL_COLS]f64,
	snr_db       : [MAX_WATERFALL_COLS]f64,
}

// Wideband 16384-pt 50%-overlap Welch PSD, Spectral Kurtosis, OS-CFAR, Matched-BW, and Waterfall engine.
Spectrum_Engine :: struct {
	fft_size       : int,
	sample_rate_hz : f64,
	center_freq_hz : f64,
	bin_hz         : f64,
	integration_s  : f64,

	plan           : FFT_Plan,
	win            : Window_Data,

	// 50% overlap input staging buffer
	ring_in        : []complex128,
	ring_fill      : int,
	hop_size       : int,

	// Working FFT buffers
	fft_buf        : []complex128,
	raw_psd        : []f64,
	shifted_psd    : []f64,

	// Radiometric exponential/sliding integrators (DC-centered, index 0 = -fs/2)
	psd_avg        : []f64, // Long-time integrated PSD (linear power per bin)
	psd_sq_avg     : []f64, // Integrated P^2 for Spectral Kurtosis
	psd_fast       : []f64, // Fast ~120 ms PSD for 50-100 ms ON/OFF activity
	psd_peak       : []f64, // Decaying peak-hold PSD
	sk_map         : []f64, // Per-bin Nita-Gary Spectral Kurtosis (1.0 = Gaussian noise)
	noise_floor    : []f64, // OS-CFAR local noise floor per bin (linear power)
	bin_z          : []f64, // Per-bin excess Z-score

	// Matched-bandwidth best archaeological score per bin
	matched_z      : []f64, // Maximum Z-score across bandwidth templates
	matched_snr_db : []f64, // Calibrated channel SNR in dB (negative below noise floor!)
	matched_bw_hz  : []f64, // Best-matching template bandwidth at each bin

	// Prefix sum scratch buffers for O(N) matched-bandwidth boxcar convolution
	prefix_psd     : []f64,
	prefix_noise   : []f64,
	prefix_skdev   : []f64,

	// Coherent complex FFT snapshots (last K shifted frames for cyclostationary sideband analysis)
	coh_frames     : [][]complex128,
	coh_head       : int,
	coh_count      : int,

	// Frame accounting & dBm calibration
	total_frames    : u64,
	eff_averages    : f64, // Effective independent averages M_eff
	noise_floor_db  : f64, // Global median noise floor (dBFS/bin)
	noise_floor_dbm : f64, // Calibrated median noise floor (dBm/bin)
	noise_psd_dbhz  : f64, // Global noise density (dBFS/Hz)
	dbm_offset_db   : f64, // Additive dBFS -> dBm calibration offset (= total_gr_db - 45.0 + cal)

	// Waterfall history (heap-allocated to keep Spectrum_Engine small on stack)
	wf_rows        : []Waterfall_Row,
	wf_head        : int,
	wf_count       : int,
}

COH_FRAME_HISTORY :: 16

// Allocates FFT/window plans, integrators, prefix-sum buffers, coherent frame ring, and waterfall storage.
spectrum_init :: proc(fft_size: int, sample_rate_hz: f64, center_freq_hz: f64, integration_s: f64) -> Spectrum_Engine {
	se := Spectrum_Engine{
		fft_size       = fft_size,
		sample_rate_hz = sample_rate_hz,
		center_freq_hz = center_freq_hz,
		bin_hz         = sample_rate_hz / f64(fft_size),
		integration_s  = max(0.5, integration_s),
		plan           = fft_plan_init(fft_size),
		win            = window_init(fft_size, .Blackman_Harris_4),
		ring_in        = make([]complex128, fft_size),
		hop_size       = fft_size / 2,
		fft_buf        = make([]complex128, fft_size),
		raw_psd        = make([]f64, fft_size),
		shifted_psd    = make([]f64, fft_size),
		psd_avg        = make([]f64, fft_size),
		psd_sq_avg     = make([]f64, fft_size),
		psd_fast       = make([]f64, fft_size),
		psd_peak       = make([]f64, fft_size),
		sk_map         = make([]f64, fft_size),
		noise_floor    = make([]f64, fft_size),
		bin_z          = make([]f64, fft_size),
		matched_z      = make([]f64, fft_size),
		matched_snr_db = make([]f64, fft_size),
		matched_bw_hz  = make([]f64, fft_size),
		prefix_psd     = make([]f64, fft_size + 1),
		prefix_noise   = make([]f64, fft_size + 1),
		prefix_skdev   = make([]f64, fft_size + 1),
		coh_frames     = make([][]complex128, COH_FRAME_HISTORY),
		noise_floor_db  = -120.0,
		noise_floor_dbm = -130.0,
		dbm_offset_db   = -10.0,
		noise_psd_dbhz = -140.0,
		wf_rows        = make([]Waterfall_Row, MAX_WATERFALL_ROWS),
	}
	for i in 0 ..< COH_FRAME_HISTORY {
		se.coh_frames[i] = make([]complex128, fft_size)
	}
	for i in 0 ..< fft_size {
		se.sk_map[i] = 1.0
	}
	return se
}

// Frees all heap allocations owned by Spectrum_Engine.
spectrum_destroy :: proc(se: ^Spectrum_Engine) {
	fft_plan_destroy(&se.plan)
	window_destroy(&se.win)
	delete(se.ring_in)
	delete(se.fft_buf)
	delete(se.raw_psd)
	delete(se.shifted_psd)
	delete(se.psd_avg)
	delete(se.psd_sq_avg)
	delete(se.psd_fast)
	delete(se.psd_peak)
	delete(se.sk_map)
	delete(se.noise_floor)
	delete(se.bin_z)
	delete(se.matched_z)
	delete(se.matched_snr_db)
	delete(se.matched_bw_hz)
	delete(se.prefix_psd)
	delete(se.prefix_noise)
	delete(se.prefix_skdev)
	for f in se.coh_frames {
		delete(f)
	}
	delete(se.coh_frames)
	delete(se.wf_rows)
	se^ = {}
}

// Reset integration accumulators cleanly (must be called after retune or gain change!)
spectrum_reset_integration :: proc(se: ^Spectrum_Engine, new_sample_rate_hz: f64, new_center_hz: f64) {
	se.sample_rate_hz = new_sample_rate_hz
	se.center_freq_hz = new_center_hz
	se.bin_hz = new_sample_rate_hz / f64(se.fft_size)
	se.ring_fill = 0
	se.total_frames = 0
	se.eff_averages = 0.0
	se.coh_head = 0
	se.coh_count = 0
	for i in 0 ..< se.fft_size {
		se.psd_avg[i]        = 0.0
		se.psd_sq_avg[i]     = 0.0
		se.psd_fast[i]       = 0.0
		se.psd_peak[i]       = 0.0
		se.sk_map[i]         = 1.0
		se.noise_floor[i]    = 0.0
		se.bin_z[i]          = 0.0
		se.matched_z[i]      = 0.0
		se.matched_snr_db[i] = -30.0
		se.matched_bw_hz[i]  = 0.0
	}
}

// Convert frequency (Hz) to DC-centered FFT bin index.
spectrum_freq_to_bin :: proc(se: ^Spectrum_Engine, freq_hz: f64) -> int {
	offset := freq_hz - se.center_freq_hz
	f_idx := offset / se.bin_hz + f64(se.fft_size / 2)
	return int(math.round(f_idx))
}

// Converts a DC-centered FFT bin index [0..N-1] to absolute RF frequency in Hz.
spectrum_bin_to_freq :: proc(se: ^Spectrum_Engine, bin: int) -> f64 {
	return se.center_freq_hz + (f64(bin) - f64(se.fft_size / 2)) * se.bin_hz
}

// Feed complex128 baseband samples; returns number of FFT frames computed.
spectrum_push_samples :: proc(se: ^Spectrum_Engine, samples: []complex128) -> int {
	n := se.fft_size
	hop := se.hop_size
	frames_done := 0
	src_idx := 0
	src_len := len(samples)

	for src_idx < src_len {
		need := n - se.ring_fill
		avail := src_len - src_idx
		take := min(need, avail)
		copy(se.ring_in[se.ring_fill:se.ring_fill + take], samples[src_idx:src_idx + take])
		se.ring_fill += take
		src_idx += take

		if se.ring_fill == n {
			spectrum_process_frame(se)
			frames_done += 1
			// 50% overlap shift
			copy(se.ring_in[0:n - hop], se.ring_in[hop:n])
			se.ring_fill = n - hop
		}
	}
	return frames_done
}

// Process one windowed FFT frame and update radiometric & spectral kurtosis accumulators.
spectrum_process_frame :: proc(se: ^Spectrum_Engine) {
	n := se.fft_size
	w := se.win.coeffs
	for i in 0 ..< n {
		z := se.ring_in[i]
		wi := w[i]
		se.fft_buf[i] = complex(real(z) * wi, imag(z) * wi)
	}

	fft_execute(&se.plan, se.fft_buf, false)

	// Store DC-centered coherent complex FFT frame for cyclostationary analysis
	coh_dst := se.coh_frames[se.coh_head]
	fft_shift_complex(se.fft_buf, coh_dst)
	se.coh_head = (se.coh_head + 1) % COH_FRAME_HISTORY
	if se.coh_count < COH_FRAME_HISTORY {
		se.coh_count += 1
	}

	// Calibrated tone-power PSD: |X[k]|^2 / (sum(w))^2
	norm := se.win.norm_tone
	for i in 0 ..< n {
		z := coh_dst[i]
		se.shifted_psd[i] = (real(z) * real(z) + imag(z) * imag(z)) * norm
	}

	// Suppress narrow Zero-IF residual DC bin by interpolating neighbors
	dc := n / 2
	if dc >= 2 && dc + 2 < n {
		se.shifted_psd[dc] = 0.5 * (se.shifted_psd[dc - 2] + se.shifted_psd[dc + 2])
		se.shifted_psd[dc - 1] = 0.5 * (se.shifted_psd[dc - 2] + se.shifted_psd[dc])
		se.shifted_psd[dc + 1] = 0.5 * (se.shifted_psd[dc] + se.shifted_psd[dc + 2])
	}

	se.total_frames += 1

	// Determine exponential averaging factor matching integration_s
	frame_dt := f64(se.hop_size) / se.sample_rate_hz
	target_frames := max(2.0, se.integration_s / max(1e-6, frame_dt))
	alpha := 1.0 / math.min(f64(se.total_frames), target_frames)
	one_m_a := 1.0 - alpha

	// Fast ~120 ms tracker for high-granularity ON/OFF state changes
	fast_frames := max(1.0, 0.12 / max(1e-6, frame_dt))
	alpha_fast := 1.0 / math.min(f64(se.total_frames), fast_frames)
	one_m_af := 1.0 - alpha_fast

	// Effective independent non-overlapping frames M_eff (50% Blackman-Harris overlap ~= 0.85x independent)
	// For EMA with parameter alpha, equivalent rectangular window length is (2 - alpha) / alpha
	ema_frames := (2.0 - alpha) / alpha
	se.eff_averages = max(1.0, math.min(f64(se.total_frames), ema_frames) * 0.65)

	if se.total_frames == 1 {
		for i in 0 ..< n {
			p := se.shifted_psd[i]
			se.psd_avg[i]    = p
			se.psd_sq_avg[i] = p * p
			se.psd_fast[i]   = p
			se.psd_peak[i]   = p
		}
	} else {
		for i in 0 ..< n {
			p := se.shifted_psd[i]
			se.psd_avg[i]    = one_m_a * se.psd_avg[i] + alpha * p
			se.psd_sq_avg[i] = one_m_a * se.psd_sq_avg[i] + alpha * (p * p)
			se.psd_fast[i]   = one_m_af * se.psd_fast[i] + alpha_fast * p
			if p > se.psd_peak[i] {
				se.psd_peak[i] = p
			} else {
				se.psd_peak[i] = 0.985 * se.psd_peak[i] + 0.015 * p
			}
		}
	}
}

// Compute OS-CFAR noise floor, Spectral Kurtosis map, and Matched-Bandwidth Z-score/SNR maps.
// Called at display/detection cadence (e.g. every 100-500 ms or 1-2 s).
spectrum_analyze :: proc(se: ^Spectrum_Engine) {
	if se.total_frames == 0 {
		return
	}
	n := se.fft_size
	m_eff := max(1.0, se.eff_averages)

	// 1. Nita-Gary Spectral Kurtosis per bin:
	//    Using EMA moments E[P] = psd_avg, E[P^2] = psd_sq_avg:
	//    For circular complex Gaussian noise, E[P^2] / (E[P])^2 = 2 -> SK = ratio - 1 = 1.0
	for i in 0 ..< n {
		mu := se.psd_avg[i]
		if mu > 1e-22 && se.total_frames >= 6 {
			ratio := se.psd_sq_avg[i] / (mu * mu)
			sk := math.clamp(ratio - 1.0, 0.0, 25.0)
			se.sk_map[i] = sk
		} else {
			se.sk_map[i] = 1.0
		}
	}

	// 2. OS-CFAR Noise Floor estimation using block 35th-percentile order statistics
	//    Divide spectrum into local segments of 128 bins; take 35th percentile of each
	//    segment (robust against signals occupying up to 50% of a segment!), correct
	//    the percentile-to-mean bias for Gamma(M_eff, 1/M_eff), then linearly interpolate
	//    and smooth across bins.
	//    Wide 512-bin segments (~18.75 kHz @ 600 kS/s, ~187.5 kHz @ 6 MS/s) + 7-segment
	//    median smoothing (~131 kHz / 1.31 MHz window) guarantees wideband OFDM/DSSS/FHSS
	//    and WBFM transmitters can NEVER bias their own OS-CFAR noise floor!
	seg_len :: 512
	num_segs := max(1, n / seg_len)
	seg_vals := make([]f64, num_segs)
	defer delete(seg_vals)
	tmp_seg: [seg_len]f64

	// Exact bias correction factor from 35th percentile of Gamma(k=M_eff, theta=1/M_eff) to mean 1.0:
	// By Wilson-Hilferty approximation, Q_p / mean ~= (1 - 1/(9k) + z_p / sqrt(9k))^3
	// For p = 0.35, standard normal quantile z_0.35 = -0.385320466
	k_eff := max(1.0, m_eff)
	wh := 1.0 - 1.0 / (9.0 * k_eff) - 0.385320466 / math.sqrt(9.0 * k_eff)
	p35_ratio := max(0.25, wh * wh * wh)
	// For k=1 (exact exponential), Q_0.35 = -ln(0.65) = 0.43078
	if k_eff < 1.5 {
		p35_ratio = 0.430782916
	}
	bias_corr := 1.0 / p35_ratio

	for s in 0 ..< num_segs {
		base := s * seg_len
		for j in 0 ..< seg_len {
			tmp_seg[j] = se.psd_avg[base + j]
		}
		slice.sort(tmp_seg[:])
		// 35th percentile index
		p_idx := (seg_len * 35) / 100
		seg_vals[s] = max(1e-20, tmp_seg[p_idx] * bias_corr)
	}

	// Median-filter segment estimates (radius 3 -> 7-segment window) to eliminate wide signal bias
	seg_smooth := make([]f64, num_segs)
	defer delete(seg_smooth)
	for s in 0 ..< num_segs {
		win7: [7]f64
		cnt := 0
		for d in -3 ..= 3 {
			idx := math.clamp(s + d, 0, num_segs - 1)
			win7[cnt] = seg_vals[idx]
			cnt += 1
		}
		slice.sort(win7[:cnt])
		seg_smooth[s] = win7[cnt / 2]
	}

	// Interpolate smoothly to every bin
	for i in 0 ..< n {
		pos := (f64(i) - f64(seg_len) * 0.5) / f64(seg_len)
		s0 := math.clamp(int(math.floor(pos)), 0, num_segs - 1)
		s1 := math.clamp(s0 + 1, 0, num_segs - 1)
		frac := math.clamp(pos - f64(s0), 0.0, 1.0)
		se.noise_floor[i] = seg_smooth[s0] * (1.0 - frac) + seg_smooth[s1] * frac
	}

	// Global median noise floor (middle 80% passband)
	m_start := num_segs / 10
	m_end := num_segs - m_start
	if m_end > m_start {
		mid_copy := make([]f64, m_end - m_start)
		defer delete(mid_copy)
		copy(mid_copy, seg_smooth[m_start:m_end])
		slice.sort(mid_copy)
		med_nf := mid_copy[len(mid_copy) / 2]
		se.noise_floor_db = power_to_db(med_nf)
		se.noise_floor_dbm = se.noise_floor_db + se.dbm_offset_db
		// Convert bin power to PSD in dBFS/Hz (accounting for ENBW)
		bin_enbw_hz := se.bin_hz * se.win.enbw_bins
		se.noise_psd_dbhz = power_to_db(med_nf / max(1e-6, bin_enbw_hz))
	}

	// 3. Per-bin Z-score + Prefix sums for O(N) Matched-Bandwidth Sweep
	sqrt_m := math.sqrt(m_eff)
	se.prefix_psd[0]   = 0.0
	se.prefix_noise[0] = 0.0
	se.prefix_skdev[0] = 0.0
	for i in 0 ..< n {
		nf := max(1e-20, se.noise_floor[i])
		excess := (se.psd_avg[i] - nf) / nf
		se.bin_z[i] = excess * sqrt_m
		se.matched_z[i] = se.bin_z[i]
		se.matched_snr_db[i] = power_to_db(max(excess, 1e-6))
		se.matched_bw_hz[i] = se.bin_hz

		se.prefix_psd[i + 1]   = se.prefix_psd[i] + se.psd_avg[i]
		se.prefix_noise[i + 1] = se.prefix_noise[i] + nf
		se.prefix_skdev[i + 1] = se.prefix_skdev[i] + math.abs(se.sk_map[i] - 1.0)
	}

	// 4. Matched-Bandwidth Boxcar Convolver across canonical signal bandwidths:
	//    Reveals signals hidden at -5 to -18 dB SNR by integrating across exact BW!
	//    Guard: Only apply 150 kHz WBFM template when working rate >= 1.5 MHz (VHF scans),
	//    AND require the template's inner core to actually contain excess energy so a
	//    strong station's edge never creates phantom boxcar plateaus in adjacent empty channels!
	templates := MATCHED_BW_TEMPLATES
	for bw_hz in templates {
		if bw_hz > 50_000.0 && se.sample_rate_hz < 1_500_000.0 {
			continue
		}
		bins := int(math.round(bw_hz / se.bin_hz))
		if bins < 2 || bins > n / 8 {
			continue
		}
		half := bins / 2
		core_h := max(2, bins / 3)
		l_indep := max(1.0, f64(bins) / se.win.enbw_bins)
		tb_sqrt := math.sqrt(l_indep * m_eff)

		for i in half ..< (n - half) {
			lo := i - half
			hi := lo + bins
			e_band := se.prefix_psd[hi] - se.prefix_psd[lo]
			n_band := se.prefix_noise[hi] - se.prefix_noise[lo]
			if n_band <= 1e-20 {
				continue
			}

			// Inner-core gate ONLY for wide AM/FM templates (>= 5 kHz): prevents a strong
			// station from smearing wide boxcars into adjacent empty channels while leaving
			// asymmetric 2.4 kHz SSB (USB/LSB) and narrow digital modes completely untouched!
			if bw_hz >= 5000.0 {
				c0 := max(lo, i - core_h)
				c1 := min(hi, i + core_h)
				e_core := se.prefix_psd[c1] - se.prefix_psd[c0]
				n_core := se.prefix_noise[c1] - se.prefix_noise[c0]
				if n_core <= 1e-20 || e_core <= n_core {
					continue
				}
			}

			excess_ratio := (e_band - n_band) / n_band
			z_band := excess_ratio * tb_sqrt

			// Bonus from non-Gaussian Spectral Kurtosis anomaly inside the window (SNR-wall immune!)
			if se.total_frames >= 16 && bins >= 4 && excess_ratio > 0.005 {
				mean_sk_dev := (se.prefix_skdev[hi] - se.prefix_skdev[lo]) / f64(bins)
				expected_sk_noise := 1.15 / math.sqrt(max(2.0, m_eff))
				if mean_sk_dev > expected_sk_noise * 2.4 {
					z_sk := (mean_sk_dev - expected_sk_noise) / max(0.05, expected_sk_noise)
					z_band = math.max(z_band, math.min(z_sk * 1.5, 10.0))
				}
			}

			if z_band > se.matched_z[i] {
				se.matched_z[i] = z_band
				se.matched_snr_db[i] = power_to_db(max(excess_ratio, 1e-6))
				se.matched_bw_hz[i] = bw_hz
			}
		}
	}
}

// Record one compressed row into the waterfall history for display over [view_start_hz, view_stop_hz].
spectrum_push_waterfall :: proc(se: ^Spectrum_Engine, timestamp_ms: i64, view_start_hz, view_stop_hz: f64, cols: int) {
	if se.total_frames == 0 || cols <= 0 {
		return
	}
	c := min(cols, MAX_WATERFALL_COLS)
	row := &se.wf_rows[se.wf_head]
	row.timestamp_ms = timestamp_ms
	row.center_hz = 0.5 * (view_start_hz + view_stop_hz)
	row.span_hz = view_stop_hz - view_start_hz
	row.cols = c

	span := view_stop_hz - view_start_hz
	for col in 0 ..< c {
		f0 := view_start_hz + span * f64(col) / f64(c)
		f1 := view_start_hz + span * f64(col + 1) / f64(c)
		b0 := math.clamp(spectrum_freq_to_bin(se, f0), 0, se.fft_size - 1)
		b1 := math.clamp(spectrum_freq_to_bin(se, f1), b0 + 1, se.fft_size)

		max_z := -10.0
		max_p := 1e-20
		best_snr := -30.0
		for b in b0 ..< b1 {
			if se.matched_z[b] > max_z {
				max_z = se.matched_z[b]
				best_snr = se.matched_snr_db[b]
			}
			if se.psd_avg[b] > max_p { max_p = se.psd_avg[b] }
		}
		row.excess_z[col] = max_z
		row.power_db[col] = power_to_db(max_p) + se.dbm_offset_db // Stored in calibrated dBm!
		row.snr_db[col]   = best_snr
	}

	se.wf_head = (se.wf_head + 1) % MAX_WATERFALL_ROWS
	if se.wf_count < MAX_WATERFALL_ROWS {
		se.wf_count += 1
	}
}

// ---------------------------------------------------------------------------
// High-Resolution Selected-Channel Zoom Engine (24 kS/s -> 1.4648 Hz RBW!)
//   Captures 2.0 seconds of complex128 channel I/Q + computes QRSS Zoom PSD
//   for digging out -25 dB AM carriers, WSPR 1.46 Hz tones, FT8 6.25 Hz combs,
//   and full time-domain archaeological signatures (kurtosis, cepstrum, MME).
// ---------------------------------------------------------------------------

ZOOM_IQ_RING_LEN :: 48000 // 2.0 seconds at 24 kS/s

// High-resolution 24 kS/s channel IQ ring and 16384-pt QRSS Zoom FFT (1.46484375 Hz RBW).
Zoom_Engine :: struct {
	sample_rate_hz : f64,
	integration_s  : f64, // Synchronized radiometric QRSS averaging window (2..300 s)
	iq_ring        : []complex128,
	iq_head        : int,
	iq_count       : int,

	qrss_plan      : FFT_Plan,
	qrss_win       : Window_Data,
	qrss_buf       : []complex128,
	qrss_psd_avg   : []f64, // 16384-pt shifted PSD (1.46484375 Hz RBW!)
	qrss_frames    : u64,
	qrss_since_fft : int,
}

// Allocates 24 kS/s IQ ring and 16384-pt QRSS FFT plan and window.
zoom_init :: proc() -> Zoom_Engine {
	return Zoom_Engine{
		sample_rate_hz = CHANNEL_RATE_HZ,
		integration_s  = 10.0,
		iq_ring        = make([]complex128, ZOOM_IQ_RING_LEN),
		qrss_plan      = fft_plan_init(ZOOM_FFT_QRSS_SIZE),
		qrss_win       = window_init(ZOOM_FFT_QRSS_SIZE, .Blackman_Harris_4),
		qrss_buf       = make([]complex128, ZOOM_FFT_QRSS_SIZE),
		qrss_psd_avg   = make([]f64, ZOOM_FFT_QRSS_SIZE),
	}
}

// Releases all heap allocations owned by Zoom_Engine.
zoom_destroy :: proc(ze: ^Zoom_Engine) {
	delete(ze.iq_ring)
	fft_plan_destroy(&ze.qrss_plan)
	window_destroy(&ze.qrss_win)
	delete(ze.qrss_buf)
	delete(ze.qrss_psd_avg)
	ze^ = {}
}

// Clears channel IQ ring and averaged QRSS PSD accumulator on frequency change.
zoom_reset :: proc(ze: ^Zoom_Engine) {
	ze.iq_head = 0
	ze.iq_count = 0
	ze.qrss_frames = 0
	ze.qrss_since_fft = 0
	for i in 0 ..< len(ze.qrss_psd_avg) {
		ze.qrss_psd_avg[i] = 0.0
	}
}

// Appends new 24 kS/s channel IQ samples and triggers QRSS FFT updates periodically.
zoom_push_samples :: proc(ze: ^Zoom_Engine, samples: []complex128) {
	n_ring := len(ze.iq_ring)
	for z in samples {
		ze.iq_ring[ze.iq_head] = z
		ze.iq_head = (ze.iq_head + 1) % n_ring
		if ze.iq_count < n_ring {
			ze.iq_count += 1
		}
		ze.qrss_since_fft += 1
	}

	// Update 16384-pt QRSS zoom FFT every 8192 samples (50% overlap -> ~0.34 s)
	if ze.iq_count >= ZOOM_FFT_QRSS_SIZE && ze.qrss_since_fft >= ZOOM_FFT_QRSS_SIZE / 2 {
		ze.qrss_since_fft = 0
		zoom_compute_qrss_frame(ze)
	}
}

// Executes one 16384-pt Blackman-Harris QRSS Zoom FFT and updates exponential PSD average.
zoom_compute_qrss_frame :: proc(ze: ^Zoom_Engine) {
	n := ZOOM_FFT_QRSS_SIZE
	n_ring := len(ze.iq_ring)
	start := (ze.iq_head - n + n_ring) % n_ring
	w := ze.qrss_win.coeffs
	for i in 0 ..< n {
		z := ze.iq_ring[(start + i) % n_ring]
		wi := w[i]
		ze.qrss_buf[i] = complex(real(z) * wi, imag(z) * wi)
	}
	fft_execute(&ze.qrss_plan, ze.qrss_buf, false)

	ze.qrss_frames += 1
	// Scale QRSS exponential averaging window smoothly with integration_s (up to 300 s -> ~879 overlapped frames!)
	qrss_dt := f64(ZOOM_FFT_QRSS_SIZE / 2) / max(1.0, ze.sample_rate_hz) // 0.34133 s @ 24 kS/s
	target_qrss := math.clamp(max(2.0, ze.integration_s) / max(1e-6, qrss_dt), 4.0, 1200.0)
	alpha := 1.0 / math.min(f64(ze.qrss_frames), target_qrss)
	one_m_a := 1.0 - alpha
	norm := ze.qrss_win.norm_tone
	half := n / 2
	for i in 0 ..< n {
		// DC-shifted index
		src_i := (i + half) % n
		z := ze.qrss_buf[src_i]
		p := (real(z) * real(z) + imag(z) * imag(z)) * norm
		if ze.qrss_frames == 1 {
			ze.qrss_psd_avg[i] = p
		} else {
			ze.qrss_psd_avg[i] = one_m_a * ze.qrss_psd_avg[i] + alpha * p
		}
	}
}

// Copy most recent count samples chronologically into dst.
zoom_copy_recent_iq :: proc(ze: ^Zoom_Engine, dst: []complex128) -> int {
	cnt := min(len(dst), ze.iq_count)
	if cnt == 0 {
		return 0
	}
	n_ring := len(ze.iq_ring)
	start := (ze.iq_head - cnt + n_ring) % n_ring
	for i in 0 ..< cnt {
		dst[i] = ze.iq_ring[(start + i) % n_ring]
	}
	return cnt
}


// ---------------------------------------------------------------------------
// Peak-Lock Forward / Backward Frequency Seek Engine
// ---------------------------------------------------------------------------

// Searches integrated spectrum starting from cur_freq_hz in direction dir (+1 forward, -1 backward)
// within [lo_hz, hi_hz]. Leaves the current signal lobe (when skip_current=true), finds the next
// signal above threshold (respecting optional RF squelch_dbm), climbs across its contiguous lobe
// to locate its exact strongest peak point (with bandwidth-matched smoothing + sub-bin parabolic
// refinement), and returns (found, peak_freq_hz, peak_dbm, peak_snr_db, peak_z).
spectrum_seek_peak_in_span :: proc(
	se              : ^Spectrum_Engine,
	cur_freq_hz     : f64,
	dir             : int,
	lo_hz           : f64,
	hi_hz           : f64,
	demod           : Demod_Mode,
	squelch_enabled : bool,
	squelch_dbm     : f64,
	skip_current    : bool = true,
) -> (found: bool, peak_freq_hz: f64, peak_dbm: f64, peak_snr_db: f64, peak_z: f64) {
	if se.total_frames < 2 || se.fft_size < 64 || (dir != 1 && dir != -1) || se.bin_hz <= 0.0 {
		return false, 0.0, -200.0, -30.0, 0.0
	}
	// Ensure prefix sums & matched_z are fresh before sweeping
	if se.prefix_psd[se.fft_size] <= 0.0 {
		spectrum_analyze(se)
	}

	n := se.fft_size
	margin := max(4, n / 32)
	b_lo := math.clamp(spectrum_freq_to_bin(se, lo_hz), margin, n - margin - 1)
	b_hi := math.clamp(spectrum_freq_to_bin(se, hi_hz), margin, n - margin - 1)
	if b_hi <= b_lo + 4 {
		return false, 0.0, -200.0, -30.0, 0.0
	}

	// Select signal-class lobe & smoothing geometry
	min_skip_hz  := 5_500.0
	smooth_bw_hz := 1_800.0
	bridge_hz    := 2_500.0
	max_lobe_hz  := 20_000.0
	is_wbfm      := (demod == .WBFM || demod == .WBFM_Stereo)
	switch demod {
	case .WBFM, .WBFM_Stereo:
		min_skip_hz  = 135_000.0
		smooth_bw_hz = 40_000.0
		bridge_hz    = 35_000.0
		max_lobe_hz  = 220_000.0
	case .CW:
		min_skip_hz  = 450.0
		smooth_bw_hz = 150.0
		bridge_hz    = 250.0
		max_lobe_hz  = 1_500.0
	case .USB, .LSB:
		min_skip_hz  = 3_000.0
		smooth_bw_hz = 1_600.0
		bridge_hz    = 1_200.0
		max_lobe_hz  = 6_000.0
	case .OFDM, .DSSS, .FHSS:
		min_skip_hz  = 18_000.0
		smooth_bw_hz = 10_000.0
		bridge_hz    = 8_000.0
		max_lobe_hz  = 45_000.0
	case .AM, .Sync_AM, .FM, .Auto, .PM, .FSK, .ASK, .APSK, .BPSK, .GFSK, .QAM:
		// Use medium-band defaults above (ideal for CB, Airband, PMR446, 2m, PM/FSK/ASK/APSK/BPSK/GFSK/QAM)
	}

	half_sm       := max(1, int(math.round(0.5 * smooth_bw_hz / se.bin_hz)))
	min_skip_bins := max(2, int(math.round(min_skip_hz / se.bin_hz)))
	bridge_bins   := max(2, int(math.round(bridge_hz / se.bin_hz)))
	max_lobe_bins := max(6, int(math.round(max_lobe_hz / se.bin_hz)))
	enbw          := max(1.0, se.win.enbw_bins)
	dc_bin        := n / 2
	dc_guard_bins := max(2, int(math.round((12_000.0 if is_wbfm else 1_200.0) / se.bin_hz)))

	// Helper evaluating exact mode-matched local excess, dBm, SNR, Z-score, and activity flag at bin b in O(1).
	// Uses local_z over [b - half_sm .. b + half_sm] (never wide 150 kHz boxcar shoulders!) so seek enters
	// cleanly on the true signal skirt and climbs straight to the exact strongest peak!
	eval_bin :: proc(
		se: ^Spectrum_Engine, b, half_sm, n: int, enbw: f64, is_wbfm, sq_en: bool, sq_dbm: f64,
	) -> (active: bool, sm_excess: f64, pwr_dbm: f64, snr_db: f64, z_val: f64) {
		l := max(0, b - half_sm)
		r := min(n, b + half_sm + 1)
		e_band := se.prefix_psd[r] - se.prefix_psd[l]
		n_band := max(1e-20, se.prefix_noise[r] - se.prefix_noise[l])
		sm_excess = max(0.0, e_band - n_band)
		pwr_dbm = power_to_db(e_band / enbw) + se.dbm_offset_db
		ex_ratio := sm_excess / n_band
		snr_db = power_to_db(max(ex_ratio, 1e-6))
		l_indep := max(1.0, f64(max(1, r - l)) / enbw)
		m_eff   := max(1.0, se.eff_averages)
		z_val   = ex_ratio * math.sqrt(l_indep * m_eff)
		stat_hit: bool
		if is_wbfm {
			// Require real broadcast-strength excess (>= -1.8 dB SNR across 40 kHz) so faint -6 dB noise
			// ripples and Zero-IF DC skirts never stop WBFM broadcast seek!
			stat_hit = (e_band >= 1.65 * n_band) && (z_val >= 8.0)
		} else {
			stat_hit = (z_val >= 4.5) || (e_band >= 2.2 * n_band)
		}
		sq_hit   := (!sq_en) || (pwr_dbm >= sq_dbm)
		active   = stat_hit && sq_hit
		return
	}

	b := b_lo if dir > 0 else b_hi
	if skip_current {
		cur_b := math.clamp(spectrum_freq_to_bin(se, cur_freq_hz), b_lo, b_hi)
		_, start_ex, _, _, _ := eval_bin(se, cur_b, half_sm, n, enbw, is_wbfm, squelch_enabled, squelch_dbm)
		b = cur_b + dir * min_skip_bins
		if b < b_lo || b > b_hi {
			return false, 0.0, -200.0, -30.0, 0.0
		}
		// Exit the current signal's skirt (break early if we hit a valley and start climbing a neighbor!)
		prev_ex := start_ex
		for b >= b_lo && b <= b_hi {
			act, ex, _, _, _ := eval_bin(se, b, half_sm, n, enbw, is_wbfm, squelch_enabled, squelch_dbm)
			if !act {
				break
			}
			if ex > prev_ex * 1.18 && (prev_ex < start_ex * 0.45 || ex > start_ex * 1.5) {
				break
			}
			if ex < prev_ex {
				prev_ex = ex
			}
			b += dir
		}
	}

	// Scan in requested direction, climbing each candidate lobe and skipping Zero-IF DC artifacts
	// or narrow 1..4 kHz PC/USB clock spurs when seeking wideband FM broadcast stations!
	best_b   := -1
	best_dbm := -200.0
	best_snr := -30.0
	best_z   := 0.0

	for b >= b_lo && b <= b_hi {
		b_enter := -1
		for b >= b_lo && b <= b_hi {
			act, _, _, _, _ := eval_bin(se, b, half_sm, n, enbw, is_wbfm, squelch_enabled, squelch_dbm)
			if act {
				b_enter = b
				break
			}
			b += dir
		}
		if b_enter < 0 {
			return false, 0.0, -200.0, -30.0, 0.0
		}

		// Climb across the entire contiguous lobe to locate its exact strongest point!
		cand_b     := b_enter
		cand_ex    := -1.0
		cand_dbm   := -200.0
		cand_snr   := -30.0
		cand_z     := 0.0
		gap_cnt    := 0
		lobe_steps := 0

		scan_b := b_enter
		for scan_b >= b_lo && scan_b <= b_hi && lobe_steps < max_lobe_bins {
			act, ex, pdbm, snr, zv := eval_bin(se, scan_b, half_sm, n, enbw, is_wbfm, squelch_enabled, squelch_dbm)
			if act {
				gap_cnt = 0
				if ex > cand_ex {
					cand_ex  = ex
					cand_b   = scan_b
					cand_dbm = pdbm
					cand_snr = snr
					cand_z   = zv
				}
			} else {
				gap_cnt += 1
				if gap_cnt > bridge_bins {
					break
				}
			}
			scan_b += dir
			lobe_steps += 1
		}

		// Reject narrow Zero-IF DC artifacts right on center_freq_hz
		reject := false
		if math.abs(cand_b - dc_bin) <= dc_guard_bins {
			// Only accept near DC if it's a genuinely wide strong station (not a narrow DC residual!)
			if !is_wbfm || cand_snr < 6.0 {
				reject = true
			}
		}

		// In WBFM broadcast mode, reject narrow 1..5 kHz PC/USB clock oscillators (e.g. 100.000 MHz!)
		// by verifying BOTH wideband spectral occupancy across +/-32 kHz AND peak-to-wing flatness!
		// Even a +65 dB narrow clock spur with broad phase-noise skirts drops >25 dB in its +/-12..32 kHz wings.
		if !reject && is_wbfm {
			occ_h := max(4, int(math.round(32_000.0 / se.bin_hz)))
			o_lo := max(b_lo, cand_b - occ_h)
			o_hi := min(b_hi, cand_b + occ_h)
			above_cnt := 0
			tot_cnt := 0
			peak_k := cand_b
			peak_p := 0.0
			for k in o_lo ..= o_hi {
				tot_cnt += 1
				pk := se.psd_avg[k]
				if pk > peak_p {
					peak_p = pk
					peak_k = k
				}
				if pk > 1.25 * max(1e-20, se.noise_floor[k]) {
					above_cnt += 1
				}
			}
			if tot_cnt > 0 && f64(above_cnt) / f64(tot_cnt) < 0.35 {
				reject = true
			} else {
				// Peak-to-wing flatness check: real WBFM spreads energy across +/-12..32 kHz,
				// whereas a narrow carrier/clock spur concentrates >98% power inside +/-4 kHz!
				w_in  := max(3, int(math.round(12_000.0 / se.bin_hz)))
				w_out := max(w_in + 2, int(math.round(32_000.0 / se.bin_hz)))
				wing_sum := 0.0
				wing_cnt := 0
				for k in max(b_lo, peak_k - w_out) ..= min(b_hi, peak_k + w_out) {
					if math.abs(k - peak_k) >= w_in {
						wing_sum += se.psd_avg[k]
						wing_cnt += 1
					}
				}
				nf_pk := max(1e-20, se.noise_floor[peak_k])
				if wing_cnt > 0 && peak_p > 60.0 * nf_pk {
					wing_avg := wing_sum / f64(wing_cnt)
					if wing_avg < 0.004 * peak_p {
						reject = true
					}
				}
			}
		}

		if !reject {
			best_b   = cand_b
			best_dbm = cand_dbm
			best_snr = cand_snr
			best_z   = cand_z
			break
		}

		// Rejected spur/DC artifact -> advance cleanly past this lobe and continue scanning!
		b = scan_b + dir * max(2, bridge_bins)
	}

	if best_b < 0 {
		return false, 0.0, -200.0, -30.0, 0.0
	}

	// Carrier refinement: if a sharp discrete carrier dominates inside [best_b - half_sm .. best_b + half_sm]
	// (e.g. AM, CW, NBFM carrier), snap to the exact strongest bin!
	win_l := max(b_lo, best_b - half_sm)
	win_r := min(b_hi, best_b + half_sm)
	raw_max_b := best_b
	raw_max_p := 0.0
	raw_sum_p := 0.0
	for k in win_l ..= win_r {
		p := se.psd_avg[k]
		raw_sum_p += p
		if p > raw_max_p {
			raw_max_p = p
			raw_max_b = k
		}
	}
	raw_avg_p := raw_sum_p / f64(max(1, win_r - win_l + 1))
	use_raw_parabola := false
	if !is_wbfm && raw_max_p > 3.0 * raw_avg_p {
		best_b = raw_max_b
		use_raw_parabola = true
	}

	// Sub-bin 3-point log-power parabolic interpolation for sub-bin frequency lock
	delta := 0.0
	if best_b > b_lo && best_b < b_hi {
		yl, yc, yr: f64
		if use_raw_parabola {
			yl = math.log10(max(1e-20, se.psd_avg[best_b - 1]))
			yc = math.log10(max(1e-20, se.psd_avg[best_b]))
			yr = math.log10(max(1e-20, se.psd_avg[best_b + 1]))
		} else {
			_, exl, _, _, _ := eval_bin(se, best_b - 1, half_sm, n, enbw, is_wbfm, squelch_enabled, squelch_dbm)
			_, exc, _, _, _ := eval_bin(se, best_b,     half_sm, n, enbw, is_wbfm, squelch_enabled, squelch_dbm)
			_, exr, _, _, _ := eval_bin(se, best_b + 1, half_sm, n, enbw, is_wbfm, squelch_enabled, squelch_dbm)
			yl = math.log10(max(1e-20, exl))
			yc = math.log10(max(1e-20, exc))
			yr = math.log10(max(1e-20, exr))
		}
		denom := yl - 2.0 * yc + yr
		if denom < -1e-12 {
			delta = math.clamp(0.5 * (yl - yr) / denom, -0.5, 0.5)
		}
	}

	peak_freq_hz = spectrum_bin_to_freq(se, best_b) + delta * se.bin_hz
	return true, peak_freq_hz, best_dbm, best_snr, best_z
}
