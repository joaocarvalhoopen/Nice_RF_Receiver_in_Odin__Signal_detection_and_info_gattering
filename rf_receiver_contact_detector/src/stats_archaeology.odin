// Archaeological Sub-Noise Signal Feature Extraction (f64 / complex128)
//
// Extracts statistical and structural signatures that penetrate below the
// classical radiometric SNR Wall (SNR < 0 dB):
//
//   1. Narrowband Carrier Peak-to-Band Ratio (QRSS Zoom):
//        Concentrates AM / NBFM-pause / CW / WSPR carrier power into a 1.46 Hz
//        bin while spreading noise across the full voice bandwidth (+30..36 dB gain).
//
//   2. Cyclostationary Conjugate Sideband Correlation (AM vs NBFM vs SSB):
//        For carrier bin k0 with unit phase u_c = X[k0] / |X[k0]|:
//          C_signed = Re( sum_t sum_m (X_t[k0+m] * X_t[k0-m] * conj(u_c)^2) ) / denom
//        In AM:   upper & lower sidebands are conjugate-symmetric -> C_signed > 0
//        In NBFM: first Bessel sidebands are anti-phase (J_-1 = -J_+1) -> C_signed < 0
//        In SSB / Noise: uncorrelated sidebands -> C_signed ~= 0
//
//   3. Higher-Order Statistics (Spectral Kurtosis & Complex IQ Excess Kurtosis):
//        K_iq = E[|z|^4] / (E[|z|^2])^2 - 2.0
//          Gaussian white noise: K_iq = 0.0 (immune to noise-floor calibration error!)
//          Constant-envelope (FM, FSK, CW carrier): K_iq < 0 (approaches -1.0)
//          Syllabic SSB voice / keyed CW: K_iq > 0
//
//   4. Spectral Entropy & Spectral Flatness (Wiener Entropy):
//        H_spec = -sum(p_i * ln(p_i)) / ln(M),  SFM = exp(mean(ln(P_i))) / mean(P_i)
//        White noise -> H_spec ~= 1.0, SFM ~= 1.0; structured signals drop below 1.0.
//
//   5. Vocal Spectral Tilt / Centroid Skew (USB vs LSB separation):
//        Human speech concentrates power in 300-1000 Hz and rolls off toward 2700 Hz.
//          USB: energy concentrated near f_start -> centroid_norm < 0, slope < 0
//          LSB: energy concentrated near f_stop  -> centroid_norm > 0, slope > 0
//
//   6. Power Cepstrum Vocal Harmonic Comb Detector (F0 = 85..300 Hz):
//        cepstrum = IFFT(log(|FFT(audio)|^2)) reveals periodic vocal formants.
//
//   7. Marchenko-Pastur Eigenvalue Ratio (MME = lambda_max / lambda_min):
//        Computes eigenvalues of the 8x8 Hermitian sample covariance matrix via
//        exact Jacobi diagonalization. Pure white noise -> MME -> 1.0;
//        any correlated sub-noise signal drives MME above the Tracy-Widom bound!
//
//   8. 38-Tone EIA/TIA CTCSS Goertzel Detector (NBFM sub-audible tones) +
//      RTTY twin-peak + FT8 6.25 Hz comb + WSPR 1.4648 Hz + CW keying WPM.

package main

import "core:math"
import "core:slice"
import "core:time"

// Standard 38 EIA/TIA CTCSS sub-audible FM tones (Hz)
CTCSS_TONES :: [38]f64{
	67.0,  71.9,  74.4,  77.0,  79.7,  82.5,  85.4,  88.5,  91.5,  94.8,
	97.4,  100.0, 103.5, 107.2, 110.9, 114.8, 118.8, 123.0, 127.3, 131.8,
	136.5, 141.3, 146.2, 151.4, 156.7, 162.2, 167.9, 173.8, 179.9, 186.2,
	192.8, 203.5, 210.7, 218.1, 225.7, 233.6, 241.8, 250.3,
}

// Complete multi-domain statistical, spectral, cyclostationary, and deep-IQ dossier for one signal.
Signal_Features :: struct {
	// Frequency geometry
	f_start_hz           : f64,
	f_stop_hz            : f64,
	f_center_hz          : f64,
	bw_hz                : f64,

	// Calibrated radiometric power & significance (both internal dBFS and antenna-referenced dBm!)
	band_power_dbfs      : f64,
	band_power_dbm       : f64,
	peak_power_dbfs      : f64,
	peak_power_dbm       : f64,
	noise_floor_dbfs     : f64,
	noise_floor_dbm      : f64,
	snr_db               : f64, // True channel SNR (negative for sub-noise signals!)
	z_score              : f64, // Statistical significance in sigma

	// Carrier & cyclostationary sideband signatures
	carrier_peak_ratio_db: f64, // Peak bin / mean channel bin (dB)
	carrier_offset_norm  : f64, // Peak position relative to center in [-1, +1]
	sideband_corr_signed : f64, // > 0 AM, < 0 NBFM, ~0 SSB/Noise
	sideband_corr_env    : f64, // 0..1 mirror power symmetry of upper/lower sidebands
	sideband_balance_db  : f64, // 10*log10(P_upper / P_lower)

	// Spectral shape & voice tilt
	spectral_tilt        : f64, // Normalized excess centroid in [-1, +1]: <0 USB, >0 LSB
	spectral_slope       : f64, // Normalized linear slope of excess PSD
	spectral_entropy     : f64, // 0..1 normalized Shannon entropy
	spectral_flatness    : f64, // 0..1 Wiener flatness (SFM)

	// Higher-order statistics
	sk_mean              : f64, // Mean Nita-Gary Spectral Kurtosis across band (1.0 = noise)
	sk_center            : f64, // SK at peak/center bin (<0.7 = steady carrier)
	sk_max               : f64, // Maximum SK inside band (>1.3 = syllabic/keyed)
	iq_excess_kurtosis   : f64, // Complex IQ excess kurtosis (-1=FM/CW, 0=Gauss, >0=SSB)
	mme_eigen_ratio      : f64, // 8x8 covariance lambda_max / lambda_min (>1 = correlated)

	// Voice / FM / Digital specialized detectors
	cepstrum_peak        : f64, // Vocal harmonic comb strength
	pitch_f0_hz          : f64, // Estimated vocal fundamental F0 (Hz)
	ctcss_hz             : f64, // Detected CTCSS tone Hz (0 if none)
	ctcss_snr_db         : f64, // CTCSS tone SNR in dB
	twin_peak_sep_hz     : f64, // RTTY shift separation (Hz)
	twin_peak_score      : f64, // 0..1 RTTY dual-tone score
	ft8_comb_score       : f64, // 0..1 FT8 6.25 Hz 8-tone comb + slot score
	wspr_score           : f64, // 0..1 WSPR 1.4648 Hz ultra-narrow score
	cw_keying_score      : f64, // 0..1 Morse ON/OFF keying score
	cw_est_wpm           : f64, // Estimated CW speed (Words Per Minute)
	duty_cycle_pct       : f64, // Observed ON duty cycle from tracker

	// Extended Digital, Phase-Amplitude & Spread-Spectrum Archaeology Features
	// (PM, FSK, ASK, APSK, BPSK, GFSK, OFDM, DSSS, FHSS, QAM — computed in parallel across all CPU cores!)
	c20_norm             : f64, // Frequency-offset-immune |C20|/C21 (~1 non-circular BPSK/ASK/DSSS, ~0 circular)
	c40_norm             : f64, // Frequency-offset-immune |C40|/C21^2 (~0.68 16-QAM, ~0 APSK/OFDM/Noise)
	sq_carrier_snr_db    : f64, // Peak-to-median SNR of |FFT(z^2)| (dB): detects BPSK/ASK/DSSS sub-noise!
	quad_carrier_snr_db  : f64, // Peak-to-median SNR of |FFT(z^4)| (dB): detects QAM sub-noise!
	amp_cv               : f64, // Envelope std(|z|)/mean(|z|): high ASK/OOK, low const-env FM/FSK/PM
	ask_bimodality       : f64, // 0..1 OOK/ASK dual-level amplitude envelope bimodality score
	apsk_ring_score      : f64, // 0..1 DVB-S2 concentric dual-ring radial histogram score (APSK)
	pm_slope_ratio       : f64, // FM-discriminator upper/lower band power slope (>1.25 = +6dB/oct PM vs NBFM!)
	fsk_bimodality       : f64, // 0..1 instantaneous frequency multi-tone peak separation (FSK/GFSK)
	freq_jerk_ratio      : f64, // Sharp transition step ratio in d(inst_freq)/dt (HIGH rect FSK vs LOW GFSK)
	gfsk_compactness     : f64, // 0..1 Gaussian spectral compactness / steep rolloff score
	ofdm_cp_peak         : f64, // Peak/median Cyclic-Prefix complex autocorrelation ratio (lag >= 1 ms -> OFDM!)
	dsss_pn_score        : f64, // 0..1 wideband BPSK/QPSK PN code-stripping & chip-rate score (DSSS)
	fhss_hop_score       : f64, // 0..1 2D STFT sparse frequency-hopping score (+ wide high SK -> FHSS)

	has_deep_iq          : bool, // True when enriched with per-signal channelized IQ (Zoom or 24-core pool)
}

// ---------------------------------------------------------------------------
// Fast Wideband Feature Extraction (runs on every candidate in Spectrum_Engine)
// ---------------------------------------------------------------------------

// Extracts wideband power (dBFS/dBm), SNR, Z-score, SK, entropy, flatness, tilt, and sideband coherence.
extract_spectral_features :: proc(
	se        : ^Spectrum_Engine,
	bin_start : int,
	bin_stop  : int,
	duty_pct  : f64,
) -> Signal_Features {
	f := Signal_Features{
		sk_mean           = 1.0,
		sk_center         = 1.0,
		sk_max            = 1.0,
		spectral_entropy  = 1.0,
		spectral_flatness = 1.0,
		mme_eigen_ratio   = 1.0,
		duty_cycle_pct    = duty_pct,
	}

	n := se.fft_size
	b0 := math.clamp(bin_start, 1, n - 2)
	b1 := math.clamp(bin_stop, b0 + 1, n - 1)
	cnt := b1 - b0

	f.f_start_hz  = spectrum_bin_to_freq(se, b0)
	f.f_stop_hz   = spectrum_bin_to_freq(se, b1)
	f.bw_hz       = max(se.bin_hz, f.f_stop_hz - f.f_start_hz)
	f.f_center_hz = 0.5 * (f.f_start_hz + f.f_stop_hz)

	// Integrate band power, noise power, peak bin, Spectral Kurtosis, entropy, flatness
	sum_psd := 0.0
	sum_nf := 0.0
	sum_excess := 0.0
	peak_p := -1.0
	peak_bin := (b0 + b1) / 2
	sk_sum := 0.0
	sk_hi := 0.0
	log_psd_sum := 0.0

	for b in b0 ..< b1 {
		p := max(1e-20, se.psd_avg[b])
		nf := max(1e-20, se.noise_floor[b])
		sum_psd += p
		sum_nf += nf
		if p > nf {
			sum_excess += (p - nf)
		}
		if p > peak_p {
			peak_p = p
			peak_bin = b
		}
		sk := se.sk_map[b]
		sk_sum += sk
		if sk > sk_hi {
			sk_hi = sk
		}
		log_psd_sum += math.ln(p)
	}

	// True calibrated integrated powers (divide bin-sum by window ENBW_bins)
	enbw := max(1.0, se.win.enbw_bins)
	f.band_power_dbfs  = power_to_db(sum_psd / enbw)
	f.noise_floor_dbfs = power_to_db(sum_nf / enbw)
	f.peak_power_dbfs  = power_to_db(peak_p)
	f.band_power_dbm   = f.band_power_dbfs + se.dbm_offset_db
	f.noise_floor_dbm  = f.noise_floor_dbfs + se.dbm_offset_db
	f.peak_power_dbm   = f.peak_power_dbfs + se.dbm_offset_db

	excess_ratio := (sum_psd - sum_nf) / max(1e-20, sum_nf)
	f.snr_db = power_to_db(max(excess_ratio, 1e-6))

	l_indep := max(1.0, f64(cnt) / enbw)
	m_eff := max(1.0, se.eff_averages)
	f.z_score = excess_ratio * math.sqrt(l_indep * m_eff)

	mean_p := sum_psd / f64(cnt)
	f.carrier_peak_ratio_db = power_to_db(peak_p / max(1e-20, mean_p))
	half_span := max(0.5, f64(cnt) * 0.5)
	mid_bin := 0.5 * f64(b0 + b1 - 1)
	f.carrier_offset_norm = math.clamp((f64(peak_bin) - mid_bin) / half_span, -1.0, 1.0)

	f.sk_mean   = sk_sum / f64(cnt)
	f.sk_center = se.sk_map[peak_bin]
	f.sk_max    = sk_hi

	// Spectral Flatness (Wiener entropy) and normalized Shannon Spectral Entropy
	geom_mean := math.exp(log_psd_sum / f64(cnt))
	f.spectral_flatness = math.clamp(geom_mean / max(1e-20, mean_p), 0.0, 1.0)

	// Spectral compactness (core 55% excess energy fraction vs full band):
	// High (>= 0.80) for compact Gaussian GFSK (-30 dB skirts), lower for wide-skirt rectangular FSK!
	if cnt >= 8 && sum_excess > 1e-22 {
		c_margin := max(1, (cnt * 22) / 100)
		core_ex := 0.0
		for b in (b0 + c_margin) ..< (b1 - c_margin) {
			core_ex += max(0.0, se.psd_avg[b] - se.noise_floor[b])
		}
		f.gfsk_compactness = math.clamp(core_ex / sum_excess, 0.0, 1.0)
	}

	if cnt >= 2 && sum_psd > 1e-20 {
		h := 0.0
		for b in b0 ..< b1 {
			pi := max(1e-20, se.psd_avg[b]) / sum_psd
			h -= pi * math.ln(pi)
		}
		f.spectral_entropy = math.clamp(h / math.ln(f64(cnt)), 0.0, 1.0)
	}

	// Spectral Tilt & Edge-Invariant Spectral Skewness across [f_start, f_stop]:
	//   USB voice: tall formant peak on the LEFT + long tapering tail to the RIGHT
	//              -> positive 3rd moment skew_f > 0, peak left of centroid -> spectral_tilt < 0!
	//   LSB voice: long tapering tail on the LEFT + tall formant peak on the RIGHT
	//              -> negative 3rd moment skew_f < 0, peak right of centroid -> spectral_tilt > 0!
	//   Combining 3rd-moment skewness (-skew_f) with centroid offset makes USB/LSB
	//   classification invariant to band-edge padding error even at -8 dB SNR!
	if cnt >= 4 {
		sqrt_m := math.sqrt(max(1.0, se.eff_averages))
		w_sum := 0.0
		wx_sum := 0.0
		wxx_sum := 0.0
		wy_sum := 0.0
		wxy_sum := 0.0
		p_low := 0.0
		p_high := 0.0
		mid_i := (b0 + b1) / 2

		for b in b0 ..< b1 {
			nf := max(1e-20, se.noise_floor[b])
			thr := nf * (1.0 + 1.8 / sqrt_m)
			ex := max(0.0, se.psd_avg[b] - thr)
			x := (f64(b) - mid_bin) / half_span // in [-1, +1]
			w_sum += ex
			wx_sum += ex * x
			wxx_sum += x * x
			wy_sum += ex
			wxy_sum += x * ex
			if b < mid_i { p_low += ex } else { p_high += ex }
		}
		// Fallback to unthresholded excess if deeply sub-noise (no single bin > 1.8 sigma)
		use_thr := 1.8
		if w_sum <= 1e-20 {
			use_thr = 0.0
			for b in b0 ..< b1 {
				nf := max(1e-20, se.noise_floor[b])
				ex := max(0.0, se.psd_avg[b] - nf)
				x := (f64(b) - mid_bin) / half_span
				w_sum += ex
				wx_sum += ex * x
				wy_sum += ex
				wxy_sum += x * ex
				if b < mid_i { p_low += ex } else { p_high += ex }
			}
		}
		centroid_norm := 0.0
		skew_f := 0.0
		if w_sum > 1e-20 {
			centroid_norm = math.clamp(wx_sum / w_sum, -1.0, 1.0)
			// 2nd and 3rd central moments around true energy centroid mu_x = centroid_norm
			m2_x := 0.0
			m3_x := 0.0
			for b in b0 ..< b1 {
				nf := max(1e-20, se.noise_floor[b])
				thr := nf * (1.0 + use_thr / sqrt_m)
				ex := max(0.0, se.psd_avg[b] - thr)
				if ex <= 0.0 { continue }
				dx := (f64(b) - mid_bin) / half_span - centroid_norm
				m2_x += ex * dx * dx
				m3_x += ex * dx * dx * dx
			}
			m2_x /= w_sum
			m3_x /= w_sum
			if m2_x > 1e-6 {
				skew_f = math.clamp(m3_x / math.pow(m2_x, 1.5), -3.0, 3.0)
			}
		}
		// Combined vocal spectral tilt on noise-trimmed [f_start, f_stop]:
		//   USB: energy concentrated near f_start (centroid < 0, skew > 0) -> spectral_tilt < 0
		//   LSB: energy concentrated near f_stop  (centroid > 0, skew < 0) -> spectral_tilt > 0
		f.spectral_tilt = math.clamp(0.55 * centroid_norm - 0.45 * skew_f, -1.0, 1.0)
		if wxx_sum > 1e-12 && wy_sum > 1e-20 {
			f.spectral_slope = math.clamp((wxy_sum / wxx_sum) / (wy_sum / f64(cnt)), -3.0, 3.0)
		}
		f.sideband_balance_db = power_to_db((p_high + 1e-20) / (p_low + 1e-20))
	}

	// Cyclostationary Sideband Correlation around peak_bin (for AM vs NBFM vs SSB)
	// Focus on the high-energy 300-1500 Hz vocal formant sidebands around a steady carrier!
	max_off := min(peak_bin - b0, b1 - 1 - peak_bin)
	if f.carrier_peak_ratio_db >= 8.0 && f.bw_hz < 1500.0 {
		wing_bins := int(math.round(1400.0 / se.bin_hz))
		max_off = max(max_off, min(wing_bins, min(peak_bin - 2, n - 3 - peak_bin)))
	}
	if max_off >= 3 && se.coh_count >= 2 {
		// 1. Power-envelope mirror correlation between upper & lower sidebands
		mean_u := 0.0
		mean_l := 0.0
		m_cnt := 0
		for m in 2 ..= max_off {
			pu := max(0.0, se.psd_avg[peak_bin + m] - se.noise_floor[peak_bin + m])
			pl := max(0.0, se.psd_avg[peak_bin - m] - se.noise_floor[peak_bin - m])
			mean_u += pu
			mean_l += pl
			m_cnt += 1
		}
		if m_cnt >= 2 {
			mean_u /= f64(m_cnt)
			mean_l /= f64(m_cnt)
			num := 0.0
			du := 0.0
			dl := 0.0
			for m in 2 ..= max_off {
				pu := max(0.0, se.psd_avg[peak_bin + m] - se.noise_floor[peak_bin + m]) - mean_u
				pl := max(0.0, se.psd_avg[peak_bin - m] - se.noise_floor[peak_bin - m]) - mean_l
				num += pu * pl
				du += pu * pu
				dl += pl * pl
			}
			if du > 1e-45 && dl > 1e-45 {
				f.sideband_corr_env = math.clamp(num / math.sqrt(du * dl), -1.0, 1.0)
			}
		}

		// 2. Coherent phase-referenced conjugate sideband product across recent FFT frames:
		//    AM:   X[k0+m] * X[k0-m] * conj(u_c)^2 has POSITIVE real part (+|M|^2)
		//    NBFM: X[k0+m] * X[k0-m] * conj(u_c)^2 has NEGATIVE real part (-|M|^2)
		coh_re := 0.0
		e_u := 0.0
		e_l := 0.0
		for fr in 0 ..< se.coh_count {
			spec := se.coh_frames[fr]
			xc := spec[peak_bin]
			mc2 := real(xc) * real(xc) + imag(xc) * imag(xc)
			if mc2 < 1e-45 {
				continue
			}
			// conj(u_c)^2 = (conj(xc))^2 / |xc|^2
			cx := complex(real(xc), -imag(xc))
			u_c_conj_sq := (cx * cx) / complex(mc2, 0.0)

			for m in 2 ..= max_off {
				xu := spec[peak_bin + m]
				xl := spec[peak_bin - m]
				prod := xu * xl * u_c_conj_sq
				coh_re += real(prod)
				e_u += real(xu) * real(xu) + imag(xu) * imag(xu)
				e_l += real(xl) * real(xl) + imag(xl) * imag(xl)
			}
		}
		if e_u > 1e-45 && e_l > 1e-45 {
			f.sideband_corr_signed = math.clamp(coh_re / math.sqrt(e_u * e_l), -1.0, 1.0)
		}
	}

	// Twin-Peak FSK (RTTY) Detector inside [b0 .. b1]
	if f.bw_hz >= 140.0 && f.bw_hz <= 1400.0 && cnt >= 5 {
		best_sep := 0.0
		best_twin := 0.0
		sqrt_m := math.sqrt(max(1.0, se.eff_averages))
		// Check canonical RTTY shifts: 170 Hz, 425 Hz, 850 Hz
		// Require total signal width to match a dual-tone FSK pair (<= sh + 320 Hz),
		// so a 1000 Hz multi-harmonic SSB voice core is never mistaken for 170 Hz RTTY!
		shifts := [3]f64{170.0, 425.0, 850.0}
		for sh in shifts {
			if f.bw_hz > sh + 320.0 {
				continue
			}
			d_bins := int(math.round(sh / se.bin_hz))
			if d_bins < 3 || d_bins >= cnt {
				continue
			}
			for b in b0 ..< (b1 - d_bins) {
				nf1 := max(1e-20, se.noise_floor[b])
				nf2 := max(1e-20, se.noise_floor[b + d_bins])
				p1 := max(0.0, se.psd_avg[b] - nf1)
				p2 := max(0.0, se.psd_avg[b + d_bins] - nf2)
				pm := max(0.0, se.psd_avg[b + d_bins / 2] - se.noise_floor[b + d_bins / 2])
				// Both mark and space tones must individually clear 3.5 sigma above noise!
				z1 := (p1 / nf1) * sqrt_m
				z2 := (p2 / nf2) * sqrt_m
				if z1 > 3.5 && z2 > 3.5 {
					min_p := math.min(p1, p2)
					max_p := math.max(p1, p2)
					balance := min_p / max_p
					if balance < 0.40 { continue }
					// Both peaks must also be comparable to the overall band peak (not tiny sidelobes!)
					if max_p < 0.45 * max(1e-20, peak_p - nf1) { continue }
					valley := 1.0 - math.clamp(pm / max(1e-20, min_p), 0.0, 1.0)
					score := balance * valley
					if score > best_twin {
						best_twin = score
						best_sep = sh
					}
				}
			}
		}
		f.twin_peak_sep_hz = best_sep
		f.twin_peak_score = best_twin
	}

	// Quick UTC slot check for FT8 (15 s slots, TX 0..12.64 s) and WSPR (120 s slots)
	if f.bw_hz >= 30.0 && f.bw_hz <= 120.0 {
		now_s := time.time_to_unix(time.now())
		slot15 := now_s % 15
		if slot15 >= 0 && slot15 <= 13 {
			f.ft8_comb_score = 0.25 // Base prior; refined by zoom FFT 6.25 Hz comb
		}
	}
	if f.bw_hz <= 45.0 {
		now_s := time.time_to_unix(time.now())
		slot120 := now_s % 120
		if slot120 >= 0 && slot120 <= 112 {
			f.wspr_score = 0.20 // Base prior; refined by zoom FFT 1.4648 Hz tones
		}
	}

	return f
}

// ---------------------------------------------------------------------------
// Deep Channel Archaeology on Selected Signal (24 kS/s Complex I/Q + 1.46 Hz QRSS Zoom)
// ---------------------------------------------------------------------------

// Enriches Signal_Features using 24 kS/s IQ & 1.4648 Hz QRSS Zoom (K_iq, MME, cepstrum, CTCSS, FT8/WSPR/CW).
enrich_with_zoom_iq :: proc(f: ^Signal_Features, ze: ^Zoom_Engine) {
	if ze.iq_count < 4096 {
		return
	}
	f.has_deep_iq = true

	n_iq := min(ze.iq_count, ZOOM_IQ_RING_LEN) // Up to 2.0 s of clean 24 kS/s complex128 I/Q
	buf := make([]complex128, n_iq)
	defer delete(buf)
	got := zoom_copy_recent_iq(ze, buf)
	if got < 4096 {
		return
	}
	iq := buf[:got]

	// Band-limit channel IQ to the signal's own bandwidth (+/- half_bw) using a sharp
	// zero-phase FFT brickwall filter! This strips out up to +22 dB of out-of-band noise
	// before computing K_iq, MME, CTCSS, and CW Morse keying envelopes!
	filt_n :: 16384
	iq_filt := iq
	filt_buf: []complex128
	if got >= filt_n {
		filt_buf = make([]complex128, filt_n)
		copy(filt_buf, iq[got - filt_n:got])
		fplan := fft_plan_init(filt_n)
		defer fft_plan_destroy(&fplan)
		fft_execute(&fplan, filt_buf, false)

		half_bw_hz := math.clamp(0.65 * f.bw_hz, 180.0, 9500.0)
		// For suspected AM/FM narrow carrier peaks, keep +/-5500 Hz for CTCSS / FM kurtosis check
		if f.bw_hz >= 2200.0 {
			half_bw_hz = math.clamp(0.65 * f.bw_hz, 1600.0, 7500.0)
		}
		cut_bin := int(math.round(half_bw_hz / (ze.sample_rate_hz / f64(filt_n))))
		cut_bin = math.clamp(cut_bin, 6, filt_n / 2 - 2)
		for k in cut_bin ..< (filt_n - cut_bin) {
			filt_buf[k] = 0
		}
		fft_execute(&fplan, filt_buf, true)
		iq_filt = filt_buf
	}
	defer if len(filt_buf) > 0 { delete(filt_buf) }

	// 1. Complex Time-Domain Excess Kurtosis on band-limited IQ (noise-floor calibration immune!):
	//    K_iq = E[|z|^4] / (E[|z|^2])^2 - 2.0
	//    Circular Gaussian noise -> 0.0; Constant-envelope FM/CW -> -1.0; Syllabic SSB -> > 0
	m2 := 0.0
	m4 := 0.0
	for z in iq_filt {
		p := real(z) * real(z) + imag(z) * imag(z)
		m2 += p
		m4 += p * p
	}
	m2 /= f64(len(iq_filt))
	m4 /= f64(len(iq_filt))
	if m2 > 1e-22 {
		f.iq_excess_kurtosis = math.clamp(m4 / (m2 * m2) - 2.0, -1.0, 20.0)
	}

	// 2. Marchenko-Pastur 8x8 Hermitian Autocorrelation Eigenvalue Ratio (MME):
	//    Run on raw 24 kS/s IQ so white noise gives ~1.0 while any sub-noise signal jumps > 1.25!
	f.mme_eigen_ratio = compute_mme_eigenvalue_ratio(iq)

	// 2b. Run extended IQ features early on narrow signals (<= 750 Hz) so ask_bimodality & sq_carrier_snr_db
	//     are available BEFORE QRSS WSPR/FT8 checks (separating keyed CW from constant-envelope WSPR!)
	if f.bw_hz <= 750.0 {
		compute_extended_iq_features(iq_filt, ze.sample_rate_hz, f)
	}

	// 3. QRSS High-Resolution Zoom FFT (1.46484375 Hz RBW!) Analysis:
	//    - Refined narrowband carrier peak-to-band ratio (+33 dB processing gain!)
	//    - Sub-noise AM/NBFM sideband check around bright narrow carrier
	//    - FT8 6.25 Hz 8-tone comb score
	//    - WSPR 1.4648 Hz 4-tone ultra-narrow score
	if ze.qrss_frames >= 1 {
		qrss_n := ZOOM_FFT_QRSS_SIZE
		qrss_bin_hz := ze.sample_rate_hz / f64(qrss_n) // 1.46484375 Hz
		center_b := qrss_n / 2
		half_bw_bins := math.clamp(int(math.round((0.6 * f.bw_hz) / qrss_bin_hz)), 16, qrss_n / 4)
		zb0 := max(0, center_b - half_bw_bins)
		zb1 := min(qrss_n, center_b + half_bw_bins)

		sum_p := 0.0
		peak_p := 0.0
		peak_zb := center_b
		for b in zb0 ..< zb1 {
			p := ze.qrss_psd_avg[b]
			sum_p += p
			if p > peak_p { peak_p = p; peak_zb = b }
		}
		mean_p := sum_p / f64(max(1, zb1 - zb0))
		qrss_cpr := power_to_db(peak_p / max(1e-22, mean_p))
		if qrss_cpr > f.carrier_peak_ratio_db {
			f.carrier_peak_ratio_db = qrss_cpr
		}

		// Coherent Carrier-Aligned I/Q Quadrature Asymmetry Test (100% SNR-wall & droop immune!):
		//   1. Mix to peak_zb and track exact carrier phase continuously with a 5 Hz complex
		//      carrier smoother (eliminating any sub-Hz bin quantization phase drift!).
		//   2. Compare vocal modulation band (300..1600 Hz) power on In-Phase I(t) vs Quadrature Q(t):
		//        - AM modulation sits purely on I(t):  P_I > P_Q  (signed > 0)
		//        - NBFM modulation sits on Q(t):       P_Q > P_I  (signed < 0)
		//        - Pure unmodulated carrier / noise:   P_I == P_Q (signed ~= 0)
		if qrss_cpr >= 10.0 && f.sk_center < 0.72 && f.fsk_bimodality < 0.25 && len(iq) >= 16384 {
			df_hz := f64(peak_zb - center_b) * qrss_bin_hz
			n_iq_test :: 16384
			seg := iq[len(iq) - n_iq_test:]
			dphi := -TWO_PI * df_hz / ze.sample_rate_hz
			osc := complex(1.0, 0.0)
			step := complex(math.cos(dphi), math.sin(dphi))

			// Bootstrap carrier phasor over first 512 samples
			c_est := complex(0.0, 0.0)
			for i in 0 ..< 512 {
				c_est += seg[i] * osc
				osc *= step
			}
			osc = complex(1.0, 0.0)
			c_est = complex(real(c_est) / 512.0, imag(c_est) / 512.0)

			// Continuously phase-lock onto carrier (5 Hz bandwidth) and split I(t) vs Q(t)
			i_fft := make([]complex128, n_iq_test)
			q_fft := make([]complex128, n_iq_test)
			defer delete(i_fft)
			defer delete(q_fft)
			for i in 0 ..< n_iq_test {
				z := seg[i] * osc
				osc *= step
				if (i & 511) == 511 {
					mg := math.hypot(real(osc), imag(osc))
					if mg > 0.0 { osc = complex(real(osc) / mg, imag(osc) / mg) }
				}
				c_est = complex(0.9985 * real(c_est) + 0.0015 * real(z), 0.9985 * imag(c_est) + 0.0015 * imag(z))
				cmag := math.hypot(real(c_est), imag(c_est))
				if cmag > 1e-15 {
					derot := complex(real(c_est) / cmag, -imag(c_est) / cmag)
					zr := z * derot
					i_fft[i] = complex(real(zr), 0.0)
					q_fft[i] = complex(imag(zr), 0.0)
				}
			}

			cplan := fft_plan_init(n_iq_test)
			defer fft_plan_destroy(&cplan)
			fft_execute(&cplan, i_fft, false)
			fft_execute(&cplan, q_fft, false)

			// Compare 300..1500 Hz vocal formant modulation band AND peak harmonic ratio!
			p_i_mod := 0.0
			p_q_mod := 0.0
			b_m0 := int(math.round(300.0 / qrss_bin_hz))
			b_m1 := int(math.round(1500.0 / qrss_bin_hz))
			for k in b_m0 ..< b_m1 {
				p_i_mod += real(i_fft[k]) * real(i_fft[k]) + imag(i_fft[k]) * imag(i_fft[k])
				p_q_mod += real(q_fft[k]) * real(q_fft[k]) + imag(q_fft[k]) * imag(q_fft[k])
			}
			m_bins := f64(max(1, b_m1 - b_m0))
			if p_q_mod > 1e-24 && p_i_mod > 1e-24 {
				asym := (p_i_mod - p_q_mod) / (p_i_mod + p_q_mod)
				z_iq_asym := ((p_i_mod - p_q_mod) / math.min(p_i_mod, p_q_mod)) * math.sqrt(m_bins * 0.5)
				if math.abs(asym) > math.abs(f.sideband_corr_signed) {
					f.sideband_corr_signed = math.clamp(asym * 2.5, -1.0, 1.0)
				}
				if z_iq_asym > 2.4 && p_i_mod > p_q_mod {
					if f.bw_hz < 3000.0 {
						f.bw_hz = 5400.0
						f.f_start_hz = f.f_center_hz - 2700.0
						f.f_stop_hz  = f.f_center_hz + 2700.0
					}
					if f.sideband_corr_env < 0.45 { f.sideband_corr_env = 0.60 }
					if f.sideband_corr_signed < 0.20 { f.sideband_corr_signed = 0.25 }
				}
			}
		}

		// Estimate tight true signal bandwidth in QRSS zoom (for narrow digital modes!)
		if f.bw_hz <= 750.0 {
			// Measure outer noise floor outside +/-180 Hz
			out_sum := 0.0
			out_cnt := 0
			for b in (center_b - 350) ..< (center_b - 130) {
				if b >= 0 && b < qrss_n { out_sum += ze.qrss_psd_avg[b]; out_cnt += 1 }
			}
			for b in (center_b + 130) ..< (center_b + 350) {
				if b >= 0 && b < qrss_n { out_sum += ze.qrss_psd_avg[b]; out_cnt += 1 }
			}
			out_nf := out_sum / f64(max(1, out_cnt))

			// Scale QRSS excess threshold dynamically with integrated QRSS frames (sigma = 1 / sqrt(0.65 * M_qrss)):
			// Keeps exact 2.0/2.2/2.5x guard at short 2-3 s windows while unlocking +8..10 dB deeper sensitivity at 90-300 s!
			qrss_sig := 1.0 / math.sqrt(max(1.0, f64(ze.qrss_frames) * 0.65))
			thr_nf     := out_nf * math.clamp(1.0 + 2.6 * qrss_sig, 1.08, 2.0)
			e_ft8_min  := out_nf * math.clamp(3.2 * qrss_sig, 0.12, 1.5)
			wspr_thr   := out_nf * math.clamp(1.0 + 3.4 * qrss_sig, 1.12, 2.5)
			ft8_thr    := out_nf * math.clamp(1.0 + 2.8 * qrss_sig, 1.10, 2.2)
			e_wspr := 0.0
			e_ft8 := 0.0
			for b in (center_b - 9) ..= (center_b + 9) {
				if b >= 0 && b < qrss_n { e_wspr += max(0.0, ze.qrss_psd_avg[b] - thr_nf) }
			}
			for b in (center_b - 28) ..= (center_b + 28) {
				if b >= 0 && b < qrss_n { e_ft8 += max(0.0, ze.qrss_psd_avg[b] - thr_nf) }
			}

			// Measure true thresholded occupied width in 1.4648 Hz QRSS bins (5%..95% quantile)
			qrss_bw_hz := f.bw_hz
			if e_ft8 > e_ft8_min {
				q_acc := 0.0
				qb0 := center_b - 28
				qb1 := center_b + 28
				got0 := false
				for b in (center_b - 28) ..= (center_b + 28) {
					if b < 0 || b >= qrss_n { continue }
					q_acc += max(0.0, ze.qrss_psd_avg[b] - thr_nf)
					if !got0 && q_acc >= 0.05 * e_ft8 { qb0 = b; got0 = true }
					if q_acc >= 0.95 * e_ft8 { qb1 = b; break }
				}
				qrss_bw_hz = max(qrss_bin_hz, f64(qb1 - qb0 + 1) * qrss_bin_hz)
			}

			// Count distinct active bins in WSPR window (+/-9 bins) vs FT8 window (+/-28 bins)
			wspr_active := 0
			for b in (center_b - 9) ..= (center_b + 9) {
				if b >= 0 && b < qrss_n && ze.qrss_psd_avg[b] > wspr_thr {
					wspr_active += 1
				}
			}
			ft8_active := 0
			for b in (center_b - 28) ..= (center_b + 28) {
				if b >= 0 && b < qrss_n && ze.qrss_psd_avg[b] > ft8_thr {
					ft8_active += 1
				}
			}

			// WSPR: 4-FSK occupying ~4.0..20 Hz in QRSS (multi-bin 4-tone cluster, NOT a single 1-tone carrier or keyed CW!)
			// Weak WSPR has CPR < 12.2 dB; strong constant-envelope WSPR (-10 dB) has CPR < 18 dB & sk_center < 0.65 (CW has sk_center >= 0.70)!
			wspr_cpr_ok := (f.carrier_peak_ratio_db < 12.2) || (f.carrier_peak_ratio_db < 18.0 && f.sk_center < 0.65)
			if qrss_bw_hz >= 4.0 && qrss_bw_hz <= 22.0 && wspr_active >= 3 && wspr_active <= 15 &&
			   e_wspr > 0.72 * max(1e-22, e_ft8) && wspr_cpr_ok &&
			   f.ask_bimodality < 0.40 && f.sk_center < 1.10 {
				// Distinguish 4-FSK WSPR from a single tone (using identical thr_nf baseline!)
				peak_idx := center_b
				peak_ex_w := 0.0
				for b in (center_b - 9) ..= (center_b + 9) {
					if b >= 0 && b < qrss_n {
						ex := max(0.0, ze.qrss_psd_avg[b] - thr_nf)
						if ex > peak_ex_w { peak_ex_w = ex; peak_idx = b }
					}
				}
				core3 := 0.0
				for b in max(0, peak_idx - 1) ..= min(qrss_n - 1, peak_idx + 1) {
					core3 += max(0.0, ze.qrss_psd_avg[b] - thr_nf)
				}
				if core3 < 0.90 * max(1e-22, e_wspr) {
					f.wspr_score = math.clamp(0.74 + 0.04 * f64(min(wspr_active, 6)), 0.0, 1.0)
					f.bw_hz = qrss_bw_hz
				}
			}

			// FT8: 8-FSK occupying ~26..105 Hz in QRSS with 6.25 Hz tone spacing (~4.27 bins)
			// Normalize excess PSD by out_nf (dimensionless SNR ratio!) so weak real-world -140 dBm
			// signals (PSD ~ 1e-15) NEVER underflow squared sums! Exclude 170+ Hz twin-peak RTTY!
			inv_nf := 1.0 / max(1e-30, out_nf)
			if f.twin_peak_score < 0.42 && qrss_bw_hz >= 26.0 && qrss_bw_hz <= 105.0 && e_ft8 > 0.0 && e_wspr < 0.80 * e_ft8 && ft8_active >= 10 {
				c0 := 0.0
				c4 := 0.0
				for b in (center_b - 28) ..< (center_b + 24) {
					if b >= 0 && b + 4 < qrss_n {
						v0 := max(0.0, (ze.qrss_psd_avg[b] - out_nf) * inv_nf)
						v4 := max(0.0, (ze.qrss_psd_avg[b + 4] - out_nf) * inv_nf)
						c0 += v0 * v0
						c4 += v0 * v4
					}
				}
				if c0 > 1e-12 {
					comb_r := math.clamp(c4 / c0, 0.0, 1.0)
					f.ft8_comb_score = math.clamp(0.55 + 0.45 * comb_r, 0.0, 1.0)
					f.bw_hz = qrss_bw_hz
				}
			}
		}
	}

	// 4. CTCSS 38-Tone Goertzel Bank on band-limited FM-discriminated baseband (when BW >= 1.0 kHz)
	if f.bw_hz >= 1000.0 {
		dec_n := len(iq_filt) / 8
		fm_bb := make([]f64, dec_n)
		defer delete(fm_bb)
		prev := iq_filt[0]
		dc_est := 0.0
		for i in 0 ..< dec_n {
			acc := 0.0
			for k in 0 ..< 8 {
				z := iq_filt[i * 8 + k]
				dot := real(prev) * real(z) + imag(prev) * imag(z)
				crs := real(prev) * imag(z) - imag(prev) * real(z)
				acc += math.atan2(crs, dot)
				prev = z
			}
			v := acc * 0.125
			dc_est = 0.995 * dc_est + 0.005 * v
			fm_bb[i] = v - dc_est
		}

		tones := CTCSS_TONES
		best_tone := 0.0
		best_pow := 0.0
		sum_pow := 0.0
		for hz in tones {
			p := goertzel_real_power(fm_bb, CHANNEL_RATE_HZ / 8.0, hz)
			sum_pow += p
			if p > best_pow {
				best_pow = p
				best_tone = hz
			}
		}
		avg_other := (sum_pow - best_pow) / f64(len(tones) - 1)
		ctcss_snr := power_to_db(best_pow / max(1e-22, avg_other))
		if ctcss_snr >= 7.5 {
			f.ctcss_hz = best_tone
			f.ctcss_snr_db = ctcss_snr
		}
	}

	// 5. Vocal Harmonic Comb / Real Power Cepstrum (for voice channels 1.4 .. 16 kHz)
	if f.bw_hz >= 1400.0 && f.bw_hz <= 16_000.0 {
		compute_vocal_cepstrum(iq_filt, f)
	}

	// 6. CW Morse Keying Envelope & WPM Estimator on band-limited IQ (for narrow channels <= 750 Hz)
	//    Skip if QRSS already confirmed constant-envelope 4-FSK WSPR or 8-FSK FT8!
	if f.bw_hz <= 750.0 && f.wspr_score < 0.65 && f.ft8_comb_score < 0.55 {
		compute_cw_keying_metrics(iq_filt, f)
	}

	// 7. Extended Higher-Order Cumulant, Cyclostationary, CP-OFDM, DSSS & STFT-FHSS Features
	compute_extended_iq_features(iq_filt, ze.sample_rate_hz, f)
}

// ---------------------------------------------------------------------------
// 8x8 Hermitian Autocorrelation Matrix Eigenvalue Ratio (Marchenko-Pastur MME)
//   Pure f64 / complex128 Jacobi Hermitian diagonalization!
// ---------------------------------------------------------------------------

MME_L :: 8

// Computes 8x8 Hermitian Toeplitz autocorrelation covariance eigenvalues via Jacobi rotations (MME = lmax/lmin).
compute_mme_eigenvalue_ratio :: proc(iq: []complex128) -> f64 {
	n := len(iq)
	if n < 256 {
		return 1.0
	}

	// Estimate lags r[0 .. MME_L-1]
	r: [MME_L]complex128
	count := n - MME_L
	for lag in 0 ..< MME_L {
		acc := complex(0.0, 0.0)
		for i in 0 ..< count {
			z0 := iq[i + lag]
			z1 := iq[i]
			// z0 * conj(z1)
			acc += complex(
				real(z0) * real(z1) + imag(z0) * imag(z1),
				imag(z0) * real(z1) - real(z0) * imag(z1),
			)
		}
		r[lag] = complex(real(acc) / f64(count), imag(acc) / f64(count))
	}

	if real(r[0]) <= 1e-22 {
		return 1.0
	}

	// Build Hermitian Toeplitz matrix A[i][j] = r[i-j] (or conj(r[j-i]))
	// To use simple real symmetric Jacobi, map 8x8 Hermitian A = B + jC into
	// 16x16 real symmetric matrix [[B, -C], [C, B]] whose eigenvalues are identical (doubled)!
	dim :: MME_L * 2
	mat: [dim][dim]f64
	inv_r0 := 1.0 / real(r[0])

	for i in 0 ..< MME_L {
		for j in 0 ..< MME_L {
			val: complex128
			if i >= j {
				val = r[i - j]
			} else {
				v := r[j - i]
				val = complex(real(v), -imag(v))
			}
			re := real(val) * inv_r0
			im := imag(val) * inv_r0
			mat[i][j]               =  re
			mat[i + MME_L][j + MME_L] =  re
			mat[i][j + MME_L]       = -im
			mat[i + MME_L][j]       =  im
		}
	}

	// Classical cyclic Jacobi rotations on 16x16 real symmetric matrix (fast: ~4 sweeps)
	for _ in 0 ..< 6 {
		max_off := 0.0
		for p in 0 ..< dim - 1 {
			for q in p + 1 ..< dim {
				apq := mat[p][q]
				if math.abs(apq) > max_off { max_off = math.abs(apq) }
				if math.abs(apq) < 1e-12 {
					continue
				}
				app := mat[p][p]
				aqq := mat[q][q]
				tau := (aqq - app) / (2.0 * apq)
				t: f64
				if tau >= 0.0 {
					t = 1.0 / (tau + math.sqrt(1.0 + tau * tau))
				} else {
					t = -1.0 / (-tau + math.sqrt(1.0 + tau * tau))
				}
				c := 1.0 / math.sqrt(1.0 + t * t)
				s := t * c

				mat[p][p] = app - t * apq
				mat[q][q] = aqq + t * apq
				mat[p][q] = 0.0
				mat[q][p] = 0.0

				for k in 0 ..< dim {
					if k == p || k == q { continue }
					akp := mat[k][p]
					akq := mat[k][q]
					np := c * akp - s * akq
					nq := s * akp + c * akq
					mat[k][p] = np; mat[p][k] = np
					mat[k][q] = nq; mat[q][k] = nq
				}
			}
		}
		if max_off < 1e-10 {
			break
		}
	}

	l_min := f64(1e30)
	l_max := f64(-1e30)
	for i in 0 ..< dim {
		ev := mat[i][i]
		if ev < l_min { l_min = ev }
		if ev > l_max { l_max = ev }
	}
	if l_min <= 1e-6 {
		return math.min(50.0, l_max / 1e-6)
	}
	return math.clamp(l_max / l_min, 1.0, 500.0)
}

// ---------------------------------------------------------------------------
// Vocal Harmonic Comb / Real Power Cepstrum (F0 in 85..300 Hz)
// ---------------------------------------------------------------------------

// Computes real power cepstrum at 8 kS/s to detect periodic human vocal pitch harmonics (F0 = 85..300 Hz).
compute_vocal_cepstrum :: proc(iq: []complex128, f: ^Signal_Features) {
	// Decimate by 3 to 8000 Hz audio rate, run 512-pt power cepstrum averaged across frames
	n_out := len(iq) / 3
	if n_out < 512 {
		return
	}
	cep_n :: 512
	plan := fft_plan_init(cep_n)
	defer fft_plan_destroy(&plan)
	win := window_init(cep_n, .Hann)
	defer window_destroy(&win)

	buf := make([]complex128, cep_n)
	defer delete(buf)
	cep_avg := make([]f64, cep_n / 2)
	defer delete(cep_avg)

	audio_fs :: CHANNEL_RATE_HZ / 3.0 // 8000 Hz
	frames := min(12, n_out / (cep_n / 2) - 1)
	if frames < 1 {
		return
	}

	for fr in 0 ..< frames {
		base := fr * (cep_n / 2)
		for i in 0 ..< cep_n {
			idx := (base + i) * 3
			// Use real projection (works directly for SSB and AM/FM baseband energy)
			v := (real(iq[idx]) + real(iq[idx + 1]) + real(iq[idx + 2])) / 3.0
			buf[i] = complex(v * win.coeffs[i], 0.0)
		}
		fft_execute(&plan, buf, false)
		for i in 0 ..< cep_n {
			p := real(buf[i]) * real(buf[i]) + imag(buf[i]) * imag(buf[i])
			buf[i] = complex(math.ln(max(p, 1e-18)), 0.0)
		}
		fft_execute(&plan, buf, true)
		for q in 0 ..< cep_n / 2 {
			cep_avg[q] += math.abs(real(buf[q]))
		}
	}

	// Vocal pitch quefrency range: F0 in [85 Hz .. 300 Hz] -> lag in [26 .. 94] samples at 8 kHz
	q_lo := int(math.floor(audio_fs / 300.0)) // 26
	q_hi := min(cep_n / 2 - 1, int(math.floor(audio_fs / 85.0))) // 94
	sum_c := 0.0
	peak_c := 0.0
	peak_q := q_lo
	for q in q_lo ..= q_hi {
		v := cep_avg[q] / f64(frames)
		sum_c += v
		if v > peak_c {
			peak_c = v
			peak_q = q
		}
	}
	mean_c := sum_c / f64(max(1, q_hi - q_lo + 1))
	if mean_c > 1e-12 {
		ratio := peak_c / mean_c
		// White noise peaks around ~2.0-2.5; pitched vowels jump > 3.5..10+
		f.cepstrum_peak = ratio
		if ratio > 3.0 && peak_q > 0 {
			f.pitch_f0_hz = audio_fs / f64(peak_q)
		}
	}
}

// ---------------------------------------------------------------------------
// CW Morse Code Envelope Keying Detector & WPM Estimator
// ---------------------------------------------------------------------------

// Analyzes narrowband envelope autocorrelation and bimodality to detect CW Morse keying and estimate WPM.
compute_cw_keying_metrics :: proc(iq: []complex128, f: ^Signal_Features) {
	// Envelope in 10 ms blocks (240 samples at 24 kS/s)
	blk :: 240
	n_blks := len(iq) / blk
	if n_blks < 20 {
		return
	}

	env := make([]f64, n_blks)
	defer delete(env)
	e_min := f64(1e30)
	e_max := 0.0
	for b in 0 ..< n_blks {
		s := 0.0
		base := b * blk
		for k in 0 ..< blk {
			z := iq[base + k]
			s += real(z) * real(z) + imag(z) * imag(z)
		}
		v := math.sqrt(s / f64(blk))
		env[b] = v
		if v < e_min { e_min = v }
		if v > e_max { e_max = v }
	}

	// Require deep ON/OFF envelope modulation (a continuous AM/FM/FSK/PSK31 carrier does NOT key to zero!)
	// For strong CW (e_max/e_min > 3.5 AND bimodal ask_bimodality >= 0.35 or sk_center >= 0.70),
	// accept directly even if ~55-62% Morse duty produces K_iq ~= -0.35; PSK31 has ask_bimodality == 0 & sk_center < 0.70!
	if e_max <= e_min * 2.1 || e_max < 1e-12 {
		return
	}
	deep_ook := (e_max > e_min * 3.5) && (f.ask_bimodality >= 0.35 || f.sk_center >= 0.70)
	if !deep_ook {
		if f.sk_center < 0.70 || f.iq_excess_kurtosis < -0.25 {
			return
		}
	}

	// Threshold halfway between noise floor and mark peak
	thresh := e_min + 0.45 * (e_max - e_min)
	on_cnt := 0
	transitions := 0
	prev_on := env[0] >= thresh
	min_run := 9999
	cur_run := 1
	for b in 1 ..< n_blks {
		is_on := env[b] >= thresh
		if is_on { on_cnt += 1 }
		if is_on != prev_on {
			transitions += 1
			if cur_run >= 2 && cur_run < min_run {
				min_run = cur_run
			}
			cur_run = 1
			prev_on = is_on
		} else {
			cur_run += 1
		}
	}

	duty := f64(on_cnt) / f64(n_blks)
	if transitions >= 4 && duty >= 0.12 && duty <= 0.78 {
		contrast := math.clamp((e_max / max(1e-12, e_min) - 2.0) / 3.0, 0.0, 1.0)
		f.cw_keying_score = math.clamp(0.45 + 0.55 * contrast, 0.0, 1.0)
		if min_run < 50 {
			// PARIS standard: 1 dot_sec = 1.2 / WPM -> WPM = 1.2 / (min_run * 0.01 s)
			dot_s := f64(min_run) * 0.010
			f.cw_est_wpm = math.clamp(1.2 / max(0.025, dot_s), 5.0, 45.0)
		}
	}
}


// ---------------------------------------------------------------------------
// Extended Higher-Order Cumulant, Cyclostationary, CP-OFDM, DSSS & STFT-FHSS
// Deep IQ Feature Suite (100% Thread-Safe for 24-Core Parallel Classification!)
// ---------------------------------------------------------------------------

// Computes frequency-offset-immune C20/C40 cumulants, FFT(z^2)/FFT(z^4) spectral lines,
// ASK/APSK amplitude/ring geometry, PM discriminator slope, FSK vs GFSK transition jerk &
// compactness, OFDM Cyclic-Prefix lag autocorrelation, DSSS PN code-stripping, and 2D STFT FHSS hops.
compute_extended_iq_features :: proc(iq: []complex128, fs_iq: f64, f: ^Signal_Features) {
	n_all := len(iq)
	if n_all < 512 || fs_iq <= 0.0 {
		return
	}

	// Use power-of-2 segment up to 16384 samples for exact FFT(z^2) and FFT(z^4) spectral-line tests
	fft_n := 16384
	for fft_n > n_all {
		fft_n >>= 1
	}
	if fft_n < 512 {
		return
	}
	seg := iq[n_all - fft_n:]

	// 1. Envelope magnitude statistics & total power C21
	mags := make([]f64, fft_n)
	defer delete(mags)
	mean_m := 0.0
	pwr_sum := 0.0
	for i in 0 ..< fft_n {
		z := seg[i]
		p := real(z) * real(z) + imag(z) * imag(z)
		m := math.sqrt(p)
		mags[i] = m
		mean_m += m
		pwr_sum += p
	}
	mean_m /= f64(fft_n)
	c21 := pwr_sum / f64(fft_n)
	if c21 <= 1e-22 || mean_m <= 1e-12 {
		return
	}
	rms_m := math.sqrt(c21)
	var_m := 0.0
	for m in mags {
		dm := m - mean_m
		var_m += dm * dm
	}
	f.amp_cv = math.sqrt(var_m / f64(fft_n)) / mean_m

	// 2. Frequency-Offset-Immune Non-Circularity (|C20|/C21) & Local-CFAR Squared-Carrier Line |FFT(z^2)|
	//    Collapses BPSK, ASK, and BPSK-DSSS into one razor-sharp spectral tone at 2*df
	//    with +30..+40 dB coherent processing gain — penetrates down to -12..-16 dB SNR!
	//    Uses LOCAL CFAR (+/-8..72 bins around the peak, within |f| <= 0.35*bw_hz) so sloped
	//    triangular continua (QAM/APSK/OFDM/USB/LSB) NEVER inflate sq_carrier_snr_db!
	plan := fft_plan_init(fft_n)
	defer fft_plan_destroy(&plan)
	win := window_init(fft_n, .Hann)
	defer window_destroy(&win)

	tmp := make([]complex128, fft_n)
	defer delete(tmp)
	pows := make([]f64, fft_n)
	defer delete(pows)

	for i in 0 ..< fft_n {
		z := seg[i]
		z2 := z * z
		w := win.coeffs[i]
		tmp[i] = complex(real(z2) * w, imag(z2) * w)
	}
	fft_execute(&plan, tmp, false)

	// Search for squared carrier line strictly inside central |f| <= 0.42 * bw_hz (excludes 2-FSK outer +/-2*f_dev lines!)
	df_fft := fs_iq / f64(fft_n)
	srch2 := math.clamp(int(math.round(min(0.42 * fs_iq, max(450.0, 0.42 * f.bw_hz)) / df_fft)), 12, fft_n / 2 - 8)
	pk2_p := 0.0
	pk2_k := 0
	for k in 0 ..= srch2 {
		p := real(tmp[k]) * real(tmp[k]) + imag(tmp[k]) * imag(tmp[k])
		if p > pk2_p { pk2_p = p; pk2_k = k }
	}
	for k in (fft_n - srch2) ..< fft_n {
		p := real(tmp[k]) * real(tmp[k]) + imag(tmp[k]) * imag(tmp[k])
		if p > pk2_p { pk2_p = p; pk2_k = k }
	}
	// Local CFAR neighborhood around pk2_k: +/- 10..80 bins (exact local spectral continuum!)
	nb_cnt := 0
	for d in 10 ..= 80 {
		k_r := (pk2_k + d) & (fft_n - 1)
		k_l := (pk2_k - d + fft_n) & (fft_n - 1)
		pr := real(tmp[k_r]) * real(tmp[k_r]) + imag(tmp[k_r]) * imag(tmp[k_r])
		pl := real(tmp[k_l]) * real(tmp[k_l]) + imag(tmp[k_l]) * imag(tmp[k_l])
		if pr > 0.0 { pows[nb_cnt] = pr; nb_cnt += 1 }
		if pl > 0.0 { pows[nb_cnt] = pl; nb_cnt += 1 }
	}
	if nb_cnt >= 8 {
		slice.sort(pows[:nb_cnt])
		med2_p := max(1e-50, pows[nb_cnt / 2])
		f.sq_carrier_snr_db = power_to_db(pk2_p / med2_p)
	}
	// Exact normalized |C20| / C21 adjusted for Hann window coherent gain sum
	f.c20_norm = math.clamp(math.sqrt(pk2_p) / max(1e-30, win.sum * c21), 0.0, 1.5)

	// 3. Frequency-Offset-Immune 4th-Order Cumulant |C40|/C21^2 & Local-CFAR 4th-Power Line |FFT(z^4)|
	//    16-QAM / 64-QAM / QPSK have 4-fold symmetry -> huge local-CFAR |FFT(z^4)| line at 4*df!
	//    16-APSK (4+12 rings) cancels e^(j*4*theta) -> flat local noise (~9..11 dB)!
	//    Skip when strongly non-circular (BPSK/ASK/DSSS) so 3*C20^2 doesn't mimic QAM!
	if f.sq_carrier_snr_db < 15.5 && f.c20_norm < 0.25 {
		for i in 0 ..< fft_n {
			z := seg[i]
			z2 := z * z
			z4 := z2 * z2
			w := win.coeffs[i]
			tmp[i] = complex(real(z4) * w, imag(z4) * w)
		}
		fft_execute(&plan, tmp, false)
		srch4 := math.clamp(int(math.round(min(0.45 * fs_iq, max(900.0, 0.75 * f.bw_hz)) / df_fft)), 16, fft_n / 2 - 8)
		pk4_p := 0.0
		pk4_k := 0
		for k in 0 ..= srch4 {
			p := real(tmp[k]) * real(tmp[k]) + imag(tmp[k]) * imag(tmp[k])
			if p > pk4_p { pk4_p = p; pk4_k = k }
		}
		for k in (fft_n - srch4) ..< fft_n {
			p := real(tmp[k]) * real(tmp[k]) + imag(tmp[k]) * imag(tmp[k])
			if p > pk4_p { pk4_p = p; pk4_k = k }
		}
		nb4 := 0
		for d in 10 ..= 80 {
			k_r := (pk4_k + d) & (fft_n - 1)
			k_l := (pk4_k - d + fft_n) & (fft_n - 1)
			pr := real(tmp[k_r]) * real(tmp[k_r]) + imag(tmp[k_r]) * imag(tmp[k_r])
			pl := real(tmp[k_l]) * real(tmp[k_l]) + imag(tmp[k_l]) * imag(tmp[k_l])
			if pr > 0.0 { pows[nb4] = pr; nb4 += 1 }
			if pl > 0.0 { pows[nb4] = pl; nb4 += 1 }
		}
		if nb4 >= 8 {
			slice.sort(pows[:nb4])
			med4_p := max(1e-70, pows[nb4 / 2])
			f.quad_carrier_snr_db = power_to_db(pk4_p / med4_p)
		}
		f.c40_norm = math.clamp(math.sqrt(pk4_p) / max(1e-40, win.sum * c21 * c21), 0.0, 2.0)
	}

	// 4. Radial Amplitude Histogram Geometry: ASK/OOK Bimodality & DVB-S2 Concentric APSK Rings
	HIST_BINS :: 32
	hist_raw: [HIST_BINS]f64
	hist_sm:  [HIST_BINS]f64
	r_max := 2.0 * rms_m
	for m in mags {
		bi := math.clamp(int(math.floor(m / r_max * f64(HIST_BINS))), 0, HIST_BINS - 1)
		hist_raw[bi] += 1.0
	}
	for i in 0 ..< HIST_BINS {
		l := hist_raw[max(0, i - 1)]
		c := hist_raw[i]
		r := hist_raw[min(HIST_BINS - 1, i + 1)]
		hist_sm[i] = (0.25 * l + 0.50 * c + 0.25 * r) / f64(fft_n)
	}

	// 4a. ASK / OOK bimodal envelope check (low peak in [0..0.55*rms], high peak in [1.05..1.85*rms])
	ask_lo_p := 0.0; ask_lo_i := 0
	for i in 0 ..= 9 { // 0 .. 0.56 * rms
		if hist_sm[i] > ask_lo_p { ask_lo_p = hist_sm[i]; ask_lo_i = i }
	}
	ask_hi_p := 0.0; ask_hi_i := 20
	for i in 16 ..= 29 { // 1.00 .. 1.81 * rms
		if hist_sm[i] > ask_hi_p { ask_hi_p = hist_sm[i]; ask_hi_i = i }
	}
	if ask_hi_i > ask_lo_i + 4 && min(ask_lo_p, ask_hi_p) > 0.015 {
		v_min := f64(1e9)
		for i in (ask_lo_i + 1) ..< ask_hi_i {
			if hist_sm[i] < v_min { v_min = hist_sm[i] }
		}
		depth := 1.0 - v_min / max(1e-9, min(ask_lo_p, ask_hi_p))
		if depth > 0.25 && f.amp_cv > 0.30 {
			f.ask_bimodality = math.clamp(depth * math.min(1.0, f.amp_cv / 0.45), 0.0, 1.0)
		}
	}

	// 4b. Concentric Dual-Ring APSK check (inner ring [0.22..0.72*rms], dominant outer ring [0.90..1.44*rms])
	//     16-APSK (4 inner + 12 outer, R2/R1 = 2.85) puts r1=0.40*rms (bin ~6) and r2=1.13*rms (bin ~18)!
	if f.sq_carrier_snr_db < 15.0 && f.quad_carrier_snr_db < 15.0 {
		in_p := 0.0; in_i := 6
		for i in 3 ..= 11 { // 0.19 .. 0.72 * rms
			if hist_sm[i] > in_p { in_p = hist_sm[i]; in_i = i }
		}
		out_p := 0.0; out_i := 18
		for i in 14 ..= 24 { // 0.88 .. 1.50 * rms
			if hist_sm[i] > out_p { out_p = hist_sm[i]; out_i = i }
		}
		if out_i >= in_i + 4 && out_p > in_p * 1.10 && in_p > 0.010 {
			v_min := f64(1e9)
			for i in (in_i + 1) ..< out_i {
				if hist_sm[i] < v_min { v_min = hist_sm[i] }
			}
			valley_depth := 1.0 - v_min / max(1e-9, in_p)
			if valley_depth > 0.10 {
				f.apsk_ring_score = math.clamp(0.40 + 0.60 * valley_depth, 0.0, 1.0)
			}
		}
	}

	// 5. Instantaneous Frequency Analysis: PM Discriminator Slope (+6 dB/oct), FSK Bimodality & FSK vs GFSK Jerk
	inst_f := make([]f64, fft_n)
	defer delete(inst_f)
	fm_scale := fs_iq / TWO_PI
	prev_z := seg[0]
	f_mean := 0.0
	valid_f := 0
	amp_gate := 0.30 * rms_m
	for i in 1 ..< fft_n {
		z := seg[i]
		dot := real(prev_z) * real(z) + imag(prev_z) * imag(z)
		crs := real(prev_z) * imag(z) - imag(prev_z) * real(z)
		prev_z = z
		df := math.atan2(crs, dot) * fm_scale
		inst_f[i] = df
		if mags[i] >= amp_gate {
			f_mean += df
			valid_f += 1
		}
	}
	if valid_f > 64 {
		f_mean /= f64(valid_f)
		f_var := 0.0
		for i in 1 ..< fft_n {
			inst_f[i] -= f_mean
			if mags[i] >= amp_gate {
				f_var += inst_f[i] * inst_f[i]
			}
		}
		f_std := math.sqrt(f_var / f64(valid_f))

		// 5a. PM vs NBFM Baseband Discriminator Slope (P[1300..3000 Hz] / P[250..1050 Hz])
		//     PM differentiates m(t) in an FM discriminator (+6 dB/oct -> high ratio >> 1.25!),
		//     whereas NBFM voice rolls off -6 dB/oct above 1 kHz (ratio < 0.70)!
		if f.bw_hz >= 2000.0 && f.bw_hz <= 25_000.0 && fs_iq >= 16_000.0 {
			pm_n :: 1024
			if fft_n >= pm_n {
				pplan := fft_plan_init(pm_n)
				defer fft_plan_destroy(&pplan)
				pwin := window_init(pm_n, .Hann)
				defer window_destroy(&pwin)
				pbuf := make([]complex128, pm_n)
				defer delete(pbuf)
				p_lo := 0.0
				p_hi := 0.0
				b_l0 := max(1, int(math.round(250.0  * f64(pm_n) / fs_iq)))
				b_l1 := max(b_l0 + 1, int(math.round(1050.0 * f64(pm_n) / fs_iq)))
				b_h0 := max(b_l1 + 1, int(math.round(1300.0 * f64(pm_n) / fs_iq)))
				b_h1 := min(pm_n / 2 - 1, int(math.round(3000.0 * f64(pm_n) / fs_iq)))
				n_fr := min(8, fft_n / pm_n)
				for fr in 0 ..< n_fr {
					base := fr * pm_n
					for k in 0 ..< pm_n {
						pbuf[k] = complex(inst_f[base + k] * pwin.coeffs[k], 0.0)
					}
					fft_execute(&pplan, pbuf, false)
					for k in b_l0 ..< b_l1 {
						p_lo += real(pbuf[k]) * real(pbuf[k]) + imag(pbuf[k]) * imag(pbuf[k])
					}
					for k in b_h0 ..< b_h1 {
						p_hi += real(pbuf[k]) * real(pbuf[k]) + imag(pbuf[k]) * imag(pbuf[k])
					}
				}
				// Normalize per Hz so unequal bin widths don't bias ratio
				lo_per_bin := p_lo / f64(max(1, b_l1 - b_l0))
				hi_per_bin := p_hi / f64(max(1, b_h1 - b_h0))
				if lo_per_bin > 1e-18 {
					f.pm_slope_ratio = hi_per_bin / lo_per_bin
				}
			}
		}

		// 5b. FSK / GFSK Instantaneous-Frequency Bimodality & Rectangular vs Gaussian Jerk
		if f_std > 250.0 && f.bw_hz >= 1200.0 && f.bw_hz <= 25_000.0 {
			FH_BINS :: 40
			fh: [FH_BINS]f64
			fh_sm: [FH_BINS]f64
			f_span := max(2.2 * f_std, 0.7 * f.bw_hz)
			f_cnt := 0
			for i in 1 ..< fft_n {
				if mags[i] < amp_gate { continue }
				u := (inst_f[i] + f_span) / (2.0 * f_span)
				if u >= 0.0 && u < 1.0 {
					bi := math.clamp(int(math.floor(u * f64(FH_BINS))), 0, FH_BINS - 1)
					fh[bi] += 1.0
					f_cnt += 1
				}
			}
			if f_cnt > 128 {
				for i in 0 ..< FH_BINS {
					l := fh[max(0, i - 1)]
					c := fh[i]
					r := fh[min(FH_BINS - 1, i + 1)]
					fh_sm[i] = (0.25 * l + 0.50 * c + 0.25 * r) / f64(f_cnt)
				}
				// Left peak (bins 2..16), Right peak (bins 23..37), Center valley (bins 17..22)
				lp := 0.0
				for i in 2 ..= 16 { if fh_sm[i] > lp { lp = fh_sm[i] } }
				rp := 0.0
				for i in 23 ..= 37 { if fh_sm[i] > rp { rp = fh_sm[i] } }
				cv := f64(1e9)
				for i in 17 ..= 22 { if fh_sm[i] < cv { cv = fh_sm[i] } }
				min_pk := min(lp, rp)
				if min_pk > 0.020 && cv < min_pk * 0.72 {
					f.fsk_bimodality = math.clamp(1.0 - cv / min_pk, 0.0, 1.0)
				}

				// Instantaneous frequency transition jerk (p99 / p50 of smoothed |d(inst_f)/dt|):
				// 3-tap pre-smooth strips white discriminator noise so rectangular FSK step jumps
				// stay >> 2x higher than smooth Gaussian GFSK (BT=0.5)!
				jerks := make([dynamic]f64, 0, min(4096, fft_n))
				defer delete(jerks)
				lim_j := min(fft_n - 2, 4096)
				for i in 2 ..< lim_j {
					if mags[i] >= amp_gate && mags[i - 1] >= amp_gate {
						f_cur := 0.25 * inst_f[i - 1] + 0.50 * inst_f[i] + 0.25 * inst_f[i + 1]
						f_prv := 0.25 * inst_f[i - 2] + 0.50 * inst_f[i - 1] + 0.25 * inst_f[i]
						append(&jerks, math.abs(f_cur - f_prv))
					}
				}
				if len(jerks) >= 128 {
					slice.sort(jerks[:])
					p50 := max(1.0, jerks[len(jerks) / 2])
					p99 := jerks[(len(jerks) * 99) / 100]
					f.freq_jerk_ratio = math.clamp(p99 / p50, 1.0, 100.0)
				}
			}
		}
	}

	// 6. OFDM Cyclic-Prefix Autocorrelation Peak Detector (Sub-Noise Capable!)
	//    Every OFDM symbol copies N_cp tail samples to the front, creating an isolated
	//    complex correlation peak |R(lag)| at lag = N_fft (1.0 ms .. 5.5 ms)!
	if f.bw_hz >= 6000.0 && n_all >= 2048 {
		cp_n := min(n_all, 16384)
		cp_seg := iq[n_all - cp_n:]
		lag_lo := max(16, int(math.round(0.0010 * fs_iq)))
		lag_hi := min(cp_n / 4, int(math.round(0.0055 * fs_iq)))
		if lag_hi > lag_lo + 16 {
			// Compute normalized |R(lag)| across candidate OFDM symbol durations (exact step=1!)
			n_lags := lag_hi - lag_lo + 1
			rhos := make([]f64, n_lags)
			defer delete(rhos)
			peak_rho := 0.0
			for li in 0 ..< n_lags {
				lag := lag_lo + li
				re_acc := 0.0
				im_acc := 0.0
				p_acc  := 0.0
				limit := cp_n - lag
				for i in 0 ..< limit {
					a := cp_seg[i + lag]
					b := cp_seg[i]
					re_acc += real(a) * real(b) + imag(a) * imag(b)
					im_acc += imag(a) * real(b) - real(a) * imag(b)
					p_acc  += real(b) * real(b) + imag(b) * imag(b)
				}
				rho := math.hypot(re_acc, im_acc) / max(1e-24, p_acc)
				rhos[li] = rho
				if rho > peak_rho { peak_rho = rho }
			}
			slice.sort(rhos)
			med_rho := max(1e-9, rhos[n_lags / 2])
			f.ofdm_cp_peak = peak_rho / med_rho
		}
	}

	// 7. Wideband DSSS Code-Stripping & PN-Spread Detector (Sub-Noise Capable!)
	//    Wideband BPSK-DSSS (BW >= 10 kHz) strips its PN sequence on z^2 -> huge sq_carrier_snr_db
	//    even deep below the noise floor (when c20_norm is noise-diluted below 0.16!),
	//    while maintaining continuous spread energy (SK ~= 1.0, unlike FHSS!).
	if f.bw_hz >= 10_000.0 {
		if f.sq_carrier_snr_db >= 14.0 && (f.c20_norm >= 0.12 || f.sq_carrier_snr_db >= 16.0) {
			s_sq := math.clamp((f.sq_carrier_snr_db - 12.5) / 14.0, 0.0, 1.0)
			s_sk := 1.0 if f.sk_mean < 1.38 else 0.35
			f.dsss_pn_score = math.clamp(s_sq * s_sk, 0.0, 1.0)
		}
	}

	// 8. 2D STFT Sparse Frequency-Hopping Spread Spectrum (FHSS) Detector (Sub-Noise Capable!)
	//    Divides IQ into short time slices (~4..10 ms), checks whether each slice concentrates
	//    energy into a single narrow sub-channel whose peak bin jumps across the band!
	if f.bw_hz >= 10_000.0 && n_all >= 2048 {
		sl_n := 256 if fs_iq <= 32_000.0 else 512
		n_slices := min(48, n_all / sl_n)
		if n_slices >= 8 {
			splan := fft_plan_init(sl_n)
			defer fft_plan_destroy(&splan)
			swin := window_init(sl_n, .Hann)
			defer window_destroy(&swin)
			sbuf := make([]complex128, sl_n)
			defer delete(sbuf)
			sh_p := make([]f64, sl_n)
			defer delete(sh_p)

			half_pass := math.clamp(int(math.round((0.55 * f.bw_hz) / (fs_iq / f64(sl_n)))), 4, sl_n / 2 - 2)
			b_start_s := sl_n / 2 - half_pass
			b_stop_s  := sl_n / 2 + half_pass

			visited: [32]bool
			prev_qbin := -1
			active_slices := 0
			hop_jumps := 0
			distinct_q := 0

			for sl in 0 ..< n_slices {
				base := n_all - n_slices * sl_n + sl * sl_n
				for k in 0 ..< sl_n {
					z := iq[base + k]
					w := swin.coeffs[k]
					sbuf[k] = complex(real(z) * w, imag(z) * w)
				}
				fft_execute(&splan, sbuf, false)
				// Shift DC to sl_n/2 and inspect peak-to-mean ratio inside passband
				sum_s := 0.0
				pk_s  := 0.0
				pk_b  := sl_n / 2
				for b in b_start_s ..< b_stop_s {
					raw_i := (b + sl_n / 2) & (sl_n - 1)
					p := real(sbuf[raw_i]) * real(sbuf[raw_i]) + imag(sbuf[raw_i]) * imag(sbuf[raw_i])
					sh_p[b] = p
					sum_s += p
					if p > pk_s { pk_s = p; pk_b = b }
				}
				mean_s := sum_s / f64(max(1, b_stop_s - b_start_s))
				// Narrow hop concentrates energy into 1-3 bins -> peak/mean >> 9.0
				// (Rayleigh max/mean over ~150 bins of flat Gaussian OFDM/noise averages ln(150)+0.58 = 5.6!)
				if pk_s > mean_s * 9.0 {
					active_slices += 1
					qbin := math.clamp(((pk_b - b_start_s) * 16) / max(1, b_stop_s - b_start_s), 0, 15)
					if !visited[qbin] {
						visited[qbin] = true
						distinct_q += 1
					}
					if prev_qbin >= 0 && math.abs(qbin - prev_qbin) >= 2 {
						hop_jumps += 1
					}
					prev_qbin = qbin
				}
			}

			if distinct_q >= 3 && hop_jumps >= 2 && active_slices >= 4 {
				s_dist := math.clamp(f64(distinct_q - 2) / 5.0, 0.0, 1.0)
				s_jump := math.clamp(f64(hop_jumps - 1) / 6.0, 0.0, 1.0)
				s_sk   := math.clamp((f.sk_mean - 1.05) / 1.2, 0.25, 1.0)
				f.fhss_hop_score = math.clamp(0.45 * s_dist + 0.35 * s_jump + 0.20 * s_sk, 0.0, 1.0)
			}
		}
	}
}

// Self-contained, 100% thread-safe wideband IQ channelizer + deep feature extractor for ONE candidate signal.
// Invoked simultaneously across all CPU cores (up to 24 threads on Intel Core Ultra 9 285K!) so EVERY signal
// in the wideband IQ buffer (above AND below the noise floor) receives full deep IQ classification!
analyze_wideband_iq_for_signal :: proc(
	wb_iq        : []complex128,
	fs_wb        : f64,
	center_wb_hz : f64,
	f            : ^Signal_Features,
) {
	n_wb := len(wb_iq)
	if n_wb < 1024 || fs_wb <= 0.0 {
		return
	}
	offset_hz := f.f_center_hz - center_wb_hz
	if math.abs(offset_hz) >= 0.48 * fs_wb {
		return
	}

	// Pick adaptive channel rate fs_ch wide enough to hold the signal's full bandwidth unaliased:
	//   - Narrow/Medium (<= 14 kHz): target ~24 kS/s
	//   - Wide digital OFDM/DSSS/FHSS (14..42 kHz): target ~60 kS/s
	//   - Ultra-wide (> 42 kHz): target ~150 kS/s
	target_fs := 24_000.0
	if f.bw_hz > 42_000.0 {
		target_fs = 150_000.0
	} else if f.bw_hz > 14_000.0 {
		target_fs = 60_000.0
	}

	decim := math.clamp(int(math.floor(fs_wb / target_fs)), 1, MAX_POLY_DECIM_R)
	fs_ch := fs_wb / f64(decim)
	max_ch := n_wb / decim + 8
	if max_ch < 512 {
		return
	}

	// Mix to baseband around f.f_center_hz and decimate cleanly with drift-free 3-block Polyphase FIR
	ch_iq := make([]complex128, max_ch)
	defer delete(ch_iq)
	mix_tmp := make([]complex128, min(n_wb, 16384))
	defer delete(mix_tmp)

	nco: Complex_NCO
	nco_set_freq(&nco, -offset_hz, fs_wb)
	poly := cic3_init(decim)

	out_n := 0
	pos := 0
	for pos < n_wb && out_n < max_ch {
		chunk := min(len(mix_tmp), n_wb - pos)
		copy(mix_tmp[:chunk], wb_iq[pos:pos + chunk])
		nco_mix_block(&nco, mix_tmp[:chunk])
		if decim > 1 {
			got := cic3_process_block(&poly, mix_tmp[:chunk], ch_iq[out_n:])
			out_n += got
		} else {
			copy(ch_iq[out_n:out_n + chunk], mix_tmp[:chunk])
			out_n += chunk
		}
		pos += chunk
	}
	if out_n < 512 {
		return
	}

	// Power-of-2 smooth raised-cosine frequency-domain band-limiting (pass = 0.78*bw, stop = 1.22*bw):
	// Eliminates Gibbs ISI ringing on APSK/QAM/FSK symbols while rejecting out-of-band noise!
	filt_n := 16384
	for filt_n > out_n {
		filt_n >>= 1
	}
	if filt_n < 512 {
		return
	}

	iq_filt := make([]complex128, filt_n)
	defer delete(iq_filt)
	copy(iq_filt, ch_iq[out_n - filt_n:out_n])

	fplan := fft_plan_init(filt_n)
	defer fft_plan_destroy(&fplan)
	fft_execute(&fplan, iq_filt, false)

	df_bin := fs_ch / f64(filt_n)
	pass_hz := math.clamp(0.78 * f.bw_hz, 350.0, 0.42 * fs_ch)
	stop_hz := math.clamp(1.22 * f.bw_hz, pass_hz + 350.0, 0.47 * fs_ch)
	pass_b  := math.clamp(int(math.round(pass_hz / df_bin)), 4, filt_n / 2 - 4)
	stop_b  := math.clamp(int(math.round(stop_hz / df_bin)), pass_b + 2, filt_n / 2 - 1)
	for k in pass_b ..< (filt_n - pass_b) {
		dist_k := k if k <= filt_n / 2 else (filt_n - k)
		if dist_k >= stop_b {
			iq_filt[k] = 0
		} else {
			u := f64(dist_k - pass_b) / f64(max(1, stop_b - pass_b))
			w := 0.5 * (1.0 + math.cos(math.PI * u))
			iq_filt[k] *= complex(w, 0.0)
		}
	}
	fft_execute(&fplan, iq_filt, true)

	// Complex IQ excess kurtosis K_iq
	m2 := 0.0
	m4 := 0.0
	for z in iq_filt {
		p := real(z) * real(z) + imag(z) * imag(z)
		m2 += p
		m4 += p * p
	}
	m2 /= f64(filt_n)
	m4 /= f64(filt_n)
	if m2 > 1e-22 {
		f.iq_excess_kurtosis = math.clamp(m4 / (m2 * m2) - 2.0, -1.0, 20.0)
	}

	// 8x8 Hermitian MME eigenvalue ratio (on un-brickwalled ch_iq so noise baseline stays flat)
	mme_n := min(out_n, 4096)
	f.mme_eigen_ratio = compute_mme_eigenvalue_ratio(ch_iq[out_n - mme_n:out_n])

	// Full extended higher-order / cyclostationary / CP-OFDM / DSSS / FHSS / APSK / QAM / FSK / GFSK / PM / ASK suite!
	compute_extended_iq_features(iq_filt, fs_ch, f)
	f.has_deep_iq = true
}
