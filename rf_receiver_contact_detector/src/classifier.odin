// Blind Modulation & Digital Mode Classifier (f64)
//
// Classifies RF signals — including sub-noise transmissions (SNR < 0 dB) —
// into 25 transparent physical modulation classes:
//   Voice / Analog: AM, SYNC-AM, NBFM, WBFM, USB, LSB, SSB(?)
//   Morse / Beacon: CW-MORSE, CARRIER
//   HF Digital:     FT8, WSPR, RTTY, PSK31, DIGITAL
//   Extended Modes: PM, FSK, ASK, APSK, BPSK, GFSK, OFDM, DSSS, FHSS, QAM
//   Unclassified:   SUB-NOISE (statistically verified presence below floor)
//
// Uses transparent, physics-grounded evidence scoring (higher-order cumulants C20/C40,
// FFT(z^2)/FFT(z^4) spectral lines, radial APSK ring geometry, FM-discriminator +6dB/oct
// PM slope, FSK jerk vs GFSK compactness, OFDM cyclic-prefix autocorr, DSSS PN code-stripping,
// and 2D STFT FHSS hop tracking) so the operator can inspect WHY each signal was classified.

package main

import "core:fmt"
import "core:math"

// Output of the blind modulation classifier: mode, confidence (0..100%), and plain-ASCII reason.
Classification_Result :: struct {
	mod        : Modulation_Type,
	confidence : f64,    // 0.0 .. 100.0 %
	reason     : string, // Short plain-ASCII technical justification
}

// Scores extracted spectral and deep 24 kS/s IQ features to blindly classify modulation and digital mode.
classify_signal :: proc(f: ^Signal_Features) -> Classification_Result {
	bw := f.bw_hz

	// -----------------------------------------------------------------------
	// 1. Ultra-Narrow & Narrowband Digital / CW / Carrier (BW <= 750 Hz, or wide-shift RTTY)
	// -----------------------------------------------------------------------
	if bw <= 750.0 || (bw <= 1250.0 && f.twin_peak_score >= 0.48) {
		// WSPR: ~6 Hz wide 4-FSK (1.4648 Hz spacing), constant envelope
		if bw <= 60.0 && f.wspr_score >= 0.55 && f.cw_keying_score < 0.45 {
			conf := math.clamp(55.0 + 40.0 * f.wspr_score, 50.0, 96.0)
			return Classification_Result{.WSPR, conf, "Ultra-narrow ~6 Hz 4-FSK (1.46 Hz grid)"}
		}

		// FT8: ~50 Hz wide 8-GFSK (6.25 Hz spacing), constant envelope
		if bw >= 25.0 && bw <= 190.0 && f.ft8_comb_score >= 0.50 && f.cw_keying_score < 0.45 {
			conf := math.clamp(52.0 + 44.0 * f.ft8_comb_score, 52.0, 96.0)
			return Classification_Result{.FT8, conf, "50 Hz 8-FSK comb (6.25 Hz spacing)"}
		}

		// RTTY: Dual-tone FSK (170 / 425 / 850 Hz shift)
		if bw >= 120.0 && f.twin_peak_score >= 0.42 {
			conf := math.clamp(55.0 + 40.0 * f.twin_peak_score, 55.0, 95.0)
			return Classification_Result{.RTTY, conf, "Dual-tone FSK shift detected"}
		}

		// CW Morse Code: narrow tone with deep ON/OFF keying modulation (OOK, SK > 1.20 or ask_bimodality >= 0.50)
		cw_from_sk := f.sk_center > 1.20 && (f.sk_mean > 1.15 || f.sk_max > 1.50)
		cw_from_duty := f.duty_cycle_pct >= 12.0 && f.duty_cycle_pct <= 82.0
		cw_from_ook := f.has_deep_iq && f.ask_bimodality >= 0.50 && f.ft8_comb_score < 0.45 && f.wspr_score < 0.45
		if bw <= 500.0 && (f.cw_keying_score >= 0.45 || cw_from_ook || (cw_from_sk && cw_from_duty)) {
			conf := 62.0
			if f.cw_keying_score >= 0.45 { conf += 25.0 * f.cw_keying_score }
			if cw_from_ook               { conf += 22.0 }
			if cw_from_sk                { conf += 10.0 }
			return Classification_Result{.CW_Morse, math.clamp(conf, 50.0, 96.0), "Narrow keyed carrier (Morse ON/OFF)"}
		}

		// Deep sub-noise AM carrier whose sidebands were too weak to expand BW,
		// but coherent conjugate / quadrature test shows positive in-phase AM modulation!
		if f.ctcss_hz == 0.0 && f.carrier_peak_ratio_db >= 9.0 && f.sk_center < 0.78 && (f.sideband_corr_signed >= 0.05 || f.sideband_corr_env > 0.35) {
			return Classification_Result{.Sync_AM, 74.0, "Sub-noise AM carrier + in-phase sidebands"}
		}

		// PSK31 / Narrow BPSK: 22..240 Hz symmetric phase-shift spectrum (no sharp 1-bin carrier, strong z^2 line!)
		if bw >= 22.0 && bw <= 240.0 && f.carrier_peak_ratio_db < 13.0 && f.cw_keying_score < 0.45 &&
		   f.ft8_comb_score < 0.50 && f.wspr_score < 0.55 &&
		   (f.sq_carrier_snr_db >= 13.0 || (f.sk_center >= 0.72 && f.sk_mean >= 0.65 && f.sk_mean <= 1.35)) {
			return Classification_Result{.PSK31, 72.0, "Narrow ~31-100 Hz BPSK/PSK31 phase-shift spectrum"}
		}

		// Unmodulated Continuous Carrier / Beacon / Spur
		if bw <= 220.0 && (f.carrier_peak_ratio_db >= 7.5 || f.sk_center < 0.78) {
			conf := math.clamp(60.0 + 2.0 * f.carrier_peak_ratio_db, 60.0, 97.0)
			return Classification_Result{.Carrier_Beacon, conf, "Steady discrete unmodulated carrier"}
		}

		// Other narrow digital or weak sub-noise presence
		if f.snr_db < -6.0 && f.z_score >= 3.5 {
			return Classification_Result{.Unknown_SubNoise, math.clamp(40.0 + 4.0 * f.z_score, 40.0, 88.0), "Narrow sub-noise statistical presence"}
		}
		return Classification_Result{.Digital_Other, 52.0, "Narrowband non-voice digital emission"}
	}

	// -----------------------------------------------------------------------
	// 2. Wideband FM Broadcast (BW >= 45 kHz) & Spread-Spectrum / Multi-Carrier (FHSS, OFDM, DSSS)
	// -----------------------------------------------------------------------
	// Wideband FM Broadcast (BW >= 45 kHz; continuous +/-75 kHz broadcast sweep)
	if bw >= 45_000.0 {
		conf := 75.0
		if f.has_deep_iq && f.iq_excess_kurtosis < -0.2 { conf = 92.0 }
		return Classification_Result{.WBFM, conf, "Wideband constant-envelope FM (>45 kHz)"}
	}

	if bw >= 9_500.0 && f.has_deep_iq {
		// 2a. FHSS: 2D STFT sparse frequency-hopping jumps + elevated wide-band SK (> 1.25)
		//     Note: Periodic hop sequences & in-hop tones can produce non-zero autocorrelation,
		//     so FHSS is gated by its 2D STFT hop sparsity + high SK (OFDM has Hop < 0.35 & SK ~= 1.0)!
		if f.fhss_hop_score >= 0.45 && (f.sk_mean >= 1.25 || f.sk_max >= 2.0) {
			conf := math.clamp(58.0 + 38.0 * f.fhss_hop_score, 58.0, 97.0)
			return Classification_Result{.FHSS, conf, "2D STFT sparse frequency hops + high SK (FHSS)"}
		}

		// 2b. DSSS: Wideband (>= 10 kHz) PN-spread continuous spectrum with z^2 code-stripping line!
		//     Checked BEFORE OFDM because repeating PN sequences (e.g. PN-31) also have periodic autocorrelation!
		//     At deep sub-noise SNR (-8..-12 dB), c20_norm is noise-diluted while local-CFAR sq_carrier_snr >= 16 dB stays crisp!
		if f.dsss_pn_score >= 0.35 && f.sq_carrier_snr_db >= 14.0 && (f.c20_norm >= 0.12 || f.sq_carrier_snr_db >= 16.0) &&
		   f.sk_mean < 1.38 && f.ask_bimodality < 0.42 {
			conf := math.clamp(58.0 + 38.0 * f.dsss_pn_score, 58.0, 97.0)
			return Classification_Result{.DSSS, conf, "Wideband PN-spread + z^2 code-stripping line (DSSS)"}
		}

		// 2c. OFDM: Circular (no z^2 line) + Isolated Cyclic-Prefix autocorrelation peak + flat Gaussian PSD
		if f.ofdm_cp_peak >= 3.3 && f.sq_carrier_snr_db < 15.5 && (f.fhss_hop_score < 0.55 || f.sk_mean < 1.25) {
			conf := math.clamp(56.0 + 8.0 * (f.ofdm_cp_peak - 2.8), 58.0, 98.0)
			return Classification_Result{.OFDM, conf, "Cyclic-Prefix autocorrelation peak + flat PSD (OFDM)"}
		}
	}

	// -----------------------------------------------------------------------
	// 3. Voice, Phase-Amplitude & Medium-Band Digital Signals (750 Hz .. 45 kHz)
	//    Score existing analog/voice modes AND extended digital modes cleanly!
	// -----------------------------------------------------------------------
	score_am   := 0.0
	score_fm   := 0.0
	score_pm   := 0.0
	score_usb  := 0.0
	score_lsb  := 0.0
	score_fsk  := 0.0
	score_gfsk := 0.0
	score_ask  := 0.0
	score_bpsk := 0.0
	score_qam  := 0.0
	score_apsk := 0.0
	score_digi := 0.0

	has_centered_carrier := f.carrier_peak_ratio_db >= 5.5 && math.abs(f.carrier_offset_norm) <= 0.35
	strong_carrier       := f.carrier_peak_ratio_db >= 9.0 && math.abs(f.carrier_offset_norm) <= 0.30

	// --- AM / Synchronous AM Evidence ---
	if strong_carrier {
		score_am += 3.2
	} else if has_centered_carrier {
		score_am += 1.8
	}
	if f.sideband_corr_signed > 0.08 {
		score_am += 3.5 * math.min(1.0, f.sideband_corr_signed / 0.30)
	} else if f.sideband_corr_signed < -0.08 {
		// Anti-phase quadrature sidebands strongly contradict AM!
		score_am -= 4.2
	}
	if f.sideband_corr_env > 0.30 && math.abs(f.sideband_balance_db) < 4.5 && f.sideband_corr_signed >= -0.05 {
		score_am += 2.0 * f.sideband_corr_env
	}
	if f.sk_center < 0.75 && has_centered_carrier {
		score_am += 1.4
	}
	if bw >= 3500.0 && bw <= 11_000.0 {
		score_am += 0.8
	}
	// Digital OOK/ASK high-contrast bimodal envelope contradicts smooth analog AM voice
	// (Require real bimodal envelope — NOT Rayleigh AWGN CV ~= 0.52 on weak sub-noise AM!)
	if (f.ask_bimodality >= 0.36 || (f.ask_bimodality >= 0.20 && f.amp_cv >= 0.46 && f.sk_mean >= 1.15)) && f.cepstrum_peak < 2.8 {
		score_am -= 5.2
	}
	// Sub-audible CTCSS tone or strong constant-envelope IQ kurtosis strictly contradicts AM!
	if f.ctcss_hz > 0.0 {
		score_am -= 6.5
	}
	if f.has_deep_iq && f.iq_excess_kurtosis < -0.35 && f.ask_bimodality < 0.25 {
		score_am -= 2.5
	}

	// --- NBFM Evidence ---
	if f.ctcss_hz > 0.0 {
		score_fm += 8.5 // Sub-audible CTCSS tone is near-certain NBFM proof!
	}
	if f.sideband_corr_signed < -0.08 {
		score_fm += 4.5 * math.min(1.0, math.abs(f.sideband_corr_signed) / 0.25)
	}
	if f.has_deep_iq && f.iq_excess_kurtosis < -0.25 {
		score_fm += 3.2 * math.min(1.0, math.abs(f.iq_excess_kurtosis) / 0.8)
	}
	if f.sk_mean < 0.85 && bw >= 5000.0 {
		score_fm += 1.6
	}
	if bw >= 6500.0 && bw <= 20_000.0 {
		score_fm += 1.1
	}
	if has_centered_carrier && f.sideband_corr_signed <= 0.05 && bw >= 5000.0 {
		score_fm += 1.2 // Carrier during speech pauses
	}
	// Strong bimodal FSK / GFSK frequency histogram or +6 dB/oct PM slope pulls away from voice NBFM
	if f.fsk_bimodality >= 0.35 {
		score_fm -= 3.5
	}
	if f.ctcss_hz == 0.0 && f.pm_slope_ratio >= 1.35 && f.cepstrum_peak < 2.9 {
		score_fm -= 2.2
	}

	// --- PM (Analog Phase Modulation) Evidence ---
	// Constant envelope + anti-phase sidebands / carrier + +6 dB/oct FM-discriminator slope (no CTCSS!)
	if f.has_deep_iq && f.ctcss_hz == 0.0 && f.pm_slope_ratio >= 1.25 && f.fsk_bimodality < 0.35 {
		if f.iq_excess_kurtosis < -0.20 || f.sideband_corr_signed < -0.05 || has_centered_carrier {
			score_pm += 3.6 + 2.8 * math.min(1.5, (f.pm_slope_ratio - 1.0) / 1.0)
			if has_centered_carrier { score_pm += 2.2 }
			if f.sideband_corr_signed < -0.05 { score_pm += 2.4 }
			if f.iq_excess_kurtosis < -0.35 { score_pm += 2.0 }
		}
	}

	// --- FSK vs GFSK Evidence (Constant-Envelope Bimodal Frequency-Shift Keying) ---
	// Allow strong bimodal FSK/GFSK even if symmetric +/-1.8 kHz mark/space tones create a z^4 harmonic!
	if f.has_deep_iq && f.ctcss_hz == 0.0 && (f.quad_carrier_snr_db < 15.0 || f.fsk_bimodality >= 0.35) &&
	   (f.fsk_bimodality >= 0.25 || (f.twin_peak_score >= 0.42 && bw >= 1200.0)) &&
	   (f.iq_excess_kurtosis < -0.25 || f.amp_cv < 0.42) {
		fsk_common := 4.2 + 3.8 * f.fsk_bimodality
		if f.iq_excess_kurtosis < -0.45 { fsk_common += 2.2 }
		if !strong_carrier { fsk_common += 1.4 }

		// Distinguish rectangular FSK (very sharp bimodal histogram >= 0.58 & sharp transition jerk)
		// from smooth Gaussian GFSK (rounded transition histogram < 0.58 & compact Gaussian PSD)!
		if f.fsk_bimodality >= 0.58 || f.freq_jerk_ratio >= 8.5 {
			score_fsk  = fsk_common + 2.2 + 1.2 * math.min(1.0, (f.freq_jerk_ratio - 5.0) / 8.0)
			score_gfsk = fsk_common * 0.55
		} else {
			score_gfsk = fsk_common + 2.2 + 1.6 * math.max(0.0, f.gfsk_compactness - 0.40)
			score_fsk  = fsk_common * 0.55
		}
	}

	// --- ASK / OOK (Amplitude-Shift Keying) Evidence ---
	// Non-circular (strong FFT(z^2) line) + in-phase envelope (NOT anti-phase FM/CTCSS!)
	// + genuine bimodal amplitude envelope (never raw Rayleigh noise CV ~= 0.52 at low SNR!).
	if f.has_deep_iq && f.ctcss_hz == 0.0 && f.sideband_corr_signed >= -0.06 &&
	   f.sq_carrier_snr_db >= 14.0 && f.cepstrum_peak < 3.0 {
		if f.ask_bimodality >= 0.32 || (f.ask_bimodality >= 0.16 && f.sk_mean >= 1.15 && has_centered_carrier) {
			score_ask = 5.4 + 4.2 * f.ask_bimodality + 1.8 * math.min(1.0, (f.sq_carrier_snr_db - 13.0) / 12.0)
			if has_centered_carrier { score_ask += 2.0 }
			if f.amp_cv >= 0.42     { score_ask += 1.4 }
		}
	}

	// --- BPSK (Suppressed-Carrier Binary Phase-Shift Keying) Evidence ---
	// Strongly non-circular (HUGE local-CFAR FFT(z^2) line + C20!), strictly suppressed carrier
	// (excludes AM/PM/ASK carriers!), low ASK bimodality, single-carrier BW (750 Hz .. 11 kHz).
	// Note: At deep sub-noise SNR (-8..-12 dB), c20_norm is noise-diluted while sq_carrier_snr >= 16.5 dB persists!
	if f.has_deep_iq && f.sq_carrier_snr_db >= 14.5 && (f.c20_norm >= 0.16 || f.sq_carrier_snr_db >= 16.5) &&
	   bw <= 11_000.0 && !strong_carrier && f.ask_bimodality < 0.32 && f.fsk_bimodality < 0.35 &&
	   math.abs(f.spectral_tilt) < 0.28 {
		score_bpsk = 4.6 + 3.8 * math.min(1.2, (f.sq_carrier_snr_db - 13.5) / 10.0)
		if f.c20_norm >= 0.25 { score_bpsk += 2.0 }
		if f.amp_cv < 0.42    { score_bpsk += 0.8 }
	}

	// --- QAM (16-QAM / 64-QAM Square Constellation) Evidence ---
	// Circular (sq_carrier_snr < 15.0 dB) + HUGE local-CFAR 4th-power line |FFT(z^4)| & |C40| > 0!
	// Note: At sub-noise SNR, c40_norm scales as (S/(S+N))^2 while local-CFAR quad_carrier_snr >= 16.0 dB persists!
	if f.has_deep_iq && f.sq_carrier_snr_db < 15.5 && f.quad_carrier_snr_db >= 14.5 &&
	   (f.c40_norm >= 0.12 || f.quad_carrier_snr_db >= 16.0) &&
	   f.fsk_bimodality < 0.40 && math.abs(f.spectral_tilt) < 0.25 {
		score_qam = 5.0 + 4.0 * math.min(1.2, (f.quad_carrier_snr_db - 13.5) / 10.0)
		if f.c40_norm >= 0.20 { score_qam += 2.4 }
		if !strong_carrier    { score_qam += 1.2 }
		if f.iq_excess_kurtosis < -0.05 && f.iq_excess_kurtosis > -0.92 { score_qam += 1.0 }
	}

	// --- APSK (16-APSK / 32-APSK Concentric Dual-Ring Constellation) Evidence ---
	// Circular (C20~=0), ZERO 4th-power line (12-fold outer ring cancels C40!), dual concentric rings
	// OR moderate radial kurtosis (-0.75..-0.15) without FSK bimodality / QAM C40 / voice tilt!
	if f.has_deep_iq && f.sq_carrier_snr_db < 15.0 && f.quad_carrier_snr_db < 14.5 &&
	   !strong_carrier && f.fsk_bimodality < 0.32 && f.ofdm_cp_peak < 3.5 && f.fhss_hop_score < 0.45 &&
	   f.cepstrum_peak < 2.9 && math.abs(f.spectral_tilt) < 0.16 {
		if f.apsk_ring_score >= 0.38 {
			score_apsk = 5.0 + 4.2 * f.apsk_ring_score
			if f.amp_cv >= 0.22 && f.amp_cv <= 0.48 { score_apsk += 1.4 }
			if f.iq_excess_kurtosis <= -0.10 && f.iq_excess_kurtosis >= -0.78 { score_apsk += 1.2 }
		} else if f.iq_excess_kurtosis <= -0.15 && f.iq_excess_kurtosis >= -0.75 &&
		          f.amp_cv >= 0.22 && f.amp_cv <= 0.48 && bw >= 1600.0 && bw <= 14_000.0 &&
		          f.mme_eigen_ratio > 1.30 && f.sk_mean < 1.12 {
			score_apsk = 4.6 + 2.2 * math.min(1.0, math.abs(f.iq_excess_kurtosis) / 0.50)
		}
	}

	// --- SSB (USB / LSB) Evidence ---
	// SSB has: BW ~0.75..4.0 kHz (core vocal band peeks out at ~900 Hz when deeply sub-noise!),
	// NO central discrete carrier, positive voice kurtosis/cepstrum, and asymmetric tilt (USB < 0, LSB > 0)!
	ssb_base := 0.0
	if bw >= 750.0 && bw <= 4000.0 {
		ssb_base += 2.2
	} else if bw > 4000.0 && bw <= 5200.0 {
		ssb_base += 0.6
	}
	if !strong_carrier {
		ssb_base += 1.6
	} else {
		ssb_base -= 2.5
	}
	if f.sk_mean > 1.05 || f.sk_max > 1.35 {
		ssb_base += 1.5
	}
	if f.has_deep_iq && f.iq_excess_kurtosis > 0.15 {
		ssb_base += 1.8
	}
	if f.cepstrum_peak > 3.0 {
		ssb_base += 1.5
	}
	if f.spectral_entropy < 0.95 {
		ssb_base += 0.7
	}
	// Digital constant/multi-ring/squared-carrier/4th-power signatures suppress false SSB voice match
	if (f.sq_carrier_snr_db >= 14.5 && f.c20_norm >= 0.16) || (f.quad_carrier_snr_db >= 14.5 && f.c40_norm >= 0.12) || f.apsk_ring_score >= 0.42 {
		ssb_base -= 3.5
	}

	if ssb_base > 0.0 {
		tilt_strength := math.abs(f.spectral_tilt)
		if f.spectral_tilt < -0.035 || (f.spectral_tilt < -0.015 && f.spectral_slope < -0.08) {
			score_usb = ssb_base + 2.2 * math.min(1.0, tilt_strength / 0.25)
			score_lsb = ssb_base * 0.4
		} else if f.spectral_tilt > 0.035 || (f.spectral_tilt > 0.015 && f.spectral_slope > 0.08) {
			score_lsb = ssb_base + 2.2 * math.min(1.0, tilt_strength / 0.25)
			score_usb = ssb_base * 0.4
		} else {
			score_usb = ssb_base * 0.8
			score_lsb = ssb_base * 0.8
		}
	}

	// --- Wide/Medium Generic Digital Evidence ---
	if !has_centered_carrier && f.spectral_flatness > 0.68 && f.sk_mean < 1.05 && f.cepstrum_peak < 2.8 {
		if bw >= 1800.0 && bw <= 30_000.0 {
			score_digi += 2.6 + 2.0 * (f.spectral_flatness - 0.68)
		}
		if f.has_deep_iq && math.abs(f.iq_excess_kurtosis) < 0.35 {
			score_digi += 0.9
		}
	}

	// Pick highest scoring modulation across all existing + 10 extended classes
	best_score := score_am
	best_mod := Modulation_Type.AM
	reason := "Carrier + in-phase symmetric sidebands"

	if score_am >= 4.2 && strong_carrier && f.snr_db < 3.0 {
		best_mod = .Sync_AM
		reason = "Weak AM carrier -> Sync-AM PLL recommended"
	}

	if score_fm > best_score {
		best_score = score_fm
		best_mod = .NBFM
		if f.ctcss_hz > 0.0 {
			reason = "Constant-envelope FM + CTCSS sub-tone"
		} else if f.sideband_corr_signed < -0.08 {
			reason = "Anti-phase FM sidebands + const envelope"
		} else {
			reason = "Constant-envelope narrowband FM"
		}
	}

	if score_pm > best_score {
		best_score = score_pm
		best_mod = .PM
		reason = "Const-env carrier + +6dB/oct PM discr slope"
	}

	if score_usb > best_score && score_usb >= score_lsb {
		best_score = score_usb
		if math.abs(f.spectral_tilt) < 0.035 && math.abs(f.spectral_slope) < 0.08 {
			best_mod = .SSB_Unknown
			reason = "2.4 kHz voice (suppressed carrier, weak tilt)"
		} else {
			best_mod = .USB
			reason = "Suppressed carrier + left vocal tilt (USB)"
		}
	}

	if score_lsb > best_score && score_lsb > score_usb {
		best_score = score_lsb
		if math.abs(f.spectral_tilt) < 0.035 && math.abs(f.spectral_slope) < 0.08 {
			best_mod = .SSB_Unknown
			reason = "2.4 kHz voice (suppressed carrier, weak tilt)"
		} else {
			best_mod = .LSB
			reason = "Suppressed carrier + right vocal tilt (LSB)"
		}
	}

	if score_fsk > best_score {
		best_score = score_fsk
		best_mod = .FSK
		reason = "Bimodal inst-freq + sharp rect steps (FSK)"
	}

	if score_gfsk > best_score {
		best_score = score_gfsk
		best_mod = .GFSK
		reason = "Bimodal inst-freq + smooth Gaussian PSD (GFSK)"
	}

	if score_ask > best_score {
		best_score = score_ask
		best_mod = .ASK
		reason = "Non-circular z^2 line + bimodal envelope (ASK)"
	}

	if score_bpsk > best_score {
		best_score = score_bpsk
		best_mod = .BPSK
		reason = "Suppressed carrier + strong FFT(z^2) line (BPSK)"
	}

	if score_qam > best_score {
		best_score = score_qam
		best_mod = .QAM
		reason = "Circular + strong 4th-power FFT(z^4)/C40 (QAM)"
	}

	if score_apsk > best_score {
		best_score = score_apsk
		best_mod = .APSK
		reason = "Circular zero-C40 + concentric dual rings (APSK)"
	}

	if score_digi > best_score {
		best_score = score_digi
		best_mod = .Digital_Other
		reason = "Flat-top wideband digital / data emission"
	}

	// If evidence is weak and deeply sub-noise, label honestly as SUB-NOISE presence!
	if best_score < 2.2 {
		conf := math.clamp(35.0 + 5.0 * f.z_score, 30.0, 85.0)
		return Classification_Result{.Unknown_SubNoise, conf, "Sub-noise statistical anomaly (too deep to classify)"}
	}

	conf := math.clamp(38.0 + best_score * 8.5, 40.0, 98.0)
	// Slightly lower confidence when deep below noise floor without strong carrier
	if f.snr_db < -6.0 && !strong_carrier && f.sq_carrier_snr_db < 16.0 && f.quad_carrier_snr_db < 16.0 {
		conf = math.min(conf, 84.0)
	}

	return Classification_Result{best_mod, conf, reason}
}

// Helper to map classified modulation to default demodulator when user selects AUTO.
recommended_demod_for_mod :: proc(m: Modulation_Type) -> Demod_Mode {
	switch m {
	case .AM:               return .AM
	case .Sync_AM:          return .Sync_AM
	case .NBFM:             return .FM
	case .WBFM:             return .WBFM_Stereo
	case .USB, .SSB_Unknown:return .USB
	case .LSB:              return .LSB
	case .CW_Morse, .WSPR, .FT8, .RTTY, .PSK31, .Carrier_Beacon:
		return .CW
	case .Digital_Other, .Unknown_SubNoise:
		return .USB
	// Extended 10 modulations map directly to their dedicated demodulators
	case .PM:               return .PM
	case .FSK:              return .FSK
	case .ASK:              return .ASK
	case .APSK:             return .APSK
	case .BPSK:             return .BPSK
	case .GFSK:             return .GFSK
	case .OFDM:             return .OFDM
	case .DSSS:             return .DSSS
	case .FHSS:             return .FHSS
	case .QAM:              return .QAM
	}
	return .AM
}

// Formats a compact plain-ASCII telemetry summary of key statistical features into buf.
format_feature_summary :: proc(f: ^Signal_Features, buf: []u8) -> string {
	ctcss_str := "none"
	if f.ctcss_hz > 0.0 {
		ctcss_str = fmt.tprintf("%.1fHz", f.ctcss_hz)
	}
	return fmt.bprintf(
		buf,
		"SK=%.2f K_iq=%+.2f SFM=%.2f Tilt=%+.2f SB=%+.2f CPR=%.1f MME=%.2f Sq=%.1f Q4=%.1f CP=%.1f Hop=%.2f CTCSS=%s",
		f.sk_mean,
		f.iq_excess_kurtosis,
		f.spectral_flatness,
		f.spectral_tilt,
		f.sideband_corr_signed,
		f.carrier_peak_ratio_db,
		f.mme_eigen_ratio,
		f.sq_carrier_snr_db,
		f.quad_carrier_snr_db,
		f.ofdm_cp_peak,
		f.fhss_hop_score,
		ctcss_str,
	)
}
