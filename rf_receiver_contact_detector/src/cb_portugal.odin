// Portugal Citizen Band (Banda do Cidadao - CB 27 MHz / CEPT PR 27) Module
//
// Official ANACOM / CEPT 40-channel 27 MHz CB frequency plan in Portugal:
//   Band span:       26.965 MHz (Ch 01) .. 27.405 MHz (Ch 40) = 440 kHz total
//   Authorized modes: AM (4 W), FM (4 W), SSB USB/LSB (12 W PEP)
//   Channel spacing: 10 kHz (with standard 5 RC gaps and classic Ch 23/24/25 order)
//
// Optimal SDRplay Zero-IF LO Placement:
//   LO = 27.195 MHz (exact RC gap between Ch 19 at 27.185 MHz and Ch 20 at 27.205 MHz!)
//   This places the Zero-IF DC spike completely OUTSIDE every legal CB channel,
//   while keeping all 40 channels within [-230 kHz, +210 kHz] inside the flattest
//   center of the 6 MSPS (14-bit) + 1.536 MHz analog IF filter + 600 kS/s baseband!

package main

import "core:math"

CB_PORTUGAL_LO_HZ     :: f64(27_195_000.0) // Placed in RC gap between Ch 19 and Ch 20!
CB_PORTUGAL_START_HZ  :: f64(26_960_000.0) // 5 kHz below Ch 01
CB_PORTUGAL_STOP_HZ   :: f64(27_410_000.0) // 5 kHz above Ch 40
CB_CHANNEL_SPACING_HZ :: f64(10_000.0)
CB_NUM_CHANNELS       :: 40

// Descriptor for one official ANACOM / CEPT PR 27 Portugal 27 MHz CB channel.
CB_Channel_Info :: struct {
	number  : int,
	freq_hz : f64,
	tag     : string, // Common Portugal / international CB usage note
}

// Complete official 40-channel Portugal / CEPT PR 27 table (indexed 0..39 -> Ch 01..40)
CB_PORTUGAL_CHANNELS :: [CB_NUM_CHANNELS]CB_Channel_Info{
	{ 1, 26_965_000.0, "General"},
	{ 2, 26_975_000.0, "General"},
	{ 3, 26_985_000.0, "General"},
	{ 4, 27_005_000.0, "General"},
	{ 5, 27_015_000.0, "General"},
	{ 6, 27_025_000.0, "General"},
	{ 7, 27_035_000.0, "General"},
	{ 8, 27_055_000.0, "General"},
	{ 9, 27_065_000.0, "EMERG"},      // Emergency / Assistance
	{10, 27_075_000.0, "General"},
	{11, 27_085_000.0, "CALL"},       // Calling channel
	{12, 27_105_000.0, "General"},
	{13, 27_115_000.0, "General"},
	{14, 27_125_000.0, "General"},
	{15, 27_135_000.0, "General"},
	{16, 27_155_000.0, "SSB/4x4"},
	{17, 27_165_000.0, "General"},
	{18, 27_175_000.0, "General"},
	{19, 27_185_000.0, "ROAD/AM"},    // Truckers / Highway AM
	{20, 27_205_000.0, "General"},
	{21, 27_215_000.0, "General"},
	{22, 27_225_000.0, "General"},
	{23, 27_255_000.0, "General"},    // Classic CEPT ordering: Ch 23 = 27.255 MHz
	{24, 27_235_000.0, "DATA/Gen"},   // Ch 24 = 27.235 MHz
	{25, 27_245_000.0, "DATA/Gen"},   // Ch 25 = 27.245 MHz
	{26, 27_265_000.0, "General"},
	{27, 27_275_000.0, "General"},
	{28, 27_285_000.0, "General"},
	{29, 27_295_000.0, "General"},
	{30, 27_305_000.0, "DX/FM"},
	{31, 27_315_000.0, "DX/FM"},
	{32, 27_325_000.0, "PT-Chat"},
	{33, 27_335_000.0, "General"},
	{34, 27_345_000.0, "PT-SSB"},     // Popular Portugal SSB DX
	{35, 27_355_000.0, "SSB-LSB"},
	{36, 27_365_000.0, "SSB"},
	{37, 27_375_000.0, "SSB"},
	{38, 27_385_000.0, "DX-LSB"},     // International LSB DX Calling
	{39, 27_395_000.0, "SSB"},
	{40, 27_405_000.0, "SSB/Call"},
}

// Live per-channel radiometric power (dBFS & dBm), SNR, Z-score, and sub-noise/above-noise flags.
CB_Channel_Metrics :: struct {
	channel     : int,
	freq_hz     : f64,
	power_dbfs  : f64,
	power_dbm   : f64,
	snr_db      : f64,
	z_score     : f64,
	sub_noise   : bool, // Statistically present (Z >= 3.8) with SNR < 0 dB!
	above_noise : bool, // Clearly above noise floor (SNR >= 0 dB)
}

// Find closest Portugal CB channel (1..40) if within +/-4.5 kHz, else return 0.
cb_portugal_find_channel :: proc(freq_hz: f64) -> int {
	if freq_hz < CB_PORTUGAL_START_HZ - 5000.0 || freq_hz > CB_PORTUGAL_STOP_HZ + 5000.0 {
		return 0
	}
	channels := CB_PORTUGAL_CHANNELS
	best_ch := 0
	best_dist := 4500.0
	for ch in channels {
		d := math.abs(freq_hz - ch.freq_hz)
		if d <= best_dist {
			best_dist = d
			best_ch = ch.number
		}
	}
	return best_ch
}

// Returns channel metadata for Portugal CB channel number in [1..40].
cb_portugal_channel_info :: proc(channel: int) -> (CB_Channel_Info, bool) {
	if channel < 1 || channel > CB_NUM_CHANNELS {
		return {}, false
	}
	channels := CB_PORTUGAL_CHANNELS
	return channels[channel - 1], true
}

// Compute live per-channel radiometric power, SNR (dB), and Z-score across all 40 CB channels.
// Uses +/-4.0 kHz integration bandwidth per channel to detect sub-noise AM/FM/SSB presence.
cb_portugal_measure_all :: proc(se: ^Spectrum_Engine, out_metrics: ^[CB_NUM_CHANNELS]CB_Channel_Metrics) {
	channels := CB_PORTUGAL_CHANNELS
	enbw := max(1.0, se.win.enbw_bins)
	m_eff := max(1.0, se.eff_averages)

	for idx in 0 ..< CB_NUM_CHANNELS {
		ch := channels[idx]
		m := &out_metrics[idx]
		m.channel = ch.number
		m.freq_hz = ch.freq_hz
		m.power_dbfs = -140.0
		m.power_dbm  = -140.0 + se.dbm_offset_db
		m.snr_db = -30.0
		m.z_score = 0.0
		m.sub_noise = false
		m.above_noise = false

		if se.total_frames < 2 { continue }

		b0 := spectrum_freq_to_bin(se, ch.freq_hz - 4000.0)
		b1 := spectrum_freq_to_bin(se, ch.freq_hz + 4000.0)
		if b0 < 1 || b1 >= se.fft_size - 1 || b1 <= b0 {
			continue
		}

		sum_p := 0.0
		sum_n := 0.0
		best_mz := -10.0
		best_msnr := -30.0
		for b in b0 ..< b1 {
			sum_p += se.psd_avg[b]
			sum_n += se.noise_floor[b]
			if se.matched_z[b] > best_mz {
				best_mz = se.matched_z[b]
				best_msnr = se.matched_snr_db[b]
			}
		}

		m.power_dbfs = power_to_db(sum_p / enbw)
		m.power_dbm  = m.power_dbfs + se.dbm_offset_db
		ex_ratio := (sum_p - sum_n) / max(1e-20, sum_n)
		l_indep := max(1.0, f64(b1 - b0) / enbw)
		z_ch := ex_ratio * math.sqrt(l_indep * m_eff)
		snr_ch := power_to_db(max(ex_ratio, 1e-6))

		// Take best between full 8 kHz channel integration and matched-BW peak inside channel
		// (crucial so a 2.4 kHz SSB or narrow AM carrier inside a 10 kHz CB channel isn't diluted!)
		if best_mz > z_ch {
			m.z_score = best_mz
			m.snr_db = best_msnr
		} else {
			m.z_score = z_ch
			m.snr_db = snr_ch
		}
		m.above_noise = m.z_score >= 3.8 && m.snr_db >= 0.0
		m.sub_noise   = m.z_score >= 3.8 && m.snr_db < 0.0
	}
}
