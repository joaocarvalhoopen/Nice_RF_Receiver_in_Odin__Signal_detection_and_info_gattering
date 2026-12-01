// Real-Time Broadcast & Communications Decoders and Final Audio Bandpass (f64 / complex128)
//
// Implemented 100% from scratch in pure Odin using f64 / complex128 precision:
//   1. WBFM Stereo 19 kHz Pilot PLL + 38 kHz Synchronous L-R Matrix (50 us EU De-Emphasis)
//   2. IEC 62106 / EN 50067 RDS 57 kHz BPSK Decoder:
//        - Coherent 3*phi_19k (or free 57 kHz) downconversion -> 2nd-order Costas BPSK loop
//        - Differential Manchester (biphase-L) 1187.5 bps matched filter & clock recovery
//        - Exact CRC-10 syndrome sync (g(x) = 0x5B9, offset words A/B/C/C'/D)
//        - Decodes PI, PTY (EU 32 types), PS (8-char station name), RT (64-char RadioText),
//          TP/TA traffic flags, Stereo/Mono flag, and Alternative Frequencies (AF)
//   3. Adaptive CW Morse Code Decoder (5 .. 48 WPM):
//        - 700 Hz quadrature coherent envelope detector -> hysteresis mark/space slicer
//        - Adaptive WPM dit-duration tracker -> full ITU International Morse table
//        - Rolling decoded text tape displayed on the bottom line when tuned to CW
//   4. Final-Stage Stereo Audio Bandpass Filter (freq_start .. freq_end Hz):
//        - 4th-order Butterworth HPF (2 cascaded biquads, -24 dB/oct) at freq_start
//        - 4th-order Butterworth LPF (2 cascaded biquads, -24 dB/oct) at freq_end
//        - Placed immediately before audio output & 1 GB WAV ring recorder

package main

import "core:fmt"
import "core:math"
import "core:strings"

// ---------------------------------------------------------------------------
// 1. European RDS Program Type (PTY) Names (IEC 62106 Annex F)
// ---------------------------------------------------------------------------

RDS_PTY_EU :: [32]string{
	"None",     "News",     "Affairs",  "Info",
	"Sport",    "Educate",  "Drama",    "Culture",
	"Science",  "Varied",   "Pop M",    "Rock M",
	"Easy M",   "Light M",  "Classics", "Other M",
	"Weather",  "Finance",  "Children", "Social",
	"Religion", "Phone In", "Travel",   "Leisure",
	"Jazz",     "Country",  "Nation M", "Oldies",
	"Folk M",   "Document", "TEST",     "Alarm!",
}

// Official IEC 62106 10-bit offset words for 26-bit blocks A, B, C, C', D:
//   g(x) = x^10 + x^8 + x^7 + x^5 + x^4 + x^3 + 1  (binary 10110111001 = 0x5B9)
//   When dividing the received 26-bit codeword C(x) = M(x)*x^10 + R(x) + O(x)
//   directly by g(x), the exact remainder equals the block offset word O(x):
RDS_SYNDROME_A  :: u16(0x0FC)
RDS_SYNDROME_B  :: u16(0x198)
RDS_SYNDROME_C  :: u16(0x168)
RDS_SYNDROME_CP :: u16(0x350)
RDS_SYNDROME_D  :: u16(0x1B4)

// Decoded IEC 62106 / EN 50067 RDS station fields (PI, PTY, PS, RadioText, TP/TA, AF, block counts).
RDS_State :: struct {
	valid          : bool,
	synced         : bool,
	pi_code        : u16,
	pty            : u8,
	tp             : bool,
	ta             : bool,
	music_flag     : bool,
	stereo_flag    : bool,
	ps_chars       : [8]u8,
	ps_mask        : u8,     // Bitmask of received PS segments (0..3)
	rt_chars       : [64]u8,
	rt_ab_flag     : u8,
	rt_len         : int,
	af_list_mhz    : [8]f64,
	af_count       : int,
	good_blocks    : u64,
	good_groups    : u64,
}

// ---------------------------------------------------------------------------
// 2. WBFM Stereo (19 kHz Pilot PLL + 38 kHz L-R Matrix) + 57 kHz RDS Decoder
// ---------------------------------------------------------------------------

// Combined WBFM MPX processor: 19 kHz Pilot PLL, 38 kHz L-R stereo matrix, 50 us de-emphasis, and 57 kHz RDS.
FM_Stereo_RDS_Decoder :: struct {
	fs_mpx          : f64, // Intermediate MPX sample rate (~240 kS/s)

	// 19 kHz Stereo Pilot BPF (4th-order, 2 cascaded Q=35 biquads) + 2nd-order PLL
	pilot_bpf1      : Biquad_f64,
	pilot_bpf2      : Biquad_f64,
	pilot_phase     : f64,
	pilot_freq      : f64, // rad/sample (~2*pi*19000 / fs_mpx)
	pilot_nom_freq  : f64,
	pilot_alpha     : f64,
	pilot_beta      : f64,
	pilot_i_avg     : f64, // Coherent in-phase pilot amplitude
	pilot_pwr_avg   : f64, // Total power in 19 kHz pilot band
	pilot_locked    : bool,
	stereo_blend    : f64, // Smooth 0.0 (mono) .. 1.0 (full stereo separation)

	// Mono (L+R) and Stereo Difference (L-R) 15 kHz LPFs (4th-order) + 50 us De-Emphasis
	sum_lpf1        : Biquad_f64,
	sum_lpf2        : Biquad_f64,
	diff_lpf1       : Biquad_f64,
	diff_lpf2       : Biquad_f64,
	deemph_l        : f64,
	deemph_r        : f64,
	deemph_a        : f64,

	// 57 kHz RDS BPSK baseband front-end (6th-order Butterworth 2.0 kHz -> rejects 38 kHz L-R audio spillover!)
	rds_lpf_i1      : Biquad_f64,
	rds_lpf_i2      : Biquad_f64,
	rds_lpf_i3      : Biquad_f64,
	rds_lpf_q1      : Biquad_f64,
	rds_lpf_q2      : Biquad_f64,
	rds_lpf_q3      : Biquad_f64,
	rds_free_phase  : f64, // Fallback 57 kHz oscillator when station is mono with RDS
	rds_costas_ph   : f64, // Fine BPSK carrier phase trim (rad)
	rds_costas_frq  : f64,
	rds_decim_cnt   : int,
	rds_decim_r     : int, // Decimates fs_mpx -> ~19..24 kS/s for symbol clock recovery
	rds_sym_phase   : f64, // Fractional symbol phase [0 .. 1) at 1187.5 Hz
	rds_sym_inc     : f64, // 1187.5 / (fs_mpx / rds_decim_r)
	rds_hist        : [32]f64, // Sliding baseband history for exact biphase matched filter
	rds_hist_pos    : int,
	rds_sym_len_n   : int, // Integer samples per RDS symbol (~16..20 @ ~20 kS/s)
	rds_mf_prev     : f64, // Previous matched-filter output for peak-locking timing loop
	rds_mf_prev2    : f64,
	rds_prev_raw_bit: u8,  // For differential Manchester decoding

	// IEC 62106 26-bit shift register & 4-block group assembler
	rds_reg         : u32,
	rds_bits_seen   : int,
	rds_acq_pending : bool, // True after 1st Block-A hit; requires consecutive Block-B match to confirm sync!
	rds_acq_bits    : int,
	rds_acq_blk_a   : u16,
	rds_expect_blk  : int, // 0=A, 1=B, 2=C, 3=D
	rds_bit_in_blk  : int,
	rds_bad_blks    : int,
	rds_grp_data    : [4]u16,
	rds_grp_ok      : [4]bool,

	rds             : RDS_State,
}

// Creates and configures an FM_Stereo_RDS_Decoder for intermediate MPX sample rate fs_mpx (Hz).
fm_stereo_rds_init :: proc(fs_mpx: f64) -> FM_Stereo_RDS_Decoder {
	d := FM_Stereo_RDS_Decoder{}
	fm_stereo_rds_configure(&d, fs_mpx)
	return d
}

// Recalculates 19 kHz pilot PLL, 15 kHz LPF, 50 us de-emphasis, and 57 kHz RDS filters for fs_mpx.
fm_stereo_rds_configure :: proc(d: ^FM_Stereo_RDS_Decoder, fs_mpx: f64) {
	fs := max(120_000.0, fs_mpx)
	d.fs_mpx = fs

	// 19 kHz Pilot bandpass & 2nd-order PLL (loop BW ~18 Hz, damping 0.707)
	d.pilot_bpf1 = biquad_bandpass(fs, 19_000.0, 35.0)
	d.pilot_bpf2 = biquad_bandpass(fs, 19_000.0, 35.0)
	d.pilot_nom_freq = TWO_PI * 19_000.0 / fs
	d.pilot_freq = d.pilot_nom_freq
	wn := TWO_PI * 18.0 / fs
	zeta := 0.7071067811865475
	d.pilot_alpha = 2.0 * zeta * wn
	d.pilot_beta  = wn * wn

	// 15 kHz 4th-order Butterworth audio LPFs for (L+R) and demodulated (L-R)
	d.sum_lpf1  = biquad_lowpass(fs, 15_000.0, 0.5411961)
	d.sum_lpf2  = biquad_lowpass(fs, 15_000.0, 1.3065630)
	d.diff_lpf1 = biquad_lowpass(fs, 15_000.0, 0.5411961)
	d.diff_lpf2 = biquad_lowpass(fs, 15_000.0, 1.3065630)
	d.deemph_a  = 1.0 - math.exp(-1.0 / (fs * 50e-6)) // 50 us EU/Portugal FM de-emphasis

	// 57 kHz RDS baseband 6th-order Butterworth LPFs (2.0 kHz cutoff -> -36 dB/oct rejects 38 kHz L-R stereo spillover!)
	// Exact 6th-order Butterworth Q values: 0.5176381, 0.7071068, 1.9318517
	d.rds_lpf_i1 = biquad_lowpass(fs, 2000.0, 0.5176381)
	d.rds_lpf_i2 = biquad_lowpass(fs, 2000.0, 0.7071068)
	d.rds_lpf_i3 = biquad_lowpass(fs, 2000.0, 1.9318517)
	d.rds_lpf_q1 = biquad_lowpass(fs, 2000.0, 0.5176381)
	d.rds_lpf_q2 = biquad_lowpass(fs, 2000.0, 0.7071068)
	d.rds_lpf_q3 = biquad_lowpass(fs, 2000.0, 1.9318517)
	d.rds_decim_r = max(1, int(math.floor(fs / 22_000.0)))
	rds_rate := fs / f64(d.rds_decim_r)
	d.rds_sym_inc = 1187.5 / rds_rate
	d.rds_sym_len_n = math.clamp(int(math.round(rds_rate / 1187.5)), 8, 30)

	fm_stereo_rds_reset(d)
}

// Clears all filter states, PLL phase/lock, and decoded RDS station fields on station retune.
fm_stereo_rds_reset :: proc(d: ^FM_Stereo_RDS_Decoder) {
	biquad_reset(&d.pilot_bpf1); biquad_reset(&d.pilot_bpf2)
	biquad_reset(&d.sum_lpf1);   biquad_reset(&d.sum_lpf2)
	biquad_reset(&d.diff_lpf1);  biquad_reset(&d.diff_lpf2)
	biquad_reset(&d.rds_lpf_i1); biquad_reset(&d.rds_lpf_i2); biquad_reset(&d.rds_lpf_i3)
	biquad_reset(&d.rds_lpf_q1); biquad_reset(&d.rds_lpf_q2); biquad_reset(&d.rds_lpf_q3)
	d.pilot_phase = 0.0
	d.pilot_freq = d.pilot_nom_freq
	d.pilot_i_avg = 0.0
	d.pilot_pwr_avg = 1e-8
	d.pilot_locked = false
	d.stereo_blend = 0.0
	d.deemph_l = 0.0
	d.deemph_r = 0.0
	d.rds_free_phase = 0.0
	d.rds_costas_ph = 0.0
	d.rds_costas_frq = 0.0
	d.rds_decim_cnt = 0
	d.rds_sym_phase = 0.0
	d.rds_hist = {}
	d.rds_hist_pos = 0
	d.rds_mf_prev = 0.0
	d.rds_mf_prev2 = 0.0
	d.rds_prev_raw_bit = 0
	d.rds_reg = 0
	d.rds_bits_seen = 0
	d.rds_acq_pending = false
	d.rds_acq_bits = 0
	d.rds_acq_blk_a = 0
	d.rds_expect_blk = 0
	d.rds_bit_in_blk = 0
	d.rds_bad_blks = 0
	d.rds_grp_data = {}
	d.rds_grp_ok = {}
	d.rds = {}
	for i in 0 ..< 8  { d.rds.ps_chars[i] = ' ' }
	for i in 0 ..< 64 { d.rds.rt_chars[i] = ' ' }
}

// Compute exact 10-bit IEC 62106 RDS CRC syndrome over 26-bit block word.
rds_compute_syndrome :: #force_inline proc(block26: u32) -> u16 {
	// Generator polynomial g(x) = 0x5B9 (degree 10); shift bit-by-bit MSB-first
	reg: u32 = 0
	for i := 25; i >= 0; i -= 1 {
		bit := (block26 >> u32(i)) & 1
		msb := (reg >> 9) & 1
		reg = ((reg << 1) | bit) & 0x3FF
		if msb != 0 {
			reg ~= 0x1B9 // Lower 10 bits of 0x5B9
		}
	}
	return u16(reg & 0x3FF)
}

// Encode a 16-bit RDS data word + 10-bit offset word into a valid 26-bit RDS block (for self-tests!).
rds_encode_block :: proc(data16: u16, offset_word: u16) -> u32 {
	// Systematic CRC-10 remainder of data16 * x^10 mod 0x5B9
	reg: u32 = 0
	for i := 15; i >= 0; i -= 1 {
		bit := (u32(data16) >> u32(i)) & 1
		fb := ((reg >> 9) & 1) ~ bit
		reg = (reg << 1) & 0x3FF
		if fb != 0 {
			reg ~= 0x1B9
		}
	}
	check := u16(reg & 0x3FF) ~ offset_word
	return (u32(data16) << 10) | u32(check)
}

// Decodes an RDS 8-bit Alternative Frequency code (1..204 -> 87.6..107.9 MHz) and appends if unique.
rds_add_af_code :: proc(rds: ^RDS_State, code: u8) {
	if code < 1 || code > 204 { return }
	freq_mhz := 87.5 + f64(code) * 0.1
	for i in 0 ..< rds.af_count {
		if math.abs(rds.af_list_mhz[i] - freq_mhz) < 0.05 { return }
	}
	if rds.af_count < len(rds.af_list_mhz) {
		rds.af_list_mhz[rds.af_count] = freq_mhz
		rds.af_count += 1
	}
}

// Maps non-printable RDS byte values cleanly to ASCII space.
rds_sanitize_char :: #force_inline proc(c: u8) -> u8 {
	if c >= 0x20 && c <= 0x7E {
		return c
	}
	return ' '
}

// Decodes a synchronized 4-block (104-bit) RDS group (Group 0A/0B PS/AF/TA and Group 2A/2B RadioText).
rds_process_group :: proc(d: ^FM_Stereo_RDS_Decoder) {
	if !d.rds_grp_ok[0] || !d.rds_grp_ok[1] { return }
	rds := &d.rds
	rds.valid = true
	rds.good_groups += 1
	rds.pi_code = d.rds_grp_data[0]

	blk_b := d.rds_grp_data[1]
	grp_type := (blk_b >> 12) & 0x0F
	version_b := ((blk_b >> 11) & 1) != 0
	rds.tp  = ((blk_b >> 10) & 1) != 0
	rds.pty = u8((blk_b >> 5) & 0x1F)

	switch grp_type {
	case 0: // Group 0A / 0B: Basic tuning, TA, Music/Speech, DI Stereo, AF, and 8-char PS Name!
		rds.ta         = ((blk_b >> 4) & 1) != 0
		rds.music_flag = ((blk_b >> 3) & 1) != 0
		di_bit         := ((blk_b >> 2) & 1) != 0
		seg_addr       := int(blk_b & 0x03)
		if seg_addr == 3 {
			rds.stereo_flag = di_bit
		}
		if !version_b && d.rds_grp_ok[2] {
			rds_add_af_code(rds, u8((d.rds_grp_data[2] >> 8) & 0xFF))
			rds_add_af_code(rds, u8(d.rds_grp_data[2] & 0xFF))
		}
		if d.rds_grp_ok[3] {
			c0 := rds_sanitize_char(u8((d.rds_grp_data[3] >> 8) & 0xFF))
			c1 := rds_sanitize_char(u8(d.rds_grp_data[3] & 0xFF))
			rds.ps_chars[seg_addr * 2]     = c0
			rds.ps_chars[seg_addr * 2 + 1] = c1
			rds.ps_mask |= (1 << u8(seg_addr))
		}

	case 2: // Group 2A / 2B: 64-character RadioText (RT)
		ab := u8((blk_b >> 4) & 1)
		seg := int(blk_b & 0x0F)
		if ab != rds.rt_ab_flag {
			rds.rt_ab_flag = ab
			for i in 0 ..< 64 { rds.rt_chars[i] = ' ' }
			rds.rt_len = 0
		}
		if !version_b {
			// Group 2A: 4 characters per group (2 in C, 2 in D)
			base := seg * 4
			if d.rds_grp_ok[2] && base + 1 < 64 {
				rds.rt_chars[base]     = rds_sanitize_char(u8((d.rds_grp_data[2] >> 8) & 0xFF))
				rds.rt_chars[base + 1] = rds_sanitize_char(u8(d.rds_grp_data[2] & 0xFF))
				if base + 2 > rds.rt_len { rds.rt_len = base + 2 }
			}
			if d.rds_grp_ok[3] && base + 3 < 64 {
				rds.rt_chars[base + 2] = rds_sanitize_char(u8((d.rds_grp_data[3] >> 8) & 0xFF))
				rds.rt_chars[base + 3] = rds_sanitize_char(u8(d.rds_grp_data[3] & 0xFF))
				if base + 4 > rds.rt_len { rds.rt_len = base + 4 }
			}
		} else {
			// Group 2B: 2 characters per group (in D)
			base := seg * 2
			if d.rds_grp_ok[3] && base + 1 < 32 {
				rds.rt_chars[base]     = rds_sanitize_char(u8((d.rds_grp_data[3] >> 8) & 0xFF))
				rds.rt_chars[base + 1] = rds_sanitize_char(u8(d.rds_grp_data[3] & 0xFF))
				if base + 2 > rds.rt_len { rds.rt_len = base + 2 }
			}
		}
	}
}

// Shifts one differentially decoded RDS bit into the 26-bit CRC-10 syndrome synchronizer.
rds_push_bit :: proc(d: ^FM_Stereo_RDS_Decoder, bit: u8) {
	d.rds_reg = ((d.rds_reg << 1) | u32(bit & 1)) & 0x03FF_FFFF
	d.rds_bits_seen += 1
	if d.rds_bits_seen < 26 { return }

	if !d.rds.synced {
		// 2-block verified acquisition (Block A followed 26 bits later by Block B):
		// cuts false-sync rate on random noise from 1/1024 (~1/sec) down to 1/1,048,576!
		if d.rds_acq_pending {
			d.rds_acq_bits += 1
			if d.rds_acq_bits >= 26 {
				syn_b := rds_compute_syndrome(d.rds_reg)
				if syn_b == RDS_SYNDROME_B {
					d.rds.synced = true
					d.rds.good_blocks += 2
					d.rds_grp_data = {}
					d.rds_grp_ok = {}
					d.rds_grp_data[0] = d.rds_acq_blk_a
					d.rds_grp_ok[0] = true
					d.rds_grp_data[1] = u16((d.rds_reg >> 10) & 0xFFFF)
					d.rds_grp_ok[1] = true
					d.rds_expect_blk = 2
					d.rds_bit_in_blk = 0
					d.rds_bad_blks = 0
					d.rds_acq_pending = false
					return
				}
				d.rds_acq_pending = false
				// Fall through to check if current bit position itself is a valid Block A
			} else {
				return
			}
		}
		syn := rds_compute_syndrome(d.rds_reg)
		if syn == RDS_SYNDROME_A {
			pi_cand := u16((d.rds_reg >> 10) & 0xFFFF)
			if pi_cand != 0 {
				d.rds_acq_pending = true
				d.rds_acq_bits = 0
				d.rds_acq_blk_a = pi_cand
			}
		}
		return
	}

	d.rds_bit_in_blk += 1
	if d.rds_bit_in_blk < 26 { return }
	d.rds_bit_in_blk = 0

	syn := rds_compute_syndrome(d.rds_reg)
	matched := false
	switch d.rds_expect_blk {
	case 0: matched = (syn == RDS_SYNDROME_A)
	case 1: matched = (syn == RDS_SYNDROME_B)
	case 2: matched = (syn == RDS_SYNDROME_C || syn == RDS_SYNDROME_CP)
	case 3: matched = (syn == RDS_SYNDROME_D)
	}

	if matched {
		d.rds.good_blocks += 1
		d.rds_bad_blks = 0
		if d.rds_expect_blk == 0 {
			d.rds_grp_data = {}
			d.rds_grp_ok = {}
		}
		d.rds_grp_data[d.rds_expect_blk] = u16((d.rds_reg >> 10) & 0xFFFF)
		d.rds_grp_ok[d.rds_expect_blk] = true
		if d.rds_expect_blk == 3 {
			rds_process_group(d)
		}
	} else {
		d.rds_bad_blks += 1
		if d.rds_bad_blks >= 24 {
			// Lost frame sync: drop back to fast bit-sliding acquisition
			d.rds.synced = false
			d.rds_bad_blks = 0
			return
		}
	}
	d.rds_expect_blk = (d.rds_expect_blk + 1) & 3
}

// Feed one MPX baseband sample (at fs_mpx ~240 kS/s) through Stereo Pilot PLL,
// 38 kHz L-R Matrix, 50 us EU De-Emphasis, and 57 kHz RDS BPSK Decoder!
// Returns de-emphasized stereo audio pair (left, right) at fs_mpx.
fm_stereo_rds_process_sample :: proc(d: ^FM_Stereo_RDS_Decoder, mpx: f64, want_stereo: bool) -> (left: f64, right: f64) {
	// 1. 19 kHz Pilot Tone Extraction & 2nd-Order Coherent PLL
	p := biquad_process(&d.pilot_bpf1, mpx)
	p  = biquad_process(&d.pilot_bpf2, p)

	c19 := math.cos(d.pilot_phase)
	s19 := math.sin(d.pilot_phase)
	// Phase detector: p = A*cos(phi_true) -> p * (-sin(phi)) ~= (A/2)*sin(phi_true - phi)
	p_norm := math.sqrt(max(1e-10, d.pilot_pwr_avg))
	err19 := math.clamp((p * (-s19)) / p_norm, -1.0, 1.0)

	max_df := TWO_PI * 45.0 / d.fs_mpx
	d.pilot_freq = math.clamp(d.pilot_freq + d.pilot_beta * err19, d.pilot_nom_freq - max_df, d.pilot_nom_freq + max_df)
	d.pilot_phase += d.pilot_freq + d.pilot_alpha * err19
	if d.pilot_phase > math.PI       { d.pilot_phase -= TWO_PI }
	else if d.pilot_phase < -math.PI { d.pilot_phase += TWO_PI }

	// Coherent pilot lock metric (compares in-phase coherent pilot vs pilot-band RMS)
	d.pilot_i_avg   = 0.9995 * d.pilot_i_avg + 0.0005 * (p * c19)
	d.pilot_pwr_avg = 0.9995 * d.pilot_pwr_avg + 0.0005 * (p * p)
	coh_ratio := math.abs(d.pilot_i_avg) / max(1e-7, math.sqrt(d.pilot_pwr_avg))
	d.pilot_locked = (coh_ratio > 0.38 && d.pilot_pwr_avg > 1e-6)

	// Smoothly blend Stereo separation when pilot is locked and Stereo mode is active
	target_blend := 1.0 if (want_stereo && d.pilot_locked) else 0.0
	d.stereo_blend = 0.9992 * d.stereo_blend + 0.0008 * target_blend

	// 2. Mono (L+R) 15 kHz LPF and Coherent 38 kHz (2*phi_19k) Stereo Difference (L-R)
	sum_a := biquad_process(&d.sum_lpf1, mpx)
	sum_a  = biquad_process(&d.sum_lpf2, sum_a)

	// cos(2*phi) = 2*c19^2 - 1 (exact coherent double-angle identity, zero trig overhead!)
	c38 := 2.0 * c19 * c19 - 1.0
	diff_raw := 2.0 * mpx * c38
	diff_a := biquad_process(&d.diff_lpf1, diff_raw)
	diff_a  = biquad_process(&d.diff_lpf2, diff_a)

	// Stereo matrix + 50 us EU de-emphasis on independent L and R channels
	l_pre := sum_a + d.stereo_blend * diff_a
	r_pre := sum_a - d.stereo_blend * diff_a
	d.deemph_l = d.deemph_a * l_pre + (1.0 - d.deemph_a) * d.deemph_l
	d.deemph_r = d.deemph_a * r_pre + (1.0 - d.deemph_a) * d.deemph_r

	// 3. 57 kHz RDS Subcarrier Downconversion (exact 3*phi_19k when pilot locked, else free 57 kHz)
	d.rds_free_phase += TWO_PI * 57_000.0 / d.fs_mpx
	if d.rds_free_phase > math.PI { d.rds_free_phase -= TWO_PI }
	phi57 := (3.0 * d.pilot_phase if d.pilot_locked else d.rds_free_phase) + d.rds_costas_ph
	ri := biquad_process(&d.rds_lpf_i1, mpx * math.cos(phi57))
	ri  = biquad_process(&d.rds_lpf_i2, ri)
	ri  = biquad_process(&d.rds_lpf_i3, ri)
	rq := biquad_process(&d.rds_lpf_q1, -mpx * math.sin(phi57))
	rq  = biquad_process(&d.rds_lpf_q2, rq)
	rq  = biquad_process(&d.rds_lpf_q3, rq)

	// Decimate RDS complex baseband to ~20..24 kS/s for Costas BPSK + 1187.5 bps Manchester clock
	d.rds_decim_cnt += 1
	if d.rds_decim_cnt >= d.rds_decim_r {
		d.rds_decim_cnt = 0

		// 2nd-order BPSK Costas phase trim (sign(I)*Q drives residual carrier phase to 0)
		mag_r := math.hypot(ri, rq)
		if mag_r > 1e-6 {
			c_err := (rq / mag_r) if ri >= 0.0 else (-rq / mag_r)
			d.rds_costas_frq = math.clamp(d.rds_costas_frq + 0.0002 * c_err, -0.02, 0.02)
			d.rds_costas_ph += d.rds_costas_frq + 0.02 * c_err
			if d.rds_costas_ph > math.PI       { d.rds_costas_ph -= TWO_PI }
			else if d.rds_costas_ph < -math.PI { d.rds_costas_ph += TWO_PI }
		}

		// Exact sliding biphase (Manchester) matched filter at ~20 kS/s:
		//   mf[n] = sum(older half-symbol) - sum(newer half-symbol)
		// Peaks cleanly at exact symbol end regardless of initial bit phase!
		d.rds_hist[d.rds_hist_pos] = ri
		d.rds_hist_pos = (d.rds_hist_pos + 1) & 31

		ns := d.rds_sym_len_n
		half_n := ns / 2
		s_new := 0.0
		s_old := 0.0
		for k in 0 ..< half_n {
			s_new += d.rds_hist[(d.rds_hist_pos - 1 - k) & 31]
			s_old += d.rds_hist[(d.rds_hist_pos - 1 - half_n - k) & 31]
		}
		mf_now := (s_old - s_new) / f64(max(1, half_n))

		d.rds_sym_phase += d.rds_sym_inc
		if d.rds_sym_phase >= 1.0 {
			d.rds_sym_phase -= 1.0
			// Use center strobe mf_prev and nudge symbol clock toward |mf| peak (early-late)
			sym_val := d.rds_mf_prev
			early := math.abs(d.rds_mf_prev2)
			late  := math.abs(mf_now)
			if early + late > 1e-6 {
				// If late > early, strobe was slightly early -> slow phase slightly so next strobe hits peak!
				t_err := (early - late) / (early + late)
				d.rds_sym_phase = math.clamp(d.rds_sym_phase + 0.06 * t_err, -0.25, 0.99)
			}

			raw_bit: u8 = 1 if sym_val >= 0.0 else 0
			diff_bit := raw_bit ~ d.rds_prev_raw_bit
			d.rds_prev_raw_bit = raw_bit
			rds_push_bit(d, diff_bit)
		}
		d.rds_mf_prev2 = d.rds_mf_prev
		d.rds_mf_prev  = mf_now
	}

	return d.deemph_l, d.deemph_r
}

// Format concise single-line RDS banner for the FM Broadcast terminal UI.
rds_format_banner :: proc(d: ^FM_Stereo_RDS_Decoder, buf: []u8) -> string {
	st_tag := "STEREO-LOCK" if d.pilot_locked else "MONO"
	if !d.rds.valid {
		return fmt.bprintf(buf, "FM-MPX: [%s] | RDS: Searching 57 kHz subcarrier...", st_tag)
	}
	rds := &d.rds
	ps := strings.trim_right_space(string(rds.ps_chars[:]))
	if len(ps) == 0 { ps = "--------" }
	pty_tbl := RDS_PTY_EU
	pty_name := pty_tbl[min(int(rds.pty), 31)]
	ta_tag := " [TA!]" if rds.ta else (" [TP]" if rds.tp else "")
	rt := strings.trim_space(string(rds.rt_chars[:min(64, max(0, rds.rt_len))]))
	if len(rt) > 54 { rt = rt[:54] }
	if len(rt) > 0 {
		return fmt.bprintf(buf, "FM-MPX: [%s] | RDS: [PI:%04X] [%-8s] [%s]%s RT: %s",
			st_tag, rds.pi_code, ps, pty_name, ta_tag, rt)
	}
	return fmt.bprintf(buf, "FM-MPX: [%s] | RDS: [PI:%04X] [%-8s] [%s]%s (blks=%d grps=%d)",
		st_tag, rds.pi_code, ps, pty_name, ta_tag, rds.good_blocks, rds.good_groups)
}

// ---------------------------------------------------------------------------
// 3. Real-Time Adaptive CW Morse Code Decoder (700 Hz BFO, 5..48 WPM, f64)
// ---------------------------------------------------------------------------

// Maps an ITU International Morse dot/dash string to its ASCII character.
Morse_Entry :: struct {
	code : string,
	ch   : u8,
}

ITU_MORSE_TABLE :: [50]Morse_Entry{
	{".-",    'A'}, {"-...",  'B'}, {"-.-.",  'C'}, {"-..",   'D'},
	{".",     'E'}, {"..-.",  'F'}, {"--.",   'G'}, {"....",  'H'},
	{"..",    'I'}, {".---",  'J'}, {"-.-",   'K'}, {".-..",  'L'},
	{"--",    'M'}, {"-.",    'N'}, {"---",   'O'}, {".--.",  'P'},
	{"--.-",  'Q'}, {".-.",   'R'}, {"...",   'S'}, {"-",     'T'},
	{"..-",   'U'}, {"...-",  'V'}, {".--",   'W'}, {"-..-",  'X'},
	{"-.--",  'Y'}, {"--..",  'Z'},
	{"-----", '0'}, {".----", '1'}, {"..---", '2'}, {"...--", '3'},
	{"....-", '4'}, {".....", '5'}, {"-....", '6'}, {"--...", '7'},
	{"---..", '8'}, {"----.", '9'},
	{".-.-.-",'.'}, {"--..--",','}, {"..--..",'?'}, {"-..-.", '/'},
	{"-...-", '='}, {".-.-.", '+'}, {"-....-",'-'}, {"-.--.", '('},
	{"-.--.-",')'}, {".--.-.",'@'}, {"---...",':'}, {".-..-.",'"'},
	{"...-.-",'*'}, {"-.-.-", '!'},
}

MORSE_TAPE_LEN :: 240

// Real-time adaptive CW Morse decoder (700 Hz quadrature envelope detector, 5..48 WPM tracker, text tape).
Morse_Decoder :: struct {
	fs_hz        : f64,
	bfo_phase    : f64,
	bfo_inc      : f64,
	env_lpf_i    : Biquad_f64,
	env_lpf_q    : Biquad_f64,

	// Adaptive signal envelope & hysteresis slicer
	env_peak     : f64,
	env_floor    : f64,
	tone_on      : bool,
	state_ms     : f64,
	dit_ms       : f64, // Adaptive dit length in ms (1200 / WPM)
	est_wpm      : f64,
	word_spaced  : bool,

	// Current Morse symbol buffer (up to 8 dits/dahs) & rolling decoded text tape
	sym_buf      : [8]u8,
	sym_len      : int,
	tape         : [MORSE_TAPE_LEN]u8,
	tape_len     : int,
}

// Initializes a Morse_Decoder tuned to bfo_hz (default 700 Hz) at audio sample rate fs_hz.
morse_decoder_init :: proc(fs_hz: f64 = CHANNEL_RATE_HZ, bfo_hz: f64 = 700.0) -> Morse_Decoder {
	m := Morse_Decoder{
		fs_hz     = fs_hz,
		bfo_inc   = TWO_PI * bfo_hz / fs_hz,
		env_lpf_i = biquad_lowpass(fs_hz, 95.0, 0.707),
		env_lpf_q = biquad_lowpass(fs_hz, 95.0, 0.707),
		env_peak  = 0.05,
		env_floor = 0.005,
		dit_ms    = 75.0, // Initial guess: 16 WPM (adapts automatically 5..48 WPM)
		est_wpm   = 16.0,
	}
	return m
}

// Resets envelope filters, adaptive WPM estimate, symbol buffer, and decoded tape.
morse_decoder_reset :: proc(m: ^Morse_Decoder) {
	biquad_reset(&m.env_lpf_i)
	biquad_reset(&m.env_lpf_q)
	m.bfo_phase   = 0.0
	m.env_peak    = 0.05
	m.env_floor   = 0.005
	m.tone_on     = false
	m.state_ms    = 0.0
	m.dit_ms      = 75.0
	m.est_wpm     = 16.0
	m.word_spaced = true
	m.sym_len     = 0
	m.tape_len    = 0
}

// Clears the rolling decoded CW character tape while preserving current WPM speed lock.
morse_decoder_clear_tape :: proc(m: ^Morse_Decoder) {
	m.sym_len = 0
	m.tape_len = 0
	m.word_spaced = true
}

// Looks up a dot/dash Morse sequence in ITU_MORSE_TABLE, returning '?' if unrecognized.
morse_lookup :: proc(sym: string) -> u8 {
	tbl := ITU_MORSE_TABLE
	for e in tbl {
		if e.code == sym {
			return e.ch
		}
	}
	return '?'
}

// Appends a decoded ASCII character to the rolling tape, collapsing duplicate spaces.
morse_append_char :: proc(m: ^Morse_Decoder, ch: u8) {
	if ch == ' ' && (m.tape_len == 0 || m.tape[m.tape_len - 1] == ' ') {
		return
	}
	if m.tape_len >= MORSE_TAPE_LEN {
		// Scroll rolling tape left by 1 character
		copy(m.tape[0:MORSE_TAPE_LEN - 1], m.tape[1:MORSE_TAPE_LEN])
		m.tape_len = MORSE_TAPE_LEN - 1
	}
	m.tape[m.tape_len] = ch
	m.tape_len += 1
}

// Translates the buffered dit/dah sequence into a character and clears the symbol buffer.
morse_flush_symbol :: proc(m: ^Morse_Decoder) {
	if m.sym_len <= 0 { return }
	ch := morse_lookup(string(m.sym_buf[:m.sym_len]))
	morse_append_char(m, ch)
	m.sym_len = 0
	m.word_spaced = false
}

// Feed block of 24 kS/s f64 CW demodulated audio into adaptive Morse decoder.
morse_decoder_process_block :: proc(m: ^Morse_Decoder, audio: []f64) {
	if len(audio) == 0 { return }
	dt_ms := 1000.0 / m.fs_hz

	for s in audio {
		// Quadrature 700 Hz coherent envelope detector (zero beat ripple!)
		ci := math.cos(m.bfo_phase)
		sq := math.sin(m.bfo_phase)
		m.bfo_phase += m.bfo_inc
		if m.bfo_phase > math.PI { m.bfo_phase -= TWO_PI }

		ei := biquad_process(&m.env_lpf_i, s * ci)
		eq := biquad_process(&m.env_lpf_q, s * sq)
		env := 2.0 * math.hypot(ei, eq)

		// Adaptive peak & noise floor follower
		if env > m.env_peak {
			m.env_peak = 0.90 * m.env_peak + 0.10 * env
		} else {
			m.env_peak = 0.99992 * m.env_peak + 0.00008 * env
		}
		if env < m.env_floor {
			m.env_floor = 0.96 * m.env_floor + 0.04 * env
		} else {
			m.env_floor = 0.99995 * m.env_floor + 0.00005 * env
		}
		if m.env_peak < m.env_floor + 0.015 {
			m.env_peak = m.env_floor + 0.015
		}

		// Hysteresis mark/space slicer
		span := m.env_peak - m.env_floor
		hi_thr := m.env_floor + 0.50 * span
		lo_thr := m.env_floor + 0.30 * span

		m.state_ms += dt_ms

		if !m.tone_on {
			if env >= hi_thr && span > 0.025 {
				// Space -> Mark transition (ignore <12 ms glitches)
				if m.state_ms >= 12.0 {
					if m.state_ms >= m.dit_ms * 2.1 {
						morse_flush_symbol(m)
					}
					if m.state_ms >= m.dit_ms * 5.2 && !m.word_spaced {
						morse_append_char(m, ' ')
						m.word_spaced = true
					}
				}
				m.tone_on = true
				m.state_ms = 0.0
			} else {
				// Live character / word flush while space continues
				if m.sym_len > 0 && m.state_ms >= m.dit_ms * 2.4 {
					morse_flush_symbol(m)
				}
				if !m.word_spaced && m.state_ms >= m.dit_ms * 5.5 {
					morse_append_char(m, ' ')
					m.word_spaced = true
				}
			}
		} else {
			if env <= lo_thr {
				// Mark -> Space transition: classify dit vs dah and adapt WPM!
				dur := m.state_ms
				if dur >= 18.0 && dur <= 1200.0 {
					is_dah := dur >= (m.dit_ms * 2.0)
					sym: u8 = '-' if is_dah else '.'
					if m.sym_len < len(m.sym_buf) {
						m.sym_buf[m.sym_len] = sym
						m.sym_len += 1
					}
					// Adapt dit length smoothly (dah ~= 3 * dit)
					est_dit := (dur / 3.0) if is_dah else dur
					est_dit = math.clamp(est_dit, 25.0, 240.0) // 5 .. 48 WPM
					m.dit_ms = 0.82 * m.dit_ms + 0.18 * est_dit
					m.est_wpm = 1200.0 / max(20.0, m.dit_ms)
				}
				m.tone_on = false
				m.state_ms = 0.0
			}
		}
	}
}

// Returns up to max_chars of the most recently decoded Morse text for bottom-line UI display.
morse_decoder_tail_text :: proc(m: ^Morse_Decoder, max_chars: int) -> string {
	if m.tape_len <= 0 { return "" }
	start := max(0, m.tape_len - max(1, max_chars))
	return string(m.tape[start:m.tape_len])
}

// ---------------------------------------------------------------------------
// 4. Final-Stage Stereo Audio Bandpass Filter (freq_start .. freq_end Hz, f64)
//    Placed immediately before final audio output & 1 GB WAV ring buffer!
//    6th-order Butterworth HPF (-36 dB/oct) + 6th-order Butterworth LPF (-36 dB/oct)
// ---------------------------------------------------------------------------

// Final-stage 6th-order Butterworth stereo audio bandpass filter [freq_start .. freq_end Hz].
Audio_Final_BPF :: struct {
	fs_hz       : f64,
	enabled     : bool,
	freq_start  : f64, // Lower audio cutoff Hz (20 .. 11400 Hz)
	freq_end    : f64, // Upper audio cutoff Hz (100 .. 11800 Hz)

	// Independent Left & Right 6th-order Butterworth HPF + LPF cascades (-36 dB/oct sharp edges!)
	hpf_l1, hpf_l2, hpf_l3 : Biquad_f64,
	lpf_l1, lpf_l2, lpf_l3 : Biquad_f64,
	hpf_r1, hpf_r2, hpf_r3 : Biquad_f64,
	lpf_r1, lpf_r2, lpf_r3 : Biquad_f64,
}

// Initializes an Audio_Final_BPF with initial enabled state and cutoff frequencies in Hz.
audio_final_bpf_init :: proc(fs_hz: f64 = CHANNEL_RATE_HZ, enabled: bool = false, f_start: f64 = 250.0, f_end: f64 = 3200.0) -> Audio_Final_BPF {
	f := Audio_Final_BPF{
		fs_hz      = fs_hz,
		enabled    = enabled,
		freq_start = f_start,
		freq_end   = f_end,
	}
	audio_final_bpf_update_coeffs(&f)
	return f
}

// Glitch-free live biquad coefficient update (preserves z1/z2 delay state!)
biquad_copy_coeffs :: #force_inline proc(dst: ^Biquad_f64, src: Biquad_f64) {
	dst.b0 = src.b0; dst.b1 = src.b1; dst.b2 = src.b2
	dst.a1 = src.a1; dst.a2 = src.a2
}

// Recomputes 6th-order Butterworth HPF and LPF biquad coefficients in place without audio clicks.
audio_final_bpf_update_coeffs :: proc(f: ^Audio_Final_BPF) {
	if f.fs_hz <= 0.0 {
		f.fs_hz = CHANNEL_RATE_HZ
	}
	f.freq_start = math.clamp(f.freq_start, 20.0, 11_400.0)
	f.freq_end   = math.clamp(f.freq_end, max(f.freq_start + 50.0, 100.0), 11_800.0)

	// Exact 6th-order Butterworth Q factors: Q1 = 0.5176381, Q2 = 0.7071068, Q3 = 1.9318517
	h1 := biquad_highpass(f.fs_hz, f.freq_start, 0.5176381)
	h2 := biquad_highpass(f.fs_hz, f.freq_start, 0.7071068)
	h3 := biquad_highpass(f.fs_hz, f.freq_start, 1.9318517)
	l1 := biquad_lowpass(f.fs_hz,  f.freq_end,   0.5176381)
	l2 := biquad_lowpass(f.fs_hz,  f.freq_end,   0.7071068)
	l3 := biquad_lowpass(f.fs_hz,  f.freq_end,   1.9318517)

	biquad_copy_coeffs(&f.hpf_l1, h1); biquad_copy_coeffs(&f.hpf_l2, h2); biquad_copy_coeffs(&f.hpf_l3, h3)
	biquad_copy_coeffs(&f.lpf_l1, l1); biquad_copy_coeffs(&f.lpf_l2, l2); biquad_copy_coeffs(&f.lpf_l3, l3)
	biquad_copy_coeffs(&f.hpf_r1, h1); biquad_copy_coeffs(&f.hpf_r2, h2); biquad_copy_coeffs(&f.hpf_r3, h3)
	biquad_copy_coeffs(&f.lpf_r1, l1); biquad_copy_coeffs(&f.lpf_r2, l2); biquad_copy_coeffs(&f.lpf_r3, l3)
}

// Updates Audio_Final_BPF enabled state and cutoff frequencies when changed.
audio_final_bpf_set :: proc(f: ^Audio_Final_BPF, enabled: bool, f_start, f_end: f64) {
	uninit  := (f.fs_hz <= 0.0) || (f.hpf_l1.b0 == 0.0 && f.lpf_l1.b0 == 0.0)
	changed := uninit || (math.abs(f.freq_start - f_start) > 0.5) || (math.abs(f.freq_end - f_end) > 0.5)
	f.enabled = enabled
	f.freq_start = f_start
	f.freq_end = f_end
	if changed {
		audio_final_bpf_update_coeffs(f)
	}
}

// Zeroes all Left and Right biquad delay registers inside Audio_Final_BPF.
audio_final_bpf_reset :: proc(f: ^Audio_Final_BPF) {
	biquad_reset(&f.hpf_l1); biquad_reset(&f.hpf_l2); biquad_reset(&f.hpf_l3)
	biquad_reset(&f.lpf_l1); biquad_reset(&f.lpf_l2); biquad_reset(&f.lpf_l3)
	biquad_reset(&f.hpf_r1); biquad_reset(&f.hpf_r2); biquad_reset(&f.hpf_r3)
	biquad_reset(&f.lpf_r1); biquad_reset(&f.lpf_r2); biquad_reset(&f.lpf_r3)
}

// Filters Stereo 24 kS/s f64 Left and Right buffers in place when Audio_Final_BPF is enabled.
audio_final_bpf_process_stereo :: proc(f: ^Audio_Final_BPF, left: []f64, right: []f64) {
	if !f.enabled { return }
	n := min(len(left), len(right))
	for i in 0 ..< n {
		sl := biquad_process(&f.hpf_l1, left[i])
		sl  = biquad_process(&f.hpf_l2, sl)
		sl  = biquad_process(&f.hpf_l3, sl)
		sl  = biquad_process(&f.lpf_l1, sl)
		sl  = biquad_process(&f.lpf_l2, sl)
		left[i] = biquad_process(&f.lpf_l3, sl)

		sr := biquad_process(&f.hpf_r1, right[i])
		sr  = biquad_process(&f.hpf_r2, sr)
		sr  = biquad_process(&f.hpf_r3, sr)
		sr  = biquad_process(&f.lpf_r1, sr)
		sr  = biquad_process(&f.lpf_r2, sr)
		right[i] = biquad_process(&f.lpf_r3, sr)
	}
}
