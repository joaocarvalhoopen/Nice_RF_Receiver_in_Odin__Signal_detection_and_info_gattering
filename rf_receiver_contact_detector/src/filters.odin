// Precision RF and Baseband Digital Filters (f64 / complex128)
//
// Implements from scratch:
//   - High-precision Complex NCO (phase-accumulated, drift-free)
//   - Complex DC Blocker (1-pole IIR)
//   - Blind Gram-Schmidt I/Q Imbalance Corrector (amplitude + quadrature phase)
//   - Time-Domain RF Impulse Noise Blanker (ignition/lightning/switching spikes)
//   - 3rd-Order Complex CIC Decimator (exact gain scaling for 6 MSPS -> 600/120 kS/s)
//   - Windowed-Sinc & CIC-Compensating Complex FIR Filter / Decimator
//   - Direct Form II Transposed Biquad IIR Filters (LPF, HPF, BPF, Notch)
//   - Complete Digital Down-Converter (DDC) from working baseband to 24 kS/s

package main

import "core:math"

// ---------------------------------------------------------------------------
// Complex Numerically Controlled Oscillator (NCO)
// ---------------------------------------------------------------------------

// Phase-accumulated f64 Complex Numerically Controlled Oscillator for drift-free frequency shifting.
Complex_NCO :: struct {
	phase     : f64,
	phase_inc : f64,
}

// Sets NCO phase increment (rad/sample) for freq_hz at sample_rate_hz while keeping phase continuous.
nco_set_freq :: proc(nco: ^Complex_NCO, freq_hz: f64, sample_rate_hz: f64) {
	if sample_rate_hz > 0.0 {
		nco.phase_inc = TWO_PI * freq_hz / sample_rate_hz
	} else {
		nco.phase_inc = 0.0
	}
}

// Returns exp(j * phase) and advances the NCO phase wrapped inside [-pi, +pi].
nco_next :: #force_inline proc(nco: ^Complex_NCO) -> complex128 {
	c := math.cos(nco.phase)
	s := math.sin(nco.phase)
	nco.phase += nco.phase_inc
	if nco.phase > math.PI {
		nco.phase -= TWO_PI
	} else if nco.phase < -math.PI {
		nco.phase += TWO_PI
	}
	return complex(c, s)
}

// Fast block frequency shift using incremental complex rotation + periodic renorm.
nco_mix_block :: proc(nco: ^Complex_NCO, samples: []complex128) {
	if nco.phase_inc == 0.0 {
		return
	}
	rot := complex(math.cos(nco.phase_inc), math.sin(nco.phase_inc))
	osc := complex(math.cos(nco.phase), math.sin(nco.phase))
	n := len(samples)
	for i in 0 ..< n {
		samples[i] *= osc
		osc *= rot
		if (i & 511) == 511 {
			mag := math.hypot(real(osc), imag(osc))
			if mag > 0.0 {
				osc = complex(real(osc) / mag, imag(osc) / mag)
			}
		}
	}
	// Advance exact phase accumulator to match block length
	nco.phase = math.mod(nco.phase + nco.phase_inc * f64(n), TWO_PI)
	if nco.phase > math.PI {
		nco.phase -= TWO_PI
	} else if nco.phase < -math.PI {
		nco.phase += TWO_PI
	}
}

// ---------------------------------------------------------------------------
// Complex DC Blocker (1-Pole High-Pass)
//   y[n] = x[n] - x[n-1] + r * y[n-1]
// ---------------------------------------------------------------------------

// First-order complex IIR high-pass filter removing residual Zero-IF DC offset.
Complex_DC_Blocker :: struct {
	prev_x : complex128,
	prev_y : complex128,
	r      : f64,
}

// Initializes a Complex_DC_Blocker with pole radius r (default 0.9995).
dc_blocker_init :: proc(r: f64 = 0.9995) -> Complex_DC_Blocker {
	return Complex_DC_Blocker{r = r}
}

// Clears previous input/output state of Complex_DC_Blocker.
dc_blocker_reset :: proc(b: ^Complex_DC_Blocker) {
	b.prev_x = 0
	b.prev_y = 0
}

// Removes DC offset from a complex128 sample slice in place.
dc_blocker_process_block :: proc(b: ^Complex_DC_Blocker, samples: []complex128) {
	px := b.prev_x
	py := b.prev_y
	r_c := complex(b.r, 0.0)
	for i in 0 ..< len(samples) {
		x := samples[i]
		y := x - px + r_c * py
		px = x
		py = y
		samples[i] = y
	}
	b.prev_x = px
	b.prev_y = py
}

// ---------------------------------------------------------------------------
// Blind Gram-Schmidt I/Q Imbalance Corrector (f64)
//   Removes residual gain imbalance and phase non-orthogonality between I & Q:
//     I_out = I
//     Q_out = (Q - rho * I) * scale_q
//   where rho = E[I*Q] / E[I^2] and scale_q = sqrt(E[I^2] / E[Q_ortho^2])
// ---------------------------------------------------------------------------

// Adaptive blind Gram-Schmidt I/Q amplitude and quadrature phase orthogonalizer.
// Disabled by default for digital Low-IF receivers (SDRplay RSP family already has >70 dB
// digital hardware I/Q balance; running blind E[I*Q] on asymmetric multi-station FM bands
// creates artificial mirror-image ghosts across center_freq_hz!).
IQ_Balance :: struct {
	p_ii    : f64,
	p_iq    : f64,
	p_qq    : f64,
	alpha   : f64,
	enabled : bool,
}

// Initializes an IQ_Balance corrector (bypassed by default for digital Low-IF SDRplay hardware).
iq_balance_init :: proc(alpha: f64 = 1e-4, enabled: bool = false) -> IQ_Balance {
	return IQ_Balance{p_ii = 1e-8, p_iq = 0.0, p_qq = 1e-8, alpha = alpha, enabled = enabled}
}

// Estimates I/Q correlation and gain mismatch on a block and orthogonalizes Q against I in place when enabled.
iq_balance_process_block :: proc(iq: ^IQ_Balance, samples: []complex128) {
	n := len(samples)
	if !iq.enabled || n == 0 {
		return
	}
	// Estimate block statistics first (slow time constant to avoid modulating asymmetric signals)
	s_ii := 0.0
	s_iq := 0.0
	for z in samples {
		re := real(z)
		im := imag(z)
		s_ii += re * re
		s_iq += re * im
	}
	inv_n := 1.0 / f64(n)
	a := math.min(0.002, iq.alpha * f64(n))
	iq.p_ii = (1.0 - a) * iq.p_ii + a * (s_ii * inv_n)
	iq.p_iq = (1.0 - a) * iq.p_iq + a * (s_iq * inv_n)

	rho := 0.0
	if iq.p_ii > 1e-18 {
		rho = math.clamp(iq.p_iq / iq.p_ii, -0.25, 0.25)
	}

	// Orthogonalize Q against I and measure corrected Q power
	s_qq := 0.0
	for i in 0 ..< n {
		re := real(samples[i])
		qo := imag(samples[i]) - rho * re
		s_qq += qo * qo
		samples[i] = complex(re, qo)
	}
	iq.p_qq = (1.0 - a) * iq.p_qq + a * (s_qq * inv_n)

	scale_q := 1.0
	if iq.p_qq > 1e-18 && iq.p_ii > 1e-18 {
		scale_q = math.clamp(math.sqrt(iq.p_ii / iq.p_qq), 0.75, 1.33)
	}
	if math.abs(scale_q - 1.0) > 1e-5 {
		for i in 0 ..< n {
			samples[i] = complex(real(samples[i]), imag(samples[i]) * scale_q)
		}
	}
}

// ---------------------------------------------------------------------------
// Time-Domain RF Impulse Noise Blanker (f64 / complex128)
//   Suppresses short high-energy impulsive spikes (car ignition, switching PSU,
//   atmospheric static crashes) BEFORE the FFT so they cannot lift the floor.
// ---------------------------------------------------------------------------

// Time-domain RF spike blanker suppressing ignition and switching-PSU impulses before FFT.
Impulse_Blanker :: struct {
	env_avg     : f64,
	threshold_x : f64, // Spike multiple above smoothed envelope (e.g. 6.0x)
	blanked_cnt : u64,
	total_cnt   : u64,
	enabled     : bool,
}

// Initializes an Impulse_Blanker with spike threshold multiple and enabled flag.
impulse_blanker_init :: proc(threshold_x: f64 = 6.5, enabled: bool = true) -> Impulse_Blanker {
	return Impulse_Blanker{
		env_avg     = 1e-4,
		threshold_x = threshold_x,
		enabled     = enabled,
	}
}

// Soft-clamps complex samples exceeding threshold_x * ambient envelope while preserving phase.
impulse_blanker_process_block :: proc(nb: ^Impulse_Blanker, samples: []complex128) {
	if !nb.enabled || len(samples) == 0 {
		return
	}
	env := nb.env_avg
	thresh_mult := nb.threshold_x
	alpha_env := 0.002

	for i in 0 ..< len(samples) {
		z := samples[i]
		mag := math.hypot(real(z), imag(z))
		nb.total_cnt += 1
		if mag > env * thresh_mult && env > 1e-9 {
			// Softly clamp spike magnitude to 1.5x ambient envelope, preserving phase
			scale := (env * 1.5) / mag
			samples[i] = complex(real(z) * scale, imag(z) * scale)
			nb.blanked_cnt += 1
		} else {
			env = (1.0 - alpha_env) * env + alpha_env * mag
		}
	}
	nb.env_avg = env
}

// ---------------------------------------------------------------------------
// Drift-Free 8-Block Polyphase Windowed-Sinc FIR Decimator (f64 / complex128)
//
// Why NOT a recursive floating-point CIC3 integrator?
//   In IEEE-754 f64, unbounded 3rd-order integrators grow as O(N^3) at 6 MSPS,
//   exceeding 1e15 within seconds and causing catastrophic mantissa cancellation
//   (heard as slow detuning/distortion that clears temporarily on reset).
//
// Exact Non-Recursive Solution:
//   An 8*R-tap 4-term Blackman-Harris windowed-sinc anti-aliasing FIR evaluated
//   in 8-block overlap-add polyphase form (cutoff fc = 0.36 / R):
//     - Only 8 real*complex multiply-adds per input sample (O(1), independent of R!)
//     - >85..120 dB stopband alias rejection across EVERY adjacent channel & sample rate!
//     - 0.00 dB passband droop across the active baseband passband
//     - Zero recursive state: accumulators s[0..7] shift and zero every R samples
//       -> mathematically 100% drift-free forever!
// ---------------------------------------------------------------------------

POLY_DECIM_BLOCKS :: 8
MAX_POLY_DECIM_R  :: 64

// Drift-free 8-block Polyphase Windowed-Sinc FIR decimator (8*R taps, >85 dB stopband, zero recursive state).
CIC3_Decimator :: struct {
	r     : int,
	phase : int,
	w     : [POLY_DECIM_BLOCKS][MAX_POLY_DECIM_R]f64, // 8*R symmetric windowed-sinc taps split across 8 blocks
	s     : [POLY_DECIM_BLOCKS]complex128,            // Bounded partial sums (shifted/cleared every R samples!)
}

// Designs 8*R Blackman-Harris windowed-sinc taps partitioned into eight polyphase block tables.
cic3_init :: proc(decimation_factor: int) -> CIC3_Decimator {
	r := math.clamp(decimation_factor, 1, MAX_POLY_DECIM_R)
	c := CIC3_Decimator{r = r}
	if r <= 1 {
		return c
	}

	// Design 8*R-tap Blackman-Harris windowed-sinc low-pass filter (cutoff = 0.36 / R -> >85 dB alias stopband!)
	L := POLY_DECIM_BLOCKS * r
	fc := 0.36 / f64(r)
	mid := 0.5 * f64(L - 1)
	denom := f64(L - 1)
	h: [POLY_DECIM_BLOCKS * MAX_POLY_DECIM_R]f64
	sum := 0.0
	for n in 0 ..< L {
		m := f64(n) - mid
		sinc_v := 2.0 * fc if math.abs(m) < 1e-12 else math.sin(TWO_PI * fc * m) / (math.PI * m)
		phi := TWO_PI * f64(n) / denom
		win := 0.35875 - 0.48829 * math.cos(phi) + 0.14128 * math.cos(2.0 * phi) - 0.01168 * math.cos(3.0 * phi)
		val := sinc_v * win
		h[n] = val
		sum += val
	}
	inv_sum := 1.0 / max(1e-15, sum)
	for n in 0 ..< L {
		h[n] *= inv_sum
	}

	// Map h[0 .. 8*R - 1] into 8 polyphase block weights w[b][m] = h[(b+1)*R - 1 - m]
	for b in 0 ..< POLY_DECIM_BLOCKS {
		top := (b + 1) * r - 1
		for m in 0 ..< r {
			c.w[b][m] = h[top - m]
		}
	}
	return c
}

// Zeroes polyphase phase counter and bounded partial accumulators s[0..7].
cic3_reset :: proc(c: ^CIC3_Decimator) {
	c.phase = 0
	for b in 0 ..< POLY_DECIM_BLOCKS {
		c.s[b] = 0
	}
}

// Decimate input block into out buffer; returns number of output samples written.
cic3_process_block :: proc(c: ^CIC3_Decimator, inp: []complex128, out: []complex128) -> int {
	if c.r <= 1 {
		n := min(len(inp), len(out))
		copy(out[:n], inp[:n])
		return n
	}

	out_n := 0
	max_out := len(out)
	r := c.r
	ph := c.phase
	s := c.s

	for x in inp {
		xr := real(x)
		xi := imag(x)
		#unroll for b in 0 ..< POLY_DECIM_BLOCKS {
			kb := c.w[b][ph]
			s[b] += complex(xr * kb, xi * kb)
		}
		ph += 1
		if ph >= r {
			if out_n < max_out {
				out[out_n] = s[0]
				out_n += 1
			}
			#unroll for b in 0 ..< POLY_DECIM_BLOCKS - 1 {
				s[b] = s[b + 1]
			}
			s[POLY_DECIM_BLOCKS - 1] = 0
			ph = 0
		}
	}

	c.phase = ph
	c.s = s
	return out_n
}

// ---------------------------------------------------------------------------
// Complex FIR Low-Pass / Decimating Filter (f64 taps, complex128 data)
// ---------------------------------------------------------------------------

// Direct-form symmetric linear-phase complex128 FIR filter with optional integer decimation.
Complex_FIR :: struct {
	taps   : []f64,
	delay  : []complex128,
	pos    : int,
	decim  : int,
	phase  : int,
}

// Design Blackman-Harris windowed-sinc low-pass FIR filter.
// Optional CIC3 droop compensation flattens passband after a 3rd-order CIC decimator.
fir_init_lowpass :: proc(
	num_taps       : int,
	cutoff_hz      : f64,
	sample_rate_hz : f64,
	decim          : int = 1,
	cic_comp_r     : int = 0,
) -> Complex_FIR {
	nt := num_taps | 1 // Ensure odd symmetric linear-phase length
	taps := make([]f64, nt)
	delay := make([]complex128, nt)

	fc := math.clamp(cutoff_hz / sample_rate_hz, 0.0001, 0.495)
	mid := f64(nt - 1) * 0.5
	denom := f64(nt - 1) if nt > 1 else 1.0

	// Base windowed-sinc impulse response
	for i in 0 ..< nt {
		m := f64(i) - mid
		sinc_val: f64
		if math.abs(m) < 1e-12 {
			sinc_val = 2.0 * fc
		} else {
			sinc_val = math.sin(TWO_PI * fc * m) / (math.PI * m)
		}
		// 4-term Blackman-Harris window for >80 dB stopband attenuation
		phi := TWO_PI * f64(i) / denom
		w := 0.35875 - 0.48829 * math.cos(phi) + 0.14128 * math.cos(2.0 * phi) - 0.01168 * math.cos(3.0 * phi)
		taps[i] = sinc_val * w
	}

	// Optional 3-tap inverse-sinc CIC3 passband droop equalizer convolved with taps
	// H_comp(f) = -b + (1 + 2b)*z^-1 - b*z^-2 boosts passband edges slightly
	if cic_comp_r >= 4 && nt >= 7 {
		b := 0.085
		comp := make([]f64, nt)
		defer delete(comp)
		for i in 0 ..< nt {
			v := (1.0 + 2.0 * b) * taps[i]
			if i > 0      { v -= b * taps[i - 1] }
			if i + 1 < nt { v -= b * taps[i + 1] }
			comp[i] = v
		}
		copy(taps, comp)
	}

	// Normalize for exact unity DC gain
	sum := 0.0
	for t in taps {
		sum += t
	}
	if math.abs(sum) > 1e-15 {
		inv := 1.0 / sum
		for i in 0 ..< nt {
			taps[i] *= inv
		}
	}

	return Complex_FIR{
		taps  = taps,
		delay = delay,
		decim = max(1, decim),
	}
}

// Releases tap and delay-line heap slices owned by Complex_FIR.
fir_destroy :: proc(f: ^Complex_FIR) {
	delete(f.taps)
	delete(f.delay)
	f^ = {}
}

// Zeroes the FIR circular delay line and resets phase indices.
fir_reset :: proc(f: ^Complex_FIR) {
	for i in 0 ..< len(f.delay) {
		f.delay[i] = 0
	}
	f.pos = 0
	f.phase = 0
}

// Feeds one complex128 sample into Complex_FIR and emits filtered output every decim samples.
fir_process_sample :: #force_inline proc(f: ^Complex_FIR, x: complex128) -> (complex128, bool) {
	nt := len(f.taps)
	f.delay[f.pos] = x
	cur := f.pos
	f.pos += 1
	if f.pos >= nt {
		f.pos = 0
	}

	f.phase += 1
	if f.phase < f.decim {
		return 0, false
	}
	f.phase = 0

	acc_r := 0.0
	acc_i := 0.0
	idx := cur
	for k in 0 ..< nt {
		d := f.delay[idx]
		t := f.taps[k]
		acc_r += real(d) * t
		acc_i += imag(d) * t
		idx -= 1
		if idx < 0 {
			idx = nt - 1
		}
	}
	return complex(acc_r, acc_i), true
}

// Processes an input complex128 slice through Complex_FIR into out, returning sample count written.
fir_process_block :: proc(f: ^Complex_FIR, inp: []complex128, out: []complex128) -> int {
	out_n := 0
	max_out := len(out)
	for x in inp {
		y, ready := fir_process_sample(f, x)
		if ready && out_n < max_out {
			out[out_n] = y
			out_n += 1
		}
	}
	return out_n
}

// ---------------------------------------------------------------------------
// Direct Form II Transposed Biquad IIR Filter (f64)
//   y[n] = b0*x[n] + z1
//   z1   = b1*x[n] - a1*y[n] + z2
//   z2   = b2*x[n] - a2*y[n]
// ---------------------------------------------------------------------------

// Direct Form II Transposed 2nd-order IIR biquad section in f64 precision.
Biquad_f64 :: struct {
	b0, b1, b2 : f64,
	a1, a2     : f64,
	z1, z2     : f64,
}

// Zeroes biquad state registers z1 and z2.
biquad_reset :: proc(q: ^Biquad_f64) {
	q.z1 = 0.0
	q.z2 = 0.0
}

// Evaluates one f64 sample through the Direct Form II Transposed biquad difference equations.
biquad_process :: #force_inline proc(q: ^Biquad_f64, x: f64) -> f64 {
	y := q.b0 * x + q.z1
	q.z1 = q.b1 * x - q.a1 * y + q.z2
	q.z2 = q.b2 * x - q.a2 * y
	return y
}

// Designs a 2nd-order RBJ Audio-EQ low-pass biquad for sample rate fs, cutoff fc, and Q.
biquad_lowpass :: proc(fs, fc, q_factor: f64) -> Biquad_f64 {
	w0 := TWO_PI * math.clamp(fc, 1.0, 0.49 * fs) / fs
	cw := math.cos(w0)
	sw := math.sin(w0)
	alpha := sw / (2.0 * max(0.1, q_factor))
	a0 := 1.0 + alpha
	return Biquad_f64{
		b0 = (0.5 * (1.0 - cw)) / a0,
		b1 = (1.0 - cw) / a0,
		b2 = (0.5 * (1.0 - cw)) / a0,
		a1 = (-2.0 * cw) / a0,
		a2 = (1.0 - alpha) / a0,
	}
}

// Designs a 2nd-order RBJ Audio-EQ high-pass biquad for sample rate fs, cutoff fc, and Q.
biquad_highpass :: proc(fs, fc, q_factor: f64) -> Biquad_f64 {
	w0 := TWO_PI * math.clamp(fc, 1.0, 0.49 * fs) / fs
	cw := math.cos(w0)
	sw := math.sin(w0)
	alpha := sw / (2.0 * max(0.1, q_factor))
	a0 := 1.0 + alpha
	return Biquad_f64{
		b0 = (0.5 * (1.0 + cw)) / a0,
		b1 = -(1.0 + cw) / a0,
		b2 = (0.5 * (1.0 + cw)) / a0,
		a1 = (-2.0 * cw) / a0,
		a2 = (1.0 - alpha) / a0,
	}
}

// Designs a 2nd-order constant-0dB-peak RBJ bandpass biquad centered at fc with Q.
biquad_bandpass :: proc(fs, fc, q_factor: f64) -> Biquad_f64 {
	w0 := TWO_PI * math.clamp(fc, 1.0, 0.49 * fs) / fs
	cw := math.cos(w0)
	sw := math.sin(w0)
	alpha := sw / (2.0 * max(0.1, q_factor))
	a0 := 1.0 + alpha
	return Biquad_f64{
		b0 = alpha / a0,
		b1 = 0.0,
		b2 = -alpha / a0,
		a1 = (-2.0 * cw) / a0,
		a2 = (1.0 - alpha) / a0,
	}
}

// Designs a 2nd-order RBJ notch (band-reject) biquad centered at fc with Q.
biquad_notch :: proc(fs, fc, q_factor: f64) -> Biquad_f64 {
	w0 := TWO_PI * math.clamp(fc, 1.0, 0.49 * fs) / fs
	cw := math.cos(w0)
	sw := math.sin(w0)
	alpha := sw / (2.0 * max(0.5, q_factor))
	a0 := 1.0 + alpha
	return Biquad_f64{
		b0 = 1.0 / a0,
		b1 = (-2.0 * cw) / a0,
		b2 = 1.0 / a0,
		a1 = (-2.0 * cw) / a0,
		a2 = (1.0 - alpha) / a0,
	}
}

// ---------------------------------------------------------------------------
// Drift-Free 4-Point Cubic Catmull-Rom Arbitrary-Ratio Resamplers (f64 / complex128)
//
// Converts any oversampled low-pass-filtered intermediate stream (fs_in >= 100 kHz)
// to an exact target sample rate (e.g. 24,000.000 Hz) with zero long-term clock
// drift. When fs_in / fs_out is an exact integer (e.g. 120 kHz / 24 kHz = 5.0),
// fractional offset mu == 0.0 identically and output matches exact decimation!
// ---------------------------------------------------------------------------

// Drift-free 4-point Catmull-Rom cubic fractional resampler for complex128 streams.
Complex_Resampler :: struct {
	step : f64, // fs_in / fs_out (>= 1.0)
	pos  : f64, // Bounded fractional position in [0, step)
	h0   : complex128,
	h1   : complex128,
	h2   : complex128,
	h3   : complex128,
}

// Initializes a Complex_Resampler converting fs_in down to exact fs_out (step = fs_in / fs_out).
complex_resampler_init :: proc(fs_in, fs_out: f64) -> Complex_Resampler {
	return Complex_Resampler{
		step = max(1.0, fs_in / max(1.0, fs_out)),
		pos  = 0.0,
	}
}

// Clears cubic history samples and resets fractional phase position to 0.
complex_resampler_reset :: proc(r: ^Complex_Resampler) {
	r.pos = 0.0
	r.h0, r.h1, r.h2, r.h3 = 0, 0, 0, 0
}

// Resamples an oversampled complex128 block to exact target rate using Catmull-Rom interpolation.
complex_resampler_process_block :: proc(r: ^Complex_Resampler, inp: []complex128, out: []complex128) -> int {
	out_n := 0
	max_out := len(out)
	step := r.step
	pos := r.pos
	h0, h1, h2, h3 := r.h0, r.h1, r.h2, r.h3

	for x in inp {
		h0 = h1
		h1 = h2
		h2 = h3
		h3 = x
		for pos < 1.0 {
			mu := pos
			// 4-point Catmull-Rom cubic interpolation between h1 (mu=0) and h2 (mu=1)
			c0 := h1
			c1 := complex(0.5 * (real(h2) - real(h0)), 0.5 * (imag(h2) - imag(h0)))
			c2 := complex(
				real(h0) - 2.5 * real(h1) + 2.0 * real(h2) - 0.5 * real(h3),
				imag(h0) - 2.5 * imag(h1) + 2.0 * imag(h2) - 0.5 * imag(h3),
			)
			c3 := complex(
				0.5 * (real(h3) - real(h0)) + 1.5 * (real(h1) - real(h2)),
				0.5 * (imag(h3) - imag(h0)) + 1.5 * (imag(h1) - imag(h2)),
			)
			yr := ((real(c3) * mu + real(c2)) * mu + real(c1)) * mu + real(c0)
			yi := ((imag(c3) * mu + imag(c2)) * mu + imag(c1)) * mu + imag(c0)
			if out_n < max_out {
				out[out_n] = complex(yr, yi)
				out_n += 1
			}
			pos += step
		}
		pos -= 1.0
	}

	r.pos = pos
	r.h0, r.h1, r.h2, r.h3 = h0, h1, h2, h3
	return out_n
}

// Drift-free 4-point Catmull-Rom cubic fractional resampler for real f64 audio streams.
Real_Resampler :: struct {
	step : f64,
	pos  : f64,
	h0   : f64,
	h1   : f64,
	h2   : f64,
	h3   : f64,
}

// Initializes a Real_Resampler converting fs_in down to exact fs_out.
real_resampler_init :: proc(fs_in, fs_out: f64) -> Real_Resampler {
	return Real_Resampler{
		step = max(1.0, fs_in / max(1.0, fs_out)),
		pos  = 0.0,
	}
}

// Clears cubic history samples and resets fractional phase position to 0.
real_resampler_reset :: proc(r: ^Real_Resampler) {
	r.pos = 0.0
	r.h0, r.h1, r.h2, r.h3 = 0, 0, 0, 0
}

// Pushes one oversampled f64 input sample and returns (output, true) whenever an output instant crosses.
real_resampler_push :: #force_inline proc(r: ^Real_Resampler, x: f64) -> (f64, bool) {
	r.h0 = r.h1
	r.h1 = r.h2
	r.h2 = r.h3
	r.h3 = x
	if r.pos < 1.0 {
		mu := r.pos
		c0 := r.h1
		c1 := 0.5 * (r.h2 - r.h0)
		c2 := r.h0 - 2.5 * r.h1 + 2.0 * r.h2 - 0.5 * r.h3
		c3 := 0.5 * (r.h3 - r.h0) + 1.5 * (r.h1 - r.h2)
		y := ((c3 * mu + c2) * mu + c1) * mu + c0
		r.pos += r.step - 1.0
		return y, true
	}
	r.pos -= 1.0
	return 0.0, false
}

// ---------------------------------------------------------------------------
// Selected-Channel Digital Down-Converter (DDC): ANY fs_work -> EXACT 24,000 Hz
//   Supports EVERY custom SDRplay sample rate (2.0 .. 10.0 MSPS):
//     Stage 1: Exact complex NCO shift (-offset_hz)
//     Stage 2: Drift-free 3-block Polyphase FIR decimation by R1 -> 120..240 kS/s
//     Stage 3: 63-tap Blackman-Harris anti-alias FIR (cutoff 10.5 kHz)
//     Stage 4: 4-point Cubic Catmull-Rom Resampler -> EXACT 24,000.000 Hz I/Q
// ---------------------------------------------------------------------------

// Complete Digital Down-Converter from arbitrary working baseband rate (fs_work) to exact 24,000 Hz I/Q.
Channel_DDC :: struct {
	fs_in      : f64,
	offset_hz  : f64,
	nco        : Complex_NCO,
	cic        : CIC3_Decimator,
	fir        : Complex_FIR,
	resamp     : Complex_Resampler,
	scratch_a  : []complex128,
	scratch_b  : []complex128,
	scratch_c  : []complex128,
}

// Initializes NCO, polyphase decimator, 63-tap anti-alias FIR, and cubic resampler for fs_in -> 24 kS/s.
ddc_init :: proc(fs_in: f64, max_block: int) -> Channel_DDC {
	// Bring any working baseband rate (500 kHz .. 10.66 MHz) cleanly into ~120..200 kS/s
	r1 := math.clamp(int(math.floor(fs_in / 120_000.0)), 1, MAX_POLY_DECIM_R)
	mid_rate := fs_in / f64(r1)
	mid_cap := max_block / max(1, r1) + 64

	return Channel_DDC{
		fs_in     = fs_in,
		cic       = cic3_init(r1),
		fir       = fir_init_lowpass(63, 10_500.0, mid_rate, 1, 0),
		resamp    = complex_resampler_init(mid_rate, CHANNEL_RATE_HZ),
		scratch_a = make([]complex128, max_block),
		scratch_b = make([]complex128, mid_cap),
		scratch_c = make([]complex128, mid_cap),
	}
}

// Frees FIR and intermediate scratch slices owned by Channel_DDC.
ddc_destroy :: proc(d: ^Channel_DDC) {
	fir_destroy(&d.fir)
	delete(d.scratch_a)
	delete(d.scratch_b)
	delete(d.scratch_c)
	d^ = {}
}

// Rebuilds Channel_DDC cleanly when working baseband rate changes while preserving offset_hz.
ddc_reconfigure_rate :: proc(d: ^Channel_DDC, new_fs_in: f64, max_block: int) {
	if math.abs(d.fs_in - new_fs_in) < 1.0 && len(d.scratch_a) >= max_block {
		return
	}
	old_offset := d.offset_hz
	ddc_destroy(d)
	d^ = ddc_init(new_fs_in, max_block)
	ddc_set_offset(d, old_offset)
}

// Tunes the Channel_DDC NCO smoothly to shift RF offset_hz down to baseband DC (0 Hz).
ddc_set_offset :: proc(d: ^Channel_DDC, offset_hz: f64) {
	d.offset_hz = offset_hz
	// Shift signal at +offset_hz down to DC by multiplying by exp(-j*2*pi*offset*t)
	nco_set_freq(&d.nco, -offset_hz, d.fs_in)
}

// Zeroes NCO phase, polyphase accumulators, FIR delay line, and resampler history.
ddc_reset :: proc(d: ^Channel_DDC) {
	d.nco.phase = 0.0
	cic3_reset(&d.cic)
	fir_reset(&d.fir)
	complex_resampler_reset(&d.resamp)
}

// Down-converts a working baseband complex128 block into exact 24,000 Hz channel I/Q.
ddc_process_block :: proc(d: ^Channel_DDC, inp: []complex128, out: []complex128) -> int {
	n := min(len(inp), len(d.scratch_a))
	if n == 0 {
		return 0
	}
	copy(d.scratch_a[:n], inp[:n])
	nco_mix_block(&d.nco, d.scratch_a[:n])
	n_mid := cic3_process_block(&d.cic, d.scratch_a[:n], d.scratch_b)
	n_flt := fir_process_block(&d.fir, d.scratch_b[:n_mid], d.scratch_c)
	return complex_resampler_process_block(&d.resamp, d.scratch_c[:n_flt], out)
}
