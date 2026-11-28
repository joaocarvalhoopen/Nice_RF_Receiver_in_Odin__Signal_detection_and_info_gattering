// From-Scratch Precision FFT, Window Functions, and Goertzel Evaluators
//
// Implemented 100% from scratch in pure Odin using f64 and complex128.
// Zero external FFT libraries.
//
// Mathematical Definitions (plain ASCII):
//   Forward DFT:
//     X[k] = sum_{n=0}^{N-1} x[n] * exp(-j * 2 * pi * k * n / N)
//
//   Inverse DFT:
//     x[n] = (1 / N) * sum_{k=0}^{N-1} X[k] * exp(+j * 2 * pi * k * n / N)
//
//   Equivalent Noise Bandwidth (in FFT bins) of window w[n]:
//     ENBW_bins = N * sum(w[n]^2) / (sum(w[n]))^2
//
//   Calibrated Single-Tone Power (for complex exponential A * exp(j * w * n)):
//     P[k] = |X[k]|^2 / (sum(w[n]))^2   -> reads A^2 (0 dBFS for A = 1.0)
//
//   Calibrated Integrated Band Power across bins [k0 .. k1]:
//     P_band = sum_{k=k0}^{k1} |X[k]|^2 / (N * sum(w[n]^2))
//     Note: P_band = (sum_{k=k0}^{k1} P[k]) / ENBW_bins

package main

import "core:math"

// ---------------------------------------------------------------------------
// Radix-2 Cooley-Tukey FFT Plan (Precomputed Bit-Reversal & Twiddle Factors)
// ---------------------------------------------------------------------------

// Precomputed bit-reversal indices and f64/complex128 twiddle factors for a Radix-2 Cooley-Tukey FFT.
FFT_Plan :: struct {
	n       : int,
	log2_n  : int,
	bitrev  : []int,
	tw_fwd  : []complex128, // exp(-j * 2*pi*k / N) for k = 0 .. N/2 - 1
	tw_inv  : []complex128, // exp(+j * 2*pi*k / N) for k = 0 .. N/2 - 1
}

// Returns true if n is a positive integer power of two.
fft_is_power_of_two :: proc(n: int) -> bool {
	return n >= 2 && (n & (n - 1)) == 0
}

// Allocates and precomputes bit-reversal table and forward/inverse twiddle tables for size n.
fft_plan_init :: proc(n: int) -> FFT_Plan {
	assert(fft_is_power_of_two(n), "FFT size must be a power of two >= 2")

	log2_n := 0
	for tmp := n; tmp > 1; tmp >>= 1 {
		log2_n += 1
	}

	bitrev := make([]int, n)
	for i in 0 ..< n {
		rev := 0
		x := i
		for _ in 0 ..< log2_n {
			rev = (rev << 1) | (x & 1)
			x >>= 1
		}
		bitrev[i] = rev
	}

	half := n / 2
	tw_fwd := make([]complex128, half)
	tw_inv := make([]complex128, half)
	inv_n := TWO_PI / f64(n)
	for k in 0 ..< half {
		angle := inv_n * f64(k)
		c := math.cos(angle)
		s := math.sin(angle)
		tw_fwd[k] = complex(c, -s)
		tw_inv[k] = complex(c, s)
	}

	return FFT_Plan{
		n      = n,
		log2_n = log2_n,
		bitrev = bitrev,
		tw_fwd = tw_fwd,
		tw_inv = tw_inv,
	}
}

// Frees heap slices owned by an FFT_Plan.
fft_plan_destroy :: proc(p: ^FFT_Plan) {
	delete(p.bitrev)
	delete(p.tw_fwd)
	delete(p.tw_inv)
	p^ = {}
}

// In-place iterative Radix-2 Cooley-Tukey FFT/IFFT in complex128.
fft_execute :: proc(plan: ^FFT_Plan, buf: []complex128, inverse: bool = false) {
	n := plan.n
	assert(len(buf) >= n, "FFT buffer smaller than plan size")

	// Bit-reversal permutation
	for i in 0 ..< n {
		j := plan.bitrev[i]
		if i < j {
			buf[i], buf[j] = buf[j], buf[i]
		}
	}

	tw := plan.tw_inv if inverse else plan.tw_fwd

	// Butterfly stages: size = 2, 4, 8, ..., N
	half_size := 1
	step := n / 2
	for stage in 0 ..< plan.log2_n {
		_ = stage
		size := half_size << 1
		for start := 0; start < n; start += size {
			tw_idx := 0
			for k in 0 ..< half_size {
				u := buf[start + k]
				v := buf[start + k + half_size] * tw[tw_idx]
				buf[start + k]             = u + v
				buf[start + k + half_size] = u - v
				tw_idx += step
			}
		}
		half_size = size
		step >>= 1
	}

	if inverse {
		scale := 1.0 / f64(n)
		for i in 0 ..< n {
			buf[i] = complex(real(buf[i]) * scale, imag(buf[i]) * scale)
		}
	}
}

// Shift DC bin 0 to center index N/2 (maps [-fs/2 .. +fs/2) monotonically).
fft_shift_f64 :: proc(src: []f64, dst: []f64) {
	n := len(src)
	half := n / 2
	for i in 0 ..< half {
		dst[i]        = src[i + half]
		dst[i + half] = src[i]
	}
}

// Shifts complex FFT output so DC (0 Hz) moves from bin 0 to center bin N/2.
fft_shift_complex :: proc(src: []complex128, dst: []complex128) {
	n := len(src)
	half := n / 2
	for i in 0 ..< half {
		dst[i]        = src[i + half]
		dst[i + half] = src[i]
	}
}

// ---------------------------------------------------------------------------
// Precision Window Functions (f64)
// ---------------------------------------------------------------------------

// Supported spectral analysis window functions.
Window_Type :: enum {
	Hann,              // Good general purpose, -31.5 dB sidelobes, ENBW = 1.50 bins
	Blackman_Harris_4, // -92 dB sidelobes, ideal for archaeological sub-noise detection
	Kaiser_Beta8,      // -58 dB sidelobes, tunable narrow mainlobe
	Flat_Top,          // Amplitude-accurate (+/-0.01 dB) for tone power calibration
}

// Precomputed f64 window coefficients along with ENBW, tone-power, and Parseval PSD normalization factors.
Window_Data :: struct {
	coeffs     : []f64,
	sum        : f64, // Coherent gain sum: sum(w[n])
	pow_sum    : f64, // Incoherent power sum: sum(w[n]^2)
	enbw_bins  : f64, // N * pow_sum / (sum * sum)
	norm_tone  : f64, // 1.0 / (sum * sum) -> |X[k]|^2 * norm_tone = tone power
	norm_psd   : f64, // 1.0 / (N * pow_sum) -> sum(|X[k]|^2) * norm_psd = Parseval band power
}

// Modified Bessel function of the first kind, order 0: I0(x), series expansion in f64.
// I0(x) = sum_{k=0}^{inf} ((x/2)^k / k!)^2
bessel_i0 :: proc(x: f64) -> f64 {
	sum := 1.0
	term := 1.0
	half_x := 0.5 * x
	for k in 1 ..< 40 {
		ratio := half_x / f64(k)
		term *= ratio * ratio
		sum += term
		if term < 1e-16 * sum {
			break
		}
	}
	return sum
}

// Generates normalized window coefficients and computes coherent/incoherent power calibration constants.
window_init :: proc(n: int, kind: Window_Type) -> Window_Data {
	w := make([]f64, n)
	denom := f64(n - 1) if n > 1 else 1.0

	switch kind {
	case .Hann:
		// Periodic Hann window for clean overlap-add / Welch PSD
		for i in 0 ..< n {
			w[i] = 0.5 * (1.0 - math.cos(TWO_PI * f64(i) / f64(n)))
		}

	case .Blackman_Harris_4:
		// 4-term minimum Blackman-Harris (-92 dB sidelobes)
		a0 :: 0.35875
		a1 :: 0.48829
		a2 :: 0.14128
		a3 :: 0.01168
		for i in 0 ..< n {
			phi := TWO_PI * f64(i) / denom
			w[i] = a0 - a1 * math.cos(phi) + a2 * math.cos(2.0 * phi) - a3 * math.cos(3.0 * phi)
		}

	case .Kaiser_Beta8:
		beta :: 8.0
		inv_i0 := 1.0 / bessel_i0(beta)
		for i in 0 ..< n {
			r := 2.0 * f64(i) / denom - 1.0
			arg := 1.0 - r * r
			if arg < 0.0 { arg = 0.0 }
			w[i] = bessel_i0(beta * math.sqrt(arg)) * inv_i0
		}

	case .Flat_Top:
		a0 :: 0.21557895
		a1 :: 0.41663158
		a2 :: 0.277263158
		a3 :: 0.083578947
		a4 :: 0.006947368
		for i in 0 ..< n {
			phi := TWO_PI * f64(i) / denom
			w[i] = a0 - a1 * math.cos(phi) + a2 * math.cos(2.0 * phi) - a3 * math.cos(3.0 * phi) + a4 * math.cos(4.0 * phi)
		}
	}

	s1 := 0.0
	s2 := 0.0
	for v in w {
		s1 += v
		s2 += v * v
	}

	enbw := f64(n) * s2 / (s1 * s1)
	return Window_Data{
		coeffs    = w,
		sum       = s1,
		pow_sum   = s2,
		enbw_bins = enbw,
		norm_tone = 1.0 / (s1 * s1),
		norm_psd  = 1.0 / (f64(n) * s2),
	}
}

// Frees heap-allocated window coefficient slice.
window_destroy :: proc(wd: ^Window_Data) {
	delete(wd.coeffs)
	wd^ = {}
}

// ---------------------------------------------------------------------------
// Exact Goertzel Single-Frequency DFT Evaluators (f64 / complex128)
// ---------------------------------------------------------------------------

// Real-input Goertzel power at exact frequency target_hz (Hann-windowed).
// Used for CTCSS sub-audible tone detection (67.0 .. 254.1 Hz) in NBFM.
goertzel_real_power :: proc(samples: []f64, sample_rate_hz: f64, target_hz: f64) -> f64 {
	n := len(samples)
	if n < 8 || sample_rate_hz <= 0.0 {
		return 0.0
	}
	omega := TWO_PI * target_hz / sample_rate_hz
	coeff := 2.0 * math.cos(omega)
	s_prev1 := 0.0
	s_prev2 := 0.0
	inv_n := TWO_PI / f64(n)
	win_sum := 0.0
	for i in 0 ..< n {
		w := 0.5 * (1.0 - math.cos(inv_n * f64(i)))
		win_sum += w
		s := samples[i] * w + coeff * s_prev1 - s_prev2
		s_prev2 = s_prev1
		s_prev1 = s
	}
	power := s_prev1 * s_prev1 + s_prev2 * s_prev2 - coeff * s_prev1 * s_prev2
	if power < 0.0 { power = 0.0 }
	if win_sum > 0.0 {
		// Factor of 4 for real cosine split across +/-f0
		return 4.0 * power / (win_sum * win_sum)
	}
	return 0.0
}

// Complex-input arbitrary-frequency DFT bin evaluator (exact fractional-Hz zoom).
goertzel_complex_bin :: proc(samples: []complex128, sample_rate_hz: f64, target_hz: f64) -> complex128 {
	n := len(samples)
	if n == 0 || sample_rate_hz <= 0.0 {
		return 0
	}
	dphi := -TWO_PI * target_hz / sample_rate_hz
	rot := complex(math.cos(dphi), math.sin(dphi))
	osc := complex(1.0, 0.0)
	acc := complex(0.0, 0.0)
	inv_n := TWO_PI / f64(n)
	win_sum := 0.0
	for i in 0 ..< n {
		w := 0.5 * (1.0 - math.cos(inv_n * f64(i)))
		win_sum += w
		acc += samples[i] * complex(w, 0.0) * osc
		osc *= rot
		// Renormalize oscillator every 1024 samples to prevent floating-point drift
		if (i & 1023) == 1023 {
			mag := math.hypot(real(osc), imag(osc))
			if mag > 0.0 {
				osc = complex(real(osc) / mag, imag(osc) / mag)
			}
		}
	}
	if win_sum > 0.0 {
		return complex(real(acc) / win_sum, imag(acc) / win_sum)
	}
	return acc
}

// Convert linear power to dB safely with floor clamp.
power_to_db :: proc(p: f64) -> f64 {
	if p <= 1e-20 {
		return -200.0
	}
	return 10.0 * math.log10(p)
}

// Converts a decibel power ratio (dB) back to linear power ratio: 10^(dB / 10).
db_to_power :: proc(db: f64) -> f64 {
	return math.pow(10.0, db * 0.1)
}
