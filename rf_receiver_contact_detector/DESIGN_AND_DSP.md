================================================================================
  NICE RF RECEIVER in Odin CONTACT DETECTOR - ARCHITECTURE and DSP MATHEMATICS
  (All formulas in plain ASCII text; all DSP in f64 / complex128)
  (See ARCHITECTURE_AND_REFERENCE.md for the full reference manual, CLI flags,
   hotkeys, use cases, engineering trade-offs, and module-by-module API catalog.)
================================================================================

1. END-TO-END SIGNAL PROCESSING ARCHITECTURE
--------------------------------------------------------------------------------

  [SDRplay RSP Hardware: 6.0 MSPS, 14-bit ADC, Antenna Port A, Fixed Gain]
     |  (or Built-in Calibrated RF Simulator in complex128)
     v
  [Ingress Conversion: i16 -> complex128 (normalized by 1 / 32768.0)]
     |
     v
  [Pre-FFT RF Noise Conditioning (6.0 MSPS, complex128)]
     1. Complex DC Blocker:          y[n] = x[n] - x[n-1] + 0.9995 * y[n-1]
     2. Gram-Schmidt I/Q Balance:    Q_out = (Q - rho * I) * scale_q
     3. Time-Domain Impulse Blanker: soft-clamps spikes > 6.5 * env_avg
     |
     v
  [Baseband Decimator (Exact Integer Ratio -> fs_work, 100% Drift-Free)]
     - CB Portugal / Span <= 480 kHz : 3-block Polyphase FIR(R=10) + 31-tap FIR -> 600 kS/s
     - Medium Span (<= 2.4 MHz)      : 31-tap decimating FIR(R=2)               -> 3.0 MS/s
     - Wide Span (> 2.4 MHz)         : Direct pass                              -> 6.0 MS/s
     |
     +---------------------------------------------------+
     |                                                   |
     v                                                   v
  [Wideband Archaeology Engine]                   [Selected-Channel DDC]
     - 16384-pt Radix-2 FFT (50% overlap)            - Complex NCO (-offset_hz)
     - 4-term Blackman-Harris (-92 dB sidelobes)     - 3-block Polyphase FIR + 63-tap FIR
     - Welch Radiometric PSD Integrator              - Output: 24,000 Hz I/Q
     - Nita-Gary Spectral Kurtosis Map                 |
     - OS-CFAR 35th-Percentile Noise Floor             +--> [QRSS Zoom Engine]
     - Matched-BW O(N) Prefix-Sum Convolver            |      16384-pt FFT
     - Coherent 16-Frame Complex History               |      RBW = 1.46484 Hz
     - 50 ms Fast PSD ON/OFF Tracker                   |      Deep IQ Stats:
     |                                                 |      K_iq, 8x8 MME,
     +-----------------------+-------------------------+      Cepstrum, CTCSS,
                             |                                FT8/WSPR/CW WPM
                             v                         |
                [Blind Modulation Classifier           +--> [Multi-Mode Demod]
                 & Signal Tracker & Logger]                   AM / Sync-AM PLL
                             |                                NBFM / WBFM Stereo+RDS
                             v                                Weaver USB / LSB / CW
                [Plain-Text Braille Terminal UI]               |
                 Full HD & 4K Adaptive (TIOCGWINSZ)            v
                 9-Level Auto-Ranged dBm + Sub-Noise WF     [3-Level Audio NR]
                 Live RDS Banner & Bottom CW Morse Line       512-pt MMSE-Wiener
                                                               |
                 [Optional Circular RAM Recorders]             +--> [CW Morse Decoder]
                  16/32 GB IQ Ring -> /dev/shm/*.iq_*          v
                  1 GB 48kHz WAV Ring (93m12s) -> .wav      [Final Audio BPF]
                                                              4th-order Butterworth
                                                              freq_start..freq_end Hz
                                                               |
                                                               v
                                                            [vendor:miniaudio]
                                                              48 kHz Stereo Out


2. SAMPLE RATE FLEXIBILITY, ADC BIT-DEPTH & -dBm CALIBRATION
--------------------------------------------------------------------------------

The SDRplay RSP Mirics MSi2500 ADC steps its resolution with sample rate:

  Sample Rate Range          | ADC Bits | Theoretical SQNR | Max Analog IF BW
  ---------------------------+----------+------------------+-----------------
  2.000 .. 6.048 MSPS        |  14-bit  |    ~86 dB        | 1.536 / 5.0 MHz
  6.049 .. 8.064 MSPS        |  12-bit  |    ~74 dB        | 6.000 MHz
  8.065 .. 9.216 MSPS        |  10-bit  |    ~62 dB        | 7.000 MHz
  9.217 .. 10.000 MSPS       |   8-bit  |    ~50 dB        | 8.000 MHz

For ANY custom sample rate in [2.0 .. 10.0 MSPS], the selected-channel DDC uses
a 3-block Polyphase Windowed-Sinc FIR (bringing fs_work down to 120..200 kS/s),
a 63-tap Blackman-Harris anti-alias FIR (10.5 kHz cutoff), and a drift-free
4-point Catmull-Rom cubic fractional resampler to produce EXACT 24,000.000 Hz
channel I/Q (and exact 24,000.000 Hz audio in WBFM). When the ratio is an exact
integer, fractional offset mu == 0 identically.

Antenna-Referenced -dBm Calibration:
  P_dBm = P_dBFS + Total_GR_dB - 45.0 + user_cal_dbm
  Total_GR_dB is read live from SDRplay GainChange (gRdB + lnaGRdB), making
  reported signal powers in -dBm invariant to manual or automatic gain steps.

Optional Per-Band Custom Filter with Bandwidth Selection:
  Each RF band stores an independent centered linear-phase Blackman-Harris
  complex FIR (81..191 taps at 24 kS/s; 63 taps at ~240 kS/s for WBFM) with
  user-chosen total passband bandwidth BW_Hz (e.g. 300 Hz, 2.4 kHz, 3.0 kHz).
  In SSB (USB/LSB), the Weaver shift oscillator automatically re-centers at
  f_mid = 300 + BW_Hz / 2 (or 700 Hz when BW_Hz < 500 Hz).

At 24,000 Hz, the 16384-point QRSS Zoom FFT achieves:

  RBW_qrss = 24000 / 16384 = 1.46484375 Hz

This matches the exact WSPR 4-FSK tone spacing (12000 / 8192 = 1.46484375 Hz)
and provides +33.1 dB narrowband carrier processing gain relative to a 3 kHz
voice channel (10 * log10(3000 / 1.4648) = 33.1 dB).

Why 3-Block Polyphase Windowed-Sinc FIR Instead of Recursive Floating-Point CIC3:
  A classical recursive 3rd-order CIC (i1 += x; i2 += i1; i3 += i2) relies on
  two's-complement integer wraparound. In IEEE-754 f64 at 6 MSPS, any tiny DC
  offset causes i3 to grow as O(N^3 / 6), exceeding 2^53 (~9e15) within seconds
  and destroying precision (heard as slow detuning/distortion). Our non-recursive
  3*R-tap Blackman-Harris polyphase FIR uses only 3 multiply-adds per input
  sample, shifts and clears partial sums (s0, s1, s2) every R samples, provides
  >80 dB stopband alias rejection with 0.00 dB passband droop, and is 100%
  drift-free indefinitely.


3. SUB-NOISE ARCHAEOLOGY MATHEMATICS (PLAIN ASCII)
--------------------------------------------------------------------------------

3.1 Radiometric Energy Integration & Matched-Bandwidth Detection

Given M_eff independent time averages of the Welch PSD S_avg[k] and an OS-CFAR
local noise baseline N_floor[k], the integrated band energy across a signal
template of width B (spanning L = round(B / bin_hz) bins) is:

  E_band = sum_{i = k - L/2}^{k + L/2} S_avg[i]
  N_band = sum_{i = k - L/2}^{k + L/2} N_floor[i]

Accounting for the Blackman-Harris window Equivalent Noise Bandwidth
(ENBW_bins = N * sum(w[n]^2) / (sum(w[n]))^2 ~= 2.004 bins), the number of
statistically independent frequency cells inside the channel is:

  L_indep = max(1, L / ENBW_bins)

The pure-noise standard deviation of E_band collapses as:

  sigma_band = N_band / sqrt(L_indep * M_eff)

Therefore, the statistical significance Z-score and calibrated channel SNR are:

  excess_ratio = (E_band - N_band) / N_band
  Z_band       = excess_ratio * sqrt(L_indep * M_eff)
  SNR_dB       = 10 * log10(max(excess_ratio, 1e-6))

Theoretical radiometric detection gain improves with time-bandwidth product:

  Gain_dB ~= 5 * log10(B * T)

Example: A 2.4 kHz SSB voice signal integrated for T = 10 s gives B*T = 24000
(sqrt(B*T) = 154.9). At SNR = -10 dB (excess_ratio = 0.10, only +0.41 dB above
the noise floor!), Z_band reaches ~12..15 sigma -- overwhelmingly detectable.


3.2 Nita-Gary Spectral Kurtosis (Immune to the SNR Wall)

During FFT accumulation, each bin tracks both first and second power moments:

  m1[k] = E[P[k]]    (mean bin power)
  m2[k] = E[P[k]^2]  (mean squared bin power)

For circular complex Gaussian thermal noise, bin power P[k] = |X[k]|^2 is
exponentially distributed, where E[P^2] / (E[P])^2 = 2.0 identically regardless
of noise floor amplitude or slow receiver gain drift. Thus:

  SK[k] = (m2[k] / (m1[k]^2)) - 1.0

  - Pure Gaussian noise:            SK[k] ~= 1.0
  - Steady discrete carrier / FM:   SK[k] <  0.75 (approaches 0.0)
  - Syllabic SSB / CW Morse / FT8:  SK[k] >  1.25 (heavy-tailed bursts)


3.3 Cyclostationary Conjugate Sideband Correlation (AM vs NBFM vs SSB)

Around a candidate carrier bin k0 with complex value X_t[k0] and unit carrier
phasor u_c = X_t[k0] / |X_t[k0]|:

  C_signed = Re( sum_t sum_m (X_t[k0+m] * X_t[k0-m] * conj(u_c)^2) )
             / sqrt( (sum |X_t[k0+m]|^2) * (sum |X_t[k0-m]|^2) )

Physical sign signature:
  - AM / Sync-AM:  s(t) = (A + m(t)) * exp(j*phi0) -> M(-f) = conj(M(+f))
                   => X(+f) * X(-f) * exp(-j*2*phi0) = +|M(+f)|^2  (C_signed > 0)
  - NBFM:          exp(j*beta*sin(w*t)) ~= 1 + (beta/2)*e^(+jwt) - (beta/2)*e^(-jwt)
                   => J_-1 = -J_+1 -> opposite sign!               (C_signed < 0)
  - SSB / Noise:   uncorrelated sidebands                          (C_signed ~= 0)


3.4 Vocal Spectral Tilt (USB vs LSB Separation)

Human speech concentrates energy in 300-1000 Hz and rolls off by ~6 dB/octave
between 1000 Hz and 2700 Hz. Using excess spectral power ex[b] = max(0, S[b] - N[b])
over normalized bin coordinate x[b] in [-1, +1] spanning [f_start, f_stop]:

  spectral_tilt = sum(x[b] * ex[b]) / sum(ex[b])

  - USB: low vocal frequencies sit near f_start (x < 0) -> spectral_tilt < 0
  - LSB: low vocal frequencies sit near f_stop  (x > 0) -> spectral_tilt > 0


3.5 Marchenko-Pastur Eigenvalue Ratio (MME, Noise-Floor Calibration Independent)

On the 24 kS/s complex channel stream, we compute L = 8 sample autocorrelation
lags r[0..7] = E[z[n+lag] * conj(z[n])], normalize by r[0], and build the
8x8 Hermitian Toeplitz covariance matrix R = B + j*C. Mapping R to the 16x16
real symmetric block matrix [[B, -C], [C, B]] preserves exact real eigenvalues,
computed to 1e-10 precision via cyclic Jacobi rotations:

  MME = lambda_max / lambda_min

  - White Gaussian noise (N -> inf):  MME -> 1.0  (typically < 1.10 for N=16384)
  - Correlated sub-noise signal:      MME rises sharply above 1.25..50+


3.6 Vocal Power Cepstrum & 38-Tone CTCSS Goertzel Bank

  - Vocal Cepstrum (8 kS/s): C[q] = |Re(IFFT(ln(|FFT(x)|^2)))|
    Periodic vocal harmonics (F0, 2*F0, 3*F0, ...) produce a distinct peak at
    quefrency q = fs / F0 for F0 in [85 Hz, 300 Hz].
  - CTCSS Detector (3 kS/s FM-discriminated baseband): evaluates exact Goertzel
    DFT power across all 38 EIA/TIA tones (67.0 Hz to 250.3 Hz) and flags any
    tone exceeding ambient sub-audible average by >= 7.5 dB.


3.7 Extended 10-Modulation Blind IQ Classifiers & 24-Core Parallel Pool

To classify EVERY discovered signal across the wideband IQ buffer (both above
and below the noise floor) in real time without saturating a single core,
Signal_Tracker maintains a persistent worker thread.Pool automatically sized to
os.get_processor_core_count() (e.g. 24 threads on Intel Core Ultra 9 285K;
overridable via --threads <1..64>). On every 400 ms scan:

  1. Wideband CLEAN / Iterative Matching-Pursuit Peeling strips each accepted
     signal [b0..b1] down to noise_floor in work_psd and refreshes matched_z
     locally, preventing 28/150 kHz boxcar shoulders from shadowing weaker
     nearby or sub-noise signals.
  2. Wideband OS-CFAR uses 512-bin segments with 7-segment median smoothing
     so wideband OFDM/DSSS/FHSS emissions (17..35 kHz) never bias their own
     noise baseline.
  3. All candidate signals are fanned out concurrently across all CPU cores
     via analyze_wideband_iq_for_signal() on a rolling 524,288-sample wideband
     IQ ring, channelized with drift-free polyphase FIR + raised-cosine
     frequency taper (pass = 0.78*BW, stop = 1.22*BW), and evaluated for the
     10 extended modulations (ordered strictly after existing modes:
     PM, FSK, ASK, APSK, BPSK, GFSK, OFDM, DSSS, FHSS, QAM):

     - Local-CFAR Squared-Carrier Line |FFT(z^2)| & Non-Circularity |C20|/C21:
         z^2(t) collapses BPSK, ASK, and BPSK-DSSS into a razor-sharp tone at
         2*df with +30..+40 dB coherent processing gain (penetrates sub-noise!).
         Local CFAR compares peak power against median of +/-10..80 adjacent bins
         so triangular continua on circular signals never trigger false positives.
     - Local-CFAR 4th-Power Line |FFT(z^4)| & 4th-Order Cumulant |C40|/C21^2:
         Square 16-QAM / 64-QAM constellations produce a strong tone at 4*df,
         whereas DVB-S2 16-APSK (4 inner + 12 outer ring) cancels e^(j*4*theta).
     - Radial Amplitude Histogram (32 bins, 3-tap smoothed):
         Separates bimodal 2-ASK/OOK (low peak near 0, high peak > 1.0*rms) from
         concentric dual-ring 16-APSK (inner ring ~0.40*rms, dominant outer ring
         ~1.13*rms with R2/R1 = 2.85).
     - PM Baseband Discriminator Slope (+6 dB/oct):
         Ratio of FM-discriminator PSD in [1300..3000 Hz] vs [250..1050 Hz]
         identifies analog PM (> 1.25) versus voice NBFM (< 0.70, -6 dB/oct).
     - FSK vs GFSK Frequency Histogram, 3-Tap Transition Jerk & PSD Compactness:
         Twin-lobe edge bridging centers mark/space pairs cleanly; rectangular FSK
         yields sharper bimodality and higher p99/p50 frequency transition jerk
         than Gaussian-shaped GFSK (BT = 0.5).
     - OFDM Cyclic-Prefix Lag Autocorrelation:
         rho(lag) = |sum(z[n+lag]*conj(z[n]))| / sum(|z[n]|^2) over lags
         1.0..5.5 ms detects an isolated peak at lag = N_fft (CP copy).
     - DSSS PN Code-Stripping:
         Wideband (>= 10 kHz) continuous spread spectrum (SK ~= 1.0) with strong
         local-CFAR z^2 carrier line strips the PN spreading code cleanly below floor.
     - FHSS Multi-Hop SK Comb Bridging & 2D STFT Sparse Hop Tracking:
         Bridges >= 3 bursty high-SK hop clusters within +/-28 kHz and tracks
         sparse short-window FFT peak jumps (peak/mean > 9.0, above Rayleigh floor).

  Calibrated -dBm Sensitivity Summary (Ref Floor: -156.8 dBm/Hz, Z >= 4.6, 0 false alarms):
    T = 2..3 s (Self-Test)  : Existing 12 Detect -122.0..-143.0 dBm | Extended 10 Detect -124.3..-138.0 dBm
    T = 300 s (--bench-300s): Existing 12 Detect -142.0..-151.0 dBm | Blind Class -121.0..-150.8 dBm
                              Extended 10 Detect -136.5..-149.0 dBm | Blind Class -109.4..-125.4 dBm
    (Selectable windows: 2, 5, 10, 30, 60, 90, 120, 150, 180, 240, 300 s via 't'/'T' or --integ 300.
     Full 22-row side-by-side T=2..3s vs T=300s -dBm table in README.md and ARCHITECTURE_AND_REFERENCE.md.)


4. AUDIO DEMODULATION & 3-LEVEL EPHRAIM-MALAH NOISE REDUCTION
--------------------------------------------------------------------------------

4.1 Weaver Complex-Bandpass SSB Demodulation (USB & LSB)

Instead of an approximate Hilbert transformer, USB and LSB use exact complex
frequency-shift Weaver filtering at 24 kS/s:

  USB [+300 .. +2700 Hz]:
    y_usb[n] = Re( LPF_1200Hz( x[n] * exp(-j*2*pi*1500*n/fs) ) * exp(+j*2*pi*1500*n/fs) )

  LSB [-2700 .. -300 Hz]:
    y_lsb[n] = Re( conj( LPF_1200Hz( x[n] * exp(+j*2*pi*1500*n/fs) ) ) * exp(+j*2*pi*1500*n/fs) )

With an 81-tap Blackman-Harris FIR low-pass at +/-1200 Hz, opposite-sideband
rejection exceeds 75 dB with zero phase ripple.

4.2 Synchronous AM (Sync-AM) Coherent Carrier PLL

A 2nd-order Carrier Phase-Locked Loop (loop bandwidth = 30 Hz, damping = 0.707)
tracks the residual AM carrier phase phi[n]:

  rot[n]   = z[n] * exp(-j * phi[n])
  err[n]   = atan2(Im(rot[n]), Re(rot[n]))
  freq[n]  = freq[n-1] + beta * err[n]
  phi[n+1] = phi[n] + freq[n] + alpha * err[n]
  audio[n] = DC_block( Re(rot[n]) )

Coherent detection rejects the quadrature noise component completely, gaining
+3 to +6 dB SNR over diode/envelope AM detection on weak carriers.

4.3 3-Level Audio Noise Reduction (24 kS/s, Overlap-Add 512-pt STFT)

  Stage 1: Butterworth voice bandpass biquads + 50 Hz / 100 Hz mains hum notches
  Stage 2: Ephraim-Malah Decision-Directed MMSE-Wiener Spectral Denoiser:

    gamma[k] = |Y[k]|^2 / P_noise[k]
    xi[k]    = beta * (|X_prev[k]|^2 / P_noise[k]) + (1 - beta) * max(gamma[k] - 1, 0)
    G[k]     = max(G_min, xi[k] / (xi[k] + alpha_over))

    Level  | Voice BPF     | 50/100Hz Notch | alpha_over | G_min | Speech Gate
    -------+---------------+----------------+------------+-------+------------
    OFF    | Bypass        | No             |    --      | 1.00  | No
    L1     | 250 - 3200 Hz | No             |   1.1      | 0.25  | No (~12 dB)
    L2     | 300 - 2700 Hz | Yes            |   2.2      | 0.10  | No (~20 dB)
    L3     | 330 - 2350 Hz | Yes            |   3.8      | 0.03  | Yes (~30 dB)


5. GAIN POLICY ANALYSIS: FIXED HIGH GAIN VS HARDWARE AGC
--------------------------------------------------------------------------------

Suppose a weak SSB voice transmission sits at SNR = -12 dB inside its 2.4 kHz
channel. Its excess power ratio is 10^(-12/10) = 0.0631, raising the total
channel power by:

  delta_P_dB = 10 * log10(1 + 0.0631) = +0.266 dB

If hardware AGC changes gain by even 0.5 dB during a 10-second integration
period, the step change is nearly 2x larger than the entire hidden signal,
causing false alarms or completely masking the target.

With the 14-bit RSP ADC at 6.0 MSPS (dynamic range ~80 dB), fixing LNAstate = 1
and IF gain reduction gRdB = 32 dB keeps the receiver noise floor well above
ADC quantization noise while leaving >50 dB headroom for strong adjacent
signals. Combined with the FM/DAB front-end notches and the automatic
PowerOverloadChange +3 dB backoff guard (which cleanly resets the integrator),
FIXED-LOCK delivers both maximum sub-noise sensitivity and IMD protection.
