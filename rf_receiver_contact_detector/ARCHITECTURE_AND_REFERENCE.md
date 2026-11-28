================================================================================
  NICE RF RECEIVER in Odin -  CONTACT DETECTOR and INFO GATTERING
  COMPLETE ARCHITECTURE, DSP THEORY, SUB NOISE ANALYSIS and API REFERENCE
  (100% Plain ASCII Mathematical Formulas | Precision: f64 / complex128)
================================================================================

License: MIT Open Source License (see LICENSE)
Target Hardware: SDRplay RSP family (RSPdx-R2, RSPdx, RSP1A, RSP1B, RSP2, RSPduo)
Language / Runtime: Pure Odin (core:* plus vendor:miniaudio plus sdrplay_api v3.15)
Project Footprint: 23 source and documentation files

--------------------------------------------------------------------------------
TABLE OF CONTENTS
--------------------------------------------------------------------------------
  1. System Architecture, Threading, Memory & Precision Policy
  2. Complete Feature Catalog
  3. Complete Command-Line Interface (CLI) Reference
  4. Complete Interactive Keybindings Reference
  5. Practical End-to-End Use Cases & Workflows
  6. Complete DSP & Mathematical Theory (Plain ASCII Formulas)
     6.1  Radix-2 Cooley-Tukey FFT/IFFT & Window Calibration
     6.2  Pre-FFT RF Conditioning (DC Blocker, Gram-Schmidt I/Q, Blanker)
     6.3  Drift-Free 3-Block Polyphase Windowed-Sinc FIR Decimator
     6.4  4-Point Catmull-Rom Arbitrary-Ratio Fractional Resampling
     6.5  Sub-Noise Signal Archaeology (SNR < 0 dB) -- Deep Theory
     6.6  Per-Modulation Detection, Band-Edge [f_start, f_stop] & -dBm Power
     6.7  Multi-Mode Demodulators, FM Stereo, IEC 62106 RDS & CW Morse
     6.8  3-Level MMSE-Wiener Audio NR, RF Squelch & Final Audio BPF
     6.9  Circular RAM Recorders (16/32 GB IQ & 1 GB 48 kHz Stereo WAV)
  7. Engineering Trade-Offs: Advantages & Disadvantages of Every Technique
  8. Complete Module-by-Module Data Structures & Function Reference
     (All 19 src/*.odin modules + sdrplay_api/sdrplay_api.odin)


================================================================================
1. SYSTEM ARCHITECTURE, THREADING, MEMORY & PRECISION POLICY
================================================================================

1.1 Strict Precision Policy (f64 & complex128)
--------------------------------------------------------------------------------
Every single mathematical calculation inside the entire DSP chain -- FFT/IFFT
twiddle factors, window coefficients, NCO phase accumulators, DC blocker,
Gram-Schmidt I/Q balance, impulse blanker, polyphase FIR decimators, biquads,
cubic resamplers, Welch PSD/SK integrators, OS-CFAR noise floor, matched-BW
prefix sums, Jacobi 16x16 Hermitian eigenvalue decomposition, power cepstrum,
Goertzel CTCSS tones, AM/Sync-AM/FM/WBFM-Stereo/RDS/SSB/CW demodulators,
Morse decoder, Ephraim-Malah STFT denoiser, RF squelch, and final audio BPF --
is computed strictly in 64-bit IEEE-754 floating point (f64) and 128-bit
complex floating point (complex128).

Only two hardware/storage boundary conversions exist:
  - RF Ingress / IQ Storage:  i16 I/Q wire samples <-> complex128 (scale 32768.0)
  - Audio DAC / WAV Storage:  f64 stereo audio -> f32 (miniaudio) / i16 (WAV)


1.2 End-to-End Real-Time Pipeline (Plain ASCII Block Diagram)
--------------------------------------------------------------------------------

  +--------------------------------------------------------------------------+
  | RF SOURCE (one active at a time)                                         |
  |  (a) SDRplay RSP USB Hardware (2.0..10.0 MSPS, 14/12/10/8-bit, Port A/B/C|
  |      Auto FM Broadcast Notch outside 87.5-108 MHz, Fixed-Lock Gain)      |
  |  (b) Built-in Calibrated RF Simulator (complex128 + AWGN)                |
  |  (c) IQ File Replayer (looping .iq_<fs>_<bits>bit from /dev/shm or disk) |
  +-----------------------------------+--------------------------------------+
                                      |
          +---------------------------+---------------------------+
          | (optional)                                            |
          v                                                       v
  [16 / 32 GB Circular RAM IQ Buffer]            [Pre-FFT RF Conditioning]
   mmap(PRIVATE|ANONYMOUS|NORESERVE)              1. Complex DC Blocker
   Raw i16 pairs (4 B/sample)                     2. Gram-Schmidt I/Q Balance
   Dump -> /dev/shm/<n>.iq_<fs>_<bits>bit         3. Time-Domain Impulse Blanker
                                                                  |
                                                                  v
                                                 [Baseband Decimator -> fs_work]
                                                  Narrow/CB : Polyphase FIR + FIR
                                                  Medium    : 31-tap FIR (R=2)
                                                  Wide      : Direct (R=1)
                                                                  |
                      +-------------------------------------------+
                      |                                           |
                      v                                           v
  +--------------------------------------+   +---------------------------------+
  | WIDEBAND SUB-NOISE ARCHAEOLOGY       |   | CHANNEL DDC (fs_work -> 24 kHz) |
  | - 16384-pt Radix-2 FFT (50% overlap) |   | - Phase-continuous NCO          |
  | - 4-term Blackman-Harris (-92 dB SL) |   |   (tuned_freq + clarifier_hz!)  |
  | - Welch Radiometric PSD Integrator   |   | - 3-block Polyphase FIR         |
  | - Nita-Gary Spectral Kurtosis Map    |   | - 63-tap Anti-Alias FIR         |
  | - OS-CFAR 35th-Pct Noise Floor (dBm) |   | - 4-pt Catmull-Rom Resampler    |
  | - O(N) Matched-BW Boxcar Convolver   |   +--------+-----------------+------+
  | - 16-Frame Coherent Complex History  |            |                 |
  | - 50 ms Fast ON/OFF PSD Tracker      |            v                 v
  +------------------+-------------------+   +----------------+  +-------------+
                     |                       | QRSS ZOOM      |  | DEMODULATOR |
                     |                       | 16384-pt FFT   |  | AM/Sync-AM  |
                     |                       | 1.46484 Hz RBW |  | NBFM/USB/LSB|
                     |                       | K_iq, 8x8 MME, |  | CW / Custom |
                     |                       | Cepstrum,CTCSS,|  | FIR Filter  |
                     |                       | FT8/WSPR/CW WPM|  +------+------+
                     +-----------+-----------+--------+-------+         |
                                 |                    |                 |
                                 v                    |     (or WBFM Mono/Stereo
                      [Signal Tracker & Blind         |      + 19/38 kHz PLL +
                       Modulation Classifier          |      57 kHz RDS path!)
                       + UTC Millisecond Logger]      |                 |
                                 |                    |                 v
                                 |                    |      [RF Power Squelch]
                                 |                    |       (-dBm, 2 dB hyst,
                                 |                    |        220 ms hang)
                                 |                    |                 |
                                 |                    |                 v
                                 |                    |      [3-Level Audio NR]
                                 |                    |       OFF / L1 / L2 / L3
                                 |                    |       (512-pt MMSE-STFT)
                                 |                    |                 |
                                 |                    |       +---------+------+
                                 |                    |       | (if CW)        |
                                 |                    |       v                |
                                 |                    |  [CW Morse Decoder]    |
                                 |                    |   700 Hz Env -> ASCII  |
                                 |                    |   (Bottom UI Line)     |
                                 |                    |                        v
                                 |                    |      [FINAL AUDIO BPF]
                                 |                    |       4th-Order Butterw.
                                 |                    |       [freq_start..end]
                                 |                    |       (4/5 Lo, $/% Hi)
                                 |                    |                 |
                                 |                    |       +---------+------+
                                 |                    |       |                |
                                 v                    |       v                v
                 [Plain-Text + Braille TUI]           |  [1 GB 48kHz WAV] [miniaudio]
                  Full HD & 4K Adaptive               |   mmap Ring        48 kHz
                  (TIOCGWINSZ, termios, 'h' Help)     |   Max 93m12s       True Stereo


1.3 Concurrency & Threading Model
--------------------------------------------------------------------------------
Five asynchronous execution contexts collaborate cleanly without data races:
  1. SDRplay USB Stream & Event Callbacks (C thread inside sdrplay_apiService):
     - Writes raw i16 I/Q pairs into lock-free SPSC ring (1,048,576 samples)
       using Acquire/Release atomics on ring_write/ring_read.
     - Tracks hardware peak & dedicated atomic calibration counters
       (calibrating, cal_peak_abs, cal_ovl_flag) isolated from DSP reads.
     - Handles GainChange (live total_gr_db for -dBm), PowerOverloadChange
       (instant hardware Ack + backoff flag), and DeviceRemoved.
  2. Real-Time DSP Worker Thread (dsp_worker_proc):
     - Pulls raw chunks (~6 ms at 2..10 MSPS), feeds IQ ring recorder,
       maintains a 524,288-sample rolling wideband baseband IQ ring (8 MB),
       runs pre-FFT conditioning, baseband decimation, Welch FFTs, DDC,
       demodulation, FM Stereo/RDS, CW Morse, Audio NR, Final Audio BPF,
       Audio WAV ring push, miniaudio stereo push, 50 ms ON/OFF tracker,
       400 ms archaeological scan, and 1s/2s waterfall capture.
  3. Multi-Core Parallel IQ Classification Pool (Signal_Tracker.pool, up to 24+ threads):
     - Persistent heap-allocated core:thread.Pool automatically sized to all
       logical CPU cores via os.get_processor_core_count() (e.g., 24 threads on
       Intel Core Ultra 9 285K; configurable via --threads <1..64>).
     - On every scan, fans out thread-safe analyze_wideband_iq_for_signal() jobs
       concurrently across all detected signals (above AND below the noise floor),
       joins with sync.Wait_Group, and drains completed task slots in O(1) RAM.
  4. miniaudio Real-Time DAC Callback (C audio thread):
     - Pulls 48 kHz Stereo f64 frames from Audio_Output ring under a brief
       mutex lock, applies anti-pop micro-fade & master volume/mute, clamps [-1, 1].
  5. Main Interactive Terminal UI Thread (main):
     - Non-blocking POSIX poll (50 ms) on raw termios STDIN.
     - Snapshots UI_Context under App_State.mutex for 1s/2s Braille rendering.
     - Interactive menus (Help, Band Preset, Custom Filter, Sample Rate, Dump/
       Replay prompts, Memory Browser, Auto-Gain Calibration) run OUTSIDE
       App_State.mutex so live audio and spectrum integration keep flowing.


1.4 Virtual Memory Architecture for Giant Circular Buffers
--------------------------------------------------------------------------------
Allocating 16 GiB or 32 GiB via standard heap arrays would touch every page
immediately (freezing for 10+ seconds or triggering the Linux OOM killer on
systems with <= 32 GB RAM). Instead, IQ_Ring_Recorder and Audio_Ring_Recorder
call Linux mmap(0, aligned_bytes, PROT_READ|PROT_WRITE,
MAP_PRIVATE|MAP_ANONYMOUS|MAP_NORESERVE):
  - Virtual reservation completes in < 1 ms.
  - Physical RAM pages are committed incrementally by the Linux kernel ONLY as
    new IQ or audio samples arrive.
  - /proc/meminfo MemAvailable is inspected on activation to inform the user.
  - linux.munmap immediately returns 100% of memory to the OS upon disable/exit.


================================================================================
2. COMPLETE FEATURE CATALOG
================================================================================

  1. SDRplay Multi-Rate Front-End (2.0..10.0 MSPS) with Exact ADC Bit-Depth
     - Automatic bit-depth tracking: <=6.048 MSPS = 14-bit (~86 dB SQNR),
       <=8.064 MSPS = 12-bit (~74 dB), <=9.216 MSPS = 10-bit (~62 dB),
       <=10.0 MSPS = 8-bit (~50 dB).
     - Legal analog IF filter auto-selection strictly <= fs_adc (zero AliasingError).
  2. Live Antenna Port Switching (Port-A, Port-B, Port-C/BNC) via 'A' / --antenna.
  3. Automatic Portugal FM Broadcast Band-Stop Notch (87.5-108.0 MHz):
     - Automatically ON outside 87.5-108 MHz (protects HF, CB, Air, 2m, PMR446)
       and OFF inside FM Broadcast; live override via 'N' (AUTO / ON / OFF).
  4. Unified Antenna-Referenced -dBm Power Calibration Everywhere:
     - Gain-invariant P_dBm = P_dBFS + Total_GR_dB - 45.0 + cal_dbm_offset.
  5. Fixed-Locked Optimal Gain + One-Button Auto-Calibration ('c' / --auto-gain):
     - Isolated atomic peak probe finds lowest noise figure with ~17-20 dB ADC
       headroom and zero overload; runtime overload guard steps GR and LNA.
  6. Sub-Noise Signal Archaeology Suite (detects & classifies down to -18 dB SNR):
     - Welch integration, OS-CFAR, O(N) matched-BW, Spectral Kurtosis, 1.4648 Hz
       QRSS Zoom, cyclostationary AM/NBFM sideband test, K_iq, entropy, flatness,
       vocal tilt/skewness, cepstrum F0, 38-tone Goertzel CTCSS, 8x8 MME Jacobi.
  7. Blind 25-Class Multi-Core Signal Classifier & 50 ms ON/OFF Activity Tracker:
     - Existing modes first: AM, SYNC-AM, NBFM, WBFM, USB, LSB, SSB(?),
       CW-MORSE (WPM), FT8, WSPR, RTTY, PSK31, DIGITAL, CARRIER, SUB-NOISE;
     - Followed strictly in order by 10 extended analog/digital/spread-spectrum
       modes: PM, FSK, ASK, APSK, BPSK, GFSK, OFDM, DSSS, FHSS, QAM.
     - Parallelized across all CPU cores (e.g. 24 threads on Core Ultra 9 285K)
       with CLEAN iterative spectral peeling and real-time demodulation for all
       19 selectable demodulator modes (Auto + 18 explicit modes).
  8. Dedicated Portugal CB (27 MHz, ANACOM / CEPT PR 27, 40 Channels):
     - Exact CH01..CH40 plan (including CH23/24/25 order), LO in 27.195 MHz RC
       gap, compact 40-channel activity strip, direct channel tuning (,/./#) in
       BOTH CB and Wideband Scan modes.
  9. WBFM Stereo (19 kHz Pilot PLL + 38 kHz L-R Matrix + 50 us EU De-Emphasis)
     and WBFM Mono demodulation over true 48 kHz Stereo miniaudio output.
 10. Full IEC 62106 / EN 50067 RDS 57 kHz Subcarrier Decoder inside FM Band:
     - Live PI, PTY (EU), PS (8-char station name), RadioText (64-char), TP/TA,
       Stereo/Mono, and Alternative Frequencies (AF).
 11. Adaptive CW Morse Code Decoder (5..48 WPM):
     - Live ASCII transcription rendered on the bottom-most terminal line in CW.
 12. Per-Band Custom Filter with Bandwidth Selection ('F' / --filter-bw):
     - Optional centered linear-phase Blackman-Harris complex FIR (80 Hz..220 kHz),
       stored independently per RF band and displayed around [T] on spectrum.
 13. Final-Stage Stereo Audio Bandpass Filter ('4'/'5', '$/%', '6'):
     - 4th-order Butterworth (-24 dB/oct) [freq_start .. freq_end Hz] placed
       immediately before audio output & WAV recorder, with live UI readout.
 14. Phase-Continuous Clarifier / RIT ('1'/'2'/'3'/'0'):
     - Zero-glitch fine tuning (+/-5 kHz, selectable 10/25/50/100/250/1000 Hz
       steps) across all bands, tailored for natural LSB/USB voice alignment.
 15. Calibrated RF Power Squelch ('i'/'o' adjacent, 'I'/'O' toggle):
     - Measured in -dBm pre-AGC, with 2 dB hysteresis, 220 ms hang, click-free gate.
 16. 3-Level Audio Noise Reduction ('f'): OFF, L1 (~12 dB), L2 (~20 dB + 50/100 Hz
     European mains notches), L3 (~30 dB Ephraim-Malah MMSE-Wiener + speech gate).
 17. 16 GB / 32 GB Circular RAM IQ Buffer ('D', 'd') & Real-Time IQ File Replay ('e'):
     - Dumps to /dev/shm/<name>.iq_<samp_rate>_<bits>bit with RFIQ0001 header;
       loads and loops any recorded or headerless .iq_* file through full DSP.
 18. 1 GB 48 kHz Stereo Audio Circular RAM Buffer ('V', 'v'):
     - Holds up to 5,592.4 s (1h 33m 12s / 93.2 min) with live duration & max
       indicator; dumps standard 48 kHz 16-bit Stereo .wav to /dev/shm or disk.
 19. Plain-Text + Unicode Braille Terminal UI (Full HD & 4K Adaptive) & Scrollable
     Full-Screen Help Manual ('h' / '?') + Millisecond UTC Contact Logging ('l').
 20. Anti-Pop / Anti-Boom Dual-Layer Micro Fade-Out & Fade-In (~18 ms total):
     - Raised-cosine 5 ms fade-out -> 3 ms zero-flush -> 10 ms fade-in at the
       48 kHz DAC boundary paired with 6 ms discriminator/DC-blocker blanking
       + 12 ms fade-in at 24 kHz on every frequency step and modulation switch.
 21. Forward & Backward Peak-Lock Frequency Seek ('('/')', Shift+Left/Right, \/ /):
     - Scans integrated spectrum using mode-matched local Z-score & power,
       climbs across the next signal lobe to its exact strongest peak point
       (with sub-bin parabolic interpolation), hops multi-tile wideband spans
       automatically when needed, and stops dead-on the peak.
 22. Persistent TOML v1.0 Memory Bank (up to 10,000 Distinct Memories) & Easy
     Startup Reset ('M', 'P'/'y', ':', 'R', CLI `<num> M` / `--mem`):
     - Each memory saves 1-line Name, 1-line Description, frequency, clarifier,
       modulation, sample rate, antenna port, gain/LNA/IF GR, FM notch, NR,
       squelch, custom filter, final audio BPF, integration & blanker settings;
       'R' restores the exact known startup state captured at launch.


================================================================================
3. COMPLETE COMMAND-LINE INTERFACE (CLI) REFERENCE
================================================================================

Syntax:  ./nice_rf_receiver.exe [options]

  Option                | Default     | Description
  ----------------------+-------------+-----------------------------------------
  --cb                  | active      | Start in Portugal CB 27 MHz (40 CEPT CH)
  --band <name>         | cb          | Load preset: cb, 80m, 40m, 20m, 10m, fm,
                        |             | air, 2m, marine, pmr446
  --start <MHz>         | 26.960      | Wideband scan start freq (MHz); enables Scan
  --stop <MHz>          | 27.410      | Wideband scan stop freq (MHz)
  --freq <MHz>          | band def.   | Initial audio tune freq (MHz), locks tile
  --sim                 | false       | Use built-in calibrated sub-noise RF sim
  --self-test           | false       | Run all 10 DSP/24-core/-dBm MDS test suites
  --bench-300s          | false       | Run full 300 s (5 min) 22-mode -dBm MDS benchmark
  --fs <2.0..10.0>      | 6.0         | Custom SDRplay ADC sample rate in MSPS
  --antenna <A|B|C>     | A           | Physical SDRplay antenna port (A, B, or C)
  --filter-bw <BW>      | OFF         | Enable centered Custom Filter on active band
                        |             | (e.g. 300, 300hz, 2.4k, 3k, 6k, 150k)
  --auto-gain           | false       | Auto-calibrate optimal Fixed Gain + LNA on start
  --gr <20..59>         | 32          | Fixed IF gain reduction in dB (lower=more gain)
  --lna <0..27>         | 1           | Fixed RF LNA attenuation index (0=max gain)
  --agc                 | false       | Enable hardware AGC (not recommended sub-noise)
  --ppm <val>           | 0.0         | Crystal frequency correction in PPM
  --cal-dbm <dB>        | 0.0         | User trim offset for -dBm power calibration
  --fm-notch <mode>     | auto        | Portugal FM notch: auto | on | off
  --refresh <0.5..5.0>  | 1.0         | Spectrum & waterfall refresh cadence (sec)
  --zoom <1|4|16|64>    | 1           | Visual spectrum & waterfall zoom around tuned signal
  --integ <1..300>      | 10.0        | Radiometric Welch+QRSS integration window (1..300 s)
  --sort <mode>         | freq        | Signal table sort: freq | power | mod
  --nr <0..3>           | 1           | Audio NR level: 0=Off 1=Light 2=Med 3=Heavy
  --audio-bpf <lo-hi>   | OFF         | Enable final Audio BPF in Hz (e.g. 300-2800)
  --squelch <dBm>       | OFF         | Enable RF power squelch (-140..0 dBm)
  --iq-ring <1..64>     | 0 (OFF)     | Enable 16 GB or 32 GB circular RAM IQ buffer
  --audio-ring          | false       | Enable 1 GB 48 kHz Stereo WAV circular buffer
  --replay <path>       | none        | Replay recorded .iq_* file from /dev/shm or disk
  --memories <file>     | rf_memories | TOML memory bank file path (up to 10000 slots)
  --mem <1..10000>      | 0 (none)    | Recall TOML memory slot on startup (alias -M)
  <num> M / <num>M      | none        | Direct CLI memory shortcut (e.g. `42 M`)
  --threads <1..64>     | auto (all)  | CPU worker threads for parallel IQ classification
  --no-audio            | false       | Disable vendor:miniaudio speaker output
  --log <file>          | rf_contacts | Enable UTC ms signal & ON/OFF log to file
  --plain               | false       | Disable TTY cursor-home clear escape codes
  --headless <sec>      | 0 (TUI)     | Capture non-interactively for N s & print frame
  --help / -h           | --          | Print CLI usage summary and exit


================================================================================
4. COMPLETE INTERACTIVE KEYBINDINGS REFERENCE
================================================================================

  CLARIFIER (FINE FREQUENCY TUNING -- ALL BANDS, ESPECIALLY LSB/USB)
    1 / 2              Clarifier DOWN / UP by active step (+/-5 kHz, zero glitch)
    3                  Cycle Clarifier step: 10->25->50->100->250->1000 Hz
    0                  Reset Clarifier offset smoothly to 0 Hz

  TUNING, PEAK-LOCK SEEK, TOML MEMORIES, BANDS & PORTUGAL CB (27 MHz)
    < / > (Left/Right) Coarse frequency step DOWN / UP (-/+1 kHz; -/+10 kHz WBFM; micro-fade)
    ( / ) (Shift+L/R)  Peak-Lock Frequency SEEK Backward / Forward (also \ / /; Esc cancels)
    M  (Shift+m)       Recall TOML Memory (1..10000, e.g. '42' or '42 M') or Enter=Browse
    P  (or y / Y)      Save/Program current freq, modulation & ALL settings + Name + Desc
    :                  Quick TUI Command Line ('42 M', 'list', 'reset', 'seek+', 'seek-')
    R  (Shift+r)       RESET receiver back to exact known Startup State
    , / .              Step Portugal CB Channel DOWN / UP (CH01..CH40, all modes)
    #                  Enter Portugal CB Channel number (1..40) directly
    g / G              Go-To prompt: MHz (27.185), kHz (14074k), ch19, range, or mem (42 M)
    B  (Shift+b)       Band Preset menu (1..9, 0: CB, 80m..10m, FM, Air, 2m, Mar, PMR)
    j / k (Down / Up)  Jump to Next / Previous detected signal (aliases: n / p)
    Tab                Switch Portugal CB <-> Wideband Scan mode
    L  (Shift+l)       Lock / Unlock tile hopping in wide multi-hop scans

  SQUELCH, DEMODULATION, FINAL AUDIO BPF, MORSE & AUDIO NR
    i / o              Decrease / Increase RF Power Squelch in 2 dB steps (-dBm)
    I / O (Shift+i/o)  Instant Squelch ON / OFF toggle (retains last threshold)
    m                  Cycle Demod: AUTO->AM->SYNC-AM->NBFM->WBFM-MONO->
                       WBFM-STEREO->USB->LSB->CW->PM->FSK->ASK->APSK->BPSK->
                       GFSK->OFDM->DSSS->FHSS->QAM (smooth anti-pop micro-fade)
    f                  Cycle 3-Level Audio NR: OFF -> L1-LIGHT -> L2-MED -> L3-HEAVY
    4 / 5              Final Audio Bandpass freq_start DOWN / UP (20..11400 Hz)
    $ / % (Shift+4/5)  Final Audio Bandpass freq_end DOWN / UP (100..11800 Hz)
    6                  Toggle Final Audio Bandpass ON / OFF
    Z  (Shift+z)       Reset Final Audio Bandpass to [250 .. 3200 Hz]
    z                  Clear CW Morse decoded character tape on bottom line
    u / U / Space      Mute / Unmute audio output
    + / = and - / _    Increase / Decrease audio volume (0%..300%, 15% steps)

  VISUAL RF FILTER LIMITS, CUSTOM FILTER, SAMPLE RATE, ANTENNA PORT & FM NOTCH
    7 / 8 (Ctrl+L/R)   Visually slide tuned RF filter freq_start ('[') LEFT / RIGHT
    J / K (&/* AltLR)  Visually slide tuned RF filter freq_end   (']') LEFT / RIGHT
    9                  Toggle tuned RF Custom Filter ON / OFF
    ! / | (or ~)       Cycle Visual Spectrum & Waterfall Zoom (1x->4x->16x->64x)
    F  (Shift+f)       Per-Band Custom Filter & Passband Designer menu (incl. n/r/l)
    S  (Shift+s)       Custom Sample Rate & ADC Bit-Depth selector (2..10 MSPS)
    A  (Shift+a)       Cycle Antenna Port live: Port-A -> Port-B -> Port-C
    N  (Shift+n)       Cycle Portugal FM Broadcast Notch: AUTO -> ON -> OFF

  CIRCULAR RAM RECORDERS & IQ FILE REPLAY
    D  (Shift+d)       Cycle IQ Circular RAM Buffer: OFF -> 16 GB -> 32 GB
    d                  Dump IQ Circular Buffer to /dev/shm/<n>.iq_<fs>_<bits>bit
    e / E              Load & Replay recorded .iq_* file (empty stops -> live SDR)
    V  (Shift+v)       Toggle 1 GB 48 kHz Stereo WAV Circular Buffer (max 93m12s)
    v                  Save 1 GB Audio Buffer as .wav (/dev/shm/ or disk path)

  GAIN, PRE-FFT CONDITIONING, ARCHAEOLOGY, LOGGING & SYSTEM
    c                  One-button Auto-Calibrate Optimal Fixed Gain + LNA
    a                  Toggle Gain Policy: FIXED-LOCK (optimal) <-> HW-AGC
    [ / ]              Decrease / Increase Fixed IF gRdB (-/+2 dB, 20..59)
    { / }              Decrease / Increase Fixed RF LNA state (-/+1, 0..18)
    b                  Toggle Time-Domain RF Impulse Noise Blanker ON / OFF
    w / W              Toggle 9-Level Waterfall: [SUB-NOISE+dBm] <-> [LINEAR dBm]
    t / T              Cycle Integration Window Fwd/Bwd: 2, 5, 10, 30, 60, 90, 120, 150, 180, 240, 300 s
    r                  Toggle UI & Waterfall Refresh Interval: 1 s <-> 2 s (R = Reset!)
    s                  Cycle Signal Table Sort: FREQ -> POWER/SNR -> MODULATION
    C  (Shift+c)       Reset radiometric integration & QRSS zoom baseline
    x / X              Clear detected signal table & restart integration
    l                  Toggle UTC millisecond file logging (powers in -dBm)
    h / H / ?          Open / Close Full-Screen Manual (scrollable on small TTY)
    q / Q / Ctrl-C     Quit cleanly (restores terminal, unmaps RAM, closes HW)


================================================================================
5. PRACTICAL END-TO-END USE CASES & WORKFLOWS
================================================================================

Use Case 1: Portugal CB 27 MHz Weak-Signal & SSB DX Hunting
  Command: ./rf_detector --cb --auto-gain --refresh 1 --log cb_pt.log
  Workflow:
    1. Hardware automatically enables FM Broadcast Notch (87.5-108 MHz) so strong
       local Lisbon/Porto FM stations cannot desense the 27 MHz front-end.
    2. All 40 channels appear simultaneously (LO in 27.195 MHz RC gap; 36.6 Hz
       RBW; -dBm noise floor). Sub-noise channels light up as ':' on the CB strip
       and '⡀'/'⣀' in the Braille waterfall.
    3. Step to CH38 (27.385 MHz DX-LSB) with '#' -> '38', press 'm' to LSB (or
       AUTO), press 'F' -> '4' for a sharp 2.4 kHz centered filter, and tap '1'/'2'
       (Clarifier at 25 Hz or 10 Hz via '3') until the distant voice snaps into
       natural tone. Press 'f' for L2/L3 MMSE-Wiener NR and '4'/'5' + '$/%' to
       tighten the final audio bandpass to [350..2400 Hz].

Use Case 2: Portugal FM Broadcast Stereo & RDS Reception
  Command: ./rf_detector --band fm --freq 89.5 --auto-gain --audio-ring
  Workflow:
    1. Auto FM Notch switches OFF inside 87.5-108 MHz; demodulator defaults to
       WBFM-STEREO with coherent 19 kHz Pilot PLL and 38 kHz L-R stereo matrix.
    2. Directly beneath TUNED:, the RDS bar displays [STEREO-LOCK], [PI:xxxx],
       station PS name (e.g. [TSF     ] / [COMERCIA]), European PTY, TP/TA, and
       scrolling RadioText. Press 'm' to compare WBFM-MONO vs WBFM-STEREO.
    3. Press 'v' anytime to save up to the last 93 minutes of 48 kHz Stereo audio
       from the 1 GB circular RAM buffer to /dev/shm/fm_clip.wav.

Use Case 3: Sub-Noise HF Digital & Weak Voice Archaeology (40m / 20m)
  Command: ./rf_detector --band 20m --fs 2.4 --antenna C --integ 30 --auto-gain
  Workflow:
    1. 2.4 MSPS 14-bit ADC on BNC Port-C maximizes HF dynamic range & resolution.
    2. 30-second Welch integration provides +24.3 dB radiometric gain on 2.4 kHz
       SSB and +33.1 dB narrowband carrier gain in the 1.4648 Hz QRSS Zoom FFT.
    3. Hidden FT8 (-14 dB), WSPR (-18 dB), CW (-10 dB), and SSB (-5..-10 dB)
       contacts emerge in the waterfall ('⡀'/'⣀') and signal table with exact
       [f_start, f_stop], -dBm power, SNR, Z-score, and 50 ms ON/OFF timelines.

Use Case 4: Live CW Morse Reception & Bottom-Line Transcription
  Command: ./rf_detector --band 40m --freq 7.030 --filter-bw 300 --auto-gain
  Workflow:
    1. Switch demodulator to CW ('m') with a tight 300 Hz centered custom filter
       and Final Audio BPF [550..850 Hz] ('4'/'5' and '$/%').
    2. Use Clarifier ('1'/'2' at 10 Hz step) to zero-beat the CW tone to 700 Hz.
    3. Adaptive 5..48 WPM Morse decoder prints decoded characters continuously
       on the bottom-most terminal line (`CW MORSE (18 WPM) [z=Clr]: ...`).

Use Case 5: Intermittent RF Interference Capture (16/32 GB IQ Ring) & Offline Replay
  Command: ./rf_detector --start 144.0 --stop 146.0 --iq-ring 16 --auto-gain
  Workflow:
    1. Let the 16 GB demand-paged circular RAM IQ buffer run continuously
       (holds ~12 minutes at 6 MSPS or ~36 minutes at 2 MSPS).
    2. After an intermittent mystery burst occurs, press 'd' and enter 'rfi_burst'
       -> dumps /dev/shm/rfi_burst.iq_6000000_14bit with RFIQ0001 metadata header.
    3. Press 'e' and load /dev/shm/rfi_burst.iq_6000000_14bit to loop and dissect
       the exact burst offline with different demodulators, custom filters, and
       integration windows -- or pass --replay /dev/shm/rfi_burst.iq_6000000_14bit!

Use Case 6: Quiet Channel Monitoring with Calibrated -dBm RF Squelch
  Workflow:
    1. Tune CB CH19 AM, PMR446 FM, or Marine CH16 (156.8 MHz).
    2. Press 'o' once: Squelch engages smartly at floor + 2 dBm, muting static.
    3. Fine-adjust threshold in 2 dB steps with adjacent keys 'i' (-2 dB) / 'o'
       (+2 dB), or press 'O' to open/close squelch instantly.


================================================================================
6. COMPLETE DSP & MATHEMATICAL THEORY (PLAIN ASCII FORMULAS)
================================================================================

6.1 Radix-2 Cooley-Tukey FFT/IFFT & Window Power Calibration (src/fft.odin)
--------------------------------------------------------------------------------
For N = 2^m complex128 samples x[0..N-1], the forward DFT is:

  X[k] = sum_{n=0}^{N-1} x[n] * exp(-j * 2 * pi * k * n / N)

Inverse DFT uses conjugate twiddles and scales by 1/N:

  x[n] = (1 / N) * sum_{k=0}^{N-1} X[k] * exp(+j * 2 * pi * k * n / N)

Parseval Energy Conservation (verified to < 1e-10 in self-tests):

  sum_{n=0}^{N-1} |x[n]|^2  ==  (1 / N) * sum_{k=0}^{N-1} |X[k]|^2

4-Term Blackman-Harris Analysis Window (-92 dB sidelobe suppression):

  phi[n] = 2 * pi * n / (N - 1)
  w[n]   = 0.35875 - 0.48829 * cos(phi[n])
           + 0.14128 * cos(2 * phi[n]) - 0.01168 * cos(3 * phi[n])

Window Calibration Constants:

  W_sum     = sum_{n=0}^{N-1} w[n]                 (coherent amplitude sum)
  W_pow     = sum_{n=0}^{N-1} w[n]^2               (incoherent noise power sum)
  ENBW_bins = N * W_pow / (W_sum^2)                (~= 2.00435 bins for BH-4)
  norm_tone = 1.0 / (W_sum^2)                      (calibrated tone power)
  norm_psd  = 1.0 / (N * W_pow)                    (Parseval total power)

For a pure tone A * exp(j*2*pi*k0*n/N), |X[k0]|^2 * norm_tone = A^2 identically.
When integrating a broadband signal over bins [b0..b1], dividing sum(|X[b]|^2 *
norm_tone) by ENBW_bins yields exact Parseval band power in linear scale:

  P_band = (1 / ENBW_bins) * sum_{b=b0}^{b1-1} PSD[b]


6.2 Pre-FFT RF Conditioning (src/filters.odin)
--------------------------------------------------------------------------------
Applied in complex128 at full ADC rate prior to decimation/FFT:

  1. Complex DC Blocker (1-pole IIR HPF, r = 0.9995):
       y[n] = x[n] - x[n-1] + r * y[n-1]
     Transfer zero at z = 1 eliminates Zero-IF DC spike while passing >100 Hz.

  2. Blind Gram-Schmidt I/Q Imbalance Corrector:
       p_ii    = EMA( E[I^2] ),   p_iq = EMA( E[I * Q] )
       rho     = clamp( p_iq / p_ii, -0.25, +0.25 )
       Q_ortho = Q - rho * I
       p_qq    = EMA( E[Q_ortho^2] )
       scale_q = clamp( sqrt(p_ii / p_qq), 0.75, 1.33 )
       Q_out   = Q_ortho * scale_q
     Removes residual gain mismatch and phase non-orthogonality, suppressing
     mirror-image ghost signals across DC.

  3. Time-Domain RF Impulse Noise Blanker:
       env[n] = 0.998 * env[n-1] + 0.002 * |x[n]|      (when |x[n]| <= K * env)
       if |x[n]| > K * env (K = 6.5):
         x_out[n] = x[n] * (1.5 * env / |x[n]|)        (soft clamp, phase kept)
     Prevents microsecond car-ignition or switching-PSU spikes from spreading
     wideband broadband energy across all 16,384 FFT bins.


6.3 Drift-Free 3-Block Polyphase Windowed-Sinc FIR Decimator (src/filters.odin)
--------------------------------------------------------------------------------
Why Recursive Floating-Point CIC3 Fails at 6 MSPS:
  A classical recursive 3rd-order CIC computes:
    i1[n] = i1[n-1] + x[n]
    i2[n] = i2[n-1] + i1[n]
    i3[n] = i3[n-1] + i2[n]
  Hardware CICs rely on exact modular two's-complement integer wraparound. In
  IEEE-754 f64 (53-bit significand, ~9.0e15), a tiny residual DC offset d = 1e-4
  causes i3 to grow as:
    i3[N] ~= d * N^3 / 6
  At 6 MSPS after only T = 10 s (N = 6e7), i3 ~= 3.6e18 -> ULP ~= 800,
  destroying the signal in catastrophic cancellation (heard as slow detuning).

Exact Non-Recursive 3-Block Polyphase Windowed-Sinc FIR Solution:
  We design an L = 3*R tap Blackman-Harris windowed-sinc low-pass filter with
  cutoff fc = 0.42 / R, normalized so sum(h[0..3R-1]) = 1.0, and partition h
  into three R-element weight tables:
    w0[m] = h[R - 1 - m]
    w1[m] = h[2*R - 1 - m]
    w2[m] = h[3*R - 1 - m]   for m = 0 .. R - 1

  For each incoming sample x at polyphase index ph in [0..R-1]:
    s0 += x * w0[ph]
    s1 += x * w1[ph]
    s2 += x * w2[ph]
  Every R samples (ph == R):
    emit y[k] = s0;  s0 = s1;  s1 = s2;  s2 = 0;  ph = 0

  Properties:
    - Only 3 real*complex multiply-adds per input sample (O(1) per sample!).
    - >80 dB stopband alias rejection, 0.00 dB passband droop (no CIC droop!).
    - Partial sums clear every R samples -> mathematically 0.0 drift forever
      (verified over 1,500,000 samples with heavy DC bias: drift = 5.1e-15).


6.4 4-Point Catmull-Rom Arbitrary-Ratio Cubic Resampling (src/filters.odin)
--------------------------------------------------------------------------------
To support ANY custom SDRplay sample rate fs_adc in [2.0 .. 10.0 MSPS] while
feeding exact 24,000.000 Hz into the QRSS Zoom FFT (exact 1.46484375 Hz WSPR
grid), demodulators, Morse decoder, Audio NR, and 48 kHz miniaudio DAC:

  1. Polyphase FIR reduces fs_work -> mid_rate in [120 .. 250 kHz].
  2. 63-tap Blackman-Harris FIR removes all energy above 10.5 kHz (>85 dB stop).
  3. Signal is now >5x..10x oversampled. Cubic Catmull-Rom evaluates y(mu)
     between consecutive samples (h0, h1, h2, h3) for fractional mu in [0, 1):
       c0 = h1
       c1 = 0.5 * (h2 - h0)
       c2 = h0 - 2.5*h1 + 2.0*h2 - 0.5*h3
       c3 = 0.5*(h3 - h0) + 1.5*(h1 - h2)
       y(mu) = ((c3 * mu + c2) * mu + c1) * mu + c0
     Fractional position advances by step = mid_rate / 24000.0 and decrements
     by 1.0 per input sample, staying strictly bounded in [0, step) forever.
     When step is an integer (e.g. 120 kHz / 24 kHz = 5.0), mu == 0 identically.


6.5 Sub-Noise Signal Archaeology (SNR < 0 dB) -- Deep Mathematical Theory
--------------------------------------------------------------------------------
A signal buried below the noise floor has channel SNR_dB < 0 dB (linear ratio
SNR_lin = P_signal / P_noise < 1). For example, at SNR = -12 dB:

  SNR_lin    = 10^(-12 / 10) = 0.0631
  delta_P_dB = 10 * log10(1 + 0.0631) = +0.266 dB above thermal noise!

No instantaneous FFT frame can see a +0.266 dB bump because a single-frame
exponential PSD bin has standard deviation equal to 100% of its mean (+3 dB).
We excavate sub-noise signals using NINE complementary statistical layers:

  Layer 1 -- Welch Radiometric Energy Integration (src/spectrum.odin):
    Averaging M_eff independent 50%-overlapping Blackman-Harris FFT frames
    (EMA equivalent length M_eff = 0.65 * min(N_frames, (2 - alpha) / alpha))
    reduces noise variance by 1 / M_eff:
      sigma_bin = N_floor[k] / sqrt(M_eff)

  Layer 2 -- OS-CFAR 35th-Percentile Local Noise Floor (src/spectrum.odin):
    To avoid strong adjacent transmitters biasing the noise baseline, the
    spectrum is divided into local frequency segments. In each segment, bins
    are sorted and the 35th percentile P_35 is extracted. For a Gamma(M_eff,
    1/M_eff) averaged noise distribution, the Wilson-Hilferty cube-root
    approximation corrects P_35 back to the exact unbiased noise mean N_mean:
      q35_norm = (1 - 1/(9*M_eff) + z_35 / sqrt(9*M_eff))^3,  z_35 = -0.38532
      N_est    = P_35 / max(0.25, q35_norm)
    A 5-segment median filter followed by linear interpolation produces a
    smooth, signal-immune local baseline N_floor[k] that tracks analog IF shape.

  Layer 3 -- Matched-Bandwidth O(N) Prefix-Sum Convolver (src/spectrum.odin):
    Using the known bandwidth B of target signal classes (templates: 150 Hz,
    500 Hz, 2.4 kHz, 6.0 kHz, 12.5 kHz, 150 kHz), we build prefix sums
    prefix_psd[i] and prefix_noise[i] and sweep every template width L =
    round(B / bin_hz) in O(N) time:
      E_band       = prefix_psd[hi] - prefix_psd[lo]
      N_band       = prefix_noise[hi] - prefix_noise[lo]
      L_indep      = max(1, L / ENBW_bins)
      excess_ratio = (E_band - N_band) / N_band
      Z_band       = excess_ratio * sqrt(L_indep * M_eff)
      SNR_dB       = 10 * log10(max(excess_ratio, 1e-6))

    Radiometric Processing Gain:
      Gain_dB ~= 5 * log10(B * T)
    Example: 2.4 kHz SSB integrated for T = 10 s -> B*T = 24,000 -> sqrt(B*T) =
    154.9 (+21.9 dB). At SNR = -12 dB (excess_ratio = 0.0631), Z_band reaches
    ~9.8 sigma (false alarm probability < 1e-20!).

  Layer 4 -- Nita-Gary Spectral Kurtosis (Immune to the SNR Wall!):
    Classical radiometry hits the "SNR Wall": if noise-floor calibration drifts
    by epsilon (e.g. 0.5 dB = 12%), no amount of time integration can detect a
    signal below epsilon. Spectral Kurtosis defeats the SNR Wall completely
    because it compares normalized 2nd and 1st power moments per bin:
      m1[k] = E[P[k]],   m2[k] = E[P[k]^2]
      SK[k] = (m2[k] / (m1[k]^2)) - 1.0
    For circular complex Gaussian noise, P[k] is exponential -> E[P^2]/E[P]^2
    == 2.0 IDENTICALLY regardless of noise amplitude or gain drift:
      Pure Gaussian noise           : SK[k] ~= 1.00
      Steady carrier / FM / CW-on   : SK[k] <  0.75 (approaches 0.00)
      Syllabic SSB / keyed CW / FT8 : SK[k] >  1.25 (heavy-tailed bursts)

  Layer 5 -- 1.46484375 Hz QRSS Zoom FFT (src/spectrum.odin):
    Running a 16384-pt FFT on the 24,000 Hz DDC stream gives:
      RBW_qrss = 24000 / 16384 = 1.46484375 Hz
    This matches WSPR's exact 4-FSK tone spacing and yields +33.1 dB narrowband
    carrier processing gain relative to a 3 kHz channel (10*log10(3000/1.4648)),
    exposing AM/WSPR/CW carriers buried at -20..-25 dB channel SNR!

  Layer 6 -- Cyclostationary Conjugate Sideband Coherence (AM vs NBFM vs SSB):
    Given K=16 coherent shifted complex FFT frames X_t[k] and carrier bin k0
    with unit carrier phasor u_c = X_t[k0] / |X_t[k0]|:
      C_signed = Re( sum_t sum_m (X_t[k0+m] * X_t[k0-m] * conj(u_c)^2) )
                 / sqrt( (sum |X_t[k0+m]|^2) * (sum |X_t[k0-m]|^2) )
    Physical signatures:
      AM / Sync-AM : M(-f) = conj(M(+f)) -> C_signed > 0 (in-phase symmetric)
      NBFM         : J_-1 = -J_+1        -> C_signed < 0 (anti-phase Bessel)
      SSB / Noise  : uncorrelated        -> C_signed ~= 0

  Layer 7 -- Complex IQ Excess Kurtosis, Spectral Entropy & Wiener Flatness:
      K_iq   = E[|z|^4] / (E[|z|^2])^2 - 2.0
               (Gaussian noise = 0.0; constant-envelope FM/FSK -> -1.0; SSB > 0)
      H_spec = -sum(p_i * ln(p_i)) / ln(M)    (0..1; white noise ~= 1.0)
      SFM    = exp(mean(ln(P_i))) / mean(P_i) (0..1; white noise ~= 1.0)

  Layer 8 -- Vocal Spectral Tilt, Skewness & Real Power Cepstrum (USB vs LSB):
    Speech concentrates energy in 300-1000 Hz and rolls off ~6 dB/oct to 2700 Hz.
    Over normalized excess coordinate x[b] in [-1, +1] across [f_start, f_stop]:
      centroid_x = sum(x[b] * ex[b]) / sum(ex[b])
      skew_3rd   = sum(((x[b] - centroid_x) / std_x)^3 * ex[b]) / sum(ex[b])
    USB places low speech formants near f_start (centroid < 0, skew_3rd > 0);
    LSB mirrors speech near f_stop (centroid > 0, skew_3rd < 0). Combining both
    makes USB vs LSB classification robust to band-edge padding at -5..-8 dB SNR.
    Real power cepstrum on 8 kS/s demodulated audio:
      C[q] = |Re( IFFT( ln(|FFT(audio)|^2 + eps) ) )|
    Reveals vocal pitch harmonics at quefrency q = fs / F0 (F0 in 85..300 Hz).

  Layer 9 -- 8x8 Hermitian Marchenko-Pastur Eigenvalue Ratio (MME):
    Computes 8 complex autocorrelation lags r[0..7] = E[z[n+lag]*conj(z[n])],
    builds Hermitian Toeplitz R = B + j*C, maps to 16x16 real symmetric block
    matrix [[B, -C], [C, B]], and diagonalizes to 1e-10 via cyclic Jacobi
    rotations:
      MME = lambda_max / lambda_min
    Pure white noise -> MME -> 1.0 (< 1.15 for N=16384), independent of noise
    floor calibration! Any correlated sub-noise signal drives MME >> 1.25.


6.6 Per-Modulation Detection, Band Edges [f_start, f_stop] & -dBm Power
--------------------------------------------------------------------------------
A. Candidate Discovery & Band-Edge [f_start, f_stop] Refinement (src/tracker.odin):
  1. Scan matched_z[b] for local maxima exceeding detect_z_min = 4.6 sigma
     (greedy suppression of overlapping shoulders up to 512 iterations so strong
     stations never starve weak sub-noise signals out of the 48 track slots).
  2. Initial half-width half_est = round(0.5 * matched_bw_hz[peak] / bin_hz).
  3. Edge refinement walks outward from peak_bin in both directions while local
     3-bin smoothed excess exceeds 15% of smoothed peak excess OR local Z >= 1.8
     sigma, clamping to physical bounds around half_est so faint voice skirts
     are captured cleanly without merging adjacent channels:
       f_start_hz  = spectrum_bin_to_freq(se, b_start)
       f_stop_hz   = spectrum_bin_to_freq(se, b_stop)
       bw_hz       = f_stop_hz - f_start_hz
       f_center_hz = 0.5 * (f_start_hz + f_stop_hz)

B. Calibrated Antenna Signal Power in -dBm (src/stats_archaeology.odin, config.odin):
  1. Integrate PSD bins across [b_start .. b_stop] and normalize by ENBW_bins:
       P_band_lin  = (1 / ENBW_bins) * sum_{b=b_start}^{b_stop-1} psd_avg[b]
       P_band_dBFS = 10 * log10(max(P_band_lin, 1e-20))
  2. Read live total hardware RF+IF gain reduction from SDRplay GainChange
     callback (Total_GR_dB = gRdB + lnaGRdB; fallback if_gr_db + 3*lna_state):
       dbm_offset  = Total_GR_dB - 45.0 + user_cal_dbm
       P_band_dBm  = P_band_dBFS + dbm_offset
  3. Gain Invariance Proof: Raising attenuation by +10 dB reduces ADC P_dBFS by
     -10 dB while raising Total_GR_dB by +10 dB, leaving P_band_dBm unchanged!
  4. True Channel SNR (negative below noise floor):
       N_band_lin  = (1 / ENBW_bins) * sum_{b=b_start}^{b_stop-1} noise_floor[b]
       SNR_dB      = 10 * log10(max((P_band_lin - N_band_lin) / N_band_lin, 1e-6))

C. Per-Modulation Blind Scoring Rules (src/classifier.odin):
  - AM / SYNC-AM : BW 3..12 kHz, strong carrier peak (CPR >= 8 dB or QRSS peak),
                   positive conjugate sideband correlation (C_signed > +0.08),
                   symmetric sidebands (|balance| < 4 dB); Sync-AM chosen when
                   SNR < +2 dB or selective fading detected.
  - NBFM         : BW 5..20 kHz, negative sideband correlation (C_signed < -0.05)
                   and/or negative IQ kurtosis (K_iq < -0.15) and/or detected
                   38-tone Goertzel CTCSS tone (>= 9 dB sub-audible SNR).
  - WBFM         : BW >= 60 kHz (80..250 kHz broadcast FM), flat envelope
                   (K_iq < -0.25), centered in VHF broadcast spectrum.
  - USB          : BW 1.2..4.2 kHz, suppressed carrier (CPR < 7 dB, |C_signed| small),
                   negative vocal spectral tilt/centroid (energy concentrated
                   toward f_start) + speech SK/cepstrum support.
  - LSB          : BW 1.2..4.2 kHz, suppressed carrier, positive vocal spectral
                   tilt/centroid (energy concentrated toward f_stop).
  - SSB(?)       : Voice BW (1.2..4.2 kHz), suppressed carrier, weak/ambiguous tilt.
  - CW-MORSE     : Narrow BW (<= 500 Hz), bimodal ON/OFF keying envelope score
                   with estimated WPM (5..48 WPM), elevated SK (> 1.15).
  - FT8          : Narrow BW (35..90 Hz), 8-FSK 6.25 Hz tone-comb score on
                   1.4648 Hz QRSS Zoom FFT + 15-second UTC slot alignment.
  - WSPR         : Ultra-narrow BW (<= 30 Hz), 4-FSK 1.46484375 Hz exact-grid
                   comb score on QRSS Zoom FFT + constant-envelope low SK.
  - RTTY         : BW 150..1200 Hz, twin FSK mark/space peaks separated by
                   standard shift (170, 425, or 850 Hz).
  - PSK31        : Narrow BW (22..240 Hz), weak carrier (CPR < 13 dB), strong
                   FFT(z^2) phase-reversal line without CW keying or FT8 comb.
  - CARRIER      : Narrow unmodulated tone (BW <= 220 Hz, SK_center < 0.78).
  - DIGITAL      : Flat-top non-voice wideband data (high SFM, low carrier).
  - SUB-NOISE    : Statistically confirmed anomaly (Z >= 4.6 sigma, SNR < 0 dB)
                   too deep below noise floor for confident modulation labeling.

  Extended 10 Modulations (Strictly Ordered After Existing Classes):
  - PM           : Constant-envelope (K_iq < -0.20) + carrier / anti-phase
                   sidebands + FM-discriminator +6 dB/oct slope (pm_slope_ratio
                   >= 1.25; no CTCSS, non-bimodal frequency).
  - FSK          : Constant-envelope bimodal instantaneous frequency (twin-lobe
                   bridged, fsk_bimodality >= 0.58 or sharp 3-tap step jerk >= 8.5).
  - ASK          : Non-circular strong local-CFAR |FFT(z^2)| line (>= 14 dB) +
                   in-phase envelope (no CTCSS/FM) + bimodal amplitude histogram.
  - APSK         : Circular (C20 ~= 0, no z^2 line), zero 4th-power line (12-fold
                   outer ring cancels C40), dual concentric radial rings (R2/R1=2.85)
                   with negative radial kurtosis (-0.78..-0.10) & zero voice tilt.
  - BPSK         : Suppressed carrier + strong local-CFAR |FFT(z^2)| coherent line
                   (>= 14.5 dB) & non-circular |C20|/C21 (penetrates sub-noise!).
  - GFSK         : Constant-envelope bimodal instantaneous frequency with smooth
                   Gaussian transitions (fsk_bimodality 0.25..0.58, low jerk < 8.5,
                   high PSD compactness).
  - OFDM         : Wideband (>= 9.5 kHz), circular (no z^2 line), flat Gaussian
                   PSD (K_iq ~= 0), isolated Cyclic-Prefix lag autocorrelation
                   peak >= 3.3x median over lags 1.0..5.5 ms.
  - DSSS         : Wideband (>= 10 kHz), continuous spread spectrum (SK ~= 1.0)
                   whose PN spreading code strips cleanly on z^2 (local-CFAR
                   sq_carrier_snr_db >= 14.0 dB, penetrates sub-noise!).
  - FHSS         : Wideband multi-hop comb (bridged >= 3 high-SK clusters within
                   +/-28 kHz) + 2D STFT sparse peak jumps (peak/mean > 9.0,
                   fhss_hop_score >= 0.45, SK_mean >= 1.25).
  - QAM          : Circular (no z^2 line) + strong local-CFAR 4th-power spectral
                   line |FFT(z^4)| (>= 14.5 dB) & 4th-order cumulant |C40|/C21^2.

D. Calibrated -dBm Sensitivity Performance (All 22 Tested Modulations: T = 2..3 s vs T = 300 s):
  Reference Floor: 50-ohm SDRplay RSPdx 14-bit Fixed-Lock (N0 = -156.8 dBm/Hz,
  -122.8 dBm thermal floor in 2.5 kHz; Z >= 4.6 detection threshold).
  300 s Benchmark (--bench-300s): M_eff = 14,281 independent Welch frames (879 QRSS
  frames @ 1.4648 Hz RBW), 22/22 PASS, Pure-AWGN 300 s Control = 0 false alarms!

    Modulation | BW (Hz) | T=2..3s Detect / Class (dBm)     | T=300s Detect MDS (dBm / SNR) | T=300s Blind Class (dBm / SNR)
    -----------+---------+----------------------------------+-------------------------------+-------------------------------
    AM         |   6,000 | -139.0 (-20dB) / -121.0 ( -2dB)* | -149.0 dBm (-30.0 dB, Z=6.5)  | -135.0 dBm (-16.0 dB)
    SYNC-AM    |   6,000 | -143.0 (-24dB) / -123.0 ( -4dB)* | -151.0 dBm (-32.0 dB, Z=5.1)  | -121.0 dBm ( -2.0 dB)*
    NBFM       |   8,000 | -133.8 (-16dB) / -125.8 ( -8dB)  | -143.8 dBm (-26.0 dB, Z=6.0)  | -127.8 dBm (-10.0 dB)
    WBFM       | 120,000 | -122.0 (-16dB) / -108.0 ( -2dB)  | -142.0 dBm (-36.0 dB, Z=6.6)  | -122.0 dBm (-16.0 dB)
    USB        |   2,400 | -138.8 (-16dB) / -128.8 ( -6dB)  | -146.8 dBm (-24.0 dB, Z=5.8)  | -134.8 dBm (-12.0 dB)
    LSB        |   2,400 | -134.8 (-12dB) / -132.8 (-10dB)  | -144.8 dBm (-22.0 dB, Z=6.7)  | -134.8 dBm (-12.0 dB)
    CW-MORSE   |     120 | -142.8 (-20dB) / -124.8 ( -2dB)* | -150.8 dBm (-28.0 dB, Z=6.4)  | -134.8 dBm (-12.0 dB)
    FT8        |      50 | -140.8 (-18dB) / -138.8 (-16dB)  | -150.8 dBm (-28.0 dB, Z=6.6)  | -148.8 dBm (-26.0 dB)
    WSPR       |       6 | -140.8 (-18dB) / -140.8 (-18dB)  | -150.8 dBm (-28.0 dB, Z=5.9)  | -150.8 dBm (-28.0 dB)
    RTTY       |     260 | -136.8 (-14dB) / -136.8 (-14dB)  | -148.8 dBm (-26.0 dB, Z=6.0)  | -138.8 dBm (-16.0 dB)
    PSK31      |      65 | -142.8 (-20dB) / -130.8 ( -8dB)  | -150.8 dBm (-28.0 dB, Z=5.5)  | -132.8 dBm (-10.0 dB)
    CARRIER    |      40 | -140.8 (-18dB) / -134.8 (-12dB)  | -150.8 dBm (-28.0 dB, Z=6.6)  | -136.8 dBm (-14.0 dB)
    PM         |   6,000 | -135.0 (-16dB) / -115.0 ( +4dB)  | -149.0 dBm (-30.0 dB, Z=7.0)  | -115.0 dBm ( +4.0 dB)
    FSK        |   6,000 | -133.0 (-14dB) / -111.0 ( +8dB)  | -145.0 dBm (-26.0 dB, Z=6.6)  | -111.0 dBm ( +8.0 dB)
    ASK        |   3,000 | -138.0 (-16dB) / -118.0 ( +4dB)  | -148.0 dBm (-26.0 dB, Z=6.4)  | -118.0 dBm ( +4.0 dB)
    APSK       |   4,500 | -132.3 (-12dB) / -110.3 (+10dB)  | -142.3 dBm (-22.0 dB, Z=5.3)  | -116.3 dBm ( +4.0 dB)
    BPSK       |   3,500 | -131.4 (-10dB) / -129.4 ( -8dB)  | -143.4 dBm (-22.0 dB, Z=6.7)  | -125.4 dBm ( -4.0 dB)
    GFSK       |   5,500 | -131.4 (-12dB) / -109.4 (+10dB)  | -143.4 dBm (-24.0 dB, Z=5.8)  | -109.4 dBm (+10.0 dB)
    OFDM       |  17,000 | -126.5 (-12dB) / -114.5 ( +0dB)  | -136.5 dBm (-22.0 dB, Z=6.9)  | -118.5 dBm ( -4.0 dB)
    DSSS       |  26,000 | -126.7 (-14dB) / -114.7 ( -2dB)  | -136.7 dBm (-24.0 dB, Z=3.4)  | -120.7 dBm ( -8.0 dB)
    FHSS       |  28,000 | -124.3 (-12dB) / -124.3 (-12dB)  | -138.3 dBm (-26.0 dB, Z=4.6)  | -124.3 dBm (-12.0 dB)
    QAM        |   5,000 | -129.8 (-10dB) / -113.8 ( +6dB)  | -141.8 dBm (-22.0 dB, Z=5.5)  | -113.8 dBm ( +6.0 dB)
    (* Test 4 additionally verifies sub-noise AM/SYNC-AM/CW at -10.0 dB SNR; rolling deep-IQ
       modes PM..QAM detect down to -136.5..-149.0 dBm at 300 s and classify over 0.87 s IQ.)


6.7 Demodulators, WBFM Stereo, IEC 62106 RDS, CW Morse & 10 Extended Modes
--------------------------------------------------------------------------------
  - Envelope AM:       y[n] = LPF( DC_block( |FIR_am(z[n])| ) )
  - Sync-AM (PLL):     2nd-order Carrier PLL (BW = 30 Hz, zeta = 0.707):
                         rot = z * exp(-j*phi);  err = atan2(Im(rot), Re(rot))
                         freq += beta * err;     phi += freq + alpha * err
                         y[n] = DC_block( Re(rot) )  (+3..6 dB SNR vs diode AM!)
  - FM Discriminator:  dphi = atan2( Re(z_prev)*Im(z) - Im(z_prev)*Re(z),
                                     Re(z_prev)*Re(z) + Im(z_prev)*Im(z) )
                       mpx[n] = dphi * (fs / (2 * pi * f_dev))
  - WBFM Stereo MPX:   4th-order Q=35 BPF at 19 kHz -> 2nd-order Pilot PLL
                       (BW = 18 Hz) tracks phi_19k. Double-angle identity
                       cos(2*phi_19k) = 2*cos(phi_19k)^2 - 1 demodulates 38 kHz
                       (L - R) coherently. 4th-order 15 kHz LPFs + 50 us EU
                       de-emphasis yield L = (L+R) + blend*(L-R) and
                       R = (L+R) - blend*(L-R) (measured >40 dB separation!).
  - IEC 62106 RDS:     57 kHz = 3*phi_19k coherent mix -> 4th-order 2.4 kHz LPF
                       -> decimate ~20 kS/s -> 2nd-order BPSK Costas phase trim
                       -> sliding Manchester matched filter (s_old - s_new) with
                       early-late peak clock lock at 1187.5 bps -> differential
                       XOR bit -> 26-bit CRC-10 remainder mod 0x5B9 tested
                       against exact offset words A=0x0FC, B=0x198, C=0x168,
                       C'=0x350, D=0x1B4 -> Group 0A/0B (PI, PTY, PS, AF, TP/TA)
                       and Group 2A/2B (64-char RadioText).
  - Weaver USB / LSB:  USB: Re( FIR_LPF(z * exp(-j*w_mid*n)) * exp(+j*w_mid*n) )
                       LSB: Re( conj(FIR_LPF(z * exp(+j*w_mid*n))) * exp(+j*w_mid*n) )
                       (>75 dB opposite-sideband rejection, adaptable to ANY
                       Custom Filter bandwidth BW_Hz!)
  - Adaptive CW Morse: Quadrature 700 Hz coherent envelope detector (95 Hz LPF)
                       -> adaptive peak/floor hysteresis slicer -> adaptive WPM
                       dit tracker (dit_ms = 0.82*dit_ms + 0.18*est_dit, 5..48
                       WPM) -> 50-entry ITU Morse lookup -> rolling tape.
  - 10 Extended Mode Real-Time Demodulators (24 kS/s, exact requested order):
      PM   : 2nd-order 15 Hz carrier PLL -> phase angle atan2(Im, Re) + DC block.
      FSK  : +/-9.5 kHz digital FIR -> wideband atan2 discriminator -> DC block.
      ASK  : +/-6.25 kHz FIR -> linear envelope |z| -> DC-blocked OOK pulses.
      APSK : 4-quadrant decision-directed Costas PLL + radial ring envelope monitor.
      BPSK : 2nd-order Costas loop (err = Re * Im) -> coherent bipolar Re(rot).
      GFSK : +/-9.5 kHz FIR -> discriminator -> Q=0.58 Gaussian-response LPF.
      OFDM : 64-pt coherent FFT subcarrier monitor -> audible harmonic synthesis.
      DSSS : 1-chip delay-and-multiply + z^2 squaring despreader -> audio monitor.
      FHSS : +/-9.5 kHz FIR -> wideband hop discriminator capturing hop chirps.
      QAM  : 4-quadrant QAM Costas loop (err = sgn(I)*Q - sgn(Q)*I) -> I/Q mix.


6.8 Audio NR, Hysteresis RF Squelch & Final Audio BPF (audio_nr.odin, decoders.odin)
--------------------------------------------------------------------------------
  - 3-Level Audio NR (512-pt 50%-overlap Hann STFT @ 24 kS/s):
      gamma[k] = |Y[k]|^2 / P_noise[k]
      xi[k]    = beta * (|X_prev[k]|^2 / P_noise[k]) + (1 - beta) * max(gamma-1, 0)
      G[k]     = clamp( xi[k] / (xi[k] + alpha_over), G_min, 1.0 )
      L1: 250-3200 Hz, alpha=1.1, G_min=0.25 (~12 dB)
      L2: 300-2700 Hz + 50/100 Hz notches, alpha=2.2, G_min=0.10 (~20 dB)
      L3: 330-2350 Hz + 50/100 Hz notches, alpha=3.8, G_min=0.03 + speech gate (~30 dB)
  - RF Power Squelch:  Pre-AGC filtered channel power P_rf_dBm compared to
      squelch_dbm: opens >= threshold, closes < (threshold - 2.0 dB) after
      220 ms syllable hang via 10 ms attack / 25 ms release click-free gate.
  - Final Audio BPF:   Two cascaded 2nd-order Butterworth HPFs (Q=0.5412, 1.3066)
      at freq_start + two cascaded LPFs at freq_end (-24 dB/oct per slope),
      independent L/R state, glitch-free live coefficient updates.


6.9 Circular RAM Recorders (src/recorder.odin)
--------------------------------------------------------------------------------
  - IQ Circular Ring (4 bytes per Raw_IQ_Pair {i16, i16}):
      Capacity_samples = (Size_GiB * 2^30) / 4
      Max_Duration_sec = Capacity_samples / sample_rate_hz
      At 6.0 MSPS: 16 GiB = 715.8 s (11m 56s); 32 GiB = 1,431.7 s (23m 52s).
      At 2.0 MSPS: 16 GiB = 2,147.5 s (35m 47s); 32 GiB = 4,295.0 s (71m 35s).
  - Audio WAV Circular Ring (4 bytes per Stereo_PCM16 {i16, i16} @ 48,000 Hz):
      1 GiB = 1,073,741,824 bytes = 268,435,456 stereo frames
      Byte_Rate = 48,000 * 4 = 192,000 bytes/sec (11.52 MB/min)
      Max_Duration_sec = 268,435,456 / 48,000 = 5,592.405 s = 1h 33m 12s!


================================================================================
7. ENGINEERING TRADE-OFFS: ADVANTAGES & DISADVANTAGES OF EVERY TECHNIQUE
================================================================================

  Technique                     | Key Advantages                          | Limitations / Disadvantages & Mitigation
  ------------------------------+-----------------------------------------+----------------------------------------------
  1. Welch Radiometric          | - Optimal Neyman-Pearson detector in    | - Vulnerable to SNR Wall if receiver gain
     Energy Integration         |   stationary Gaussian noise.            |   drifts (mitigated via FIXED-LOCK gain!).
     (5 * log10(B * T))         | - Simple O(N log N); works on ANY mod.  | - Long T smears brief transient bursts
                                | - Detects voice/data down to -12..-18dB.|   (mitigated via parallel 50 ms fast PSD).
  ------------------------------+-----------------------------------------+----------------------------------------------
  2. OS-CFAR 35th-Percentile    | - Immune to strong adjacent transmitters| - Slightly higher baseline variance than
     Noise Floor + Gamma Bias   |   biasing local noise floor upward.     |   CA-CFAR (~0.15 dB); mitigated via 5-seg
                                | - Tracks analog IF passband roll-off.   |   median smoothing across segments.
  ------------------------------+-----------------------------------------+----------------------------------------------
  3. Matched-Bandwidth O(N)     | - Exact optimal SNR gain for known BW   | - Wide templates (150 kHz) can create boxcar
     Prefix-Sum Convolver       |   (150 Hz..150 kHz) in linear O(N) time.|   shoulders near strong signals (mitigated
                                | - Directly estimates [f_start, f_stop]. |   by inner-core excess energy gate).
  ------------------------------+-----------------------------------------+----------------------------------------------
  4. Nita-Gary Spectral         | - 100% immune to noise-floor drift and  | - Requires M_eff >= 16 frames to stabilize.
     Kurtosis (SK)              |   the classical radiometric SNR Wall!   | - Pure continuous-envelope wideband noise-
                                | - Instantly separates steady carriers   |   like OFDM/spread-spectrum has SK ~= 1.0
                                |   (SK < 0.75) from bursty SSB/CW (>1.25)|   (mitigated by combining with MME & Welch).
  ------------------------------+-----------------------------------------+----------------------------------------------
  5. 1.46484375 Hz QRSS         | - +33.1 dB narrowband carrier gain vs   | - Only runs on selected 24 kS/s channel;
     Zoom FFT (16384 @ 24 kHz)  |   3 kHz voice; reveals -25 dB carriers. |   takes 0.68 s per full frame.
                                | - Exact WSPR 4-FSK tone bin alignment.  | - Spreads wide FM/SSB across many bins.
  ------------------------------+-----------------------------------------+----------------------------------------------
  6. Cyclostationary Conjugate  | - Mathematically separates AM (+corr)   | - Requires coherent carrier phase reference
     Sideband Coherence         |   from NBFM (-corr) and SSB (~0) even   |   (degrades on suppressed-carrier DSB-SC or
                                |   below 0 dB channel SNR!               |   very high FM modulation index beta >> 1).
  ------------------------------+-----------------------------------------+----------------------------------------------
  7. 8x8 Hermitian Covariance   | - Completely independent of noise floor | - O(L^3) Jacobi cost per channel (~0.1 ms,
     Marchenko-Pastur MME       |   calibration (beats SNR Wall!).        |   trivial for L=8); detects any correlated
                                | - Detects weak signals even without     |   energy including adjacent spillover if
                                |   knowing modulation or bandwidth.      |   DDC bandwidth is too wide.
  ------------------------------+-----------------------------------------+----------------------------------------------
  8. Vocal Spectral Tilt &      | - Distinguishes USB from LSB without    | - Relies on average speech formant roll-off;
     Real Power Cepstrum (F0)   |   needing a carrier or pilot tone.      |   unvoiced noise or data in 2.4 kHz can show
                                | - Cepstrum confirms periodic human F0.  |   flat tilt (reported honestly as SSB(?)).
  ------------------------------+-----------------------------------------+----------------------------------------------
  9. Fixed-Locked Constant Gain | - Stationary noise baseline preserves   | - Strong new local transmitter can clip ADC
     vs Hardware AGC            |   sub-noise +0.2 dB signatures intact.  |   (mitigated by automatic PowerOverloadChange
                                | - Zero artificial AM from gain pumping. |   backoff guard + one-button 'c' auto-cal).
  ------------------------------+-----------------------------------------+----------------------------------------------
 10. 3-Block Polyphase          | - 100% drift-free forever in f64 (zero  | - Fixed 3*R tap length (very sharp, >80 dB
     Windowed-Sinc FIR vs CIC3  |   O(N^3) accumulator mantissa collapse).|   stopband), slightly more memory than 6
                                | - 0.00 dB passband droop; >80 dB stop.  |   scalar CIC registers (negligible: 1.5 KB).
  ------------------------------+-----------------------------------------+----------------------------------------------
 11. 4-Point Catmull-Rom Cubic  | - Enables ANY custom sample rate        | - Requires input to be oversampled (>= 4x)
     Fractional Resampler       |   (2..10 MSPS) -> exact 24,000.000 Hz.  |   with clean prior anti-alias FIR (satisfied
                                | - Exact identity (mu=0) on integer ratios|  by our 63-tap BH FIR at 120..250 kHz).
  ------------------------------+-----------------------------------------+----------------------------------------------
 12. Sample Rate vs ADC         | - 2..6 MSPS: Full 14-bit (~86 dB SQNR), | - >6.048 MSPS drops ADC to 12/10/8 bits,
     Bit-Depth Trade-Off        |   best dynamic range for HF/CB weak sig.|   raising quantization floor by +12..+36 dB
                                | - 7.2..10 MSPS: Wide 5.7..8.0 MHz span. |   (user chooses best mode live via 'S').
  ------------------------------+-----------------------------------------+----------------------------------------------
 13. Weaver Complex SSB vs      | - >75 dB image rejection with linear    | - Requires two NCOs + complex LPF (very fast
     Hilbert Transform          |   phase; trivial arbitrary Custom BW.   |   at 24 kS/s; < 0.2% CPU).
  ------------------------------+-----------------------------------------+----------------------------------------------
 14. WBFM Stereo 19/38 kHz PLL  | - >40 dB L/R stereo separation + exact  | - Stereo L-R carries ~15..20 dB more hiss on
     + 57 kHz RDS Decoder       |   coherent 57 kHz RDS subcarrier lock.  |   very weak distant FM stations (mitigated
                                | - Smooth auto-blend to mono when weak.  |   by smooth blend & WBFM-MONO toggle 'm').
  ------------------------------+-----------------------------------------+----------------------------------------------
 15. Ephraim-Malah MMSE-Wiener  | - Suppresses 12..30 dB broadband static | - Level 3 aggressive attenuation adds slight
     3-Level Audio NR           |   with minimal "musical noise" warble.  |   latency (~11 ms) and softens sibilants on
                                | - 50/100 Hz notches strip EU mains hum. |   very weak voices (bypassable via 'f').
  ------------------------------+-----------------------------------------+----------------------------------------------
 16. Demand-Paged mmap Circular | - Instant (<1 ms) 16/32 GB IQ & 1 GB    | - Dumping full 16/32 GB requires sufficient
     RAM Buffers (IQ & WAV)     |   WAV setup; zero RAM touched until used|   free /dev/shm tmpfs (typically 50% of RAM)
                                | - Lossless full-band RF time machine.   |   or a fast NVMe disk path.



================================================================================
8. COMPLETE MODULE-BY-MODULE DATA STRUCTURES & FUNCTION REFERENCE
================================================================================

This section documents EVERY enum, EVERY struct (with all fields, Odin data
types, and physical/logical units), and EVERY procedure (with description,
input parameters, return values, types, and units) across all 19 Odin source
modules in src/ plus the SDRplay SDK binding module in sdrplay_api/.

Notation conventions used throughout Section 8:
  - Units are shown in parentheses after each type, e.g. f64 (Hz), f64 (dBm),
    f64 (dBFS), f64 (dB), f64 (s), f64 (ms), f64 (rad), f64 (rad/sample),
    f64 (linear), f64 (0..1), f64 (%), i64 (Unix ms), u64 (samples/frames/count).
  - Slices []T carry both pointer and element count; pointers ^T mutate in place.


--------------------------------------------------------------------------------
8.1 MODULE: src/config.odin -- Configuration, Presets, Band Plans & dBm Model
--------------------------------------------------------------------------------

Enumerations:
  - Operating_Mode:
      CB_Portugal   -- Dedicated 40-channel Portugal/CEPT 27 MHz CB band mode.
      Wideband_Scan -- Arbitrary [start_freq_hz, stop_freq_hz] scan mode.
  - Sort_Mode:
      By_Frequency  -- Ascending center frequency order (Hz).
      By_Power_SNR  -- Descending channel SNR / power order (dB / dBm).
      By_Modulation -- Grouped by Modulation_Type enum then ascending Hz.
  - Modulation_Type:
      Existing first: Unknown_SubNoise, AM, Sync_AM, NBFM, WBFM, USB, LSB,
      SSB_Unknown, CW_Morse, FT8, WSPR, RTTY, PSK31, Digital_Other, Carrier_Beacon;
      Followed strictly in order by: PM, FSK, ASK, APSK, BPSK, GFSK, OFDM,
      DSSS, FHSS, QAM.
  - Demod_Mode:
      Existing first: Auto, AM, Sync_AM, FM, WBFM, WBFM_Stereo, USB, LSB, CW;
      Followed strictly in order by: PM, FSK, ASK, APSK, BPSK, GFSK, OFDM,
      DSSS, FHSS, QAM.
  - FM_Notch_Mode:
      Auto      -- Hardware FM notch ON outside Portugal 87.5-108.0 MHz, OFF inside.
      Force_On  -- Hardware FM broadcast notch forced ON regardless of band.
      Force_Off -- Hardware FM broadcast notch forced OFF regardless of band.
  - Noise_Reduction_Level:
      Off (0), Light (1, ~12 dB), Medium (2, ~20 dB), Heavy (3, ~30 dB).
  - Waterfall_View_Mode:
      Excess_ZScore -- Hybrid dBm + sub-noise Z-score archaeological view.
      Raw_Power_dB  -- Classical calibrated dBm power waterfall.
  - Gain_Policy:
      Fixed_Locked  -- Constant LNA + constant IF gRdB with overload backoff guard.
      Hardware_AGC  -- SDRplay hardware AGC (warns user: alters noise floor).
  - Antenna_Port:
      Port_A (SMA A, 1 kHz-2 GHz), Port_B (SMA B, 1 kHz-2 GHz),
      Port_C (BNC C / Hi-Z, 1 kHz-200 MHz).

Structures:
  - Custom_Filter_Spec: Per-band optional centered linear-phase FIR filter.
      enabled : bool -- Whether custom filter overrides mode default IF filter.
      bw_hz   : f64  -- Total filter passband width (Hz), e.g. 300, 2400, 3000.
      taps    : int  -- Symmetric Blackman-Harris FIR tap count (odd integer).

  - App_Config: Master runtime configuration shared across DSP and UI threads.
      mode               : Operating_Mode -- Active receiver operating mode.
      use_simulator      : bool           -- True to use internal calibrated RF simulator.
      run_self_test      : bool           -- True to run 8 verification tests and exit.
      headless_seconds   : f64            -- Non-interactive capture duration (s; 0 = interactive).
      plain_output       : bool           -- Disable ANSI screen-clear escape codes.
      start_freq_hz      : f64            -- Lower frequency bound of scan span (Hz).
      stop_freq_hz       : f64            -- Upper frequency bound of scan span (Hz).
      sample_rate_hz     : f64            -- SDR ADC sample rate (Hz, 2.0e6..10.0e6).
      antenna_port       : Antenna_Port   -- Selected SDRplay physical antenna input.
      gain_policy        : Gain_Policy    -- Fixed_Locked vs Hardware_AGC policy.
      auto_gain_on_start : bool           -- Run one-shot optimal gain calibration at startup.
      if_gr_db           : i32            -- IF gain reduction (dB, 20..59; lower = higher gain).
      lna_state          : u8             -- Front-end LNA attenuation index (0 = max RF gain).
      ppm_correction     : f64            -- Reference crystal frequency correction (ppm).
      cal_dbm_offset     : f64            -- Additive user power calibration trim (dB).
      rf_notch_auto      : bool           -- Enable hardware DAB/MW RF notches automatically.
      fm_notch_mode      : FM_Notch_Mode  -- Hardware FM broadcast band-stop notch policy.
      active_band_idx    : int            -- Index into band_filters[] (0..13).
      band_filters       : [14]Custom_Filter_Spec -- Per-band saved custom filter settings.
      audio_bpf_enabled  : bool           -- Enable final-stage stereo audio BPF before output.
      audio_bpf_start_hz : f64            -- Final audio BPF lower -3 dB cutoff (Hz, 20..11400).
      audio_bpf_end_hz   : f64            -- Final audio BPF upper -3 dB cutoff (Hz, 100..11800).
      iq_ring_init_gb    : int            -- Startup circular IQ RAM ring size (0, 16, or 32 GiB).
      audio_ring_init_on : bool           -- Start 1 GiB 48 kHz Stereo WAV RAM ring at boot.
      replay_file_path   : string         -- Path to recorded .iq_* file for replay ("" = live).
      refresh_sec        : f64            -- Terminal UI redraw interval (s, 1.0 or 2.0).
      integration_sec    : f64            -- Radiometric Welch+QRSS integration window (s, 2..300).
      dwell_sec          : f64            -- Multi-hop wideband tile dwell time (s).
      impulse_blanker_on : bool           -- Enable pre-FFT time-domain impulse blanker.
      audio_enabled      : bool           -- Enable miniaudio 48 kHz stereo speaker output.
      audio_muted        : bool           -- Mute audio output without closing audio device.
      audio_volume       : f64            -- Output volume gain multiplier (linear, 0.0..3.0).
      demod_mode         : Demod_Mode     -- Selected demodulator (Auto or manual override).
      nr_level           : Noise_Reduction_Level -- 3-level MMSE-Wiener audio NR intensity.
      squelch_enabled    : bool           -- Enable calibrated RF power squelch gate.
      squelch_dbm        : f64            -- RF squelch open threshold (dBm, -140..0).
      clarifier_step_hz  : f64            -- Fine RIT/Clarifier tuning step (Hz, 10..1000).
      sort_mode          : Sort_Mode      -- Signal list sorting criterion.
      waterfall_mode     : Waterfall_View_Mode -- Waterfall intensity mapping mode.
      log_file_path      : string         -- Output file path for CSV/text signal log.
      logging_enabled    : bool           -- Enable live event and snapshot disk logging.
      memories_file_path : string         -- TOML 10,000-slot memory bank file path.
      startup_memory_slot: int            -- Optional startup TOML memory recall slot (0=none).
      worker_threads     : int            -- CPU worker threads for parallel IQ pool (0=auto all cores).

  - Band_Preset: Predefined frequency band allocation entry (keys 1..9, 0, a, b, c).
      key           : u8             -- Menu selection hotkey ASCII code.
      short_name    : string         -- Short uppercase band identifier (e.g. "FM-PT").
      description   : string         -- Human-readable band description.
      mode          : Operating_Mode -- Target operating mode (CB_Portugal or Wideband_Scan).
      start_hz      : f64            -- Band lower edge frequency (Hz).
      stop_hz       : f64            -- Band upper edge frequency (Hz).
      default_tune  : f64            -- Initial tuned frequency inside band (Hz).
      default_demod : Demod_Mode     -- Recommended demodulator for this band.

  - Sample_Rate_Preset: Selectable SDRplay sample rate and ADC bit-depth entry.
      key         : u8     -- Menu selection key ('1'..'9').
      fs_hz       : f64    -- ADC sample rate (Hz).
      bits        : int    -- Native Mirics MSi2500 ADC resolution (bits: 14, 12, 10, 8).
      if_bw_label : string -- Maximum matching analog IF bandwidth label (e.g. "5.0 MHz").
      note        : string -- Engineering note on dynamic range vs span.

  - Custom_Filter_Preset: Quick bandwidth option inside the 'F' Custom Filter menu.
      key   : u8     -- Menu key ('1'..'9').
      bw_hz : f64    -- Total passband bandwidth (Hz).
      label : string -- Short menu label (e.g. "300 Hz (CW ultra-narrow)").

Procedures:
  - default_config() -> App_Config
      Returns fully initialized App_Config defaults (Portugal CB, 6.0 MSPS 14-bit,
      Port A, Fixed-Locked gain, FM notch Auto, 10 s integration, 1 s refresh).
  - modulation_name(m: Modulation_Type) -> string
      Maps enum m to compact display string (e.g. "SYNC-AM", "CW-MORSE", "FT8").
  - demod_mode_name(d: Demod_Mode) -> string
      Maps enum d to display label (e.g. "WBFM-MONO", "WBFM-STEREO", "USB").
  - fm_notch_mode_name(m: FM_Notch_Mode) -> string
      Maps FM_Notch_Mode enum to "AUTO", "ON", or "OFF".
  - is_inside_pt_fm_band(freq_hz: f64 (Hz)) -> bool
      Returns true iff 87.5e6 <= freq_hz <= 108.0e6 (Portugal FM broadcast band).
  - should_enable_fm_notch(mode: FM_Notch_Mode, center_freq_hz: f64 (Hz)) -> bool
      Evaluates whether hardware FM band-stop notch must be active for center_freq_hz
      (Auto returns true whenever outside [87.0 MHz .. 108.5 MHz] with 0.5 MHz guard).
  - find_band_preset_by_key(key: u8) -> (Band_Preset, int (index), bool (found))
      Looks up a band preset by ASCII menu key and returns preset, index, and status.
  - find_band_preset_by_name(name: string) -> (Band_Preset, int (index), bool (found))
      Case-insensitive lookup by CLI band short name or alias (e.g. "fm", "cb", "20m").
  - sdr_adc_bit_depth(fs_hz: f64 (Hz)) -> int (bits)
      Returns exact SDRplay MSi2500 ADC bit depth (14, 12, 10, or 8 bits) for fs_hz.
  - sdr_usable_span_for_rate(fs_hz: f64 (Hz)) -> f64 (Hz)
      Returns flat alias-free usable RF span (~80% of fs_hz, clamped to analog IF BW).
  - custom_filter_auto_taps(bw_hz: f64 (Hz)) -> int (odd taps)
      Selects optimal Blackman-Harris FIR length (191 down to 81 taps) for bw_hz.
  - antenna_port_name(p: Antenna_Port) -> string
      Maps Antenna_Port enum to "Port-A", "Port-B", or "Port-C".
  - app_cfg_active_filter(cfg: ^App_Config) -> ^Custom_Filter_Spec
      Returns pointer to the active band's Custom_Filter_Spec slot in cfg.
  - app_cfg_active_band_name(cfg: ^App_Config) -> string
      Returns active band's short name or "CUSTOM" if manual scan range is active.
  - compute_dbfs_to_dbm_offset(total_gr_db: f64 (dB), user_cal_offset: f64 (dB)) -> f64 (dB)
      Computes additive dBFS -> dBm offset: total_gr_db - 45.0 + user_cal_offset.
  - clarifier_next_step(cur_step_hz: f64 (Hz)) -> f64 (Hz)
      Cycles clarifier step size: 10 -> 25 -> 50 -> 100 -> 250 -> 1000 -> 10 Hz.
  - nr_level_name(nr: Noise_Reduction_Level) -> string
      Maps NR level enum to "OFF", "L1-LIGHT", "L2-MED", or "L3-HEAVY".
  - sort_mode_name(s: Sort_Mode) -> string
      Maps Sort_Mode enum to "FREQ", "POWER/SNR", or "MODULATION".


--------------------------------------------------------------------------------
8.2 MODULE: src/fft.odin -- From-Scratch Radix-2 FFT, Windows & Goertzel DFT
--------------------------------------------------------------------------------

Enumerations:
  - Window_Type:
      Hann              -- -31.5 dB sidelobes, ENBW = 1.500 bins.
      Blackman_Harris_4 -- -92.0 dB sidelobes, ENBW = 2.004 bins (archaeology default).
      Kaiser_Beta8      -- -58.0 dB sidelobes, tunable narrow mainlobe.
      Flat_Top          -- +/-0.01 dB amplitude flatness for tone calibration.

Structures:
  - FFT_Plan: Reusable bit-reversal and twiddle-factor tables for power-of-2 FFT.
      n      : int           -- Transform length N (power of 2, samples).
      log2_n : int           -- Number of radix-2 butterfly stages (log2(N)).
      bitrev : []int         -- Precomputed bit-reversed permutation indices [0..N-1].
      tw_fwd : []complex128  -- Forward twiddles exp(-j*2*pi*k/N), k=0..N/2-1 (unitless).
      tw_inv : []complex128  -- Inverse twiddles exp(+j*2*pi*k/N), k=0..N/2-1 (unitless).

  - Window_Data: Precomputed analysis window coefficients and Parseval constants.
      coeffs    : []f64 -- Window weights w[0..N-1] (linear, dimensionless).
      sum       : f64   -- Coherent amplitude sum: sum(w[n]).
      pow_sum   : f64   -- Incoherent power sum: sum(w[n]^2).
      enbw_bins : f64   -- Equivalent noise bandwidth: N * pow_sum / sum^2 (bins).
      norm_tone : f64   -- Tone power scale: 1.0 / sum^2 (1/linear^2).
      norm_psd  : f64   -- Parseval PSD bin scale: 1.0 / (N * pow_sum) (1/linear^2).

Procedures:
  - fft_is_power_of_two(n: int) -> bool
      Returns true iff n > 0 and n is an exact power of two.
  - fft_plan_init(n: int (samples)) -> FFT_Plan
      Allocates bitrev and exact f64/complex128 twiddle tables for length n.
  - fft_plan_destroy(p: ^FFT_Plan)
      Frees heap slices inside FFT_Plan.
  - fft_execute(plan: ^FFT_Plan, buf: []complex128, inverse: bool = false)
      In-place Cooley-Tukey decimation-in-time radix-2 FFT (or scaled 1/N IFFT).
      Input/output buf has length plan.n (linear complex amplitude).
  - fft_shift_f64(src: []f64, dst: []f64)
      Swaps upper and lower halves of real spectrum so DC sits at index N/2.
  - fft_shift_complex(src: []complex128, dst: []complex128)
      Swaps upper and lower halves of complex FFT spectrum so DC sits at N/2.
  - bessel_i0(x: f64 (dimensionless)) -> f64 (dimensionless)
      Evaluates 0th-order modified Bessel function I0(x) via power series to 1e-15.
  - window_init(n: int (samples), kind: Window_Type) -> Window_Data
      Generates exact f64 window coefficients and Parseval/ENBW calibration factors.
  - window_destroy(wd: ^Window_Data)
      Frees Window_Data.coeffs slice.
  - goertzel_real_power(samples: []f64, sample_rate_hz: f64 (Hz), target_hz: f64 (Hz)) -> f64 (linear power)
      Computes exact normalized single-frequency DFT power at arbitrary target_hz
      (used for the 38-tone EIA/TIA CTCSS sub-audible detector).
  - goertzel_complex_bin(samples: []complex128, sample_rate_hz: f64 (Hz), target_hz: f64 (Hz)) -> complex128
      Evaluates exact single-frequency complex DFT amplitude at target_hz.
  - power_to_db(p: f64 (linear power)) -> f64 (dB)
      Computes 10*log10(max(p, 1e-20)), safely floored at -200.0 dB.
  - db_to_power(db: f64 (dB)) -> f64 (linear power)
      Computes 10^(db / 10.0).


--------------------------------------------------------------------------------
8.3 MODULE: src/filters.odin -- RF Conditioning, Polyphase FIR, Resamplers & DDC
--------------------------------------------------------------------------------

Structures:
  - Complex_NCO: Double-precision complex local oscillator exp(j*phase).
      phase     : f64 -- Current instantaneous phase (rad, wrapped to [-pi, +pi]).
      phase_inc : f64 -- Per-sample phase increment 2*pi*f/fs (rad/sample).

  - Complex_DC_Blocker: First-order high-pass DC spike remover.
      prev_x : complex128 -- Previous input sample x[n-1] (linear).
      prev_y : complex128 -- Previous output sample y[n-1] (linear).
      r      : f64        -- Pole radius in (0, 1), default 0.9995 (dimensionless).

  - IQ_Balance: Adaptive blind Gram-Schmidt I/Q gain and phase orthogonalizer.
      p_ii  : f64 -- EMA of I^2 power (linear).
      p_iq  : f64 -- EMA of I*Q cross-correlation (linear).
      p_qq  : f64 -- EMA of Q^2 power (linear).
      alpha : f64 -- EMA adaptation rate (dimensionless, default 1e-4).

  - Impulse_Blanker: Time-domain ignition/switching-PSU transient soft-clamper.
      env_avg     : f64  -- Smoothed running magnitude envelope (linear).
      threshold_x : f64  -- Clip multiplier above env_avg (dimensionless, default 6.5).
      blanked_cnt : u64  -- Count of clamped spike samples (samples).
      total_cnt   : u64  -- Total processed samples (samples).
      enabled     : bool -- Bypass switch.

  - CIC3_Decimator: Drift-free 3-block polyphase windowed-sinc FIR decimator.
      r          : int          -- Integer decimation factor (1..MAX_POLY_DECIM_R=128).
      phase      : int          -- Current phase counter in [0..r-1] (samples).
      w0, w1, w2 : [128]f64     -- 3*r symmetric Blackman-Harris sinc weights (linear).
      s0, s1, s2 : complex128   -- Bounded partial accumulators reset every r samples.

  - Complex_FIR: Linear-phase symmetric real-tap FIR filter for complex I/Q streams.
      taps  : []f64        -- Impulse response coefficients h[0..L-1] (linear).
      delay : []complex128 -- Circular input sample delay line (linear).
      pos   : int          -- Current write cursor in delay[] (samples).
      decim : int          -- Optional integer output decimation factor (>= 1).
      phase : int          -- Decimation phase counter [0..decim-1].

  - Biquad_f64: Transposed Direct Form II second-order IIR filter section.
      b0, b1, b2 : f64 -- Feedforward numerator coefficients (dimensionless).
      a1, a2     : f64 -- Feedback denominator coefficients normalized by a0.
      z1, z2     : f64 -- Internal delay state registers (linear).

  - Complex_Resampler: 4-point Catmull-Rom arbitrary-ratio complex decimator/resampler.
      step       : f64        -- Input-to-output rate ratio fs_in/fs_out (>= 1.0).
      pos        : f64        -- Bounded fractional phase in [0, step) (samples).
      h0..h3     : complex128 -- 4-sample sliding complex cubic stencil (linear).

  - Real_Resampler: 4-point Catmull-Rom arbitrary-ratio real audio resampler.
      step       : f64 -- Input-to-output rate ratio fs_in/fs_out (>= 1.0).
      pos        : f64 -- Bounded fractional phase in [0, step) (samples).
      h0..h3     : f64 -- 4-sample sliding real cubic stencil (linear).

  - Channel_DDC: Complete tunable Digital Down-Converter (ANY fs_in -> exact 24,000 Hz).
      fs_in     : f64               -- Input working baseband rate (Hz).
      offset_hz : f64               -- Tuned channel offset from center frequency (Hz).
      nco       : Complex_NCO       -- Frequency translation mixer (-offset_hz).
      cic       : CIC3_Decimator    -- Stage 1 polyphase FIR down to 120..250 kHz.
      fir       : Complex_FIR       -- Stage 2 63-tap BH anti-alias FIR (10.5 kHz).
      resamp    : Complex_Resampler -- Stage 3 exact fractional resampler -> 24,000 Hz.
      scratch_a : []complex128      -- Intermediate heap buffer after NCO mix.
      scratch_b : []complex128      -- Intermediate heap buffer after polyphase FIR.
      scratch_c : []complex128      -- Intermediate heap buffer after 63-tap FIR.

Procedures:
  - nco_set_freq(nco: ^Complex_NCO, freq_hz: f64 (Hz), sample_rate_hz: f64 (Hz))
      Updates phase_inc = 2*pi*freq_hz/sample_rate_hz without resetting phase
      (phase-continuous glitch-free tuning and clarifier adjustment!).
  - nco_next(nco: ^Complex_NCO) -> complex128 (unit phasor)
      Advances phase by phase_inc, wraps into [-pi, +pi], returns cos(p)+j*sin(p).
  - nco_mix_block(nco: ^Complex_NCO, samples: []complex128)
      Multiplies every sample in-place by nco_next(nco).
  - dc_blocker_init(r: f64 = 0.9995) -> Complex_DC_Blocker
      Creates zeroed DC blocker with pole radius r.
  - dc_blocker_reset(b: ^Complex_DC_Blocker)
      Clears prev_x and prev_y state registers.
  - dc_blocker_process_block(b: ^Complex_DC_Blocker, samples: []complex128)
      Applies y[n] = x[n] - x[n-1] + r*y[n-1] in-place.
  - iq_balance_init(alpha: f64 = 1e-4) -> IQ_Balance
      Initializes Gram-Schmidt I/Q balancer with symmetric power seeds.
  - iq_balance_process_block(iq: ^IQ_Balance, samples: []complex128)
      Orthogonalizes Q against I and equalizes I/Q RMS amplitude in-place.
  - impulse_blanker_init(threshold_x: f64 = 6.5, enabled: bool = true) -> Impulse_Blanker
      Initializes impulse noise blanker with spike threshold multiple.
  - impulse_blanker_process_block(nb: ^Impulse_Blanker, samples: []complex128)
      Soft-clamps samples exceeding threshold_x * env_avg while preserving phase.
  - cic3_init(decimation_factor: int) -> CIC3_Decimator
      Designs normalized 3*R-tap Blackman-Harris windowed-sinc polyphase weights.
  - cic3_reset(c: ^CIC3_Decimator)
      Zeroes partial sums s0, s1, s2 and phase counter.
  - cic3_process_block(c: ^CIC3_Decimator, inp: []complex128, out: []complex128) -> int (samples)
      Decimates inp by factor r with 3 multiply-adds/sample; returns output count.
  - fir_init_lowpass(num_taps: int, cutoff_hz: f64 (Hz), sample_rate_hz: f64 (Hz),
                     decim: int = 1, cic_comp_r: int = 0) -> Complex_FIR
      Designs linear-phase Blackman-Harris windowed-sinc low-pass FIR with unity DC gain.
  - fir_destroy(f: ^Complex_FIR)
      Frees taps and delay heap slices.
  - fir_reset(f: ^Complex_FIR)
      Zeroes circular delay line and phase cursor.
  - fir_process_sample(f: ^Complex_FIR, x: complex128) -> (complex128, bool (emitted))
      Pushes one complex sample into delay line; evaluates convolution every decim samples.
  - fir_process_block(f: ^Complex_FIR, inp: []complex128, out: []complex128) -> int (samples)
      Filters inp into out and returns output sample count.
  - biquad_reset(q: ^Biquad_f64)
      Zeroes z1 and z2 state registers.
  - biquad_process(q: ^Biquad_f64, x: f64) -> f64
      Processes one f64 sample through Transposed Direct Form II biquad.
  - biquad_lowpass(fs: f64 (Hz), fc: f64 (Hz), q_factor: f64) -> Biquad_f64
      Computes RBJ cookbook 2nd-order low-pass biquad coefficients.
  - biquad_highpass(fs: f64 (Hz), fc: f64 (Hz), q_factor: f64) -> Biquad_f64
      Computes RBJ cookbook 2nd-order high-pass biquad coefficients.
  - biquad_bandpass(fs: f64 (Hz), fc: f64 (Hz), q_factor: f64) -> Biquad_f64
      Computes constant-0 dB-peak-gain 2nd-order bandpass biquad coefficients.
  - biquad_notch(fs: f64 (Hz), fc: f64 (Hz), q_factor: f64) -> Biquad_f64
      Computes 2nd-order band-stop notch biquad coefficients (e.g. 50/100 Hz hum).
  - complex_resampler_init(fs_in: f64 (Hz), fs_out: f64 (Hz)) -> Complex_Resampler
      Initializes arbitrary-ratio complex cubic resampler (step = fs_in / fs_out).
  - complex_resampler_reset(r: ^Complex_Resampler)
      Clears fractional position and 4-sample history stencil.
  - complex_resampler_process_block(r: ^Complex_Resampler, inp: []complex128, out: []complex128) -> int (samples)
      Resamples complex block inp -> out at exact fs_out; returns output count.
  - real_resampler_init(fs_in: f64 (Hz), fs_out: f64 (Hz)) -> Real_Resampler
      Initializes arbitrary-ratio real cubic resampler (step = fs_in / fs_out).
  - real_resampler_reset(r: ^Real_Resampler)
      Clears fractional position and 4-sample real history stencil.
  - real_resampler_push(r: ^Real_Resampler, x: f64) -> (f64 (sample), bool (emitted))
      Pushes one real sample; emits interpolated sample when pos < 1.0.
  - ddc_init(fs_in: f64 (Hz), max_block: int (samples)) -> Channel_DDC
      Constructs full 3-stage DDC from fs_in to exact 24,000.0 Hz.
  - ddc_destroy(d: ^Channel_DDC)
      Frees FIR and scratch buffers inside Channel_DDC.
  - ddc_reconfigure_rate(d: ^Channel_DDC, new_fs_in: f64 (Hz), max_block: int)
      Rebuilds DDC decimation/resampling ratios live upon sample rate or span change.
  - ddc_set_offset(d: ^Channel_DDC, offset_hz: f64 (Hz))
      Retunes DDC NCO phase-continuously to -offset_hz without resetting filters.
  - ddc_reset(d: ^Channel_DDC)
      Flushes polyphase FIR, anti-alias FIR, and resampler state on hard hop.
  - ddc_process_block(d: ^Channel_DDC, inp: []complex128, out: []complex128) -> int (samples)
      Down-converts inp at fs_in to exact 24,000 Hz complex I/Q in out.


--------------------------------------------------------------------------------
8.4 MODULE: src/spectrum.odin -- Welch Radiometer, OS-CFAR, SK & QRSS Zoom FFT
--------------------------------------------------------------------------------

Structures:
  - Waterfall_Row: Single historical row of binned waterfall telemetry.
      timestamp_ms : i64          -- Capture timestamp (Unix ms).
      center_hz    : f64          -- RF center frequency when captured (Hz).
      span_hz      : f64          -- Displayed frequency span width (Hz).
      cols         : int          -- Number of active horizontal character columns.
      excess_z     : [512]f64     -- Per-column maximum matched Z-score (sigma).
      power_db     : [512]f64     -- Per-column peak calibrated power (dBm).
      snr_db       : [512]f64     -- Per-column matched channel SNR (dB).

  - Spectrum_Engine: Core 16384-pt wideband archaeological spectrum analyzer.
      fft_size        : int          -- FFT length N (default 16384 bins).
      sample_rate_hz  : f64          -- Working baseband sample rate fs_work (Hz).
      center_freq_hz  : f64          -- RF center frequency corresponding to bin N/2 (Hz).
      bin_hz          : f64          -- Bin spacing fs_work / N (Hz/bin).
      integration_s   : f64          -- Radiometric Welch averaging time constant (s).
      plan            : FFT_Plan     -- Precomputed radix-2 FFT plan.
      win             : Window_Data  -- 4-term Blackman-Harris window (-92 dB sidelobes).
      ring_in         : []complex128 -- 50%-overlap frame staging buffer (N samples).
      ring_fill       : int          -- Current samples buffered in ring_in.
      hop_size        : int          -- Overlap step N/2 (samples).
      fft_buf         : []complex128 -- Working complex FFT buffer (N samples).
      raw_psd         : []f64        -- Unshifted single-frame bin power (linear).
      shifted_psd     : []f64        -- DC-centered single-frame bin power (linear).
      psd_avg         : []f64        -- Long-time Welch integrated PSD (linear/bin).
      psd_sq_avg      : []f64        -- Integrated P^2 moment for Spectral Kurtosis (linear^2).
      psd_fast        : []f64        -- Fast ~120 ms EMA PSD for ON/OFF burst tracking (linear).
      psd_peak        : []f64        -- Slowly decaying peak-hold PSD (linear/bin).
      sk_map          : []f64        -- Per-bin Nita-Gary Spectral Kurtosis (1.0 = Gaussian).
      noise_floor     : []f64        -- OS-CFAR 35th-percentile local baseline (linear/bin).
      bin_z           : []f64        -- Per-bin single-cell excess Z-score (sigma).
      matched_z       : []f64        -- Best matched-bandwidth template Z-score (sigma).
      matched_snr_db  : []f64        -- Best matched-bandwidth channel SNR (dB).
      matched_bw_hz   : []f64        -- Winning matched template bandwidth (Hz).
      prefix_psd      : []f64        -- Prefix sum of psd_avg for O(N) boxcar integration.
      prefix_noise    : []f64        -- Prefix sum of noise_floor for O(N) integration.
      prefix_skdev    : []f64        -- Prefix sum of |SK - 1| deviation (dimensionless).
      coh_frames      : [][]complex128 -- Ring of 16 recent shifted complex FFTs (linear).
      coh_head        : int          -- Write index into coh_frames [0..15].
      coh_count       : int          -- Valid coherent complex frames stored (0..16).
      total_frames    : u64          -- Total processed FFT frames since last reset.
      eff_averages    : f64          -- Effective independent Welch averages M_eff.
      noise_floor_db  : f64          -- Global median noise floor (dBFS/bin).
      noise_floor_dbm : f64          -- Calibrated global median noise floor (dBm/bin).
      noise_psd_dbhz  : f64          -- Global noise spectral density (dBFS/Hz).
      dbm_offset_db   : f64          -- Additive dBFS -> dBm conversion offset (dB).
      wf_rows         : []Waterfall_Row -- Circular history buffer (160 rows).
      wf_head         : int          -- Next write row index [0..159].
      wf_count        : int          -- Number of populated waterfall rows (0..160).

  - Zoom_Engine: Narrowband 24 kS/s deep-analysis IQ ring & 1.4648 Hz QRSS FFT.
      sample_rate_hz : f64          -- Fixed 24,000.0 Hz DDC channel rate (Hz).
      iq_ring        : []complex128 -- 65536-sample (~2.73 s) circular complex IQ ring.
      iq_head        : int          -- Next write index [0..65535].
      iq_count       : int          -- Valid samples stored (0..65536).
      qrss_plan      : FFT_Plan     -- 16384-pt FFT plan (RBW = 1.46484375 Hz).
      qrss_win       : Window_Data  -- 16384-pt Blackman-Harris window.
      qrss_buf       : []complex128 -- Working 16384-sample complex FFT buffer.
      qrss_psd_avg   : []f64        -- Averaged 16384-pt ultra-narrowband PSD (linear).
      qrss_frames    : u64          -- Accumulated QRSS frames since last tune reset.
      qrss_since_fft : int          -- Samples received since last QRSS hop (4096 step).

Procedures:
  - spectrum_init(fft_size: int, sample_rate_hz: f64 (Hz), center_freq_hz: f64 (Hz),
                  integration_s: f64 (s)) -> Spectrum_Engine
      Allocates all FFT, PSD, OS-CFAR, matched-BW, coherent history, and waterfall buffers.
  - spectrum_destroy(se: ^Spectrum_Engine)
      Releases all heap arrays inside Spectrum_Engine.
  - spectrum_reset_integration(se: ^Spectrum_Engine, new_sample_rate_hz: f64 (Hz),
                               new_center_hz: f64 (Hz))
      Clears all integrators and updates bin_hz/center_freq_hz on retune or overload.
  - spectrum_freq_to_bin(se: ^Spectrum_Engine, freq_hz: f64 (Hz)) -> int (bin index)
      Converts absolute RF frequency freq_hz to clamped FFT bin index [0..fft_size-1].
  - spectrum_bin_to_freq(se: ^Spectrum_Engine, bin: int) -> f64 (Hz)
      Converts DC-centered FFT bin index to absolute RF frequency in Hz.
  - spectrum_push_samples(se: ^Spectrum_Engine, samples: []complex128) -> int (frames)
      Feeds complex baseband block into 50%-overlap staging buffer, running
      spectrum_process_frame on each hop; returns count of completed FFT frames.
  - spectrum_process_frame(se: ^Spectrum_Engine)
      Windows ring_in, executes 16384-pt FFT, stores coherent complex snapshot, and
      updates Welch psd_avg, psd_sq_avg, psd_fast, psd_peak, and M_eff.
  - spectrum_analyze(se: ^Spectrum_Engine)
      Computes per-bin Spectral Kurtosis, OS-CFAR 35th-percentile local noise floor
      (with Gamma quantile correction and 5-segment median smoothing), single-bin Z,
      and O(N) prefix-sum matched-bandwidth Z/SNR across 6 signal-width templates.
  - spectrum_push_waterfall(se: ^Spectrum_Engine, timestamp_ms: i64 (Unix ms),
                            view_start_hz: f64 (Hz), view_stop_hz: f64 (Hz), cols: int)
      Downsamples current spectrum into a new Waterfall_Row in calibrated dBm and Z.
  - zoom_init() -> Zoom_Engine
      Allocates 65536-sample 24 kS/s IQ ring and 16384-pt QRSS FFT analyzer.
  - zoom_destroy(ze: ^Zoom_Engine)
      Frees all Zoom_Engine heap allocations.
  - zoom_reset(ze: ^Zoom_Engine)
      Clears IQ ring and QRSS PSD average whenever selected channel changes.
  - zoom_push_samples(ze: ^Zoom_Engine, samples: []complex128)
      Appends 24 kS/s DDC samples into iq_ring and triggers QRSS FFT every 4096 samples.
  - zoom_compute_qrss_frame(ze: ^Zoom_Engine)
      Computes one 16384-pt 1.46484375 Hz RBW FFT and updates qrss_psd_avg EMA.
  - zoom_copy_recent_iq(ze: ^Zoom_Engine, dst: []complex128) -> int (samples)
      Copies up to len(dst) chronological most-recent 24 kS/s IQ samples into dst.
  - spectrum_seek_peak_in_span(se: ^Spectrum_Engine, cur_freq_hz: f64 (Hz), dir: int (+1/-1),
      lo_hz: f64 (Hz), hi_hz: f64 (Hz), demod: Demod_Mode, squelch_enabled: bool,
      squelch_dbm: f64 (dBm), skip_current: bool = true)
      -> (found: bool, peak_freq_hz: f64 (Hz), peak_dbm: f64 (dBm), peak_snr_db: f64 (dB), peak_z: f64 (sigma))
      Mode-matched local-Z peak-lock frequency seeker: leaves current signal lobe, finds the
      next signal in direction dir, climbs to its strongest peak with sub-bin parabolic lock.


--------------------------------------------------------------------------------
8.5 MODULE: src/stats_archaeology.odin -- Deep Statistical & Sub-Noise Features
--------------------------------------------------------------------------------

Structures:
  - Signal_Features: Complete 35-field multi-domain statistical dossier for a signal.
      f_start_hz            : f64  -- Refined lower signal band edge (Hz).
      f_stop_hz             : f64  -- Refined upper signal band edge (Hz).
      f_center_hz           : f64  -- Band midpoint frequency (Hz).
      bw_hz                 : f64  -- Occupied bandwidth f_stop_hz - f_start_hz (Hz).
      band_power_dbfs       : f64  -- Integrated total channel power (dBFS).
      band_power_dbm        : f64  -- Calibrated antenna-referenced channel power (dBm).
      peak_power_dbfs       : f64  -- Strongest single FFT bin inside band (dBFS).
      peak_power_dbm        : f64  -- Calibrated peak bin power (dBm).
      noise_floor_dbfs      : f64  -- Integrated OS-CFAR noise power in band (dBFS).
      noise_floor_dbm       : f64  -- Calibrated in-band noise floor (dBm).
      snr_db                : f64  -- True excess channel SNR (dB; negative if sub-noise).
      z_score               : f64  -- Statistical excess significance (sigma).
      carrier_peak_ratio_db : f64  -- Peak bin power minus mean channel bin power (dB).
      carrier_offset_norm   : f64  -- Normalized peak location in band [-1.0..+1.0].
      sideband_corr_signed  : f64  -- Cyclostationary conjugate coherence (>0 AM, <0 FM).
      sideband_corr_env     : f64  -- Upper/lower sideband mirror power symmetry (0..1).
      sideband_balance_db   : f64  -- 10*log10(P_upper / P_lower) sideband tilt (dB).
      spectral_tilt         : f64  -- Excess centroid + skewness index (<0 USB, >0 LSB).
      spectral_slope        : f64  -- Normalized linear regression slope of excess PSD.
      spectral_entropy      : f64  -- Normalized Shannon spectral entropy (0..1).
      spectral_flatness     : f64  -- Wiener spectral flatness measure SFM (0..1).
      sk_mean               : f64  -- Mean Nita-Gary Spectral Kurtosis across band (~1=noise).
      sk_center             : f64  -- Spectral Kurtosis at carrier/center bin (<0.7=steady).
      sk_max                : f64  -- Maximum SK inside band (>1.3=syllabic/keyed).
      iq_excess_kurtosis    : f64  -- Complex IQ excess kurtosis (-1=FM/CW, 0=Gauss, >0=SSB).
      mme_eigen_ratio       : f64  -- 8x8 Hermitian covariance lambda_max/lambda_min (>=1).
      cepstrum_peak         : f64  -- Vocal harmonic power cepstrum peak ratio (dimensionless).
      pitch_f0_hz           : f64  -- Estimated human vocal pitch F0 (Hz; 0 if none).
      ctcss_hz              : f64  -- Detected EIA/TIA CTCSS tone frequency (Hz; 0 if none).
      ctcss_snr_db          : f64  -- Detected CTCSS tone SNR above sub-audible noise (dB).
      twin_peak_sep_hz      : f64  -- Dual FSK mark/space peak separation for RTTY (Hz).
      twin_peak_score       : f64  -- RTTY dual-tone confidence score (0..1).
      ft8_comb_score        : f64  -- FT8 6.25 Hz 8-FSK comb + 15 s UTC slot score (0..1).
      wspr_score            : f64  -- WSPR 1.46484375 Hz 4-FSK ultra-narrow score (0..1).
      cw_keying_score       : f64  -- Bimodal Morse ON/OFF keying regularity score (0..1).
      cw_est_wpm            : f64  -- Estimated Morse code speed (WPM).
      duty_cycle_pct        : f64  -- Observed macro ON activity percentage (0..100 %).
      c20_norm              : f64  -- Frequency-offset-immune |C20|/C21 non-circularity (0..1.5).
      c40_norm              : f64  -- Frequency-offset-immune |C40|/C21^2 4th-order cumulant (0..2.0).
      sq_carrier_snr_db     : f64  -- Local-CFAR |FFT(z^2)| squared-carrier peak SNR (dB).
      quad_carrier_snr_db   : f64  -- Local-CFAR |FFT(z^4)| 4th-power spectral peak SNR (dB).
      amp_cv                : f64  -- Envelope std/mean coefficient of variation (linear).
      ask_bimodality        : f64  -- Bimodal low/high ASK/OOK envelope depth score (0..1).
      apsk_ring_score       : f64  -- DVB-S2 concentric dual-ring radial histogram score (0..1).
      pm_slope_ratio        : f64  -- FM-discriminator PSD ratio [1.3..3 kHz]/[0.25..1.05 kHz].
      fsk_bimodality        : f64  -- Bimodal instantaneous-frequency histogram depth (0..1).
      freq_jerk_ratio       : f64  -- 3-tap smoothed p99/p50 |d(inst_f)/dt| step jerk ratio.
      gfsk_compactness      : f64  -- Gaussian PSD spectral compactness index (0..1).
      ofdm_cp_peak          : f64  -- OFDM Cyclic-Prefix autocorrelation peak/median (1.0..5.5 ms).
      dsss_pn_score         : f64  -- Wideband DSSS PN-spread + z^2 code-stripping score (0..1).
      fhss_hop_score        : f64  -- 2D STFT sparse frequency-hop jump & SK score (0..1).
      has_deep_iq           : bool -- True once enriched with wideband or 24 kS/s IQ data.

Procedures:
  - extract_spectral_features(se: ^Spectrum_Engine, bin_start: int, bin_stop: int,
                              duty_pct: f64 (%)) -> Signal_Features
      Computes all wideband spectral features (power in dBFS & dBm, SNR, Z, SK,
      carrier ratio, scale-invariant cyclostationary conjugate sideband correlation,
      vocal tilt/skewness, entropy, flatness, RTTY twin-peak) for [bin_start..bin_stop].
  - enrich_with_zoom_iq(f: ^Signal_Features, ze: ^Zoom_Engine)
      Enriches f using 24 kS/s DDC IQ & 1.4648 Hz QRSS FFT: computes iq_excess_kurtosis,
      8x8 MME eigenvalue ratio, vocal cepstrum F0, 38-tone Goertzel CTCSS, QRSS carrier
      refinement, scale-invariant FT8 6.25 Hz comb, WSPR 1.4648 Hz comb, CW keying WPM,
      and calls compute_extended_iq_features().
  - compute_mme_eigenvalue_ratio(iq: []complex128) -> f64 (ratio >= 1.0)
      Forms 8x8 Hermitian Toeplitz lag covariance R = B + j*C, expands to 16x16 real
      symmetric [[B, -C], [C, B]], and computes lambda_max/lambda_min via cyclic Jacobi.
  - compute_vocal_cepstrum(iq: []complex128, f: ^Signal_Features)
      Demodulates SSB/AM audio at 8 kS/s, computes 1024-pt real power cepstrum, and
      populates f.cepstrum_peak and f.pitch_f0_hz in the human [85..300 Hz] range.
  - compute_cw_keying_metrics(iq: []complex128, f: ^Signal_Features)
      Extracts narrowband envelope at 24 kS/s, computes bimodal ON/OFF transition
      statistics, and populates f.cw_keying_score and f.cw_est_wpm.
  - compute_extended_iq_features(iq: []complex128, fs_iq: f64 (Hz), f: ^Signal_Features)
      Computes local-CFAR |FFT(z^2)| & C20, local-CFAR |FFT(z^4)| & C40, ASK/APSK
      radial amplitude histogram, PM +6 dB/oct discriminator slope, FSK vs GFSK
      bimodality/jerk/compactness, OFDM CP autocorrelation, DSSS PN score, and 2D STFT FHSS.
  - analyze_wideband_iq_for_signal(wb_iq: []complex128, fs_wb: f64 (Hz),
                                   center_wb_hz: f64 (Hz), f: ^Signal_Features)
      100% thread-safe wideband IQ channelizer (NCO + drift-free polyphase FIR + smooth
      raised-cosine frequency taper) + full deep IQ feature extractor executed in parallel
      across all CPU cores (e.g. 24 threads) for EVERY detected signal in the IQ buffer.


--------------------------------------------------------------------------------
8.6 MODULE: src/classifier.odin -- Blind Modulation Classifier & Recommendations
--------------------------------------------------------------------------------

Structures:
  - Classification_Result: Output of blind statistical modulation identification.
      mod        : Modulation_Type -- Winning modulation class (25 total classes).
      confidence : f64             -- Normalized classification confidence (0..100 %).
      reason     : string          -- Short plain-ASCII technical explanation string.

Procedures:
  - classify_signal(f: ^Signal_Features) -> Classification_Result
      Evaluates all 25 modulation hypotheses (existing 15 modes + PM, FSK, ASK, APSK,
      BPSK, GFSK, OFDM, DSSS, FHSS, QAM) against all 49 statistical features in f.
  - recommended_demod_for_mod(m: Modulation_Type) -> Demod_Mode
      Maps classified modulation m to its optimal live audio demodulator (covering all
      existing modes + all 10 extended modes PM..QAM).
  - format_feature_summary(f: ^Signal_Features, buf: []u8) -> string
      Formats compact plain-ASCII dossier string (dBm, SNR, Z, SK, MME, C_sb, Tilt,
      K_iq, Sq/Q4/Ring/FSKb/PMs/CP/Hop, F0, CTCSS, WPM) into caller-supplied slice buf.


--------------------------------------------------------------------------------
8.7 MODULE: src/tracker.odin -- Signal Discovery, Edge Refinement & ON/OFF Timeline
--------------------------------------------------------------------------------

Enumerations:
  - Signal_Event_Kind:
      New_Signal    -- Newly discovered signal track added to table.
      Key_On        -- Existing track transitioned OFF -> ON (burst started).
      Key_Off       -- Existing track transitioned ON -> OFF (burst completed).
      Class_Changed -- Track's classified Modulation_Type changed (e.g. after zoom IQ).

Structures:
  - Signal_Track: Persistent tracked radio emitter with ms-granularity ON/OFF history.
      id               : int             -- Monotonic unique track identifier (>= 1).
      valid            : bool            -- Slot active flag inside tracker.tracks[].
      f_start_hz       : f64             -- Lower frequency boundary (Hz).
      f_stop_hz        : f64             -- Upper frequency boundary (Hz).
      f_center_hz      : f64             -- Track center frequency (Hz).
      bw_hz            : f64             -- Track occupied bandwidth (Hz).
      mod              : Modulation_Type -- Current classified modulation.
      confidence       : f64             -- Classification confidence (0..100 %).
      reason           : string          -- Classifier technical justification.
      cb_channel       : int             -- Portugal CB channel (1..40, or 0 if non-CB).
      features         : Signal_Features -- Full 35-metric statistical dossier.
      is_on            : bool            -- Current instantaneous ON/OFF keying state.
      first_seen_ms    : i64             -- First discovery timestamp (Unix ms).
      last_seen_ms     : i64             -- Most recent confirmed detection (Unix ms).
      last_change_ms   : i64             -- Timestamp of last ON/OFF transition (Unix ms).
      last_update_ms   : i64             -- Last fast-activity poll timestamp (Unix ms).
      total_on_ms      : i64             -- Cumulative active ON duration (ms).
      total_obs_ms     : i64             -- Cumulative observation duration (ms).
      last_burst_ms    : i64             -- Duration of most recent completed ON burst (ms).
      last_pause_ms    : i64             -- Duration of most recent completed OFF pause (ms).
      transition_count : int             -- Count of ON<->OFF transitions observed.
      missed_scans     : int             -- Consecutive scans without energy (for aging).
      timeline         : [32]bool        -- Circular ON/OFF history sparkline slots.
      timeline_head    : int             -- Next write cursor in timeline [0..31].
      timeline_count   : int             -- Populated timeline samples (0..32).

  - Signal_Event: Discrete logging event emitted on discovery, keying, or re-classification.
      kind         : Signal_Event_Kind -- Event category.
      timestamp_ms : i64               -- Event timestamp (Unix ms).
      track_id     : int               -- Associated Signal_Track.id.
      duration_ms  : i64               -- Completed burst or pause duration (ms).
      old_mod      : Modulation_Type   -- Previous modulation (for Class_Changed).
      track_copy   : Signal_Track      -- Snapshot copy of track at event time.

  - Signal_Tracker: Multi-target signal registry, 24-core parallel IQ pool & event queue.
      tracks         : [48]Signal_Track     -- Fixed-capacity active signal table.
      track_count    : int                  -- Number of currently valid tracks (0..48).
      next_id        : int                  -- Next monotonic track ID to assign.
      selected_id    : int                  -- Currently audio-monitored track ID (0 = none).
      detect_z_min   : f64                  -- Discovery Z-score threshold (sigma, default 4.6).
      fast_on_z      : f64                  -- Fast ~120 ms ON/OFF activity threshold (sigma).
      events         : [dynamic]Signal_Event -- Pending events drained by logger each tick.
      pool           : ^thread.Pool         -- Heap-allocated persistent multi-core worker pool.
      worker_threads : int                  -- Active worker thread count (e.g. 24 on Core Ultra 9 285K).

  - Parallel_IQ_Job: Per-candidate work descriptor dispatched to Signal_Tracker.pool.
      wb_iq        : []complex128    -- Read-only rolling wideband IQ buffer snapshot.
      fs_wb        : f64             -- Wideband IQ sample rate (Hz).
      center_wb_hz : f64             -- Wideband IQ center frequency (Hz).
      feats        : ^Signal_Features -- Output feature dossier mutated exclusively by this worker.
      done_wg      : ^sync.Wait_Group -- Synchronization barrier joined before Stage C classification.

Procedures:
  - tracker_init() -> Signal_Tracker
      Initializes empty signal table, default thresholds (4.6 sigma), and event array.
  - tracker_init_pool(tr: ^Signal_Tracker, requested_threads: int = 0)
      Allocates & starts persistent thread.Pool using all logical CPU cores (requested_threads <= 0)
      via os.get_processor_core_count(), or clamps to [1..64] when explicitly specified.
  - tracker_destroy(tr: ^Signal_Tracker)
      Cleanly finishes/destroys persistent thread.Pool, frees pool heap pointer & events array.
  - tracker_clear(tr: ^Signal_Tracker)
      Resets all tracks and clears selected_id/events on band change.
  - tracker_update_fast_activity(tr: ^Signal_Tracker, se: ^Spectrum_Engine, now_ms: i64 (Unix ms))
      Polls se.psd_fast (~120 ms) across every active track to detect millisecond-level
      Key_On / Key_Off transitions, updating burst/pause durations and sparkline.
  - tracker_scan_spectrum(tr: ^Signal_Tracker, se: ^Spectrum_Engine, ze: ^Zoom_Engine,
                          scan_start_hz: f64 (Hz), scan_stop_hz: f64 (Hz), now_ms: i64 (Unix ms),
                          wb_iq: []complex128 = nil, fs_wb: f64 = 0.0, center_wb_hz: f64 = 0.0)
      Runs greedy peak discovery with CLEAN iterative spectral peeling, refines edges
      (including FHSS multi-hop SK comb bridging & 2-FSK/GFSK twin-lobe bridging),
      fans out analyze_wideband_iq_for_signal() in PARALLEL across all CPU cores for EVERY
      detected signal, enriches selected track with Zoom_Engine IQ, classifies & merges tracks.
  - refine_signal_edges(se: ^Spectrum_Engine, peak_bin: int, half_est: int,
                        b_lo: int, b_hi: int) -> (int (b_start), int (b_stop))
      Walks outward from strongest local anchor bin using noise-calibrated excess thresholds,
      bridges FHSS multi-hop SK combs and 2-FSK/GFSK twin lobes, and checks AM/FM sidebands.
  - tracker_get_sorted_indices(tr: ^Signal_Tracker, mode: Sort_Mode, out_indices: []int) -> int (count)
      Fills out_indices with active track slot indices sorted according to mode.
  - track_comes_before(a: ^Signal_Track, b: ^Signal_Track, mode: Sort_Mode) -> bool
      Comparator predicate implementing By_Frequency, By_Power_SNR, and By_Modulation.
  - tracker_find_selected(tr: ^Signal_Tracker) -> ^Signal_Track
      Returns pointer to the track matching tr.selected_id, or nil if none.
  - tracker_step_selection(tr: ^Signal_Tracker, mode: Sort_Mode, delta: int (+1/-1)) -> ^Signal_Track
      Cycles selection forward/backward through sorted tracks for audio auditioning.
  - tracker_format_timeline(tk: ^Signal_Track, dst: []u8, width: int (chars)) -> string
      Renders tk.timeline circular ON/OFF history as ASCII '#' (ON) / '.' (OFF) sparkline.


--------------------------------------------------------------------------------
8.8 MODULE: src/cb_portugal.odin -- Dedicated Portugal/CEPT 40-Channel CB Band
--------------------------------------------------------------------------------

Structures:
  - CB_Channel_Info: Static CEPT/Portugal 27 MHz Citizen Band channel definition.
      number  : int    -- CEPT channel number (1..40).
      freq_hz : f64    -- Official channel carrier frequency (Hz, 26.965..27.405 MHz).
      tag     : string -- Common Portugal/CEPT operating note (e.g. "Ch9 EMERG", "Ch19 TRK").

  - CB_Channel_Metrics: Live radiometric measurement for one CB channel.
      channel     : int  -- CEPT channel number (1..40).
      freq_hz     : f64  -- Nominal channel center frequency (Hz).
      power_dbfs  : f64  -- Integrated 6 kHz channel power (dBFS).
      power_dbm   : f64  -- Calibrated antenna-referenced channel power (dBm).
      snr_db      : f64  -- True excess channel SNR (dB; negative if sub-noise).
      z_score     : f64  -- Radiometric excess significance (sigma).
      sub_noise   : bool -- True if Z >= 3.8 sigma while SNR < 0 dB (sub-noise signal!).
      above_noise : bool -- True if Z >= 3.8 sigma and SNR >= 0 dB.

Procedures:
  - cb_portugal_find_channel(freq_hz: f64 (Hz)) -> int (1..40, or 0)
      Matches freq_hz within +/-4.5 kHz of any official CEPT/Portugal CB channel
      (accounting for standard 10 kHz RC skips at 26.995, 27.045, 27.095, 27.145, 27.195 MHz).
  - cb_portugal_channel_info(channel: int (1..40)) -> (CB_Channel_Info, bool (valid))
      Returns static channel metadata for Portugal CB channel 1..40.
  - cb_portugal_measure_all(se: ^Spectrum_Engine, out_metrics: ^[40]CB_Channel_Metrics)
      Integrates Spectrum_Engine psd_avg and noise_floor across every Portugal CB channel
      in parallel, populating power_dbfs, power_dbm, snr_db, z_score, and sub_noise flags.


--------------------------------------------------------------------------------
8.9 MODULE: src/demodulator.odin -- Multi-Mode AM/Sync-AM/FM/WBFM/SSB/CW Engine
--------------------------------------------------------------------------------

Structures:
  - Demodulator: Complete multi-mode coherent & wideband stereo demodulation engine.
      sample_rate_hz    : f64            -- Nominal narrowband rate (24,000.0 Hz).
      fir_am            : Complex_FIR    -- Default +/-4500 Hz AM IF filter (24 kS/s).
      fir_fm            : Complex_FIR    -- Default +/-6250 Hz NBFM IF filter (24 kS/s).
      fir_ssb           : Complex_FIR    -- Default +/-1200 Hz Weaver SSB LPF (24 kS/s).
      fir_cw            : Complex_FIR    -- Default +/-220 Hz narrow CW filter (24 kS/s).
      nco_ssb_down      : Complex_NCO    -- Weaver down-shift oscillator (+/-1500 Hz).
      nco_ssb_up        : Complex_NCO    -- Weaver up-shift oscillator (+1500 Hz).
      nco_cw_bfo        : Complex_NCO    -- CW BFO audio pitch oscillator (+700 Hz).
      pll_phase         : f64            -- Sync-AM carrier PLL instantaneous phase (rad).
      pll_freq          : f64            -- Sync-AM carrier PLL frequency offset (rad/sample).
      pll_alpha         : f64            -- Sync-AM PLL proportional gain (dimensionless).
      pll_beta          : f64            -- Sync-AM PLL integral gain (dimensionless).
      pll_locked_avg    : f64            -- Smoothed Sync-AM carrier lock indicator (0..1).
      fm_prev           : complex128     -- Previous complex sample for NBFM atan2 discriminator.
      fm_deemph         : f64            -- NBFM 1st-order de-emphasis filter state (linear).
      fm_deemph_a       : f64            -- NBFM 50 us de-emphasis pole coefficient.
      audio_dc          : f64            -- Post-demod audio DC-blocking tracker (linear).
      agc_env           : f64            -- Audio voice AGC envelope tracker (linear).
      agc_gain          : f64            -- Current audio AGC gain multiplier (linear).
      audio_rms_dbfs    : f64            -- Live output RMS audio level for UI bar (dBFS).
      audio_lpf         : Biquad_f64     -- Post-demod smoothing low-pass biquad (4.2 kHz).
      squelch_enabled   : bool           -- Enable calibrated RF power squelch gate.
      squelch_dbm       : f64            -- Squelch open threshold (dBm).
      squelch_rf_dbm    : f64            -- Live filtered in-channel RF power (dBm).
      squelch_open      : bool           -- Current squelch hysteresis latch state.
      squelch_gate      : f64            -- Smooth attack/release gain gate (0.0..1.0).
      squelch_hang_cnt  : int            -- Remaining 220 ms syllable hang counter (samples).
      dbm_offset_db     : f64            -- Synced dBFS -> dBm offset from Spectrum_Engine (dB).
      trans_blank_left  : int            -- Anti-pop transient blank counter (~6 ms @ 24 kS/s).
      trans_fade_pos    : int            -- Raised-cosine fade-in sample cursor (samples).
      trans_fade_len    : int            -- Raised-cosine fade-in duration (~12 ms @ 24 kS/s).
      custom_enabled    : bool           -- True when per-band Custom Filter is active.
      custom_bw_hz      : f64            -- Active Custom Filter total passband width (Hz).
      custom_taps       : int            -- Active Custom Filter FIR tap count.
      fir_custom_bb     : Complex_FIR    -- 24 kS/s centered complex FIR for custom BW.
      fir_custom_wbfm   : Complex_FIR    -- ~240 kS/s centered complex FIR for custom WBFM BW.
      nco_custom_ssb_dn : Complex_NCO    -- Custom-bandwidth Weaver down-shift NCO.
      nco_custom_ssb_up : Complex_NCO    -- Custom-bandwidth Weaver up-shift NCO.
      wbfm_nco          : Complex_NCO    -- Wideband FM tuning offset mixer (-wbfm_offset_hz).
      wbfm_cic          : CIC3_Decimator -- Polyphase FIR reducing fs_work -> ~240 kS/s.
      wbfm_fs_in        : f64            -- Input working sample rate into WBFM path (Hz).
      wbfm_mid_rate     : f64            -- Intermediate MPX sample rate (~240,000 Hz).
      wbfm_offset_hz    : f64            -- Tuned station offset from SDR center (Hz).
      wbfm_prev         : complex128     -- Previous complex sample for WBFM discriminator.
      wbfm_dc           : f64            -- MPX DC offset remover state (linear).
      wbfm_deemph       : f64            -- Legacy mono de-emphasis state (linear).
      wbfm_deemph_a     : f64            -- WBFM 50 us EU de-emphasis coefficient.
      wbfm_audio_lpf    : Biquad_f64     -- Auxiliary WBFM audio low-pass filter.
      wbfm_resamp       : Real_Resampler -- Left channel MPX -> exact 24,000 Hz resampler.
      wbfm_resamp_r     : Real_Resampler -- Right channel MPX -> exact 24,000 Hz resampler.
      fm_mpx            : FM_Stereo_RDS_Decoder -- 19 kHz PLL Stereo + 57 kHz RDS engine.
      wbfm_scratch_a    : []complex128   -- Scratch heap buffer after wbfm_nco mix.
      wbfm_scratch_b    : []complex128   -- Scratch heap buffer after wbfm_cic decimation.

Procedures:
  - demod_init() -> Demodulator
      Allocates all mode FIRs, Weaver NCOs, Sync-AM PLL, WBFM Stereo/RDS decoder,
      and scratch buffers with default parameters.
  - demod_destroy(d: ^Demodulator)
      Frees all FIRs and WBFM scratch buffers inside Demodulator.
  - demod_reset(d: ^Demodulator)
      Resets all filter delay lines, PLLs, FM discriminators, RDS decoder, and AGC.
  - demod_set_custom_filter(d: ^Demodulator, enabled: bool, bw_hz: f64 (Hz))
      Rebuilds centered complex FIRs (24 kS/s and WBFM MPX rate) and Weaver SSB NCOs
      for the chosen passband width bw_hz (or restores defaults when disabled).
  - demod_set_wbfm_params(d: ^Demodulator, fs_work: f64 (Hz), offset_hz: f64 (Hz))
      Configures WBFM NCO (phase-continuously), polyphase decimation to ~240 kS/s,
      MPX Stereo/RDS sample rate, and stereo 24 kS/s fractional resamplers.
  - demod_process_wbfm_stereo_block(d: ^Demodulator, iq_work: []complex128,
      left_out: []f64, right_out: []f64, want_stereo: bool) -> int (stereo frames @ 24 kHz)
      Demodulates wideband broadcast FM from iq_work into true Stereo (want_stereo=true)
      or Mono (want_stereo=false) 24 kS/s audio while running live 57 kHz RDS decoding
      and stereo-linked AGC + RF squelch.
  - demod_process_wbfm_block(d: ^Demodulator, iq_work: []complex128, audio_out: []f64) -> int
      Mono wrapper around demod_process_wbfm_stereo_block(want_stereo = false).
  - demod_process_block(d: ^Demodulator, mode: Demod_Mode, iq_in: []complex128,
                        audio_out: []f64) -> int (samples @ 24 kHz)
      Demodulates 24 kS/s channel I/Q using AM, Sync_AM, FM, USB, LSB, or CW, applies
      custom filter if enabled, and runs audio AGC + calibrated RF power squelch.
  - demod_trigger_tune_fade(d: ^Demodulator)
      Zeroes FM discriminator history, caps quiet-channel AGC gain, and arms 6 ms blank +
      12 ms raised-cosine fade-in to suppress tuning/demodulation pops and booms.
  - demod_apply_stereo_agc_and_squelch(d: ^Demodulator, left: []f64, right: []f64,
                                       avg_rf_pwr: f64 (linear))
      Applies stereo-linked AGC gain (preserving exact L/R imaging) and smooth 2 dB
      hysteresis RF power squelch gate in -dBm to paired L/R blocks.
  - demod_apply_audio_agc_and_squelch(d: ^Demodulator, samples: []f64,
                                      avg_rf_pwr: f64 (linear))
      Mono AGC normalizer + calibrated RF power squelch gate for narrowband modes.


--------------------------------------------------------------------------------
8.10 MODULE: src/decoders.odin -- FM Stereo, IEC 62106 RDS, CW Morse & Final BPF
--------------------------------------------------------------------------------

Structures:
  - RDS_State: Live decoded IEC 62106 / EN 50067 broadcast station metadata.
      valid       : bool    -- True once valid PI / synchronized blocks have been decoded.
      synced      : bool    -- True while 26-bit block framing is locked to A->B->C->D.
      pi_code     : u16     -- 16-bit Program Identification hex code (e.g. 0x8203).
      pty         : u8      -- 5-bit European Program Type index (0..31).
      tp          : bool    -- Traffic Program broadcast flag.
      ta          : bool    -- Traffic Announcement currently active flag.
      music_flag  : bool    -- True = Music, False = Speech.
      stereo_flag : bool    -- Dynamic PTY/DI stereo transmission indicator.
      ps_chars    : [8]u8   -- 8-character Program Service station name (ASCII).
      ps_mask     : u8      -- 4-bit segment reception mask (0x0F = complete PS name).
      rt_chars    : [64]u8  -- 64-character scrolling RadioText message (ASCII).
      rt_ab_flag  : u8      -- RadioText A/B message-change toggle bit (0 or 1).
      rt_len      : int     -- Active trimmed RadioText length (0..64 chars).
      af_list_mhz : [8]f64  -- Up to 8 Alternative Frequencies (MHz, 87.6..107.9).
      af_count    : int     -- Number of valid AF entries stored (0..8).
      good_blocks : u64     -- Cumulative CRC-verified 26-bit RDS blocks decoded.
      good_groups : u64     -- Cumulative complete 104-bit RDS groups decoded.

  - FM_Stereo_RDS_Decoder: Complete MPX 19 kHz Pilot PLL, 38 kHz Stereo & 57 kHz RDS.
      fs_mpx           : f64        -- Input FM discriminator MPX rate (Hz, ~240 kHz).
      pilot_bpf1..2    : Biquad_f64 -- Cascaded 4th-order Q=35 19 kHz pilot bandpass.
      pilot_phase      : f64        -- 19 kHz PLL phase estimate (rad).
      pilot_freq       : f64        -- 19 kHz PLL tracked frequency (rad/sample).
      pilot_nom_freq   : f64        -- Nominal 2*pi*19000/fs_mpx (rad/sample).
      pilot_alpha      : f64        -- Pilot PLL proportional loop gain (dimensionless).
      pilot_beta       : f64        -- Pilot PLL integral loop gain (dimensionless).
      pilot_i_avg      : f64        -- Coherent in-phase 19 kHz amplitude EMA (linear).
      pilot_pwr_avg    : f64        -- Total 19 kHz band power EMA (linear^2).
      pilot_locked     : bool       -- True when coherent pilot SNR exceeds lock threshold.
      stereo_blend     : f64        -- Smooth mono-to-stereo separation factor (0.0..1.0).
      sum_lpf1..2      : Biquad_f64 -- 4th-order 15 kHz LPF on mono (L+R) audio.
      diff_lpf1..2     : Biquad_f64 -- 4th-order 15 kHz LPF on demodulated 38 kHz (L-R).
      deemph_l, _r     : f64        -- Left & Right 50 us EU de-emphasis states (linear).
      deemph_a         : f64        -- 1st-order 50 us de-emphasis coefficient.
      rds_lpf_i1..q2   : Biquad_f64 -- 4th-order 2.4 kHz baseband I/Q LPFs for 57 kHz RDS.
      rds_free_phase   : f64        -- Fallback 57 kHz NCO for mono stations with RDS (rad).
      rds_costas_ph    : f64        -- Fine 2nd-order BPSK Costas carrier trim (rad).
      rds_costas_frq   : f64        -- Fine BPSK Costas frequency trim (rad/sample).
      rds_decim_cnt    : int        -- Decimation counter from fs_mpx -> ~20 kS/s.
      rds_decim_r      : int        -- Integer decimation ratio for RDS clock recovery.
      rds_sym_phase    : f64        -- Fractional 1187.5 Hz symbol phase in [0..1).
      rds_sym_inc      : f64        -- Per-sample phase step at decimated RDS rate.
      rds_hist         : [32]f64    -- Circular sliding baseband buffer for Manchester MF.
      rds_hist_pos     : int        -- Current write index in rds_hist [0..31].
      rds_sym_len_n    : int        -- Integer samples per 1187.5 Hz RDS symbol (~16..20).
      rds_mf_prev, _2  : f64        -- Previous 2 matched-filter outputs for early-late lock.
      rds_prev_raw_bit : u8         -- Previous raw Manchester bit for differential XOR.
      rds_reg          : u32        -- 26-bit sliding codeword shift register.
      rds_bits_seen    : int        -- Count of bits shifted into rds_reg.
      rds_expect_blk   : int        -- Expected block index in synchronized group (0..3).
      rds_bit_in_blk   : int        -- Bit counter inside current 26-bit block (0..26).
      rds_bad_blks     : int        -- Consecutive CRC failures before dropping sync.
      rds_grp_data     : [4]u16     -- 16-bit payloads for blocks A, B, C, D.
      rds_grp_ok       : [4]bool    -- Per-block CRC validity flags in current group.
      rds              : RDS_State  -- Decoded broadcast station metadata.

  - Morse_Entry: Static ITU Morse code dictionary item.
      code : string -- Dot/dash pattern (e.g. ".-", "-.-.").
      ch   : u8     -- Decoded uppercase ASCII character ('A'..'Z', '0'..'9', punct).

  - Morse_Decoder: Real-time adaptive CW Morse code decoder (5..48 WPM).
      fs_hz       : f64        -- Input audio sample rate (24,000.0 Hz).
      bfo_phase   : f64        -- Coherent 700 Hz quadrature detector phase (rad).
      bfo_inc     : f64        -- 2*pi*700/fs_hz phase increment (rad/sample).
      env_lpf_i   : Biquad_f64 -- 95 Hz quadrature I envelope LPF.
      env_lpf_q   : Biquad_f64 -- 95 Hz quadrature Q envelope LPF.
      env_peak    : f64        -- Adaptive tone-ON envelope peak tracker (linear).
      env_floor   : f64        -- Adaptive tone-OFF noise floor tracker (linear).
      tone_on     : bool       -- Current hysteresis-sliced keying state.
      state_ms    : f64        -- Elapsed time in current ON or OFF state (ms).
      dit_ms      : f64        -- Adaptive dit duration (ms; 1200 / WPM).
      est_wpm     : f64        -- Estimated CW sending speed (Words Per Minute).
      word_spaced : bool       -- Prevents emitting duplicate inter-word spaces.
      sym_buf     : [8]u8      -- Current character's '.'/'-' element buffer.
      sym_len     : int        -- Elements currently accumulated in sym_buf (0..8).
      tape        : [256]u8    -- Rolling decoded plain-ASCII text tape.
      tape_len    : int        -- Valid decoded characters in tape (0..256).

  - Audio_Final_BPF: Final-stage stereo 4th-order Butterworth audio bandpass filter.
      fs_hz      : f64        -- Audio sample rate (24,000.0 Hz).
      enabled    : bool       -- True when filter is active; false = bit-exact bypass.
      freq_start : f64        -- Lower -3 dB high-pass cutoff (Hz, 20..11400).
      freq_end   : f64        -- Upper -3 dB low-pass cutoff (Hz, 100..11800).
      hpf_l1..l2 : Biquad_f64 -- Left-channel 4th-order Butterworth HPF (Q=0.5412, 1.3066).
      lpf_l1..l2 : Biquad_f64 -- Left-channel 4th-order Butterworth LPF (Q=0.5412, 1.3066).
      hpf_r1..r2 : Biquad_f64 -- Right-channel 4th-order Butterworth HPF.
      lpf_r1..r2 : Biquad_f64 -- Right-channel 4th-order Butterworth LPF.

Procedures:
  - fm_stereo_rds_init(fs_mpx: f64 (Hz)) -> FM_Stereo_RDS_Decoder
      Constructs and configures the FM Stereo & RDS decoder for MPX rate fs_mpx.
  - fm_stereo_rds_configure(d: ^FM_Stereo_RDS_Decoder, fs_mpx: f64 (Hz))
      Recomputes 19 kHz pilot BPF/PLL, 15 kHz audio LPFs, 50 us de-emphasis, 2.4 kHz
      RDS LPFs, decimation factor, and 1187.5 Hz symbol length for fs_mpx.
  - fm_stereo_rds_reset(d: ^FM_Stereo_RDS_Decoder)
      Resets pilot PLL, Costas loop, Manchester shift register, and decoded RDS_State.
  - rds_compute_syndrome(block26: u32) -> u16 (10-bit CRC remainder)
      Computes exact IEC 62106 CRC-10 remainder of 26-bit codeword modulo g(x)=0x5B9.
  - rds_encode_block(data16: u16, offset_word: u16) -> u32 (26-bit codeword)
      Encodes a 16-bit payload with CRC-10 checkword XORed with offset_word (used by tests).
  - rds_add_af_code(rds: ^RDS_State, code: u8 (1..204))
      Converts IEC 62106 AF byte (87.5 + 0.1*code MHz) and appends unique entry to af_list_mhz.
  - rds_sanitize_char(c: u8) -> u8 (printable ASCII)
      Maps RDS character byte into clean printable 7-bit ASCII [32..126].
  - rds_process_group(d: ^FM_Stereo_RDS_Decoder)
      Decodes completed 4-block group (0A/0B PS+AF+TP/TA+Stereo, 2A/2B RadioText) into d.rds.
  - rds_push_bit(d: ^FM_Stereo_RDS_Decoder, bit: u8 (0/1))
      Shifts bit into 26-bit register, acquires/tracks A->B->C->D offset remainders
      (0x0FC, 0x198, 0x168, 0x350, 0x1B4), and dispatches completed groups.
  - fm_stereo_rds_process_sample(d: ^FM_Stereo_RDS_Decoder, mpx: f64 (linear),
      want_stereo: bool) -> (left: f64 (linear), right: f64 (linear))
      Processes one MPX sample through 19 kHz Pilot PLL, 38 kHz L-R stereo matrix,
      50 us de-emphasis, and 57 kHz RDS Costas + Manchester clock/CRC pipeline.
  - rds_format_banner(d: ^FM_Stereo_RDS_Decoder, buf: []u8) -> string
      Formats single-line live FM MPX/RDS status string (STEREO/MONO, PI, PS, PTY,
      TP/TA, AF list, RadioText) into buf for the terminal UI.
  - morse_decoder_init(fs_hz: f64 = 24000 (Hz), bfo_hz: f64 = 700 (Hz)) -> Morse_Decoder
      Initializes coherent 700 Hz CW Morse decoder at 18 WPM initial dit estimate.
  - morse_decoder_reset(m: ^Morse_Decoder)
      Resets envelope trackers, timing state, and symbol buffer (preserves tape).
  - morse_decoder_clear_tape(m: ^Morse_Decoder)
      Clears rolling decoded text tape and current partial symbol (hotkey 'z').
  - morse_lookup(sym: string) -> u8 (ASCII char, or '?' if unknown)
      Looks up ITU dot/dash string in 50-entry table (A-Z, 0-9, punctuation, prosigns).
  - morse_append_char(m: ^Morse_Decoder, ch: u8)
      Appends decoded character to rolling 256-byte tape, scrolling left when full.
  - morse_flush_symbol(m: ^Morse_Decoder)
      Translates sym_buf via morse_lookup, appends character to tape, clears sym_buf.
  - morse_decoder_process_block(m: ^Morse_Decoder, audio: []f64 (24 kHz linear))
      Runs quadrature 700 Hz envelope detection, hysteresis slicing, adaptive dit/WPM
      tracking, and inter-character/inter-word spacing across an audio block.
  - morse_decoder_tail_text(m: ^Morse_Decoder, max_chars: int) -> string
      Returns rightmost up to max_chars characters of decoded tape for bottom UI line.
  - audio_final_bpf_init(fs_hz: f64 = 24000, enabled: bool = false,
      f_start: f64 = 250 (Hz), f_end: f64 = 3200 (Hz)) -> Audio_Final_BPF
      Initializes stereo 4th-order Butterworth final-stage audio bandpass filter.
  - biquad_copy_coeffs(dst: ^Biquad_f64, src: Biquad_f64)
      Copies only filter coefficients (b0..a2), preserving z1/z2 for glitch-free tuning.
  - audio_final_bpf_update_coeffs(f: ^Audio_Final_BPF)
      Recomputes 4th-order Butterworth HPF (freq_start) and LPF (freq_end) coefficients
      glitch-free for both Left and Right channels.
  - audio_final_bpf_set(f: ^Audio_Final_BPF, enabled: bool, f_start: f64 (Hz), f_end: f64 (Hz))
      Clamps f_start in [20..11400 Hz] and f_end >= f_start + 50 Hz (<= 11800 Hz),
      sets enabled flag, and updates coefficients immediately.
  - audio_final_bpf_reset(f: ^Audio_Final_BPF)
      Zeroes all 8 biquad delay registers (L/R HPF & LPF).
  - audio_final_bpf_process_stereo(f: ^Audio_Final_BPF, left: []f64, right: []f64)
      Filters stereo L/R audio blocks in-place immediately prior to WAV ring & miniaudio.


--------------------------------------------------------------------------------
8.11 MODULE: src/audio_nr.odin -- 3-Level Ephraim-Malah MMSE-Wiener Audio NR
--------------------------------------------------------------------------------

Structures:
  - Audio_NR: Two-stage 24 kS/s voice intelligibility & spectral noise suppressor.
      sample_rate_hz : f64                   -- Processing rate (24,000.0 Hz).
      level          : Noise_Reduction_Level -- Current active NR intensity (0..3).
      hpf_l1, lpf_l1 : Biquad_f64            -- Level 1 voice BPF (250..3200 Hz).
      hpf_l2, lpf_l2 : Biquad_f64            -- Level 2 voice BPF (300..2700 Hz).
      hpf_l3, lpf_l3 : Biquad_f64            -- Level 3 voice formant BPF (330..2350 Hz).
      notch_50       : Biquad_f64            -- 50 Hz European mains hum notch (Q=12).
      notch_100      : Biquad_f64            -- 100 Hz rectifier harmonic hum notch (Q=12).
      plan           : FFT_Plan              -- 512-pt radix-2 STFT plan.
      win            : Window_Data           -- 512-pt Hann COLA analysis window.
      hop            : int                   -- 50% STFT hop step (256 samples = 10.67 ms).
      in_buf         : [512]f64              -- Sliding 512-sample time-domain input frame.
      in_fill        : int                   -- Valid samples buffered in in_buf.
      ola_tail       : [256]f64              -- Overlap-add synthesis tail from prior frame.
      out_queue      : [1024]f64             -- Circular FIFO queue of denoised output audio.
      out_read       : int                   -- Read cursor in out_queue.
      out_write      : int                   -- Write cursor in out_queue.
      fft_buf        : [512]complex128       -- Working STFT complex buffer.
      noise_psd      : [512]f64              -- Per-bin adaptive minimum-tracked noise PSD.
      prev_clean_psd : [512]f64              -- Prior frame clean speech PSD for Ephraim-Malah.
      frame_count    : u64                   -- Processed STFT frames since reset.
      speech_gate    : f64                   -- Smoothed Level 3 speech-presence gain (0..1).

Procedures:
  - audio_nr_init(initial_level: Noise_Reduction_Level = .Light) -> Audio_NR
      Allocates 512-pt STFT plan/window and designs all L1/L2/L3 biquad filters & notches.
  - audio_nr_destroy(nr: ^Audio_NR)
      Frees FFT_Plan and Window_Data inside Audio_NR.
  - audio_nr_reset(nr: ^Audio_NR)
      Resets all biquad state, STFT queues, and noise PSD trackers on retune/mode change.
  - audio_nr_process_block(nr: ^Audio_NR, samples: []f64 (24 kHz linear),
                           level: Noise_Reduction_Level)
      In-place audio denoising: bypasses when Off; otherwise applies Stage 1 biquad BPF/
      notches and feeds Stage 2 50%-overlap STFT Wiener denoiser.
  - audio_nr_process_stft_frame(nr: ^Audio_NR, level: Noise_Reduction_Level)
      Executes one 512-pt Hann STFT frame: updates noise_psd via asymmetric quantile
      tracking, computes decision-directed a-priori SNR xi[k] and Wiener gain G[k],
      synthesizes via IFFT + overlap-add, and pushes 256 denoised samples to out_queue.


--------------------------------------------------------------------------------
8.12 MODULE: src/audio_out.odin -- Thread-Safe 48 kHz Stereo miniaudio Output
--------------------------------------------------------------------------------

Enumerations:
  - Audio_Fade_State:
      Idle      -- Normal full-gain playback (gain = 1.0).
      Fade_Out  -- Smooth 5 ms raised-cosine ramp 1.0 -> 0.0 (240 frames @ 48 kHz).
      Hold_Zero -- Brief 3 ms zero settle while discarding stale pre-tune ring audio.
      Fade_In   -- Smooth 10 ms raised-cosine ramp 0.0 -> 1.0 (480 frames @ 48 kHz).

Structures:
  - Audio_Output: Non-blocking stereo playback bridge to Odin vendor:miniaudio.
      initialized  : bool             -- True when OS audio playback device is started.
      muted        : bool             -- Soft mute flag (outputs silence while draining).
      volume       : f64              -- Output gain scale (linear, 0.0..3.0).
      device       : miniaudio.device -- Native miniaudio playback device handle.
      ring_l       : [65536]f64       -- Thread-safe Left channel 48 kHz FIFO (~1.36 s).
      ring_r       : [65536]f64       -- Thread-safe Right channel 48 kHz FIFO (~1.36 s).
      write_idx    : u32              -- Producer write index in ring_l/ring_r.
      read_idx     : u32              -- Audio callback consumer read index.
      mutex        : sync.Mutex       -- Protects ring indices, fade state, and volume/mute.
      prev_l       : f64              -- Prior 24 kHz Left sample for 2x linear upsampling.
      prev_r       : f64              -- Prior 24 kHz Right sample for 2x linear upsampling.
      underruns    : u64              -- Count of audio callback buffer underrun frames.
      fade_state   : Audio_Fade_State -- Current anti-pop micro-fade phase.
      fade_pos     : int              -- Current frame index inside active fade phase.
      fade_len     : int              -- Total frames in active fade phase.
      fade_gain    : f64              -- Instantaneous envelope gain (0.0..1.0).
      fade_start_g : f64              -- Starting gain when Fade_Out triggered mid-ramp.
      flush_mark   : u32              -- Ring write_idx snapshot discarded at zero-crossing.
      has_flush    : bool             -- True while pre-tune samples await flush at zero.
      last_out_l   : f64              -- Last emitted Left sample (smooth underrun decay).
      last_out_r   : f64              -- Last emitted Right sample (smooth underrun decay).

Procedures:
  - audio_output_render_stereo_f64(ao: ^Audio_Output, out_l: []f64, out_r: []f64, frame_count: int)
      Renders frame_count stereo f64 samples applying raised-cosine micro-fade and stale flush.
  - audio_miniaudio_callback(pDevice: ^miniaudio.device, pOutput: rawptr (f32 interleaved),
                             pInput: rawptr, frameCount: u32)
      Real-time C-ABI audio callback: invokes audio_output_render_stereo_f64 and converts
      f64 -> f32 Stereo strictly at the final DAC boundary.
  - audio_output_init(ao: ^Audio_Output, volume: f64 (linear), muted: bool) -> bool (ok)
      Opens and starts a 48,000 Hz 2-channel Stereo f32 miniaudio playback device.
  - audio_output_destroy(ao: ^Audio_Output)
      Stops and uninitializes the miniaudio device cleanly.
  - audio_output_trigger_micro_fade(ao: ^Audio_Output)
      Arms ~18 ms anti-pop micro fade-out -> zero-flush -> micro fade-in across tuning or
      modulation changes (reverses smoothly if triggered mid-fade during rapid stepping).
  - audio_output_clear(ao: ^Audio_Output)
      Triggers smooth micro-fade flush when active, or resets ring indices when stopped.
  - audio_output_push_24k_stereo(ao: ^Audio_Output, left_24k: []f64, right_24k: []f64)
      Upsamples paired 24 kHz L/R blocks 2x via linear interpolation to 48 kHz and
      enqueues into ring_l/ring_r.
  - audio_output_push_24k(ao: ^Audio_Output, samples_24k: []f64)
      Mono convenience wrapper pushing identical samples_24k to both Left and Right.


--------------------------------------------------------------------------------
8.13 MODULE: src/recorder.odin -- Circular RAM IQ (16/32 GB), Replay & 1 GB WAV
--------------------------------------------------------------------------------

Structures:
  - IQ_File_Header (#packed, 64 bytes): Self-describing header for dumped .iq_* files.
      magic          : [8]u8  -- Constant ASCII signature "RFIQ0001".
      sample_rate_hz : f64    -- Recorded SDR ADC sample rate (Hz).
      center_freq_hz : f64    -- Recorded SDR RF center frequency (Hz).
      adc_bits       : i32    -- Native SDRplay ADC resolution (bits: 14, 12, 10, 8).
      reserved_i32   : i32    -- Reserved alignment padding (0).
      num_samples    : u64    -- Total complex I/Q sample pairs in payload (samples).
      reserved_pad   : [24]u8 -- Zeroed future-expansion padding.

  - Stereo_PCM16 (#packed, 4 bytes): Interleaved 16-bit signed stereo WAV audio frame.
      l : i16 -- Left channel 16-bit PCM sample (-32767..+32767).
      r : i16 -- Right channel 16-bit PCM sample (-32767..+32767).

  - IQ_Ring_Recorder: Demand-paged anonymous mmap 16 GB / 32 GB circular IQ buffer.
      mutex          : sync.Mutex -- Synchronizes DSP writes with interactive disk dump.
      active         : bool       -- True while circular RAM recording is enabled.
      raw_ptr        : rawptr     -- Virtual address returned by Linux mmap(MAP_NORESERVE).
      mapped_bytes   : u64        -- Total mapped ring byte size (bytes).
      cap_samples    : u64        -- Ring capacity in Raw_IQ_Pair samples (mapped_bytes/4).
      write_pos      : u64        -- Next circular write index [0..cap_samples-1].
      valid_samples  : u64        -- Recorded samples currently valid (0..cap_samples).
      size_gb        : int        -- Configured GiB label (0=OFF, 16, or 32 GiB).
      sample_rate_hz : f64        -- Sample rate of recorded stream (Hz).
      center_freq_hz : f64        -- Center RF frequency of recorded stream (Hz).
      adc_bits       : int        -- Native ADC bit depth of recorded stream (bits).

  - IQ_File_Replayer: Seamless looping playback source for .iq_* recordings.
      active         : bool          -- True when DSP worker reads from file instead of SDR.
      path           : string        -- Owned file path currently being replayed.
      file           : ^os.File      -- Open file handle positioned in sample payload.
      data_offset    : i64           -- Payload byte start (64 if RFIQ0001 header, else 0).
      sample_rate_hz : f64           -- Replay sample rate from header or filename (Hz).
      center_freq_hz : f64           -- Replay center frequency from header or fallback (Hz).
      adc_bits       : int           -- Replay ADC bit depth metadata (bits).
      total_samples  : u64           -- Total complex I/Q samples in file.
      cur_sample     : u64           -- Current playback sample position [0..total_samples).
      read_scratch   : []Raw_IQ_Pair -- Reusable chunk read buffer (4 bytes/sample).

  - WAV_Header_44 (#packed, 44 bytes): Standard RIFF/WAVE Linear PCM file header.
      riff_id       : [4]u8 -- "RIFF".
      riff_size     : u32   -- File size minus 8 bytes (36 + data_size).
      wave_id       : [4]u8 -- "WAVE".
      fmt_id        : [4]u8 -- "fmt ".
      fmt_size      : u32   -- 16 (PCM chunk size).
      audio_format  : u16   -- 1 (Uncompressed Linear PCM).
      num_channels  : u16   -- 2 (Stereo).
      sample_rate   : u32   -- 48000 (Hz).
      byte_rate     : u32   -- 192000 (bytes/s = 48000 * 2 * 2).
      block_align   : u16   -- 4 (bytes per stereo frame).
      bits_per_samp : u16   -- 16 (bits/sample).
      data_id       : [4]u8 -- "data".
      data_size     : u32   -- Payload audio size (bytes).

  - Audio_Ring_Recorder: Demand-paged 1 GiB 48 kHz Stereo PCM circular RAM buffer.
      mutex        : sync.Mutex -- Synchronizes audio capture with WAV file dump.
      active       : bool       -- True when 1 GiB audio circular recorder is active.
      raw_ptr      : rawptr     -- Virtual address returned by Linux mmap(MAP_NORESERVE).
      mapped_bytes : u64        -- Mapped buffer size (default 1 GiB = 1,073,741,824 B).
      cap_frames   : u64        -- Capacity in 48 kHz Stereo_PCM16 frames (268,435,456).
      write_pos    : u64        -- Next circular write frame index [0..cap_frames-1].
      valid_frames : u64        -- Valid recorded stereo frames (0..cap_frames).
      prev_l       : f64        -- Prior 24 kHz Left sample for 2x interpolation to 48 kHz.
      prev_r       : f64        -- Prior 24 kHz Right sample for 2x interpolation to 48 kHz.

Procedures:
  - linux_available_ram_gib() -> f64 (GiB)
      Reads MemAvailable from /proc/meminfo to provide advisory RAM sizing notices.
  - iq_ring_enable_bytes(r: ^IQ_Ring_Recorder, byte_size: u64 (bytes), label_gb: int,
      fs_hz: f64 (Hz), center_hz: f64 (Hz)) -> (bool (ok), string (status))
      Maps an anonymous demand-paged circular IQ ring of byte_size bytes via Linux mmap.
  - iq_ring_enable_gb(r: ^IQ_Ring_Recorder, gb: int (16 or 32 GiB),
      fs_hz: f64 (Hz), center_hz: f64 (Hz)) -> (bool (ok), string (status))
      Convenience wrapper allocating gb * 2^30 bytes and reporting RAM notice if tight.
  - iq_ring_free_unlocked(r: ^IQ_Ring_Recorder)
      Unmaps raw_ptr via linux.munmap and clears ring fields (caller holds r.mutex).
  - iq_ring_disable(r: ^IQ_Ring_Recorder)
      Thread-safely disables and unmaps the IQ circular ring, returning RAM to Linux.
  - iq_ring_reset(r: ^IQ_Ring_Recorder, fs_hz: f64 (Hz), center_hz: f64 (Hz))
      Zeroes write_pos/valid_samples and updates fs_hz/center_hz/adc_bits on retune.
  - iq_ring_push_complex(r: ^IQ_Ring_Recorder, samples: []complex128,
      fs_hz: f64 (Hz), center_hz: f64 (Hz))
      Quantizes normalized complex128 samples back to Raw_IQ_Pair {i16, i16} and appends
      into circular RAM ring (auto-resets if sample rate changes).
  - iq_ring_stats(r: ^IQ_Ring_Recorder) -> (active: bool, size_gb: int, rec_sec: f64 (s), max_sec: f64 (s))
      Thread-safely reports active state, configured GiB, recorded seconds, and capacity seconds.
  - iq_build_dump_path(user_name: string, fs_hz: f64 (Hz), bits: int) -> string
      Constructs /dev/shm/<name>.iq_<fs_hz>_<bits>bit (or preserves explicit directory path).
  - iq_ring_dump_to_file(r: ^IQ_Ring_Recorder, user_name: string) -> (ok: bool, path: string, msg: string)
      Streams 64-byte RFIQ0001 header + chronological oldest-to-newest ring payload in 4 MiB
      chunks to /dev/shm/<name>.iq_<samp_rate>_<bits>bit.
  - iq_parse_filename_meta(path: string) -> (fs_hz: f64 (Hz), bits: int, ok: bool)
      Extracts sample rate and bit depth from filenames containing ".iq_<rate>_<bits>bit".
  - iq_replay_open(rp: ^IQ_File_Replayer, path: string, fallback_fs_hz: f64 (Hz),
      fallback_center_hz: f64 (Hz)) -> (bool (ok), string (status))
      Opens RFIQ0001-headed or headerless raw i16 .iq_* file and prepares looping replay.
  - iq_replay_close(rp: ^IQ_File_Replayer)
      Closes replay file handle and frees read_scratch/path memory.
  - iq_replay_read_complex(rp: ^IQ_File_Replayer, dst: []complex128) -> int (samples)
      Reads Raw_IQ_Pair chunks, wraps cleanly to data_offset at EOF, converts to complex128.
  - audio_ring_enable_bytes(ar: ^Audio_Ring_Recorder, byte_size: u64 = 1 GiB) -> (bool (ok), string (status))
      Maps demand-paged 1 GiB circular 48 kHz Stereo PCM RAM buffer (max 5,592.4 s = 93m12s).
  - audio_ring_free_unlocked(ar: ^Audio_Ring_Recorder)
      Unmaps raw_ptr via linux.munmap and clears ring fields (caller holds ar.mutex).
  - audio_ring_disable(ar: ^Audio_Ring_Recorder)
      Thread-safely disables and unmaps the 1 GiB audio circular ring.
  - audio_ring_push_24k_stereo(ar: ^Audio_Ring_Recorder, left_24k: []f64, right_24k: []f64)
      Upsamples post-BPF 24 kHz Stereo L/R 2x to 48 kHz, quantizes to Stereo_PCM16, writes ring.
  - audio_ring_stats(ar: ^Audio_Ring_Recorder) -> (active: bool, rec_sec: f64 (s), max_sec: f64 (s))
      Thread-safely returns active flag, recorded duration (s), and exact max duration (s).
  - audio_build_wav_path(user_path: string) -> string
      Resolves bare filename into /dev/shm/<name>.wav or ensures .wav suffix on full path.
  - audio_ring_dump_wav(ar: ^Audio_Ring_Recorder, user_path: string) -> (ok: bool, path: string, msg: string)
      Streams standard 44-byte RIFF/WAVE header + chronological 48 kHz 16-bit Stereo PCM
      payload in 4 MiB chunks to /dev/shm/ or specified disk path.


--------------------------------------------------------------------------------
8.14 MODULE: src/sdr_input.odin -- SDRplay RSP API v3 Hardware Driver & Auto-Cal
--------------------------------------------------------------------------------

Structures:
  - Raw_IQ_Pair: Compact 4-byte wire-format I/Q sample pair for lock-free rings & IQ files.
      i : i16 -- Signed 16-bit in-phase ADC sample (-32768..+32767).
      q : i16 -- Signed 16-bit quadrature ADC sample (-32768..+32767).

  - SDR_Input: Complete SDRplay RSP device driver, gain/notch controller & SPSC ring.
      opened          : bool               -- True when SDRplay API is opened.
      selected        : bool               -- True when physical RSP device is selected.
      streaming       : bool               -- True while USB bulk callbacks are active.
      dev             : sdr.DeviceT        -- SDRplay SDK selected device descriptor.
      params          : ^sdr.DeviceParamsT -- SDK device parameters pointer.
      device_name     : string             -- Hardware model name (e.g. "SDRplay RSPdx-R2").
      serial_no       : string             -- USB serial number string.
      center_freq_hz  : f64                -- Current hardware LO center frequency (Hz).
      sample_rate_hz  : f64                -- Current hardware ADC sample rate (Hz).
      bw_type         : sdr.Bw_MHzT        -- Selected analog IF anti-alias filter code.
      antenna_port    : Antenna_Port       -- Active hardware antenna port (A, B, or C).
      gain_policy     : Gain_Policy        -- Fixed_Locked vs Hardware_AGC mode.
      if_gr_db        : i32                -- Commanded IF gain reduction (dB, 20..59).
      lna_state       : u8                 -- Commanded front-end LNA attenuation index.
      total_gr_db     : f64                -- Live total RF+IF GR from GainChange callback (dB).
      rf_notch_auto   : bool               -- Automatic DAB/MW hardware notch policy.
      fm_notch_mode   : FM_Notch_Mode      -- Hardware FM broadcast band-stop notch policy.
      fm_notch_active : bool               -- Current live hardware FM notch state.
      ppm_correction  : f64                -- Hardware TCXO ppm trim (ppm).
      overload_count  : u64                -- Cumulative ADC PowerOverloadChange events.
      overload_flag   : bool               -- Signals DSP thread to step gRdB +3 dB & reset.
      device_removed  : bool               -- True if USB device unplugged during run.
      total_samples   : u64                -- Total complex IQ samples received via USB.
      dropped_samples : u64                -- Samples dropped if SPSC ring overran.
      peak_adc_abs    : i32                -- Peak |I| or |Q| observed by USB callback (counts).
      adc_peak_dbfs   : f64                -- Peak ADC excursion in dBFS (0.0 = clip).
      calibrating     : bool               -- Isolates auto-gain peak telemetry during 'c' cal.
      cal_peak_abs    : i32                -- Peak ADC counts measured during calibration dwell.
      cal_ovl_flag    : bool               -- Overload detected during calibration dwell.
      ring            : []Raw_IQ_Pair      -- Lock-free 4M-sample SPSC USB ingest ring.
      ring_write      : u64                -- Atomic producer cursor (samples).
      ring_read       : u64                -- Atomic consumer cursor (samples).

Procedures:
  - sdr_stream_callback(xi: [^]i16, xq: [^]i16, params: ^sdr.StreamCbParamsT,
                        numSamples: u32, reset: u32, cbContext: rawptr)
      Real-time C-ABI USB stream callback: tracks peak_adc_abs / cal_peak_abs and copies
      xi/xq pairs into lock-free SPSC ring without allocating or blocking.
  - sdr_event_callback(eventId: sdr.EventT, tuner: sdr.TunerSelectT,
                       params: ^sdr.EventParamsT, cbContext: rawptr)
      C-ABI hardware event handler: tracks exact total_gr_db on GainChange, triggers
      overload backoff flag & acknowledges PowerOverloadChange, flags DeviceRemoved.
  - sdr_choose_bandwidth(fs_hz: f64 (Hz), span_hz: f64 (Hz)) -> sdr.Bw_MHzT
      Selects tightest SDRplay analog IF filter wide enough for span_hz within fs_hz.
  - sdr_apply_antenna_params(dp: ^sdr.DevParamsT, ch: ^sdr.RxChannelParamsT, port: Antenna_Port)
      Writes model-specific antenna selector registers (RSPdx/R2 AntA/B/C, RSP2 AntA/B/HiZ).
  - sdr_input_total_gr_db(s: ^SDR_Input) -> f64 (dB)
      Returns live total RF+IF gain reduction (SDK callback value or deterministic fallback).
  - sdr_max_lna_state(hw_ver: u8) -> u8
      Returns maximum safe LNA attenuation state index for detected RSP hardware version.
  - sdr_input_open(s: ^SDR_Input, cfg: ^App_Config, init_center_hz: f64 (Hz),
                   span_hz: f64 (Hz)) -> (bool (ok), string (description))
      Opens SDRplay API v3, enumerates & selects RSP, configures sample rate, antenna,
      gain, DAB/MW & auto-Portugal FM broadcast notch, and starts USB streaming.
  - sdr_input_close(s: ^SDR_Input)
      Stops USB streaming, releases device, closes SDRplay API, and frees SPSC ring.
  - sdr_input_retune(s: ^SDR_Input, new_center_hz: f64 (Hz), span_hz: f64 (Hz)) -> bool
      Retunes hardware RF LO, adjusts analog IF filter, and automatically updates
      hardware FM broadcast notch state whenever crossing 87.5-108.0 MHz boundaries.
  - sdr_input_set_fm_notch_mode(s: ^SDR_Input, mode: FM_Notch_Mode) -> bool
      Changes FM notch policy (Auto/On/Off) and issues immediate live hardware update
      across RSPdx/RSPdx-R2/RSP1A/RSP2/RSPduo notch controls.
  - sdr_input_set_antenna(s: ^SDR_Input, port: Antenna_Port) -> (bool (ok), string (msg))
      Switches physical antenna port A / B / C live on supported RSP hardware.
  - sdr_input_set_sample_rate(s: ^SDR_Input, new_fs_hz: f64 (Hz),
      span_hz: f64 (Hz)) -> (bool (ok), string (msg))
      Reconfigures hardware ADC sample rate (2..10 MSPS) and matching analog IF BW live.
  - sdr_input_update_gain(s: ^SDR_Input, policy: Gain_Policy, if_gr_db: i32 (dB),
                          lna_state: u8) -> bool
      Applies Fixed_Locked or Hardware_AGC gain state to SDRplay hardware live.
  - sdr_input_read_complex(s: ^SDR_Input, dst: []complex128) -> int (samples)
      Drains available Raw_IQ_Pair samples from SPSC ring, converting immediately to
      normalized complex128 (i/32768.0 + j*q/32768.0).
  - sdr_input_check_overload_guard(s: ^SDR_Input) -> bool (backed_off)
      In Fixed_Locked mode, steps if_gr_db by +3 dB (or bumps lna_state) on ADC overload
      and returns true so the DSP thread resets its radiometric integrator cleanly.
  - sdr_input_auto_calibrate_gain(s: ^SDR_Input) -> (lna: u8, gr: i32 (dB),
      peak_dbfs: f64 (dBFS), margin_db: f64 (dB))
      Performs deterministic 2-phase hardware sweep finding maximum RF/IF sensitivity
      (minimum LNA state & IF gRdB) while maintaining >= 10 dB headroom below 0 dBFS clip.


--------------------------------------------------------------------------------
8.15 MODULE: src/simulator.odin -- Calibrated Complex128 RF Signal Simulator
--------------------------------------------------------------------------------

Structures:
  - Sim_Emitter: Parameterized synthetic radio emitter (above or below noise floor).
      label       : string          -- Human-readable emitter tag.
      mod         : Modulation_Type -- Signal modulation to synthesize.
      freq_hz     : f64             -- Absolute RF carrier/center frequency (Hz).
      bw_hz       : f64             -- Nominal channel bandwidth for SNR calibration (Hz).
      snr_db      : f64             -- Calibrated channel SNR (dB; negative = sub-noise!).
      ctcss_hz    : f64             -- Sub-audible CTCSS tone for NBFM emitters (Hz).
      wpm         : f64             -- Morse keying speed for CW emitters (WPM).
      pitch_f0_hz : f64             -- Vocal pitch fundamental F0 for speech (Hz).
      tx_cycle_s  : f64             -- Macro ON/OFF cycle duration (s; 0 = continuous).
      tx_duty     : f64             -- Macro ON duty fraction (0.0..1.0).
      phase       : f64             -- Continuous carrier phase accumulator (rad).
      fm_int      : f64             -- Continuous FM frequency deviation integrator (rad).
      sym_timer   : f64             -- Digital/CW symbol timing accumulator (s).
      sym_idx     : int             -- Current symbol index in FSK/Morse sequence.

  - RF_Simulator: Deterministic AWGN + multi-emitter complex128 RF generator.
      sample_rate_hz : f64                  -- Simulated baseband sample rate (Hz).
      center_freq_hz : f64                  -- Simulated SDR center frequency (Hz).
      noise_sigma    : f64                  -- Per-component AWGN std dev (linear).
      time_sec       : f64                  -- Continuous simulation clock (s).
      rng_state      : u64                  -- SplitMix64 deterministic PRNG state.
      emitters       : [dynamic]Sim_Emitter -- Active synthetic emitters in scenario.

Procedures:
  - sim_rand_u64(state: ^u64) -> u64
      Advances SplitMix64 deterministic PRNG state.
  - sim_rand_uniform(state: ^u64) -> f64 ([0, 1))
      Generates uniform f64 random variate in [0, 1).
  - sim_rand_gauss_pair(state: ^u64) -> (f64, f64)
      Generates two independent standard normal N(0,1) variates via Box-Muller transform.
  - sim_init(sample_rate_hz: f64 (Hz), center_freq_hz: f64 (Hz), mode: Operating_Mode,
      start_hz: f64 (Hz), stop_hz: f64 (Hz), seed: u64 = 0x5EED_CAFE_1234) -> RF_Simulator
      Creates calibrated RF simulator loaded with Portugal CB or Wideband test emitters.
  - sim_destroy(sim: ^RF_Simulator)
      Frees dynamic emitters array.
  - sim_load_cb_portugal_scenario(sim: ^RF_Simulator)
      Populates realistic Portugal 27 MHz CB scenario including sub-noise AM (-5 dB),
      sub-noise USB (-6 dB), sub-noise LSB (-5 dB), NBFM with CTCSS, and CW Morse.
  - sim_load_wideband_scenario(sim: ^RF_Simulator, start_hz: f64 (Hz), stop_hz: f64 (Hz))
      Populates multi-modulation wideband scenario (AM, NBFM+CTCSS, USB, LSB, CW,
      FT8, WSPR, RTTY) distributed inside [start_hz, stop_hz].
  - synth_voice_sample(t: f64 (s), f0: f64 (Hz)) -> (real_v: f64, analytic_v: complex128)
      Synthesizes syllabic multi-formant human-like speech (real + analytic Hilbert pair)
      preserving true 300-2700 Hz vocal spectral tilt and F0 pitch harmonics.
  - sim_generate_block(sim: ^RF_Simulator, out: []complex128)
      Synthesizes calibrated AWGN plus all in-band emitters into out[] at sample_rate_hz.


--------------------------------------------------------------------------------
8.16 MODULE: src/logger.odin -- UTC Contact Logger & TOML 10,000-Memory Bank
--------------------------------------------------------------------------------

Structures:
  - Signal_Logger: Disk file logger recording all signal discoveries and ON/OFF timing.
      enabled     : bool     -- True while logging is active.
      path        : string   -- Output log file path on disk.
      file        : ^os.File -- Open log file handle (nil if closed).
      entry_count : u64      -- Total lines written during session.

  - Memory_Entry: Full receiver state snapshot stored in one TOML memory slot (1..10000).
      used                  : bool                  -- Slot occupancy flag.
      slot                  : int                   -- Memory number (1..10000).
      name                  : string                -- Owned single-line memory name.
      description           : string                -- Owned single-line memory description.
      freq_hz               : f64                   -- Tuned RF frequency (Hz).
      clarifier_hz          : f64                   -- Fine RIT/Clarifier offset (Hz).
      mode                  : Operating_Mode        -- CB_Portugal or Wideband_Scan.
      band_idx              : int                   -- Active band preset index (0..10).
      start_freq_hz         : f64                   -- Scan span lower edge (Hz).
      stop_freq_hz          : f64                   -- Scan span upper edge (Hz).
      demod                 : Demod_Mode            -- Saved audio demodulator mode.
      sample_rate_hz        : f64                   -- Saved SDRplay ADC sample rate (Hz).
      antenna_port          : Antenna_Port          -- Saved antenna input (Port_A/B/C).
      gain_policy           : Gain_Policy           -- Fixed_Locked or Hardware_AGC.
      lna_state             : u8                    -- Saved RF LNA state index.
      if_gr_db              : i32                   -- Saved IF gain reduction (dB).
      fm_notch_mode         : FM_Notch_Mode         -- Saved FM broadcast notch policy.
      nr_level              : Noise_Reduction_Level -- Saved 3-level Audio NR setting.
      squelch_enabled       : bool                  -- Saved RF squelch enable state.
      squelch_dbm           : f64                   -- Saved RF squelch threshold (dBm).
      clarifier_step_hz     : f64                   -- Saved fine clarifier step (Hz).
      custom_filter_enabled : bool                  -- Saved per-band custom FIR enable.
      custom_filter_bw_hz   : f64                   -- Saved per-band custom FIR BW (Hz).
      audio_bpf_enabled     : bool                  -- Saved final audio BPF enable.
      audio_bpf_start_hz    : f64                   -- Saved final audio BPF low cut (Hz).
      audio_bpf_end_hz      : f64                   -- Saved final audio BPF high cut (Hz).
      integration_sec       : f64                   -- Saved radiometric integration (s).
      impulse_blanker_on    : bool                  -- Saved RF impulse blanker enable.

  - Memory_Bank: Sparse O(1)-indexed TOML memory store (up to MAX_MEMORIES = 10,000).
      path    : string         -- Owned TOML file path on disk (default rf_memories.toml).
      entries : []Memory_Entry -- Heap array indexed [1..10000].
      count   : int            -- Count of populated memories.

Procedures:
  - format_utc_ms(unix_ms: i64 (Unix ms), buf: []u8) -> string
      Formats Unix epoch milliseconds into exact ISO-8601 UTC "YYYY-MM-DD HH:MM:SS.mmmZ".
  - logger_open(lg: ^Signal_Logger, path: string, cfg: ^App_Config, device_desc: string) -> bool
      Opens/appends log file and writes session header metadata (device, rate, span, gain).
  - logger_close(lg: ^Signal_Logger)
      Flushes and closes the log file safely.
  - logger_log_event(lg: ^Signal_Logger, ev: ^Signal_Event)
      Writes one timestamped event line (NEW, KEY_ON, KEY_OFF, CLASS) with [f_start, f_stop],
      modulation, -dBm power, SNR, Z-score, burst/pause ms, duty cycle, and feature summary.
  - logger_log_snapshot(lg: ^Signal_Logger, tr: ^Signal_Tracker, sort_mode: Sort_Mode)
      Writes complete sorted signal-table snapshot block on demand (hotkey 'l').
  - now_unix_ms() -> i64 (Unix ms)
      Returns current wall-clock UTC time in milliseconds since Unix epoch.
  - memory_bank_init(path: string = "rf_memories.toml") -> Memory_Bank
      Allocates 10,000-slot Memory_Bank backed by TOML file path.
  - memory_bank_destroy(mb: ^Memory_Bank)
      Frees all owned entry names/descriptions, path string, and slot slice cleanly.
  - memory_bank_set(mb: ^Memory_Bank, entry: Memory_Entry) -> bool
      Stores or updates memory slot 1..10000 with sanitized single-line Name and Description.
  - memory_bank_delete(mb: ^Memory_Bank, slot: int (1..10000)) -> bool
      Deletes slot and frees owned strings.
  - memory_bank_get(mb: ^Memory_Bank, slot: int (1..10000)) -> (^Memory_Entry, bool)
      O(1) slot lookup returning entry pointer and occupancy flag.
  - memory_bank_next_free_slot(mb: ^Memory_Bank) -> int (1..10000)
      Returns lowest unused memory slot index.
  - parse_memory_recall_spec(raw: string) -> (slot: int, ok: bool)
      Parses "42", "42 M", "42M", "m42", "mem 42", "#42" into valid slot [1..10000].
  - memory_bank_save_toml(mb: ^Memory_Bank) -> (ok: bool, msg: string)
      Serializes all populated slots in ascending order to clean TOML v1.0 (`[[memory]]`).
  - memory_bank_load_toml(mb: ^Memory_Bank) -> (ok: bool, loaded: int, msg: string)
      Parses TOML v1.0 `[[memory]]` entries into Memory_Bank (missing file = clean empty bank).


--------------------------------------------------------------------------------
8.17 MODULE: src/ui_braille.odin -- Full HD / 4K Braille Terminal UI & Full Help
--------------------------------------------------------------------------------

Structures:
  - Linux_Winsize: POSIX TIOCGWINSZ ioctl geometry structure.
      ws_row, ws_col       : u16 -- Terminal height (rows) and width (columns).
      ws_xpixel, ws_ypixel : u16 -- Terminal pixel dimensions (if reported).

  - Terminal_State: Raw TTY state manager for single-key interactive control.
      raw_active : bool          -- True while non-canonical raw input mode is enabled.
      is_tty     : bool          -- True when stdout/stdin are interactive terminals.
      orig_term  : posix.termios -- Saved terminal attributes restored on exit/prompt.
      cols, rows : int           -- Live dynamically queried terminal columns and rows.

  - Braille_Canvas: High-resolution 2x4 sub-pixel Unicode Braille (U+2800..U+28FF) buffer.
      char_w : int  -- Canvas width in terminal characters (2*char_w horizontal pixels).
      char_h : int  -- Canvas height in terminal rows (4*char_h vertical pixels).
      cells  : []u8 -- Bitmask byte per character cell (8 Braille dots per cell).

  - UI_Context: Complete immutable per-frame snapshot rendered to the terminal.
      cfg             : ^App_Config                  -- Active configuration settings.
      se              : ^Spectrum_Engine             -- Spectrum PSD, noise floor & waterfall.
      tr              : ^Signal_Tracker              -- Tracked signals & selection state.
      cb_metrics      : ^[40]CB_Channel_Metrics      -- Portugal 40-channel CB live metrics.
      device_desc     : string                       -- Active hardware or simulator banner.
      adc_peak_dbfs   : f64                          -- Live peak ADC level (dBFS).
      overload_count  : u64                          -- Cumulative ADC overloads (count).
      tuned_freq_hz   : f64                          -- Base tuned RF frequency (Hz).
      clarifier_hz    : f64                          -- Active fine clarifier offset (Hz).
      squelch_open    : bool                         -- True when RF squelch gate is open.
      squelch_rf_dbm  : f64                          -- Live filtered channel RF power (dBm).
      manual_locked   : bool                         -- True when user manually tuned frequency.
      active_demod    : Demod_Mode                   -- Currently running audio demodulator.
      audio_active    : bool                         -- True when miniaudio output is open.
      audio_rms_dbfs  : f64                          -- Output audio RMS meter level (dBFS).
      log_enabled     : bool                         -- Active logging state.
      log_entries     : u64                          -- Logged event line count.
      tile_locked     : bool                         -- True when wideband multi-hop is locked.
      tile_index      : int                          -- Current wideband tile (1-based).
      tile_total      : int                          -- Total wideband tiles across span.
      fm_notch_on     : bool                         -- Live hardware FM broadcast notch status.
      rds_banner      : string                       -- Live FM MPX Stereo & RDS text banner.
      show_morse      : bool                         -- True to show bottom CW Morse decoder line.
      morse_wpm       : f64                          -- Live estimated CW sending speed (WPM).
      morse_text      : string                       -- Rolling decoded CW ASCII text tail.
      morse_sym       : string                       -- Current partial dot/dash Morse symbol.
      iq_ring_active  : bool                         -- True while 16/32 GB IQ RAM ring runs.
      iq_ring_gb      : int                          -- Active IQ ring size (0, 16, or 32 GiB).
      iq_ring_rec_s   : f64                          -- Seconds recorded in IQ ring (s).
      iq_ring_max_s   : f64                          -- Max IQ ring capacity at current rate (s).
      aud_ring_active : bool                         -- True while 1 GB WAV RAM ring runs.
      aud_ring_rec_s  : f64                          -- Seconds recorded in 1 GB WAV ring (s).
      aud_ring_max_s  : f64                          -- Max WAV ring capacity (5592.4 s = 93m12s).
      replay_active   : bool                         -- True when replaying a saved .iq_* file.
      replay_name     : string                       -- Basename of replayed IQ recording.
      active_mem_slot : int                          -- Currently recalled TOML memory slot (0=none).
      active_mem_name : string                       -- Name of active recalled memory.
      active_mem_desc : string                       -- Description of active recalled memory.
      mem_count       : int                          -- Total populated memories in TOML bank.
      seek_dir        : int                          -- Active seek direction (-1, 0, +1).
      status_msg      : string                       -- Transient operator feedback banner.

Procedures:
  - term_init(ts: ^Terminal_State, plain: bool)
      Queries terminal geometry via TIOCGWINSZ and enters raw single-key mode (unless plain).
  - term_restore(ts: ^Terminal_State)
      Restores original termios settings and shows cursor cleanly on exit.
  - term_get_size() -> (cols: int, rows: int)
      Reads live terminal dimensions via Linux TIOCGWINSZ ioctl (with 160x48 fallback).
  - term_poll_key(timeout_ms: i32 (ms)) -> u8 (ASCII key, or 0 if timeout)
      Non-blocking poll(2) wait for one keypress; translates arrow/PgUp/PgDn ANSI escapes.
  - term_read_line(ts: ^Terminal_State, prompt: string, dst: []u8) -> (string, bool (ok))
      Temporarily restores cooked terminal mode with visible cursor to read typed user input
      (frequency, CB channel, IQ/WAV filename, replay path), then re-enters raw mode.
  - term_prompt_band_preset(ts: ^Terminal_State, cfg: ^App_Config) -> (Band_Preset, int, bool)
      Displays full-screen Portugal/International RF Band Preset selector ('b' key).
  - parse_bandwidth_input(raw: string) -> (f64 (Hz), bool (ok))
      Parses bandwidth strings with optional Hz / kHz / MHz suffixes (e.g. "2.4k", "300Hz").
  - format_bw_short(bw_hz: f64 (Hz)) -> string
      Formats bandwidth compactly (e.g. "300Hz", "2.4kHz", "150kHz").
  - term_prompt_custom_filter(ts: ^Terminal_State, cfg: ^App_Config) -> (enabled: bool, bw_hz: f64 (Hz), changed: bool)
      Displays per-band Custom Filter with Bandwidth Selection menu ('F' key).
  - term_prompt_sample_rate(ts: ^Terminal_State, current_fs_hz: f64 (Hz)) -> (new_fs_hz: f64 (Hz), changed: bool)
      Displays SDRplay Sample Rate & ADC Bit-Depth selector ('S' key, 2.0..10.0 MSPS).
  - term_browse_memories(ts: ^Terminal_State, mb: ^Memory_Bank) -> (action: int, slot: int)
      Full-screen scrollable TOML Memory Bank browser (Enter=Recall, g=Jump#, x=Delete).
  - term_show_full_help(ts: ^Terminal_State, ctx: ^UI_Context)
      Displays scrollable full-screen operator manual & complete keybinding guide ('h' key).
  - braille_init(char_w: int, char_h: int) -> Braille_Canvas
      Allocates char_w * char_h Braille dot-bitmask array.
  - braille_destroy(bc: ^Braille_Canvas)
      Frees Braille_Canvas.cells slice.
  - braille_set_px(bc: ^Braille_Canvas, px: int, py: int)
      Sets one sub-pixel dot (2x horizontal, 4x vertical resolution) inside Braille_Canvas.
  - braille_level9_rune(lvl: int (0..8)) -> rune
      Maps 9-level intensity index 0..8 to visually monotonic Braille density glyphs.
  - ui_render_frame(ts: ^Terminal_State, ctx: ^UI_Context)
      Composes and writes complete flicker-free terminal frame (headers, AudBPF/IQ/WAV
      recorders, FM MPX/RDS banner, Braille Power Spectrum, 9-level Waterfall, CB strip,
      sorted Signal Table, Selected Dossier, Keybar, and bottom-most CW Morse line).
  - ui_current_view_bounds(ctx: ^UI_Context) -> (f64 (view_lo Hz), f64 (view_hi Hz))
      Computes visible RF frequency window clipped to active span and SDR usable bandwidth.
  - pad_right(s: string, width: int) -> string
      Right-pads or truncates string s to fixed column width.
  - ui_render_tuned_banner(sb: ^strings.Builder, ctx: ^UI_Context)
      Renders TUNED frequency (+ clarifier offset), CB channel/band tag, live -dBm/SNR/Z,
      squelch status, and live audio VU meter bar.
  - ui_render_power_spectrum(sb: ^strings.Builder, ctx: ^UI_Context, view_lo: f64 (Hz),
                             view_hi: f64 (Hz), plot_w: int, rows: int)
      Draws high-resolution Braille Power Spectrum in -dBm with dotted OS-CFAR noise
      floor baseline and vertical tuned-frequency crosshair cursor.
  - ui_render_waterfall(sb: ^strings.Builder, ctx: ^UI_Context, view_lo: f64 (Hz),
                        view_hi: f64 (Hz), plot_w: int, rows: int)
      Draws auto-ranged 9-level Braille waterfall with explicit dynamic dBm legend bar
      covering floor-to-peak plus sub-noise Z-score brightening.
  - wf_hybrid_level9(power_db: f64 (dBm), excess_z: f64 (sigma), snr_db: f64 (dB),
                     db_lo: f64 (dBm), peak_db: f64 (dBm)) -> int (0..8)
      Maps hybrid dBm + sub-noise excess Z-score onto full 0..8 Braille density scale.
  - ui_render_cb_strip(sb: ^strings.Builder, metrics: ^[40]CB_Channel_Metrics,
                       tuned_freq_hz: f64 (Hz), width: int)
      Renders compact 2-row 40-channel Portugal CB monitor highlighting active, sub-noise,
      and currently tuned channels.
  - ui_render_signal_table(sb: ^strings.Builder, ctx: ^UI_Context, width: int, max_rows: int)
      Renders scrollable/sorted signal list with ID, [f_start..f_stop], BW, Modulation,
      -dBm power, SNR, Z-score, ON/OFF burst timing, and timeline sparkline.
  - ui_render_selected_dossier(sb: ^strings.Builder, ctx: ^UI_Context, width: int)
      Renders full 35-metric statistical archaeology dossier for the selected signal.


--------------------------------------------------------------------------------
8.18 MODULE: src/main.odin -- Application Orchestrator, CLI, DSP Thread & Keys
--------------------------------------------------------------------------------

Enumerations:
  - Tune_Parse_Kind:
      Invalid, Single_Freq, CB_Channel, Scan_Range.

Structures:
  - Tune_Parse_Result: Parsed output of user-typed 'g' tuning prompt.
      kind    : Tune_Parse_Kind -- Interpreted user command form.
      freq_hz : f64             -- Target single frequency or scan start (Hz).
      stop_hz : f64             -- Scan stop frequency when kind == Scan_Range (Hz).
      cb_ch   : int             -- Portugal CB channel number (1..40) if CB_Channel.

  - Startup_Snapshot: Exact immutable receiver snapshot captured at startup (restored via 'R').
      valid            : bool       -- True once startup state has been captured.
      cfg              : App_Config -- Initial CLI/default configuration.
      center_freq_hz   : f64        -- Initial center LO frequency (Hz).
      tuned_freq_hz    : f64        -- Initial tuned frequency (Hz).
      clarifier_hz     : f64        -- Initial clarifier offset (Hz).
      manual_tune_lock : bool       -- Initial manual lock flag.
      active_demod     : Demod_Mode -- Initial demodulator mode.
      tile_locked      : bool       -- Initial tile lock flag.

  - App_State: Complete application state shared safely between DSP worker and UI thread.
      cfg              : App_Config            -- Live configuration settings.
      mutex            : sync.Mutex            -- Protects DSP/UI cross-thread mutations.
      running          : bool                  -- Main lifecycle flag (false triggers shutdown).
      sdr_dev          : SDR_Input             -- Physical SDRplay RSP hardware driver.
      sim              : RF_Simulator          -- Internal calibrated simulator fallback.
      device_desc      : string                -- Active RF source banner string.
      fs_work          : f64                   -- Working baseband rate after decimation (Hz).
      base_decim       : int                   -- Integer baseband decimation ratio (1, 2, 10).
      base_cic         : CIC3_Decimator        -- Polyphase baseband decimator stage.
      base_fir         : Complex_FIR           -- Post-decimation baseband anti-alias FIR.
      dc_blocker       : Complex_DC_Blocker    -- Pre-FFT complex DC remover.
      iq_bal           : IQ_Balance            -- Pre-FFT Gram-Schmidt I/Q balancer.
      blanker          : Impulse_Blanker       -- Pre-FFT time-domain impulse noise blanker.
      spec             : Spectrum_Engine       -- 16384-pt Welch/OS-CFAR/SK analyzer.
      ddc              : Channel_DDC           -- Tunable selected-channel 24 kS/s DDC.
      zoom             : Zoom_Engine           -- 24 kS/s IQ ring & 1.4648 Hz QRSS FFT.
      demod            : Demodulator           -- Multi-mode AM/FM/WBFM-Stereo/SSB/CW engine.
      morse            : Morse_Decoder         -- Real-time 700 Hz CW Morse text decoder.
      audio_nr         : Audio_NR              -- 3-level Ephraim-Malah audio denoiser.
      audio_bpf        : Audio_Final_BPF       -- Final-stage stereo output bandpass filter.
      audio_out        : Audio_Output          -- 48 kHz Stereo miniaudio speaker output.
      iq_ring          : IQ_Ring_Recorder      -- 16/32 GB circular RAM IQ recorder.
      iq_replay        : IQ_File_Replayer      -- Recorded .iq_* file replay engine.
      aud_ring         : Audio_Ring_Recorder   -- 1 GB 48 kHz Stereo WAV circular RAM ring.
      rds_banner_buf   : [256]u8               -- Formatted live FM Stereo/RDS banner buffer.
      tracker          : Signal_Tracker        -- Active multi-signal tracker & event queue.
      logger           : Signal_Logger         -- Millisecond disk event & snapshot logger.
      cb_metrics       : [40]CB_Channel_Metrics -- Live Portugal 40-channel CB readout.
      center_freq_hz   : f64                   -- Current hardware/replay LO center (Hz).
      tuned_freq_hz    : f64                   -- Base tuned signal frequency (Hz).
      clarifier_hz     : f64                   -- Smooth RIT/Clarifier offset (-5000..+5000 Hz).
      manual_tune_lock : bool                  -- Prevents auto-tracker from pulling manual tune.
      active_demod     : Demod_Mode            -- Resolved active audio demodulator.
      tile_locked      : bool                  -- Locks multi-hop wideband scan on active tile.
      tile_index       : int                   -- Active wideband hop tile index (0-based).
      tile_total       : int                   -- Total wideband hop tiles spanning scan range.
      tile_start_ms    : i64                   -- Timestamp when current tile dwell began (ms).
      need_reset       : bool                  -- Signals DSP worker to reset integrators.
      status_msg       : string                -- Current operator status message line.

Procedures:
  - print_usage()
      Prints complete command-line help text and usage examples to stdout.
  - parse_cli_args(cfg: ^App_Config) -> (ok_run: bool, init_tune_hz: f64 (Hz))
      Parses all CLI flags (--cb, --scan, --band, --tune, --rate, --antenna, --fm-notch,
      --audio-bpf, --iq-ring, --audio-ring, --replay, --custom-bw, etc.) into cfg.
  - default_demod_for_freq(freq_hz: f64 (Hz)) -> Demod_Mode
      Chooses sensible default demodulator for manual frequency (WBFM_Stereo in 87.5-108 MHz,
      AM in Airband/MW, USB/LSB in HF/CB, FM in PMR446/2m/70cm).
  - parse_user_tune_input(raw_input: string) -> Tune_Parse_Result
      Parses interactive 'g' prompt input: CB channel ("ch19"), single freq ("89.5M",
      "27.185"), or wideband range ("87.5M-108M").
  - choose_baseband_plan(cfg: ^App_Config) -> (fs_work: f64 (Hz), decim: int,
      center_hz: f64 (Hz), tiles: int)
      Computes optimal integer baseband decimation factor, working FFT rate fs_work,
      initial center LO frequency, and multi-hop wideband tile count.
  - app_sync_dbm_offset(app: ^App_State)
      Propagates live SDRplay total_gr_db into spec.dbm_offset_db and demod.dbm_offset_db.
  - app_sync_custom_filter(app: ^App_State)
      Applies active band's Custom_Filter_Spec to demodulator filters.
  - app_configure_baseband(app: ^App_State)
      Rebuilds baseband decimator, Spectrum_Engine, Channel_DDC, and WBFM parameters.
  - app_tune_to_frequency(app: ^App_State, freq_hz: f64 (Hz), manual_lock: bool)
      Tunes DDC/WBFM smoothly inside current span (or retunes hardware LO if out of span),
      resets clarifier/Morse/RDS on large hops, and sets manual_tune_lock.
  - app_tune_cb_channel(app: ^App_State, channel: int (1..40))
      Tunes directly to official Portugal/CEPT CB channel 1..40 with manual lock.
  - app_set_clarifier(app: ^App_State, new_clar_hz: f64 (Hz))
      Applies smooth phase-continuous fine offset (-5000..+5000 Hz) to DDC & WBFM NCOs
      without resetting audio filters or spectrum integration!
  - app_apply_band_preset(app: ^App_State, preset: Band_Preset, band_idx: int)
      Switches operating mode, span, per-band custom filter, auto FM notch, and default tune.
  - app_capture_startup_snapshot(app: ^App_State)
      Saves exact known startup configuration and tuning state into app.startup_snap.
  - app_sync_hardware_to_cfg(app: ^App_State)
      Applies sample rate, antenna port, gain/LNA/IF GR, and FM notch live to SDRplay hardware.
  - app_reset_to_startup_state(app: ^App_State)
      Restores every receiver parameter, filter, and hardware setting back to startup_snap ('R').
  - app_build_memory_entry(app: ^App_State, slot: int, name, desc: string) -> Memory_Entry
      Captures current frequency, modulation, and all active receiver settings into Memory_Entry.
  - app_recall_memory_slot(app: ^App_State, slot: int (1..10000)) -> (bool (ok), string (msg))
      Restores saved TOML memory slot settings, hardware state, and anti-pop micro-fade.
  - app_hop_seek_tile(app: ^App_State, next_tile: int, now_ms: i64 (Unix ms))
      Hops LO to next wideband tile during multi-tile peak-lock frequency seeking.
  - app_start_frequency_seek(app: ^App_State, dir: int (+1/-1))
      Initiates forward/backward peak-lock frequency seek across current or multi-hop tiles.
  - app_make_ui_context(app: ^App_State) -> UI_Context
      Thread-safely snapshots App_State fields, RDS banner, Morse tail, and ring stats for UI.
  - dsp_worker_proc(t: ^thread.Thread)
      Real-time background DSP worker loop: ingests IQ (SDR/Replay/Simulator), feeds IQ ring,
      runs RF conditioning, baseband decimation, Spectrum_Engine, Channel_DDC, Zoom_Engine,
      Demodulator (Stereo/Mono + RDS), Audio NR, CW Morse Decoder, Final Audio BPF, 1 GB WAV
      Ring, and 48 kHz Stereo miniaudio output, plus tracker scans & logging.
  - app_run_auto_gain_calibration(app: ^App_State)
      Invokes sdr_input_auto_calibrate_gain (under safe lock), updates Fixed-Locked LNA & IF
      gRdB, resyncs -dBm offset, and resets spectrum integration cleanly.
  - handle_keypress(app: ^App_State, ts: ^Terminal_State, key: u8) -> bool (keep_running)
      Dispatches every single-key interactive command (tuning, clarifier, squelch, demod,
      NR, Custom Filter, Final Audio BPF 4/5/$/%/6/Z, FM Notch N, IQ Ring D/d/e, WAV Ring
      V/v, Antenna A, Sample Rate S, Help h, Quit q).
  - main()
      Program entry point: parses CLI, optionally runs --self-test, initializes hardware/
      replay/simulator, audio, recorders, DSP thread, and interactive terminal UI event loop.


--------------------------------------------------------------------------------
8.19 MODULE: src/tests.odin -- 10 End-to-End Quantitative Verification Suites
--------------------------------------------------------------------------------

Structures:
  - Test_Entry (local helper struct inside run_all_self_tests):
      name : string                -- Human-readable test name.
      fn   : proc() -> (bool, string) -- Verification procedure returning (passed, summary).
  - Bench_MDS_Job (private parallel worker struct for Test 10C):
      Sweeps SNR downward in 2 dB steps across all 22 modulations concurrently on the
      24-core thread.Pool to measure exact Detect MDS (-dBm) & Blind Classification MDS (-dBm).

Procedures (Core Verifiers & Self-Test Runner):
  - verify_fft_precision() -> (bool, string)
      Verifies Parseval energy conservation (<1e-13), round-trip IFFT error (<1e-13), and
      Blackman-Harris -92 dB sidelobe isolation on 4096-pt complex128 FFT.
  - verify_filters_and_goertzel() -> (bool, string)
      Verifies 3-block polyphase FIR drift (<1e-14 over 1.5M DC-biased samples), biquad
      notches (>45 dB), and exact Goertzel CTCSS frequency discrimination.
  - verify_mme_eigenvalues() -> (bool, string)
      Verifies 8x8 Hermitian Jacobi MME ratio on pure AWGN (~1.05) vs -8 dB correlated signal.
  - run_single_emitter_check(em: Sim_Emitter, duration_s: f64 (s),
      expected_a: Modulation_Type, expected_b: Modulation_Type) -> (bool, Signal_Track, string)
      Helper synthesizing isolated emitter em in calibrated AWGN and checking detection,
      -dBm power, SNR accuracy, and modulation classification.
  - verify_subnoise_archaeology() -> (bool, string)
      Verifies blind detection & classification of sub-noise AM (-10 dB), NBFM+CTCSS (-6 dB),
      USB (-5 dB), LSB (-5 dB), CW (-10 dB), FT8 (-14 dB), WSPR (-18 dB), and RTTY (-6 dB).
  - verify_cb_portugal() -> (bool, string)
      Verifies all 40 Portugal/CEPT CB channel mappings (including RC skips) and sub-noise
      multi-channel radiometric measurements across 26.965..27.405 MHz.
  - verify_demod_and_audio_nr() -> (bool, string)
      Verifies AM, Sync-AM, NBFM, WBFM, Weaver USB/LSB (>75 dB image rejection), CW, and
      3-level MMSE-Wiener Audio NR SNR improvement.
  - verify_all_sample_rates_and_custom_filter() -> (bool, string)
      Verifies all 10 SDRplay sample rates (2.0..10.0 MSPS), exact 14/12/10/8-bit mapping,
      exact 24,000 Hz DDC/WBFM resampling, Custom Filter passband/stopband, -dBm gain
      invariance, squelch hysteresis, and phase-continuous clarifier.
  - verify_broadcast_decoders_bpf_and_recorders() -> (bool, string)
      Verifies Portugal FM notch auto logic, WBFM Stereo (>40 dB L/R separation), IEC 62106
      RDS decoding (PI=8203, PTY=10, PS="COMERCIA"), CW Morse decoding ("CQ TEST" @ 18 WPM),
      Final Audio BPF (-56/-37 dB rejection), IQ ring dump+replay, and 1 GB WAV dump.
  - verify_fade_seek_toml_memories_and_reset() -> (bool, string)
      Verifies DAC/demod anti-pop micro-fade continuity, forward/backward peak-lock seek
      across 3 emitters, 10,000-slot TOML save/load/escaping, CLI parser, recall & startup reset.
  - verify_10_new_modulations_and_dbm_sensitivity() -> (bool, string)
      Verifies simultaneous 24-core parallel blind detection & classification of ALL 10 new
      modulations (PM, FSK, ASK, APSK, BPSK, GFSK, OFDM, DSSS, FHSS, QAM), real-time
      demodulation across all 10 new demodulators, and runs the 24-core calibrated -dBm
      MDS sensitivity sweep across ALL 22 modulations (22/22 PASS).
  - run_all_self_tests() -> bool (all_passed)
      Executes all 10 verification suites sequentially for `--self-test` CLI flag.

Odin Test Wrappers (`odin test src` with memory-leak tracking):
  - test_suite_fft(t: ^testing.T)                     -- Runs verify_fft_precision.
  - test_suite_filters(t: ^testing.T)                 -- Runs verify_filters_and_goertzel.
  - test_suite_mme(t: ^testing.T)                     -- Runs verify_mme_eigenvalues.
  - test_suite_subnoise_archaeology(t: ^testing.T)    -- Runs verify_subnoise_archaeology.
  - test_suite_cb_portugal(t: ^testing.T)             -- Runs verify_cb_portugal.
  - test_suite_demod_nr(t: ^testing.T)                -- Runs verify_demod_and_audio_nr.
  - test_suite_rates_filter_dbm_ant(t: ^testing.T)    -- Runs verify_all_sample_rates_and_custom_filter.
  - test_suite_decoders_bpf_recorders(t: ^testing.T)  -- Runs verify_broadcast_decoders_bpf_and_recorders.
  - test_suite_fade_seek_memories_reset(t: ^testing.T)-- Runs verify_fade_seek_toml_memories_and_reset.
  - test_suite_10_new_modulations_dbm(t: ^testing.T)  -- Runs verify_10_new_modulations_and_dbm_sensitivity.


--------------------------------------------------------------------------------
8.20 MODULE: sdrplay_api/sdrplay_api.odin -- Verbatim SDRplay API v3 Bindings
--------------------------------------------------------------------------------

This verbatim Odin binding module interfaces directly with the official Linux
`libsdrplay_api.so` shared library (no additional C bindings are created
anywhere in this project). Key structures, enumerations, and C-ABI functions
consumed by src/sdr_input.odin:

Key Structures & Enumerations:
  - DeviceT                    -- Enumerated USB SDRplay device descriptor (SerNo, hwVer, dev handle).
  - DeviceParamsT              -- Root device configuration container (devParams, rxChannelA, rxChannelB).
  - DevParamsT                 -- Shared RF parameters (ppm, fsFreq.fsHz, rspDxParams.antennaSel,
                                  rspDxParams.rfNotchEnable, rspDxParams.rfDabNotchEnable, etc.).
  - RxChannelParamsT           -- Per-tuner RF/IF controls (tunerParams.rfFreq.rfHz, bwType, gain.gRdB,
                                  gain.LNAstate, ctrlParams.agc, rsp1aTunerParams, rsp2TunerParams).
  - CallbackFnsT               -- StreamACbFn, StreamBCbFn, and EventCbFn callback function pointers.
  - StreamCbParamsT            -- Per-packet USB metadata (firstSampleNum, grChanged, rfChanged, fsChanged).
  - EventParamsT               -- Union of GainCbParamT (gRdB, lnaGRdB, currGain), PowerOverloadCbParamT,
                                  and RspDuoModeCbParamT.
  - EventT                     -- GainChange, PowerOverloadChange, DeviceRemoved, RspDuoModeChange.
  - Bw_MHzT                    -- Analog IF filter codes (0.200 .. 8.000 MHz).
  - ReasonForUpdateT           -- Bitmask selecting live hardware update registers (RF, Gain, AGC, Fs, BW,
                                  Notch, Antenna, OverloadAck).
  - ReasonForUpdateExtension1T -- Extended RSPdx / RSPdx-R2 live update bitmask (Antenna, RF/DAB Notches).
  - TunerSelectT               -- Tuner_A, Tuner_B, Tuner_Both, Tuner_Neither.

Key Foreign API Functions & Odin Helpers Used:
  - sdrplay_api_Open() -> ErrT
      Initializes communication with the local sdrplay_apiService daemon.
  - sdrplay_api_Close() -> ErrT
      Closes the API session cleanly.
  - sdrplay_api_GetDevices(devs: [^]DeviceT, numDevs: ^u32, maxDevs: u32) -> ErrT
      Enumerates connected USB SDRplay RSP receivers.
  - sdrplay_api_SelectDevice(device: ^DeviceT) -> ErrT
      Claims exclusive control of the chosen RSP device.
  - sdrplay_api_ReleaseDevice(device: ^DeviceT) -> ErrT
      Releases exclusive device ownership back to the daemon.
  - sdrplay_api_GetDeviceParams(dev: HANDLE, deviceParams: ^^DeviceParamsT) -> ErrT
      Retrieves mutable pointer to the device's live parameter struct.
  - sdrplay_api_Init(dev: HANDLE, callbackFns: ^CallbackFnsT, cbContext: rawptr) -> ErrT
      Starts asynchronous USB I/Q streaming and event callbacks.
  - sdrplay_api_Uninit(dev: HANDLE) -> ErrT
      Stops asynchronous USB streaming cleanly.
  - sdrplay_api_Update(dev: HANDLE, tuner: TunerSelectT, reason: ReasonForUpdateT,
                       reasonExt1: ReasonForUpdateExtension1T) -> ErrT
      Commits live frequency, gain, sample rate, antenna, or notch changes to hardware.
  - sdrplay_api_DebugEnable(dev: HANDLE, dbgLvl: DbgLvl_t) -> ErrT
      Configures SDK diagnostic logging level (disabled during interactive TUI operation).
  - error_string(err: ErrT) -> string
      Formats SDK error code as human-readable ASCII string.
  - hw_version_name(hw_ver: u8) -> string
      Maps hardware version byte (RSP1A, RSP1B, RSP2, RSPduo, RSPdx, RSPdx-R2) to name.
  - serial_string(dev: ^DeviceT) -> string
      Converts fixed C-string serial number array in DeviceT to Odin string.


================================================================================
9. LICENSE
================================================================================

This software and documentation are released under the MIT License. See the
LICENSE file in the project root directory for full license terms.
================================================================================
