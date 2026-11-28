# Nice RF Receiver in Odin - Signal detection and info gattering
I saw a nice old receiver model in a youtube video but it is to expensive, so I decided to make my own with a SDRplay.

## Description
First and fore most, this is a really nice and full featured receiver program made in Odin
for Linux with a SDRplay. It is also terminal based archaeological sub-noise RF signal detector,
blind modulation classifier, Portugal Citizen Band (CB 27 MHz) receiver, FM Broadcast Stereo
plus RDS decoder, CW Morse decoder and circular RAM IQ/WAV recorder for SDRplay SDR -
Software Defined Radio hardware. It has many modulations and many filters of bandwith,
and custom freq_start and freq_end of the filters, and it also has, 3 noise reduction filters,
and it also has a pass band filter on the final audio. I beleave that it's operational frequency range is from 10 kHz to 2 GHz.
And I tryed to make the best possible receiver that could make in terms of features and fine tune of the recepetion.
It can also detect signals much lower then the noise floor of the receiver, and classify and gather information about each signal. <br>
<br>
It has has the following demodulations:

1. AM  - Amplitude Modulation
2. SAM - Synchronous AM
3. FM_Mono - Frequency Modulation
3. FM_Stereo - Left and Right Channel
4. RDS_FM - Radio Data System
5. SSB - LSB - Single Side Band - Lower Side Band
6. SSB - USB - Single Side Band - Upper Side Band
7. CW - Continous Wave - Morse Code - With Decoder
8. PM - Phase Modulation 
9. ASK - Amplitude Shift Keying
10. FSK - Frequency Shift Keying
11. BPSK - Binary Phase Shift Keying
12. APSK - Amplitude and Phase Shift Keying
13. GFSK - Gausian Frequency Shift Keying
14. OFDM - Orthogonal Frequency Division Multiplexing 
15. QAM - Quadrature Amplitude Modulation
16. DSSS - Direct Sequence Spread Spectrum 
17. FHSS - Frequency Hopping Spread Spectrum

18. FT8 - Low Power Digital Messaging mode
19. WSPR - Low Power Wisper Propagation Report
20. RTTY - Digital Mode for Messaging 
21. PSK31 - Digital Mode for Messaging

## Screen Shoot

![./rf_receiver_image.png](rf_receiver_image.png)

## The story
Some 2 weeks ago, in a weekend, I saw some youtube videos about a radio
that I really liked, it's a old radio, it first came out 20 years back.
It weigts 20 Kg, and its only a receiver radio, just like the small ones
used by old people to ear futeboll. But the specs and the controlls of
this thing where just from another world!!! <br>
So I decided that I would buy one second hand, it is 20 years old technology
and weights 20 KG, the majority of people would not be interested in it,
so it should be really inexpensive! Right?<br>
Wrong!<br>
When it was new I beleave that it was sold for 14_000 to 20_000 euros.
But so are server computers and in second hand they are cheap! Right?
This is not the case with this Radio, it currently cost somewhere from
9_000 euros to 13_000 euros second hand! <br>
So, complettly out of my tiny budget!!!

## The dream radio

![https://wiki.radioreference.com/images/c/c1/Ic-r9500-front1.jpg](https://wiki.radioreference.com/images/c/c1/Ic-r9500-front1.jpg)<br>
<br>
<br>
ICOM IC_R9500 <br>
[https://wiki.radioreference.com/index.php/IC-R9500](https://wiki.radioreference.com/index.php/IC-R9500) <br>
<br>
There is a Portuguese saying, (I am not a hunter), that says: <br>
if you need to hunt you use a dog, if you dont have a dog, you use a cat, if you dont
have a cat you use a mouse.<br>
So I used what I had, a simple, cheap, but really nice SDR a SDRPlay that has 14 bits,
at sample rates from 2 Mega Samples Per Second to 6 Mega Samples Per Second. 
And that can sample even at 10 Mega Samples Per Second at 12 bit, if I am
not mistaken.

## Features
All DSP math, FFT/IFFT, windowing, drift-free polyphase FIR/IIR filters,
arbitrary-rate Catmull-Rom resamplers, radiometric spectrum integration,
OS-CFAR noise floor estimation, cyclostationary correlation, Marchenko_Pastur
eigenvalue decomposition, vocal cepstrum, multi_mode demodulation (including
19/38 kHz Stereo FM & 57 kHz IEC 62106 RDS), adaptive CW Morse decoding,
3 level MMSE-Wiener Stereo/Mono audio noise reduction, hysteresis RF squelch, and 6th order
Butterworth final audio bandpass filtering (`-36 dB/oct`),  is implemented 100% from scratch
in pure Odin using f64 and complex128 precision.

Audio playback uses Odin's built-in `vendor:miniaudio` library (48 kHz true
Stereo). Hardware capture uses the SDRplay API v3.15 Odin bindings.

For full mathematical theory, sub-noise trade-offs, use cases, and the complete
module by module data structure and API reference, see
`ARCHITECTURE_AND_REFERENCE.md` and `DESIGN_AND_DSP.md`.

## Key Capabilities

1. **SDRplay Flexible Front-End (2.0 to 10.0 MSPS, 14/12/10/8-bit, Port A/B/C & Auto FM Notch)**
   - Defaults to **6.0 MSPS (14 bit ADC)** and supports live switching (`S` or
     `--fs`) across ANY custom sample rate from `2.0 MSPS` to `10.0 MSPS` with
     exact ADC bit-depth tracking (`<=6.048: 14-bit`, `<=8.064: 12-bit`,
     `<=9.216: 10-bit`, `<=10.0: 8-bit`), legal analog IF filter selection, and
     4 point Catmull_Rom resampling to exact `24,000.000 Hz`.
   - Live Antenna Port switching (`A` or `--antenna A|B|C`) across RSPdx /
     RSPdx-R2 (SMA Port A, SMA Port B, BNC Port C) and RSP2.
   - **Automatic Portugal FM Broadcast Band-Stop Notch (`87.5 to 108.0 MHz`)**:
     automatically activates the SDRplay hardware FM reject filter whenever
     tuned outside Portugal's FM Broadcast band (`AUTO`), and disables it inside
     `87.5 to 108.0 MHz` (manual override via `N` or `--fm-notch auto|on|off`).
   - Unified **calibrated `-dBm`** signal power units everywhere (Header,
     Spectrum, Waterfall, Signal Table, Dossier, Squelch, and UTC Log):
     `P_dBm = P_dBFS + Total_GR_dB - 45.0 + cal_dbm_offset`.
   - Fixed Locked constant gain (Hardware AGC disabled by default for
     stationary sub-noise integration) with one-button optimal Auto-Gain
     calibration (`c` / `--auto-gain`) and automatic ADC overload guard.

2. **Sub Noise Signal Archaeology (`SNR < 0 dB`), 25 Mode Blind Classifier & Multi-Core Parallel IQ Engine**
   - Welch long time radiometric integration (`Gain_dB = 5 * log10( B * T )`),
     wide window OS_CFAR 35th percentile noise floor ( 512 bin / 7 segment median ),
     O( N ) matched bandwidth boxcar sweep with iterative CLEAN spectral peeling,
     SNR_wall_immune Nita_Gary Spectral Kurtosis, 1.46484375 Hz QRSS Zoom FFT,
     cyclostationary conjugate sideband coherence (AM vs NBFM vs SSB), complex
     IQ excess kurtosis, spectral entropy & Wiener flatness, vocal spectral
     tilt/skewness (USB vs LSB), real power cepstrum (`F0 = 85..300 Hz`),
     38-tone Goertzel CTCSS, and 8x8 Hermitian Marchenko-Pastur MME eigenvalues.
   - **Multi Core Parallel Per Signal Deep IQ Analysis**: maintains a persistent
     worker `thread.Pool` automatically sized to ALL CPU cores (`os.get_processor_core_count()`,
     e.g., **24 threads on Intel Core Ultra 9 285K**, configurable via `--threads <1..64>`).
     Every signal discovered anywhere inside the rolling wideband IQ buffer --
     both above AND below the thermal noise floor -- is channelized, filtered,
     and analyzed concurrently across all cores using:
     - Local CFAR squared-carrier `|FFT(z^2)|` and `|C20|/C21` non-circularity (`BPSK`, `ASK`, `DSSS`)
     - Local CFAR 4th power `|FFT(z^4)|` and `|C40|/C21^2` cumulants (`QAM`)
     - Radial amplitude histogram dual-ring geometry (`APSK` vs `ASK`)
     - FM discriminator baseband `+6 dB/oct` slope (`PM` vs `NBFM`)
     - Instantaneous frequency bimodality, 3 tap transition jerk and PSD compactness (`FSK` vs `GFSK`)
     - Cyclic Prefix lag autocorrelation peak (`OFDM`)
     - 2D STFT sparse frequency-hop tracking + multi-hop comb bridging (`FHSS`)
   - Blindly classifies and demodulates **25 modulation classes** in exact order:
     - **Existing Modes First**: `AM`, `SYNC-AM`, `NBFM`, `WBFM` (Mono and Stereo),
       `USB`, `LSB`, `SSB(?)`, `CW-MORSE` (with WPM), `FT8`, `WSPR`, `RTTY`,
       `PSK31`, `DIGITAL`, `CARRIER`, `SUB-NOISE`
     - **10 Extended Modes (exact order)**: `PM`, `FSK`, `ASK`, `APSK`, `BPSK`,
       `GFSK`, `OFDM`, `DSSS`, `FHSS`, `QAM`
     with exact `[f_start, f_stop]`, calibrated power in `-dBm`, SNR, Z-score,
     and 50 ms ON/OFF timelines.

3. **WBFM Stereo (19/38 kHz Pilot PLL) + IEC 62106 RDS (57 kHz) + CW Morse Decoder**
   - **WBFM Mono and WBFM Stereo**: coherent 19 kHz Pilot PLL, 38 kHz synchronous
     `(L - R)` matrix with smooth stereo/mono blending, and 50 us EU deemphasis.
   - **Live RDS Decoder**: coherent `3 * phi_19k` (or free 57 kHz) BPSK Costas
     loop, differential Manchester 1187.5 bps matched filter, exact CRC_10
     syndrome sync (`g(x) = 0x5B9`, offsets A/B/C/C'/D), decoding `PI`, `PTY`
     (European 32 type table), 8-char `PS` station name, 64 char `RadioText`,
     `TP/TA` flags, and `AF` alternative frequencies.
   - **Real Time CW Morse Code Decoder**: 700 Hz quadrature envelope detector +
     adaptive 5..48 WPM dit/dah tracker + full ITU table, rendered live on the
     bottom line of the terminal whenever tuned to CW (`z` clears tape).

4. **Precision Tuning, Custom Filters, Final Audio Bandpass, Squelch and 3 Level NR**
   - **Dedicated Portugal CB (27 MHz, 40 CEPT PR 27 Channels)** with Zero-IF LO
     in the `27.195 MHz` RC gap and direct channel stepping (`,`, `.`, `#`) in
     both CB and Scan modes.
   - **Phase Continuous Clarifier (RIT)**: `1`/`2` fine-tune (`+/-5 kHz`, zero
     audio stutter, ideal for LSB/USB voice), `3` cycles step (`10/25/50/100/250/1000 Hz`),
     `0` resets to `0 Hz`.
   - **RF Power Squelch (`-dBm`)**: adjacent keys `i`/`o` (`-/+2 dB`, 2 dB
     hysteresis, 220 ms hang, click-free gate), `I`/`O` instant toggle.
   - **Visual RF Filter Bandwidth Walls and Live Edge Adjustment (`7`/`8`, `J`/`K` or `&`/`*`, `9`, `!`)**:
     draws solid left/right Braille filter walls (`freq_start .. freq_end`) + top
     passband bracket directly on the live Power Spectrum (for both default and
     custom filters), with single-key visual sliding of `freq_start` (`7`/`8` or
     `Ctrl+Left/Right`) and `freq_end` (`J`/`K`, `&`/`*`, or `Alt+Left/Right`) plus
     centered Spectrum/Waterfall Zoom (`!`/`|`: `1x -> 4x -> 16x -> 64x`).
   - **Per Band Custom Filter and Adjacent Channel Rejector (`F` / `--filter-bw`)**:
     optional 129-255 tap linear-phase Blackman-Harris complex FIR (`80 Hz..240 kHz`)
     supporting centered BW, symmetric/asymmetric RF & audio passbands (`freq_start..freq_end`
     in Hz/kHz/MHz), plus 1 key FM-DX `80 kHz` (`n`), Cut Right Neighbor (`r`), and
     Cut-Left Neighbor (`l`) with automatic Stereo->Mono clean fallback on tight FM cuts,
     remembered independently for each RF band.
   - **Final Stage Stereo Audio Bandpass Filter (`4`/`5` & `Shift+4`/`Shift+5`)**:
     6th-order Butterworth HPF (`freq_start`) + LPF (`freq_end`, `-36 dB/oct`)
     placed immediately before final audio output & WAV ring recorder, showing
     live `[freq_start .. freq_end Hz]` limits on screen (`6` toggles ON/OFF).
   - **Anti Pop Micro Fade_Out / Fade_In (`~18 ms` total)**: smooth raised cosine
     DAC & demodulator transition ramp automatically suppresses pops, clicks, and
     low frequency booms whenever stepping frequency or switching modulation while
     keeping transitions crisp and perceptible.
   - **Peak-Lock Frequency Seek (`(` / `)` or `Shift+Left` / `Shift+Right` or `\` / `/`)**:
     scans forward or backward across the spectrum (automatically hopping tiles on
     wide multi tile bands like Portugal FM `87.5-108 MHz`), climbs across the
     next signal lobe to its exact strongest peak point (sub-bin parabolic lock),
     and stops automatically right on that peak (`Esc` cancels multi tile seek).
   - **TOML 10,000 Memory Bank (`M`, `P`/`y`, `:`) and Easy Startup Reset (`R`)**:
     stores up to **10,000 distinct memories** in standard TOML (`rf_memories.toml`,
     configurable via `--memories`), each saving frequency, clarifier, modulation,
     sample rate, antenna port, gain/LNA/IF GR, FM notch, squelch, NR, custom
     filter, final audio BPF, plus a 1 line **Name** and 1 line **Description**.
     Recall any memory immediately from the shell command line with `<num> M`
     (e.g. `./nice_rf_receiver.exe 42 M`) or inside the TUI via `M` / `:` (`42 M`),
     and press `R` anytime to reset cleanly back to the exact known startup state!
   - **3 Level Stereo & Mono Audio Noise Reduction (`f`)**: `OFF`, `L1_LIGHT` (~12 dB),
     `L2_MEDIUM` (~20 dB + 50/100 Hz notch), `L3-HEAVY` (~30 dB MMSE Wiener + gate);
     runs in full hifi Stereo on WBFM Stereo/Mono as well as all narrowband modes.

5. **Circular RAM Recorders (16/32 GB IQ & 1 GB 48 kHz Stereo WAV) plus IQ Replay**
   - **16 GB / 32 GB Circular RAM IQ Buffer (`D`, `d`, `e`)**: instant
     demandpaged Linux `mmap` circular storage (`4 bytes/sample`, ~11m56s for
     16 GB / ~23m52s for 32 GB at 6.0 MSPS). Dumps chronologically to
     `/dev/shm/<name>.iq_<samp_rate>_<bits>bit` (with 64 byte `RFIQ0001` header)
     and replays any saved `.iq_*` file seamlessly in real time (`e` or `--replay`).
   - **1 GB 48 kHz Stereo Audio Circular RAM Buffer (`V`, `v`)**: demand paged
     1 GiB circular PCM storage holding up to **5,592.4 s = 1h 33m 12s (93.2 min)**
     with live duration & max-capacity readout; exports standard 48 kHz 16-bit
     Stereo `.wav` to `/dev/shm/<name>.wav` or any custom disk path.

6. **Plain Text plus Unicode Braille UI (Full HD and 4K) and Full Screen Manual (`h`)**
   - Zero ANSI color bloat and zero ncurses dependency; adapts via `TIOCGWINSZ`.
   - 2x4 sub-pixel Power Spectrum (`-dBm`) plus 9 level calibrated `-dBm`/Sub-Noise
     Braille Waterfall plus scrollable full-screen help manual (`h` / `?`).


## Requirements & Build

- Odin compiler (`odin`) with `vendor:miniaudio` built (`vendor/miniaudio/lib/miniaudio.a`).
  If not yet built on your machine, run once:
  ```bash
  $(odin root)/vendor/miniaudio/src/build_miniaudio.sh
  ```
- SDRplay API v3.15 (`libsdrplay_api.so` in `/usr/lib/`) and `sdrplay_apiService`
  running for live hardware mode (`--sim` and `--replay` work without hardware).

```bash
cd rf_receiver_contact_detector
make            # Build optimized binary (nice_rf_receiver.exe, -o:speed)
make self-test  # Run all 10 built-in DSP, 24-core 10-mode & -dBm MDS self-test suites
make test       # Run Odin memory-tracked test suite (10/10 tests, 0 leaks)
```

---

## Complete Command-Line Options (`./nice_rf_receiver.exe [options]`)

Every option supported directly after the executable call `./nice_rf_receiver.exe`:

| Option | Default | Description |
| --- | --- | --- |
| `--cb` | active | Start in Portugal Citizen Band mode (`26.965-27.405 MHz`, 40 CEPT PR 27 channels, CH19 default) |
| `--band <name>` | `cb` | Load predefined band: `cb`, `80m`, `40m`, `20m`, `10m`, `fm`, `air`, `2m`, `marine`, `pmr446` |
| `--start <MHz>` | `26.960` | Wideband scan start frequency in MHz (switches mode to Wideband Scan) |
| `--stop <MHz>` | `27.410` | Wideband scan stop frequency in MHz (switches mode to Wideband Scan) |
| `--freq <MHz>` | band default | Initial audio tune frequency in MHz (e.g. `--freq 27.185` or `--freq 97.4`) |
| `--sim` | `false` | Use built-in calibrated `complex128` RF simulator (includes sub-noise signals; no SDR hardware needed) |
| `--self-test` | `false` | Run all 10 built-in DSP, decoder, 24 core 10 mode and calibrated `-dBm` MDS self test suites and exit |
| `--bench-300s` | `false` | Run full 300 second (5 min) maximum integration `-dBm` MDS benchmark across all 22 modulations + AWGN control |
| `--fs <2.0..10.0>` | `6.0` | Custom SDRplay ADC sample rate in MSPS (`<=6.0:14b`, `<=8.0:12b`, `<=9.2:10b`, `10.0:8b`) |
| `--antenna <A\|B\|C>` | `A` | Select physical SDRplay antenna input port: `A` (or `PORT-A`/`1`), `B` (`2`), `C` (`3`/BNC Hi-Z) |
| `--filter-bw <BW\|lo-hi>` | `OFF` | Enable Custom Filter on startup band: centered BW (`300`, `2.4k`, `80k`, `150k`) or passband (`300-2800`, `-95k..+25k`, `98.22-98.33`) |
| `--auto-gain` | `false` | Auto calibrate optimal `FIXED-LOCK` IF GR plus RF LNA with ADC headroom margin immediately at startup |
| `--gr <20..59>` | `32` | Fixed IF gain reduction in dB (`20..59`; lower value = higher IF gain) |
| `--lna <0..27>` | `1` | Fixed RF LNA attenuation index (`0` = maximum RF sensitivity) |
| `--agc` | `false` | Enable SDRplay hardware AGC (NOT recommended for sub noise radiometric integration) |
| `--ppm <val>` | `0.0` | Reference crystal frequency calibration offset in PPM |
| `--cal-dbm <dB>` | `0.0` | Optional user additive calibration trim in dB (`-60..+60 dB`) for `-dBm` power readout |
| `--fm-notch <auto\|on\|off>` | `auto` | Portugal FM Broadcast (`87.5-108 MHz`) hardware notch policy (`auto`/`a`, `on`/`1`, `off`/`0`) |
| `--refresh <0.5..5.0>` | `1.0` | Spectrum & Braille waterfall redraw cadence in seconds (`1` or `2` typical) |
| `--zoom <1\|4\|16\|64>` | `1` | Visual Spectrum & Waterfall zoom factor centered around the tuned signal & filter walls |
| `--integ <1..300>` | `10.0` | Radiometric Welch plus QRSS integration window in seconds (`2, 5, 10, 30, 60, 90, 120, 150, 180, 240, 300 s`) |
| `--sort <freq\|power\|mod>` | `freq` | Signal list table sort order: `freq` (ascending Hz), `power` (descending SNR/dBm), `mod` (class) |
| `--nr <0..3>` | `1` | 3-level Ephraim-Malah audio noise reduction: `0`=Off, `1`=Light (~12 dB), `2`=Med (~20 dB), `3`=Heavy (~30 dB) |
| `--audio-bpf <lo-hi>` | `OFF` | Enable final stage 6th order Butterworth (`-36 dB/oct`) stereo audio BPF in Hz (e.g. `--audio-bpf 100-4500`) |
| `--squelch <dBm>` | `OFF` | Enable calibrated RF power squelch gate at threshold in `-dBm` (`-140..0`, e.g. `--squelch -95`) |
| `--iq-ring <1..64>` | `0` (OFF) | Enable demand-paged `mmap` circular RAM IQ recorder in GiB (`16` or `32` recommended) |
| `--audio-ring` | `false` | Enable 1 GiB 48 kHz Stereo WAV circular RAM audio recorder on startup (max `93m12s`) |
| `--replay <path>` | none | Load and loop-replay a recorded `.iq_<samp_rate>_<bits>bit` capture file from `/dev/shm` or disk |
| `--memories <file>` | `rf_memories.toml` | Custom TOML v1.0 memory bank file path (supports up to `10,000` distinct memory slots) |
| `--mem <1..10000>` / `-M <slot>` | `0` (none) | Recall saved TOML memory slot immediately on startup (restores freq, demod, gain, filters & HW) |
| `<num> M` / `<num>M` | none | Quick positional CLI memory recall shortcut (e.g. `./nice_rf_receiver.exe 42 M` or `./nice_rf_receiver.exe 42M`) |
| `--threads <1..64>` | auto (all cores) | Number of CPU worker threads for parallel wideband IQ modulation classification (e.g. `24` on Core Ultra 9 285K) |
| `--no-audio` | `false` | Disable `vendor:miniaudio` 48 kHz stereo audio playback |
| `--log <file>` | `rf_contacts.log` | Enable live UTC millisecond signal discovery & ON/OFF contact logging to `<file>` (powers in `-dBm`) |
| `--plain` | `false` | Plain text output without terminal cursor-home/screen-clear escape codes |
| `--headless <sec>` | `0` (TUI) | Run non-interactive capture for `<sec>` seconds, print final Braille report frame, and exit |
| `--help` / `-h` | -- | Print complete command-line usage reference and exit |


## Measured Calibrated `-dBm` Detection and Blind Classification Performance (`T = 2..3 s` vs `T = 300 s`)

Measured directly across all **22 tested modulations** (existing modes first, followed by the
10 extended modulations in exact order `PM, FSK, ASK, APSK, BPSK, GFSK, OFDM, DSSS, FHSS, QAM`)
using both the fast self-test sweep (`./nice_rf_receiver.exe --self-test`, `T = 2..3 s`) and the
full **5 minute (`T = 300 s`) maximum integration benchmark** (`./nice_rf_receiver.exe --bench-300s`,
`M_eff = 14,281` independent Welch frames at `600 kS/s`, `879` QRSS Zoom frames at `1.4648 Hz` RBW,
**`0` false alarms** over `300 s` pure-AWGN control at `Z >= 4.6`) across all 24 CPU cores.
**MDS** is the Minimum Detectable Signal.

**Calibration Reference:** Realistic 50 ohm SDRplay RSPdx 14-bit Fixed Lock noise floor
`N0 = -156.8 dBm/Hz` (`-122.8 dBm` thermal noise inside a `2.5 kHz` reference channel;
`noise_sigma = 2.5e-5 @ 600 kS/s`, `Total_GR = 35 dB -> dbm_offset = -10.0 dB`, `Z >= 4.6`
detection threshold; narrowband modes calibrated to standard `2.5 kHz` amateur reference
bandwidth; wideband modes calibrated to occupied channel bandwidth).

| # | Modulation | Nominal BW | `T=2..3s` Detect MDS | `T=2..3s` Blind Class | **`T=300s` Detect MDS (5 min)** | **`T=300s` Blind Class (5 min)** | `300s` Gain (`Z` @ MDS) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| 1 | `AM` | 6,000 Hz | -139.0 dBm (`-20 dB`) | -121.0 dBm (`-2 dB`) | **-149.0 dBm** (`-30.0 dB`) | **-135.0 dBm** (`-16.0 dB`) | `+10 dB` det / `+14 dB` cls (`Z=6.5`) |
| 2 | `SYNC-AM` | 6,000 Hz | -143.0 dBm (`-24 dB`) | -123.0 dBm (`-4 dB`) | **-151.0 dBm** (`-32.0 dB`) | **-121.0 dBm** (`-2.0 dB`) | `+8 dB` det (`Z=5.1`) |
| 3 | `NBFM` | 8,000 Hz | -133.8 dBm (`-16 dB`) | -125.8 dBm (`-8 dB`) | **-143.8 dBm** (`-26.0 dB`) | **-127.8 dBm** (`-10.0 dB`) | `+10 dB` det / `+2 dB` cls (`Z=6.0`) |
| 4 | `WBFM` | 120,000 Hz | -122.0 dBm (`-16 dB`) | -108.0 dBm (`-2 dB`) | **-142.0 dBm** (`-36.0 dB`) | **-122.0 dBm** (`-16.0 dB`) | `+20 dB` det / `+14 dB` cls (`Z=6.6`) |
| 5 | `USB` | 2,400 Hz | -138.8 dBm (`-16 dB`) | -128.8 dBm (`-6 dB`) | **-146.8 dBm** (`-24.0 dB`) | **-134.8 dBm** (`-12.0 dB`) | `+8 dB` det / `+6 dB` cls (`Z=5.8`) |
| 6 | `LSB` | 2,400 Hz | -134.8 dBm (`-12 dB`) | -132.8 dBm (`-10 dB`) | **-144.8 dBm** (`-22.0 dB`) | **-134.8 dBm** (`-12.0 dB`) | `+10 dB` det / `+2 dB` cls (`Z=6.7`) |
| 7 | `CW-MORSE` | 120 Hz | -142.8 dBm (`-20 dB`) | -124.8 dBm (`-2 dB`) | **-150.8 dBm** (`-28.0 dB`) | **-134.8 dBm** (`-12.0 dB`) | `+8 dB` det / `+10 dB` cls (`Z=6.4`) |
| 8 | `FT8` | 50 Hz | -140.8 dBm (`-18 dB`) | -138.8 dBm (`-16 dB`) | **-150.8 dBm** (`-28.0 dB`) | **-148.8 dBm** (`-26.0 dB`) | `+10 dB` det / `+10 dB` cls (`Z=6.6`) |
| 9 | `WSPR` | 6 Hz | -140.8 dBm (`-18 dB`) | -140.8 dBm (`-18 dB`) | **-150.8 dBm** (`-28.0 dB`) | **-150.8 dBm** (`-28.0 dB`) | `+10 dB` det / `+10 dB` cls (`Z=5.9`) |
| 10 | `RTTY` | 260 Hz | -136.8 dBm (`-14 dB`) | -136.8 dBm (`-14 dB`) | **-148.8 dBm** (`-26.0 dB`) | **-138.8 dBm** (`-16.0 dB`) | `+12 dB` det / `+2 dB` cls (`Z=6.0`) |
| 11 | `PSK31` | 65 Hz | -142.8 dBm (`-20 dB`) | -130.8 dBm (`-8 dB`) | **-150.8 dBm** (`-28.0 dB`) | **-132.8 dBm** (`-10.0 dB`) | `+8 dB` det / `+2 dB` cls (`Z=5.5`) |
| 12 | `CARRIER` | 40 Hz | -140.8 dBm (`-18 dB`) | -134.8 dBm (`-12 dB`) | **-150.8 dBm** (`-28.0 dB`) | **-136.8 dBm** (`-14.0 dB`) | `+10 dB` det / `+2 dB` cls (`Z=6.6`) |
| 13 | **`PM`** | 6,000 Hz | -135.0 dBm (`-16 dB`) | -115.0 dBm (`+4 dB`) | **-149.0 dBm** (`-30.0 dB`) | **-115.0 dBm** (`+4.0 dB`) | `+14 dB` det (`Z=7.0`) |
| 14 | **`FSK`** | 6,000 Hz | -133.0 dBm (`-14 dB`) | -111.0 dBm (`+8 dB`) | **-145.0 dBm** (`-26.0 dB`) | **-111.0 dBm** (`+8.0 dB`) | `+12 dB` det (`Z=6.6`) |
| 15 | **`ASK`** | 3,000 Hz | -138.0 dBm (`-16 dB`) | -118.0 dBm (`+4 dB`) | **-148.0 dBm** (`-26.0 dB`) | **-118.0 dBm** (`+4.0 dB`) | `+10 dB` det (`Z=6.4`) |
| 16 | **`APSK`** | 4,500 Hz | -132.3 dBm (`-12 dB`) | -110.3 dBm (`+10 dB`) | **-142.3 dBm** (`-22.0 dB`) | **-116.3 dBm** (`+4.0 dB`) | `+10 dB` det / `+6 dB` cls (`Z=5.3`) |
| 17 | **`BPSK`** | 3,500 Hz | -131.4 dBm (`-10 dB`) | -129.4 dBm (`-8 dB`) | **-143.4 dBm** (`-22.0 dB`) | **-125.4 dBm** (`-4.0 dB`) | `+12 dB` det (`Z=6.7`) |
| 18 | **`GFSK`** | 5,500 Hz | -131.4 dBm (`-12 dB`) | -109.4 dBm (`+10 dB`) | **-143.4 dBm** (`-24.0 dB`) | **-109.4 dBm** (`+10.0 dB`) | `+12 dB` det (`Z=5.8`) |
| 19 | **`OFDM`** | 17,000 Hz | -126.5 dBm (`-12 dB`) | -114.5 dBm (`+0 dB`) | **-136.5 dBm** (`-22.0 dB`) | **-118.5 dBm** (`-4.0 dB`) | `+10 dB` det / `+4 dB` cls (`Z=6.9`) |
| 20 | **`DSSS`** | 26,000 Hz | -126.7 dBm (`-14 dB`) | -114.7 dBm (`-2 dB`) | **-136.7 dBm** (`-24.0 dB`) | **-120.7 dBm** (`-8.0 dB`) | `+10 dB` det / `+6 dB` cls (`Z=3.4`) |
| 21 | **`FHSS`** | 28,000 Hz | -124.3 dBm (`-12 dB`) | -124.3 dBm (`-12 dB`) | **-138.3 dBm** (`-26.0 dB`) | **-124.3 dBm** (`-12.0 dB`) | `+14 dB` det (`Z=4.6`) |
| 22 | **`QAM`** | 5,000 Hz | -129.8 dBm (`-10 dB`) | -113.8 dBm (`+6 dB`) | **-141.8 dBm** (`-22.0 dB`) | **-113.8 dBm** (`+6.0 dB`) | `+12 dB` det (`Z=5.5`) |

> **Long-Integration Scaling (`2 s .. 300 s`, keys `t` / `T` or `--integ 300`):** Raising
> integration from `2..3 s` to `300 s` (`90, 120, 150, 180, 240, 300 s`) lowers radiometric
> detection MDS by **`+8 to +14 dB`** on narrowband/digital signals (down to **`-149..-151 dBm`** /
> **`-28..-32 dB SNR`**) and **`+20 dB`** on wideband FM (`-142.0 dBm` / `-36.0 dB SNR`), with
> **0 false alarms** verified over a full 5-minute pure-AWGN control. Spectral/QRSS-classified
> modes (`WSPR`, `FT8`, `AM`, `WBFM`, `CW-MORSE`, `USB/LSB`, `RTTY`) also gain **`+6 to +14 dB`**
> deeper blind classification, while single-window rolling-IQ modes (`PM`, `FSK`, `ASK`, `GFSK`,
> `QAM`) detect down to `-141.8..-149.0 dBm` and report `SUB-NOISE` until signal energy enters
> the rolling `0.87 s` (`524,288`-sample) deep-IQ classification window.

## Usage Examples

```bash
# 1. Live SDRplay Portugal CB (auto FM notch ON, optimal Fixed Gain, 1s refresh)
./nice_rf_receiver.exe --cb --auto-gain --refresh 1 --log cb_portugal.log

# 2. Live SDRplay Portugal FM Broadcast Stereo + RDS (auto FM notch OFF)
./nice_rf_receiver.exe --band fm --freq 89.5 --auto-gain --audio-ring

# 3. Recall saved TOML Memory #42 directly from the command line (`<num> M`)
./nice_rf_receiver.exe 42 M

# 4. Live SDRplay with 16 GB IQ circular RAM recorder & custom 2.4 kHz filter on 40m
./nice_rf_receiver.exe --band 40m --fs 2.4 --antenna C --filter-bw 2.4k --iq-ring 16 --auto-gain

# 5. Replay a dumped IQ capture from /dev/shm/
./nice_rf_receiver.exe --replay /dev/shm/capture.iq_6000000_14bit

# 6. Built-in calibrated RF simulator (Portugal CB with sub-noise signals & audio BPF)
./nice_rf_receiver.exe --sim --cb --audio-bpf 300-2800 --refresh 1
```


## Complete Interactive Keybindings (Press `h` In App for Full Screen Manual)

| Key | Action |
| --- | --- |
| `h` / `H` / `?` | **Full-Screen Manual & Complete Keybindings Reference** (scrollable on compact screens) |
| `1` / `2` | **Clarifier Fine-Tune DOWN / UP** (phase-continuous RIT, zero glitch; ideal for LSB/USB!) |
| `3` | **Cycle Clarifier Fine Step** (`10 -> 25 -> 50 -> 100 -> 250 -> 1000 Hz`; default `25 Hz`) |
| `0` | **Reset Clarifier** smoothly back to `0 Hz` |
| `i` / `o` | **Decrease / Increase RF Power Squelch** (`-/+2 dB` in `-dBm`; `o` smart-starts at `floor+2`) |
| `I` / `O` (Shift+i/o) | **Instant Squelch ON / OFF toggle** (2 dB hysteresis + 220 ms voice hang) |
| `4` / `5` | **Final Audio Bandpass `freq_start` DOWN / UP** (immediately before audio output!) |
| `$` / `%` (Shift+4/5) | **Final Audio Bandpass `freq_end` DOWN / UP** (6th-order Butterworth, `-36 dB/oct`) |
| `6` | **Toggle Final Audio Bandpass ON / OFF** (`Z` resets to `250..3200 Hz`) |
| `z` | **Clear CW Morse decoded character tape** on bottom line |
| `7` / `8` (`Ctrl+Left/Right`) | **Visually Slide Tuned RF Filter `freq_start` (Left wall `[`) LEFT / RIGHT** live on spectrum |
| `J` / `K` (`&`/`*`, `Alt+L/R`) | **Visually Slide Tuned RF Filter `freq_end` (Right wall `]`) LEFT / RIGHT** live on spectrum |
| `9` | **Toggle Tuned RF Custom Filter ON / OFF** (remembers visually adjusted `freq_start..freq_end`) |
| `!` / `\|` (or `~`) | **Cycle Visual Spectrum & Waterfall Zoom** around tuned signal (`1x -> 4x -> 16x -> 64x`) |
| `F` (Shift+f) | **Per-Band Custom Filter & Passband Designer** (OFF, 300Hz..150kHz, `[n]` 80kHz FM-DX, `[r]`/`[l]` Cut Right/Left Neighbor, `[e]` BW/`lo-hi`, `[p]` `freq_start`/`freq_end`) |
| `S` (Shift+s) | **Custom Sample Rate & ADC Bit-Depth Selector** (`2.0..10.0 MSPS`: 14/12/10/8-bit) |
| `A` (Shift+a) | **Switch Antenna Port live**: `Port-A -> Port-B -> Port-C` |
| `N` (Shift+n) | **Cycle FM Broadcast Notch (87.5-108 MHz)**: `AUTO -> ON -> OFF` |
| `D` (Shift+d) | **Cycle Circular RAM IQ Recorder**: `OFF -> 16 GB -> 32 GB` (demand paged `mmap`) |
| `d` | **Dump IQ Circular Buffer** to `/dev/shm/<name>.iq_<samp_rate>_<bits>bit` |
| `e` / `E` | **Load & Replay `.iq_*` file** from disk / `/dev/shm/` (empty stops replay -> live SDR) |
| `V` (Shift+v) | **Toggle 1 GB 48 kHz Stereo WAV Circular Buffer** (`ON / OFF`, max `93m12s`) |
| `v` | **Save 1 GB Audio Circular Buffer as `.wav`** (`/dev/shm/<name>.wav` or custom disk path) |
| `(` / `)` (`Shift+L/R`, `\` / `/`) | **Peak-Lock Frequency Seek Backward / Forward**: finds next signal & stops on its strongest peak (`Esc` cancels) |
| `M` (Shift+m) | **Recall / Browse TOML Memory Bank (`1..10000`)**: type `42` or `42 M`, or press Enter to browse all |
| `P` (or `y`) | **Save / Program Memory**: stores current freq, modulation & ALL settings + Name + Description to TOML |
| `:` | **Quick TUI Command Line**: type `42 M` (recall), `list`, `reset`, `seek+`, `seek-` |
| `R` (Shift+r) | **Reset to Known Startup State**: restores exact startup freq, band, gain, demod, filters & hardware |
| `,` / `.` | Step Portugal CB channel Down / Up (`CH01..CH40`, works in CB and Scan modes) |
| `#` | Direct Portugal CB channel jump (`1..40`) |
| `g` / `G` | Direct Go-To: frequency (`27.185`, `14074k`), CB channel (`ch19`), range (`14.0-14.35`), or memory (`42 M`) |
| `B` (Shift+b) | Band Preset selector (`1..9, 0`: CB, 80m, 40m, 20m, 10m, FM, Air, 2m, Marine, PMR446) |
| `c` | **One-button Auto-Calibrate Optimal FIXED-LOCK Gain + LNA** (with ADC headroom margin) |
| `C` (Shift+c) | Reset radiometric integration & QRSS zoom baseline without changing gain |
| `j` / `k` (`Down`/`Up`, `n`/`p`) | Jump to Next / Previous detected signal |
| `m` | Cycle Demodulator (`AUTO->AM->SYNC-AM->NBFM->WBFM-MONO->WBFM-STEREO->USB->LSB->CW->PM->FSK->ASK->APSK->BPSK->GFSK->OFDM->DSSS->FHSS->QAM`, smooth micro-fade) |
| `f` | Cycle 3 Level Stereo & Mono Audio NR (`OFF -> L1-LIGHT -> L2-MEDIUM -> L3-HEAVY`; active on WBFM Stereo/Mono & narrowband) |
| `u` / `U` / `Space` | Mute / Unmute audio output |
| `+` / `=` and `-` / `_` | Increase / Decrease audio volume (`0%..300%`) |
| `s` | Cycle signal list sort (`FREQ -> POWER/SNR -> MODULATION`) |
| `r` | Toggle display and waterfall refresh interval (`1 s <-> 2 s`) |
| `t` / `T` | Cycle radiometric integration window Forward / Backward (`2, 5, 10, 30, 60, 90, 120, 150, 180, 240, 300 s`) |
| `w` / `W` | Toggle 9 level Braille waterfall (`SUB-NOISE + FULL dBm` <-> `LINEAR FULL dBm`) |
| `b` | Toggle time-domain RF impulse noise blanker (`ON` / `OFF`) |
| `a` | Toggle gain policy (`FIXED-LOCK` optimal <-> `HW-AGC`) |
| `[` / `]` | Decrease / Increase fixed IF gain reduction (`gRdB` `-/+2 dB`) |
| `{` / `}` | Decrease / Increase fixed RF LNA state (`-/+1`) |
| `l` | Toggle live UTC millisecond signal and ON/OFF contact file logging (`PWR_DBM`) |
| `Tab` | Switch between Portugal CB mode and Wideband Scan mode |
| `L` (Shift+l) | Lock / Unlock frequency tile in multi-hop wideband scans |
| `<` / `>` (`Left`/`Right`) | Coarse_tune audio DDC by `-/+1 kHz` (`-/+10 kHz` in WBFM) with smooth anti_pop micro_fade |
| `x` / `X` | Clear detected signal table & restart integration |
| `q` / `Q` / `Ctrl-C` | Quit cleanly (restores terminal, unmaps rings, closes audio, SDRplay and log) |


## Project Structure (<= 25 Files Total)

```
rf_receiver_contact_detector/
  Makefile                       Build, test, live, and simulator targets (nice_rf_receiver.exe)
  DESIGN_AND_DSP.md              Concise DSP architecture and gain policy notes
  ARCHITECTURE_AND_REFERENCE.md  Exhaustive architecture, DSP theory, pros/cons and full API reference
  sdrplay_api/
    sdrplay_api.odin             SDRplay API v3.15 Odin bindings (verbatim, only the bindings file)
  src/
    main.odin                    CLI (<num> M), pipeline, peak-lock seek, startup reset, event loop
    config.odin                  Constants, enums, presets, dBm calibration, configuration
    fft.odin                     From-scratch Radix-2 FFT/IFFT, windows, Goertzel
    filters.odin                 NCO, DC/IQ balance, blanker, polyphase FIR, Biquads, cubic resamplers, DDC
    spectrum.odin                Welch PSD, OS-CFAR floor, SK, Matched-BW, QRSS Zoom, Peak-Lock Seek
    stats_archaeology.odin       Cyclostationary AM/FM, Cumulants C20/C40, FFT(z^2)/FFT(z^4), CP-OFDM, DSSS, STFT-FHSS, MME, CTCSS
    classifier.odin              Transparent 25 class blind modulation and digital mode classifier
    tracker.odin                 CLEAN spectral peeling, 24-core parallel IQ pool, 50 ms ON/OFF timeline
    cb_portugal.odin             Portugal / CEPT PR 27 40 channel CB plan & metrics
    demodulator.odin             AM, Sync-AM, FM/WBFM Stereo, SSB, CW + PM/FSK/ASK/APSK/BPSK/GFSK/OFDM/DSSS/FHSS/QAM
    decoders.odin                FM Stereo 19/38 kHz PLL, IEC 62106 RDS 57 kHz, CW Morse decoder, Final Audio BPF
    audio_nr.odin                3 level audio noise reduction (Biquads + MMSE Wiener STFT)
    audio_out.odin               vendor:miniaudio 48 kHz Stereo playback plus 18 ms anti_pop micro fade
    recorder.odin                16/32 GB IQ circular RAM ring + dump/replay & 1 GB 48 kHz Stereo WAV ring
    sdr_input.odin               SDRplay 2 to 10 MSPS Port A/B/C driver, auto FM notch, auto-gain and overload guard
    simulator.odin               Calibrated sub-noise RF I/Q simulator (all 22+ analog and digital modulations)
    logger.odin                  UTC millisecond contact logger and persistent TOML 10,000 memory bank
    ui_braille.odin              Plain-text plus Unicode Braille UI, Memory Browser and full screen manual
    tests.odin                   10-group comprehensive DSP, 24 core 10 mode and calibrated -dBm MDS test suite
```

## License

MIT OpenSource License.

## Have fun
Best regards,<br>
Joao Carvalho
