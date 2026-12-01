// SDRplay RSP Hardware Driver (6.0 MSPS 14-bit Mode, Antenna Port A)
//
// Uses the SDRplay API v3.15 Odin bindings (../sdrplay_api/sdrplay_api.odin).
//
// Hardware Configuration Highlights:
//   - Sample Rate: 6,000,000 Hz (maximum bandwidth where SDRplay RSP ADC runs
//     at full 14-bit resolution; above 6.048 MSPS ADC drops to 12/10/8 bits!)
//   - Antenna:     Port A selected explicitly across RSPdx / RSPdx-R2 / RSP2 / RSPduo
//   - IF Filter:   BW_1_536 for CB/narrow spans (<= 1 MHz), BW_5_000 for wideband
//   - Notches:     FM broadcast (85-108 MHz) & DAB notches auto-enabled below 65 MHz
//                  to prevent strong local broadcast stations from desensing HF/CB!
//   - Gain Policy: Fixed-Locked Manual Gain (AGC DISABLED) by default so the
//                  radiometric noise baseline remains stationary during sub-noise
//                  integration, guarded by an automatic PowerOverload backoff!

package main

import "base:runtime"
import "core:fmt"
import "core:math"
import "core:sync"
import "core:time"

import sdr "../sdrplay_api"

// Compact 4-byte wire-format pair of signed 16-bit I and Q samples from SDRplay ADC.
Raw_IQ_Pair :: struct {
	i : i16,
	q : i16,
}

// Complete SDRplay RSP hardware driver state, lock-free SPSC capture ring, gain telemetry, and overload guard.
SDR_Input :: struct {
	opened          : bool,
	selected        : bool,
	streaming       : bool,

	dev             : sdr.DeviceT,
	params          : ^sdr.DeviceParamsT,
	device_name     : string,
	serial_no       : string,

	// Current live hardware state
	center_freq_hz  : f64,
	sample_rate_hz  : f64,
	bw_type         : sdr.Bw_MHzT,
	antenna_port    : Antenna_Port,
	gain_policy     : Gain_Policy,
	if_gr_db        : i32,
	lna_state       : u8,
	total_gr_db     : f64, // Exact total RF+IF gain reduction (dB) reported by SDRplay GainChange
	rf_notch_auto   : bool,
	fm_notch_mode   : FM_Notch_Mode, // Automatically ON outside Portugal FM Broadcast (87.5-108 MHz)
	fm_notch_active : bool,          // Current live hardware FM broadcast notch state
	ppm_correction  : f64,

	// Overload & ADC telemetry (updated atomically / under lock)
	overload_count  : u64,
	overload_flag   : bool, // Signals DSP thread to step gRdB and reset integration
	last_guard_ms   : i64,  // Cooldown timestamp (ms) between automatic ADC overload backoff steps
	device_removed  : bool,
	total_samples   : u64,
	dropped_samples : u64,
	peak_adc_abs    : i32,
	adc_peak_dbfs   : f64,

	// Dedicated auto-gain calibration telemetry (isolated from DSP thread's peak_adc_abs clear!)
	calibrating     : bool,
	cal_peak_abs    : i32,
	cal_ovl_flag    : bool,

	// Lock-free SPSC ring buffer storing raw i16 I/Q wire samples (converted to
	// f64/complex128 immediately upon read before any DSP math!)
	ring            : []Raw_IQ_Pair,
	ring_write      : u64,
	ring_read       : u64,
}

// Real-time C stream callback invoked by sdrplay_api; writes raw i16 IQ pairs into SPSC ring and tracks peak.
@(private="file")
sdr_stream_callback :: proc "c" (
	xi         : [^]i16,
	xq         : [^]i16,
	params     : ^sdr.StreamCbParamsT,
	numSamples : u32,
	reset      : u32,
	cbContext  : rawptr,
) {
	_ = params
	_ = reset
	s := (^SDR_Input)(cbContext)
	if s == nil || len(s.ring) == 0 {
		return
	}

	n := int(numSamples)
	mask := u64(CAPTURE_RING_SAMPLES - 1)
	w := sync.atomic_load_explicit(&s.ring_write, .Relaxed)
	r := sync.atomic_load_explicit(&s.ring_read, .Acquire)

	avail_space := u64(CAPTURE_RING_SAMPLES) - (w - r)
	cb_peak: i32 = 0

	for k in 0 ..< n {
		vi := xi[k]
		vq := xq[k]
		ai := i32(vi) if vi >= 0 else -i32(vi)
		aq := i32(vq) if vq >= 0 else -i32(vq)
		if ai > cb_peak { cb_peak = ai }
		if aq > cb_peak { cb_peak = aq }

		if avail_space > 0 {
			s.ring[w & mask] = Raw_IQ_Pair{i = vi, q = vq}
			w += 1
			avail_space -= 1
		} else {
			s.dropped_samples += 1
		}
	}

	if cb_peak > s.peak_adc_abs {
		s.peak_adc_abs = cb_peak
	}
	if sync.atomic_load_explicit(&s.calibrating, .Acquire) {
		cp := sync.atomic_load_explicit(&s.cal_peak_abs, .Relaxed)
		if cb_peak > cp {
			sync.atomic_store_explicit(&s.cal_peak_abs, cb_peak, .Release)
		}
	}
	s.total_samples += u64(n)
	sync.atomic_store_explicit(&s.ring_write, w, .Release)
}

// Real-time C event callback handling SDRplay GainChange, PowerOverloadChange, and device removal events.
@(private="file")
sdr_event_callback :: proc "c" (
	eventId   : sdr.EventT,
	tuner     : sdr.TunerSelectT,
	params    : ^sdr.EventParamsT,
	cbContext : rawptr,
) {
	_ = tuner
	s := (^SDR_Input)(cbContext)
	if s == nil {
		return
	}

	#partial switch eventId {
	case .GainChange:
		if params != nil {
			tot := f64(params.gainParams.gRdB + params.gainParams.lnaGRdB)
			if tot > 0.0 && tot < 140.0 {
				s.total_gr_db = tot
			}
		}
	case .PowerOverloadChange:
		if params != nil && params.powerOverloadParams.powerOverloadChangeType == .Overload_Detected {
			s.overload_count += 1
			if sync.atomic_load_explicit(&s.calibrating, .Relaxed) {
				sync.atomic_store_explicit(&s.cal_ovl_flag, true, .Release)
			} else {
				sync.atomic_store_explicit(&s.overload_flag, true, .Release)
			}
		}
		sdr.sdrplay_api_Update(s.dev.dev, s.dev.tuner, .Ctrl_OverloadMsgAck, .None)
	case .DeviceRemoved, .DeviceFailure:
		sync.atomic_store_explicit(&s.device_removed, true, .Release)
	}
}

// Select widest clean analog IF filter strictly <= fs_hz (avoids SDRplay AliasingError!).
sdr_choose_bandwidth :: proc(fs_hz: f64, span_hz: f64) -> sdr.Bw_MHzT {
	if span_hz <= 1_300_000.0 || fs_hz < 5_000_000.0 {
		return .BW_1_536 // Super-flat across CB & narrow bands, and legal for 2.0..4.8 MSPS!
	}
	if fs_hz < 7_000_000.0 {
		return .BW_5_000 // Clean anti-aliased 5.0 MHz passband for 5.0..6.5 MSPS
	}
	if fs_hz < 8_500_000.0 {
		return .BW_6_000 // Clean anti-aliased 6.0 MHz passband for 7.0..8.4 MSPS
	}
	if fs_hz < 9_500_000.0 {
		return .BW_7_000 // Clean anti-aliased 7.0 MHz passband for 8.5..9.4 MSPS
	}
	return .BW_8_000     // Max 8.0 MHz analog IF filter for 9.5..10.0 MSPS
}

// Maps Antenna_Port (A/B/C) onto RSPdx/RSPdx-R2 and RSP2 hardware parameter structs.
sdr_apply_antenna_params :: proc(dp: ^sdr.DevParamsT, ch: ^sdr.RxChannelParamsT, port: Antenna_Port) {
	switch port {
	case .Port_A:
		dp.rspDxParams.antennaSel    = .RspDx_ANTENNA_A
		ch.rsp2TunerParams.antennaSel = .Rsp2_ANTENNA_A
		ch.rsp2TunerParams.amPortSel  = .Rsp2_AMPORT_2
	case .Port_B:
		dp.rspDxParams.antennaSel    = .RspDx_ANTENNA_B
		ch.rsp2TunerParams.antennaSel = .Rsp2_ANTENNA_B
		ch.rsp2TunerParams.amPortSel  = .Rsp2_AMPORT_2
	case .Port_C:
		dp.rspDxParams.antennaSel    = .RspDx_ANTENNA_C
		ch.rsp2TunerParams.antennaSel = .Rsp2_ANTENNA_A
		ch.rsp2TunerParams.amPortSel  = .Rsp2_AMPORT_1 // RSP2 Hi-Z port fallback
	}
}

// Returns live total RF+IF gain reduction (dB) from GainChange telemetry or fallback estimate.
sdr_input_total_gr_db :: proc(s: ^SDR_Input) -> f64 {
	if s.total_gr_db > 1.0 && s.total_gr_db < 140.0 {
		return s.total_gr_db
	}
	if s.params != nil && s.params.rxChannelA != nil {
		curr := f64(s.params.rxChannelA.tunerParams.gain.gainVals.curr)
		if curr > 1.0 && curr < 140.0 {
			return curr
		}
	}
	return f64(s.if_gr_db) + f64(s.lna_state) * 3.0
}

// Returns maximum legal LNA attenuation index for the detected SDRplay RSP model & RF frequency band.
sdr_max_lna_state_for_freq :: proc(hw_ver: u8, freq_hz: f64) -> u8 {
	switch hw_ver {
	case sdr.SDRPLAY_RSPdx_ID, sdr.SDRPLAY_RSPdxR2_ID:
		// Exact SDRplay API v3.15 RSPdx / RSPdx-R2 LNA state limits per band
		if freq_hz < 12_000_000.0  { return 18 } // 19 states (0..18)
		if freq_hz < 50_000_000.0  { return 19 } // 20 states (0..19)
		if freq_hz < 60_000_000.0  { return 24 } // 25 states (0..24)
		if freq_hz < 250_000_000.0 { return 26 } // 27 states (0..26) - FM / Air / 2m / DAB!
		if freq_hz < 420_000_000.0 { return 20 } // 21 states (0..20)
		if freq_hz < 1_000_000_000.0 { return 20 }
		return 18                                // 19 states (0..18) L-band
	case sdr.SDRPLAY_RSP1A_ID, sdr.SDRPLAY_RSP1B_ID, sdr.SDRPLAY_RSPduo_ID:
		if freq_hz < 60_000_000.0  { return 6 }
		if freq_hz < 420_000_000.0 { return 9 }
		if freq_hz < 1_000_000_000.0 { return 9 }
		return 8
	case sdr.SDRPLAY_RSP2_ID:
		if freq_hz >= 420_000_000.0 { return 5 }
		return 8
	}
	return 4
}

// Returns conservative cross-band maximum legal LNA index for the detected SDRplay RSP hardware model.
sdr_max_lna_state :: proc(hw_ver: u8) -> u8 {
	switch hw_ver {
	case sdr.SDRPLAY_RSPdx_ID, sdr.SDRPLAY_RSPdxR2_ID:
		return 18
	case sdr.SDRPLAY_RSP1A_ID, sdr.SDRPLAY_RSP1B_ID, sdr.SDRPLAY_RSPduo_ID:
		return 6
	case sdr.SDRPLAY_RSP2_ID:
		return 5
	}
	return 4
}

// Opens SDRplay API v3.15, selects device, configures sample rate, Port A/B/C, notches & gain, and starts streaming.
sdr_input_open :: proc(s: ^SDR_Input, cfg: ^App_Config, init_center_hz: f64, span_hz: f64) -> (bool, string) {
	req_fs := math.clamp(cfg.sample_rate_hz, SDR_MIN_RATE_HZ, SDR_MAX_RATE_HZ)
	s^ = SDR_Input{
		center_freq_hz = init_center_hz,
		sample_rate_hz = req_fs,
		bw_type        = sdr_choose_bandwidth(req_fs, span_hz),
		antenna_port   = cfg.antenna_port,
		gain_policy    = cfg.gain_policy,
		if_gr_db       = math.clamp(cfg.if_gr_db, 20, 59),
		lna_state      = cfg.lna_state,
		total_gr_db    = f64(math.clamp(cfg.if_gr_db, 20, 59)) + f64(cfg.lna_state) * 3.0,
		rf_notch_auto  = cfg.rf_notch_auto,
		fm_notch_mode  = cfg.fm_notch_mode,
		fm_notch_active= should_enable_fm_notch(cfg.fm_notch_mode, init_center_hz),
		ppm_correction = cfg.ppm_correction,
		ring           = make([]Raw_IQ_Pair, CAPTURE_RING_SAMPLES),
		adc_peak_dbfs  = -90.0,
	}

	err := sdr.sdrplay_api_Open()
	if err != .Success {
		return false, fmt.tprintf("sdrplay_api_Open failed: %s (is sdrplay_apiService running?)", sdr.error_string(err))
	}
	s.opened = true

	devices: [sdr.SDRPLAY_MAX_DEVICES]sdr.DeviceT
	num_devs: u32 = 0
	err = sdr.sdrplay_api_GetDevices(&devices[0], &num_devs, sdr.SDRPLAY_MAX_DEVICES)
	if err != .Success || num_devs == 0 {
		sdr_input_close(s)
		return false, "No SDRplay RSP USB device detected (use --sim for calibrated RF simulator)"
	}

	found := false
	for i in 0 ..< int(num_devs) {
		if devices[i].valid != 0 {
			s.dev = devices[i]
			found = true
			if devices[i].hwVer == sdr.SDRPLAY_RSPdxR2_ID || devices[i].hwVer == sdr.SDRPLAY_RSPdx_ID {
				break
			}
		}
	}
	if !found {
		sdr_input_close(s)
		return false, "No available/valid SDRplay RSP device found"
	}

	// Ensure Tuner A on RSPduo
	if s.dev.hwVer == sdr.SDRPLAY_RSPduo_ID {
		s.dev.tuner = .Tuner_A
		s.dev.rspDuoMode = .Single_Tuner
	}

	err = sdr.sdrplay_api_SelectDevice(&s.dev)
	if err != .Success {
		sdr_input_close(s)
		return false, fmt.tprintf("sdrplay_api_SelectDevice failed: %s", sdr.error_string(err))
	}
	s.selected = true
	s.device_name = sdr.hw_version_name(s.dev.hwVer)
	s.serial_no = sdr.serial_string(&s.dev)

	sdr.sdrplay_api_DebugEnable(s.dev.dev, .Disable)

	err = sdr.sdrplay_api_GetDeviceParams(s.dev.dev, &s.params)
	if err != .Success || s.params == nil || s.params.devParams == nil || s.params.rxChannelA == nil {
		sdr_input_close(s)
		return false, "sdrplay_api_GetDeviceParams returned null parameters"
	}

	// Clamp LNA state safely for detected RSP model
	max_lna := sdr_max_lna_state(s.dev.hwVer)
	if s.lna_state > max_lna {
		s.lna_state = max_lna
	}

	// Configure pre-Init parameters: 6.0 MSPS (14-bit ADC!), Port A, Fixed Gain / Notches
	dp := s.params.devParams
	ch := s.params.rxChannelA

	dp.fsFreq.fsHz = s.sample_rate_hz
	dp.ppm = s.ppm_correction

	// Enable hardware FM Broadcast Band-Stop Notch (85-108 MHz) automatically whenever
	// tuned OUTSIDE Portugal FM Broadcast band (87.5-108.0 MHz), and DAB notch outside 165-245 MHz!
	fm_on := should_enable_fm_notch(s.fm_notch_mode, init_center_hz)
	s.fm_notch_active = fm_on
	fm_notch_en: u8 = 1 if fm_on else 0
	dab_notch_en: u8 = 1 if (s.rf_notch_auto && (init_center_hz < 165_000_000.0 || init_center_hz > 245_000_000.0)) else 0

	// Selected Antenna Port (A, B, or C) across all RSP hardware variants
	dp.rspDxParams.hdrEnable        = 0
	dp.rspDxParams.biasTEnable      = 0
	dp.rspDxParams.rfNotchEnable    = fm_notch_en
	dp.rspDxParams.rfDabNotchEnable = dab_notch_en

	dp.rsp1aParams.rfNotchEnable    = fm_notch_en
	dp.rsp1aParams.rfDabNotchEnable = dab_notch_en

	ch.rsp2TunerParams.rfNotchEnable = fm_notch_en
	ch.rsp2TunerParams.biasTEnable   = 0
	sdr_apply_antenna_params(dp, ch, s.antenna_port)

	ch.rspDuoTunerParams.rfNotchEnable    = fm_notch_en
	ch.rspDuoTunerParams.rfDabNotchEnable = dab_notch_en

	ch.tunerParams.rfFreq.rfHz = init_center_hz
	ch.tunerParams.bwType      = s.bw_type
	ch.tunerParams.ifType      = .IF_Zero
	ch.tunerParams.loMode      = .LO_Auto

	ch.tunerParams.gain.gRdB     = s.if_gr_db
	ch.tunerParams.gain.LNAstate = s.lna_state
	ch.tunerParams.gain.minGr    = .NORMAL_MIN_GR

	ch.tunerParams.dcOffsetTuner.dcCal           = 3
	ch.tunerParams.dcOffsetTuner.speedUp         = 0
	ch.tunerParams.dcOffsetTuner.trackTime       = 1
	ch.tunerParams.dcOffsetTuner.refreshRateTime = 2048

	// DC offset & I/Q balance ON, NO hardware decimation (full 6.0 MSPS 14-bit stream!)
	ch.ctrlParams.dcOffset.DCenable           = 1
	ch.ctrlParams.dcOffset.IQenable           = 1
	ch.ctrlParams.decimation.enable           = 0
	ch.ctrlParams.decimation.decimationFactor = 1
	ch.ctrlParams.decimation.wideBandSignal   = 1
	ch.ctrlParams.adsbMode                    = .DECIMATION

	// Gain policy: FIXED-LOCKED (AGC_DISABLE) is optimal for sub-noise integration
	if s.gain_policy == .Fixed_Locked {
		ch.ctrlParams.agc.enable = .AGC_DISABLE
	} else {
		ch.ctrlParams.agc.enable = .AGC_CTRL_EN
		ch.ctrlParams.agc.setPoint_dBfs = -30
	}

	cb_fns := sdr.CallbackFnsT{
		StreamACbFn = sdr_stream_callback,
		StreamBCbFn = sdr_stream_callback,
		EventCbFn   = sdr_event_callback,
	}

	err = sdr.sdrplay_api_Init(s.dev.dev, &cb_fns, s)
	if err != .Success {
		sdr_input_close(s)
		return false, fmt.tprintf("sdrplay_api_Init failed: %s", sdr.error_string(err))
	}
	s.streaming = true
	return true, ""
}

// Cleanly stops streaming (Uninit), releases device, closes SDRplay API, and frees ring buffer.
sdr_input_close :: proc(s: ^SDR_Input) {
	if s.streaming {
		err := sdr.sdrplay_api_Uninit(s.dev.dev)
		if err == .StopPending {
			time.sleep(250 * time.Millisecond)
			_ = sdr.sdrplay_api_Uninit(s.dev.dev)
		}
		s.streaming = false
	}
	if s.selected {
		_ = sdr.sdrplay_api_ReleaseDevice(&s.dev)
		s.selected = false
	}
	if s.opened {
		_ = sdr.sdrplay_api_Close()
		s.opened = false
	}
	delete(s.ring)
	s.ring = nil
}

// Runtime frequency / bandwidth / notch update while streaming.
sdr_input_retune :: proc(s: ^SDR_Input, new_center_hz: f64, span_hz: f64) -> bool {
	if !s.streaming || s.params == nil || s.params.rxChannelA == nil {
		return false
	}
	ch := s.params.rxChannelA
	dp := s.params.devParams
	ch.tunerParams.rfFreq.rfHz = new_center_hz
	new_bw := sdr_choose_bandwidth(s.sample_rate_hz, span_hz)
	reason := sdr.ReasonForUpdateT.Tuner_Frf
	if new_bw != s.bw_type {
		ch.tunerParams.bwType = new_bw
		s.bw_type = new_bw
		reason = sdr.ReasonForUpdateT(u32(reason) | u32(sdr.ReasonForUpdateT.Tuner_BwType))
	}
	// Ensure LNA state stays legal for the new frequency band on RSPdx/RSPdx-R2/RSP1A/RSP2!
	max_lna := sdr_max_lna_state_for_freq(s.dev.hwVer, new_center_hz)
	if s.lna_state > max_lna {
		s.lna_state = max_lna
		ch.tunerParams.gain.LNAstate = max_lna
		reason = sdr.ReasonForUpdateT(u32(reason) | u32(sdr.ReasonForUpdateT.Tuner_Gr))
	}
	s.center_freq_hz = new_center_hz
	s.last_guard_ms  = 0

	// Update FM Broadcast Band Notch (87.5-108 MHz) AND DAB Notch (165-245 MHz) dynamically!
	ext := sdr.ReasonForUpdateExtension1T.None
	notch_reason := sdr.ReasonForUpdateT.None
	if dp != nil {
		fm_on := should_enable_fm_notch(s.fm_notch_mode, new_center_hz)
		fm_en: u8 = 1 if fm_on else 0
		if dp.rspDxParams.rfNotchEnable != fm_en || s.fm_notch_active != fm_on {
			s.fm_notch_active = fm_on
			dp.rspDxParams.rfNotchEnable = fm_en
			dp.rsp1aParams.rfNotchEnable = fm_en
			ch.rsp2TunerParams.rfNotchEnable = fm_en
			ch.rspDuoTunerParams.rfNotchEnable = fm_en
			switch s.dev.hwVer {
			case sdr.SDRPLAY_RSPdx_ID, sdr.SDRPLAY_RSPdxR2_ID:
				ext = sdr.ReasonForUpdateExtension1T(u32(ext) | u32(sdr.ReasonForUpdateExtension1T.RspDx_RfNotchControl))
			case sdr.SDRPLAY_RSP1A_ID, sdr.SDRPLAY_RSP1B_ID:
				notch_reason = sdr.ReasonForUpdateT(u32(notch_reason) | u32(sdr.ReasonForUpdateT.Rsp1a_RfNotchControl))
			case sdr.SDRPLAY_RSP2_ID:
				notch_reason = sdr.ReasonForUpdateT(u32(notch_reason) | u32(sdr.ReasonForUpdateT.Rsp2_RfNotchControl))
			case sdr.SDRPLAY_RSPduo_ID:
				notch_reason = sdr.ReasonForUpdateT(u32(notch_reason) | u32(sdr.ReasonForUpdateT.RspDuo_RfNotchControl))
			}
		}
		dab_en: u8 = 1 if (s.rf_notch_auto && (new_center_hz < 165_000_000.0 || new_center_hz > 245_000_000.0)) else 0
		if dp.rspDxParams.rfDabNotchEnable != dab_en {
			dp.rspDxParams.rfDabNotchEnable = dab_en
			dp.rsp1aParams.rfDabNotchEnable = dab_en
			ch.rspDuoTunerParams.rfDabNotchEnable = dab_en
			switch s.dev.hwVer {
			case sdr.SDRPLAY_RSPdx_ID, sdr.SDRPLAY_RSPdxR2_ID:
				ext = sdr.ReasonForUpdateExtension1T(u32(ext) | u32(sdr.ReasonForUpdateExtension1T.RspDx_RfDabNotchControl))
			case sdr.SDRPLAY_RSP1A_ID, sdr.SDRPLAY_RSP1B_ID:
				notch_reason = sdr.ReasonForUpdateT(u32(notch_reason) | u32(sdr.ReasonForUpdateT.Rsp1a_RfDabNotchControl))
			case sdr.SDRPLAY_RSPduo_ID:
				notch_reason = sdr.ReasonForUpdateT(u32(notch_reason) | u32(sdr.ReasonForUpdateT.RspDuo_RfDabNotchControl))
			}
		}
	}

	comb_reason := sdr.ReasonForUpdateT(u32(reason) | u32(notch_reason))
	err := sdr.sdrplay_api_Update(s.dev.dev, s.dev.tuner, comb_reason, ext)
	if err == .Success {
		return true
	}
	// Fallback: apply tuner retune and hardware notch flags separately if combined update was rejected
	ok_tuner := sdr.sdrplay_api_Update(s.dev.dev, s.dev.tuner, reason, .None) == .Success
	if notch_reason != .None || ext != .None {
		_ = sdr.sdrplay_api_Update(s.dev.dev, s.dev.tuner, notch_reason, ext)
	}
	return ok_tuner
}

// Runtime FM Broadcast Band-Stop Notch mode update (AUTO outside 87.5-108 MHz / Force ON / Force OFF).
sdr_input_set_fm_notch_mode :: proc(s: ^SDR_Input, mode: FM_Notch_Mode) -> bool {
	s.fm_notch_mode = mode
	fm_on := should_enable_fm_notch(mode, s.center_freq_hz)
	s.fm_notch_active = fm_on
	if !s.streaming || s.params == nil || s.params.devParams == nil || s.params.rxChannelA == nil {
		return true
	}
	dp := s.params.devParams
	ch := s.params.rxChannelA
	fm_en: u8 = 1 if fm_on else 0
	dp.rspDxParams.rfNotchEnable       = fm_en
	dp.rsp1aParams.rfNotchEnable       = fm_en
	ch.rsp2TunerParams.rfNotchEnable   = fm_en
	ch.rspDuoTunerParams.rfNotchEnable = fm_en

	reason := sdr.ReasonForUpdateT.None
	ext := sdr.ReasonForUpdateExtension1T.None
	switch s.dev.hwVer {
	case sdr.SDRPLAY_RSPdx_ID, sdr.SDRPLAY_RSPdxR2_ID:
		ext = .RspDx_RfNotchControl
	case sdr.SDRPLAY_RSP1A_ID, sdr.SDRPLAY_RSP1B_ID:
		reason = .Rsp1a_RfNotchControl
	case sdr.SDRPLAY_RSP2_ID:
		reason = .Rsp2_RfNotchControl
	case sdr.SDRPLAY_RSPduo_ID:
		reason = .RspDuo_RfNotchControl
	case:
		return true
	}
	return sdr.sdrplay_api_Update(s.dev.dev, s.dev.tuner, reason, ext) == .Success
}

// Runtime Antenna Port switch (Port A / Port B / Port C) without interrupting streaming!
sdr_input_set_antenna :: proc(s: ^SDR_Input, port: Antenna_Port) -> (bool, string) {
	s.antenna_port = port
	if !s.streaming || s.params == nil || s.params.devParams == nil || s.params.rxChannelA == nil {
		return true, ""
	}
	dp := s.params.devParams
	ch := s.params.rxChannelA
	sdr_apply_antenna_params(dp, ch, port)

	reason := sdr.ReasonForUpdateT.None
	ext := sdr.ReasonForUpdateExtension1T.None
	if s.dev.hwVer == sdr.SDRPLAY_RSPdx_ID || s.dev.hwVer == sdr.SDRPLAY_RSPdxR2_ID {
		ext = .RspDx_AntennaControl
	} else if s.dev.hwVer == sdr.SDRPLAY_RSP2_ID {
		reason = sdr.ReasonForUpdateT(u32(sdr.ReasonForUpdateT.Rsp2_AntennaControl) | u32(sdr.ReasonForUpdateT.Rsp2_AmPortSelect))
	} else {
		return true, fmt.tprintf("%s has single antenna input (setting recorded)", s.device_name)
	}

	err := sdr.sdrplay_api_Update(s.dev.dev, s.dev.tuner, reason, ext)
	if err != .Success {
		return false, fmt.tprintf("Antenna switch failed: %s", sdr.error_string(err))
	}
	return true, ""
}

// Runtime Sample Rate & Analog IF Bandwidth switch (2.0..10.0 MSPS, 14/12/10/8-bit).
// Tries fast live Update(Dev_Fs | Tuner_BwType) first; falls back to clean Uninit/Init if needed.
sdr_input_set_sample_rate :: proc(s: ^SDR_Input, new_fs_hz: f64, span_hz: f64) -> (bool, string) {
	fs := math.clamp(new_fs_hz, SDR_MIN_RATE_HZ, SDR_MAX_RATE_HZ)
	if !s.streaming || s.params == nil || s.params.devParams == nil || s.params.rxChannelA == nil {
		s.sample_rate_hz = fs
		return true, ""
	}
	dp := s.params.devParams
	ch := s.params.rxChannelA
	new_bw := sdr_choose_bandwidth(fs, span_hz)

	dp.fsFreq.fsHz = fs
	ch.tunerParams.bwType = new_bw
	reason := sdr.ReasonForUpdateT(u32(sdr.ReasonForUpdateT.Dev_Fs) | u32(sdr.ReasonForUpdateT.Tuner_BwType))
	err := sdr.sdrplay_api_Update(s.dev.dev, s.dev.tuner, reason, .None)

	if err != .Success {
		// Clean stream restart fallback if live Fs transition requires re-init on this hardware
		uerr := sdr.sdrplay_api_Uninit(s.dev.dev)
		if uerr == .StopPending {
			time.sleep(200 * time.Millisecond)
			_ = sdr.sdrplay_api_Uninit(s.dev.dev)
		}
		time.sleep(50 * time.Millisecond)
		dp.fsFreq.fsHz = fs
		ch.tunerParams.bwType = new_bw
		cb_fns := sdr.CallbackFnsT{
			StreamACbFn = sdr_stream_callback,
			StreamBCbFn = sdr_stream_callback,
			EventCbFn   = sdr_event_callback,
		}
		err = sdr.sdrplay_api_Init(s.dev.dev, &cb_fns, s)
		if err != .Success {
			s.streaming = false
			return false, fmt.tprintf("Sample rate %.2f MSPS init failed: %s", fs / 1e6, sdr.error_string(err))
		}
	}

	s.sample_rate_hz = fs
	s.bw_type = new_bw
	// Flush old-rate samples from capture ring cleanly
	w := sync.atomic_load_explicit(&s.ring_write, .Acquire)
	sync.atomic_store_explicit(&s.ring_read, w, .Release)
	return true, ""
}

// Runtime gain and AGC policy update.
sdr_input_update_gain :: proc(s: ^SDR_Input, policy: Gain_Policy, if_gr_db: i32, lna_state: u8) -> bool {
	if !s.streaming || s.params == nil || s.params.rxChannelA == nil {
		return false
	}
	ch := s.params.rxChannelA
	s.gain_policy = policy
	s.if_gr_db = math.clamp(if_gr_db, 20, 59)
	s.lna_state = min(lna_state, sdr_max_lna_state_for_freq(s.dev.hwVer, s.center_freq_hz))

	ch.tunerParams.gain.gRdB = s.if_gr_db
	ch.tunerParams.gain.LNAstate = s.lna_state
	if policy == .Fixed_Locked {
		ch.ctrlParams.agc.enable = .AGC_DISABLE
	} else {
		ch.ctrlParams.agc.enable = .AGC_CTRL_EN
		ch.ctrlParams.agc.setPoint_dBfs = -30
	}

	reason := sdr.ReasonForUpdateT(u32(sdr.ReasonForUpdateT.Tuner_Gr) | u32(sdr.ReasonForUpdateT.Ctrl_Agc))
	return sdr.sdrplay_api_Update(s.dev.dev, s.dev.tuner, reason, .None) == .Success
}

// Read available raw I/Q samples from lock-free ring buffer and convert immediately
// into calibrated complex128 (f64 / 32768.0). Returns sample count read.
sdr_input_read_complex :: proc(s: ^SDR_Input, dst: []complex128) -> int {
	if len(s.ring) == 0 || len(dst) == 0 {
		return 0
	}
	w := sync.atomic_load_explicit(&s.ring_write, .Acquire)
	r := sync.atomic_load_explicit(&s.ring_read, .Relaxed)
	avail := int(w - r)
	if avail <= 0 {
		return 0
	}
	take := min(avail, len(dst))
	mask := u64(CAPTURE_RING_SAMPLES - 1)
	inv_fs :: 1.0 / SDR_FULL_SCALE

	for k in 0 ..< take {
		p := s.ring[(r + u64(k)) & mask]
		dst[k] = complex(f64(p.i) * inv_fs, f64(p.q) * inv_fs)
	}
	sync.atomic_store_explicit(&s.ring_read, r + u64(take), .Release)

	// Update peak ADC utilization in dBFS periodically
	peak := s.peak_adc_abs
	s.peak_adc_abs = 0
	if peak > 0 {
		s.adc_peak_dbfs = 20.0 * math.log10(f64(peak) * inv_fs)
	}
	return take
}

// Check & clear overload flag AND live ADC peak saturation; if overloaded or clipping
// under Fixed_Locked gain, step IF GR / RF LNA attenuation aggressively until zero clipping!
sdr_input_check_overload_guard :: proc(s: ^SDR_Input) -> bool {
	if sync.atomic_load_explicit(&s.calibrating, .Acquire) {
		return false
	}
	hw_ovl := sync.atomic_exchange_explicit(&s.overload_flag, false, .Acq_Rel)
	now_ms := now_unix_ms()
	// Also guard directly on measured ADC peak (> -3.5 dBFS) because SDRplay PowerOverloadChange
	// is edge-triggered and won't re-fire if a single step didn't clear deep FM-band saturation!
	adc_hot := (s.adc_peak_dbfs > -3.5) && (now_ms - s.last_guard_ms >= 140)
	if !hw_ovl && !adc_hot {
		return false
	}
	if s.gain_policy == .Fixed_Locked {
		s.last_guard_ms = now_ms
		max_lna := sdr_max_lna_state_for_freq(s.dev.hwVer, s.center_freq_hz)
		severe := hw_ovl || (s.adc_peak_dbfs > -1.2)
		if severe && s.if_gr_db >= 46 && s.lna_state < max_lna {
			// Deep saturation -> step RF LNA attenuation up (by 2 when headroom is 0 dB!) & keep safe IF GR
			inc: u8 = 2 if (s.lna_state + 2 <= max_lna) else 1
			_ = sdr_input_update_gain(s, .Fixed_Locked, 42, s.lna_state + inc)
		} else if s.if_gr_db < 56 {
			step_gr: i32 = 8 if severe else 4
			new_gr := min(i32(59), s.if_gr_db + step_gr)
			_ = sdr_input_update_gain(s, .Fixed_Locked, new_gr, s.lna_state)
		} else if s.lna_state < max_lna {
			inc: u8 = 2 if (severe && s.lna_state + 2 <= max_lna) else 1
			_ = sdr_input_update_gain(s, .Fixed_Locked, 40, s.lna_state + inc)
		} else {
			return false
		}
		return true
	}
	return hw_ovl
}

// One-Button Automatic Optimal Fixed Gain + RF LNA Calibration (with Safety Headroom Margin).
// Uses dedicated atomic cal_peak_abs & cal_ovl_flag isolated from DSP thread reads!
sdr_input_auto_calibrate_gain :: proc(s: ^SDR_Input) -> (lna: u8, gr: i32, peak_dbfs: f64, margin_db: f64) {
	if !s.streaming {
		return s.lna_state, s.if_gr_db, s.adc_peak_dbfs, -s.adc_peak_dbfs
	}

	sync.atomic_store_explicit(&s.calibrating, true, .Release)
	defer sync.atomic_store_explicit(&s.calibrating, false, .Release)

	max_lna := sdr_max_lna_state_for_freq(s.dev.hwVer, s.center_freq_hz)
	// Start conservatively: higher RF attenuation in FM broadcast (85-110 MHz) so local towers
	// converge cleanly in ~0.35-0.5s with zero clipping!
	in_fm := !s.fm_notch_active && s.center_freq_hz >= 84_000_000.0 && s.center_freq_hz <= 112_000_000.0
	cur_lna: u8 = min(u8(6) if in_fm else u8(3), max_lna)
	cur_gr: i32 = 46 if in_fm else 40

	target_peak :: -17.0 // Ideal pre-margin ADC peak (-17 dBFS)
	measured_peak := -60.0

	for step in 0 ..< 16 {
		_ = step
		_ = sync.atomic_exchange_explicit(&s.cal_ovl_flag, false, .Acq_Rel)
		_ = sdr_input_update_gain(s, .Fixed_Locked, cur_gr, cur_lna)

		// Let hardware gain settle 25 ms, then measure true ADC peak over 55 ms
		time.sleep(25 * time.Millisecond)
		sync.atomic_store_explicit(&s.cal_peak_abs, 0, .Release)
		_ = sync.atomic_exchange_explicit(&s.cal_ovl_flag, false, .Acq_Rel)
		time.sleep(55 * time.Millisecond)

		ovl := sync.atomic_exchange_explicit(&s.cal_ovl_flag, false, .Acq_Rel)
		pk := sync.atomic_load_explicit(&s.cal_peak_abs, .Acquire)
		if pk <= 0 {
			measured_peak = -90.0
		} else {
			measured_peak = 20.0 * math.log10(f64(pk) / SDR_FULL_SCALE)
		}
		s.adc_peak_dbfs = measured_peak

		if ovl || measured_peak > -11.5 {
			// Too hot or ADC overloaded -> increase attenuation aggressively until zero overload!
			if cur_gr < 48 && !ovl && measured_peak < -3.0 {
				excess := i32(math.ceil(max(4.0, measured_peak - target_peak)))
				cur_gr = min(i32(55), cur_gr + excess)
			} else if cur_lna < max_lna {
				// Step RF LNA attenuation up (by 2 when hardware overload / hard clipping fires!)
				lna_inc: u8 = 2 if ((ovl || measured_peak > -2.0) && cur_lna + 2 <= max_lna) else 1
				cur_lna = min(max_lna, cur_lna + lna_inc)
				cur_gr = 42 if (ovl || measured_peak > -2.0) else 36
			} else if cur_gr < 59 {
				cur_gr = min(i32(59), cur_gr + 4)
			} else {
				break
			}
		} else if measured_peak < -22.5 {
			// Signal too quiet -> increase RF/IF sensitivity!
			if cur_gr <= 26 && cur_lna > 0 {
				// Promote to higher RF LNA sensitivity for lower Noise Figure
				cur_lna -= 1
				cur_gr = 36
			} else if cur_gr > 20 {
				delta := i32(math.clamp(math.round((target_peak - measured_peak) * 0.7), 2.0, 12.0))
				cur_gr = max(i32(20), cur_gr - delta)
			} else {
				// Already at maximum clean sensitivity (LNA=0, gRdB=20) with zero overload!
				break
			}
		} else {
			// Cleanly inside optimal [-22.5 .. -11.5 dBFS] window!
			break
		}
	}

	// Apply +3 dB safety margin against intermittent nearby transmissions when peak > -20 dBFS
	if measured_peak > -20.0 && cur_gr < 56 {
		cur_gr = min(i32(59), cur_gr + 3)
		_ = sdr_input_update_gain(s, .Fixed_Locked, cur_gr, cur_lna)
		time.sleep(25 * time.Millisecond)
		sync.atomic_store_explicit(&s.cal_peak_abs, 0, .Release)
		time.sleep(55 * time.Millisecond)
		pk := sync.atomic_load_explicit(&s.cal_peak_abs, .Acquire)
		if pk > 0 {
			measured_peak = 20.0 * math.log10(f64(pk) / SDR_FULL_SCALE)
			s.adc_peak_dbfs = measured_peak
		}
	} else {
		_ = sdr_input_update_gain(s, .Fixed_Locked, cur_gr, cur_lna)
	}
	_ = sync.atomic_exchange_explicit(&s.overload_flag, false, .Acq_Rel)
	s.overload_count = 0
	s.last_guard_ms = now_unix_ms() + 180

	return cur_lna, cur_gr, measured_peak, max(0.0, -measured_peak)
}

// Ensure runtime import stays referenced for callback thread safety if extended
_ :: runtime.default_context
