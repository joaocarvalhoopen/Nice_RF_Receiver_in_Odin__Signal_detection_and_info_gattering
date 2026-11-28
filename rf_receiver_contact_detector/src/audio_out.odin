// Real-Time Audio Playback Output using Odin's Built-In vendor:miniaudio
//
// All audio processing and ring buffering stays in f64; conversion to f32
// happens strictly at the final hardware playback callback boundary.
// Automatically upsamples 24,000 Hz demodulated audio by 2x to 48,000 Hz stereo
// using linear interpolation for universal PipeWire / PulseAudio / ALSA support.

package main

import "core:math"
import "core:sync"
import "vendor:miniaudio"

// Micro-transition envelope state machine (48 kHz) eliminating clicks/pops/booms on tune or demod switch.
Audio_Fade_State :: enum {
	Idle,      // Normal full-gain playback (gain = 1.0)
	Fade_Out,  // Smooth ~5 ms raised-cosine ramp down to 0.0
	Hold_Zero, // Brief ~3 ms zero settle while discarding stale pre-tune ring audio
	Fade_In,   // Smooth ~10 ms raised-cosine ramp up to 1.0 on freshly tuned audio
}

// Micro-fade timing constants at 48,000 Hz output rate (~18 ms total perceptible soft dip).
AUDIO_FADE_OUT_FRAMES  :: 240 // 5.0 ms raised-cosine fade-out
AUDIO_FADE_HOLD_FRAMES :: 144 // 3.0 ms zero settle / stale-buffer flush
AUDIO_FADE_IN_FRAMES   :: 480 // 10.0 ms raised-cosine fade-in

// Thread-safe true Stereo 48 kHz audio playback driver backed by Odin vendor:miniaudio.
Audio_Output :: struct {
	initialized : bool,
	muted       : bool,
	volume      : f64,
	device      : miniaudio.device,

	// Thread-safe true Stereo f64 ring buffers at 48,000 Hz (Left + Right!)
	ring_l      : [AUDIO_RING_SAMPLES]f64,
	ring_r      : [AUDIO_RING_SAMPLES]f64,
	write_idx   : u32,
	read_idx    : u32,
	mutex       : sync.Mutex,
	prev_l      : f64, // For exact 2x 24 kHz -> 48 kHz stereo linear interpolation
	prev_r      : f64,
	underruns   : u64,

	// Anti-pop micro fade-out / fade-in state (48 kHz DAC boundary)
	fade_state   : Audio_Fade_State,
	fade_pos     : int,
	fade_len     : int,
	fade_gain    : f64, // Current instantaneous envelope gain (0.0..1.0)
	fade_start_g : f64, // Envelope level at start of Fade_Out (avoids jump on rapid tuning!)
	flush_mark   : u32, // Ring write cursor captured at trigger; stale samples discarded at zero crossing
	has_flush    : bool,
	last_out_l   : f64, // Last emitted stereo output sample for smooth decay on underrun/fade
	last_out_r   : f64,
}

// Renders frame_count stereo f64 samples from Audio_Output ring with smooth anti-pop micro-fade envelope.
audio_output_render_stereo_f64 :: proc "contextless" (
	ao          : ^Audio_Output,
	out_l       : []f64,
	out_r       : []f64,
	frame_count : int,
) {
	vol := 0.0 if ao.muted else ao.volume
	mask := u32(AUDIO_RING_SAMPLES - 1)

	for i in 0 ..< frame_count {
		// Advance anti-pop raised-cosine micro-fade envelope
		g := 1.0
		switch ao.fade_state {
		case .Idle:
			g = 1.0
		case .Fade_Out:
			t := f64(ao.fade_pos) / f64(max(1, ao.fade_len))
			g = ao.fade_start_g * 0.5 * (1.0 + math.cos(math.PI * t))
			ao.fade_pos += 1
			if ao.fade_pos >= ao.fade_len {
				// Zero-crossing reached: discard stale pre-tune audio cleanly with zero click!
				if ao.has_flush {
					avail_before := (ao.flush_mark - ao.read_idx) & mask
					avail_all    := (ao.write_idx - ao.read_idx) & mask
					if avail_before <= avail_all {
						ao.read_idx = ao.flush_mark
					}
					ao.has_flush = false
				}
				ao.fade_state = .Hold_Zero
				ao.fade_pos   = 0
				ao.fade_len   = AUDIO_FADE_HOLD_FRAMES
				g = 0.0
			}
		case .Hold_Zero:
			if ao.has_flush {
				avail_before := (ao.flush_mark - ao.read_idx) & mask
				avail_all    := (ao.write_idx - ao.read_idx) & mask
				if avail_before <= avail_all {
					ao.read_idx = ao.flush_mark
				}
				ao.has_flush = false
			}
			g = 0.0
			ao.fade_pos += 1
			if ao.fade_pos >= ao.fade_len {
				ao.fade_state = .Fade_In
				ao.fade_pos   = 0
				ao.fade_len   = AUDIO_FADE_IN_FRAMES
			}
		case .Fade_In:
			t := f64(ao.fade_pos) / f64(max(1, ao.fade_len))
			g = 0.5 * (1.0 - math.cos(math.PI * t))
			ao.fade_pos += 1
			if ao.fade_pos >= ao.fade_len {
				ao.fade_state = .Idle
				g = 1.0
			}
		}
		ao.fade_gain = g

		sl := 0.0
		sr := 0.0
		if ao.fade_state == .Hold_Zero {
			ao.last_out_l = 0.0
			ao.last_out_r = 0.0
		} else if ao.read_idx != ao.write_idx {
			raw_l := ao.ring_l[ao.read_idx] * vol
			raw_r := ao.ring_r[ao.read_idx] * vol
			ao.read_idx = (ao.read_idx + 1) & mask
			sl = raw_l * g
			sr = raw_r * g
			ao.last_out_l = sl
			ao.last_out_r = sr
		} else {
			// Smooth exponential decay on empty ring prevents abrupt DAC step clicks
			ao.last_out_l *= 0.90
			ao.last_out_r *= 0.90
			sl = ao.last_out_l * g
			sr = ao.last_out_r * g
			ao.underruns += 1
		}

		if sl > 1.0  { sl = 1.0 }
		if sl < -1.0 { sl = -1.0 }
		if sr > 1.0  { sr = 1.0 }
		if sr < -1.0 { sr = -1.0 }
		out_l[i] = sl
		out_r[i] = sr
	}
}

// Real-time C playback callback invoked by miniaudio; converts f64 stereo ring samples to f32 DAC output.
@(private="file")
audio_miniaudio_callback :: proc "c" (
	pDevice    : ^miniaudio.device,
	pOutput    : rawptr,
	pInput     : rawptr,
	frameCount : u32,
) {
	_ = pInput
	out := ([^]f32)(pOutput)
	ao := (^Audio_Output)(pDevice.pUserData)
	if ao == nil {
		for i in 0 ..< int(frameCount) {
			out[i * 2]     = 0.0
			out[i * 2 + 1] = 0.0
		}
		return
	}

	tmp_l: [1024]f64
	tmp_r: [1024]f64
	rem := int(frameCount)
	dst_off := 0

	sync.mutex_lock(&ao.mutex)
	for rem > 0 {
		chunk := min(rem, len(tmp_l))
		audio_output_render_stereo_f64(ao, tmp_l[:chunk], tmp_r[:chunk], chunk)
		for i in 0 ..< chunk {
			// Final hardware DAC boundary conversion: f64 -> f32 Stereo
			out[(dst_off + i) * 2]     = f32(tmp_l[i])
			out[(dst_off + i) * 2 + 1] = f32(tmp_r[i])
		}
		dst_off += chunk
		rem -= chunk
	}
	sync.mutex_unlock(&ao.mutex)
}

// Opens and starts a 48 kHz 2-channel f32 miniaudio playback device.
audio_output_init :: proc(ao: ^Audio_Output, volume: f64, muted: bool) -> bool {
	ao.volume = math.clamp(volume, 0.0, 3.0)
	ao.muted = muted
	ao.write_idx = 0
	ao.read_idx = 0
	ao.prev_l = 0.0
	ao.prev_r = 0.0
	ao.fade_state = .Idle
	ao.fade_pos = 0
	ao.fade_len = 0
	ao.fade_gain = 1.0
	ao.fade_start_g = 1.0
	ao.flush_mark = 0
	ao.has_flush = false
	ao.last_out_l = 0.0
	ao.last_out_r = 0.0
	ao.initialized = false

	cfg := miniaudio.device_config_init(.playback)
	cfg.sampleRate        = u32(AUDIO_OUT_RATE_HZ)
	cfg.playback.format   = .f32
	cfg.playback.channels = 2
	cfg.dataCallback      = audio_miniaudio_callback
	cfg.pUserData         = ao

	if miniaudio.device_init(nil, &cfg, &ao.device) != .SUCCESS {
		return false
	}
	if miniaudio.device_start(&ao.device) != .SUCCESS {
		miniaudio.device_uninit(&ao.device)
		return false
	}
	ao.initialized = true
	return true
}

// Stops and uninitializes the miniaudio playback device cleanly.
audio_output_destroy :: proc(ao: ^Audio_Output) {
	if ao.initialized {
		miniaudio.device_stop(&ao.device)
		miniaudio.device_uninit(&ao.device)
		ao.initialized = false
	}
}

// Triggers a brief, click-free micro fade-out -> zero-flush -> micro fade-in (~18 ms total)
// on frequency stepping or modulation change, eliminating audible pops and low-frequency booms.
audio_output_trigger_micro_fade :: proc(ao: ^Audio_Output) {
	sync.mutex_lock(&ao.mutex)
	ao.flush_mark = ao.write_idx
	ao.has_flush  = true
	switch ao.fade_state {
	case .Idle:
		ao.fade_state   = .Fade_Out
		ao.fade_pos     = 0
		ao.fade_len     = AUDIO_FADE_OUT_FRAMES
		ao.fade_start_g = 1.0
	case .Fade_In:
		// Reverse smoothly from current instantaneous gain during rapid tuning!
		ao.fade_state   = .Fade_Out
		ao.fade_pos     = 0
		ao.fade_len     = max(48, int(math.round(f64(AUDIO_FADE_OUT_FRAMES) * ao.fade_gain)))
		ao.fade_start_g = ao.fade_gain
	case .Hold_Zero:
		ao.fade_pos = 0
	case .Fade_Out:
		// Already ramping cleanly to zero; updated flush_mark covers newly queued stale audio
	}
	sync.mutex_unlock(&ao.mutex)
}

// Flushes pending samples from the 48 kHz stereo playback ring buffer via smooth micro-fade when active.
audio_output_clear :: proc(ao: ^Audio_Output) {
	if ao.initialized {
		audio_output_trigger_micro_fade(ao)
		return
	}
	sync.mutex_lock(&ao.mutex)
	ao.read_idx = ao.write_idx
	ao.prev_l = 0.0
	ao.prev_r = 0.0
	ao.last_out_l = 0.0
	ao.last_out_r = 0.0
	sync.mutex_unlock(&ao.mutex)
}

// Push 24,000 Hz Stereo f64 samples with exact 2x linear interpolation to 48,000 Hz stereo ring buffer.
audio_output_push_24k_stereo :: proc(ao: ^Audio_Output, left_24k: []f64, right_24k: []f64) {
	if !ao.initialized || len(left_24k) == 0 {
		return
	}
	n := min(len(left_24k), len(right_24k))
	mask := u32(AUDIO_RING_SAMPLES - 1)
	pl := ao.prev_l
	pr := ao.prev_r

	sync.mutex_lock(&ao.mutex)
	// Prevent audio latency buildup (> ~250 ms = 12000 frames): drop oldest if overfilled
	avail := (ao.write_idx - ao.read_idx) & mask
	if avail > 12000 {
		ao.read_idx = (ao.write_idx - 4096) & mask
	}

	for i in 0 ..< n {
		sl := left_24k[i]
		sr := right_24k[i]
		ml := 0.5 * (pl + sl)
		mr := 0.5 * (pr + sr)
		pl = sl
		pr = sr

		n1 := (ao.write_idx + 1) & mask
		if n1 != ao.read_idx {
			ao.ring_l[ao.write_idx] = ml
			ao.ring_r[ao.write_idx] = mr
			ao.write_idx = n1
		}
		n2 := (ao.write_idx + 1) & mask
		if n2 != ao.read_idx {
			ao.ring_l[ao.write_idx] = sl
			ao.ring_r[ao.write_idx] = sr
			ao.write_idx = n2
		}
	}
	sync.mutex_unlock(&ao.mutex)
	ao.prev_l = pl
	ao.prev_r = pr
}

// Convenience wrapper for mono modes (duplicates mono channel cleanly to L and R).
audio_output_push_24k :: proc(ao: ^Audio_Output, samples_24k: []f64) {
	audio_output_push_24k_stereo(ao, samples_24k, samples_24k)
}
