// Circular RAM Recorders (16/32 GB IQ & 1 GB 48 kHz Stereo WAV) and IQ File Replayer
//
// Zero external dependencies -- uses Linux mmap(MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE)
// via Odin core:sys/linux so 16 GB / 32 GB IQ and 1 GB Audio circular buffers allocate
// instantaneously (< 1 ms) and demand-page physical RAM only as samples actually arrive.
//
// Features:
//   1. IQ_Ring_Recorder:
//        - Records raw 4-byte IQ pairs (i16 I, i16 Q) preserving full 14/12/10/8-bit ADC data.
//        - 16 GiB = 4,294,967,296 samples (~11m 56s at 6.0 MSPS).
//        - 32 GiB = 8,589,934,592 samples (~23m 52s at 6.0 MSPS).
//        - Dumps chronological circular buffer to /dev/shm/<name>.iq_<fs_hz>_<bits>bit
//          with a 64-byte self-describing "RFIQ0001" header (sample rate, center freq, bits).
//   2. IQ_File_Replayer:
//        - Loads any recorded .iq_* file (both "RFIQ0001" headed files AND headerless raw i16
//          IQ files by parsing <fs>_<bits>bit from the filename) and streams calibrated
//          complex128 samples in real time (looping seamlessly at EOF).
//   3. Audio_Ring_Recorder:
//        - Records 1 GiB (1,073,741,824 bytes) of 48,000 Hz 16-bit Stereo PCM audio
//          (= 268,435,456 frames = 5,592.4 s = 1h 33m 12s maximum rolling audio history!).
//        - Dumps chronological audio to /dev/shm/<name>.wav or any user-specified disk path
//          as a standards-compliant 48 kHz 16-bit Stereo RIFF/WAVE file.

package main

import "core:fmt"
import "core:math"
import "core:os"
import "core:strconv"
import "core:strings"
import "core:sync"
import "core:sys/linux"

// ---------------------------------------------------------------------------
// Constants & Self-Describing IQ File Header (64 bytes, packed little-endian)
// ---------------------------------------------------------------------------

IQ_FILE_MAGIC :: [8]u8{'R', 'F', 'I', 'Q', '0', '0', '0', '1'}

// 64-byte packed self-describing binary header written at the start of dumped .iq_<fs>_<bits>bit files.
IQ_File_Header :: struct #packed {
	magic          : [8]u8,
	sample_rate_hz : f64,
	center_freq_hz : f64,
	adc_bits       : i32,
	reserved_i32   : i32,
	num_samples    : u64,
	reserved_pad   : [24]u8,
}

// 4-byte packed 16-bit signed Stereo PCM audio frame (Left + Right) for 48 kHz WAV recording.
Stereo_PCM16 :: struct #packed {
	l : i16,
	r : i16,
}

AUDIO_REC_DEFAULT_BYTES :: u64(1) << 30 // 1 GiB = 1,073,741,824 bytes = 1h 33m 12s @ 48 kHz Stereo!

// Read Linux /proc/meminfo MemAvailable in GiB (returns 0.0 if unreadable).
linux_available_ram_gib :: proc() -> f64 {
	data, err := os.read_entire_file("/proc/meminfo", context.temp_allocator)
	if err != nil {
		return 0.0
	}
	text := string(data)
	for line in strings.split_lines_iterator(&text) {
		if strings.has_prefix(line, "MemAvailable:") {
			rest := strings.trim_space(line[len("MemAvailable:"):])
			fields := strings.fields(rest, context.temp_allocator)
			if len(fields) >= 1 {
				if kb, ok := strconv.parse_u64(fields[0]); ok {
					return f64(kb) / (1024.0 * 1024.0)
				}
			}
		}
	}
	return 0.0
}

// ---------------------------------------------------------------------------
// 1. 16 GB / 32 GB Circular RAM IQ Buffer (mmap demand-paged)
// ---------------------------------------------------------------------------

// 16 GB / 32 GB demand-paged mmap circular RAM buffer capturing raw 4-byte i16 IQ pairs.
IQ_Ring_Recorder :: struct {
	mutex          : sync.Mutex,
	active         : bool,
	raw_ptr        : rawptr,
	mapped_bytes   : u64,
	cap_samples    : u64,
	write_pos      : u64,
	valid_samples  : u64,
	size_gb        : int, // 0 = OFF, 16 = 16 GiB, 32 = 32 GiB (or custom)

	sample_rate_hz : f64,
	center_freq_hz : f64,
	adc_bits       : int,
}

// Maps an anonymous page-aligned circular IQ RAM buffer of byte_size bytes via Linux mmap.
iq_ring_enable_bytes :: proc(r: ^IQ_Ring_Recorder, byte_size: u64, label_gb: int, fs_hz, center_hz: f64) -> (bool, string) {
	sync.mutex_lock(&r.mutex)
	defer sync.mutex_unlock(&r.mutex)

	iq_ring_free_unlocked(r)
	if byte_size < 4096 {
		return false, "IQ ring size too small"
	}

	// Align size to 4096-byte page boundary
	aligned := (byte_size + 4095) & ~u64(4095)
	ptr, err := linux.mmap(0, uint(aligned), {.READ, .WRITE}, {.PRIVATE, .ANONYMOUS, .NORESERVE})
	if err != .NONE || ptr == nil {
		return false, fmt.tprintf("mmap(%d GiB) failed: %v", label_gb, err)
	}

	r.raw_ptr        = ptr
	r.mapped_bytes   = aligned
	r.cap_samples    = aligned / u64(size_of(Raw_IQ_Pair))
	r.write_pos      = 0
	r.valid_samples  = 0
	r.size_gb        = label_gb
	r.sample_rate_hz = fs_hz
	r.center_freq_hz = center_hz
	r.adc_bits       = sdr_adc_bit_depth(fs_hz)
	r.active         = true

	avail_gib := linux_available_ram_gib()
	max_s := f64(r.cap_samples) / max(1.0, fs_hz)
	if avail_gib > 0.1 && f64(aligned) / f64(u64(1) << 30) > avail_gib {
		return true, fmt.tprintf("IQ Ring %d GB ON (max %.0fs @ %.1f MSPS; demand-paged, free RAM %.1f GiB)",
			label_gb, max_s, fs_hz / 1e6, avail_gib)
	}
	return true, fmt.tprintf("IQ Ring %d GB ON (max %.0fs = %.1f min @ %.2f MSPS %d-bit)",
		label_gb, max_s, max_s / 60.0, fs_hz / 1e6, r.adc_bits)
}

// Enables a circular IQ RAM buffer of gb gigabytes (0 disables and unmaps memory).
iq_ring_enable_gb :: proc(r: ^IQ_Ring_Recorder, gb: int, fs_hz, center_hz: f64) -> (bool, string) {
	if gb <= 0 {
		iq_ring_disable(r)
		return true, "IQ Circular RAM Recorder: OFF (memory released)"
	}
	bytes := u64(gb) * (u64(1) << 30)
	return iq_ring_enable_bytes(r, bytes, gb, fs_hz, center_hz)
}

// Unmaps the mmap IQ ring memory and resets fields (caller must hold r.mutex).
@(private="file")
iq_ring_free_unlocked :: proc(r: ^IQ_Ring_Recorder) {
	if r.raw_ptr != nil && r.mapped_bytes > 0 {
		_ = linux.munmap(r.raw_ptr, uint(r.mapped_bytes))
	}
	r.raw_ptr       = nil
	r.mapped_bytes  = 0
	r.cap_samples   = 0
	r.write_pos     = 0
	r.valid_samples = 0
	r.size_gb       = 0
	r.active        = false
}

// Thread-safely unmaps and disables the IQ circular RAM recorder.
iq_ring_disable :: proc(r: ^IQ_Ring_Recorder) {
	sync.mutex_lock(&r.mutex)
	defer sync.mutex_unlock(&r.mutex)
	iq_ring_free_unlocked(r)
}

// Clears recorded sample pointers and updates metadata when sample rate or center frequency changes.
iq_ring_reset :: proc(r: ^IQ_Ring_Recorder, fs_hz, center_hz: f64) {
	sync.mutex_lock(&r.mutex)
	defer sync.mutex_unlock(&r.mutex)
	r.write_pos      = 0
	r.valid_samples  = 0
	r.sample_rate_hz = fs_hz
	r.center_freq_hz = center_hz
	r.adc_bits       = sdr_adc_bit_depth(fs_hz)
}

// Record complex128 RF samples into the circular IQ RAM buffer (as lossless 16-bit signed pairs).
iq_ring_push_complex :: proc(r: ^IQ_Ring_Recorder, samples: []complex128, fs_hz, center_hz: f64) {
	if !r.active || len(samples) == 0 {
		return
	}
	sync.mutex_lock(&r.mutex)
	defer sync.mutex_unlock(&r.mutex)
	if !r.active || r.raw_ptr == nil || r.cap_samples == 0 {
		return
	}

	// If sample rate or center frequency changed significantly, reset ring so dump stays coherent!
	if math.abs(r.sample_rate_hz - fs_hz) > 10.0 || math.abs(r.center_freq_hz - center_hz) > 100.0 {
		r.write_pos      = 0
		r.valid_samples  = 0
		r.sample_rate_hz = fs_hz
		r.center_freq_hz = center_hz
		r.adc_bits       = sdr_adc_bit_depth(fs_hz)
	}

	buf := ([^]Raw_IQ_Pair)(r.raw_ptr)
	cap_n := r.cap_samples
	w := r.write_pos
	for z in samples {
		vi := i16(math.clamp(math.round(real(z) * SDR_FULL_SCALE), -32767.0, 32767.0))
		vq := i16(math.clamp(math.round(imag(z) * SDR_FULL_SCALE), -32767.0, 32767.0))
		buf[w] = Raw_IQ_Pair{i = vi, q = vq}
		w += 1
		if w >= cap_n { w = 0 }
	}
	r.write_pos = w
	r.valid_samples = min(cap_n, r.valid_samples + u64(len(samples)))
}

// Returns thread-safe snapshot of IQ recorder active flag, size in GB, recorded seconds, and max seconds.
iq_ring_stats :: proc(r: ^IQ_Ring_Recorder) -> (active: bool, size_gb: int, rec_sec: f64, max_sec: f64) {
	sync.mutex_lock(&r.mutex)
	defer sync.mutex_unlock(&r.mutex)
	if !r.active || r.cap_samples == 0 {
		return false, 0, 0.0, 0.0
	}
	fs := max(1.0, r.sample_rate_hz)
	return true, r.size_gb, f64(r.valid_samples) / fs, f64(r.cap_samples) / fs
}

// Build standardized IQ dump path:
//   Bare name "capture" -> "/dev/shm/capture.iq_6000000_14bit"
//   Custom path "/tmp/test" -> "/tmp/test.iq_6000000_14bit"
iq_build_dump_path :: proc(user_name: string, fs_hz: f64, bits: int) -> string {
	clean := strings.trim_space(user_name)
	if len(clean) == 0 {
		clean = "rf_capture"
	}
	suffix := fmt.tprintf(".iq_%d_%dbit", i64(math.round(fs_hz)), bits)
	base := clean
	if !strings.contains(base, "/") {
		base = fmt.tprintf("/dev/shm/%s", clean)
	}
	if strings.has_suffix(base, suffix) {
		return base
	}
	return fmt.tprintf("%s%s", base, suffix)
}

// Dump entire chronological circular IQ RAM buffer to disk (/dev/shm/<name>.iq_<fs>_<bits>bit).
iq_ring_dump_to_file :: proc(r: ^IQ_Ring_Recorder, user_name: string) -> (ok: bool, path: string, msg: string) {
	sync.mutex_lock(&r.mutex)
	defer sync.mutex_unlock(&r.mutex)

	if !r.active || r.raw_ptr == nil || r.valid_samples == 0 {
		return false, "", "IQ ring buffer is OFF or empty (press Shift+D to enable 16/32 GB IQ recording)"
	}

	out_path := iq_build_dump_path(user_name, r.sample_rate_hz, r.adc_bits)
	f, err := os.open(out_path, {.Write, .Create, .Trunc}, os.Permissions_Default_File)
	if err != nil {
		return false, out_path, fmt.tprintf("Failed to create %s: %v", out_path, err)
	}
	defer os.close(f)

	hdr := IQ_File_Header{
		magic          = IQ_FILE_MAGIC,
		sample_rate_hz = r.sample_rate_hz,
		center_freq_hz = r.center_freq_hz,
		adc_bits       = i32(r.adc_bits),
		num_samples    = r.valid_samples,
	}
	hdr_bytes := ([^]u8)(&hdr)[:size_of(IQ_File_Header)]
	if _, werr := os.write(f, hdr_bytes); werr != nil {
		return false, out_path, fmt.tprintf("Write header failed on %s: %v", out_path, werr)
	}

	// Stream chronologically from oldest sample to newest in 4 MiB chunks
	cap_n := r.cap_samples
	count := r.valid_samples
	start_idx := (r.write_pos + cap_n - count) % cap_n
	raw_bytes := ([^]u8)(r.raw_ptr)
	elem_sz := u64(size_of(Raw_IQ_Pair))
	chunk_elems :: u64(1 << 20) // 1M pairs = 4 MiB per write

	// Segment 1: start_idx .. min(cap_n, start_idx + count)
	first_n := min(count, cap_n - start_idx)
	rem := first_n
	pos := start_idx
	for rem > 0 {
		take := min(rem, chunk_elems)
		off_b := pos * elem_sz
		len_b := take * elem_sz
		if _, werr := os.write(f, raw_bytes[off_b : off_b + len_b]); werr != nil {
			return false, out_path, fmt.tprintf("Write failed (out of space on /dev/shm?): %v", werr)
		}
		pos += take
		rem -= take
	}

	// Segment 2 (wrap-around): 0 .. (count - first_n)
	second_n := count - first_n
	rem = second_n
	pos = 0
	for rem > 0 {
		take := min(rem, chunk_elems)
		off_b := pos * elem_sz
		len_b := take * elem_sz
		if _, werr := os.write(f, raw_bytes[off_b : off_b + len_b]); werr != nil {
			return false, out_path, fmt.tprintf("Write failed on wrap segment: %v", werr)
		}
		pos += take
		rem -= take
	}

	mb := f64(count * elem_sz) / (1024.0 * 1024.0)
	dur := f64(count) / max(1.0, r.sample_rate_hz)
	return true, out_path, fmt.tprintf("Dumped %.1f MB (%.1fs) -> %s", mb, dur, out_path)
}

// ---------------------------------------------------------------------------
// 2. IQ File Replayer (Loads .iq_<fs>_<bits>bit files & loops in real time!)
// ---------------------------------------------------------------------------

// Real-time looping reader for dumped .iq_<fs>_<bits>bit and headerless raw i16 IQ files.
IQ_File_Replayer :: struct {
	active         : bool,
	path           : string,
	file           : ^os.File,
	data_offset    : i64, // 64 if "RFIQ0001" header present, 0 if raw headerless i16 IQ
	sample_rate_hz : f64,
	center_freq_hz : f64,
	adc_bits       : int,
	total_samples  : u64,
	cur_sample     : u64,
	read_scratch   : []Raw_IQ_Pair,
}

// Parse sample rate & bit depth from filename like "capture.iq_6000000_14bit"
iq_parse_filename_meta :: proc(path: string) -> (fs_hz: f64, bits: int, ok: bool) {
	idx := strings.last_index(path, ".iq_")
	if idx < 0 { return 0.0, 14, false }
	tail := path[idx + 4:]
	parts := strings.split(tail, "_", context.temp_allocator)
	if len(parts) == 0 { return 0.0, 14, false }

	fs_str := strings.trim_suffix(strings.to_lower(parts[0], context.temp_allocator), "hz")
	if v, ok_fs := strconv.parse_f64(fs_str); ok_fs && v >= 100_000.0 && v <= 20_000_000.0 {
		fs_hz = v
	} else {
		return 0.0, 14, false
	}

	bits = sdr_adc_bit_depth(fs_hz)
	if len(parts) >= 2 {
		b_str := strings.trim_suffix(strings.to_lower(parts[1], context.temp_allocator), "bit")
		if b, ok_b := strconv.parse_int(b_str); ok_b && b >= 8 && b <= 16 {
			bits = b
		}
	}
	return fs_hz, bits, true
}

// Opens an IQ file, parses RFIQ0001 header or filename metadata, and prepares looping complex128 playback.
iq_replay_open :: proc(rp: ^IQ_File_Replayer, path: string, fallback_fs_hz, fallback_center_hz: f64) -> (bool, string) {
	iq_replay_close(rp)

	f, err := os.open(path, {.Read})
	if err != nil {
		return false, fmt.tprintf("Cannot open IQ file '%s': %v", path, err)
	}
	file_sz, serr := os.file_size(f)
	if serr != nil || file_sz < i64(size_of(Raw_IQ_Pair)) {
		os.close(f)
		return false, fmt.tprintf("IQ file '%s' is empty or unreadable", path)
	}

	// Probe for 64-byte "RFIQ0001" header
	hdr: IQ_File_Header
	data_off: i64 = 0
	fs_hz := fallback_fs_hz
	fc_hz := fallback_center_hz
	bits  := sdr_adc_bit_depth(fs_hz)

	if file_sz >= i64(size_of(IQ_File_Header)) {
		hdr_bytes := ([^]u8)(&hdr)[:size_of(IQ_File_Header)]
		n_rd, rerr := os.read(f, hdr_bytes)
		if rerr == nil && n_rd == size_of(IQ_File_Header) && hdr.magic == IQ_FILE_MAGIC {
			data_off = i64(size_of(IQ_File_Header))
			if hdr.sample_rate_hz >= 100_000.0 && hdr.sample_rate_hz <= 20_000_000.0 {
				fs_hz = hdr.sample_rate_hz
			}
			if hdr.center_freq_hz >= 50_000.0 && hdr.center_freq_hz <= 2_000_000_000.0 {
				fc_hz = hdr.center_freq_hz
			}
			if hdr.adc_bits >= 8 && hdr.adc_bits <= 16 {
				bits = int(hdr.adc_bits)
			}
		} else {
			_, _ = os.seek(f, 0, .Start)
			if p_fs, p_bits, ok_p := iq_parse_filename_meta(path); ok_p {
				fs_hz = p_fs
				bits = p_bits
			}
		}
	} else {
		if p_fs, p_bits, ok_p := iq_parse_filename_meta(path); ok_p {
			fs_hz = p_fs
			bits = p_bits
		}
	}

	data_bytes := max(i64(0), file_sz - data_off)
	tot_samps := u64(data_bytes) / u64(size_of(Raw_IQ_Pair))
	if tot_samps == 0 {
		os.close(f)
		return false, fmt.tprintf("IQ file '%s' contains zero samples", path)
	}

	rp.file           = f
	rp.path           = strings.clone(path)
	rp.data_offset    = data_off
	rp.sample_rate_hz = fs_hz
	rp.center_freq_hz = fc_hz
	rp.adc_bits       = bits
	rp.total_samples  = tot_samps
	rp.cur_sample     = 0
	rp.read_scratch   = make([]Raw_IQ_Pair, 65536)
	rp.active         = true

	dur := f64(tot_samps) / max(1.0, fs_hz)
	return true, fmt.tprintf("REPLAY active: %s (%.2f MSPS %d-bit, fc=%.4f MHz, %.1fs loop)",
		path, fs_hz / 1e6, bits, fc_hz / 1e6, dur)
}

// Closes the IQ replay file and frees its path string and read scratch buffer.
iq_replay_close :: proc(rp: ^IQ_File_Replayer) {
	if rp.file != nil {
		os.close(rp.file)
		rp.file = nil
	}
	if len(rp.path) > 0 {
		delete(rp.path)
		rp.path = ""
	}
	if len(rp.read_scratch) > 0 {
		delete(rp.read_scratch)
		rp.read_scratch = nil
	}
	rp.active = false
	rp.total_samples = 0
	rp.cur_sample = 0
}

// Read next block of complex128 samples from IQ replay file (looping seamlessly at EOF).
iq_replay_read_complex :: proc(rp: ^IQ_File_Replayer, dst: []complex128) -> int {
	if !rp.active || rp.file == nil || len(dst) == 0 {
		return 0
	}
	want := min(len(dst), len(rp.read_scratch))
	out_idx := 0
	inv_fs :: 1.0 / SDR_FULL_SCALE

	for out_idx < want {
		need := want - out_idx
		byte_buf := ([^]u8)(&rp.read_scratch[0])[:need * size_of(Raw_IQ_Pair)]
		n_b, rerr := os.read(rp.file, byte_buf)
		got_pairs := n_b / size_of(Raw_IQ_Pair)
		if got_pairs > 0 {
			for k in 0 ..< got_pairs {
				p := rp.read_scratch[k]
				dst[out_idx] = complex(f64(p.i) * inv_fs, f64(p.q) * inv_fs)
				out_idx += 1
			}
			rp.cur_sample += u64(got_pairs)
		}
		if got_pairs < need || rerr != nil {
			// Seamless loop back to start of IQ sample payload
			_, _ = os.seek(rp.file, rp.data_offset, .Start)
			rp.cur_sample = 0
			if got_pairs == 0 {
				break
			}
		}
	}
	return out_idx
}

// ---------------------------------------------------------------------------
// 3. 1 GB 48 kHz Stereo Audio Circular RAM Buffer & RIFF/WAVE (.wav) Exporter
//    1 GiB = 1,073,741,824 bytes = 268,435,456 Stereo 16-bit PCM frames
//    Max Rolling Duration @ 48,000 Hz = 5,592.4 s = 1h 33m 12s (93.2 minutes)!
// ---------------------------------------------------------------------------

// Standard 44-byte little-endian RIFF/WAVE PCM header (48 kHz, 2 channels, 16-bit).
WAV_Header_44 :: struct #packed {
	riff_id       : [4]u8, // "RIFF"
	riff_size     : u32,   // 36 + data_bytes
	wave_id       : [4]u8, // "WAVE"
	fmt_id        : [4]u8, // "fmt "
	fmt_size      : u32,   // 16 (PCM)
	audio_format  : u16,   // 1 (Linear PCM)
	num_channels  : u16,   // 2 (Stereo)
	sample_rate   : u32,   // 48000
	byte_rate     : u32,   // 48000 * 2 * 2 = 192000
	block_align   : u16,   // 4 bytes per stereo frame
	bits_per_samp : u16,   // 16
	data_id       : [4]u8, // "data"
	data_size     : u32,   // Payload bytes
}

// 1 GiB demand-paged mmap circular RAM buffer storing up to 93m12s of 48 kHz 16-bit Stereo PCM audio.
Audio_Ring_Recorder :: struct {
	mutex        : sync.Mutex,
	active       : bool,
	raw_ptr      : rawptr,
	mapped_bytes : u64,
	cap_frames   : u64, // Number of 48 kHz Stereo_PCM16 frames
	write_pos    : u64,
	valid_frames : u64,
	prev_l       : f64, // For exact 2x 24 kHz -> 48 kHz linear interpolation
	prev_r       : f64,
}

// Maps an anonymous circular audio RAM buffer (default 1 GiB) via Linux mmap.
audio_ring_enable_bytes :: proc(ar: ^Audio_Ring_Recorder, byte_size: u64 = AUDIO_REC_DEFAULT_BYTES) -> (bool, string) {
	sync.mutex_lock(&ar.mutex)
	defer sync.mutex_unlock(&ar.mutex)

	audio_ring_free_unlocked(ar)
	if byte_size < 4096 {
		return false, "Audio ring size too small"
	}
	aligned := (byte_size + 4095) & ~u64(4095)
	ptr, err := linux.mmap(0, uint(aligned), {.READ, .WRITE}, {.PRIVATE, .ANONYMOUS, .NORESERVE})
	if err != .NONE || ptr == nil {
		return false, fmt.tprintf("Audio ring mmap failed: %v", err)
	}

	ar.raw_ptr      = ptr
	ar.mapped_bytes = aligned
	ar.cap_frames   = aligned / u64(size_of(Stereo_PCM16))
	ar.write_pos    = 0
	ar.valid_frames = 0
	ar.prev_l       = 0.0
	ar.prev_r       = 0.0
	ar.active       = true

	max_s := f64(ar.cap_frames) / AUDIO_OUT_RATE_HZ
	mins := int(max_s) / 60
	secs := int(max_s) % 60
	return true, fmt.tprintf("Audio 1 GB 48kHz WAV Ring ON (max recording: %dm%02ds = %.1f min)", mins, secs, max_s / 60.0)
}

// Unmaps the audio circular RAM buffer and clears counters (caller must hold ar.mutex).
@(private="file")
audio_ring_free_unlocked :: proc(ar: ^Audio_Ring_Recorder) {
	if ar.raw_ptr != nil && ar.mapped_bytes > 0 {
		_ = linux.munmap(ar.raw_ptr, uint(ar.mapped_bytes))
	}
	ar.raw_ptr      = nil
	ar.mapped_bytes = 0
	ar.cap_frames   = 0
	ar.write_pos    = 0
	ar.valid_frames = 0
	ar.active       = false
}

// Thread-safely unmaps and disables the 1 GB audio circular RAM recorder.
audio_ring_disable :: proc(ar: ^Audio_Ring_Recorder) {
	sync.mutex_lock(&ar.mutex)
	defer sync.mutex_unlock(&ar.mutex)
	audio_ring_free_unlocked(ar)
}

// Push 24 kHz Stereo f64 audio into 48 kHz 16-bit Stereo PCM circular RAM buffer (2x upsampled).
audio_ring_push_24k_stereo :: proc(ar: ^Audio_Ring_Recorder, left_24k: []f64, right_24k: []f64) {
	if !ar.active || len(left_24k) == 0 {
		return
	}
	n := min(len(left_24k), len(right_24k))
	sync.mutex_lock(&ar.mutex)
	defer sync.mutex_unlock(&ar.mutex)
	if !ar.active || ar.raw_ptr == nil || ar.cap_frames == 0 {
		return
	}

	buf := ([^]Stereo_PCM16)(ar.raw_ptr)
	cap_n := ar.cap_frames
	w := ar.write_pos
	pl := ar.prev_l
	pr := ar.prev_r

	for i in 0 ..< n {
		sl := math.clamp(left_24k[i], -1.0, 1.0)
		sr := math.clamp(right_24k[i], -1.0, 1.0)
		ml := 0.5 * (pl + sl)
		mr := 0.5 * (pr + sr)
		pl = sl
		pr = sr

		buf[w] = Stereo_PCM16{l = i16(math.round(ml * 32767.0)), r = i16(math.round(mr * 32767.0))}
		w += 1
		if w >= cap_n { w = 0 }

		buf[w] = Stereo_PCM16{l = i16(math.round(sl * 32767.0)), r = i16(math.round(sr * 32767.0))}
		w += 1
		if w >= cap_n { w = 0 }
	}
	ar.prev_l = pl
	ar.prev_r = pr
	ar.write_pos = w
	ar.valid_frames = min(cap_n, ar.valid_frames + u64(n * 2))
}

// Returns active state, recorded audio duration (s), and maximum circular capacity duration (s).
audio_ring_stats :: proc(ar: ^Audio_Ring_Recorder) -> (active: bool, rec_sec: f64, max_sec: f64) {
	sync.mutex_lock(&ar.mutex)
	defer sync.mutex_unlock(&ar.mutex)
	if !ar.active || ar.cap_frames == 0 {
		return false, 0.0, f64(AUDIO_REC_DEFAULT_BYTES / u64(size_of(Stereo_PCM16))) / AUDIO_OUT_RATE_HZ
	}
	return true, f64(ar.valid_frames) / AUDIO_OUT_RATE_HZ, f64(ar.cap_frames) / AUDIO_OUT_RATE_HZ
}

// Resolves user WAV filename into /dev/shm/<name>.wav (if bare) or preserves custom path with .wav suffix.
audio_build_wav_path :: proc(user_path: string) -> string {
	clean := strings.trim_space(user_path)
	if len(clean) == 0 {
		clean = "rf_audio"
	}
	base := clean
	if !strings.contains(base, "/") {
		base = fmt.tprintf("/dev/shm/%s", clean)
	}
	if !strings.has_suffix(strings.to_lower(base, context.temp_allocator), ".wav") {
		base = fmt.tprintf("%s.wav", base)
	}
	return base
}

// Dump rolling 48 kHz Stereo audio buffer to a standard RIFF/WAVE (.wav) file on /dev/shm or disk!
audio_ring_dump_wav :: proc(ar: ^Audio_Ring_Recorder, user_path: string) -> (ok: bool, path: string, msg: string) {
	sync.mutex_lock(&ar.mutex)
	defer sync.mutex_unlock(&ar.mutex)

	if !ar.active || ar.raw_ptr == nil || ar.valid_frames == 0 {
		return false, "", "Audio 1 GB ring buffer is OFF or empty (press Shift+V to enable)"
	}

	out_path := audio_build_wav_path(user_path)
	f, err := os.open(out_path, {.Write, .Create, .Trunc}, os.Permissions_Default_File)
	if err != nil {
		return false, out_path, fmt.tprintf("Failed to create WAV %s: %v", out_path, err)
	}
	defer os.close(f)

	elem_sz := u64(size_of(Stereo_PCM16))
	count := ar.valid_frames
	data_bytes := u32(min(u64(0xFFFF_FF00), count * elem_sz))

	wav_hdr := WAV_Header_44{
		riff_id       = {'R', 'I', 'F', 'F'},
		riff_size     = 36 + data_bytes,
		wave_id       = {'W', 'A', 'V', 'E'},
		fmt_id        = {'f', 'm', 't', ' '},
		fmt_size      = 16,
		audio_format  = 1, // PCM
		num_channels  = 2, // Stereo
		sample_rate   = u32(AUDIO_OUT_RATE_HZ),
		byte_rate     = u32(AUDIO_OUT_RATE_HZ) * 4,
		block_align   = 4,
		bits_per_samp = 16,
		data_id       = {'d', 'a', 't', 'a'},
		data_size     = data_bytes,
	}
	hdr_bytes := ([^]u8)(&wav_hdr)[:size_of(WAV_Header_44)]
	if _, werr := os.write(f, hdr_bytes); werr != nil {
		return false, out_path, fmt.tprintf("WAV header write failed: %v", werr)
	}

	cap_n := ar.cap_frames
	start_idx := (ar.write_pos + cap_n - count) % cap_n
	raw_bytes := ([^]u8)(ar.raw_ptr)
	chunk_elems :: u64(1 << 20) // 4 MiB per write

	first_n := min(count, cap_n - start_idx)
	rem := first_n
	pos := start_idx
	for rem > 0 {
		take := min(rem, chunk_elems)
		off_b := pos * elem_sz
		len_b := take * elem_sz
		if _, werr := os.write(f, raw_bytes[off_b : off_b + len_b]); werr != nil {
			return false, out_path, fmt.tprintf("WAV write failed: %v", werr)
		}
		pos += take
		rem -= take
	}
	second_n := count - first_n
	rem = second_n
	pos = 0
	for rem > 0 {
		take := min(rem, chunk_elems)
		off_b := pos * elem_sz
		len_b := take * elem_sz
		if _, werr := os.write(f, raw_bytes[off_b : off_b + len_b]); werr != nil {
			return false, out_path, fmt.tprintf("WAV write failed on wrap segment: %v", werr)
		}
		pos += take
		rem -= take
	}

	mb := f64(data_bytes) / (1024.0 * 1024.0)
	dur := f64(count) / AUDIO_OUT_RATE_HZ
	return true, out_path, fmt.tprintf("Saved %.1f MB WAV (%.1fs @ 48kHz Stereo) -> %s", mb, dur, out_path)
}
