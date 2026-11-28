// Signal Detection, Band-Edge Refinement, ON/OFF Granular Tracking, and Sorting
//
// Discovers signals (including sub-noise signals down to -20 dB SNR) from
// Spectrum_Engine's matched-bandwidth Z-score map, refines [f_start, f_stop],
// tracks ON/OFF state transitions at ~50 ms granularity, maintains a rolling
// activity sparkline, and provides frequency / power / modulation sorting.

package main

import "core:math"
import "core:os"
import "core:slice"
import "core:sync"
import "core:thread"

// Persistent state of one detected RF emitter including band edges, modulation dossier, and 50 ms ON/OFF history.
Signal_Track :: struct {
	id                    : int,
	valid                 : bool,

	// Frequency bounds & classification
	f_start_hz            : f64,
	f_stop_hz             : f64,
	f_center_hz           : f64,
	bw_hz                 : f64,
	mod                   : Modulation_Type,
	confidence            : f64,
	reason                : string,
	cb_channel            : int, // 1..40 if inside Portugal CB band, 0 otherwise

	// Full archaeological feature dossier
	features              : Signal_Features,

	// High-granularity ON/OFF temporal tracking (milliseconds since epoch)
	is_on                 : bool,
	first_seen_ms         : i64,
	last_seen_ms          : i64,
	last_change_ms        : i64,
	last_update_ms        : i64,
	total_on_ms           : i64,
	total_obs_ms          : i64,
	last_burst_ms         : i64, // Duration of most recent completed ON burst
	last_pause_ms         : i64, // Duration of most recent completed OFF pause
	transition_count      : int,
	missed_scans          : int,

	// Rolling ON/OFF sparkline (true = ON, false = OFF)
	timeline              : [TIMELINE_SLOTS]bool,
	timeline_head         : int,
	timeline_count        : int,
}

// Categories of discrete track lifecycle events emitted for structured UTC logging.
Signal_Event_Kind :: enum {
	New_Signal,
	Key_On,
	Key_Off,
	Class_Changed,
}

// Timestamped track lifecycle event queued by Signal_Tracker for Signal_Logger.
Signal_Event :: struct {
	kind         : Signal_Event_Kind,
	timestamp_ms : i64,
	track_id     : int,
	duration_ms  : i64, // Duration of completed burst/pause on Key_On/Key_Off
	old_mod      : Modulation_Type,
	track_copy   : Signal_Track,
}

// Task payload dispatched across all CPU cores for parallel per-signal deep IQ classification.
Parallel_IQ_Job :: struct {
	wb_iq        : []complex128,
	fs_wb        : f64,
	center_wb_hz : f64,
	feats        : ^Signal_Features,
	done_wg      : ^sync.Wait_Group,
}

// Worker callback executed concurrently on CPU pool threads (up to 24 cores on Core Ultra 9 285K!).
@(private="file")
parallel_iq_worker_proc :: proc(task: thread.Task) {
	job := (^Parallel_IQ_Job)(task.data)
	analyze_wideband_iq_for_signal(job.wb_iq, job.fs_wb, job.center_wb_hz, job.feats)
	sync.wait_group_done(job.done_wg)
}

// Discovers, associates, refines, sorts, and tracks up to MAX_SIGNALS emitters with 50 ms ON/OFF timelines.
Signal_Tracker :: struct {
	tracks         : [MAX_SIGNALS]Signal_Track,
	track_count    : int,
	next_id        : int,
	selected_id    : int, // Currently monitored / audio-tuned signal ID (0 = none)

	// Detection thresholds (calibrated for Z-score significance)
	detect_z_min   : f64, // Default 4.6 sigma (false-alarm rate < 1.3e-5!)
	fast_on_z      : f64, // Fast ~120 ms Z-score threshold for ON/OFF keying

	// Persistent multi-core worker thread pool for parallel per-signal IQ classification
	pool           : ^thread.Pool,
	worker_threads : int,

	// Pending events for logger
	events         : [dynamic]Signal_Event,
}

// Creates a Signal_Tracker with calibrated 4.6-sigma detection threshold and event queue.
tracker_init :: proc() -> Signal_Tracker {
	return Signal_Tracker{
		next_id        = 1,
		detect_z_min   = 4.6,
		fast_on_z      = 2.6,
		worker_threads = 1,
		events         = make([dynamic]Signal_Event, 0, 64),
	}
}

// Initializes a persistent heap-allocated worker thread pool utilizing all CPU cores (0 = auto-detect, e.g. 24).
tracker_init_pool :: proc(tr: ^Signal_Tracker, requested_threads: int = 0) {
	if tr.pool != nil {
		return
	}
	cores := os.get_processor_core_count()
	if cores < 1 { cores = 4 }
	n_thr := math.clamp(requested_threads, 1, 64) if requested_threads > 0 else math.clamp(cores, 2, 64)
	tr.worker_threads = n_thr
	if n_thr <= 1 {
		return
	}
	tr.pool = new(thread.Pool)
	thread.pool_init(tr.pool, context.allocator, n_thr)
	thread.pool_start(tr.pool)
}

// Shuts down the multi-core worker pool and frees the dynamic event queue inside Signal_Tracker.
tracker_destroy :: proc(tr: ^Signal_Tracker) {
	if tr.pool != nil {
		thread.pool_join(tr.pool)
		thread.pool_destroy(tr.pool)
		free(tr.pool)
		tr.pool = nil
	}
	delete(tr.events)
	tr^ = {}
}

// Removes all active signal tracks and pending events.
tracker_clear :: proc(tr: ^Signal_Tracker) {
	tr.track_count = 0
	tr.selected_id = 0
	clear(&tr.events)
}

// Fast ~50-100 ms ON/OFF activity update for all currently tracked signals.
// Uses se.psd_fast vs se.noise_floor so CW keying, voice syllables, and PTT
// ON/OFF transitions are timestamped at high temporal resolution!
tracker_update_fast_activity :: proc(tr: ^Signal_Tracker, se: ^Spectrum_Engine, now_ms: i64) {
	if se.total_frames < 2 {
		return
	}
	enbw := max(1.0, se.win.enbw_bins)

	for i in 0 ..< tr.track_count {
		tk := &tr.tracks[i]
		if !tk.valid { continue }

		b0 := spectrum_freq_to_bin(se, tk.f_start_hz)
		b1 := spectrum_freq_to_bin(se, tk.f_stop_hz)
		if b1 <= 1 || b0 >= se.fft_size - 2 {
			continue // Signal is in a different frequency tile right now
		}
		b0 = math.clamp(b0, 1, se.fft_size - 2)
		b1 = math.clamp(b1, b0 + 1, se.fft_size - 1)

		sum_fast := 0.0
		sum_nf := 0.0
		for b in b0 ..< b1 {
			sum_fast += se.psd_fast[b]
			sum_nf += se.noise_floor[b]
		}
		if sum_nf <= 1e-20 { continue }

		l_indep := max(1.0, f64(b1 - b0) / enbw)
		// Fast PSD averages ~2-4 frames
		fast_z := ((sum_fast - sum_nf) / sum_nf) * math.sqrt(l_indep * 2.5)

		// For deeply sub-noise continuous signals (SNR < -6 dB), fast 100ms frame
		// cannot see instantaneous SNR, so fall back to integrated Z-score presence.
		detected_now := false
		if tk.features.snr_db < -5.5 {
			detected_now = tk.features.z_score >= tr.detect_z_min * 0.85
		} else {
			// Hysteresis prevents rapid chatter on borderline signals
			thresh := tr.fast_on_z * (0.75 if tk.is_on else 1.0)
			detected_now = fast_z >= thresh
		}

		dt := max(i64(0), now_ms - tk.last_update_ms)
		if tk.last_update_ms == 0 { dt = 50 }
		tk.last_update_ms = now_ms
		tk.total_obs_ms += dt
		if tk.is_on {
			tk.total_on_ms += dt
		}

		// Record rolling timeline slot
		tk.timeline[tk.timeline_head] = detected_now
		tk.timeline_head = (tk.timeline_head + 1) % TIMELINE_SLOTS
		if tk.timeline_count < TIMELINE_SLOTS {
			tk.timeline_count += 1
		}

		if detected_now != tk.is_on {
			elapsed := max(i64(0), now_ms - tk.last_change_ms)
			if detected_now {
				tk.last_pause_ms = elapsed
				append(&tr.events, Signal_Event{
					kind         = .Key_On,
					timestamp_ms = now_ms,
					track_id     = tk.id,
					duration_ms  = elapsed,
					track_copy   = tk^,
				})
			} else {
				tk.last_burst_ms = elapsed
				append(&tr.events, Signal_Event{
					kind         = .Key_Off,
					timestamp_ms = now_ms,
					track_id     = tk.id,
					duration_ms  = elapsed,
					track_copy   = tk^,
				})
			}
			tk.is_on = detected_now
			tk.last_change_ms = now_ms
			tk.transition_count += 1
		}

		if detected_now {
			tk.last_seen_ms = now_ms
		}

		if tk.total_obs_ms > 0 {
			tk.features.duty_cycle_pct = 100.0 * f64(tk.total_on_ms) / f64(tk.total_obs_ms)
		}
	}
}

// Full archaeological scan of Spectrum_Engine across [scan_start_hz, scan_stop_hz].
// Finds all peaks above Z-threshold (both above AND below the noise floor), refines [f_start, f_stop],
// fans out per-signal deep IQ channelization & classification in PARALLEL across all CPU cores (e.g. 24
// threads on Intel Core Ultra 9 285K!), and merges results cleanly into Signal_Tracker.
tracker_scan_spectrum :: proc(
	tr            : ^Signal_Tracker,
	se            : ^Spectrum_Engine,
	ze            : ^Zoom_Engine,
	scan_start_hz : f64,
	scan_stop_hz  : f64,
	now_ms        : i64,
	wb_iq         : []complex128 = nil,
	fs_wb         : f64 = 0.0,
	center_wb_hz  : f64 = 0.0,
) {
	if se.total_frames < 4 {
		return
	}

	n := se.fft_size
	// Stay inside clean passband (exclude outermost 4% filter roll-off)
	margin := n / 25
	b_lo := math.clamp(spectrum_freq_to_bin(se, scan_start_hz), margin, n - margin - 1)
	b_hi := math.clamp(spectrum_freq_to_bin(se, scan_stop_hz), b_lo + 1, n - margin)

	// Temporary peak-detection candidate interval inside tracker_scan_spectrum.
	Candidate :: struct {
		peak_bin : int,
		b_start  : int,
		b_stop   : int,
		z_val    : f64,
	}

	cands := make([dynamic]Candidate, 0, 32)
	defer delete(cands)

	// Mark consumed bins so overlapping matched-filter templates don't double-report one signal
	claimed := make([]bool, n)
	defer delete(claimed)

	// Suppress immediate DC spike region (+/- 2 bins around center)
	dc := n / 2
	for b in max(0, dc - 2) ..= min(n - 1, dc + 2) {
		claimed[b] = true
	}

	// CLEAN / Iterative Matching-Pursuit peeling buffers:
	// Whenever a strong signal [b0..b1] is extracted, peel its energy down to noise_floor in work_psd
	// and refresh work_z ONLY in the affected neighborhood! This eliminates wide 28 kHz / 150 kHz
	// boxcar shoulders so weaker or sub-noise signals nearby are NEVER shadowed or starved!
	work_psd    := make([]f64, n);     defer delete(work_psd)
	work_z      := make([]f64, n);     defer delete(work_z)
	work_bw     := make([]f64, n);     defer delete(work_bw)
	work_prefix := make([]f64, n + 1); defer delete(work_prefix)
	copy(work_psd, se.psd_avg)
	copy(work_z,   se.matched_z)
	copy(work_bw,  se.matched_bw_hz)

	m_eff_p := max(1.0, se.eff_averages)
	sqrt_m_p := math.sqrt(m_eff_p)
	templates := MATCHED_BW_TEMPLATES
	max_tpl_half := 0
	for bw_hz in templates {
		if bw_hz > 50_000.0 && se.sample_rate_hz < 1_500_000.0 { continue }
		bins := int(math.round(bw_hz / se.bin_hz))
		if bins >= 2 && bins <= n / 8 && (bins / 2) > max_tpl_half {
			max_tpl_half = bins / 2
		}
	}

	// Greedy peak extraction in descending Z-score order (up to 48 unique signals per tile).
	for _ in 0 ..< 1024 {
		if len(cands) >= 48 {
			break
		}
		best_z := tr.detect_z_min
		best_b := -1
		for b in b_lo ..< b_hi {
			if claimed[b] { continue }
			if work_z[b] > best_z {
				best_z = work_z[b]
				best_b = b
			}
		}
		if best_b < 0 {
			break
		}

		// Refine exact [b_start, b_stop] around best_b using excess PSD and matched template BW
		est_bw := max(se.bin_hz, work_bw[best_b])
		half_est := max(1, int(math.round(0.5 * est_bw / se.bin_hz)))
		b0, b1 := refine_signal_edges(se, best_b, half_est, b_lo, b_hi)

		// Check if this peak is merely an outer boxcar shoulder of an already-accepted stronger candidate
		is_shoulder := false
		for prev in cands {
			prev_mid := (prev.b_start + prev.b_stop) / 2
			cur_mid := (b0 + b1) / 2
			prev_w := prev.b_stop - prev.b_start
			cur_w := b1 - b0
			tol_bins := max(int(math.round(1800.0 / se.bin_hz)), int(0.75 * f64(max(prev_w, cur_w))))
			if math.abs(cur_mid - prev_mid) <= tol_bins || (b0 <= prev.b_stop + 4 && b1 >= prev.b_start - 4) {
				is_shoulder = true
				break
			}
		}

		if !is_shoulder {
			append(&cands, Candidate{
				peak_bin = best_b,
				b_start  = b0,
				b_stop   = b1,
				z_val    = best_z,
			})
		}

		// Claim the refined span (plus shoulder bin itself if shoulder) so we never revisit it
		guard := max(2, (b1 - b0) / 8)
		c_lo := max(0, min(best_b - 2, b0 - guard))
		c_hi := min(n, max(best_b + 3, b1 + guard))
		for b in c_lo ..< c_hi {
			claimed[b] = true
		}

		// CLEAN Peel: strip accepted candidate out of work_psd and refresh work_z around [c_lo..c_hi]
		if !is_shoulder {
			for b in c_lo ..< c_hi {
				work_psd[b] = se.noise_floor[b]
			}
			work_prefix[0] = 0.0
			for b in 0 ..< n {
				work_prefix[b + 1] = work_prefix[b] + work_psd[b]
			}
			r0 := max(b_lo, c_lo - max_tpl_half - 4)
			r1 := min(b_hi, c_hi + max_tpl_half + 4)
			for i in r0 ..< r1 {
				nf := max(1e-20, se.noise_floor[i])
				work_z[i]  = ((work_psd[i] - nf) / nf) * sqrt_m_p
				work_bw[i] = se.bin_hz
			}
			for bw_hz in templates {
				if bw_hz > 50_000.0 && se.sample_rate_hz < 1_500_000.0 { continue }
				bins := int(math.round(bw_hz / se.bin_hz))
				if bins < 2 || bins > n / 8 { continue }
				half := bins / 2
				core_h := max(2, bins / 3)
				l_indep := max(1.0, f64(bins) / se.win.enbw_bins)
				tb_sqrt := math.sqrt(l_indep * m_eff_p)
				u0 := max(half, r0)
				u1 := min(n - half, r1)
				for i in u0 ..< u1 {
					lo := i - half
					hi := lo + bins
					e_band := work_prefix[hi] - work_prefix[lo]
					n_band := se.prefix_noise[hi] - se.prefix_noise[lo]
					if n_band <= 1e-20 { continue }
					if bw_hz >= 5000.0 {
						ec0 := max(lo, i - core_h)
						ec1 := min(hi, i + core_h)
						e_core := work_prefix[ec1] - work_prefix[ec0]
						n_core := se.prefix_noise[ec1] - se.prefix_noise[ec0]
						if n_core <= 1e-20 || e_core <= n_core { continue }
					}
					zb := ((e_band - n_band) / n_band) * tb_sqrt
					if zb > work_z[i] {
						work_z[i]  = zb
						work_bw[i] = bw_hz
					}
				}
			}
		}
	}

	// Mark existing in-view tracks as unmatched before association
	matched_track: [MAX_SIGNALS]bool

	// Stage A: Pre-filter valid non-overlapping candidates and extract fast wideband spectral features
	Valid_Cand :: struct {
		match_idx : int,
		feats     : Signal_Features,
	}
	valid_cands := make([dynamic]Valid_Cand, 0, len(cands))
	defer delete(valid_cands)

	for c in cands {
		f_lo := spectrum_bin_to_freq(se, c.b_start)
		f_hi := spectrum_bin_to_freq(se, c.b_stop)
		f_mid := 0.5 * (f_lo + f_hi)
		bw := max(se.bin_hz, f_hi - f_lo)

		// Skip weaker overlapping candidates so one signal never creates duplicate tracks!
		skip_dup := false
		for &vc in valid_cands {
			dist := math.abs(vc.feats.f_center_hz - f_mid)
			tol := math.max(1800.0, 0.75 * math.max(vc.feats.bw_hz, bw))
			ov := f_lo <= vc.feats.f_stop_hz + 500.0 && f_hi >= vc.feats.f_start_hz - 500.0
			if dist <= tol || ov {
				skip_dup = true
				break
			}
		}
		if skip_dup {
			continue
		}

		// Find existing unmatched track overlapping or near this frequency
		match_idx := -1
		best_dist := f64(1e30)
		for i in 0 ..< tr.track_count {
			tk := &tr.tracks[i]
			if !tk.valid || matched_track[i] { continue }
			dist := math.abs(tk.f_center_hz - f_mid)
			tol := math.max(1800.0, 0.75 * math.max(tk.bw_hz, bw))
			ov := f_lo <= tk.f_stop_hz + 500.0 && f_hi >= tk.f_start_hz - 500.0
			if (dist <= tol || ov) && dist < best_dist {
				best_dist = dist
				match_idx = i
			}
		}

		duty := 100.0
		if match_idx >= 0 {
			duty = tr.tracks[match_idx].features.duty_cycle_pct
		}
		feats := extract_spectral_features(se, c.b_start, c.b_stop, duty)
		// Reject phantom edge artifacts whose OWN extracted band [b_start..b_stop] has no real excess!
		if feats.z_score < tr.detect_z_min * 0.72 || feats.snr_db < -26.0 {
			continue
		}
		// Preserve peak matched Z-score only when extracted band itself is genuinely above baseline
		if c.z_val > feats.z_score && feats.z_score > 3.5 {
			feats.z_score = math.min(c.z_val, feats.z_score * 1.5)
		}
		if match_idx >= 0 {
			matched_track[match_idx] = true
		}
		append(&valid_cands, Valid_Cand{match_idx = match_idx, feats = feats})
	}

	// Stage B: Fan out deep per-signal IQ channelization & cumulant/CP/PN/STFT analysis
	//          in PARALLEL across ALL available CPU cores (e.g. 24 threads on Core Ultra 9 285K!)
	//          for EVERY detected signal in the IQ buffer (above AND below the noise floor!).
	if len(wb_iq) >= 2048 && fs_wb > 0.0 && len(valid_cands) > 0 {
		if tr.pool != nil && len(valid_cands) > 1 {
			jobs := make([]Parallel_IQ_Job, len(valid_cands))
			defer delete(jobs)
			wg: sync.Wait_Group
			sync.wait_group_add(&wg, len(valid_cands))
			for idx in 0 ..< len(valid_cands) {
				jobs[idx] = Parallel_IQ_Job{
					wb_iq        = wb_iq,
					fs_wb        = fs_wb,
					center_wb_hz = center_wb_hz,
					feats        = &valid_cands[idx].feats,
					done_wg      = &wg,
				}
				thread.pool_add_task(tr.pool, context.allocator, parallel_iq_worker_proc, &jobs[idx], idx)
			}
			sync.wait_group_wait(&wg)
			// Drain completed tasks from pool queue so memory stays strictly O(1) across long runs
			for _ in 0 ..< len(valid_cands) {
				_, _ = thread.pool_pop_done(tr.pool)
			}
		} else {
			for idx in 0 ..< len(valid_cands) {
				analyze_wideband_iq_for_signal(wb_iq, fs_wb, center_wb_hz, &valid_cands[idx].feats)
			}
		}
	}

	// Stage C: Apply 1.4648 Hz QRSS Zoom enrichment on selected channel, classify & merge tracks
	for &vc in valid_cands {
		match_idx := vc.match_idx
		feats := vc.feats

		// If this track is the currently selected audio/zoom channel, also enrich with 1.4648 Hz QRSS Zoom!
		if match_idx >= 0 && tr.tracks[match_idx].id == tr.selected_id && ze != nil {
			enrich_with_zoom_iq(&feats, ze)
		}

		cls := classify_signal(&feats)
		cb_ch := cb_portugal_find_channel(feats.f_center_hz)

		if match_idx >= 0 {
			tk := &tr.tracks[match_idx]
			old_mod := tk.mod
			// If deep zoom refined bandwidth dramatically (e.g. AM carrier -> full 5.4 kHz sidebands,
			// or wideband bin -> tight WSPR/FT8), adopt refined bounds immediately; else smooth gently
			if feats.bw_hz > tk.bw_hz * 1.45 || (feats.has_deep_iq && feats.bw_hz < tk.bw_hz * 0.5) {
				tk.f_start_hz  = feats.f_start_hz
				tk.f_stop_hz   = feats.f_stop_hz
			} else {
				tk.f_start_hz  = 0.7 * tk.f_start_hz  + 0.3 * feats.f_start_hz
				tk.f_stop_hz   = 0.7 * tk.f_stop_hz   + 0.3 * feats.f_stop_hz
			}
			tk.f_center_hz = 0.5 * (tk.f_start_hz + tk.f_stop_hz)
			tk.bw_hz       = max(se.bin_hz, tk.f_stop_hz - tk.f_start_hz)
			if feats.has_deep_iq && feats.bw_hz < se.bin_hz {
				tk.bw_hz = feats.bw_hz
			}
			tk.features    = feats
			tk.features.f_start_hz  = tk.f_start_hz
			tk.features.f_stop_hz   = tk.f_stop_hz
			tk.features.f_center_hz = tk.f_center_hz
			tk.features.bw_hz       = tk.bw_hz
			tk.mod         = cls.mod
			tk.confidence  = cls.confidence
			tk.reason      = cls.reason
			tk.cb_channel  = cb_ch
			tk.last_seen_ms = now_ms
			tk.missed_scans = 0

			if old_mod != cls.mod && cls.confidence >= 60.0 {
				append(&tr.events, Signal_Event{
					kind         = .Class_Changed,
					timestamp_ms = now_ms,
					track_id     = tk.id,
					old_mod      = old_mod,
					track_copy   = tk^,
				})
			}
		} else if tr.track_count < MAX_SIGNALS {
			id := tr.next_id
			tr.next_id += 1
			tk := Signal_Track{
				id             = id,
				valid          = true,
				f_start_hz     = feats.f_start_hz,
				f_stop_hz      = feats.f_stop_hz,
				f_center_hz    = feats.f_center_hz,
				bw_hz          = feats.bw_hz,
				mod            = cls.mod,
				confidence     = cls.confidence,
				reason         = cls.reason,
				cb_channel     = cb_ch,
				features       = feats,
				is_on          = true,
				first_seen_ms  = now_ms,
				last_seen_ms   = now_ms,
				last_change_ms = now_ms,
				last_update_ms = now_ms,
			}
			tr.tracks[tr.track_count] = tk
			matched_track[tr.track_count] = true
			tr.track_count += 1
			if tr.selected_id == 0 {
				tr.selected_id = id
			}
			append(&tr.events, Signal_Event{
				kind         = .New_Signal,
				timestamp_ms = now_ms,
				track_id     = id,
				track_copy   = tk,
			})
		}
	}

	// Age out tracks inside current view that vanished for > 45 scans (~45 s)
	write_i := 0
	for i in 0 ..< tr.track_count {
		tk := tr.tracks[i]
		if !tk.valid { continue }
		in_view := tk.f_center_hz >= scan_start_hz && tk.f_center_hz <= scan_stop_hz
		if in_view && !matched_track[i] {
			tk.missed_scans += 1
		}
		if tk.missed_scans > 45 && tk.id != tr.selected_id {
			continue // Prune stale vanished signal
		}
		tr.tracks[write_i] = tk
		write_i += 1
	}
	tr.track_count = write_i
}

// Refine exact [b_start, b_stop] of a detected signal around peak_bin.
refine_signal_edges :: proc(
	se       : ^Spectrum_Engine,
	peak_bin : int,
	half_est : int,
	b_lo     : int,
	b_hi     : int,
) -> (int, int) {
	eff_half := half_est
	// Wideband FM broadcast pause-carrier guard (VHF/UHF scans >= 1.5 MSPS):
	// During brief broadcast silence pauses on long integrations (60..300 s), the resting carrier bin can
	// out-score the 150 kHz matched template so half_est collapses to 1 bin. Check symmetric continuous
	// wideband wings ([8..28 kHz] and [28..52 kHz] on BOTH left & right) so genuine +/-75 kHz WBFM stations
	// are NEVER truncated to a narrow carrier!
	if se.sample_rate_hz >= 1_500_000.0 && f64(eff_half) * se.bin_hz < 25_000.0 {
		w_in  := max(4, int(math.round(8_000.0  / se.bin_hz)))
		w_mid := max(w_in + 4, int(math.round(28_000.0 / se.bin_hz)))
		w_out := max(w_mid + 4, int(math.round(52_000.0 / se.bin_hz)))
		if peak_bin - w_out >= b_lo && peak_bin + w_out < b_hi {
			wing_z :: proc(se: ^Spectrum_Engine, a, b: int) -> f64 {
				e := se.prefix_psd[b] - se.prefix_psd[a]
				nf := se.prefix_noise[b] - se.prefix_noise[a]
				if nf <= 1e-20 || b <= a { return 0.0 }
				l_ind := max(1.0, f64(b - a) / max(1.0, se.win.enbw_bins))
				return ((e - nf) / nf) * math.sqrt(l_ind * max(1.0, se.eff_averages))
			}
			zl1 := wing_z(se, peak_bin - w_mid, peak_bin - w_in)
			zr1 := wing_z(se, peak_bin + w_in,  peak_bin + w_mid)
			zl2 := wing_z(se, peak_bin - w_out, peak_bin - w_mid)
			zr2 := wing_z(se, peak_bin + w_mid, peak_bin + w_out)
			if zl1 >= 5.0 && zr1 >= 5.0 && zl2 >= 3.5 && zr2 >= 3.5 {
				eff_half = max(eff_half, int(math.round(75_000.0 / se.bin_hz)))
			}
		}
	}

	// Window to inspect excess energy (at least +/-10 bins; up to +/-900 bins for 2.0 MSPS WBFM +/-75 kHz!)
	search_half := math.clamp(int(f64(eff_half) * 1.6) + 8, 10, 900)
	s0 := max(b_lo, peak_bin - search_half)
	s1 := min(b_hi, peak_bin + search_half + 1)

	// Compute total positive excess energy and locate strongest actual bin inside search window
	// (critical for FHSS / FSK / RTTY whose center peak_bin can land in an inter-tone valley!)
	tot_ex := 0.0
	peak_ex := 0.0
	anchor_bin := peak_bin
	for b in s0 ..< s1 {
		ex := max(0.0, se.psd_avg[b] - se.noise_floor[b])
		tot_ex += ex
		if ex > peak_ex {
			peak_ex = ex
			anchor_bin = b
		}
	}

	if tot_ex <= 1e-22 {
		return max(b_lo, peak_bin - eff_half), min(b_hi, peak_bin + eff_half + 1)
	}

	// If matched template peaked in a valley between split tones/hops, anchor walk at the true local peak
	walk_bin := peak_bin
	if (se.psd_avg[peak_bin] - se.noise_floor[peak_bin]) < 0.25 * peak_ex {
		walk_bin = anchor_bin
	}

	// For strong/moderate signals (peak well above floor), walk outward using noise-calibrated threshold.
	// Wideband FM (matched 150 kHz template or verified wideband wings) uses -31 dB guard (0.0008*peak)
	// so silence-pause carrier spikes on long 300 s integrations never truncate the +/-75 kHz FM broadcast sweep!
	nf_peak := max(1e-20, se.noise_floor[walk_bin])
	sqrt_m := math.sqrt(max(1.0, se.eff_averages))
	is_wide_tpl := f64(eff_half) * se.bin_hz >= 25_000.0
	peak_guard := 0.0008 if is_wide_tpl else 0.004
	if peak_ex > (math.min(0.35 * nf_peak, 4.5 * nf_peak / sqrt_m) if is_wide_tpl else 0.35 * nf_peak) {
		edge_thr := math.max(peak_guard * peak_ex, 1.35 * nf_peak / sqrt_m)
		left := walk_bin
		gap := 0
		// 4-bin gap (~146 Hz at 600 kS/s) bridges 170 Hz RTTY valleys and SSB formant gaps
		// without leaping across 500 Hz of empty noise outside true signal edges!
		max_gap := 4
		for b := walk_bin - 1; b >= s0; b -= 1 {
			ex := se.psd_avg[b] - se.noise_floor[b]
			if ex >= edge_thr {
				left = b
				gap = 0
			} else {
				gap += 1
				if gap > max_gap { break }
			}
		}
		right := walk_bin + 1
		gap = 0
		for b := walk_bin + 1; b < s1; b += 1 {
			ex := se.psd_avg[b] - se.noise_floor[b]
			if ex >= edge_thr {
				right = b + 1
				gap = 0
			} else {
				gap += 1
				if gap > max_gap { break }
			}
		}

		// Trim weak outer noise fringes (< 1.2 sigma) so spectral tilt & [f_start, f_stop] stay crisp
		for right - left > 4 && (se.psd_avg[left] - se.noise_floor[left]) < 1.2 * se.noise_floor[left] / sqrt_m {
			left += 1
		}
		for right - left > 4 && (se.psd_avg[right - 1] - se.noise_floor[right - 1]) < 1.2 * se.noise_floor[right - 1] / sqrt_m {
			right -= 1
		}

		// FHSS Multi-Hop Comb Bridging:
		// If this peak is a bursty narrow hop channel (high Spectral Kurtosis >= 1.30, width < 3.5 kHz),
		// check for sibling high-SK hop clusters spaced <= 5.5 kHz apart within +/-28 kHz!
		// If >= 3 distinct high-SK clusters form a comb, unify them into ONE wideband FHSS signal!
		cur_bw := f64(right - left) * se.bin_hz
		if cur_bw < 3500.0 && se.sk_map[walk_bin] >= 1.30 {
			hop_gap := max(8, int(math.round(5500.0 / se.bin_hz)))
			hop_lim := max(hop_gap, int(math.round(28_000.0 / se.bin_hz)))
			fh_l := left
			fh_r := right
			clusters := 1
			// Scan left for sibling high-SK hop channels
			g_cnt := 0
			in_cl := false
			for b := left - 1; b >= max(b_lo, walk_bin - hop_lim); b -= 1 {
				ex := se.psd_avg[b] - se.noise_floor[b]
				if ex >= edge_thr && se.sk_map[b] >= 1.25 {
					fh_l = b
					if !in_cl && g_cnt >= max(4, int(math.round(1200.0 / se.bin_hz))) {
						clusters += 1
						in_cl = true
					}
					g_cnt = 0
				} else {
					g_cnt += 1
					if g_cnt >= max(4, int(math.round(1200.0 / se.bin_hz))) { in_cl = false }
					if g_cnt > hop_gap { break }
				}
			}
			// Scan right for sibling high-SK hop channels
			g_cnt = 0
			in_cl = false
			for b := right; b < min(b_hi, walk_bin + hop_lim); b += 1 {
				ex := se.psd_avg[b] - se.noise_floor[b]
				if ex >= edge_thr && se.sk_map[b] >= 1.25 {
					fh_r = b + 1
					if !in_cl && g_cnt >= max(4, int(math.round(1200.0 / se.bin_hz))) {
						clusters += 1
						in_cl = true
					}
					g_cnt = 0
				} else {
					g_cnt += 1
					if g_cnt >= max(4, int(math.round(1200.0 / se.bin_hz))) { in_cl = false }
					if g_cnt > hop_gap { break }
				}
			}
			if clusters >= 3 && f64(fh_r - fh_l) * se.bin_hz >= 10_000.0 {
				left  = fh_l
				right = fh_r
				cur_bw = f64(right - left) * se.bin_hz
			}
		}

		// Wide 2-FSK / GFSK Twin-Lobe Bridging:
		// If walk_bin locked onto ONE tone of a 2-FSK / GFSK pair (separated by 1.5..5.5 kHz with
		// a deep central valley > 4 bins), bridge across to the symmetric partner lobe so [left..right]
		// centers cleanly between Mark and Space tones!
		if cur_bw < 3200.0 && se.sk_map[walk_bin] < 1.30 {
			twin_lo := max(6, int(math.round(1400.0 / se.bin_hz)))
			twin_hi := max(twin_lo + 4, int(math.round(5200.0 / se.bin_hz)))
			best_twin_ex := 0.0
			best_twin_b  := -1
			for b in max(b_lo, walk_bin - twin_hi) ..< max(b_lo, left - 4) {
				if math.abs(walk_bin - b) < twin_lo { continue }
				ex := se.psd_avg[b] - se.noise_floor[b]
				if ex > best_twin_ex { best_twin_ex = ex; best_twin_b = b }
			}
			for b in min(b_hi, right + 4) ..< min(b_hi, walk_bin + twin_hi) {
				if math.abs(b - walk_bin) < twin_lo { continue }
				ex := se.psd_avg[b] - se.noise_floor[b]
				if ex > best_twin_ex { best_twin_ex = ex; best_twin_b = b }
			}
			// Partner lobe must have comparable power (within 6 dB of primary lobe) to be true 2-FSK/GFSK!
			if best_twin_b >= 0 && best_twin_ex >= 0.25 * peak_ex && best_twin_ex >= edge_thr * 2.0 {
				t_l := best_twin_b
				t_r := best_twin_b + 1
				g := 0
				for b := best_twin_b - 1; b >= max(b_lo, best_twin_b - 80); b -= 1 {
					if se.psd_avg[b] - se.noise_floor[b] >= edge_thr { t_l = b; g = 0 } else { g += 1; if g > 4 { break } }
				}
				g = 0
				for b := best_twin_b + 1; b < min(b_hi, best_twin_b + 80); b += 1 {
					if se.psd_avg[b] - se.noise_floor[b] >= edge_thr { t_r = b + 1; g = 0 } else { g += 1; if g > 4 { break } }
				}
				left  = min(left, t_l)
				right = max(right, t_r)
				cur_bw = f64(right - left) * se.bin_hz
			}
		}

		// Sub-noise AM / NBFM sideband archaeology check:
		// If a steady narrow carrier was found (width < 650 Hz, NOT keyed CW where SK > 0.75, and NOT wider ASK!),
		// test whether symmetric weak sub-noise vocal formant sidebands exist in +/-300..1350 Hz!
		if cur_bw < 650.0 && peak_ex > math.min(1.5 * nf_peak, 6.0 * nf_peak / sqrt_m) && se.sk_map[peak_bin] < 0.75 {
			core_h := max(2, int(math.round(280.0 / se.bin_hz)))
			sb_h := int(math.round(1350.0 / se.bin_hz))
			full_h := int(math.round(2600.0 / se.bin_hz))
			if peak_bin - full_h >= b_lo && peak_bin + full_h < b_hi && sb_h > core_h + 4 {
				u0 := peak_bin + core_h
				u1 := peak_bin + sb_h
				l0 := peak_bin - sb_h
				l1 := peak_bin - core_h
				eu := se.prefix_psd[u1] - se.prefix_psd[u0]
				nu := se.prefix_noise[u1] - se.prefix_noise[u0]
				el := se.prefix_psd[l1] - se.prefix_psd[l0]
				nl := se.prefix_noise[l1] - se.prefix_noise[l0]
				sb_indep := max(1.0, f64(u1 - u0) / max(1.0, se.win.enbw_bins))
				zu := ((eu - nu) / max(1e-20, nu)) * math.sqrt(sb_indep * max(1.0, se.eff_averages))
				zl := ((el - nl) / max(1e-20, nl)) * math.sqrt(sb_indep * max(1.0, se.eff_averages))
				if zu > 1.3 && zl > 1.3 && (zu + zl) > 3.0 {
					left = peak_bin - full_h
					right = peak_bin + full_h
				}
			}
		}

		if right > left {
			return left, right
		}
	}

	// Sub-noise quantile bounds (4% to 96% cumulative thresholded excess energy inside matched template)
	// Thresholding at +1.8 sigma rejects 96.4% of empty noise bins so edges hug the true signal tightly!
	q0 := max(b_lo, peak_bin - eff_half)
	q1 := min(b_hi, peak_bin + eff_half + 1)
	q_tot := 0.0
	for b in q0 ..< q1 {
		thr := se.noise_floor[b] * (1.0 + 1.8 / sqrt_m)
		q_tot += max(0.0, se.psd_avg[b] - thr)
	}
	if q_tot <= 1e-22 {
		// Ultra-deep sub-noise fallback (no individual bin > 1.8 sigma): use matched template bounds
		return q0, q1
	}
	left := q0
	right := q1
	acc := 0.0
	found_l := false
	for b in q0 ..< q1 {
		thr := se.noise_floor[b] * (1.0 + 1.8 / sqrt_m)
		acc += max(0.0, se.psd_avg[b] - thr)
		if !found_l && acc >= 0.04 * q_tot {
			left = b
			found_l = true
		}
		if acc >= 0.96 * q_tot {
			right = min(q1, b + 1)
			break
		}
	}
	return left, max(left + 1, right)
}

// ---------------------------------------------------------------------------
// Sorting and Signal Selection / Iteration
// ---------------------------------------------------------------------------

// Populates out_indices with active track indices sorted according to Sort_Mode.
tracker_get_sorted_indices :: proc(tr: ^Signal_Tracker, mode: Sort_Mode, out_indices: []int) -> int {
	cnt := min(tr.track_count, len(out_indices))
	for i in 0 ..< cnt {
		out_indices[i] = i
	}

	// Insertion sort (tiny N <= 128, zero allocations, stable)
	for i in 1 ..< cnt {
		key := out_indices[i]
		j := i - 1
		for j >= 0 && track_comes_before(&tr.tracks[key], &tr.tracks[out_indices[j]], mode) {
			out_indices[j + 1] = out_indices[j]
			j -= 1
		}
		out_indices[j + 1] = key
	}
	return cnt
}

// Comparator defining ordering of two Signal_Track entries under frequency, power/SNR, or modulation sort.
track_comes_before :: proc(a, b: ^Signal_Track, mode: Sort_Mode) -> bool {
	switch mode {
	case .By_Frequency:
		return a.f_center_hz < b.f_center_hz
	case .By_Power_SNR:
		if math.abs(a.features.snr_db - b.features.snr_db) > 0.25 {
			return a.features.snr_db > b.features.snr_db
		}
		return a.features.z_score > b.features.z_score
	case .By_Modulation:
		if a.mod != b.mod {
			return int(a.mod) < int(b.mod)
		}
		return a.f_center_hz < b.f_center_hz
	}
	return a.f_center_hz < b.f_center_hz
}

// Returns a pointer to the currently user-selected Signal_Track, or nil if none.
tracker_find_selected :: proc(tr: ^Signal_Tracker) -> ^Signal_Track {
	for i in 0 ..< tr.track_count {
		if tr.tracks[i].valid && tr.tracks[i].id == tr.selected_id {
			return &tr.tracks[i]
		}
	}
	if tr.track_count > 0 {
		tr.selected_id = tr.tracks[0].id
		return &tr.tracks[0]
	}
	return nil
}

// Jump to next (+1) or previous (-1) signal in current sort order!
tracker_step_selection :: proc(tr: ^Signal_Tracker, mode: Sort_Mode, delta: int) -> ^Signal_Track {
	if tr.track_count == 0 {
		tr.selected_id = 0
		return nil
	}
	order: [MAX_SIGNALS]int
	cnt := tracker_get_sorted_indices(tr, mode, order[:])
	cur_pos := 0
	for p in 0 ..< cnt {
		if tr.tracks[order[p]].id == tr.selected_id {
			cur_pos = p
			break
		}
	}
	next_pos := (cur_pos + delta) % cnt
	if next_pos < 0 { next_pos += cnt }
	tr.selected_id = tr.tracks[order[next_pos]].id
	return &tr.tracks[order[next_pos]]
}

// Format a signal's rolling ON/OFF timeline as a plain-ASCII sparkline ('#' = ON, '.' = OFF).
tracker_format_timeline :: proc(tk: ^Signal_Track, dst: []u8, width: int) -> string {
	w := min(width, min(len(dst), TIMELINE_SLOTS))
	if w <= 0 { return "" }
	cnt := tk.timeline_count
	start_off := max(0, cnt - w)
	n_show := cnt - start_off
	pad := w - n_show
	for i in 0 ..< pad {
		dst[i] = ' '
	}
	base := (tk.timeline_head - cnt + TIMELINE_SLOTS) % TIMELINE_SLOTS
	for i in 0 ..< n_show {
		slot := (base + start_off + i) % TIMELINE_SLOTS
		dst[pad + i] = '#' if tk.timeline[slot] else '.'
	}
	return string(dst[:w])
}
