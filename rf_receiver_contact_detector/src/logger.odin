// Structured Signal & ON/OFF Contact Logger + Persistent TOML Memory Bank (up to 10,000 slots)
//
// Logs every discovered signal, modulation refinement, and millisecond-granular
// ON/OFF keying transition to a plain-text, grep/CSV-friendly UTF-8 log file
// with UTC ISO-8601 timestamps.
// Also provides a zero-dependency TOML v1.0 parser and writer supporting up to
// 10,000 distinct receiver memories (frequency, modulation, all active receiver
// settings, 1-line name, and 1-line description).

package main

import "core:fmt"
import "core:math"
import "core:os"
import "core:strconv"
import "core:strings"
import "core:time"

// Manages structured UTF-8 plain-text file logging of signal discoveries, classifications, and ON/OFF events.
Signal_Logger :: struct {
	enabled      : bool,
	path         : string,
	file         : ^os.File,
	entry_count  : u64,
}

// Formats a Unix millisecond timestamp as an ISO-8601 UTC string (YYYY-MM-DDTHH:MM:SS.mmmZ).
format_utc_ms :: proc(unix_ms: i64, buf: []u8) -> string {
	t := time.unix(unix_ms / 1000, (unix_ms % 1000) * 1_000_000)
	y, mon, d := time.date(t)
	h, m, s := time.clock_from_time(t)
	ms := unix_ms % 1000
	if ms < 0 { ms += 1000 }
	return fmt.bprintf(buf, "%04d-%02d-%02dT%02d:%02d:%02d.%03dZ", y, int(mon), d, h, m, s, ms)
}

// Opens or creates the signal contact log file and writes the session metadata and column header.
logger_open :: proc(lg: ^Signal_Logger, path: string, cfg: ^App_Config, device_desc: string) -> bool {
	if lg.enabled && lg.file != nil {
		return true
	}
	f, err := os.open(path, {.Write, .Create, .Append}, os.Permissions_Default_File)
	if err != nil {
		return false
	}
	lg.file = f
	lg.path = path
	lg.enabled = true

	ts_buf: [32]u8
	ts := format_utc_ms(now_unix_ms(), ts_buf[:])
	mode_str := "CB_PORTUGAL" if cfg.mode == .CB_Portugal else "WIDEBAND_SCAN"
	gain_str := "FIXED_LOCKED" if cfg.gain_policy == .Fixed_Locked else "HW_AGC"

	hdr := fmt.tprintf(
		"# ============================================================================\n" +
		"# RF_RECEIVER_CONTACT_DETECTOR LOG START %s\n" +
		"# Source=%s | Mode=%s | Span=%.6f..%.6f MHz | Fs=%.2f MSPS (%d-bit) %s\n" +
		"# GainPolicy=%s (LNA=%d, IF_GR=%d dB) | Integration=%.1fs | Refresh=%.1fs\n" +
		"# Columns: UTC_TIME | EVENT | ID | CB_CH | MOD(CONF) | F_START_MHZ | F_STOP_MHZ | CENTER_MHZ | BW_HZ | PWR_DBM | SNR_DB | Z_SIGMA | ON_OFF | DETAILS\n" +
		"# ============================================================================\n",
		ts,
		device_desc,
		mode_str,
		cfg.start_freq_hz / 1e6,
		cfg.stop_freq_hz / 1e6,
		cfg.sample_rate_hz / 1e6,
		sdr_adc_bit_depth(cfg.sample_rate_hz),
		antenna_port_name(cfg.antenna_port),
		gain_str,
		cfg.lna_state,
		cfg.if_gr_db,
		cfg.integration_sec,
		cfg.refresh_sec,
	)
	_, _ = os.write_string(lg.file, hdr)
	return true
}

// Writes the closing footer timestamp and entry count, then closes the log file.
logger_close :: proc(lg: ^Signal_Logger) {
	if lg.file != nil {
		ts_buf: [32]u8
		ts := format_utc_ms(now_unix_ms(), ts_buf[:])
		footer := fmt.tprintf("# LOG CLOSED %s (entries=%d)\n", ts, lg.entry_count)
		_, _ = os.write_string(lg.file, footer)
		_ = os.close(lg.file)
		lg.file = nil
	}
	lg.enabled = false
}

// Appends a single timestamped Signal_Event (NEW_SIGNAL, STATE_ON, STATE_OFF, CLASS_UPD) in -dBm.
logger_log_event :: proc(lg: ^Signal_Logger, ev: ^Signal_Event) {
	if !lg.enabled || lg.file == nil {
		return
	}
	ts_buf: [32]u8
	ts := format_utc_ms(ev.timestamp_ms, ts_buf[:])
	tk := &ev.track_copy
	f := &tk.features

	ev_name := "EVENT"
	extra := ""
	switch ev.kind {
	case .New_Signal:
		ev_name = "NEW_SIGNAL"
		extra = tk.reason
	case .Key_On:
		ev_name = "STATE_ON"
		extra = fmt.tprintf("after_pause=%dms duty=%.1f%% transitions=%d", ev.duration_ms, f.duty_cycle_pct, tk.transition_count)
	case .Key_Off:
		ev_name = "STATE_OFF"
		extra = fmt.tprintf("burst_dur=%dms duty=%.1f%% transitions=%d", ev.duration_ms, f.duty_cycle_pct, tk.transition_count)
	case .Class_Changed:
		ev_name = "CLASS_UPD"
		extra = fmt.tprintf("from=%s reason=%s", modulation_name(ev.old_mod), tk.reason)
	}

	ch_str := "--"
	if tk.cb_channel > 0 {
		ch_str = fmt.tprintf("CH%02d", tk.cb_channel)
	}
	state_str := "ON" if tk.is_on else "OFF"
	feat_buf: [192]u8
	feat_s := format_feature_summary(f, feat_buf[:])

	line := fmt.tprintf(
		"%s | %-10s | #%02d | %4s | %-9s(%.0f%%) | %.6f | %.6f | %.6f | %.0f | %+.1f | %+.1f | %.1f | %-3s | %s ; %s\n",
		ts,
		ev_name,
		tk.id,
		ch_str,
		modulation_name(tk.mod),
		tk.confidence,
		tk.f_start_hz / 1e6,
		tk.f_stop_hz / 1e6,
		tk.f_center_hz / 1e6,
		tk.bw_hz,
		f.band_power_dbm,
		f.snr_db,
		f.z_score,
		state_str,
		extra,
		feat_s,
	)
	_, _ = os.write_string(lg.file, line)
	lg.entry_count += 1
}

// Writes a sorted snapshot of all active detected signal tracks to the log file.
logger_log_snapshot :: proc(lg: ^Signal_Logger, tr: ^Signal_Tracker, sort_mode: Sort_Mode) {
	if !lg.enabled || lg.file == nil || tr.track_count == 0 {
		return
	}
	ts_buf: [32]u8
	ts := format_utc_ms(now_unix_ms(), ts_buf[:])
	order: [MAX_SIGNALS]int
	cnt := tracker_get_sorted_indices(tr, sort_mode, order[:])
	for p in 0 ..< cnt {
		tk := &tr.tracks[order[p]]
		f := &tk.features
		ch_str := "--"
		if tk.cb_channel > 0 {
			ch_str = fmt.tprintf("CH%02d", tk.cb_channel)
		}
		state_str := "ON" if tk.is_on else "OFF"
		line := fmt.tprintf(
			"%s | SNAPSHOT   | #%02d | %4s | %-9s(%.0f%%) | %.6f | %.6f | %.6f | %.0f | %+.1f | %+.1f | %.1f | %-3s | duty=%.1f%% %s\n",
			ts,
			tk.id,
			ch_str,
			modulation_name(tk.mod),
			tk.confidence,
			tk.f_start_hz / 1e6,
			tk.f_stop_hz / 1e6,
			tk.f_center_hz / 1e6,
			tk.bw_hz,
			f.band_power_dbm,
			f.snr_db,
			f.z_score,
			state_str,
			f.duty_cycle_pct,
			tk.reason,
		)
		_, _ = os.write_string(lg.file, line)
		lg.entry_count += 1
	}
}

// Returns current wall-clock UTC time in milliseconds since Unix epoch.
now_unix_ms :: proc() -> i64 {
	return time.time_to_unix_nano(time.now()) / 1_000_000
}


// ---------------------------------------------------------------------------
// Persistent TOML v1.0 Receiver Memory Bank (up to 10,000 Distinct Memories)
//
// Each memory slot (1 .. 10000) stores:
//   - Single-line Name & single-line Description
//   - Tuned frequency & fine Clarifier offset (Hz)
//   - Operating mode, band index, and scan span [start_freq_hz, stop_freq_hz]
//   - Demodulation mode (AM, Sync-AM, NBFM, WBFM-Mono, WBFM-Stereo, USB, LSB, CW, Auto)
//   - Hardware settings: Sample rate (Hz), Antenna Port (A/B/C), Gain Policy, LNA, IF GR, FM Notch
//   - Audio & DSP settings: NR level, RF Squelch (-dBm), Clarifier step, per-band Custom Filter,
//     Final Audio Bandpass [start..end Hz], Integration window, Impulse Blanker
// ---------------------------------------------------------------------------

MAX_MEMORIES        :: 10_000
DEFAULT_MEMORY_FILE :: "rf_memories.toml"

// Complete receiver state snapshot stored in one TOML memory slot (1..10000).
Memory_Entry :: struct {
	used                  : bool,
	slot                  : int,
	name                  : string, // Owned single-line memory name
	description           : string, // Owned single-line memory description
	freq_hz               : f64,
	clarifier_hz          : f64,
	mode                  : Operating_Mode,
	band_idx              : int,
	start_freq_hz         : f64,
	stop_freq_hz          : f64,
	demod                 : Demod_Mode,
	sample_rate_hz        : f64,
	antenna_port          : Antenna_Port,
	gain_policy           : Gain_Policy,
	lna_state             : u8,
	if_gr_db              : i32,
	fm_notch_mode         : FM_Notch_Mode,
	nr_level              : Noise_Reduction_Level,
	squelch_enabled       : bool,
	squelch_dbm           : f64,
	clarifier_step_hz     : f64,
	custom_filter_enabled     : bool,
	custom_filter_is_passband : bool,
	custom_filter_start_hz    : f64,
	custom_filter_end_hz      : f64,
	custom_filter_bw_hz       : f64,
	audio_bpf_enabled     : bool,
	audio_bpf_start_hz    : f64,
	audio_bpf_end_hz      : f64,
	integration_sec       : f64,
	impulse_blanker_on    : bool,
}

// Sparse O(1)-indexed heap bank holding up to MAX_MEMORIES (10,000) TOML memories.
Memory_Bank :: struct {
	path    : string,         // Owned TOML file path on disk
	entries : []Memory_Entry, // 1-indexed [1..MAX_MEMORIES]
	count   : int,            // Number of populated memory slots
}

// Allocates a Memory_Bank backed by path (slots 1..10000 initially empty).
memory_bank_init :: proc(path: string = DEFAULT_MEMORY_FILE) -> Memory_Bank {
	p := path if len(path) > 0 else DEFAULT_MEMORY_FILE
	return Memory_Bank{
		path    = strings.clone(p),
		entries = make([]Memory_Entry, MAX_MEMORIES + 1),
		count   = 0,
	}
}

// Releases all owned memory strings, path string, and slot array cleanly.
memory_bank_destroy :: proc(mb: ^Memory_Bank) {
	if mb.entries != nil {
		for i in 1 ..= MAX_MEMORIES {
			if mb.entries[i].used {
				delete(mb.entries[i].name)
				delete(mb.entries[i].description)
			}
		}
		delete(mb.entries)
	}
	if len(mb.path) > 0 {
		delete(mb.path)
	}
	mb^ = {}
}

// Sanitizes a user-supplied line into a clean single-line string (strips CR/LF).
@(private="file")
mem_clean_single_line :: proc(s: string) -> string {
	trimmed := strings.trim_space(s)
	sb := strings.builder_make(0, len(trimmed))
	for i in 0 ..< len(trimmed) {
		c := trimmed[i]
		if c == '\r' || c == '\n' {
			strings.write_byte(&sb, ' ')
		} else {
			strings.write_byte(&sb, c)
		}
	}
	return strings.to_string(sb)
}

// Writes a TOML v1.0 basic double-quoted string with proper backslash/quote escaping.
@(private="file")
toml_write_quoted :: proc(sb: ^strings.Builder, s: string) {
	strings.write_byte(sb, '"')
	for i in 0 ..< len(s) {
		c := s[i]
		switch c {
		case '"':  strings.write_string(sb, `\"`)
		case '\\': strings.write_string(sb, `\\`)
		case '\t': strings.write_string(sb, `\t`)
		case '\r', '\n': strings.write_byte(sb, ' ')
		case:      strings.write_byte(sb, c)
		}
	}
	strings.write_byte(sb, '"')
}

// Strips trailing '#' TOML comments that occur outside quoted string literals.
@(private="file")
toml_strip_comment :: proc(line: string) -> string {
	in_quote := false
	escaped := false
	for i in 0 ..< len(line) {
		c := line[i]
		if in_quote {
			if escaped {
				escaped = false
			} else if c == '\\' {
				escaped = true
			} else if c == '"' {
				in_quote = false
			}
		} else {
			if c == '"' {
				in_quote = true
			} else if c == '#' {
				return strings.trim_space(line[:i])
			}
		}
	}
	return strings.trim_space(line)
}

// Unquotes and unescapes a TOML basic string ("...") or literal string ('...') into a temp string.
@(private="file")
toml_parse_string :: proc(val: string) -> string {
	s := strings.trim_space(val)
	if len(s) >= 2 && s[0] == '"' && s[len(s) - 1] == '"' {
		inner := s[1:len(s) - 1]
		sb := strings.builder_make(0, len(inner), context.temp_allocator)
		i := 0
		for i < len(inner) {
			if inner[i] == '\\' && i + 1 < len(inner) {
				i += 1
				switch inner[i] {
				case '"':  strings.write_byte(&sb, '"')
				case '\\': strings.write_byte(&sb, '\\')
				case 't':  strings.write_byte(&sb, '\t')
				case 'n', 'r': strings.write_byte(&sb, ' ')
				case:      strings.write_byte(&sb, inner[i])
				}
			} else {
				strings.write_byte(&sb, inner[i])
			}
			i += 1
		}
		return strings.to_string(sb)
	}
	if len(s) >= 2 && s[0] == '\'' && s[len(s) - 1] == '\'' {
		return s[1:len(s) - 1]
	}
	return s
}

// Serializes Operating_Mode to its TOML string representation.
@(private="file")
toml_mode_str :: proc(m: Operating_Mode) -> string {
	return "CB_Portugal" if m == .CB_Portugal else "Wideband_Scan"
}

// Parses Operating_Mode from a TOML string value.
@(private="file")
toml_parse_mode :: proc(s: string) -> Operating_Mode {
	low := strings.to_lower(s, context.temp_allocator)
	if low == "cb_portugal" || low == "cb" { return .CB_Portugal }
	return .Wideband_Scan
}

// Serializes Demod_Mode to its TOML string representation.
@(private="file")
toml_demod_str :: proc(d: Demod_Mode) -> string {
	switch d {
	case .Auto:        return "Auto"
	case .AM:          return "AM"
	case .Sync_AM:     return "Sync_AM"
	case .FM:          return "FM"
	case .WBFM:        return "WBFM"
	case .WBFM_Stereo: return "WBFM_Stereo"
	case .USB:         return "USB"
	case .LSB:         return "LSB"
	case .CW:          return "CW"
	case .PM:          return "PM"
	case .FSK:         return "FSK"
	case .ASK:         return "ASK"
	case .APSK:        return "APSK"
	case .BPSK:        return "BPSK"
	case .GFSK:        return "GFSK"
	case .OFDM:        return "OFDM"
	case .DSSS:        return "DSSS"
	case .FHSS:        return "FHSS"
	case .QAM:         return "QAM"
	}
	return "Auto"
}

// Parses Demod_Mode from a TOML string value.
@(private="file")
toml_parse_demod :: proc(s: string) -> Demod_Mode {
	switch strings.to_lower(s, context.temp_allocator) {
	case "am":                          return .AM
	case "sync_am", "sync-am":          return .Sync_AM
	case "fm", "nbfm":                  return .FM
	case "wbfm", "wbfm-mono":           return .WBFM
	case "wbfm_stereo", "wbfm-stereo":  return .WBFM_Stereo
	case "usb":                         return .USB
	case "lsb":                         return .LSB
	case "cw":                          return .CW
	case "pm":                          return .PM
	case "fsk":                         return .FSK
	case "ask":                         return .ASK
	case "apsk":                        return .APSK
	case "bpsk":                        return .BPSK
	case "gfsk":                        return .GFSK
	case "ofdm":                        return .OFDM
	case "dsss":                        return .DSSS
	case "fhss":                        return .FHSS
	case "qam":                         return .QAM
	case:                               return .Auto
	}
}

// Serializes Antenna_Port to its TOML string representation.
@(private="file")
toml_ant_str :: proc(p: Antenna_Port) -> string {
	switch p {
	case .Port_A: return "Port_A"
	case .Port_B: return "Port_B"
	case .Port_C: return "Port_C"
	}
	return "Port_A"
}

// Parses Antenna_Port from a TOML string value.
@(private="file")
toml_parse_ant :: proc(s: string) -> Antenna_Port {
	switch strings.to_lower(s, context.temp_allocator) {
	case "port_b", "port-b", "b": return .Port_B
	case "port_c", "port-c", "c": return .Port_C
	case:                         return .Port_A
	}
}

// Serializes Gain_Policy to its TOML string representation.
@(private="file")
toml_gain_str :: proc(g: Gain_Policy) -> string {
	return "Hardware_AGC" if g == .Hardware_AGC else "Fixed_Locked"
}

// Parses Gain_Policy from a TOML string value.
@(private="file")
toml_parse_gain :: proc(s: string) -> Gain_Policy {
	low := strings.to_lower(s, context.temp_allocator)
	if low == "hardware_agc" || low == "agc" { return .Hardware_AGC }
	return .Fixed_Locked
}

// Serializes FM_Notch_Mode to its TOML string representation.
@(private="file")
toml_fm_notch_str :: proc(m: FM_Notch_Mode) -> string {
	switch m {
	case .Auto:      return "Auto"
	case .Force_On:  return "Force_On"
	case .Force_Off: return "Force_Off"
	}
	return "Auto"
}

// Parses FM_Notch_Mode from a TOML string value.
@(private="file")
toml_parse_fm_notch :: proc(s: string) -> FM_Notch_Mode {
	switch strings.to_lower(s, context.temp_allocator) {
	case "force_on", "on":   return .Force_On
	case "force_off", "off": return .Force_Off
	case:                    return .Auto
	}
}

// Serializes Noise_Reduction_Level to its TOML string representation.
@(private="file")
toml_nr_str :: proc(nr: Noise_Reduction_Level) -> string {
	switch nr {
	case .Off:    return "Off"
	case .Light:  return "Light"
	case .Medium: return "Medium"
	case .Heavy:  return "Heavy"
	}
	return "Light"
}

// Parses Noise_Reduction_Level from a TOML string value.
@(private="file")
toml_parse_nr :: proc(s: string) -> Noise_Reduction_Level {
	switch strings.to_lower(s, context.temp_allocator) {
	case "off", "0":             return .Off
	case "light", "l1", "1":     return .Light
	case "medium", "med", "l2", "2": return .Medium
	case "heavy", "l3", "3":     return .Heavy
	case:                        return .Light
	}
}

// Stores or overwrites one memory slot (1..10000) in Memory_Bank with owned single-line strings.
memory_bank_set :: proc(mb: ^Memory_Bank, entry: Memory_Entry) -> bool {
	if mb.entries == nil || entry.slot < 1 || entry.slot > MAX_MEMORIES {
		return false
	}
	dst := &mb.entries[entry.slot]
	if dst.used {
		delete(dst.name)
		delete(dst.description)
	} else {
		mb.count += 1
	}
	e := entry
	e.used        = true
	e.name        = mem_clean_single_line(entry.name)
	e.description = mem_clean_single_line(entry.description)
	dst^ = e
	return true
}

// Deletes a memory slot (1..10000) from Memory_Bank and frees its owned strings.
memory_bank_delete :: proc(mb: ^Memory_Bank, slot: int) -> bool {
	if mb.entries == nil || slot < 1 || slot > MAX_MEMORIES {
		return false
	}
	dst := &mb.entries[slot]
	if !dst.used {
		return false
	}
	delete(dst.name)
	delete(dst.description)
	dst^ = {}
	mb.count -= 1
	return true
}

// Looks up a populated memory slot (1..10000) in O(1) time.
memory_bank_get :: proc(mb: ^Memory_Bank, slot: int) -> (^Memory_Entry, bool) {
	if mb.entries == nil || slot < 1 || slot > MAX_MEMORIES {
		return nil, false
	}
	if !mb.entries[slot].used {
		return nil, false
	}
	return &mb.entries[slot], true
}

// Returns the lowest unused memory slot in [1..10000], or 1 if the bank is completely full.
memory_bank_next_free_slot :: proc(mb: ^Memory_Bank) -> int {
	if mb.entries == nil { return 1 }
	for i in 1 ..= MAX_MEMORIES {
		if !mb.entries[i].used {
			return i
		}
	}
	return 1
}

// Parses user memory selector syntax: "42", "42M", "42 m", "m42", "M42", "mem 42", "#42" -> (1..10000, ok).
parse_memory_recall_spec :: proc(raw: string) -> (slot: int, ok: bool) {
	s := strings.trim_space(raw)
	if len(s) == 0 {
		return 0, false
	}
	low := strings.to_lower(s, context.temp_allocator)
	if strings.has_prefix(low, "mem ") {
		low = strings.trim_space(low[4:])
	} else if strings.has_prefix(low, "mem") {
		low = strings.trim_space(low[3:])
	} else if strings.has_prefix(low, "m") {
		low = strings.trim_space(low[1:])
	} else if strings.has_prefix(low, "#") {
		low = strings.trim_space(low[1:])
	}
	if strings.has_suffix(low, " m") {
		low = strings.trim_space(low[:len(low) - 2])
	} else if strings.has_suffix(low, "m") {
		low = strings.trim_space(low[:len(low) - 1])
	}
	if n, ok_i := strconv.parse_int(low); ok_i && n >= 1 && n <= MAX_MEMORIES {
		return n, true
	}
	return 0, false
}

// Writes all populated memories (sorted 1..10000) to mb.path in clean standard TOML v1.0 format.
memory_bank_save_toml :: proc(mb: ^Memory_Bank) -> (ok: bool, msg: string) {
	if mb.entries == nil || len(mb.path) == 0 {
		return false, "Memory bank not initialized"
	}
	sb := strings.builder_make(0, max(1024, mb.count * 512))
	defer strings.builder_destroy(&sb)

	strings.write_string(&sb, "# RF Receiver Contact Detector - Persistent TOML Memory Bank (max 10000 slots)\n")
	fmt.sbprintf(&sb, "version = 1\nmax_memories = %d\ncount = %d\n\n", MAX_MEMORIES, mb.count)

	for i in 1 ..= MAX_MEMORIES {
		e := &mb.entries[i]
		if !e.used { continue }
		strings.write_string(&sb, "[[memory]]\n")
		fmt.sbprintf(&sb, "slot = %d\n", e.slot)
		strings.write_string(&sb, "name = ")
		toml_write_quoted(&sb, e.name)
		strings.write_byte(&sb, '\n')
		strings.write_string(&sb, "description = ")
		toml_write_quoted(&sb, e.description)
		strings.write_byte(&sb, '\n')
		fmt.sbprintf(&sb, "freq_hz = %.3f\n", e.freq_hz)
		fmt.sbprintf(&sb, "clarifier_hz = %.2f\n", e.clarifier_hz)
		fmt.sbprintf(&sb, "mode = \"%s\"\n", toml_mode_str(e.mode))
		fmt.sbprintf(&sb, "band_idx = %d\n", e.band_idx)
		fmt.sbprintf(&sb, "start_freq_hz = %.3f\n", e.start_freq_hz)
		fmt.sbprintf(&sb, "stop_freq_hz = %.3f\n", e.stop_freq_hz)
		fmt.sbprintf(&sb, "demod = \"%s\"\n", toml_demod_str(e.demod))
		fmt.sbprintf(&sb, "sample_rate_hz = %.1f\n", e.sample_rate_hz)
		fmt.sbprintf(&sb, "antenna_port = \"%s\"\n", toml_ant_str(e.antenna_port))
		fmt.sbprintf(&sb, "gain_policy = \"%s\"\n", toml_gain_str(e.gain_policy))
		fmt.sbprintf(&sb, "lna_state = %d\n", int(e.lna_state))
		fmt.sbprintf(&sb, "if_gr_db = %d\n", int(e.if_gr_db))
		fmt.sbprintf(&sb, "fm_notch_mode = \"%s\"\n", toml_fm_notch_str(e.fm_notch_mode))
		fmt.sbprintf(&sb, "nr_level = \"%s\"\n", toml_nr_str(e.nr_level))
		fmt.sbprintf(&sb, "squelch_enabled = %s\n", "true" if e.squelch_enabled else "false")
		fmt.sbprintf(&sb, "squelch_dbm = %.2f\n", e.squelch_dbm)
		fmt.sbprintf(&sb, "clarifier_step_hz = %.1f\n", e.clarifier_step_hz)
		fmt.sbprintf(&sb, "custom_filter_enabled = %s\n", "true" if e.custom_filter_enabled else "false")
		fmt.sbprintf(&sb, "custom_filter_is_passband = %s\n", "true" if e.custom_filter_is_passband else "false")
		fmt.sbprintf(&sb, "custom_filter_start_hz = %.1f\n", e.custom_filter_start_hz)
		fmt.sbprintf(&sb, "custom_filter_end_hz = %.1f\n", e.custom_filter_end_hz)
		fmt.sbprintf(&sb, "custom_filter_bw_hz = %.1f\n", e.custom_filter_bw_hz)
		fmt.sbprintf(&sb, "audio_bpf_enabled = %s\n", "true" if e.audio_bpf_enabled else "false")
		fmt.sbprintf(&sb, "audio_bpf_start_hz = %.1f\n", e.audio_bpf_start_hz)
		fmt.sbprintf(&sb, "audio_bpf_end_hz = %.1f\n", e.audio_bpf_end_hz)
		fmt.sbprintf(&sb, "integration_sec = %.1f\n", e.integration_sec)
		fmt.sbprintf(&sb, "impulse_blanker_on = %s\n\n", "true" if e.impulse_blanker_on else "false")
	}

	err := os.write_entire_file(mb.path, transmute([]u8)(strings.to_string(sb)))
	if err != nil {
		return false, fmt.tprintf("ERROR: failed to save TOML memories to %s", mb.path)
	}
	return true, fmt.tprintf("Saved %d memories to %s", mb.count, mb.path)
}

// Loads all [[memory]] entries from mb.path (TOML v1.0) into Memory_Bank (missing file = clean empty bank).
memory_bank_load_toml :: proc(mb: ^Memory_Bank) -> (ok: bool, loaded: int, msg: string) {
	if mb.entries == nil || len(mb.path) == 0 {
		return false, 0, "Memory bank not initialized"
	}
	data, err := os.read_entire_file(mb.path, context.allocator)
	if err != nil {
		// File does not exist yet: clean empty bank ready for first save!
		return true, 0, fmt.tprintf("Memory bank ready (%s, 0 saved)", mb.path)
	}
	defer delete(data)

	// Clear existing slots before loading fresh TOML contents
	for i in 1 ..= MAX_MEMORIES {
		if mb.entries[i].used {
			delete(mb.entries[i].name)
			delete(mb.entries[i].description)
			mb.entries[i] = {}
		}
	}
	mb.count = 0

	default_entry :: proc() -> Memory_Entry {
		return Memory_Entry{
			mode               = .Wideband_Scan,
			band_idx           = CUSTOM_FILTER_BAND_SLOTS - 1,
			demod              = .Auto,
			sample_rate_hz     = SDR_SAMPLE_RATE_HZ,
			antenna_port       = .Port_A,
			gain_policy        = .Fixed_Locked,
			lna_state          = 1,
			if_gr_db           = 32,
			fm_notch_mode      = .Auto,
			nr_level           = .Light,
			squelch_enabled    = false,
			squelch_dbm        = -100.0,
			clarifier_step_hz  = 25.0,
			custom_filter_bw_hz= 2400.0,
			audio_bpf_start_hz = 250.0,
			audio_bpf_end_hz   = 3200.0,
			integration_sec    = 10.0,
			impulse_blanker_on = true,
		}
	}

	in_mem := false
	cur := default_entry()
	commit_entry :: proc(mb: ^Memory_Bank, cur: ^Memory_Entry, loaded_cnt: ^int) {
		if cur.slot >= 1 && cur.slot <= MAX_MEMORIES && cur.freq_hz >= 50_000.0 {
			if cur.stop_freq_hz <= cur.start_freq_hz {
				cur.start_freq_hz = max(50_000.0, cur.freq_hz - 240_000.0)
				cur.stop_freq_hz  = cur.freq_hz + 240_000.0
			}
			if memory_bank_set(mb, cur^) {
				loaded_cnt^ += 1
			}
		}
	}

	text := string(data)
	for raw_line in strings.split_lines_iterator(&text) {
		line := toml_strip_comment(raw_line)
		if len(line) == 0 { continue }

		if line == "[[memory]]" {
			if in_mem {
				commit_entry(mb, &cur, &loaded)
			}
			cur = default_entry()
			in_mem = true
			continue
		}
		if strings.has_prefix(line, "[") {
			if in_mem {
				commit_entry(mb, &cur, &loaded)
				in_mem = false
			}
			continue
		}
		if !in_mem { continue }

		eq := strings.index_byte(line, '=')
		if eq <= 0 || eq + 1 >= len(line) { continue }
		key := strings.trim_space(line[:eq])
		val := strings.trim_space(line[eq + 1:])

		switch key {
		case "slot":
			if v, ok_i := strconv.parse_int(val); ok_i { cur.slot = v }
		case "name":
			cur.name = toml_parse_string(val)
		case "description":
			cur.description = toml_parse_string(val)
		case "freq_hz":
			if v, ok_f := strconv.parse_f64(val); ok_f { cur.freq_hz = math.clamp(v, 50_000.0, 2_000_000_000.0) }
		case "clarifier_hz":
			if v, ok_f := strconv.parse_f64(val); ok_f { cur.clarifier_hz = math.clamp(v, -CLARIFIER_MAX_HZ, CLARIFIER_MAX_HZ) }
		case "mode":
			cur.mode = toml_parse_mode(toml_parse_string(val))
		case "band_idx":
			if v, ok_i := strconv.parse_int(val); ok_i { cur.band_idx = math.clamp(v, 0, CUSTOM_FILTER_BAND_SLOTS - 1) }
		case "start_freq_hz":
			if v, ok_f := strconv.parse_f64(val); ok_f { cur.start_freq_hz = math.clamp(v, 50_000.0, 2_000_000_000.0) }
		case "stop_freq_hz":
			if v, ok_f := strconv.parse_f64(val); ok_f { cur.stop_freq_hz = math.clamp(v, 50_000.0, 2_000_000_000.0) }
		case "demod":
			cur.demod = toml_parse_demod(toml_parse_string(val))
		case "sample_rate_hz":
			if v, ok_f := strconv.parse_f64(val); ok_f { cur.sample_rate_hz = math.clamp(v, SDR_MIN_RATE_HZ, SDR_MAX_RATE_HZ) }
		case "antenna_port":
			cur.antenna_port = toml_parse_ant(toml_parse_string(val))
		case "gain_policy":
			cur.gain_policy = toml_parse_gain(toml_parse_string(val))
		case "lna_state":
			if v, ok_i := strconv.parse_int(val); ok_i { cur.lna_state = u8(math.clamp(v, 0, 27)) }
		case "if_gr_db":
			if v, ok_i := strconv.parse_int(val); ok_i { cur.if_gr_db = i32(math.clamp(v, 20, 59)) }
		case "fm_notch_mode":
			cur.fm_notch_mode = toml_parse_fm_notch(toml_parse_string(val))
		case "nr_level":
			cur.nr_level = toml_parse_nr(toml_parse_string(val))
		case "squelch_enabled":
			cur.squelch_enabled = (val == "true")
		case "squelch_dbm":
			if v, ok_f := strconv.parse_f64(val); ok_f { cur.squelch_dbm = math.clamp(v, -140.0, 0.0) }
		case "clarifier_step_hz":
			if v, ok_f := strconv.parse_f64(val); ok_f { cur.clarifier_step_hz = math.clamp(v, 10.0, 1000.0) }
		case "custom_filter_enabled":
			cur.custom_filter_enabled = (val == "true")
		case "custom_filter_is_passband":
			cur.custom_filter_is_passband = (val == "true")
		case "custom_filter_start_hz":
			if v, ok_f := strconv.parse_f64(val); ok_f { cur.custom_filter_start_hz = math.clamp(v, -120_000.0, 120_000.0) }
		case "custom_filter_end_hz":
			if v, ok_f := strconv.parse_f64(val); ok_f { cur.custom_filter_end_hz = math.clamp(v, -120_000.0, 120_000.0) }
		case "custom_filter_bw_hz":
			if v, ok_f := strconv.parse_f64(val); ok_f { cur.custom_filter_bw_hz = math.clamp(v, 50.0, 240_000.0) }
		case "audio_bpf_enabled":
			cur.audio_bpf_enabled = (val == "true")
		case "audio_bpf_start_hz":
			if v, ok_f := strconv.parse_f64(val); ok_f { cur.audio_bpf_start_hz = math.clamp(v, 20.0, 11_400.0) }
		case "audio_bpf_end_hz":
			if v, ok_f := strconv.parse_f64(val); ok_f { cur.audio_bpf_end_hz = math.clamp(v, 100.0, 11_800.0) }
		case "integration_sec":
			if v, ok_f := strconv.parse_f64(val); ok_f { cur.integration_sec = math.clamp(v, 1.0, INTEGRATION_MAX_SEC) }
		case "impulse_blanker_on":
			cur.impulse_blanker_on = (val == "true")
		}
	}
	if in_mem {
		commit_entry(mb, &cur, &loaded)
	}
	return true, loaded, fmt.tprintf("Loaded %d memories from %s", loaded, mb.path)
}
