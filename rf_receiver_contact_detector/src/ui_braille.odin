// Plain-Text + Unicode Braille Terminal UI (Full HD & 4K Adaptive)
//
// Design Philosophy:
//   - Zero ncurses, zero ANSI color/style escape code bloat!
//   - Uses pure plain ASCII text + Unicode Braille patterns (U+2800..U+28FF)
//     for high-resolution 2x4 sub-pixel Power Spectrum and Waterfall plots.
//   - Dynamically queries terminal (cols, rows) via Linux ioctl(TIOCGWINSZ)
//     so it fits cleanly on Full HD terminals (~140x40) and scales up to
//     4K terminals (~240x70+) automatically.
//   - Uses POSIX termios + poll for responsive single-key navigation with
//     guaranteed terminal restoration on exit.

package main

import "core:fmt"
import "core:math"
import "core:os"
import "core:strconv"
import "core:strings"
import "core:sys/linux"
import "core:sys/posix"

// Linux struct winsize for TIOCGWINSZ ioctl
Linux_Winsize :: struct {
	ws_row    : u16,
	ws_col    : u16,
	ws_xpixel : u16,
	ws_ypixel : u16,
}

// Holds POSIX termios raw-mode backup, TTY flag, and live terminal dimensions (cols, rows).
Terminal_State :: struct {
	raw_active : bool,
	is_tty     : bool,
	orig_term  : posix.termios,
	cols       : int,
	rows       : int,
}

// Queries terminal size and puts STDIN into non-blocking raw mode when attached to a TTY.
term_init :: proc(ts: ^Terminal_State, plain: bool) {
	ts.is_tty = os.is_tty(os.stdout) && !plain
	ts.cols, ts.rows = term_get_size()

	if os.is_tty(os.stdin) {
		if posix.tcgetattr(posix.STDIN_FILENO, &ts.orig_term) == .OK {
			raw := ts.orig_term
			raw.c_lflag -= {.ECHO, .ICANON}
			raw.c_cc[.VMIN] = 0
			raw.c_cc[.VTIME] = 0
			if posix.tcsetattr(posix.STDIN_FILENO, .TCSANOW, &raw) == .OK {
				ts.raw_active = true
			}
		}
	}
}

// Restores original POSIX terminal settings cleanly before exiting.
term_restore :: proc(ts: ^Terminal_State) {
	if ts.raw_active {
		_ = posix.tcsetattr(posix.STDIN_FILENO, .TCSANOW, &ts.orig_term)
		ts.raw_active = false
	}
}

// Queries live Linux terminal width and height via ioctl(TIOCGWINSZ), defaulting to 140x42.
term_get_size :: proc() -> (cols: int, rows: int) {
	ws: Linux_Winsize
	ret := linux.ioctl(linux.Fd(1), linux.TIOCGWINSZ, uintptr(&ws))
	if ret == 0 && ws.ws_col >= 40 && ws.ws_row >= 15 {
		return int(ws.ws_col), int(ws.ws_row)
	}
	return 140, 42 // Safe Full HD default
}

// Non-blocking key reader (returns key byte or 0 if none; maps Up/Down arrows to 'k'/'j').
term_poll_key :: proc(timeout_ms: i32) -> u8 {
	pfd := posix.pollfd{
		fd     = posix.STDIN_FILENO,
		events = {.IN},
	}
	res := posix.poll(&pfd, 1, timeout_ms)
	if res <= 0 || !(.IN in pfd.revents) {
		return 0
	}
	buf: [8]u8
	n := posix.read(posix.STDIN_FILENO, &buf[0], 1)
	if n <= 0 {
		return 0
	}
	ch := buf[0]
	// Handle ANSI CSI/SS3 arrow & modifier+arrow escape sequences STRICTLY 1 byte at a time!
	// Never read >1 byte greedily: rapid/held arrow repeats (\x1b[C\x1b[C...) would otherwise
	// split the next sequence and leak literal '[' into stdin (accidentally stepping IF gain!).
	if ch == 0x1b {
		p2 := posix.pollfd{fd = posix.STDIN_FILENO, events = {.IN}}
		if posix.poll(&p2, 1, 15) <= 0 {
			return 0x1b // Bare Escape key (cancels menus / cancels seek / closes help)
		}
		b1: [1]u8
		if posix.read(posix.STDIN_FILENO, &b1[0], 1) <= 0 {
			return 0x1b
		}
		if b1[0] == '[' {
			// CSI sequence: read 1 byte at a time until final byte (0x40..0x7e)
			seq: [16]u8
			slen := 0
			for slen < len(seq) {
				if posix.poll(&p2, 1, 15) <= 0 {
					break
				}
				cb: [1]u8
				if posix.read(posix.STDIN_FILENO, &cb[0], 1) <= 0 {
					break
				}
				seq[slen] = cb[0]
				slen += 1
				if cb[0] >= 0x40 && cb[0] <= 0x7e {
					break // CSI final byte reached; next stdin byte is untouched!
				}
			}
			if slen == 1 {
				switch seq[0] {
				case 'A': return 'k' // Up -> previous signal
				case 'B': return 'j' // Down -> next signal
				case 'C': return '>' // Right -> tune up
				case 'D': return '<' // Left -> tune down
				case 'c': return ')' // rxvt/urxvt Shift+Right -> Seek Forward
				case 'd': return '(' // rxvt/urxvt Shift+Left  -> Seek Backward
				}
			} else if slen >= 4 && seq[0] == '1' && seq[1] == ';' {
				// Modifier+Arrow sequences:
				//   Shift+Right/Left (\x1b[1;2C/D) -> Peak-Lock Seek Forward / Backward
				//   Alt+Right/Left   (\x1b[1;3C/D) -> Tuned RF Filter freq_end Right / Left ('K' / 'J')
				//   Ctrl+Right/Left  (\x1b[1;5C/D) -> Tuned RF Filter freq_start Right / Left ('8' / '7')
				fin := seq[slen - 1]
				switch seq[2] {
				case '2':
					if fin == 'C' { return ')' }
					if fin == 'D' { return '(' }
				case '3':
					if fin == 'C' { return 'K' }
					if fin == 'D' { return 'J' }
				case '5':
					if fin == 'C' { return '8' }
					if fin == 'D' { return '7' }
				}
			}
			return 0 // Unrecognized complete CSI sequence cleanly discarded
		} else if b1[0] == 'O' {
			// SS3 application-mode arrow keys (\x1bOA/B/C/D)
			if posix.poll(&p2, 1, 15) > 0 {
				b2: [1]u8
				if posix.read(posix.STDIN_FILENO, &b2[0], 1) > 0 {
					switch b2[0] {
					case 'A': return 'k'
					case 'B': return 'j'
					case 'C': return '>'
					case 'D': return '<'
					}
				}
			}
			return 0
		}
		return 0 // Unknown Alt/ESC+char cleanly ignored
	}
	return ch
}

// Clean plain-text line reader for direct frequency / CB channel / band prompts.
// Temporarily restores canonical echoed input so Backspace and Enter feel natural!
term_read_line :: proc(ts: ^Terminal_State, prompt: string, dst: []u8) -> (string, bool) {
	if ts.raw_active {
		_ = posix.tcsetattr(posix.STDIN_FILENO, .TCSANOW, &ts.orig_term)
	}
	defer {
		if ts.raw_active {
			raw := ts.orig_term
			raw.c_lflag -= {.ECHO, .ICANON}
			raw.c_cc[.VMIN] = 0
			raw.c_cc[.VTIME] = 0
			_ = posix.tcsetattr(posix.STDIN_FILENO, .TCSANOW, &raw)
		}
	}

	_, _ = os.write_string(os.stdout, "\n")
	_, _ = os.write_string(os.stdout, prompt)

	pos := 0
	for pos < len(dst) - 1 {
		b: [1]u8
		n := posix.read(posix.STDIN_FILENO, &b[0], 1)
		if n <= 0 {
			break
		}
		if b[0] == '\n' || b[0] == '\r' {
			break
		}
		dst[pos] = b[0]
		pos += 1
	}
	line := strings.trim_space(string(dst[:pos]))
	return line, len(line) > 0
}

// Render interactive Band Preset menu cleanly in plain text and read 1 key ('0'..'9', Esc/Enter cancels).
term_prompt_band_preset :: proc(ts: ^Terminal_State, cfg: ^App_Config) -> (Band_Preset, int, bool) {
	sb := strings.builder_make(0, 2048)
	defer strings.builder_destroy(&sb)
	if ts.is_tty {
		strings.write_string(&sb, "\x1b[H\x1b[J")
	}
	strings.write_string(&sb, "=== SELECT RF BAND PRESET (press key 1..9 or 0; any other key cancels) ===\n\n")
	presets := BAND_PRESETS
	for p, idx in presets {
		flt := cfg.band_filters[idx]
		f_tag := fmt.tprintf("CustomFilt:ON(%s)", format_custom_filter_short(&flt)) if flt.enabled else "CustomFilt:OFF"
		fmt.sbprintf(&sb, "  [%c] %-7s | %8.3f .. %8.3f MHz | %-35s | %-5s | %s\n",
			p.key, p.short_name, p.start_hz / 1e6, p.stop_hz / 1e6,
			p.description, demod_mode_name(p.default_demod), f_tag,
		)
	}
	strings.write_string(&sb, "\nPress 1-9 or 0 to tune immediately (or Esc/Enter to cancel): ")
	_, _ = os.write_string(os.stdout, strings.to_string(sb))

	for {
		k := term_poll_key(200)
		if k == 0 { continue }
		if k == '\n' || k == '\r' || k == 'q' || k == 'Q' || k == 0x03 {
			return {}, 10, false
		}
		if preset, idx, ok := find_band_preset_by_key(k); ok {
			return preset, idx, true
		}
		return {}, 10, false
	}
}

// Normalizes Portuguese decimal commas (e.g. "2,4k" -> "2.4k") and internal spaces before units ("2.4 kHz" -> "2.4khz").
@(private="file")
normalize_freq_token :: proc(raw: string) -> string {
	s := strings.to_lower(strings.trim_space(raw), context.temp_allocator)
	if len(s) == 0 { return "" }
	sb := strings.builder_make(0, len(s), context.temp_allocator)
	for i in 0 ..< len(s) {
		c := s[i]
		if c == ' ' || c == '\t' {
			continue
		}
		if c == ',' {
			strings.write_byte(&sb, '.')
		} else {
			strings.write_byte(&sb, c)
		}
	}
	return strings.to_string(sb)
}

// Parse user custom filter single bandwidth input (e.g. "300", "300 Hz", "2.4k", "2,4k", "3khz", "150k").
parse_bandwidth_input :: proc(raw: string) -> (f64, bool) {
	s := normalize_freq_token(raw)
	if len(s) == 0 {
		return 0.0, false
	}
	if strings.has_suffix(s, "khz") {
		if v, ok := strconv.parse_f64(s[:len(s) - 3]); ok && v >= 0.05 && v <= 220.0 {
			return v * 1000.0, true
		}
	} else if strings.has_suffix(s, "k") {
		if v, ok := strconv.parse_f64(s[:len(s) - 1]); ok && v >= 0.05 && v <= 220.0 {
			return v * 1000.0, true
		}
	} else if strings.has_suffix(s, "hz") {
		if v, ok := strconv.parse_f64(s[:len(s) - 2]); ok && v >= 50.0 && v <= 220_000.0 {
			return v, true
		}
	} else if v, ok := strconv.parse_f64(s); ok {
		// Values < 50 without suffix (e.g. "2.4" or "3") interpreted as kHz; >= 50 as Hz (e.g. "300", "2400")
		hz := v * 1000.0 if (v > 0.0 && v < 50.0) else v
		if hz >= 50.0 && hz <= 220_000.0 {
			return hz, true
		}
	}
	return 0.0, false
}

// Parses one passband boundary token (Hz, kHz, MHz, or bare signed Hz, e.g. "300", "2.8k", "-1500", "99.05M").
@(private="file")
parse_passband_edge_token :: proc(raw: string) -> (val_hz: f64, is_explicit_mhz: bool, has_unit: bool, ok: bool) {
	s := normalize_freq_token(raw)
	if len(s) == 0 {
		return 0.0, false, false, false
	}
	if strings.has_suffix(s, "mhz") {
		if v, ok_v := strconv.parse_f64(s[:len(s) - 3]); ok_v {
			return v * 1e6, true, true, true
		}
		return 0.0, false, false, false
	}
	if strings.has_suffix(s, "m") {
		if v, ok_v := strconv.parse_f64(s[:len(s) - 1]); ok_v {
			return v * 1e6, true, true, true
		}
		return 0.0, false, false, false
	}
	if strings.has_suffix(s, "khz") {
		if v, ok_v := strconv.parse_f64(s[:len(s) - 3]); ok_v {
			return v * 1e3, false, true, true
		}
		return 0.0, false, false, false
	}
	if strings.has_suffix(s, "k") {
		if v, ok_v := strconv.parse_f64(s[:len(s) - 1]); ok_v {
			return v * 1e3, false, true, true
		}
		return 0.0, false, false, false
	}
	if strings.has_suffix(s, "hz") {
		if v, ok_v := strconv.parse_f64(s[:len(s) - 2]); ok_v {
			return v, false, true, true
		}
		return 0.0, false, false, false
	}
	if v, ok_v := strconv.parse_f64(s); ok_v {
		return v, false, false, true
	}
	return 0.0, false, false, false
}

// Attempts to split a user passband string into (left_token, right_token, found_pair).
// Supports "300-2800", "300..2800", "-1500..+1500", "-3000 - +500", "300:2800", "300;2800",
// "300/2800", "300 2800", "300, 2800", "300,2800" (without breaking "2,4k" or "2.4 kHz"!).
@(private="file")
split_passband_pair :: proc(raw: string) -> (lhs: string, rhs: string, ok: bool) {
	s := strings.trim_space(raw)
	if len(s) < 3 {
		return "", "", false
	}
	// 1. Explicit ".." separator
	if idx := strings.index(s, ".."); idx > 0 && idx + 2 < len(s) {
		return strings.trim_space(s[:idx]), strings.trim_space(s[idx + 2:]), true
	}
	// 2. Explicit ':', ';', '/' separators
	for sep in ([3]u8{':', ';', '/'}) {
		if idx := strings.index_byte(s, sep); idx > 0 && idx + 1 < len(s) {
			return strings.trim_space(s[:idx]), strings.trim_space(s[idx + 1:]), true
		}
	}
	// 3. Interior '-' separator (skip leading sign at index 0, and skip '-' immediately after 'e'/'E' exponent)
	for i := 1; i < len(s) - 1; i += 1 {
		if s[i] == '-' && s[i - 1] != 'e' && s[i - 1] != 'E' {
			l := strings.trim_space(s[:i])
			r := strings.trim_space(s[i + 1:])
			if len(l) > 0 && len(r) > 0 {
				return l, r, true
			}
		}
	}
	// 4. Comma pair (e.g. "300, 2800" or "300,2800"), carefully excluding Portuguese decimal comma ("2,4k", "2,4")
	if idx := strings.index_byte(s, ','); idx > 0 && idx + 1 < len(s) {
		l := strings.trim_space(s[:idx])
		r := strings.trim_space(s[idx + 1:])
		has_space_around := (idx > 0 && s[idx - 1] == ' ') || (idx + 1 < len(s) && s[idx + 1] == ' ')
		if has_space_around {
			return l, r, true
		}
		// Without space: treat as pair if left parses as integer >= 50 (e.g. "300,2800") or has unit/sign
		if lv, _, l_unit, ok_l := parse_passband_edge_token(l); ok_l {
			if rv, _, _, ok_r := parse_passband_edge_token(r); ok_r {
				if l_unit || math.abs(lv) >= 50.0 || (lv < 0.0 && rv > lv) {
					return l, r, true
				}
			}
		}
	}
	// 5. Whitespace-separated pair (e.g. "300 2800", "-1500 +1500", "300Hz 2.8kHz"),
	//    making sure "2.4 kHz" or "300 Hz" (number + unit) is NOT treated as a pair!
	fields := strings.fields(s, context.temp_allocator)
	if len(fields) == 2 {
		f1_low := strings.to_lower(fields[1], context.temp_allocator)
		if f1_low != "hz" && f1_low != "khz" && f1_low != "k" && f1_low != "mhz" && f1_low != "m" {
			return fields[0], fields[1], true
		}
	} else if len(fields) == 4 {
		// e.g. "300 Hz 2.8 kHz"
		return fmt.tprintf("%s%s", fields[0], fields[1]), fmt.tprintf("%s%s", fields[2], fields[3]), true
	}
	return "", "", false
}

// Parsed result of user Custom Filter input (either centered bandwidth OR explicit passband [freq_start..freq_end]).
Parsed_Custom_Filter :: struct {
	ok            : bool,
	is_passband   : bool,
	freq_start_hz : f64,
	freq_end_hz   : f64,
	bw_hz         : f64,
}

// Validates and finalizes a pair of passband edges (raw_lo, raw_hi) relative to tuned_freq_hz.
// Supports audio Hz (e.g. 300..2800), signed RF offsets (-95k..+25k), AND absolute MHz/kHz/Hz around tuned_freq_hz!
parse_passband_edges :: proc(raw_lo, raw_hi: string, tuned_freq_hz: f64) -> Parsed_Custom_Filter {
	v0, mhz0, unit0, ok0 := parse_passband_edge_token(raw_lo)
	v1, mhz1, unit1, ok1 := parse_passband_edge_token(raw_hi)
	if !ok0 || !ok1 {
		return {}
	}
	// Detect absolute RF passband around tuned_freq_hz in MHz ("98.22-98.33"), kHz ("98220k-98330k"), or Hz ("98220000-98330000")
	if mhz0 || mhz1 {
		f0_hz := v0 if mhz0 else v0 * 1e6
		f1_hz := v1 if mhz1 else v1 * 1e6
		if tuned_freq_hz > 50_000.0 && math.abs(0.5 * (f0_hz + f1_hz) - tuned_freq_hz) <= 1_000_000.0 {
			v0 = f0_hz - tuned_freq_hz
			v1 = f1_hz - tuned_freq_hz
		} else {
			return {}
		}
	} else if tuned_freq_hz >= 500_000.0 && math.abs(v0 - tuned_freq_hz) <= 500_000.0 && math.abs(v1 - tuned_freq_hz) <= 500_000.0 {
		// Entered in absolute Hz or kHz (e.g. "98220k-98330k" or "98220000-98330000")!
		v0 -= tuned_freq_hz
		v1 -= tuned_freq_hz
	} else if !unit0 && !unit1 && tuned_freq_hz >= 500_000.0 {
		tuned_mhz := tuned_freq_hz / 1e6
		if v0 > 0.05 && v1 > 0.05 && math.abs(v0 - tuned_mhz) <= 1.0 && math.abs(v1 - tuned_mhz) <= 1.0 && math.abs(v1 - v0) <= 0.40 {
			v0 = (v0 - tuned_mhz) * 1e6
			v1 = (v1 - tuned_mhz) * 1e6
		}
	}

	if v1 < v0 {
		v0, v1 = v1, v0
	}
	// Smoothly clamp RF offsets inside Nyquist-safe +/-120 kHz window when absolute MHz edges slightly exceed 120 kHz
	if v0 < -120_000.0 && v0 >= -200_000.0 && v1 > -120_000.0 { v0 = -120_000.0 }
	if v1 > +120_000.0 && v1 <= +200_000.0 && v0 < +120_000.0 { v1 = +120_000.0 }

	bw := v1 - v0
	if bw < 50.0 || bw > 240_000.0 || v0 < -120_000.0 || v1 > 120_000.0 {
		return {}
	}
	return Parsed_Custom_Filter{
		ok            = true,
		is_passband   = true,
		freq_start_hz = v0,
		freq_end_hz   = v1,
		bw_hz         = bw,
	}
}

// Parses ANY Custom Filter specification: single centered BW ("300", "2.4k", "2,4k", "150k")
// OR explicit passband freq_start..freq_end ("300-2800", "300 2800", "300..2800", "-3k..+500", "99.05-99.15").
parse_custom_filter_input :: proc(raw: string, tuned_freq_hz: f64 = 0.0) -> Parsed_Custom_Filter {
	if lhs, rhs, is_pair := split_passband_pair(raw); is_pair {
		pb := parse_passband_edges(lhs, rhs, tuned_freq_hz)
		if pb.ok {
			return pb
		}
	}
	if bw, ok := parse_bandwidth_input(raw); ok {
		return Parsed_Custom_Filter{
			ok            = true,
			is_passband   = false,
			freq_start_hz = -0.5 * bw,
			freq_end_hz   = +0.5 * bw,
			bw_hz         = bw,
		}
	}
	return {}
}

// Format bandwidth cleanly ("300Hz" or "2.40kHz" or "150kHz").
format_bw_short :: proc(bw_hz: f64) -> string {
	if bw_hz < 1000.0 {
		return fmt.tprintf("%.0fHz", bw_hz)
	}
	if bw_hz < 20_000.0 {
		return fmt.tprintf("%.2fkHz", bw_hz / 1000.0)
	}
	return fmt.tprintf("%.0fkHz", bw_hz / 1000.0)
}

// Format Custom_Filter_Spec concisely for banners and menus ("2.40kHz" or "300..2800Hz" or "-3.0..+0.5kHz").
format_custom_filter_short :: proc(flt: ^Custom_Filter_Spec) -> string {
	if !flt.enabled {
		return "OFF"
	}
	if flt.is_passband {
		if math.abs(flt.freq_start_hz) >= 10_000.0 || math.abs(flt.freq_end_hz) >= 10_000.0 {
			return fmt.tprintf("%.1f..%.1fkHz", flt.freq_start_hz / 1000.0, flt.freq_end_hz / 1000.0)
		}
		if flt.freq_start_hz < 0.0 {
			return fmt.tprintf("%+.0f..%+.0fHz", flt.freq_start_hz, flt.freq_end_hz)
		}
		return fmt.tprintf("%.0f..%.0fHz", flt.freq_start_hz, flt.freq_end_hz)
	}
	return format_bw_short(flt.bw_hz)
}

// Action returned by the interactive Custom Filter & Passband Designer ('F' menu).
Custom_Filter_Prompt_Action :: enum {
	Cancel,
	Set_RF_Centered,  // Enable/Disable centered RF custom filter (bw_hz)
	Set_Passband,     // Enable explicit passband [freq_start_hz .. freq_end_hz]
	Toggle_Audio_BPF, // Toggle Final Audio Bandpass ON/OFF
	Disable_All,      // Disable both RF Custom Filter and Final Audio Bandpass
	Invalid_Input,    // Unparseable user entry (carries explicit err_msg)
}

// Full result structure from term_prompt_custom_filter.
Custom_Filter_Prompt_Result :: struct {
	action        : Custom_Filter_Prompt_Action,
	enabled       : bool,
	is_passband   : bool,
	freq_start_hz : f64,
	freq_end_hz   : f64,
	bw_hz         : f64,
	err_msg       : string,
}

// Interactive "Custom Filter & Passband [freq_start .. freq_end] Designer" (per band + Audio BPF).
term_prompt_custom_filter :: proc(
	ts            : ^Terminal_State,
	cfg           : ^App_Config,
	active_demod  : Demod_Mode,
	tuned_freq_hz : f64,
) -> Custom_Filter_Prompt_Result {
	cur := app_cfg_active_filter(cfg)
	band_name := app_cfg_active_band_name(cfg)

	sb := strings.builder_make(0, 3072)
	defer strings.builder_destroy(&sb)
	if ts.is_tty {
		strings.write_string(&sb, "\x1b[H\x1b[J")
	}
	cur_state := fmt.tprintf("ON  (%s, BW=%s, %d-tap Blackman-Harris FIR)",
		format_custom_filter_short(cur), format_bw_short(cur.bw_hz), cur.taps) if cur.enabled else "OFF (Using Demodulator Default Filter)"
	abpf_state := fmt.tprintf("ON  [%.0f .. %.0f Hz] (6th-order Butterworth, -36 dB/oct)",
		cfg.audio_bpf_start_hz, cfg.audio_bpf_end_hz) if cfg.audio_bpf_enabled else fmt.tprintf("OFF (saved limits: %.0f .. %.0f Hz)",
		cfg.audio_bpf_start_hz, cfg.audio_bpf_end_hz)

	fmt.sbprintf(&sb, "=== CUSTOM FILTER & PASSBAND DESIGNER (Band: %s | Demod: %s | Tuned: %.5f MHz) ===\n\n",
		band_name, demod_mode_name(active_demod), tuned_freq_hz / 1e6,
	)
	fmt.sbprintf(&sb, "  RF Custom Filter (Per-Band) : %s\n", cur_state)
	fmt.sbprintf(&sb, "  Final Audio Bandpass Filter : %s\n", abpf_state)
	strings.write_string(&sb, "  Adjacent FM / RF DX Tip     : Use [r] Cut Right, [l] Cut Left, [n] 80kHz Narrow FM DX, or enter\n")
	strings.write_string(&sb, "                                RF bounds (e.g. -95k..+25k or 98.22-98.33) / Audio bounds (300-2800)!\n\n")
	strings.write_string(&sb, "  --- Centered RF Bandwidth Presets (Per Band) ---\n")
	strings.write_string(&sb, "  [0] OFF      - Disable RF Custom Filter (use demodulator default)\n")
	presets := CUSTOM_FILTER_PRESETS
	for p in presets {
		fmt.sbprintf(&sb, "  [%c] %s\n", p.key, p.label)
	}
	is_wb := (active_demod == .WBFM || active_demod == .WBFM_Stereo)
	r_lbl := "-95k..+25kHz (WBFM DX: reject adjacent station on RIGHT!)" if is_wb else "-5.0..+1.0kHz (Reject adjacent QRM on RIGHT!)"
	l_lbl := "-25k..+95kHz (WBFM DX: reject adjacent station on LEFT!)"  if is_wb else "-1.0..+5.0kHz (Reject adjacent QRM on LEFT!)"
	strings.write_string(&sb, "\n  --- Adjacent-Station Rejection & Custom Passband [freq_start .. freq_end] ---\n")
	strings.write_string(&sb, "  [n] NARROW   - 80 kHz Brick-Wall FM-DX RF Filter (+/-40 kHz, 255-tap FIR, auto-Mono)\n")
	fmt.sbprintf(&sb,         "  [r] CUT-R    - Asymmetric RF Cut RIGHT: %s\n", r_lbl)
	fmt.sbprintf(&sb,         "  [l] CUT-L    - Asymmetric RF Cut LEFT : %s\n", l_lbl)
	strings.write_string(&sb, "  [e] CUSTOM   - Enter BW (300, 2.4k, 60k, 90k) OR Passband (300-2800, -95k..+25k, 98.22-98.33)\n")
	strings.write_string(&sb, "  [p] PASSBAND - Enter Passband freq_start and freq_end step-by-step (Hz, kHz, or MHz)\n")
	strings.write_string(&sb, "  [a] AUDIO    - Toggle Final Audio Bandpass ON / OFF directly\n")
	strings.write_string(&sb, "  [x] ALL OFF  - Disable BOTH RF Custom Filter and Final Audio Bandpass\n\n")

	// Show per-band filter summary strip
	strings.write_string(&sb, "  Saved per-band filters: ")
	band_presets := BAND_PRESETS
	any_saved := false
	for b, idx in band_presets {
		bf := cfg.band_filters[idx]
		if bf.enabled {
			fmt.sbprintf(&sb, "%s=%s ", b.short_name, format_custom_filter_short(&bf))
			any_saved = true
		}
	}
	if cfg.band_filters[CUSTOM_FILTER_BAND_SLOTS - 1].enabled {
		bf := cfg.band_filters[CUSTOM_FILTER_BAND_SLOTS - 1]
		fmt.sbprintf(&sb, "custom=%s", format_custom_filter_short(&bf))
		any_saved = true
	}
	if !any_saved {
		strings.write_string(&sb, "(none enabled yet)")
	}
	strings.write_string(&sb, "\n\nPress 0-9, n/r/l (FM-DX/Side-Cut), e (custom), p (freq_start/end), a, x, or Esc/Enter: ")
	_, _ = os.write_string(os.stdout, strings.to_string(sb))

	for {
		k := term_poll_key(200)
		if k == 0 { continue }
		if k == '\n' || k == '\r' || k == 'q' || k == 'Q' || k == 0x1b || k == 0x03 {
			return Custom_Filter_Prompt_Result{action = .Cancel}
		}
		if k == '0' {
			return Custom_Filter_Prompt_Result{action = .Set_RF_Centered, enabled = false, bw_hz = cur.bw_hz}
		}
		if k == 'n' || k == 'N' {
			return Custom_Filter_Prompt_Result{action = .Set_RF_Centered, enabled = true, bw_hz = 80_000.0}
		}
		if k == 'r' || k == 'R' {
			f_lo := -95_000.0 if is_wb else -5_000.0
			f_hi := +25_000.0 if is_wb else +1_000.0
			return Custom_Filter_Prompt_Result{
				action = .Set_Passband, enabled = true, is_passband = true,
				freq_start_hz = f_lo, freq_end_hz = f_hi, bw_hz = f_hi - f_lo,
			}
		}
		if k == 'l' || k == 'L' {
			f_lo := -25_000.0 if is_wb else -1_000.0
			f_hi := +95_000.0 if is_wb else +5_000.0
			return Custom_Filter_Prompt_Result{
				action = .Set_Passband, enabled = true, is_passband = true,
				freq_start_hz = f_lo, freq_end_hz = f_hi, bw_hz = f_hi - f_lo,
			}
		}
		if k == 'a' || k == 'A' {
			return Custom_Filter_Prompt_Result{action = .Toggle_Audio_BPF}
		}
		if k == 'x' || k == 'X' {
			return Custom_Filter_Prompt_Result{action = .Disable_All}
		}
		if k == 'p' || k == 'P' {
			b1: [64]u8
			b2: [64]u8
			s1, ok1 := term_read_line(ts, "Enter Passband freq_start (Hz/kHz, e.g. 300, 500, or negative RF offset -1500): ", b1[:])
			if !ok1 {
				return Custom_Filter_Prompt_Result{action = .Cancel}
			}
			s2, ok2 := term_read_line(ts, "Enter Passband freq_end   (Hz/kHz, must be > freq_start, e.g. 2800, 3.2k, +1500): ", b2[:])
			if !ok2 {
				return Custom_Filter_Prompt_Result{action = .Cancel}
			}
			pb := parse_passband_edges(s1, s2, tuned_freq_hz)
			if pb.ok {
				return Custom_Filter_Prompt_Result{
					action        = .Set_Passband,
					enabled       = true,
					is_passband   = true,
					freq_start_hz = pb.freq_start_hz,
					freq_end_hz   = pb.freq_end_hz,
					bw_hz         = pb.bw_hz,
				}
			}
			return Custom_Filter_Prompt_Result{
				action  = .Invalid_Input,
				err_msg = fmt.tprintf("Invalid passband '%s' .. '%s' (need span 50 Hz..220 kHz, e.g. 300 and 2800)", s1, s2),
			}
		}
		if k == 'e' || k == 'E' {
			buf: [96]u8
			if line, ok := term_read_line(ts, "Enter BW (e.g. 300, 2.4k, 120k) OR Passband freq_start-freq_end (e.g. 300-2800, -1500..+1500): ", buf[:]); ok {
				parsed := parse_custom_filter_input(line, tuned_freq_hz)
				if parsed.ok {
					if parsed.is_passband {
						return Custom_Filter_Prompt_Result{
							action        = .Set_Passband,
							enabled       = true,
							is_passband   = true,
							freq_start_hz = parsed.freq_start_hz,
							freq_end_hz   = parsed.freq_end_hz,
							bw_hz         = parsed.bw_hz,
						}
					}
					return Custom_Filter_Prompt_Result{
						action  = .Set_RF_Centered,
						enabled = true,
						bw_hz   = parsed.bw_hz,
					}
				}
				return Custom_Filter_Prompt_Result{
					action  = .Invalid_Input,
					err_msg = fmt.tprintf("Invalid custom filter '%s' (try '2.4k', '300-2800', '300 2800', or '-1500..+1500')", line),
				}
			}
			return Custom_Filter_Prompt_Result{action = .Cancel}
		}
		for p in presets {
			if p.key == k {
				return Custom_Filter_Prompt_Result{action = .Set_RF_Centered, enabled = true, bw_hz = p.bw_hz}
			}
		}
		// Ignore unrelated stray keypresses instead of silently aborting the filter designer!
	}
}

// Interactive Custom Sample Rate & ADC Bit-Depth Selector (2.0 .. 10.0 MSPS).
term_prompt_sample_rate :: proc(ts: ^Terminal_State, current_fs_hz: f64) -> (new_fs_hz: f64, changed: bool) {
	sb := strings.builder_make(0, 2048)
	defer strings.builder_destroy(&sb)
	if ts.is_tty {
		strings.write_string(&sb, "\x1b[H\x1b[J")
	}
	fmt.sbprintf(&sb, "=== CUSTOM SAMPLE RATE & ADC BIT-DEPTH SELECTOR (Current: %.2f MSPS, %d-bit) ===\n\n",
		current_fs_hz / 1e6, sdr_adc_bit_depth(current_fs_hz),
	)
	strings.write_string(&sb, "  SDRplay RSP ADC Bit-Depth vs Sample Rate:\n")
	strings.write_string(&sb, "    <= 6.048 MSPS : 14-bit (~86 dB SQNR)   |   6.05..8.06 MSPS : 12-bit (~74 dB SQNR)\n")
	strings.write_string(&sb, "    8.07..9.21 MSPS: 10-bit (~62 dB SQNR)  |   9.22..10.0 MSPS :  8-bit (~50 dB SQNR)\n\n")
	presets := SAMPLE_RATE_PRESETS
	for p in presets {
		mark := "*" if math.abs(p.fs_hz - current_fs_hz) < 1000.0 else " "
		fmt.sbprintf(&sb, " %s[%c] %5.2f MSPS | %2d-bit ADC | IF BW %-9s | %s\n",
			mark, p.key, p.fs_hz / 1e6, p.bits, p.if_bw_label, p.note,
		)
	}
	strings.write_string(&sb, "  [e] CUSTOM     | Enter ANY sample rate in MHz (2.00 .. 10.00 MHz)\n")
	strings.write_string(&sb, "\nPress 1-9, 0, 'e' for custom MHz, or Esc/Enter to cancel: ")
	_, _ = os.write_string(os.stdout, strings.to_string(sb))

	for {
		k := term_poll_key(200)
		if k == 0 { continue }
		if k == '\n' || k == '\r' || k == 'q' || k == 'Q' || k == 0x03 {
			return current_fs_hz, false
		}
		if k == 'e' || k == 'E' {
			buf: [64]u8
			if line, ok := term_read_line(ts, "Enter custom SDR sample rate in MHz (2.0 .. 10.0, e.g. 2.5, 5.0, 8.0): ", buf[:]); ok {
				s := strings.to_lower(strings.trim_space(line), context.temp_allocator)
				s = strings.trim_suffix(s, "mhz")
				s = strings.trim_suffix(s, "msps")
				s = strings.trim_suffix(s, "m")
				if v, ok2 := strconv.parse_f64(strings.trim_space(s)); ok2 && v >= 2.0 && v <= 10.0 {
					return v * 1e6, true
				}
			}
			return current_fs_hz, false
		}
		for p in presets {
			if p.key == k {
				return p.fs_hz, true
			}
		}
		return current_fs_hz, false
	}
}

// Full-Screen Scrollable TOML Memory Bank Browser (up to 10,000 slots).
// Returns (action, slot): action 0=cancel, 1=recall slot, 2=delete slot.
term_browse_memories :: proc(ts: ^Terminal_State, mb: ^Memory_Bank) -> (action: int, slot: int) {
	slots := make([dynamic]int, 0, max(16, mb.count))
	defer delete(slots)
	if mb.entries != nil {
		for i in 1 ..= MAX_MEMORIES {
			if mb.entries[i].used {
				append(&slots, i)
			}
		}
	}

	if len(slots) == 0 {
		sb := strings.builder_make(0, 512)
		defer strings.builder_destroy(&sb)
		if ts.is_tty {
			strings.write_string(&sb, "\x1b[H\x1b[J")
		}
		fmt.sbprintf(&sb, "=== TOML MEMORY BANK (%s) - 0 / %d SAVED ===\n\n", mb.path, MAX_MEMORIES)
		strings.write_string(&sb, "  No memories saved yet!\n")
		strings.write_string(&sb, "  Press 'P' (or 'y') in the main receiver to save current frequency, modulation & all settings.\n\n")
		strings.write_string(&sb, "Press any key to return... ")
		_, _ = os.write_string(os.stdout, strings.to_string(sb))
		for {
			if term_poll_key(200) != 0 { return 0, 0 }
		}
	}

	sel := 0
	for {
		cols, rows := term_get_size()
		view_h := max(8, rows - 7)
		sel = math.clamp(sel, 0, len(slots) - 1)
		start_i := max(0, sel - view_h / 2)
		if start_i + view_h > len(slots) {
			start_i = max(0, len(slots) - view_h)
		}
		end_i := min(len(slots), start_i + view_h)

		sb := strings.builder_make(0, 8192)
		if ts.is_tty {
			strings.write_string(&sb, "\x1b[H\x1b[J")
		}
		fmt.sbprintf(&sb, "=== TOML MEMORY BANK (%s | %d / %d slots used) ===\n", mb.path, len(slots), MAX_MEMORIES)
		strings.write_string(&sb, "SEL SLOT   FREQ (MHz)   MOD         RATE  ANT    NAME                     DESCRIPTION\n")
		strings.write_string(&sb, "--------------------------------------------------------------------------------------------------------\n")
		desc_max := max(16, cols - 78)
		for idx in start_i ..< end_i {
			s_num := slots[idx]
			e := &mb.entries[s_num]
			mark := ">>>" if idx == sel else "   "
			nm := e.name if len(e.name) <= 23 else e.name[:23]
			ds := e.description if len(e.description) <= desc_max else e.description[:desc_max]
			fmt.sbprintf(&sb, "%s #%05d %11.6f  %-11s %4.1fM %-6s %-24s %s\n",
				mark, e.slot, e.freq_hz / 1e6, demod_mode_name(e.demod),
				e.sample_rate_hz / 1e6, antenna_port_name(e.antenna_port), nm, ds,
			)
		}
		fmt.sbprintf(&sb, "\nShowing %d-%d of %d | [Up/Down/j/k] Move  [Enter] Recall  [g] Jump Slot#  [x] Delete  [Esc/q] Back: ",
			start_i + 1, end_i, len(slots),
		)
		_, _ = os.write_string(os.stdout, strings.to_string(sb))
		strings.builder_destroy(&sb)

		k := term_poll_key(200)
		if k == 0 { continue }
		switch k {
		case 'j', 'n', ' ':
			sel = min(len(slots) - 1, sel + (view_h / 2 if k == ' ' else 1))
		case 'k', 'p':
			sel = max(0, sel - 1)
		case '\n', '\r':
			return 1, slots[sel]
		case 'g', 'G', 'm', 'M':
			buf: [32]u8
			if line, ok := term_read_line(ts, "Enter Memory Slot (1..10000, e.g. 42 or 42 M): ", buf[:]); ok {
				if req_slot, ok_s := parse_memory_recall_spec(line); ok_s {
					return 1, req_slot
				}
			}
		case 'x', 'X':
			return 2, slots[sel]
		case 'q', 'Q', 0x1b, 0x03:
			return 0, 0
		}
	}
}

// Full-Screen Plain-Text Manual & Complete Keybindings Reference (Hotkey: 'h' / 'H' / '?').
// Lists EVERY SINGLE key in the application with full descriptions.
// Automatically fits single screen on tall/4K terminals or enables smooth Up/Down scrolling on compact terminals!
term_show_full_help :: proc(ts: ^Terminal_State, ctx: ^UI_Context) {
	flt := app_cfg_active_filter(ctx.cfg)
	flt_str := fmt.tprintf("ON (%s, %d-tap FIR)", format_custom_filter_short(flt), flt.taps) if flt.enabled else "OFF (default)"
	sq_str := fmt.tprintf("ON (%.0f dBm, %s)", ctx.cfg.squelch_dbm, "OPEN" if ctx.squelch_open else "SHUT") if ctx.cfg.squelch_enabled else "OFF"

	lines := make([dynamic]string, 0, 72)
	defer delete(lines)

	append(&lines, "==========================================================================================================")
	append(&lines, "  RF RECEIVER CONTACT DETECTOR - COMPLETE MANUAL & ALL KEYBINDINGS")
	append(&lines, "==========================================================================================================")
	append(&lines, fmt.tprintf(
		"  SESSION: Src=%s | Fs=%.2f MSPS (%d-bit) | Ant=%s | Band=%s | Filt=%s",
		ctx.device_desc, ctx.cfg.sample_rate_hz / 1e6, sdr_adc_bit_depth(ctx.cfg.sample_rate_hz),
		antenna_port_name(ctx.cfg.antenna_port), app_cfg_active_band_name(ctx.cfg), flt_str,
	))
	append(&lines, fmt.tprintf(
		"  AUDIO  : Demod=%s(%s) | NR=%s | Squelch=%s | Clarifier=%+.0f Hz (step %.0f Hz) | Units=-dBm",
		demod_mode_name(ctx.cfg.demod_mode), demod_mode_name(ctx.active_demod),
		nr_level_name(ctx.cfg.nr_level), sq_str, ctx.clarifier_hz, ctx.cfg.clarifier_step_hz,
	))
	append(&lines, "")
	append(&lines, "1. CLARIFIER (FINE FREQUENCY TUNING - ALL BANDS, IDEAL FOR LSB / USB VOICE)")
	append(&lines, "   1 / 2              Clarifier DOWN / UP by fine step (phase-continuous, ZERO audio glitch; +/-5 kHz)")
	append(&lines, "   3                  Cycle Clarifier fine step: 10 Hz -> 25 Hz -> 50 Hz -> 100 Hz -> 250 Hz -> 1000 Hz")
	append(&lines, "   0                  Reset Clarifier smoothly back to 0 Hz (exact nominal channel/frequency)")
	append(&lines, "")
	append(&lines, "2. TUNING, PEAK-LOCK SEEK, BANDS & PORTUGAL CB (27 MHz 40 CEPT CHANNELS)")
	append(&lines, "   < / >  (Left/Right)Coarse frequency step DOWN / UP (-/+1 kHz; -/+10 kHz in WBFM; continuous VFO auto-shifts SDR window)")
	append(&lines, "   ( / )  (Shift+L/R) Peak-Lock Frequency SEEK Backward / Forward (also \\ / /): scans for next signal")
	append(&lines, "                      and STOPS automatically on its strongest peak! (VFO auto-hops adjacent SDR windows; Esc cancels)")
	append(&lines, "   , / .              Step Portugal CB Channel DOWN / UP (CH01..CH40; works in CB AND Wideband Scan!)")
	append(&lines, "   #                  Enter Portugal CB Channel number (1..40) directly")
	append(&lines, "   g / G              Direct Go-To: freq (27.185, 14074k, 97.4 -> Continuous VFO), CB (ch19), span (14.0-14.35), mem (42M)")
	append(&lines, "   B  (Shift+b)       Open Band Preset menu (1-9,0: CB, 80m, 40m, 20m, 10m, FM, Air, 2m, Marine, PMR446)")
	append(&lines, "   j / k  (Down / Up) Jump to Next / Previous detected signal in list (aliases: n = next, p = previous)")
	append(&lines, "   Tab                Switch between Portugal CB (27 MHz) mode and Wideband Archaeological Scan mode")
	append(&lines, "   L  (Shift+l)       Lock / Unlock automatic frequency-tile hopping in wide multi-hop scans")
	append(&lines, "")
	append(&lines, "2b. TOML MEMORY BANK (UP TO 10,000 MEMORIES) & EASY STARTUP RESET")
	append(&lines, "   M  (Shift+m)       Recall Memory by slot (1..10000, e.g. '42' or '42 M') or press Enter to Browse All")
	append(&lines, "                      Restores saved frequency, modulation, gain, filters, antenna, rate & ALL settings!")
	append(&lines, "   P  (or y)          Save / Program current frequency, modulation & ALL settings into TOML memory slot")
	append(&lines, "                      Prompts for slot (1..10000), 1-line Name, and 1-line Description -> rf_memories.toml")
	append(&lines, "   :                  Quick Command Line: type '<num> M' (e.g. '42 M'), 'save', 'list', 'reset', 'seek+/-'")
	append(&lines, "   R  (Shift+r)       RESET receiver back to exact known Startup State (all freq, mode, gain & filters!)")
	append(&lines, "   CLI Shortcut       Start directly on memory N:  nice_rf_receiver.exe <num> M   (e.g. nice_rf_receiver.exe 42 M)")
	append(&lines, "")
	append(&lines, "3. RF SQUELCH, AUDIO DEMODULATION, FINAL AUDIO BPF & 3-LEVEL NOISE REDUCTION")
	append(&lines, "   i / o              Decrease / Increase RF Power Squelch in 2 dB steps (-dBm; 'o' smart-starts at floor+2)")
	append(&lines, "   I / O (Shift+i/o)  Instant Squelch ON / OFF toggle (remembers threshold; 2 dB hysteresis + 220 ms hang)")
	append(&lines, "   m                  Cycle Demod: AUTO->AM->SYNC-AM->NBFM->WBFM-MONO->WBFM-STEREO->USB->LSB->CW->")
	append(&lines, "                      PM->FSK->ASK->APSK->BPSK->GFSK->OFDM->DSSS->FHSS->QAM (smooth anti-pop fade!)")
	append(&lines, "   f                  Cycle 3-Level Audio NR: OFF -> L1-LIGHT (~12dB) -> L2-MED (~20dB) -> L3-HEAVY (~30dB)")
	append(&lines, "   4 / 5              Final Audio Bandpass Filter freq_start DOWN / UP (immediately before audio output!)")
	append(&lines, "   $ / % (Shift+4/5)  Final Audio Bandpass Filter freq_end DOWN / UP (36 dB/oct 6th-order Butterworth)")
	append(&lines, "   6                  Toggle Final Audio Bandpass Filter ON / OFF (Z = reset to 250..3200 Hz)")
	append(&lines, "   z                  Clear CW Morse decoded character tape on bottom line")
	append(&lines, "   u / U / Space      Mute / Unmute speaker audio output")
	append(&lines, "   + / =  and  - / _  Increase / Decrease audio volume (0% .. 300% in 15% increments)")
	append(&lines, "")
	append(&lines, "4. VISUAL RF FILTER LIMITS, CUSTOM FILTER, SAMPLE RATE, ANTENNA PORT & FM NOTCH")
	append(&lines, "   7 / 8  (Ctrl+L/R)  Visually slide Tuned RF Filter freq_start (Left wall '[') LEFT / RIGHT live!")
	append(&lines, "   J / K  (&/* AltLR) Visually slide Tuned RF Filter freq_end   (Right wall ']') LEFT / RIGHT live!")
	append(&lines, "   9                  Toggle Tuned RF Custom Filter ON / OFF (remembers your adjusted Start..End)")
	append(&lines, "   ! / |  (or ~)      Cycle Spectrum & Waterfall Visual Zoom around Tuned: 1x -> 4x -> 16x -> 64x")
	append(&lines, "   F  (Shift+f)       Custom Filter & Passband Designer per band (OFF, 300Hz..150kHz, [n] 80kHz FM-DX,")
	append(&lines, "                      [r]/[l] Cut Right/Left neighbor, [e] BW/lo-hi, [p] freq_start/end, [a] Audio, [x] OFF)")
	append(&lines, "   S  (Shift+s)       Custom Sample Rate selector (2.0..10.0 MSPS: <=6.0:14b, <=8.0:12b, <=9.2:10b, 10:8b)")
	append(&lines, "   A  (Shift+a)       Switch SDRplay Antenna Port live: Port-A -> Port-B -> Port-C (BNC on RSPdx/RSPdx-R2)")
	append(&lines, "   N  (Shift+n)       Cycle FM Broadcast Band-Stop Notch: AUTO (ON outside PT 87.5-108 MHz) -> ON -> OFF")
	append(&lines, "")
	append(&lines, "5. CIRCULAR RAM RECORDERS (16/32 GB IQ & 1 GB 48 kHz WAV) + IQ FILE REPLAY")
	append(&lines, "   D  (Shift+d)       Cycle IQ Circular RAM Recorder: OFF -> 16 GB -> 32 GB (instant mmap demand-paged)")
	append(&lines, "   d                  Dump IQ Circular RAM Buffer to /dev/shm/<name>.iq_<samp_rate>_<bits>bit")
	append(&lines, "   e                  Load & Replay recorded .iq_* file from path (empty input stops replay -> live SDR)")
	append(&lines, "   V  (Shift+v)       Toggle 1 GB 48 kHz Stereo Audio Circular RAM Buffer ON / OFF (max 1h33m12s / 93.2m)")
	append(&lines, "   v                  Save 1 GB 48 kHz Stereo Audio Buffer as .wav (/dev/shm/<name>.wav or custom path)")
	append(&lines, "")
	append(&lines, "6. RF GAIN, OVERLOAD PROTECTION & PRE-FFT NOISE CONDITIONING")
	append(&lines, "   c                  One-button Auto-Calibrate Optimal FIXED-LOCK IF GR + RF LNA with ADC headroom margin")
	append(&lines, "   a                  Toggle Gain Policy: FIXED-LOCK (optimal stationary baseline) <-> HW-AGC")
	append(&lines, "   [ / ]              Decrease / Increase fixed IF Gain Reduction gRdB (-/+2 dB, 20..59; lower = more gain)")
	append(&lines, "   { / }              Decrease / Increase fixed RF LNA state (-/+1, 0..18; 0 = maximum RF sensitivity)")
	append(&lines, "   b                  Toggle Time-Domain RF Impulse Noise Blanker (ignition/PSU spikes) ON / OFF")
	append(&lines, "")
	append(&lines, "7. SUB-NOISE ARCHAEOLOGY, WATERFALL, SORTING, LOGGING & SYSTEM")
	append(&lines, "   w / W              Toggle 9-Level Braille Waterfall: [SUB-NOISE + FULL dBm] <-> [LINEAR FULL dBm]")
	append(&lines, "   t / T              Cycle Integration Window Fwd/Bwd: 2,5,10,30,60,90,120,150,180,240,300s (5*log10(B*T))")
	append(&lines, "   r                  Toggle Display & Waterfall Refresh Interval: 1 s <-> 2 s (Shift+R = Startup Reset!)")
	append(&lines, "   s                  Cycle Signal List Sort Order: FREQ -> POWER/SNR -> MODULATION")
	append(&lines, "   C  (Shift+c)       Reset radiometric integration & 1.4648 Hz QRSS zoom baseline without changing gain")
	append(&lines, "   x / X              Clear detected signal list and restart fresh spectral integration")
	append(&lines, "   l                  Toggle UTC millisecond signal & ON/OFF transition file logging (powers in -dBm)")
	append(&lines, "   h / H / ?          Open / Close this Full-Screen Manual & Complete Keybindings Reference")
	append(&lines, "   q / Q / Ctrl-C     Quit cleanly (restores terminal, closes audio, SDRplay hardware & log file)")
	append(&lines, "")
	append(&lines, "QUICK OPERATING TIPS:")
	append(&lines, "  * All signal powers (Floor, Spectrum, Waterfall, Table, Dossier, Log) use unified -dBm units.")
	append(&lines, "  * For LSB/USB voices: select USB/LSB ('m'), optionally set a 2.4 kHz or 3 kHz filter ('F'), then tap")
	append(&lines, "    '1'/'2' (Clarifier, 25 Hz default or 10 Hz via '3') until the speaker sounds natural; '0' resets.")
	append(&lines, "  * For quiet channel monitoring: press 'o' once to engage Squelch just above noise floor, then adjust")
	append(&lines, "    with adjacent keys 'i' (-2 dB) / 'o' (+2 dB), or press 'O' to toggle Squelch ON/OFF immediately.")
	append(&lines, "  * Press 'c' once per band to lock optimal Fixed Gain + LNA (Ovl=0); press 'A' to switch Port A/B/C.")
	append(&lines, "  * All CPU cores (e.g. 24 threads on Core Ultra 9 285K; override via --threads) classify every signal")
	append(&lines, "    in the wideband IQ buffer in parallel (above & below the noise floor) across all 25 modulation modes.")
	append(&lines, "==========================================================================================================")

	scroll := 0
	for {
		_, term_rows := term_get_size()
		view_h := max(12, term_rows - 2)
		max_scroll := max(0, len(lines) - view_h)
		scroll = math.clamp(scroll, 0, max_scroll)

		sb := strings.builder_make(0, 8192)
		if ts.is_tty {
			strings.write_string(&sb, "\x1b[H\x1b[J")
		}
		end_i := min(len(lines), scroll + view_h)
		for i in scroll ..< end_i {
			strings.write_string(&sb, lines[i])
			strings.write_byte(&sb, '\n')
		}
		if max_scroll > 0 {
			fmt.sbprintf(&sb,
				"[Up/Down/j/k/Space] Scroll Manual (Lines %d-%d of %d) | [h / q / Enter / Esc] Return to Receiver: ",
				scroll + 1, end_i, len(lines),
			)
		} else {
			strings.write_string(&sb, "Press ANY key to return to the live receiver... ")
		}
		_, _ = os.write_string(os.stdout, strings.to_string(sb))
		strings.builder_destroy(&sb)

		k := term_poll_key(200)
		if k == 0 { continue }
		if max_scroll == 0 {
			return
		}
		switch k {
		case 'j', 'n', ' ':
			if scroll < max_scroll {
				step := view_h / 2 if k == ' ' else 2
				scroll = min(max_scroll, scroll + step)
			} else if k == ' ' {
				scroll = 0
			}
		case 'k', 'p':
			scroll = max(0, scroll - 2)
		case 'h', 'H', '?', 'q', 'Q', '\n', '\r', 0x1b, 0x03:
			return
		}
	}
}

// ---------------------------------------------------------------------------
// Unicode Braille 2x4 Sub-Pixel Canvas (U+2800 .. U+28FF)
//
// Each character cell (cx, cy) encodes a 2-wide x 4-tall dot matrix:
//   Col 0 (left):  row 0 -> bit 0 (0x01)   Col 1 (right): row 0 -> bit 3 (0x08)
//                  row 1 -> bit 1 (0x02)                  row 1 -> bit 4 (0x10)
//                  row 2 -> bit 2 (0x04)                  row 2 -> bit 5 (0x20)
//                  row 3 -> bit 6 (0x40)                  row 3 -> bit 7 (0x80)
// ---------------------------------------------------------------------------

@(private="file")
BRAILLE_DOT_BITS :: [2][4]u8{
	{0x01, 0x02, 0x04, 0x40},
	{0x08, 0x10, 0x20, 0x80},
}

// 2x4 sub-pixel monochrome drawing canvas mapped to Unicode Braille codepoints U+2800..U+28FF.
Braille_Canvas :: struct {
	char_w : int,
	char_h : int,
	cells  : []u8,
}

// Allocates a char_w x char_h Unicode Braille sub-pixel canvas.
braille_init :: proc(char_w, char_h: int) -> Braille_Canvas {
	return Braille_Canvas{
		char_w = char_w,
		char_h = char_h,
		cells  = make([]u8, char_w * char_h),
	}
}

// Frees the cell buffer owned by Braille_Canvas.
braille_destroy :: proc(bc: ^Braille_Canvas) {
	delete(bc.cells)
	bc^ = {}
}

// Sets one sub-pixel (px, py) inside Braille_Canvas by ORing its corresponding Braille dot bit.
braille_set_px :: #force_inline proc(bc: ^Braille_Canvas, px, py: int) {
	if px < 0 || py < 0 || px >= bc.char_w * 2 || py >= bc.char_h * 4 {
		return
	}
	cx := px >> 1
	cy := py >> 2
	bits := BRAILLE_DOT_BITS
	bc.cells[cy * bc.char_w + cx] |= bits[px & 1][py & 3]
}

// Clears one sub-pixel (px, py) inside Braille_Canvas by masking off its Braille dot bit.
// Used for contrast carving so filter walls and the inside vertical dotted cursor stay crisp
// even when passing straight through solid filled signal peaks!
braille_clear_px :: #force_inline proc(bc: ^Braille_Canvas, px, py: int) {
	if px < 0 || py < 0 || px >= bc.char_w * 2 || py >= bc.char_h * 4 {
		return
	}
	cx := px >> 1
	cy := py >> 2
	bits := BRAILLE_DOT_BITS
	bc.cells[cy * bc.char_w + cx] &= ~bits[px & 1][py & 3]
}

// 9-level monotonic bottom-up Braille density ramp (0..8 dots):
//   0:'⠀'  1:'⡀'  2:'⣀'  3:'⣠'  4:'⣤'  5:'⣴'  6:'⣶'  7:'⣾'  8:'⣿'
// Gives full 9-step dynamic range across the entire visible dB span while
// keeping levels 1-2 explicitly reserved for sub-noise signals (SNR < 0 dB)!
BRAILLE_RAMP_9 :: [9]rune{
	0x2800, // 0 dots: ⠀ (Noise floor / quiet)
	0x2840, // 1 dot : ⡀ (Deep sub-noise SNR < -6 dB, Z >= 3.8)
	0x28C0, // 2 dots: ⣀ (Sub-noise SNR -6..0 dB, Z >= 6.5)
	0x28E0, // 3 dots: ⣠ (Just above noise floor)
	0x28E4, // 4 dots: ⣤ (Low above-floor dB)
	0x28F4, // 5 dots: ⣴ (Mid-low dB)
	0x28F6, // 6 dots: ⣶ (Mid-high dB)
	0x28FE, // 7 dots: ⣾ (Strong dB)
	0x28FF, // 8 dots: ⣿ (Peak signal dB)
}

// Maps an intensity level [0..8] onto the 9-step monotonic bottom-up Braille density rune.
braille_level9_rune :: #force_inline proc(lvl: int) -> rune {
	ramp := BRAILLE_RAMP_9
	return ramp[math.clamp(lvl, 0, 8)]
}

// ---------------------------------------------------------------------------
// Complete Frame Renderer (Plain Text + Braille, Zero Color Escape Clutter)
// ---------------------------------------------------------------------------

// Read-only snapshot of live receiver, spectrum, decoder, and recorder state passed into ui_render_frame.
UI_Context :: struct {
	cfg            : ^App_Config,
	se             : ^Spectrum_Engine,
	tr             : ^Signal_Tracker,
	cb_metrics     : ^[CB_NUM_CHANNELS]CB_Channel_Metrics,
	device_desc    : string,
	adc_peak_dbfs  : f64,
	overload_count : u64,
	tuned_freq_hz  : f64,
	clarifier_hz   : f64,
	squelch_open   : bool,
	squelch_rf_dbm : f64,
	manual_locked  : bool,
	active_demod   : Demod_Mode,
	audio_active   : bool,
	audio_rms_dbfs : f64,
	log_enabled    : bool,
	log_entries    : u64,
	tile_locked    : bool,
	vfo_free_tune  : bool,
	tile_index     : int,
	tile_total     : int,
	fm_notch_on    : bool,
	rds_banner     : string,
	show_morse     : bool,
	morse_wpm      : f64,
	morse_text     : string,
	morse_sym      : string,
	iq_ring_active : bool,
	iq_ring_gb     : int,
	iq_ring_rec_s  : f64,
	iq_ring_max_s  : f64,
	aud_ring_active: bool,
	aud_ring_rec_s : f64,
	aud_ring_max_s : f64,
	replay_active   : bool,
	replay_name     : string,
	active_mem_slot : int,
	active_mem_name : string,
	active_mem_desc : string,
	mem_count       : int,
	seek_dir        : int, // -1 backward, 0 idle, +1 forward
	worker_threads  : int, // Active parallel IQ-classification CPU worker threads
	status_msg      : string,
}

// Renders one complete adaptive Full HD / 4K plain-text + Unicode Braille terminal frame.
ui_render_frame :: proc(ts: ^Terminal_State, ctx: ^UI_Context) {
	cols, rows := term_get_size()
	ts.cols = cols
	ts.rows = rows

	// Adaptive layout dimensions for Full HD (120-200 cols, 36-55 rows) and 4K (220-340 cols, 60-95 rows)
	w := math.clamp(cols - 1, 96, 300)
	plot_label_w :: 10 // Left Y-axis column width ("-110 dBm |")
	plot_w := math.clamp(w - plot_label_w - 1, 60, 240)

	spec_rows := math.clamp((rows - 21) / 3, 5, 16)
	wf_rows   := math.clamp((rows - 21) / 3, 4, 18)
	extra_lines := 2 // Live RF Filter Limits bar + Final Audio BPF & Recorders status line
	if len(ctx.rds_banner) > 0  { extra_lines += 1 }
	if ctx.active_mem_slot > 0  { extra_lines += 1 }
	if ctx.show_morse           { extra_lines += 1 }
	list_rows := max(3, rows - spec_rows - wf_rows - 20 - extra_lines)
	if ctx.cfg.mode == .CB_Portugal {
		list_rows = max(3, list_rows - 2)
	}

	sb := strings.builder_make(0, w * (rows + 4))
	defer strings.builder_destroy(&sb)

	// Minimal cursor-home clear only on interactive TTY (zero color/formatting codes!)
	if ts.is_tty {
		strings.write_string(&sb, "\x1b[H\x1b[J")
	}

	// -----------------------------------------------------------------------
	// 1. Header & Telemetry Banner (3 lines, ALL signal powers in -dBm!)
	// -----------------------------------------------------------------------
	mode_str := "PORTUGAL CB (27 MHz 40-CH)" if ctx.cfg.mode == .CB_Portugal else ("WIDEBAND VFO (CONTINUOUS)" if ctx.vfo_free_tune else "WIDEBAND ARCHAEOLOGY SCAN")
	gain_str := "FIXED-LOCK" if ctx.cfg.gain_policy == .Fixed_Locked else "HW-AGC(!)"
	nb_str   := "ON" if ctx.cfg.impulse_blanker_on else "OFF"
	log_str  := fmt.tprintf("ON(%d)", ctx.log_entries) if ctx.log_enabled else "OFF"
	bits     := sdr_adc_bit_depth(ctx.cfg.sample_rate_hz)
	ant_str  := antenna_port_name(ctx.cfg.antenna_port)

	// Radiometric theoretical sub-noise processing gain for 2.4 kHz SSB voice: 5 * log10(B * T)
	bt_gain_db := 5.0 * math.log10(max(1.0, 2400.0 * ctx.cfg.integration_sec))

	fmt.sbprintf(&sb,
		"RF CONTACT DETECTOR | %s | Src: %s | %.2f MSPS %d-bit %s | %d-Thr | [h]=Help\n",
		mode_str, ctx.device_desc, ctx.cfg.sample_rate_hz / 1e6, bits, ant_str, max(1, ctx.worker_threads),
	)
	fm_notch_str := "ON" if ctx.fm_notch_on else "OFF"
	fmt.sbprintf(&sb,
		"Span: %.3f-%.3f MHz | RBW: %.1f Hz | Floor: %.1f dBm | Integ: %.0fs (M=%.0f, +%.1fdB) | Ref:%.0fs | NB:%s | FM-Notch:%s(%s)\n",
		ctx.cfg.start_freq_hz / 1e6,
		ctx.cfg.stop_freq_hz / 1e6,
		ctx.se.bin_hz,
		ctx.se.noise_floor_dbm,
		ctx.cfg.integration_sec,
		ctx.se.eff_averages,
		bt_gain_db,
		ctx.cfg.refresh_sec,
		nb_str,
		fm_notch_str,
		fm_notch_mode_name(ctx.cfg.fm_notch_mode),
	)

	audio_state := "MUTE"
	if !ctx.audio_active {
		audio_state = "NO-DEV"
	} else if !ctx.cfg.audio_muted {
		audio_state = fmt.tprintf("VOL %d%%", int(math.round(ctx.cfg.audio_volume * 100.0)))
	}
	tile_str := ""
	if ctx.tile_total > 1 {
		lk := "LOCK" if ctx.tile_locked else "HOP"
		tile_str = fmt.tprintf(" | Tile %d/%d(%s)", ctx.tile_index + 1, ctx.tile_total, lk)
	}
	flt := app_cfg_active_filter(ctx.cfg)
	flt_str := fmt.tprintf("ON(%s)", format_custom_filter_short(flt)) if flt.enabled else "OFF"
	peak_dbm := ctx.adc_peak_dbfs + ctx.se.dbm_offset_db
	hdr_db   := max(0.0, -ctx.adc_peak_dbfs)
	fmt.sbprintf(&sb,
		"Gain: %s LNA=%d GR=%ddB Pk=%.1fdBm(Hdr %.0fdB) Ovl=%d | Aud: %s %s(%s) NR=%s | Filt:%s | Log:%s%s\n",
		gain_str,
		ctx.cfg.lna_state,
		ctx.cfg.if_gr_db,
		peak_dbm,
		hdr_db,
		ctx.overload_count,
		audio_state,
		demod_mode_name(ctx.cfg.demod_mode),
		demod_mode_name(ctx.active_demod),
		nr_level_name(ctx.cfg.nr_level),
		flt_str,
		log_str,
		tile_str,
	)

	// -----------------------------------------------------------------------
	// 1b. Prominent Tuned Frequency, CB Channel, Final Audio BPF, Recorders & RDS
	// -----------------------------------------------------------------------
	ui_render_tuned_banner(&sb, ctx)

	// Live Tuned RF Filter Passband Limits [freq_start .. freq_end] + Visual Edge-Adjustment & Zoom Controls
	eff_rx_hz := ctx.tuned_freq_hz + ctx.clarifier_hz
	rf_lo_hz, rf_hi_hz, rf_is_cust := active_rf_filter_bounds(flt, ctx.active_demod)
	rf_st := "ON " if rf_is_cust else "DEF"
	rf_rel_s: string
	if math.abs(rf_lo_hz) >= 10_000.0 || math.abs(rf_hi_hz) >= 10_000.0 {
		rf_rel_s = fmt.tprintf("%+.1f..%+.1fkHz", rf_lo_hz / 1000.0, rf_hi_hz / 1000.0)
	} else {
		rf_rel_s = fmt.tprintf("%+.0f..%+.0fHz", rf_lo_hz, rf_hi_hz)
	}
	z_fac := max(1.0, ctx.cfg.spectrum_zoom)
	fmt.sbprintf(&sb,
		"RF-Filt:%s [%s] (%.4f..%.4f MHz | BW %s) | 7/8 Start </>, J/K(&/*) End </>, 9 On/Off, ! Zoom:%.0fx\n",
		rf_st, rf_rel_s,
		(eff_rx_hz + rf_lo_hz) / 1e6, (eff_rx_hz + rf_hi_hz) / 1e6,
		format_bw_short(max(50.0, rf_hi_hz - rf_lo_hz)), z_fac,
	)

	// Final Audio Bandpass limits [freq_start .. freq_end Hz] + IQ/Audio Circular RAM Ring Status
	abpf_st := "ON" if ctx.cfg.audio_bpf_enabled else "OFF"
	iq_rec_s: string
	if ctx.replay_active {
		iq_rec_s = fmt.tprintf("REPLAY(%s)", ctx.replay_name)
	} else if ctx.iq_ring_active {
		iq_rec_s = fmt.tprintf("IQ-%dGB(%.0fs/%.0fs)", ctx.iq_ring_gb, ctx.iq_ring_rec_s, ctx.iq_ring_max_s)
	} else {
		iq_rec_s = "IQ-Ring:OFF"
	}
	aud_max_m := int(ctx.aud_ring_max_s) / 60
	aud_max_s := int(ctx.aud_ring_max_s) % 60
	aud_rec_s := fmt.tprintf("WAV-1GB:ON(%.0fs/max %dm%02ds)", ctx.aud_ring_rec_s, aud_max_m, aud_max_s) if ctx.aud_ring_active else fmt.tprintf("WAV-1GB:OFF(max %dm%02ds)", aud_max_m, aud_max_s)
	fmt.sbprintf(&sb,
		"AudBPF:%s [%.0f..%.0f Hz] (4/5 Lo, $/%% Hi, 6 On/Off) | Rec: %s | %s\n",
		abpf_st, ctx.cfg.audio_bpf_start_hz, ctx.cfg.audio_bpf_end_hz, iq_rec_s, aud_rec_s,
	)
	if len(ctx.rds_banner) > 0 {
		fmt.sbprintf(&sb, "%s\n", ctx.rds_banner)
	}
	if ctx.active_mem_slot > 0 {
		fmt.sbprintf(&sb, "MEM #%05d (%d saved): %s -- %s\n", ctx.active_mem_slot, ctx.mem_count, ctx.active_mem_name, ctx.active_mem_desc)
	}

	// -----------------------------------------------------------------------
	// 2. Braille Power Spectrum Diagram (dBm + noise floor + tuned cursor)
	// -----------------------------------------------------------------------
	view_lo, view_hi := ui_current_view_bounds(ctx)
	ui_render_power_spectrum(&sb, ctx, view_lo, view_hi, plot_w, spec_rows)

	// -----------------------------------------------------------------------
	// 3. Braille Waterfall Diagram (9-level Calibrated dBm + Sub-Noise)
	// -----------------------------------------------------------------------
	ui_render_waterfall(&sb, ctx, view_lo, view_hi, plot_w, wf_rows)

	// -----------------------------------------------------------------------
	// 4. Portugal CB 40-Channel Compact Activity Strip (in CB Mode or when tuned in CB)
	// -----------------------------------------------------------------------
	if (ctx.cfg.mode == .CB_Portugal || cb_portugal_find_channel(ctx.tuned_freq_hz) > 0) && ctx.cb_metrics != nil {
		ui_render_cb_strip(&sb, ctx.cb_metrics, ctx.tuned_freq_hz, w)
	}

	// -----------------------------------------------------------------------
	// 5. Interactive Signal List Table (Sorted by Freq / Power-SNR / Mod)
	// -----------------------------------------------------------------------
	ui_render_signal_table(&sb, ctx, w, list_rows)

	// -----------------------------------------------------------------------
	// 6. Selected Signal Archaeological Dossier & Key Legend
	// -----------------------------------------------------------------------
	ui_render_selected_dossier(&sb, ctx, w)

	seek_tag := " | SEEK<<" if ctx.seek_dir < 0 else (" | SEEK>>" if ctx.seek_dir > 0 else "")
	if len(ctx.status_msg) > 0 || len(seek_tag) > 0 {
		fmt.sbprintf(&sb, "Status: %s%s\n", ctx.status_msg, seek_tag)
	}
	strings.write_string(&sb,
		"Keys: [h]Help [( / )]Seek [M/P/:]Mem [R]Reset [i/o]Sq [1/2/3/0]Clar [4/5/$/%/6]BPF [7/8 J/K 9]RF-Filt [!]Zoom [F]Filt [S]Rate [A]Ant [q]Quit\n",
	)
	// Dedicated bottom-most line: Real-Time CW Morse Code Decoded Text when signal is CW!
	if ctx.show_morse {
		avail_c := max(20, w - 34)
		tail := ctx.morse_text
		if len(tail) > avail_c {
			tail = tail[len(tail) - avail_c:]
		}
		fmt.sbprintf(&sb, "CW MORSE (%.0f WPM) [z=Clr]: %s [%s]\n", ctx.morse_wpm, tail, ctx.morse_sym)
	}

	_, _ = os.write_string(os.stdout, strings.to_string(sb))
}

// Computes the visible frequency bounds [view_lo, view_hi] Hz applying optional centered Spectrum Zoom around Tuned.
compute_spectrum_view_bounds :: proc(cfg: ^App_Config, center_hz, fs_hz, tuned_hz, clar_hz: f64) -> (f64, f64) {
	base_lo, base_hi: f64
	if cfg.mode == .CB_Portugal {
		base_lo = CB_PORTUGAL_START_HZ
		base_hi = CB_PORTUGAL_STOP_HZ
	} else {
		half_clean := 0.45 * fs_hz
		base_lo = math.max(cfg.start_freq_hz, center_hz - half_clean)
		base_hi = math.min(cfg.stop_freq_hz,  center_hz + half_clean)
		if base_hi <= base_lo + 1000.0 {
			base_lo = center_hz - half_clean
			base_hi = center_hz + half_clean
		}
	}

	zoom := math.clamp(cfg.spectrum_zoom, 1.0, 64.0)
	if zoom <= 1.01 {
		return base_lo, base_hi
	}
	full_span := max(12_000.0, base_hi - base_lo)
	z_span := math.clamp(full_span / zoom, 12_000.0, full_span)
	eff_rx := math.clamp(tuned_hz + clar_hz, base_lo, base_hi)
	z_lo := eff_rx - 0.5 * z_span
	z_hi := eff_rx + 0.5 * z_span
	if z_lo < base_lo {
		z_lo = base_lo
		z_hi = min(base_hi, z_lo + z_span)
	} else if z_hi > base_hi {
		z_hi = base_hi
		z_lo = max(base_lo, z_hi - z_span)
	}
	return z_lo, z_hi
}

// Computes the visible frequency bounds [view_lo, view_hi] Hz for spectrum and waterfall plots.
ui_current_view_bounds :: proc(ctx: ^UI_Context) -> (f64, f64) {
	return compute_spectrum_view_bounds(
		ctx.cfg, ctx.se.center_freq_hz, ctx.se.sample_rate_hz,
		ctx.tuned_freq_hz, ctx.clarifier_hz,
	)
}

// Right-align helper so numeric columns always pad cleanly with SPACES (never leading zeros).
pad_right :: proc(s: string, width: int) -> string {
	if len(s) >= width {
		return s
	}
	b := make([]u8, width, context.temp_allocator)
	pad := width - len(s)
	for i in 0 ..< pad { b[i] = ' ' }
	copy(b[pad:], s)
	return string(b)
}

// Prominent live Tuned Channel, Signal Strength at Tuned Frequency, and Audio Level Meter bar.
ui_render_tuned_banner :: proc(sb: ^strings.Builder, ctx: ^UI_Context) {
	se := ctx.se
	ch_desc := "Manual Freq"
	cb_ch := cb_portugal_find_channel(ctx.tuned_freq_hz)
	if cb_ch > 0 {
		if info, ok := cb_portugal_channel_info(cb_ch); ok {
			off_hz := ctx.tuned_freq_hz - info.freq_hz
			if math.abs(off_hz) < 100.0 {
				ch_desc = fmt.tprintf("CB CH%02d (%s)", info.number, info.tag)
			} else {
				ch_desc = fmt.tprintf("CB CH%02d (%+.1fkHz %s)", info.number, off_hz / 1000.0, info.tag)
			}
		}
	}

	// Measure live signal intensity in calibrated -dBm inside active RF filter bandwidth around eff_rx_hz
	tuned_pwr_dbm := se.noise_floor_dbm
	tuned_snr_db := -30.0
	tuned_z := 0.0
	eff_rx_m := ctx.tuned_freq_hz + ctx.clarifier_hz
	flt := app_cfg_active_filter(ctx.cfg)
	m_lo, m_hi, _ := active_rf_filter_bounds(flt, ctx.active_demod)
	f_meas_lo := eff_rx_m + math.clamp(m_lo, -120_000.0, 120_000.0)
	f_meas_hi := eff_rx_m + math.clamp(m_hi, -120_000.0, 120_000.0)
	if f_meas_hi - f_meas_lo < max(300.0, 2.0 * se.bin_hz) {
		mid_m := 0.5 * (f_meas_lo + f_meas_hi)
		h_min := max(150.0, se.bin_hz)
		f_meas_lo = mid_m - h_min
		f_meas_hi = mid_m + h_min
	}
	if se.total_frames >= 2 {
		b0 := spectrum_freq_to_bin(se, f_meas_lo)
		b1 := spectrum_freq_to_bin(se, f_meas_hi)
		if b0 >= 1 && b1 < se.fft_size - 1 && b1 > b0 {
			sp := 0.0
			sn := 0.0
			for b in b0 ..< b1 {
				sp += se.psd_avg[b]
				sn += se.noise_floor[b]
				if se.matched_z[b] > tuned_z { tuned_z = se.matched_z[b] }
			}
			enbw := max(1.0, se.win.enbw_bins)
			tuned_pwr_dbm = power_to_db(sp / enbw) + se.dbm_offset_db
			ex := (sp - sn) / max(1e-20, sn)
			tuned_snr_db = power_to_db(max(ex, 1e-6))
		}
	}

	// 8-bar ASCII audio RMS meter (-48 dB .. -4 dB)
	aud_bars: [8]u8
	lvl := int(math.clamp(math.round((ctx.audio_rms_dbfs + 48.0) / 5.5), 0.0, 8.0))
	if ctx.cfg.audio_muted || !ctx.audio_active { lvl = 0 }
	for i in 0 ..< 8 {
		aud_bars[i] = '#' if i < lvl else '.'
	}
	eff_rx_hz := ctx.tuned_freq_hz + ctx.clarifier_hz
	clar_str := fmt.tprintf("Clar:%+.0fHz(%.0f)", ctx.clarifier_hz, ctx.cfg.clarifier_step_hz)
	sq_str := "Sq:OFF"
	if ctx.cfg.squelch_enabled {
		sq_st := "OPEN" if ctx.squelch_open else "SHUT"
		sq_str = fmt.tprintf("Sq:%.0fdBm(%s)", ctx.cfg.squelch_dbm, sq_st)
	}

	fmt.sbprintf(sb,
		"TUNED: %.6f MHz | %-19s | %s | AtTune:%+.1fdBm(%+.1fdB) | %s | Aud:[%s]\n",
		eff_rx_hz / 1e6,
		ch_desc,
		clar_str,
		tuned_pwr_dbm,
		tuned_snr_db,
		sq_str,
		string(aud_bars[:]),
	)
}

// Renders the 2x4 sub-pixel Braille Power Spectrum in -dBm with noise floor, tuned cursor & custom filter span.
ui_render_power_spectrum :: proc(
	sb      : ^strings.Builder,
	ctx     : ^UI_Context,
	view_lo : f64,
	view_hi : f64,
	plot_w  : int,
	rows    : int,
) {
	se := ctx.se
	px_w := plot_w * 2
	px_h := rows * 4

	// Auto-scale Y-axis tightly around the calibrated dBm noise floor so sub-noise bumps are visible!
	dbm_off  := se.dbm_offset_db
	floor_db := se.noise_floor_dbm
	y_min_db := math.floor((floor_db - 6.0) / 5.0) * 5.0
	peak_db := floor_db + 25.0

	col_pwr := make([]f64, px_w)
	defer delete(col_pwr)
	col_nf := make([]f64, px_w)
	defer delete(col_nf)

	span := max(1.0, view_hi - view_lo)
	for x in 0 ..< px_w {
		f0 := view_lo + span * f64(x) / f64(px_w)
		f1 := view_lo + span * f64(x + 1) / f64(px_w)
		b0 := math.clamp(spectrum_freq_to_bin(se, f0), 0, se.fft_size - 1)
		b1 := math.clamp(spectrum_freq_to_bin(se, f1), b0 + 1, se.fft_size)
		p_max := 1e-20
		nf_avg := 0.0
		for b in b0 ..< b1 {
			if se.psd_avg[b] > p_max { p_max = se.psd_avg[b] }
			nf_avg += se.noise_floor[b]
		}
		nf_avg /= f64(max(1, b1 - b0))
		pdb := power_to_db(p_max) + dbm_off
		col_pwr[x] = pdb
		col_nf[x] = power_to_db(nf_avg) + dbm_off
		if pdb > peak_db { peak_db = pdb }
	}

	y_max_db := math.ceil((peak_db + 3.0) / 5.0) * 5.0
	if y_max_db < y_min_db + 25.0 { y_max_db = y_min_db + 25.0 }
	y_span := y_max_db - y_min_db

	bc := braille_init(plot_w, rows)
	defer braille_destroy(&bc)

	// Draw dotted noise-floor baseline (every 3rd horizontal pixel)
	for x := 0; x < px_w; x += 3 {
		ny := int(math.round((y_max_db - col_nf[x]) / y_span * f64(px_h - 1)))
		braille_set_px(&bc, x, math.clamp(ny, 0, px_h - 1))
	}

	// Draw continuous integrated power spectrum curve + vertical fill for peaks above floor
	prev_py := -1
	for x in 0 ..< px_w {
		py := math.clamp(int(math.round((y_max_db - col_pwr[x]) / y_span * f64(px_h - 1))), 0, px_h - 1)
		ny := math.clamp(int(math.round((y_max_db - col_nf[x]) / y_span * f64(px_h - 1))), 0, px_h - 1)
		braille_set_px(&bc, x, py)
		if prev_py >= 0 {
			lo_y := min(prev_py, py)
			hi_y := max(prev_py, py)
			for yy in lo_y ..= hi_y {
				braille_set_px(&bc, x, yy)
			}
		}
		// Fill dots down to noise floor whenever signal rises above baseline
		if py < ny {
			for yy in py ..= ny {
				braille_set_px(&bc, x, yy)
			}
		}
		prev_py = py
	}

	// Draw crisp RF FILTER BANDWIDTH WINDOW [freq_start .. freq_end] + TOP BRACKET ROOF + INSIDE VERTICAL DOTTED LINE
	// directly inside the Braille Power Spectrum across ALL zoom levels (1x, 4x, 16x, 64x)!
	//   - Solid continuous vertical walls at freq_start (left) & freq_end (right), each with a 1-px
	//     outer contrast gutter so walls remain razor-sharp even cutting through filled signal skirts!
	//   - Solid horizontal top roof connecting freq_start .. freq_end at py=0
	//   - Crisp 2-pixel alternating vertical dotted TUNED cursor (even py ON, odd py OFF — contrast-carved!)
	//     so it appears cleanly on EVERY row both in empty sky AND straight through solid filled signal peaks!
	//   - Cell-collision prevention guarantees [left wall], [dotted center], and [right wall] NEVER fuse
	//     into the same 2-px Braille cell even on 1x unzoomed wide spans or narrow USB/LSB/CW filters!
	eff_rx_hz := ctx.tuned_freq_hz + ctx.clarifier_hz
	flt := app_cfg_active_filter(ctx.cfg)
	rf_lo_hz, rf_hi_hz, rf_is_cust := active_rf_filter_bounds(flt, ctx.active_demod)
	f_lo_abs := eff_rx_hz + rf_lo_hz
	f_hi_abs := eff_rx_hz + rf_hi_hz

	tune_in_view := eff_rx_hz >= view_lo && eff_rx_hz <= view_hi
	tune_px := -1
	tune_col := -1
	if tune_in_view {
		tune_px = math.clamp(int(math.round((eff_rx_hz - view_lo) / span * f64(px_w - 1))), 0, px_w - 1)
		tune_col = tune_px / 2
	}

	lo_in_view := f_lo_abs >= view_lo && f_lo_abs <= view_hi
	hi_in_view := f_hi_abs >= view_lo && f_hi_abs <= view_hi
	px_lo := int(math.floor((f_lo_abs - view_lo) / span * f64(px_w - 1)))
	px_hi := int(math.ceil((f_hi_abs  - view_lo) / span * f64(px_w - 1)))

	// Resolve exact character-cell-safe sub-pixel positions (wl, wr) so neither wall ever collides
	// inside tune_col's 2-px cell (or with each other on ultra-narrow filters at 1x zoom!).
	wl := px_lo
	wr := px_hi
	if tune_col >= 0 {
		t_cell_lo := tune_col * 2
		t_cell_hi := t_cell_lo + 1
		if rf_lo_hz < 0.0 && rf_hi_hz > 0.0 {
			// Straddling filter (WBFM, AM, NBFM, CW, asymmetric -lo..+hi): walls stay strictly outside tune_col!
			if lo_in_view && wl >= t_cell_lo && tune_col > 0 {
				wl = t_cell_lo - 1 // Right sub-pixel of cell (tune_col - 1)
			}
			if hi_in_view && wr <= t_cell_hi && tune_col + 1 < plot_w {
				wr = t_cell_hi + 1 // Left sub-pixel of cell (tune_col + 1)
			}
		} else if rf_lo_hz >= 0.0 {
			// Upper sideband (USB: 0 <= rf_lo < rf_hi): both walls lie strictly right of tune_col!
			if lo_in_view && wl <= t_cell_hi && tune_col + 1 < plot_w {
				wl = t_cell_hi + 1
			}
			if hi_in_view && wr < wl + 2 && wl + 2 < px_w {
				wr = min(px_w - 1, (wl / 2 + 1) * 2)
			}
		} else {
			// Lower sideband (LSB: rf_lo < rf_hi <= 0): both walls lie strictly left of tune_col!
			if hi_in_view && wr >= t_cell_lo && tune_col > 0 {
				wr = t_cell_lo - 1
			}
			if lo_in_view && wl > wr - 2 && wr >= 2 {
				wl = max(0, (wr / 2 - 1) * 2 + 1)
			}
		}
	}

	// 1. Draw solid horizontal top passband roof at py=0 connecting [wl .. wr]
	if wr >= 0 && wl < px_w {
		roof_lo := math.clamp(wl, 0, px_w - 1)
		roof_hi := math.clamp(wr, 0, px_w - 1)
		for rx in roof_lo ..= roof_hi {
			braille_set_px(&bc, rx, 0)
		}
	}

	// 2. Draw crisp SOLID LEFT & RIGHT filter walls (with 1-px outer contrast gutter cutting through skirts!)
	wl_px := -1
	wr_px := -1
	if lo_in_view {
		wl_px = math.clamp(wl, 0, px_w - 1)
		gutter_l := wl_px - 1
		clear_gl := (gutter_l >= 0 && gutter_l != tune_px && (!hi_in_view || gutter_l != math.clamp(wr, 0, px_w - 1)))
		for py in 0 ..< px_h {
			if clear_gl { braille_clear_px(&bc, gutter_l, py) }
			braille_set_px(&bc, wl_px, py)
		}
	}
	if hi_in_view {
		wr_px = math.clamp(wr, 0, px_w - 1)
		gutter_r := wr_px + 1
		clear_gr := (gutter_r < px_w && gutter_r != tune_px && (!lo_in_view || gutter_r != wl_px))
		for py in 0 ..< px_h {
			if clear_gr { braille_clear_px(&bc, gutter_r, py) }
			braille_set_px(&bc, wr_px, py)
		}
	}

	// 3. Draw crisp INSIDE VERTICAL DOTTED TUNED LINE LAST with full-cell contrast carving:
	//    - At tune_px: even py ON, odd py OFF ('⠅' / '⠨')
	//    - At partner sub-pixel (tune_px ~ 1): clear py >= 1 (preserving py=0 roof!) so the inside
	//      vertical dotted line cuts unmistakably through solid filled '⣿⣿' peaks ('⣿⣿⠅⣿⣿') at ALL zooms!
	if tune_px >= 0 {
		partner_px := tune_px ~ 1
		for py in 0 ..< px_h {
			if py >= 1 {
				braille_clear_px(&bc, partner_px, py)
			}
			if (py & 1) == 0 {
				braille_set_px(&bc, tune_px, py)
			} else {
				braille_clear_px(&bc, tune_px, py)
			}
		}
	}

	z_fac := max(1.0, ctx.cfg.spectrum_zoom)
	fmt.sbprintf(sb,
		"--- POWER SPECTRUM (dBm | walls=Filter[Start..End], dotted=Tune/Floor | Zoom:%.0fx) [%.4f .. %.4f MHz] ---\n",
		z_fac, view_lo / 1e6, view_hi / 1e6,
	)
	for r in 0 ..< rows {
		row_db := y_max_db - (f64(r) + 0.5) / f64(rows) * y_span
		db_lbl := pad_right(fmt.tprintf("%+.0f", row_db), 5)
		fmt.sbprintf(sb, "%s dBm|", db_lbl)
		for c in 0 ..< plot_w {
			strings.write_rune(sb, rune(0x2800 + int(bc.cells[r * plot_w + c])))
		}
		strings.write_byte(sb, '\n')
	}

	// Signal + Tuned-Position + Active Filter Passband [===T===] marker strip directly under spectrum:
	//   Uses EXACT Braille wall columns (wl_px/2, tune_col, wr_px/2) for 100% column-locked alignment!
	//   '[' = freq_start wall ('<' if off-screen left), ']' = freq_end wall ('>' if off-screen right),
	//   '=' = active RF passband, 'T' = Tuned center, '*' = selected, '^' = above-noise, 'v' = sub-noise
	markers := make([]u8, plot_w)
	defer delete(markers)
	for i in 0 ..< plot_w { markers[i] = '-' }

	for i in 0 ..< ctx.tr.track_count {
		tk := &ctx.tr.tracks[i]
		if !tk.valid { continue }
		if tk.f_center_hz < view_lo || tk.f_center_hz > view_hi { continue }
		col := math.clamp(int(math.round((tk.f_center_hz - view_lo) / span * f64(plot_w - 1))), 0, plot_w - 1)
		if tk.id == ctx.tr.selected_id {
			markers[col] = '*'
		} else if markers[col] != '*' {
			markers[col] = 'v' if tk.features.snr_db < 0.0 else '^'
		}
	}
	if wr >= 0 && wl < px_w {
		c_lo := (wl_px / 2) if wl_px >= 0 else 0
		c_hi := (wr_px / 2) if wr_px >= 0 else (plot_w - 1)
		if c_hi < c_lo { c_hi = c_lo }
		for cc in c_lo ..= c_hi {
			if markers[cc] == '-' { markers[cc] = '=' }
		}
		if lo_in_view {
			markers[c_lo] = '['
		} else if f_lo_abs < view_lo {
			markers[0] = '<'
		}
		if hi_in_view {
			markers[c_hi] = ']'
		} else if f_hi_abs > view_hi {
			markers[plot_w - 1] = '>'
		}
	}
	if tune_col >= 0 && tune_col < plot_w {
		markers[tune_col] = 'T'
	}
	strings.write_string(sb, "Tune/Sig |")
	strings.write_bytes(sb, markers)
	strings.write_byte(sb, '\n')

	// Explicit inline pointer label showing exact tuned channel, MHz, and active RF Filter [Start..End] beneath 'T'!
	if tune_col >= 0 && tune_col < plot_w {
		ptr_line := make([]u8, plot_w)
		defer delete(ptr_line)
		for i in 0 ..< plot_w { ptr_line[i] = ' ' }
		cb_ch := cb_portugal_find_channel(eff_rx_hz)
		st_tag := "ON" if rf_is_cust else "DEF"
		flt_rng := fmt.tprintf("%+.1f..%+.1fk", rf_lo_hz / 1000.0, rf_hi_hz / 1000.0) if (math.abs(rf_lo_hz) >= 10_000.0 || math.abs(rf_hi_hz) >= 10_000.0) else fmt.tprintf("%+.0f..%+.0fHz", rf_lo_hz, rf_hi_hz)
		tag_s: string
		if cb_ch > 0 {
			tag_s = fmt.tprintf("^CH%02d %.4fMHz [%s:%s]", cb_ch, eff_rx_hz / 1e6, st_tag, flt_rng)
		} else {
			tag_s = fmt.tprintf("^%.4fMHz [%s:%s]", eff_rx_hz / 1e6, st_tag, flt_rng)
		}
		start_x := tune_col
		if start_x + len(tag_s) > plot_w {
			start_x = max(0, plot_w - len(tag_s))
		}
		for k in 0 ..< len(tag_s) {
			if start_x + k < plot_w { ptr_line[start_x + k] = tag_s[k] }
		}
		strings.write_string(sb, "TunedCh  |")
		strings.write_bytes(sb, ptr_line)
		strings.write_byte(sb, '\n')
	}

	// Frequency axis labels
	axis := make([]u8, plot_w)
	defer delete(axis)
	for i in 0 ..< plot_w { axis[i] = ' ' }
	n_ticks := max(4, plot_w / 18)
	for t in 0 ..= n_ticks {
		frac := f64(t) / f64(n_ticks)
		freq_mhz := (view_lo + span * frac) / 1e6
		lbl := fmt.tprintf("%.3f", freq_mhz)
		pos := int(math.round(frac * f64(plot_w - len(lbl))))
		pos = math.clamp(pos, 0, max(0, plot_w - len(lbl)))
		for k in 0 ..< len(lbl) {
			if pos + k < plot_w { axis[pos + k] = lbl[k] }
		}
	}
	strings.write_string(sb, "MHz      |")
	strings.write_bytes(sb, axis)
	strings.write_byte(sb, '\n')
}

// Renders the 9-level calibrated -dBm + sub-noise Braille Waterfall with visible Scale legend.
ui_render_waterfall :: proc(
	sb      : ^strings.Builder,
	ctx     : ^UI_Context,
	view_lo : f64,
	view_hi : f64,
	plot_w  : int,
	rows    : int,
) {
	se := ctx.se
	floor_db := se.noise_floor_dbm

	// Auto-range peak dBm across all currently visible waterfall rows so the 9 Braille
	// levels span the FULL live dynamic range [floor_db .. peak_db] without clipping!
	peak_db := floor_db + 18.0
	vis_rows := min(rows, se.wf_count)
	for r in 0 ..< vis_rows {
		idx := (se.wf_head - 1 - r + MAX_WATERFALL_ROWS) % MAX_WATERFALL_ROWS
		wf_row := &se.wf_rows[idx]
		for c in 0 ..< wf_row.cols {
			if wf_row.power_db[c] > peak_db {
				peak_db = wf_row.power_db[c]
			}
		}
	}
	peak_db = math.ceil(peak_db / 2.0) * 2.0
	if peak_db < floor_db + 18.0 { peak_db = floor_db + 18.0 }

	ramp := BRAILLE_RAMP_9
	if ctx.cfg.waterfall_mode == .Excess_ZScore {
		// Hybrid Archaeological dBm Waterfall:
		//   Level 0     : Quiet noise floor
		//   Levels 1..2 : Sub-noise signals statistically confirmed below 0 dB SNR (Z >= 3.8)!
		//   Levels 3..8 : Full above-floor dynamic range [floor+1.5 dB .. peak_db] mapped linearly in dBm!
		db_lo := floor_db + 1.5
		db_span := max(6.0, peak_db - db_lo)
		d3 := db_lo
		d4 := db_lo + db_span * (1.0 / 5.0)
		d5 := db_lo + db_span * (2.0 / 5.0)
		d6 := db_lo + db_span * (3.0 / 5.0)
		d7 := db_lo + db_span * (4.0 / 5.0)
		d8 := peak_db

		fmt.sbprintf(sb, "--- BRAILLE WATERFALL [SUB-NOISE + FULL dBm SCALE] (newest top, step=%.0fs) ---\n", ctx.cfg.refresh_sec)
		fmt.sbprintf(sb,
			"Scale    |%rNoise(%.0fdBm) %rSub(<-6dB) %rSub(-6..0dB) %r%.0f %r%.0f %r%.0f %r%.0f %r%.0f %r%.0fdBm\n",
			ramp[0], floor_db,
			ramp[1], ramp[2],
			ramp[3], d3,
			ramp[4], d4,
			ramp[5], d5,
			ramp[6], d6,
			ramp[7], d7,
			ramp[8], d8,
		)

		for r in 0 ..< rows {
			age_s := f64(r) * ctx.cfg.refresh_sec
			age_lbl := pad_right(fmt.tprintf("-%.0fs", age_s), 8)
			fmt.sbprintf(sb, "%s |", age_lbl)

			if r < se.wf_count {
				idx := (se.wf_head - 1 - r + MAX_WATERFALL_ROWS) % MAX_WATERFALL_ROWS
				wf_row := &se.wf_rows[idx]
				src_c := max(1, wf_row.cols)
				row_span := max(1.0, wf_row.span_hz)
				row_lo := wf_row.center_hz - 0.5 * row_span
				v_span := max(1.0, view_hi - view_lo)

				for c in 0 ..< plot_w {
					f0 := view_lo + v_span * f64(c) / f64(plot_w)
					f1 := view_lo + v_span * f64(c + 1) / f64(plot_w)
					u0 := (f0 - row_lo) / row_span
					u1 := (f1 - row_lo) / row_span
					if u1 <= 0.0 || u0 >= 1.0 {
						strings.write_rune(sb, ramp[0])
						continue
					}
					i0 := math.clamp(int(math.floor(u0 * f64(src_c))), 0, src_c - 1)
					i1 := math.clamp(int(math.ceil(u1 * f64(src_c))), i0 + 1, src_c)
					col_p := -200.0
					col_z := -10.0
					col_snr := -30.0
					for k in i0 ..< i1 {
						if wf_row.power_db[k] > col_p { col_p = wf_row.power_db[k] }
						if wf_row.excess_z[k] > col_z {
							col_z = wf_row.excess_z[k]
							col_snr = wf_row.snr_db[k]
						}
					}
					lvl := wf_hybrid_level9(col_p, col_z, col_snr, db_lo, peak_db)
					strings.write_rune(sb, braille_level9_rune(lvl))
				}
			} else {
				for _ in 0 ..< plot_w {
					strings.write_rune(sb, ramp[0])
				}
			}
			strings.write_byte(sb, '\n')
		}
	} else {
		// Pure Linear Full-Range dBm Waterfall across [floor_db .. peak_db]
		db_span := max(8.0, peak_db - floor_db)
		fmt.sbprintf(sb, "--- BRAILLE WATERFALL [LINEAR FULL dBm RANGE] (newest top, step=%.0fs) ---\n", ctx.cfg.refresh_sec)
		fmt.sbprintf(sb,
			"Scale    |%r%.0f %r%.0f %r%.0f %r%.0f %r%.0f %r%.0f %r%.0f %r%.0f %r%.0fdBm\n",
			ramp[0], floor_db,
			ramp[1], floor_db + db_span * (1.0 / 8.0),
			ramp[2], floor_db + db_span * (2.0 / 8.0),
			ramp[3], floor_db + db_span * (3.0 / 8.0),
			ramp[4], floor_db + db_span * (4.0 / 8.0),
			ramp[5], floor_db + db_span * (5.0 / 8.0),
			ramp[6], floor_db + db_span * (6.0 / 8.0),
			ramp[7], floor_db + db_span * (7.0 / 8.0),
			ramp[8], peak_db,
		)

		for r in 0 ..< rows {
			age_s := f64(r) * ctx.cfg.refresh_sec
			age_lbl := pad_right(fmt.tprintf("-%.0fs", age_s), 8)
			fmt.sbprintf(sb, "%s |", age_lbl)

			if r < se.wf_count {
				idx := (se.wf_head - 1 - r + MAX_WATERFALL_ROWS) % MAX_WATERFALL_ROWS
				wf_row := &se.wf_rows[idx]
				src_c := max(1, wf_row.cols)
				row_span := max(1.0, wf_row.span_hz)
				row_lo := wf_row.center_hz - 0.5 * row_span
				v_span := max(1.0, view_hi - view_lo)

				for c in 0 ..< plot_w {
					f0 := view_lo + v_span * f64(c) / f64(plot_w)
					f1 := view_lo + v_span * f64(c + 1) / f64(plot_w)
					u0 := (f0 - row_lo) / row_span
					u1 := (f1 - row_lo) / row_span
					if u1 <= 0.0 || u0 >= 1.0 {
						strings.write_rune(sb, ramp[0])
						continue
					}
					i0 := math.clamp(int(math.floor(u0 * f64(src_c))), 0, src_c - 1)
					i1 := math.clamp(int(math.ceil(u1 * f64(src_c))), i0 + 1, src_c)
					col_p := -200.0
					for k in i0 ..< i1 {
						if wf_row.power_db[k] > col_p { col_p = wf_row.power_db[k] }
					}
					norm := math.clamp((col_p - floor_db) / db_span, 0.0, 1.0)
					lvl := int(math.round(norm * 8.0))
					strings.write_rune(sb, braille_level9_rune(lvl))
				}
			} else {
				for _ in 0 ..< plot_w {
					strings.write_rune(sb, ramp[0])
				}
			}
			strings.write_byte(sb, '\n')
		}
	}
	_ = view_lo
	_ = view_hi
}

// Hybrid 9-level waterfall mapper:
//   - Confirmed signals above noise floor (power_db >= db_lo with Z >= 3.0 or +4.5 dB peak)
//     map linearly onto levels 3..8 across the full live range [db_lo .. peak_db] so
//     strong/medium/weak stations stay visually distinct without clipping!
//   - Sub-noise signals below db_lo with statistical Z >= 3.8 light up clearly as levels 1..2!
//   - Unconfirmed early-frame random noise speckles stay clean 0 ('⠀').
wf_hybrid_level9 :: #force_inline proc(power_db, excess_z, snr_db, db_lo, peak_db: f64) -> int {
	if power_db >= db_lo && (excess_z >= 3.0 || power_db >= db_lo + 3.0) {
		frac := math.clamp((power_db - db_lo) / max(6.0, peak_db - db_lo), 0.0, 1.0)
		return 3 + int(math.round(frac * 5.0)) // 3..8 spanning full above-floor dB range!
	}
	if excess_z >= 3.8 {
		if snr_db >= -6.0 || excess_z >= 7.5 {
			return 2 // Sub-noise (-6 .. 0 dB SNR)
		}
		return 1     // Deep sub-noise (< -6 dB SNR)
	}
	return 0         // Quiet noise floor
}

// Renders the compact 40-channel Portugal CB activity overview strip highlighting tuned/above/sub-noise channels.
ui_render_cb_strip :: proc(sb: ^strings.Builder, metrics: ^[CB_NUM_CHANNELS]CB_Channel_Metrics, tuned_freq_hz: f64, width: int) {
	_ = width
	tuned_ch := cb_portugal_find_channel(tuned_freq_hz)
	strings.write_string(sb, "CB-PT 40CH ([xx]=Tuned *=Above :=SubNoise): ")
	sub_cnt := 0
	abv_cnt := 0
	for i in 0 ..< CB_NUM_CHANNELS {
		m := metrics[i]
		if m.above_noise { abv_cnt += 1 } else if m.sub_noise { sub_cnt += 1 }

		if m.channel == tuned_ch {
			mark := '*' if m.above_noise else (':' if m.sub_noise else '.')
			fmt.sbprintf(sb, "[%02d%c]", m.channel, mark)
		} else if m.above_noise {
			fmt.sbprintf(sb, "%02d*", m.channel)
		} else if m.sub_noise {
			fmt.sbprintf(sb, "%02d:", m.channel)
		} else if (i % 5) == 0 {
			fmt.sbprintf(sb, "%02d.", m.channel)
		} else {
			strings.write_byte(sb, '.')
		}
	}
	fmt.sbprintf(sb, " [Above:%d Sub:%d]\n", abv_cnt, sub_cnt)
}

// Renders the scrollable, sortable detected signal table with -dBm power, SNR, Z-score, and ON/OFF timeline.
ui_render_signal_table :: proc(sb: ^strings.Builder, ctx: ^UI_Context, width: int, max_rows: int) {
	tr := ctx.tr
	order: [MAX_SIGNALS]int
	cnt := tracker_get_sorted_indices(tr, ctx.cfg.sort_mode, order[:])

	fmt.sbprintf(sb,
		"--- DETECTED SIGNALS (%d total | Sort: %s | *=Selected, v=SubNoise SNR<0dB) ---\n",
		cnt, sort_mode_name(ctx.cfg.sort_mode),
	)

	// Decide timeline width dynamically based on Full HD vs 4K terminal width
	tl_w := math.clamp(width - 105, 12, TIMELINE_SLOTS)
	fmt.sbprintf(sb,
		"SEL ID   CH   MOD(CONF)     F_START  .. F_STOP (MHz)   BW(Hz) PWR(dBm) SNR(dB) Z(sig) ST  DUTY  ON/OFF TIMELINE\n",
	)

	if cnt == 0 {
		strings.write_string(sb, "  (Integrating spectrum... no signals above Z-threshold yet)\n")
		return
	}

	// Find selected position to keep scroll window centered on user cursor
	sel_pos := 0
	for p in 0 ..< cnt {
		if tr.tracks[order[p]].id == tr.selected_id {
			sel_pos = p
			break
		}
	}
	start_p := max(0, sel_pos - max_rows / 2)
	if start_p + max_rows > cnt {
		start_p = max(0, cnt - max_rows)
	}
	end_p := min(cnt, start_p + max_rows)

	tl_buf: [TIMELINE_SLOTS]u8
	for p in start_p ..< end_p {
		tk := &tr.tracks[order[p]]
		f := &tk.features
		sel_mark := ">>>" if tk.id == tr.selected_id else (" v " if f.snr_db < 0.0 else "   ")
		ch_str := "--  "
		if tk.cb_channel > 0 {
			ch_str = fmt.tprintf("CH%02d", tk.cb_channel)
		}
		st_str := "ON " if tk.is_on else "OFF"
		tl_str := tracker_format_timeline(tk, tl_buf[:], tl_w)

		id_s   := pad_right(fmt.tprintf("#%d", tk.id), 3)
		conf_s := pad_right(fmt.tprintf("%.0f%%", tk.confidence), 3)
		f0_s   := pad_right(fmt.tprintf("%.5f", tk.f_start_hz / 1e6), 9)
		f1_s   := pad_right(fmt.tprintf("%.5f", tk.f_stop_hz / 1e6), 9)
		bw_s   := pad_right(fmt.tprintf("%.0f", tk.bw_hz), 6)
		pwr_s  := pad_right(fmt.tprintf("%+.1f", f.band_power_dbm), 7)
		snr_s  := pad_right(fmt.tprintf("%+.1f", f.snr_db), 6)
		z_s    := pad_right(fmt.tprintf("%.1f", f.z_score), 6)
		duty_s := pad_right(fmt.tprintf("%.0f%%", f.duty_cycle_pct), 4)

		fmt.sbprintf(sb,
			"%s %s %4s %-9s(%s) %s..%s %s %s %s %s %s %s [%s]\n",
			sel_mark,
			id_s,
			ch_str,
			modulation_name(tk.mod),
			conf_s,
			f0_s,
			f1_s,
			bw_s,
			pwr_s,
			snr_s,
			z_s,
			st_str,
			duty_s,
			tl_str,
		)
	}
}

// Renders the detailed multi-line archaeological dossier for the currently selected signal track.
ui_render_selected_dossier :: proc(sb: ^strings.Builder, ctx: ^UI_Context, width: int) {
	_ = width
	tk := tracker_find_selected(ctx.tr)
	strings.write_string(sb, "--- SELECTED SIGNAL ARCHAEOLOGICAL DOSSIER ---\n")
	if tk == nil {
		strings.write_string(sb, "  No signal selected. Tune manually with < / > or wait for detection.\n")
		return
	}
	f := &tk.features
	now_ms := now_unix_ms()
	cur_dur := max(i64(0), now_ms - tk.last_change_ms)
	ch_note := ""
	if tk.cb_channel > 0 {
		if info, ok := cb_portugal_channel_info(tk.cb_channel); ok {
			ch_note = fmt.tprintf(" [PT-CB CH%02d %s]", info.number, info.tag)
		}
	}
	deep_tag := "DEEP-24kS/s+1.46Hz-QRSS" if f.has_deep_iq else "WIDEBAND-SPEC"
	fmt.sbprintf(sb,
		"  #%02d %s (%.0f%%)%s | Center: %.6f MHz [%.6f..%.6f MHz] BW=%.0f Hz | %s | %s\n",
		tk.id, modulation_name(tk.mod), tk.confidence, ch_note,
		tk.f_center_hz / 1e6, tk.f_start_hz / 1e6, tk.f_stop_hz / 1e6, tk.bw_hz,
		deep_tag, tk.reason,
	)

	feat_buf: [200]u8
	feat_s := format_feature_summary(f, feat_buf[:])
	extra_dig := ""
	if tk.mod == .CW_Morse && f.cw_est_wpm > 0.0 {
		extra_dig = fmt.tprintf(" WPM=%.0f", f.cw_est_wpm)
	} else if tk.mod == .RTTY && f.twin_peak_sep_hz > 0.0 {
		extra_dig = fmt.tprintf(" Shift=%.0fHz", f.twin_peak_sep_hz)
	} else if f.pitch_f0_hz > 0.0 {
		extra_dig = fmt.tprintf(" VocalF0=%.0fHz", f.pitch_f0_hz)
	}
	fmt.sbprintf(sb, "  Stats: %s%s\n", feat_s, extra_dig)

	st_str := "ON" if tk.is_on else "OFF"
	fmt.sbprintf(sb,
		"  Timing: State=%s for %dms | LastBurst=%dms LastPause=%dms | Transitions=%d | Duty=%.1f%% | Pwr=%+.1fdBm SNR=%+.1fdB (Z=%.1f sigma)\n",
		st_str, cur_dur, tk.last_burst_ms, tk.last_pause_ms, tk.transition_count,
		f.duty_cycle_pct, f.band_power_dbm, f.snr_db, f.z_score,
	)
}
