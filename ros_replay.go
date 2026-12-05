// SPDX-License-Identifier: GPL-2.0
//
// This file is part of cake-autorate-ros, a fork of cake-autorate-go
// (https://github.com/megglos/cake-autorate-go), itself a Go rewrite of
// cake-autorate (https://github.com/lynxthecat/cake-autorate).
// Licensed under GPL-2.0

package main

import (
	"bufio"
	"compress/gzip"
	"encoding/json"
	"flag"
	"fmt"
	"io"
	"os"
	"path/filepath"
	"sort"
	"strconv"
	"strings"
	"time"
)

// runReplay is the command "replay": it sends the inputs of a recording of
// the RouterOS mode to a new Core for each mode, and prints how the limit
// would change (writes, mean limit).
//
// The comparison is counterfactual: the pings and the throughput in the
// recording come from the real limit. Thus it shows the number of writes
// and the direction of the decisions of each mode, not the delay that each
// mode would give.
func runReplay(args []string) int {
	fs := flag.NewFlagSet("replay", flag.ContinueOnError)
	modes := fs.String("modes", "latency,balanced,bandwidth", "comma-separated link modes; \"config\" is the mode of the config")
	var configs stringList
	fs.Var(&configs, "config", "use this config (links and routeros) instead of the config in the recording; repeat for variants")
	thrs := fs.String("thr", "", "comma-separated owd_delta_delay_thr_ms variants (both directions), e.g. 30,40,50")
	minLoads := fs.String("minload", "", "comma-separated routeros.down_min_load_pct variants, e.g. 0,30,50")
	recovers := fs.String("recover", "", "comma-separated routeros.base_recover_interval_s variants (0: off), e.g. 0,45,90")
	idleBases := fs.String("idlebase", "", "comma-separated routeros.idle_restore_base variants (0 or 1), e.g. 0,1")
	aboveHolds := fs.String("abovehold", "", "comma-separated routeros.above_base_hold_s variants (0: off), e.g. 0,45,90")
	minHighs := fs.String("minhigh", "", "comma-separated routeros.above_base_min_high_s variants (0: off), e.g. 0,10,15,20")
	minHighGaps := fs.String("minhighgap", "", "comma-separated routeros.above_base_min_high_gap_s variants, e.g. 0,2,5")
	recoverFulls := fs.String("recoverfull", "", "comma-separated routeros.base_recover_full_after_s variants (0: off), e.g. 0,60,90,180")
	ulMinHighs := fs.String("ulminhigh", "", "comma-separated routeros.ul_above_base_min_high_s variants (0: off), e.g. 2,5")
	ulUps := fs.String("ulup", "", "comma-separated routeros.ul_up_interval_s variants, e.g. 10,20,45")
	cwindows := fs.String("cwindow", "", "comma-separated routeros.counters_window_ms variants: the throughput samples of the recording averaged over this window (recordings of v0.1.4 or older: one difference of 500 ms), e.g. 0,1000,1500,2000")
	upBlocks := fs.String("upblock", "", "comma-separated routeros.up_block_window variants (0: bufferbloat_detection_thr), e.g. 0,2,3")
	minLoadSamples := fs.String("minloadsamples", "", "comma-separated routeros.down_min_load_samples variants (1: the peak, as up to v0.1.11), e.g. 1,2,3")
	graceLoads := fs.String("graceload", "", "comma-separated routeros.down_grace_min_load_pct variants (0: high_load_thr), e.g. 0,30,40")
	downGraces := fs.String("downgrace", "", "comma-separated routeros.down_grace_s variants (0: off), e.g. 0,2,4,6")
	downMaxUls := fs.String("downmaxul", "", "comma-separated routeros.down_max_steps_ul variants (0: no limit), e.g. 0,1,2")
	downMaxs := fs.String("downmax", "", "comma-separated routeros.down_max_steps variants (0: no limit), e.g. 0,1,2,3")
	replMins := fs.String("replmin", "", "comma-separated routeros.reflector_replace_min_interval_s variants (0: off), e.g. 0,30")
	fs.Usage = func() {
		fmt.Fprintf(fs.Output(), "usage: %s replay [-modes M1,M2] [-config FILE]... [-thr T1,T2] [-minload P1,P2] [-minloadsamples N1,N2] [-recover S1,S2] [-idlebase 0,1] [-abovehold S1,S2] [-minhigh S1,S2] [-minhighgap S1,S2] [-recoverfull S1,S2] [-ulminhigh S1,S2] [-ulup S1,S2] [-cwindow MS1,MS2] [-downgrace S1,S2] [-graceload P1,P2] [-upblock N1,N2] [-downmax N1,N2] [-downmaxul N1,N2] [-replmin S1,S2] RECORDING.jsonl[.gz]...\n", os.Args[0])
		fs.PrintDefaults()
	}
	if err := fs.Parse(args); err != nil {
		return 2
	}
	if fs.NArg() == 0 {
		fs.Usage()
		return 2
	}
	modeList := strings.Split(*modes, ",")
	for _, m := range modeList {
		if m == "config" {
			continue
		}
		if _, err := parseLinkMode(m); err != nil {
			fmt.Fprintf(os.Stderr, "error: %v\n", err)
			return 2
		}
	}
	// The variants: each config × each value of each flag × mode. A flag
	// without values keeps the key of the config.
	type dim struct {
		flag, label string
		vals        *string
		set         func(*replayVariant, float64)
		check       func(float64) bool
	}
	dims := []dim{
		{"thr", "thr", thrs, func(v *replayVariant, x float64) { v.thrMs = x }, nil},
		{"minload", "ml", minLoads, func(v *replayVariant, x float64) { v.minLoadPct = x }, nil},
		{"minloadsamples", "mls", minLoadSamples, func(v *replayVariant, x float64) { v.minLoadSamples = x }, func(x float64) bool { return x >= 1 && x == float64(int(x)) }},
		{"recover", "rec", recovers, func(v *replayVariant, x float64) { v.recoverS = x }, nil},
		{"idlebase", "idle", idleBases, func(v *replayVariant, x float64) { v.idleBase = x }, func(x float64) bool { return x == 0 || x == 1 }},
		{"abovehold", "ah", aboveHolds, func(v *replayVariant, x float64) { v.aboveHoldS = x }, nil},
		{"minhigh", "mh", minHighs, func(v *replayVariant, x float64) { v.minHighS = x }, nil},
		{"minhighgap", "mg", minHighGaps, func(v *replayVariant, x float64) { v.minHighGapS = x }, nil},
		{"recoverfull", "rf", recoverFulls, func(v *replayVariant, x float64) { v.recoverFullS = x }, nil},
		{"ulminhigh", "umh", ulMinHighs, func(v *replayVariant, x float64) { v.ulMinHighS = x }, nil},
		{"ulup", "uup", ulUps, func(v *replayVariant, x float64) { v.ulUpS = x }, nil},
		{"downmax", "dm", downMaxs, func(v *replayVariant, x float64) { v.downMax = x }, func(x float64) bool { return x == float64(int(x)) }},
		{"cwindow", "cw", cwindows, func(v *replayVariant, x float64) { v.cwindowMs = x }, nil},
		{"downgrace", "dg", downGraces, func(v *replayVariant, x float64) { v.downGraceS = x }, nil},
		{"graceload", "gl", graceLoads, func(v *replayVariant, x float64) { v.graceLoad = x }, func(x float64) bool { return x <= 100 }},
		{"upblock", "ub", upBlocks, func(v *replayVariant, x float64) { v.upBlock = x }, func(x float64) bool { return x == float64(int(x)) }},
		{"downmaxul", "dmu", downMaxUls, func(v *replayVariant, x float64) { v.downMaxUl = x }, func(x float64) bool { return x == float64(int(x)) }},
		{"replmin", "rm", replMins, func(v *replayVariant, x float64) { v.replMinS = x }, nil},
	}

	type base struct {
		label string
		cfg   *Config // nil: the config of the recording
	}
	bases := []base{{"", nil}}
	if len(configs) > 0 {
		bases = nil
		for _, path := range configs {
			c, err := LoadConfig(path)
			if err != nil {
				fmt.Fprintf(os.Stderr, "error: %v\n", err)
				return 1
			}
			bases = append(bases, base{strings.TrimSuffix(filepath.Base(path), filepath.Ext(path)), c})
		}
	}
	type partial struct {
		v     replayVariant
		parts []string // the label of the config, then the flags
	}
	var ps []partial
	for _, b := range bases {
		ps = append(ps, partial{v: newReplayVariant(b.cfg), parts: []string{b.label}})
	}
	for _, d := range dims {
		vals, err := parseFloats(*d.vals)
		if err == nil && d.check != nil && slicesAny(vals, func(x float64) bool { return !d.check(x) }) {
			err = fmt.Errorf("bad value")
		}
		if err != nil {
			fmt.Fprintf(os.Stderr, "error: -%s: %v\n", d.flag, err)
			return 2
		}
		if len(vals) == 0 {
			continue
		}
		var next []partial
		for _, p := range ps {
			for _, x := range vals {
				q := partial{v: p.v, parts: append(append([]string(nil), p.parts...), fmt.Sprintf("%s%g", d.label, x))}
				d.set(&q.v, x)
				next = append(next, q)
			}
		}
		ps = next
	}
	var variants []replayVariant
	for _, p := range ps {
		for _, m := range modeList {
			v := p.v
			v.mode = m
			parts := []string{m}
			if p.parts[0] != "" {
				parts = append([]string{p.parts[0]}, parts...)
			}
			v.label = strings.Join(append(parts, p.parts[1:]...), " ")
			variants = append(variants, v)
		}
	}

	code := 0
	for _, path := range fs.Args() {
		fmt.Printf("%s\n", path)
		fmt.Printf("  %-40s %6s %7s %5s %5s %5s %5s %5s %5s %5s %5s %5s %5s %5s %5s %8s %8s %7s %7s\n",
			"variant", "hours", "writes", "w/h", "down", "up", "rec", "rfull", "idle", "held", "ahold", "mhold", "ubw", "blk", "repl", "mean dl", "mean ul", "dl min", "dl max")
		rec, err := replayROSRecorded(path)
		if err != nil {
			fmt.Fprintf(os.Stderr, "error: %s: %v\n", path, err)
			code = 1
			continue
		}
		rec.print("recorded")
		for _, v := range variants {
			res, err := replayROS(path, v)
			if err != nil {
				fmt.Fprintf(os.Stderr, "error: %s: %v\n", path, err)
				code = 1
				break
			}
			res.print(v.label)
			res.printEpisodes()
		}
	}
	return code
}

type stringList []string

func (l *stringList) String() string     { return strings.Join(*l, ",") }
func (l *stringList) Set(v string) error { *l = append(*l, v); return nil }

func slicesAny(l []float64, f func(float64) bool) bool {
	for _, v := range l {
		if f(v) {
			return true
		}
	}
	return false
}

func parseFloats(s string) ([]float64, error) {
	if s == "" {
		return nil, nil
	}
	var out []float64
	for _, f := range strings.Split(s, ",") {
		v, err := strconv.ParseFloat(strings.TrimSpace(f), 64)
		if err != nil || v < 0 {
			return nil, fmt.Errorf("bad value %q", f)
		}
		out = append(out, v)
	}
	return out, nil
}

// replayVariant is a config variant of a replay.
type replayVariant struct {
	label          string
	base           *Config // nil: the config of the recording
	thrMs          float64 // owd_delta_delay_thr_ms, -1: unchanged
	minLoadPct     float64 // routeros.down_min_load_pct, -1: unchanged
	minLoadSamples float64 // routeros.down_min_load_samples, -1: unchanged
	recoverS       float64 // routeros.base_recover_interval_s, -1: unchanged
	idleBase       float64 // routeros.idle_restore_base (0, 1), -1: unchanged
	aboveHoldS     float64 // routeros.above_base_hold_s, -1: unchanged
	minHighS       float64 // routeros.above_base_min_high_s, -1: unchanged
	minHighGapS    float64 // routeros.above_base_min_high_gap_s, -1: unchanged
	recoverFullS   float64 // routeros.base_recover_full_after_s, -1: unchanged
	replMinS       float64 // routeros.reflector_replace_min_interval_s, -1: unchanged
	downMax        float64 // routeros.down_max_steps, -1: unchanged
	downMaxUl      float64 // routeros.down_max_steps_ul, -1: unchanged
	downGraceS     float64 // routeros.down_grace_s, -1: unchanged
	graceLoad      float64 // routeros.down_grace_min_load_pct, -1: unchanged
	upBlock        float64 // routeros.up_block_window, -1: unchanged
	cwindowMs      float64 // average the throughput samples over this window (ms), -1: no
	ulMinHighS     float64 // routeros.ul_above_base_min_high_s, -1: unchanged
	ulUpS          float64 // routeros.ul_up_interval_s, -1: unchanged
	mode           string  // "config": the mode of the config
}

// newReplayVariant returns a variant that changes nothing.
func newReplayVariant(base *Config) replayVariant {
	return replayVariant{base: base, thrMs: -1, minLoadPct: -1, minLoadSamples: -1, recoverS: -1, idleBase: -1,
		aboveHoldS: -1, minHighS: -1, minHighGapS: -1, recoverFullS: -1, replMinS: -1, downMax: -1, downMaxUl: -1, downGraceS: -1, graceLoad: -1, cwindowMs: -1, upBlock: -1, ulMinHighS: -1, ulUpS: -1, mode: "config"}
}

// config returns a copy of cfg with the changes of the variant.
func (v replayVariant) config(header *Config) (*Config, error) {
	src := v.base
	if src == nil {
		src = header
	}
	if src == nil || src.RouterOS == nil || len(src.Links) != 1 {
		return nil, fmt.Errorf("the config has no routeros section or not one link (use -config)")
	}
	cfg := *src
	cfg.Links = append([]LinkConfig(nil), src.Links...)
	ros := *src.RouterOS
	cfg.RouterOS = &ros
	link := &cfg.Links[0]
	if v.mode != "config" {
		m := v.mode
		link.Mode = &m
	}
	if v.thrMs >= 0 {
		link.Download.OWDDeltaDelayThrMs = v.thrMs
		link.Upload.OWDDeltaDelayThrMs = v.thrMs
	}
	if v.minLoadPct >= 0 {
		ros.DownMinLoadPct = v.minLoadPct
		if ros.DownLoadWindowS == 0 {
			ros.DownLoadWindowS = 5
		}
	}
	if v.minLoadSamples >= 0 {
		n := int(v.minLoadSamples)
		ros.DownMinLoadSamples = &n
	}
	if v.recoverS >= 0 {
		r := v.recoverS
		ros.BaseRecoverIntervalS = &r
	}
	if v.idleBase >= 0 {
		b := v.idleBase == 1
		ros.IdleRestoreBase = &b
	}
	if v.aboveHoldS >= 0 {
		h := v.aboveHoldS
		ros.AboveBaseHoldS = &h
	}
	if v.minHighS >= 0 {
		h := v.minHighS
		ros.AboveBaseMinHighS = &h
	}
	if v.minHighGapS >= 0 {
		g := v.minHighGapS
		ros.AboveBaseMinHighGapS = &g
	}
	if v.recoverFullS >= 0 {
		f := v.recoverFullS
		ros.BaseRecoverFullAfterS = &f
	}
	if v.ulMinHighS >= 0 {
		h := v.ulMinHighS
		ros.UlAboveBaseMinHighS = &h
	}
	if v.ulUpS >= 0 {
		u := v.ulUpS
		ros.UlUpIntervalS = &u
	}
	if v.downMax >= 0 {
		ros.DownMaxSteps = int(v.downMax)
	}
	if v.upBlock >= 0 {
		n := int(v.upBlock)
		ros.UpBlockWindow = &n
	}
	if v.downGraceS >= 0 {
		ros.DownGraceS = v.downGraceS
	}
	if v.graceLoad >= 0 {
		x := v.graceLoad
		ros.DownGraceMinLoadPct = &x
	}
	if v.downMaxUl >= 0 {
		n := int(v.downMaxUl)
		ros.DownMaxStepsUl = &n
	}
	if v.replMinS >= 0 {
		m := v.replMinS
		ros.ReflectorReplaceMinIntervalS = &m
	}
	return &cfg, nil
}

// replayStats are the results of a replay.
type replayStats struct {
	hours          float64
	writes, failed int
	down, up, held int
	recover, idle  int
	aboveHeld      int // decay episodes above the base rate held by above_base_hold_s
	minHighHeld    int // high load episodes held by above_base_min_high_s
	recoverFull    int // writes to the base rate by base_recover_full_after_s
	replaced       int // replacements of reflectors (recorded: reflector resets)
	// blocked: episodes of high load without a step above the base rate,
	// by direction and cause (ros_stats.go). Not in the recorded line.
	blocked     [2][rosBlockCauses]int
	haveBlocked bool
	cuts        [2]rosCuts   // the decreases on bufferbloat
	graceHeld   int          // decreases held by down_grace_s (events)
	heldSamples int          // of held: by down_min_load_samples
	upWinHeld   int          // steps up held by up_block_window
	spikes      [2]rosSpikes // the samples over rosSpikeLoad
	// episodes are the lengths of the high load of each direction (DL,
	// UL): with above_base_min_high_gap_s (gap) and with each low sample
	// as a break (strict).
	episodes         [2]replayEpisodes
	episodeGap       time.Duration
	sumDl, sumUl     float64 // kbps × seconds, while the limit is known
	knownS           float64
	minDl, maxDl     int
	lastT            int64
	lastDl, lastUl   int
	lastKnownApplied bool
}

func (s *replayStats) advance(t int64) {
	if s.lastKnownApplied && t > s.lastT {
		dt := float64(t-s.lastT) / 1e6
		s.sumDl += float64(s.lastDl) * dt
		s.sumUl += float64(s.lastUl) * dt
		s.knownS += dt
	}
	s.lastT = t
}

func (s *replayStats) observe(dl, ul int) {
	s.lastDl, s.lastUl = dl, ul
	s.lastKnownApplied = dl > 0
	if dl > 0 {
		if s.minDl == 0 || dl < s.minDl {
			s.minDl = dl
		}
		if dl > s.maxDl {
			s.maxDl = dl
		}
	}
}

func (s *replayStats) print(name string) {
	mean := func(sum float64) string {
		if s.knownS == 0 {
			return "-"
		}
		return fmt.Sprintf("%.0f", sum/s.knownS/1000) + "M"
	}
	wph := 0.0
	if s.hours > 0 {
		wph = float64(s.writes) / s.hours
	}
	writes := fmt.Sprint(s.writes)
	if s.failed > 0 {
		writes += fmt.Sprintf("(-%d)", s.failed)
	}
	blk := "-"
	if s.haveBlocked {
		n := 0
		for i := range s.blocked {
			for _, v := range s.blocked[i] {
				n += v
			}
		}
		blk = fmt.Sprint(n)
	}
	ubw := "-"
	if s.haveBlocked {
		ubw = fmt.Sprint(s.upWinHeld)
	}
	fmt.Printf("  %-40s %6.2f %7s %5.0f %5d %5d %5d %5d %5d %5d %5d %5d %5s %5s %5d %8s %8s %6dM %6dM\n",
		name, s.hours, writes, wph, s.down, s.up, s.recover, s.recoverFull, s.idle, s.held, s.aboveHeld, s.minHighHeld, ubw, blk, s.replaced,
		mean(s.sumDl), mean(s.sumUl), s.minDl/1000, s.maxDl/1000)
}

// replayEvent has the fields of all event types.
type replayEvent struct {
	T           int64     `json:"t"`
	Type        string    `json:"type"`
	Link        string    `json:"link"`
	Reflector   string    `json:"reflector"`
	RTTUs       int64     `json:"rtt_us"`
	Timeout     bool      `json:"timeout"`
	DlOWDUs     *int64    `json:"dl_owd_us"`
	UlOWDUs     *int64    `json:"ul_owd_us"`
	ReflectorUs int64     `json:"reflector_us"`
	DlKbps      float64   `json:"dl_kbps"`
	UlKbps      float64   `json:"ul_kbps"`
	Dir         Direction `json:"dir"`
	RateKbps    int       `json:"rate_kbps"`
	Paused      bool      `json:"paused"`
	On          bool      `json:"on"`
	Mode        LinkMode  `json:"mode"`
	Open        bool      `json:"open"`
	Reset       bool      `json:"reset"`
	OK          bool      `json:"ok"`
}

// readReplay opens a recording and calls fn for each event after the
// header.
func readReplay(path string, fn func(header *recHeaderEvent, start time.Time, ev *replayEvent) error) error {
	f, err := os.Open(path)
	if err != nil {
		return err
	}
	defer f.Close()
	var r io.Reader = f
	if strings.HasSuffix(path, ".gz") {
		gz, err := gzip.NewReader(f)
		if err != nil {
			return err
		}
		defer gz.Close()
		r = gz
	}
	sc := bufio.NewScanner(r)
	sc.Buffer(make([]byte, 1024*1024), 16*1024*1024)
	if !sc.Scan() {
		return fmt.Errorf("empty recording")
	}
	var header recHeaderEvent
	if err := json.Unmarshal(sc.Bytes(), &header); err != nil {
		return fmt.Errorf("header: %w", err)
	}
	start, err := time.Parse(time.RFC3339Nano, header.Start)
	if err != nil {
		return fmt.Errorf("header: %w", err)
	}
	for sc.Scan() {
		var ev replayEvent
		if err := json.Unmarshal(sc.Bytes(), &ev); err != nil {
			// A recording that stopped in a power cut can end with a
			// partial line.
			break
		}
		if err := fn(&header, start, &ev); err != nil {
			return err
		}
	}
	// An unexpected EOF of a gzip member: the end of a damaged file.
	if err := sc.Err(); err != nil && err != io.ErrUnexpectedEOF {
		return err
	}
	return nil
}

// replayROSRecorded returns the statistics of the real writes in a
// recording.
func replayROSRecorded(path string) (*replayStats, error) {
	st := &replayStats{}
	var first, last int64 = -1, 0
	err := readReplay(path, func(_ *recHeaderEvent, _ time.Time, ev *replayEvent) error {
		if first < 0 {
			first = ev.T
		}
		last = ev.T
		st.advance(ev.T)
		switch ev.Type {
		case recROSSync:
			if ev.DlKbps > 0 {
				st.observe(int(ev.DlKbps), int(ev.UlKbps))
			}
		case recReflectorReset:
			st.replaced++
		case recROSWrite:
			st.writes++
			if !ev.OK {
				st.failed++
				break
			}
			if int(ev.DlKbps) < st.lastDl || int(ev.UlKbps) < st.lastUl {
				st.down++
			} else {
				st.up++
			}
			st.observe(int(ev.DlKbps), int(ev.UlKbps))
		}
		return nil
	})
	if first >= 0 {
		st.hours = float64(last-first) / 3.6e9
	}
	return st, err
}

// replayActor is the actuator of a replay: each write succeeds.
type replayActor struct{}

func (replayActor) SetRate(Direction, int) {}
func (replayActor) StartPingers()          {}
func (replayActor) StopPingers()           {}
func (replayActor) InvalidateShaper()      {}
func (replayActor) SetLimit(int, int) bool { return true }

// replayROS replays a recording with a mode ("config": the mode of the
// config).
func replayROS(path string, v replayVariant) (*replayStats, error) {
	st := &replayStats{haveBlocked: true}
	var core *Core
	var linkName string
	var refl *replayReflectors
	// cwin averages the throughput samples (-cwindow): the samples are
	// integrated into counters (kbit), then as in rosLink.run.
	var cwin *rosCounterWindow
	var cumDl, cumUl float64
	var cumT time.Time
	var first, last int64 = -1, 0
	logger := NewDiscardLogger()
	defer logger.Close()

	err := readReplay(path, func(header *recHeaderEvent, start time.Time, ev *replayEvent) error {
		if core == nil {
			cfg, err := v.config(header.Config)
			if err != nil {
				return err
			}
			link := cfg.Links[0]
			lcfg := cfg.ForLink(&link)
			linkName = header.Config.Links[0].Name
			core = NewCore(&link, lcfg, cfg.RouterOS.MTUDl, cfg.RouterOS.MTUUl, replayActor{}, logger)
			core.EnableROS(cfg.RouterOS)
			refl = newReplayReflectors(cfg, lcfg)
			if v.cwindowMs >= 0 {
				cwin = &rosCounterWindow{window: time.Duration(v.cwindowMs * float64(time.Millisecond))}
			}
		}
		if ev.Link != "" && ev.Link != linkName {
			return nil
		}
		if first < 0 {
			first = ev.T
		}
		last = ev.T
		st.advance(ev.T)
		ts := start.Add(time.Duration(ev.T) * time.Microsecond)
		before := core.ros.writes
		beforeFailed := core.ros.failed
		beforeDown, beforeUp, beforeHeld := core.ros.downWrites, core.ros.upWrites, core.ros.held
		beforeRec, beforeIdle := core.ros.recoverWrites, core.ros.idleWrites
		beforeAbove := core.ros.aboveHeld
		beforeMinHigh, beforeFull := core.ros.minHighHeld, core.ros.recoverFullWrites
		switch ev.Type {
		case recStart:
			core.Start(ts)
		case recPing:
			p := PingResult{
				Reflector: ev.Reflector,
				RTT:       time.Duration(ev.RTTUs) * time.Microsecond,
				Timestamp: ts,
				Timeout:   ev.Timeout,
			}
			if ev.DlOWDUs != nil && ev.UlOWDUs != nil {
				p.OWD = true
				p.DlOWD = time.Duration(*ev.DlOWDUs) * time.Microsecond
				p.UlOWD = time.Duration(*ev.UlOWDUs) * time.Microsecond
				p.ReflectorTime = time.Duration(ev.ReflectorUs) * time.Microsecond
			}
			core.HandlePing(p)
			refl.ping(ev.Reflector, ev.Timeout, ts)
		case recRate:
			dl, ul := ev.DlKbps, ev.UlKbps
			if cwin != nil {
				// A sample is the rate since the last sample.
				if !cumT.IsZero() && ts.After(cumT) {
					el := ts.Sub(cumT).Seconds()
					cumDl += dl * el
					cumUl += ul * el
				} else {
					cwin.reset()
				}
				cumT = ts
				if d, u, ok := cwin.add(ts, cumDl, cumUl); ok {
					dl, ul = d, u
				}
			}
			core.HandleRate(RateStats{DlRateKbps: dl, UlRateKbps: ul, Timestamp: ts})
			for _, dir := range Directions() {
				st.episodes[dirIdx(dir)].add(ts, core.getDirState(dir).loadPercent >= core.cfg.HighLoadThr, core.ros.minHighGap)
			}
			st.episodeGap = core.ros.minHighGap
		case recReflectorReset:
			core.ResetReflector(ev.Reflector, ts)
		case recPause:
			core.SetPaused(ev.Dir, ev.Paused)
		case recMode:
			if v.mode == "config" {
				core.SetMode(ev.Mode)
			}
		case recROSSync:
			// A limit from another program (or after the gate): the
			// replay takes it over only at the start and at the gate.
			// Other limits came from the real writes.
			dl, ul := int(ev.DlKbps), int(ev.UlKbps)
			if !ev.Reset && core.ros.known && ev.Open && core.ros.open {
				dl, ul = 0, 0
			}
			core.ROSSync(ev.Open, dl, ul, ev.Reset, ts)
		}
		st.writes += core.ros.writes - before
		st.failed += core.ros.failed - beforeFailed
		st.down += core.ros.downWrites - beforeDown
		st.up += core.ros.upWrites - beforeUp
		st.held += core.ros.held - beforeHeld
		st.recover += core.ros.recoverWrites - beforeRec
		st.idle += core.ros.idleWrites - beforeIdle
		st.aboveHeld += core.ros.aboveHeld - beforeAbove
		st.minHighHeld += core.ros.minHighHeld - beforeMinHigh
		st.recoverFull += core.ros.recoverFullWrites - beforeFull
		refl.check(ts)
		st.replaced = refl.guard.replaced
		st.observe(core.ROSApplied())
		return nil
	})
	if first >= 0 {
		st.hours = float64(last-first) / 3.6e9
	}
	for i := range st.episodes {
		st.episodes[i].finish()
	}
	if core != nil {
		// The episodes that last until the end of the recording.
		for _, dir := range Directions() {
			i := dirIdx(dir)
			if h := core.ros.high[i]; !h.since.IsZero() {
				core.rosEpisodeEnd(dir, h.last.Sub(h.since))
			}
		}
		st.blocked = core.ros.blocked
		st.cuts = core.ros.cuts
		st.graceHeld = core.ros.graceHeld
		st.heldSamples = core.ros.heldSamples
		st.upWinHeld = core.ros.upWinHeld
		st.spikes = core.ros.spikes
	}
	return st, err
}

// replayEpisodeBuckets are the upper bounds of the buckets of the episode
// lengths (the last bucket has no bound).
var replayEpisodeBuckets = []time.Duration{5 * time.Second, 10 * time.Second, 15 * time.Second, 30 * time.Second}

// replayEpisodes counts the episodes of high load by length, for
// above_base_min_high_s.
type replayEpisodes struct {
	gap, strict       rosHighStreak
	gapN, strictN     [5]int
	gapMax, strictMax time.Duration
}

func bucketOf(d time.Duration) int {
	for i, b := range replayEpisodeBuckets {
		if d < b {
			return i
		}
	}
	return len(replayEpisodeBuckets)
}

func (e *replayEpisodes) add(ts time.Time, high bool, gap time.Duration) {
	if d, ended := e.gap.update(ts, high, gap); ended {
		e.gapN[bucketOf(d)]++
		e.gapMax = max(e.gapMax, d)
	}
	if d, ended := e.strict.update(ts, high, 0); ended {
		e.strictN[bucketOf(d)]++
		e.strictMax = max(e.strictMax, d)
	}
}

// finish counts the episodes that last until the end of the recording.
func (e *replayEpisodes) finish() {
	for _, x := range []struct {
		h   *rosHighStreak
		n   *[5]int
		max *time.Duration
	}{{&e.gap, &e.gapN, &e.gapMax}, {&e.strict, &e.strictN, &e.strictMax}} {
		if !x.h.since.IsZero() {
			d := x.h.last.Sub(x.h.since)
			x.n[bucketOf(d)]++
			*x.max = max(*x.max, d)
			x.h.since = time.Time{}
		}
	}
}

// printEpisodes prints the episodes of high load (against the limit of the
// variant) by length.
func (s *replayStats) printEpisodes() {
	f := func(n [5]int, mx time.Duration) string {
		total := 0
		for _, v := range n {
			total += v
		}
		return fmt.Sprintf("%4d [<5s %d, 5-10s %d, 10-15s %d, 15-30s %d, >30s %d] max %.0fs",
			total, n[0], n[1], n[2], n[3], n[4], mx.Seconds())
	}
	for i, name := range []string{"dl", "ul"} {
		e := &s.episodes[i]
		fmt.Printf("      high load %s: gap %gs %s; strict %s\n", name, s.episodeGap.Seconds(), f(e.gapN, e.gapMax), f(e.strictN, e.strictMax))
		if k := s.spikes[i]; k.n > 0 {
			fmt.Printf("      load spikes %s (> %.0f%%): %s\n", name, 100*rosSpikeLoad, k.part(k.n, k.isolated, k.max))
		}
		if i == 0 && s.heldSamples > 0 {
			fmt.Printf("      held by down_min_load_samples: %d of %d held decreases (dl+ul)\n", s.heldSamples, s.held)
		}
		if i == 0 && s.graceHeld > 0 {
			fmt.Printf("      held by down_grace_s: %d decreases (dl+ul)\n", s.graceHeld)
		}
		if k := s.cuts[i]; k.n > 0 {
			fmt.Printf("      bb cuts %s: %d, steps mean %.1f max %d, limited by down_max_steps %d\n",
				name, k.n, float64(k.steps)/float64(k.n), k.maxSteps, k.capped)
		}
		n, parts := 0, []string{}
		for c, v := range s.blocked[i] {
			if v > 0 {
				n += v
				parts = append(parts, fmt.Sprintf("%s %d", rosBlockNames[c], v))
			}
		}
		if n > 0 {
			fmt.Printf("      blocked %s: %d without a step above base [%s]\n", name, n, strings.Join(parts, ", "))
		}
	}
}

// replayReflectors simulates the replacements of the reflectors
// (ros_reflector.go) on the pings of a recording. The recording has the
// pings of the reflectors that were active then: the simulation takes the
// reflectors with a ping in the last 3 s as the active set, and after a
// replacement, the spare is the same reflector with a clean window. Thus
// it shows how often the guard would replace, not which reflectors.
type replayReflectors struct {
	guard     *rosReflectorGuard
	window    int
	thr       int
	interval  time.Duration // the health check (reflector_response_deadline_s)
	spares    bool
	win       map[string][]bool
	idx       map[string]int
	seen      map[string]time.Time
	nextCheck time.Time
}

func newReplayReflectors(cfg, lcfg *Config) *replayReflectors {
	return &replayReflectors{
		guard:    newROSReflectorGuard(cfg.RouterOS),
		window:   lcfg.ReflectorMisbehavingDetectionWindow,
		thr:      lcfg.ReflectorMisbehavingDetectionThr,
		interval: secondsDur(lcfg.ReflectorResponseDeadlineS),
		spares:   len(cfg.Links[0].Reflectors) > lcfg.PingerCount,
		win:      make(map[string][]bool),
		idx:      make(map[string]int),
		seen:     make(map[string]time.Time),
	}
}

func (r *replayReflectors) ping(refl string, timeout bool, ts time.Time) {
	w := r.win[refl]
	if w == nil {
		w = make([]bool, r.window)
		r.win[refl] = w
	}
	w[r.idx[refl]] = timeout
	r.idx[refl] = (r.idx[refl] + 1) % r.window
	r.seen[refl] = ts
}

func (r *replayReflectors) clear(refl string) {
	r.win[refl] = make([]bool, r.window)
	r.idx[refl] = 0
}

func (r *replayReflectors) check(now time.Time) {
	if now.Before(r.nextCheck) {
		return
	}
	r.nextCheck = now.Add(r.interval)
	var active []string
	for refl, t := range r.seen {
		if now.Sub(t) <= 3*time.Second {
			active = append(active, refl)
		}
	}
	if !r.spares || len(active) == 0 {
		return
	}
	sort.Strings(active)
	missed := make([]int, len(active))
	for i, refl := range active {
		for _, m := range r.win[refl] {
			if m {
				missed[i]++
			}
		}
	}
	p := r.guard.plan(missed, r.window, r.thr, now)
	if len(p.replace) == 0 {
		return
	}
	if r.guard.minInterval > 0 {
		for _, refl := range active {
			r.clear(refl)
		}
		return
	}
	for _, i := range p.replace {
		r.clear(active[i])
	}
}
