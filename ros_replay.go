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
	fs.Usage = func() {
		fmt.Fprintf(fs.Output(), "usage: %s replay [-modes M1,M2] [-config FILE]... [-thr T1,T2] [-minload P1,P2] [-recover S1,S2] [-idlebase 0,1] [-abovehold S1,S2] RECORDING.jsonl[.gz]...\n", os.Args[0])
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
	thrList, err := parseFloats(*thrs)
	if err != nil {
		fmt.Fprintf(os.Stderr, "error: -thr: %v\n", err)
		return 2
	}
	loadList, err := parseFloats(*minLoads)
	if err != nil {
		fmt.Fprintf(os.Stderr, "error: -minload: %v\n", err)
		return 2
	}

	recList, err := parseFloats(*recovers)
	if err != nil {
		fmt.Fprintf(os.Stderr, "error: -recover: %v\n", err)
		return 2
	}
	idleList, err := parseFloats(*idleBases)
	if err != nil || slicesAny(idleList, func(v float64) bool { return v != 0 && v != 1 }) {
		fmt.Fprintf(os.Stderr, "error: -idlebase: values 0 or 1\n")
		return 2
	}
	holdList, err := parseFloats(*aboveHolds)
	if err != nil {
		fmt.Fprintf(os.Stderr, "error: -abovehold: %v\n", err)
		return 2
	}

	// The variants: each config × threshold × minimum load × recovery
	// interval × idle restore × hold above the base rate × mode.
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
	if len(thrList) == 0 {
		thrList = []float64{-1}
	}
	if len(loadList) == 0 {
		loadList = []float64{-1}
	}
	if len(recList) == 0 {
		recList = []float64{-1}
	}
	if len(idleList) == 0 {
		idleList = []float64{-1}
	}
	if len(holdList) == 0 {
		holdList = []float64{-1}
	}
	var variants []replayVariant
	for _, b := range bases {
		for _, thr := range thrList {
			for _, ml := range loadList {
				for _, rs := range recList {
					for _, ib := range idleList {
						for _, ah := range holdList {
							for _, m := range modeList {
								v := replayVariant{base: b.cfg, thrMs: thr, minLoadPct: ml, recoverS: rs, idleBase: ib, aboveHoldS: ah, mode: m}
								parts := []string{m}
								if b.label != "" {
									parts = append([]string{b.label}, parts...)
								}
								if thr >= 0 {
									parts = append(parts, fmt.Sprintf("thr%g", thr))
								}
								if ml >= 0 {
									parts = append(parts, fmt.Sprintf("ml%g", ml))
								}
								if rs >= 0 {
									parts = append(parts, fmt.Sprintf("rec%g", rs))
								}
								if ib >= 0 {
									parts = append(parts, fmt.Sprintf("idle%g", ib))
								}
								if ah >= 0 {
									parts = append(parts, fmt.Sprintf("ah%g", ah))
								}
								v.label = strings.Join(parts, " ")
								variants = append(variants, v)
							}
						}
					}
				}
			}
		}
	}

	code := 0
	for _, path := range fs.Args() {
		fmt.Printf("%s\n", path)
		fmt.Printf("  %-36s %7s %7s %6s %6s %6s %6s %6s %6s %6s %9s %9s %8s %8s\n",
			"variant", "hours", "writes", "w/h", "down", "up", "rec", "idle", "held", "ahold", "mean dl", "mean ul", "dl min", "dl max")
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
	label      string
	base       *Config // nil: the config of the recording
	thrMs      float64 // owd_delta_delay_thr_ms, -1: unchanged
	minLoadPct float64 // routeros.down_min_load_pct, -1: unchanged
	recoverS   float64 // routeros.base_recover_interval_s, -1: unchanged
	idleBase   float64 // routeros.idle_restore_base (0, 1), -1: unchanged
	aboveHoldS float64 // routeros.above_base_hold_s, -1: unchanged
	mode       string  // "config": the mode of the config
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
	return &cfg, nil
}

// replayStats are the results of a replay.
type replayStats struct {
	hours            float64
	writes, failed   int
	down, up, held   int
	recover, idle    int
	aboveHeld        int     // decay episodes above the base rate held by above_base_hold_s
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
	fmt.Printf("  %-36s %7.2f %7s %6.0f %6d %6d %6d %6d %6d %6d %9s %9s %7dM %7dM\n",
		name, s.hours, writes, wph, s.down, s.up, s.recover, s.idle, s.held, s.aboveHeld, mean(s.sumDl), mean(s.sumUl), s.minDl/1000, s.maxDl/1000)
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
	st := &replayStats{}
	var core *Core
	var linkName string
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
		case recRate:
			core.HandleRate(RateStats{DlRateKbps: ev.DlKbps, UlRateKbps: ev.UlKbps, Timestamp: ts})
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
		st.observe(core.ROSApplied())
		return nil
	})
	if first >= 0 {
		st.hours = float64(last-first) / 3.6e9
	}
	return st, err
}
