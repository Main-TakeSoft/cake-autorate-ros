// SPDX-License-Identifier: GPL-2.0

package main

import (
	"bytes"
	"strings"
	"testing"
	"time"
)

// highLoad sends throughput samples each 500 ms in [from, to) at dl kbps
// (high load against the limit), the upload at low load.
func highLoad(c *Core, t0 time.Time, from, to time.Duration, dl float64) {
	for d := from; d < to; d += 500 * time.Millisecond {
		c.HandleRate(RateStats{DlRateKbps: dl, UlRateKbps: 1000, Timestamp: t0.Add(d)})
	}
}

// newBaseCore: the limit at the base rate 200000/30000, R one step above it
// (the algorithm wants up), the up interval passed.
func newBaseCore(t *testing.T) (*Core, *limitActuator, time.Time, *bytes.Buffer) {
	t.Helper()
	c, act, t0 := newROSTestCore(t)
	var buf bytes.Buffer
	logger, _ := newLogger(false, "", 0, &buf)
	t.Cleanup(func() { logger.Close() })
	c.logger = logger
	c.ROSSync(true, 200000, 30000, false, t0)
	c.dl.shaperRateKbps = 240000
	return c, act, t0, &buf
}

// (a) The first step above the base rate waits above_base_min_high_s (15 s)
// of high load; the next step waits only up_interval_s.
func TestROS_MinHigh_FirstStepWaits(t *testing.T) {
	c, act, t0, buf := newBaseCore(t)
	highLoad(c, t0, 46*time.Second, 61*time.Second, 190000)
	if len(act.writes) != 0 {
		t.Fatalf("writes %v before 15 s high load", act.writes)
	}
	if c.ros.minHighHeld != 1 {
		t.Fatalf("minHighHeld = %d, want 1", c.ros.minHighHeld)
	}
	if !strings.Contains(buf.String(), "[dl] up held: high load 0s of above_base_min_high_s 15s") {
		t.Fatalf("log:\n%s", buf.String())
	}
	highLoad(c, t0, 61*time.Second, 62*time.Second, 190000)
	if len(act.writes) != 1 || act.writes[0] != [2]int{220000, 30000} {
		t.Fatalf("writes %v, want [[220000 30000]] after 15 s high load", act.writes)
	}
	if d := c.ros.lastChange[0].Sub(t0); d != 61*time.Second {
		t.Fatalf("step at %v, want 61 s", d)
	}
	// Above the base rate: the next step after up_interval_s (45 s).
	c.dl.shaperRateKbps = 260000
	highLoad(c, t0, 62*time.Second, 107*time.Second, 210000)
	if len(act.writes) != 2 || act.writes[1] != [2]int{240000, 30000} {
		t.Fatalf("writes %v, want second [240000 30000]", act.writes)
	}
	if d := c.ros.lastChange[0].Sub(t0); d != 106*time.Second {
		t.Fatalf("second step at %v, want 106 s (up_interval_s)", d)
	}
	if c.ros.minHighHeld != 1 {
		t.Fatalf("minHighHeld = %d, want 1", c.ros.minHighHeld)
	}
}

// (b) With above_base_min_high_gap_s 0, a sample below high_load_thr
// starts the time again.
func TestROS_MinHigh_BreakResets(t *testing.T) {
	c, act, t0, _ := newBaseCore(t)
	c.ros.minHighGap = 0
	highLoad(c, t0, 46*time.Second, 55*time.Second, 190000)
	highLoad(c, t0, 55*time.Second, 55500*time.Millisecond, 50000)
	highLoad(c, t0, 55500*time.Millisecond, 70*time.Second, 190000)
	if len(act.writes) != 0 {
		t.Fatalf("writes %v less than 15 s after the break", act.writes)
	}
	if c.ros.minHighHeld != 2 {
		t.Fatalf("minHighHeld = %d, want 2 (two episodes)", c.ros.minHighHeld)
	}
	highLoad(c, t0, 70*time.Second, 71*time.Second, 190000)
	if len(act.writes) != 1 || act.writes[0] != [2]int{220000, 30000} {
		t.Fatalf("writes %v, want [[220000 30000]]", act.writes)
	}
	if d := c.ros.lastChange[0].Sub(t0); d != 70500*time.Millisecond {
		t.Fatalf("step at %v, want 70.5 s", d)
	}
}

// (c) Below the base rate, the steps up to the base rate do not wait; the
// upload too.
func TestROS_MinHigh_BelowBaseNotHeld(t *testing.T) {
	c, act, t0 := newROSTestCore(t)
	c.ROSSync(true, 160000, 30000, false, t0)
	c.dl.shaperRateKbps = 200000
	highLoad(c, t0, 46*time.Second, 47*time.Second, 150000)
	if len(act.writes) != 1 || act.writes[0] != [2]int{180000, 30000} {
		t.Fatalf("writes %v, want [[180000 30000]] at once", act.writes)
	}
}

// (d) The upload waits as well.
func TestROS_MinHigh_Upload(t *testing.T) {
	c, act, t0, _ := newBaseCore(t)
	c.dl.shaperRateKbps = 200000
	c.ul.shaperRateKbps = 40000
	for d := 46 * time.Second; d < 62*time.Second; d += 500 * time.Millisecond {
		c.HandleRate(RateStats{DlRateKbps: 5000, UlRateKbps: 29000, Timestamp: t0.Add(d)})
	}
	if len(act.writes) != 1 || act.writes[0] != [2]int{200000, 35000} {
		t.Fatalf("writes %v, want [[200000 35000]]", act.writes)
	}
	if d := c.ros.lastChange[1].Sub(t0); d != 61*time.Second {
		t.Fatalf("step at %v, want 61 s", d)
	}
}

// (e) 0: off, the step at once (as before).
func TestROS_MinHigh_Off(t *testing.T) {
	c, act, t0, _ := newBaseCore(t)
	c.ros.minHigh = [2]time.Duration{}
	highLoad(c, t0, 46*time.Second, 47*time.Second, 190000)
	if len(act.writes) != 1 || act.writes[0] != [2]int{220000, 30000} || c.ros.minHighHeld != 0 {
		t.Fatalf("writes %v minHighHeld %d, want [[220000 30000]] at once", act.writes, c.ros.minHighHeld)
	}
}

func TestROSConfig_MinHighRecoverFullReflectors(t *testing.T) {
	cfg := rosTestConfig()
	r := cfg.RouterOS
	if *r.AboveBaseMinHighS != 15 || *r.BaseRecoverFullAfterS != 90 ||
		*r.ReflectorReplaceMinIntervalS != 30 || *r.ReflectorReplaceMaxPerMin != 2 {
		t.Fatalf("defaults %v %v %v %v", *r.AboveBaseMinHighS, *r.BaseRecoverFullAfterS,
			*r.ReflectorReplaceMinIntervalS, *r.ReflectorReplaceMaxPerMin)
	}
	// An old recording has no keys: the same defaults.
	old := RouterOSConfig{UpIntervalS: 30}
	if old.aboveBaseMinHigh() != 15*time.Second || old.recoverFullAfter() != 90*time.Second ||
		old.reflectorReplaceMinInterval() != 30*time.Second || old.reflectorReplaceMaxPerMin() != 2 {
		t.Fatal("old config: wrong defaults")
	}
	for _, set := range []func(*RouterOSConfig){
		func(r *RouterOSConfig) { v := -1.0; r.AboveBaseMinHighS = &v },
		func(r *RouterOSConfig) { v := -1.0; r.BaseRecoverFullAfterS = &v },
		func(r *RouterOSConfig) { v := -1.0; r.ReflectorReplaceMinIntervalS = &v },
		func(r *RouterOSConfig) { v := -1; r.ReflectorReplaceMaxPerMin = &v },
	} {
		c := rosTestConfig()
		set(c.RouterOS)
		if err := c.RouterOS.validate(c); err == nil {
			t.Fatal("negative value: no error")
		}
	}

	ex, err := LoadConfig("config.ros.example.yaml")
	if err != nil {
		t.Fatal(err)
	}
	if w := ex.Warnings(); len(w) != 0 {
		t.Fatalf("warnings: %v", w)
	}
	e := ex.RouterOS
	if e.AboveBaseMinHighS == nil || *e.AboveBaseMinHighS != 15 || e.BaseRecoverFullAfterS == nil || *e.BaseRecoverFullAfterS != 90 ||
		e.ReflectorReplaceMinIntervalS == nil || *e.ReflectorReplaceMinIntervalS != 30 || e.ReflectorReplaceMaxPerMin == nil || *e.ReflectorReplaceMaxPerMin != 2 {
		t.Fatal("the example config does not set the keys")
	}

	v := newReplayVariant(nil)
	v.minHighS, v.recoverFullS, v.replMinS = 10, 180, 0
	got, err := v.config(cfg)
	if err != nil {
		t.Fatal(err)
	}
	g := got.RouterOS
	if *g.AboveBaseMinHighS != 10 || *g.BaseRecoverFullAfterS != 180 || *g.ReflectorReplaceMinIntervalS != 0 || *r.AboveBaseMinHighS != 15 {
		t.Fatalf("variant %v %v %v, original %v", *g.AboveBaseMinHighS, *g.BaseRecoverFullAfterS, *g.ReflectorReplaceMinIntervalS, *r.AboveBaseMinHighS)
	}
}

// 20 s of high load: the first step above the base rate after 5, 10, 15 s
// (above_base_min_high_s), also when single low samples interrupt it
// (shorter than above_base_min_high_gap_s 2 s: no break). A low load of 3 s
// is a break.
func TestROS_MinHigh_Durations(t *testing.T) {
	for _, minHigh := range []time.Duration{5 * time.Second, 10 * time.Second, 15 * time.Second} {
		for _, dips := range []bool{false, true} {
			c, act, t0, _ := newBaseCore(t)
			c.ros.minHigh = [2]time.Duration{minHigh, minHigh}
			start := 46 * time.Second
			for d := start; d < start+20*time.Second && len(act.writes) == 0; d += 500 * time.Millisecond {
				dl := 190000.0 // 95 % of 200000
				if dips && (d-start)%(3*time.Second) == 2500*time.Millisecond {
					dl = 50000 // one low sample each 3 s
				}
				c.HandleRate(RateStats{DlRateKbps: dl, UlRateKbps: 1000, Timestamp: t0.Add(d)})
			}
			if len(act.writes) != 1 || act.writes[0] != [2]int{220000, 30000} {
				t.Fatalf("minhigh %v dips %v: writes %v, want [[220000 30000]]", minHigh, dips, act.writes)
			}
			// The low samples (at 2.5, 5.5, 8.5, 11.5, 14.5 s) are never
			// at 5, 10, 15 s: the step exactly at minHigh.
			if got := c.ros.lastChange[0].Sub(t0) - start; got != minHigh {
				t.Fatalf("minhigh %v dips %v: step after %v, want %v", minHigh, dips, got, minHigh)
			}
			if c.ros.minHighHeld != 1 {
				t.Fatalf("minhigh %v dips %v: minHighHeld %d, want 1 (one episode)", minHigh, dips, c.ros.minHighHeld)
			}
		}
	}

	// Low load longer than the gap: a break.
	c, act, t0, _ := newBaseCore(t)
	highLoad(c, t0, 46*time.Second, 55*time.Second, 190000)
	highLoad(c, t0, 55*time.Second, 58*time.Second, 50000)
	highLoad(c, t0, 58*time.Second, 72*time.Second, 190000)
	if len(act.writes) != 0 {
		t.Fatalf("writes %v less than 15 s after a break of 3 s", act.writes)
	}
	highLoad(c, t0, 72*time.Second, 74*time.Second, 190000)
	if d := c.ros.lastChange[0].Sub(t0); len(act.writes) != 1 || d != 73*time.Second {
		t.Fatalf("writes %v at %v, want one at 73 s", act.writes, d)
	}
}

func TestROSHighStreak(t *testing.T) {
	t0 := time.Unix(1000, 0)
	at := func(ms int) time.Time { return t0.Add(time.Duration(ms) * time.Millisecond) }
	var h rosHighStreak
	gap := 2 * time.Second
	for _, c := range []struct {
		ms    int
		high  bool
		ended bool
		d     time.Duration
	}{
		{0, true, false, 0}, {500, false, false, 0}, {1000, true, false, 0},
		{2500, false, false, 0}, {3000, false, false, 0}, // 2 s after the last high: still on
		{3500, false, true, time.Second}, {4000, false, false, 0}, {4500, true, false, 0},
	} {
		d, ended := h.update(at(c.ms), c.high, gap)
		if ended != c.ended || d != c.d {
			t.Fatalf("at %d ms: %v %v, want %v %v", c.ms, d, ended, c.ended, c.d)
		}
	}
	if l := h.length(at(6000)); l != 1500*time.Millisecond {
		t.Fatalf("length %v, want 1.5 s", l)
	}
}

func TestReplayEpisodes(t *testing.T) {
	t0 := time.Unix(1000, 0)
	var e replayEpisodes
	// 12 s of high load with a low sample at 6 s, low load, 3 s high load.
	for ms := 0; ms < 30000; ms += 500 {
		high := (ms < 12000 && ms != 6000) || (ms >= 20000 && ms < 23000)
		e.add(t0.Add(time.Duration(ms)*time.Millisecond), high, 2*time.Second)
	}
	e.finish()
	if e.gapN != [5]int{1, 0, 1, 0, 0} || e.gapMax != 11500*time.Millisecond {
		t.Fatalf("gap %v max %v, want [1 0 1 0 0] 11.5 s", e.gapN, e.gapMax)
	}
	if e.strictN != [5]int{1, 2, 0, 0, 0} {
		t.Fatalf("strict %v, want [1 2 0 0 0]", e.strictN)
	}
}

// ul_above_base_min_high_s 2 and ul_up_interval_s 10: the upload goes above
// the base rate in the upload phase of a speed test; the download keeps
// above_base_min_high_s and up_interval_s.
func TestROS_ULKeys(t *testing.T) {
	cfg := rosTestConfig()
	two, ten := 2.0, 10.0
	cfg.RouterOS.UlAboveBaseMinHighS, cfg.RouterOS.UlUpIntervalS = &two, &ten
	if err := cfg.RouterOS.validate(cfg); err != nil {
		t.Fatal(err)
	}
	act := &limitActuator{}
	c := NewCore(&cfg.Links[0], cfg, defaultMTU, defaultMTU, act, testLogger(t))
	c.EnableROS(cfg.RouterOS)
	t0 := time.Unix(1000, 0)
	c.Start(t0)
	c.ROSSync(true, 200000, 30000, false, t0)
	if c.ros.minHigh != [2]time.Duration{15 * time.Second, 2 * time.Second} || c.ros.upInterval != [2]time.Duration{45 * time.Second, 10 * time.Second} {
		t.Fatalf("minHigh %v upInterval %v", c.ros.minHigh, c.ros.upInterval)
	}
	// 13 s of high upload load from 10 s (10 s after the sync).
	for d := 10 * time.Second; d < 23*time.Second; d += 500 * time.Millisecond {
		c.ul.shaperRateKbps = 50000 // the algorithm wants up
		c.HandleRate(RateStats{DlRateKbps: 5000, UlRateKbps: float64(c.ros.applied[1]) * 0.95, Timestamp: t0.Add(d)})
	}
	want := [][2]int{{200000, 35000}, {200000, 40000}}
	if len(act.writes) != 2 || act.writes[0] != want[0] || act.writes[1] != want[1] {
		t.Fatalf("writes %v, want %v", act.writes, want)
	}
	if d := c.ros.lastChange[1].Sub(t0); d != 22*time.Second {
		t.Fatalf("second step at %v, want 22 s (12 s + ul_up_interval_s)", d)
	}
	// Defaults: the keys of both directions.
	def := rosTestConfig()
	if def.RouterOS.ulAboveBaseMinHigh() != def.RouterOS.aboveBaseMinHigh() || def.RouterOS.ulUpInterval() != secondsDur(def.RouterOS.UpIntervalS) {
		t.Fatal("UL defaults differ from the general keys")
	}
	low := 1.0
	def.RouterOS.UlUpIntervalS = &low
	if err := def.RouterOS.validate(def); err == nil {
		t.Fatal("ul_up_interval_s < min_write_interval_s accepted")
	}
}
