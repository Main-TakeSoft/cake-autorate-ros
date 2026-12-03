// SPDX-License-Identifier: GPL-2.0

package main

import (
	"strings"
	"testing"
	"time"
)

// decayLow sends each 500 ms in [from, to) a throughput sample at low load
// and a ping with a decay of both directions: R goes 1 % toward the base
// rate (shaper_rate_adjust_down_load_low 0.99), as Core does at low load.
func decayLow(c *Core, t0 time.Time, from, to time.Duration) {
	for d := from; d < to; d += 500 * time.Millisecond {
		ts := t0.Add(d)
		c.HandleRate(RateStats{DlRateKbps: 5000, UlRateKbps: 1000, Timestamp: ts})
		for _, dir := range Directions() {
			ds := c.getDirState(dir)
			base := float64(c.link.DirConfig(dir).BaseRateKbps)
			if ds.shaperRateKbps > base {
				ds.shaperRateKbps = max(base, ds.shaperRateKbps*0.99)
				ds.lastDecayTime = ts
			}
		}
		c.rosAfterPing(PingResult{Reflector: "1.1.1.1", RTT: 40 * time.Millisecond, Timestamp: ts})
	}
}

// newAboveBaseCore: the limit at the base rate 200000/30000, then one step
// up at high load at 46 s (write 220000).
func newAboveBaseCore(t *testing.T) (*Core, *limitActuator, time.Time) {
	t.Helper()
	c, act, t0 := newROSTestCore(t)
	c.ros.minHigh = [2]time.Duration{} // the step at once (ros_minhigh_test.go)
	c.ROSSync(true, 200000, 30000, false, t0)
	c.dl.shaperRateKbps = 240000
	c.HandleRate(RateStats{DlRateKbps: 190000, UlRateKbps: 1000, Timestamp: t0.Add(46 * time.Second)})
	if len(act.writes) != 1 || act.writes[0] != [2]int{220000, 30000} {
		t.Fatalf("writes %v, want [[220000 30000]] at high load", act.writes)
	}
	return c, act, t0
}

// (a) The decay above the base rate waits above_base_hold_s (45 s) of low
// load after the step up, then goes one step.
func TestROS_AboveBaseHold_DecayWaits(t *testing.T) {
	c, act, t0 := newAboveBaseCore(t)
	decayLow(c, t0, 46500*time.Millisecond, 56*time.Second)
	if len(act.writes) != 1 {
		t.Fatalf("writes %v after 10 s low load, want no decrease", act.writes)
	}
	if c.ros.aboveHeld != 1 {
		t.Fatalf("aboveHeld = %d, want 1", c.ros.aboveHeld)
	}
	if c.dl.shaperRateKbps >= 220000 {
		t.Fatalf("R = %v, want the decay below the limit", c.dl.shaperRateKbps)
	}
	decayLow(c, t0, 56*time.Second, 91*time.Second)
	if len(act.writes) != 1 {
		t.Fatalf("writes %v before 45 s low load", act.writes)
	}
	decayLow(c, t0, 91*time.Second, 92*time.Second)
	if len(act.writes) != 2 || act.writes[1] != [2]int{200000, 30000} {
		t.Fatalf("writes %v, want second [200000 30000] after 45 s low load", act.writes)
	}
	if c.ros.lastChange[0] != t0.Add(91*time.Second) {
		t.Fatalf("decrease at %v, want 91 s", c.ros.lastChange[0].Sub(t0))
	}
	// At the base rate: no more writes, one episode.
	decayLow(c, t0, 92*time.Second, 300*time.Second)
	if len(act.writes) != 2 || c.ros.aboveHeld != 1 {
		t.Fatalf("writes %v aboveHeld %d at the base rate", act.writes, c.ros.aboveHeld)
	}

	w := rosWhy{decays: 90, lowLoadFor: 45 * time.Second}
	if got := w.describe(c, DL, 220000, 200000, t0.Add(300*time.Second)); !strings.Contains(got, "down: decay to base 200000 kbps (90 steps; 1 step after 45s low load)") {
		t.Fatalf("describe = %q", got)
	}
}

// (b) High load while the decay waits starts the time again.
func TestROS_AboveBaseHold_HighLoadResets(t *testing.T) {
	c, act, t0 := newAboveBaseCore(t)
	decayLow(c, t0, 46500*time.Millisecond, 70*time.Second)
	// 190 of 220 Mbit/s: high load; R is below the next step (no increase).
	c.HandleRate(RateStats{DlRateKbps: 190000, UlRateKbps: 1000, Timestamp: t0.Add(70 * time.Second)})
	decayLow(c, t0, 70500*time.Millisecond, 115*time.Second)
	if len(act.writes) != 1 {
		t.Fatalf("writes %v less than 45 s after the high load", act.writes)
	}
	decayLow(c, t0, 115*time.Second, 116*time.Second)
	if len(act.writes) != 2 || act.writes[1] != [2]int{200000, 30000} {
		t.Fatalf("writes %v, want second [200000 30000] 45 s after the high load", act.writes)
	}
	if c.ros.aboveHeld != 1 {
		t.Fatalf("aboveHeld = %d, want 1 (one episode)", c.ros.aboveHeld)
	}
}

// (c) Bufferbloat above the base rate is not held.
func TestROS_AboveBaseHold_BufferbloatNotHeld(t *testing.T) {
	c, act, t0 := newAboveBaseCore(t)
	decayLow(c, t0, 46500*time.Millisecond, 50*time.Second)
	bbPing(c, t0.Add(50*time.Second), 180000)
	if len(act.writes) != 2 || act.writes[1] != [2]int{180000, 30000} {
		t.Fatalf("writes %v, want second [180000 30000] at once", act.writes)
	}
}

// (d) above_base_hold_s 0: the decay writes as before (after
// min_write_interval_s).
func TestROS_AboveBaseHold_Off(t *testing.T) {
	c, act, t0 := newAboveBaseCore(t)
	c.ros.aboveHold = 0
	decayLow(c, t0, 46500*time.Millisecond, 49*time.Second)
	if len(act.writes) != 2 || act.writes[1] != [2]int{200000, 30000} {
		t.Fatalf("writes %v, want second [200000 30000]", act.writes)
	}
	if c.ros.lastChange[0] != t0.Add(48*time.Second) || c.ros.aboveHeld != 0 {
		t.Fatalf("decrease at %v aboveHeld %d, want 48 s and 0", c.ros.lastChange[0].Sub(t0), c.ros.aboveHeld)
	}
}

// Several steps above the base rate: one step each above_base_hold_s, both
// directions, not below the base rate.
func TestROS_AboveBaseHold_StepsBothDirections(t *testing.T) {
	c, act, t0 := newROSTestCore(t)
	c.ROSSync(true, 260000, 40000, false, t0)
	decayLow(c, t0, 500*time.Millisecond, 400*time.Second)
	want := [][2]int{{240000, 35000}, {220000, 30000}, {200000, 30000}}
	if len(act.writes) != len(want) {
		t.Fatalf("writes %v, want %v", act.writes, want)
	}
	for i, w := range want {
		if act.writes[i] != w {
			t.Fatalf("writes %v, want %v", act.writes, want)
		}
	}
	if d := c.ros.lastChange[0].Sub(t0); d != 135*time.Second {
		t.Fatalf("last step at %v, want 135 s", d)
	}
}

func TestROSConfig_AboveBaseHold(t *testing.T) {
	cfg := rosTestConfig()
	r := cfg.RouterOS
	if *r.AboveBaseHoldS != r.UpIntervalS {
		t.Fatalf("default above_base_hold_s %v, want up_interval_s %v", *r.AboveBaseHoldS, r.UpIntervalS)
	}
	// An old recording has no key: the same default.
	old := RouterOSConfig{UpIntervalS: 30}
	if old.aboveBaseHold() != 30*time.Second {
		t.Fatalf("old config: %v", old.aboveBaseHold())
	}
	bad := -1.0
	r.AboveBaseHoldS = &bad
	if err := r.validate(cfg); err == nil {
		t.Fatal("negative above_base_hold_s: no error")
	}

	// The example config sets the key: no warning (-check-config -strict).
	ex, err := LoadConfig("config.ros.example.yaml")
	if err != nil {
		t.Fatal(err)
	}
	if w := ex.Warnings(); len(w) != 0 {
		t.Fatalf("warnings: %v", w)
	}
	if ex.RouterOS.AboveBaseHoldS == nil || *ex.RouterOS.AboveBaseHoldS != 45 {
		t.Fatalf("above_base_hold_s %v, want 45", ex.RouterOS.AboveBaseHoldS)
	}

	v := replayVariant{thrMs: -1, minLoadPct: -1, recoverS: -1, idleBase: -1, aboveHoldS: 90, mode: "config"}
	got, err := v.config(cfg)
	if err != nil {
		t.Fatal(err)
	}
	if *got.RouterOS.AboveBaseHoldS != 90 || *cfg.RouterOS.AboveBaseHoldS != -1 {
		t.Fatalf("variant %v, original %v", *got.RouterOS.AboveBaseHoldS, *cfg.RouterOS.AboveBaseHoldS)
	}
}
