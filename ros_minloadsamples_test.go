// SPDX-License-Identifier: GPL-2.0

package main

import (
	"strings"
	"testing"
	"time"
)

// newSamplesCore is the stepper with the config of 05.12: down_min_load_pct
// 30, down_load_window_s 5, down_grace_s 4 (down_grace_min_load_pct: the
// default, 30), down_max_steps 2, steps of 20M, the limit 200/30M, and
// down_min_load_samples n.
func newSamplesCore(t *testing.T, n int) (*Core, *limitActuator, time.Time) {
	t.Helper()
	cfg := rosTestConfig()
	r := cfg.RouterOS
	r.DownMinLoadPct = 30
	r.DownLoadWindowS = 5
	r.DownGraceS = 4
	r.DownMaxSteps = 2
	r.DlStepKbps = 20000
	r.DownMinLoadSamples = &n
	if err := cfg.finishRouterOS(); err != nil {
		t.Fatal(err)
	}
	act := &limitActuator{}
	c := NewCore(&cfg.Links[0], cfg, defaultMTU, defaultMTU, act, testLogger(t))
	c.EnableROS(cfg.RouterOS)
	t0 := time.Unix(1000, 0)
	c.Start(t0)
	c.ROSSync(true, 200000, 30000, false, t0)
	if c.ros.downMinLoadSamples != n || c.ros.graceMinLoad != 0.3 {
		t.Fatalf("downMinLoadSamples %d, graceMinLoad %v", c.ros.downMinLoadSamples, c.ros.graceMinLoad)
	}
	return c, act, t0
}

// sampleEvery is the time between the samples of monitor-traffic: a bit
// over 1 s on the router. Exactly 1 s would keep the episode of
// down_grace_s of b) open (2 s of low load, not over the gap of 2 s); on
// 05.12 the line said "no load >= 30% (down_grace_s)".
const sampleEvery = 1050 * time.Millisecond

// samplesThenBB sends the DL samples (each sampleEvery), then bufferbloat
// 200 ms after the last one, with the rate of the algorithm at 140M
// (down_max_steps: 160M).
func samplesThenBB(c *Core, t0 time.Time, dl []float64) {
	for k, v := range dl {
		c.HandleRate(RateStats{DlRateKbps: v, UlRateKbps: 2000, Timestamp: t0.Add(time.Duration(k+1) * sampleEvery)})
	}
	bbPing(c, t0.Add(time.Duration(len(dl))*sampleEvery+200*time.Millisecond), 140000)
}

// The cuts of 05.12 (recording 20261204-080500): bufferbloat of the LTE
// cell (RTT 165-257 ms already at a load of 0-7%), one sample of 1 s over
// 30% in the window.
var minLoadSamplesCases = []struct {
	name string
	dl   []float64
}{
	{"a 10:23:08", []float64{1917, 69972, 15615, 23056, 2445, 5378}},
	{"b 10:28:14", []float64{7840, 21520, 3357, 73828, 419, 283}},
}

func TestROS_DownMinLoadSamples_OneBurstHeld(t *testing.T) {
	for _, tc := range minLoadSamplesCases {
		t.Run(tc.name, func(t *testing.T) {
			c, act, t0 := newSamplesCore(t, 2)
			samplesThenBB(c, t0, tc.dl)
			if len(act.writes) != 0 {
				t.Fatalf("writes %v, want none (1 sample >= 30%%)", act.writes)
			}
			if c.ros.held != 1 || c.ros.heldSamples != 1 {
				t.Fatalf("held %d, heldSamples %d, want 1, 1", c.ros.held, c.ros.heldSamples)
			}
			if n := c.ros.loadSamples(0, 0.3); n != 1 {
				t.Fatalf("samples >= 30%% = %d, want 1", n)
			}
			if !c.ros.lastBB[0].IsZero() {
				t.Fatal("held bufferbloat blocks the recovery")
			}
			if line := c.ROSStatsLine(nil, t0.Add(time.Minute)); !strings.Contains(line, "held bb 1, samples 1,") {
				t.Fatalf("stats line: %s", line)
			}
		})
	}
}

// down_min_load_samples 1: the peak of the window, as up to v0.1.11.
func TestROS_DownMinLoadSamples_OneIsPeak(t *testing.T) {
	for _, tc := range minLoadSamplesCases {
		t.Run(tc.name, func(t *testing.T) {
			c, act, t0 := newSamplesCore(t, 1)
			samplesThenBB(c, t0, tc.dl)
			if len(act.writes) != 1 || act.writes[0][0] != 160000 {
				t.Fatalf("writes %v, want dl 160000", act.writes)
			}
			if c.ros.held != 0 || c.ros.heldSamples != 0 {
				t.Fatalf("held %d, heldSamples %d, want 0", c.ros.held, c.ros.heldSamples)
			}
		})
	}
}

// c) 15:03:34: a load of ~70 Mbit/s (35%) for 6.8 s, down_grace_s over: the
// cut goes through with 2 and 3 samples.
func TestROS_DownMinLoadSamples_SustainedLoadCuts(t *testing.T) {
	for _, n := range []int{2, 3} {
		c, act, t0 := newSamplesCore(t, n)
		samplesThenBB(c, t0, []float64{70000, 70000, 70000, 70000, 70000, 70000, 70000})
		if len(act.writes) != 1 || act.writes[0][0] != 160000 {
			t.Fatalf("n=%d: writes %v, want dl 160000", n, act.writes)
		}
		if c.ros.held != 0 || c.ros.graceHeld != 0 {
			t.Fatalf("n=%d: held %d, graceHeld %d, want 0", n, c.ros.held, c.ros.graceHeld)
		}
	}
}

// Without load at all: held, but not counted as held by the samples.
func TestROS_DownMinLoadSamples_NoLoadNotCounted(t *testing.T) {
	c, act, t0 := newSamplesCore(t, 2)
	samplesThenBB(c, t0, []float64{1000, 2000, 3000})
	if len(act.writes) != 0 || c.ros.held != 1 || c.ros.heldSamples != 0 {
		t.Fatalf("writes %v, held %d, heldSamples %d; want none, 1, 0", act.writes, c.ros.held, c.ros.heldSamples)
	}
}

// down_min_load_pct 0: off, whatever the samples.
func TestROS_DownMinLoadSamples_MinLoadOff(t *testing.T) {
	c, act, t0 := newSamplesCore(t, 3)
	c.ros.downMinLoad = 0
	samplesThenBB(c, t0, []float64{1000})
	if len(act.writes) != 1 || c.ros.held != 0 {
		t.Fatalf("writes %v, held %d; want a cut", act.writes, c.ros.held)
	}
}

// The same key holds the decreases of the upload.
func TestROS_DownMinLoadSamples_Upload(t *testing.T) {
	c, act, t0 := newSamplesCore(t, 2)
	ul := []float64{12000, 1000, 1000, 1000} // 40% of 30M, then low
	for k, v := range ul {
		c.HandleRate(RateStats{DlRateKbps: 1000, UlRateKbps: v, Timestamp: t0.Add(time.Duration(k+1) * sampleEvery)})
	}
	ts := t0.Add(time.Duration(len(ul))*sampleEvery + 200*time.Millisecond)
	c.ul.lastHighDelay = true
	c.ul.lastDeltaUs = 56700
	c.ul.lastBBTime = ts
	c.ul.shaperRateKbps = 20000
	c.rosAfterPing(PingResult{Reflector: "ping.online.net", RTT: 99 * time.Millisecond, Timestamp: ts})
	if len(act.writes) != 0 || c.ros.held != 1 || c.ros.heldSamples != 1 {
		t.Fatalf("writes %v, held %d, heldSamples %d; want none, 1, 1", act.writes, c.ros.held, c.ros.heldSamples)
	}
}

func TestROSConfig_DownMinLoadSamples(t *testing.T) {
	ip := func(n int) *int { return &n }
	for _, tc := range []struct {
		n      *int
		window float64
		want   int // 0: an error
	}{
		{nil, 5, 2},
		{nil, 1, 1},
		{ip(1), 5, 1},
		{ip(5), 5, 5},
		{ip(0), 5, 0},
		{ip(6), 5, 0},
		{ip(2), 1.5, 0},
	} {
		cfg := rosTestConfig()
		cfg.RouterOS.DownMinLoadSamples = tc.n
		cfg.RouterOS.DownLoadWindowS = tc.window
		err := cfg.finishRouterOS()
		if tc.want == 0 {
			if err == nil {
				t.Errorf("n=%v window %g: no error", *tc.n, tc.window)
			}
			continue
		}
		if err != nil {
			t.Errorf("n=%v window %g: %v", tc.n, tc.window, err)
		} else if got := cfg.RouterOS.downMinLoadSamples(); got != tc.want {
			t.Errorf("n=%v window %g: %d, want %d", tc.n, tc.window, got, tc.want)
		}
	}
}

func TestROSReplay_MinLoadSamplesVariant(t *testing.T) {
	cfg := rosTestConfig()
	v := newReplayVariant(nil)
	v.minLoadSamples = 3
	got, err := v.config(cfg)
	if err != nil {
		t.Fatal(err)
	}
	if got.RouterOS.DownMinLoadSamples == nil || *got.RouterOS.DownMinLoadSamples != 3 || cfg.RouterOS.DownMinLoadSamples != nil {
		t.Fatalf("variant: %v, original %v", got.RouterOS.DownMinLoadSamples, cfg.RouterOS.DownMinLoadSamples)
	}
}
