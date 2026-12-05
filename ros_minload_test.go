// SPDX-License-Identifier: GPL-2.0

package main

import (
	"testing"
	"time"
)

// bbPing makes Core see a ping with bufferbloat in the download: the
// stepper sees a decrease on bufferbloat with R at rDl.
func bbPing(c *Core, ts time.Time, rDl float64) {
	c.dl.lastHighDelay = true
	c.dl.lastDeltaUs = 56700
	c.dl.lastBBTime = ts
	c.dl.shaperRateKbps = rDl
	c.rosAfterPing(PingResult{Reflector: "ping.online.net", RTT: 99 * time.Millisecond, Timestamp: ts})
}

func newMinLoadCore(t *testing.T, pct float64) (*Core, *limitActuator, time.Time) {
	t.Helper()
	c, act, t0 := newROSTestCore(t)
	c.ros.downMinLoad = pct / 100
	c.ros.downLoadWindow = 5 * time.Second
	c.ros.downMinLoadSamples = 1 // the peak (as up to v0.1.11): ros_minloadsamples_test.go
	return c, act, t0
}

// Without load, a delay jump of LTE does not decrease the limit.
func TestROS_DownMinLoad_HeldWithoutLoad(t *testing.T) {
	c, act, t0 := newMinLoadCore(t, 50)
	c.HandleRate(RateStats{DlRateKbps: 102, UlRateKbps: 50, Timestamp: t0.Add(time.Second)})
	bbPing(c, t0.Add(1200*time.Millisecond), 140000)
	if len(act.writes) != 0 {
		t.Fatalf("decrease without load: %v", act.writes)
	}
	if c.ros.held != 1 {
		t.Fatalf("held = %d, want 1", c.ros.held)
	}
	if c.dl.shaperRateKbps != 210000 {
		t.Fatalf("R = %v, want 210000 (decrease discarded)", c.dl.shaperRateKbps)
	}
}

// At load, the decrease goes through.
func TestROS_DownMinLoad_DecreaseAtLoad(t *testing.T) {
	c, act, t0 := newMinLoadCore(t, 50)
	c.HandleRate(RateStats{DlRateKbps: 190000, UlRateKbps: 5000, Timestamp: t0.Add(time.Second)})
	bbPing(c, t0.Add(1200*time.Millisecond), 140000)
	if len(act.writes) != 1 || act.writes[0][0] != 140000 {
		t.Fatalf("writes %v, want dl 140000", act.writes)
	}
}

// A capacity drop: the throughput falls below the threshold, but the peak
// of the last seconds was high: the decrease goes through.
func TestROS_DownMinLoad_PeakWindow(t *testing.T) {
	c, act, t0 := newMinLoadCore(t, 50)
	c.HandleRate(RateStats{DlRateKbps: 200000, UlRateKbps: 5000, Timestamp: t0.Add(1 * time.Second)})
	c.HandleRate(RateStats{DlRateKbps: 60000, UlRateKbps: 5000, Timestamp: t0.Add(3 * time.Second)})
	bbPing(c, t0.Add(3200*time.Millisecond), 100000)
	if len(act.writes) != 1 || act.writes[0][0] != 100000 {
		t.Fatalf("writes %v, want dl 100000", act.writes)
	}
	// After the window, the old peak does not count.
	c2, act2, t2 := newMinLoadCore(t, 50)
	c2.HandleRate(RateStats{DlRateKbps: 200000, UlRateKbps: 5000, Timestamp: t2.Add(1 * time.Second)})
	c2.HandleRate(RateStats{DlRateKbps: 60000, UlRateKbps: 5000, Timestamp: t2.Add(10 * time.Second)})
	bbPing(c2, t2.Add(10200*time.Millisecond), 100000)
	if len(act2.writes) != 0 {
		t.Fatalf("writes %v after the window, want none", act2.writes)
	}
}

// down_min_load_pct does not hold the decay to the base rate
// (above_base_hold_s off here: ros_abovehold_test.go).
func TestROS_DownMinLoad_DecayNotHeld(t *testing.T) {
	c, act, t0 := newMinLoadCore(t, 50)
	c.ros.aboveHold = 0
	c.ROSSync(true, 260000, 30000, false, t0)
	c.HandleRate(RateStats{DlRateKbps: 100, UlRateKbps: 50, Timestamp: t0.Add(time.Second)})
	ts := t0.Add(1200 * time.Millisecond)
	c.dl.lastDecayTime = ts
	c.dl.shaperRateKbps = 257400
	c.rosAfterPing(PingResult{Reflector: "1.1.1.1", RTT: 40 * time.Millisecond, Timestamp: ts})
	if len(act.writes) != 1 || act.writes[0][0] != 240000 {
		t.Fatalf("writes %v, want dl 240000 (decay)", act.writes)
	}
}

func TestROSReplay_Variants(t *testing.T) {
	cfg := rosTestConfig()
	v := replayVariant{thrMs: 45, minLoadPct: 50, recoverS: 90, idleBase: 0, mode: "latency"}
	got, err := v.config(cfg)
	if err != nil {
		t.Fatal(err)
	}
	if got.Links[0].Download.OWDDeltaDelayThrMs != 45 || got.RouterOS.DownMinLoadPct != 50 || *got.Links[0].Mode != "latency" ||
		*got.RouterOS.BaseRecoverIntervalS != 90 || *got.RouterOS.IdleRestoreBase {
		t.Fatalf("variant config: %+v %+v", got.Links[0].Download, got.RouterOS)
	}
	if cfg.Links[0].Download.OWDDeltaDelayThrMs == 45 || cfg.RouterOS.DownMinLoadPct == 50 || cfg.Links[0].Mode != nil ||
		*cfg.RouterOS.BaseRecoverIntervalS != 45 || !*cfg.RouterOS.IdleRestoreBase {
		t.Fatal("the variant changed the original config")
	}
}
