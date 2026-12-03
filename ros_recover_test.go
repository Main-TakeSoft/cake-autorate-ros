// SPDX-License-Identifier: GPL-2.0

package main

import (
	"strings"
	"testing"
	"time"
)

// lowLoad sends throughput samples each 500 ms in [from, to): active (not
// IDLE), far below high_load_thr.
func lowLoad(c *Core, t0 time.Time, from, to time.Duration, dl, ul float64) {
	for d := from; d < to; d += 500 * time.Millisecond {
		c.HandleRate(RateStats{DlRateKbps: dl, UlRateKbps: ul, Timestamp: t0.Add(d)})
	}
}

// (a) From the minimum at low load without bufferbloat: one step each
// base_recover_interval_s (45 s) up to the base rate, not above.
func TestROS_RecoverToBase(t *testing.T) {
	c, act, t0 := newROSTestCore(t)
	c.ros.recoverFull = 0 // the steps only (ros_recoverfull_test.go)
	c.ROSSync(true, 80000, 30000, false, t0)
	lowLoad(c, t0, 500*time.Millisecond, 600*time.Second, 5000, 1000)
	want := []int{100000, 120000, 140000, 160000, 180000, 200000}
	if len(act.writes) != len(want) {
		t.Fatalf("writes %v, want dl %v", act.writes, want)
	}
	for i, w := range act.writes {
		if w != [2]int{want[i], 30000} {
			t.Fatalf("write %d = %v, want [%d 30000]", i, w, want[i])
		}
	}
	if dl, _ := c.ROSApplied(); dl != 200000 {
		t.Fatalf("applied dl %d, want 200000", dl)
	}
	if c.ros.recoverWrites != 6 || c.ros.upWrites != 6 {
		t.Fatalf("recoverWrites %d upWrites %d, want 6/6", c.ros.recoverWrites, c.ros.upWrites)
	}
	// The first step 45 s after the sync, then each 45 s: about 270 s.
	if c.ros.lastChange[0].Sub(t0) < 270*time.Second || c.ros.lastChange[0].Sub(t0) > 275*time.Second {
		t.Fatalf("last step at %v, want about 270 s", c.ros.lastChange[0].Sub(t0))
	}
}

// The interval 0 turns the recovery off (as before: only at high load).
func TestROS_RecoverOff(t *testing.T) {
	c, act, t0 := newROSTestCore(t)
	c.ros.recoverFull = 0 // the steps only (ros_recoverfull_test.go)
	c.ros.recoverInterval = 0
	c.ROSSync(true, 80000, 30000, false, t0)
	lowLoad(c, t0, 500*time.Millisecond, 300*time.Second, 5000, 1000)
	if len(act.writes) != 0 {
		t.Fatalf("writes %v with base_recover_interval_s 0", act.writes)
	}
}

// (b) Bufferbloat blocks the recovery for the interval; so does a delay
// window with bufferbloat now.
func TestROS_RecoverBlockedByBufferbloat(t *testing.T) {
	c, act, t0 := newROSTestCore(t)
	c.ros.recoverFull = 0 // the steps only (ros_recoverfull_test.go)
	c.ROSSync(true, 80000, 30000, false, t0)
	lowLoad(c, t0, 500*time.Millisecond, 40*time.Second, 5000, 1000)
	// Bufferbloat at the limit: no decrease (R = A), but no recovery.
	bbPing(c, t0.Add(40*time.Second), 80000)
	c.dl.lastHighDelay = false
	lowLoad(c, t0, 40500*time.Millisecond, 85*time.Second, 5000, 1000)
	if len(act.writes) != 0 {
		t.Fatalf("recovery %v less than 45 s after bufferbloat", act.writes)
	}
	lowLoad(c, t0, 85*time.Second, 86*time.Second, 5000, 1000)
	if len(act.writes) != 1 || act.writes[0] != [2]int{100000, 30000} {
		t.Fatalf("writes %v, want [[100000 30000]] 45 s after bufferbloat", act.writes)
	}

	// Bufferbloat in the delay window now: no step.
	c.dl.delayWindowCount = c.cfg.BufferbloatDetectionThr
	lowLoad(c, t0, 86*time.Second, 200*time.Second, 5000, 1000)
	if len(act.writes) != 1 {
		t.Fatalf("recovery %v with bufferbloat in the delay window", act.writes)
	}
	c.dl.delayWindowCount = 0
	lowLoad(c, t0, 200*time.Second, 201*time.Second, 5000, 1000)
	if len(act.writes) != 2 || act.writes[1][0] != 120000 {
		t.Fatalf("writes %v, want second dl 120000", act.writes)
	}
}

// Bufferbloat that down_min_load_pct holds (a delay jump without load) does
// not block the recovery.
func TestROS_RecoverNotBlockedByHeld(t *testing.T) {
	c, act, t0 := newMinLoadCore(t, 50)
	c.ROSSync(true, 80000, 30000, false, t0)
	lowLoad(c, t0, 500*time.Millisecond, 40*time.Second, 5000, 1000)
	bbPing(c, t0.Add(40*time.Second), 60000)
	c.dl.lastHighDelay = false
	if c.ros.held != 1 {
		t.Fatalf("held = %d, want 1", c.ros.held)
	}
	lowLoad(c, t0, 40500*time.Millisecond, 46*time.Second, 5000, 1000)
	if len(act.writes) != 1 || act.writes[0][0] != 100000 {
		t.Fatalf("writes %v, want dl 100000", act.writes)
	}
}

// At high load, the normal increase (up_interval_s) decides, not the
// recovery.
func TestROS_RecoverNotAtHighLoad(t *testing.T) {
	c, act, t0 := newROSTestCore(t)
	c.ROSSync(true, 80000, 30000, false, t0)
	c.dl.shaperRateKbps = 90000 // below the next step: no increase
	lowLoad(c, t0, 500*time.Millisecond, 100*time.Second, 75000, 1000)
	if len(act.writes) != 0 {
		t.Fatalf("writes %v at high load with R below the next step", act.writes)
	}
}

// (d) The upload in the same way; the download at the base rate stays.
func TestROS_RecoverUpload(t *testing.T) {
	c, act, t0 := newROSTestCore(t)
	c.ROSSync(true, 200000, 20000, false, t0)
	lowLoad(c, t0, 500*time.Millisecond, 300*time.Second, 5000, 1000)
	want := [][2]int{{200000, 25000}, {200000, 30000}}
	if len(act.writes) != len(want) || act.writes[0] != want[0] || act.writes[1] != want[1] {
		t.Fatalf("writes %v, want %v", act.writes, want)
	}
}

// (c) In IDLE, the base rates with one write, also from above the base.
func TestROS_IdleRestoresBase(t *testing.T) {
	c, act, t0 := newROSTestCore(t)
	c.cfg.MinShaperRatesEnforcement = false
	c.ros.recoverInterval = 0 // only the restore in IDLE
	c.ROSSync(true, 100000, 35000, false, t0)
	idleAfter := time.Duration(c.cfg.SustainedIdleSleepThrS*float64(time.Second)) + 2*time.Second
	lowLoad(c, t0, 500*time.Millisecond, idleAfter, 100, 100)
	if c.State() != StateIdle {
		t.Fatalf("state %s, want IDLE", c.State())
	}
	if len(act.writes) != 1 || act.writes[0] != [2]int{200000, 30000} {
		t.Fatalf("writes %v, want [[200000 30000]]", act.writes)
	}
	if c.ros.idleWrites != 2 {
		t.Fatalf("idleWrites %d, want 2 (both directions)", c.ros.idleWrites)
	}
	// No more writes in IDLE and after the wake.
	lowLoad(c, t0, idleAfter, idleAfter+30*time.Second, 100, 100)
	lowLoad(c, t0, idleAfter+30*time.Second, idleAfter+40*time.Second, 50000, 1000)
	if c.State() != StateRunning || len(act.writes) != 1 {
		t.Fatalf("state %s, writes %v", c.State(), act.writes)
	}
	if c.ros.idlePending {
		t.Fatal("idlePending after the wake")
	}

	w := rosWhy{idle: true}
	if got := w.describe(c, DL, 100000, 200000, time.Time{}); !strings.Contains(got, "idle: restore base 200000 kbps") {
		t.Fatalf("describe = %q", got)
	}
	w = rosWhy{recover: true}
	if got := w.describe(c, DL, 80000, 100000, time.Time{}); !strings.Contains(got, "up: recover to base 200000 kbps (1 step") {
		t.Fatalf("describe = %q", got)
	}
}

// With the gate closed in IDLE: no write; the gate opens in IDLE: the
// base rates.
func TestROS_IdleRestoreAfterGate(t *testing.T) {
	c, act, t0 := newROSTestCore(t)
	c.cfg.MinShaperRatesEnforcement = false
	c.ROSSync(false, 100000, 30000, false, t0)
	idleAfter := time.Duration(c.cfg.SustainedIdleSleepThrS*float64(time.Second)) + 2*time.Second
	lowLoad(c, t0, 500*time.Millisecond, idleAfter, 100, 100)
	if c.State() != StateIdle || len(act.writes) != 0 {
		t.Fatalf("state %s, writes %v with the gate closed", c.State(), act.writes)
	}
	c.ROSSync(true, 100000, 30000, true, t0.Add(idleAfter))
	lowLoad(c, t0, idleAfter+500*time.Millisecond, idleAfter+time.Second, 100, 100)
	if len(act.writes) != 1 || act.writes[0] != [2]int{200000, 30000} {
		t.Fatalf("writes %v, want [[200000 30000]]", act.writes)
	}
}

// idle_restore_base false: IDLE does not change the limit.
func TestROS_IdleRestoreOff(t *testing.T) {
	c, act, t0 := newROSTestCore(t)
	c.cfg.MinShaperRatesEnforcement = false
	c.ros.idleRestoreBase = false
	c.ros.recoverInterval = 0
	c.ROSSync(true, 100000, 30000, false, t0)
	idleAfter := time.Duration(c.cfg.SustainedIdleSleepThrS*float64(time.Second)) + 2*time.Second
	lowLoad(c, t0, 500*time.Millisecond, idleAfter+30*time.Second, 100, 100)
	if c.State() != StateIdle || len(act.writes) != 0 {
		t.Fatalf("state %s, writes %v", c.State(), act.writes)
	}
}

func TestROSConfig_RecoverDefaults(t *testing.T) {
	cfg := rosTestConfig()
	r := cfg.RouterOS
	if *r.BaseRecoverIntervalS != r.UpIntervalS || !*r.IdleRestoreBase || !*r.LogTimestamps {
		t.Fatalf("defaults: recover %v idle %v ts %v", *r.BaseRecoverIntervalS, *r.IdleRestoreBase, *r.LogTimestamps)
	}
	// An old recording has no keys: the same defaults.
	old := RouterOSConfig{UpIntervalS: 30}
	if old.recoverInterval() != 30*time.Second || !old.idleRestoreBase() {
		t.Fatalf("old config: %v %v", old.recoverInterval(), old.idleRestoreBase())
	}
	bad := 1.0
	r.BaseRecoverIntervalS = &bad
	if err := r.validate(cfg); err == nil {
		t.Fatal("base_recover_interval_s below min_write_interval_s: no error")
	}
}
