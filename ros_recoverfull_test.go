// SPDX-License-Identifier: GPL-2.0

package main

import (
	"strings"
	"testing"
	"time"
)

func dlWrites(act *limitActuator) []int {
	var out []int
	for _, w := range act.writes {
		out = append(out, w[0])
	}
	return out
}

// (a) From the minimum at low load without bufferbloat: one step at 45 s,
// then the base rate with one write after 90 s of low load.
func TestROS_RecoverFull(t *testing.T) {
	c, act, t0 := newROSTestCore(t)
	c.ROSSync(true, 80000, 30000, false, t0)
	lowLoad(c, t0, 0, 300*time.Second, 5000, 1000)
	if got := dlWrites(act); len(got) != 2 || got[0] != 100000 || got[1] != 200000 {
		t.Fatalf("writes %v, want dl [100000 200000]", act.writes)
	}
	if d := c.ros.lastChange[0].Sub(t0); d != 90*time.Second {
		t.Fatalf("full recovery at %v, want 90 s", d)
	}
	if c.ros.recoverFullWrites != 1 || c.ros.recoverWrites != 2 {
		t.Fatalf("recoverFullWrites %d recoverWrites %d, want 1/2", c.ros.recoverFullWrites, c.ros.recoverWrites)
	}
	w := rosWhy{recover: true, recoverFull: 90 * time.Second}
	if got := w.describe(c, DL, 100000, 200000, time.Time{}); !strings.Contains(got, "up: recover to base (full, 90s low load)") {
		t.Fatalf("describe = %q", got)
	}
}

// (b) High load in the time starts it again: the steps go on, the full
// recovery 90 s after the high load.
func TestROS_RecoverFull_HighLoadResets(t *testing.T) {
	c, act, t0 := newROSTestCore(t)
	c.ROSSync(true, 80000, 30000, false, t0)
	lowLoad(c, t0, 0, 60*time.Second, 5000, 1000)
	lowLoad(c, t0, 60*time.Second, 60500*time.Millisecond, 90000, 1000) // 90 % of 100000
	lowLoad(c, t0, 60500*time.Millisecond, 300*time.Second, 5000, 1000)
	if got := dlWrites(act); len(got) != 4 || got[0] != 100000 || got[1] != 120000 || got[2] != 140000 || got[3] != 200000 {
		t.Fatalf("writes %v, want dl [100000 120000 140000 200000]", act.writes)
	}
	if d := c.ros.lastChange[0].Sub(t0); d != 150500*time.Millisecond {
		t.Fatalf("full recovery at %v, want 150.5 s", d)
	}
}

// (c) Bufferbloat in the time: the full recovery 90 s after it.
func TestROS_RecoverFull_BufferbloatBlocks(t *testing.T) {
	c, act, t0 := newROSTestCore(t)
	c.ROSSync(true, 80000, 30000, false, t0)
	lowLoad(c, t0, 0, 40*time.Second, 5000, 1000)
	bbPing(c, t0.Add(40*time.Second), 80000)
	c.dl.lastHighDelay = false
	lowLoad(c, t0, 40500*time.Millisecond, 130*time.Second, 5000, 1000)
	if dl, _ := c.ROSApplied(); dl == 200000 {
		t.Fatalf("full recovery less than 90 s after bufferbloat: %v", act.writes)
	}
	lowLoad(c, t0, 130*time.Second, 131*time.Second, 5000, 1000)
	if dl, _ := c.ROSApplied(); dl != 200000 || c.ros.recoverFullWrites != 1 {
		t.Fatalf("writes %v, want the base rate 90 s after bufferbloat", act.writes)
	}
}

// (d) 0: off, the steps as before.
func TestROS_RecoverFull_Off(t *testing.T) {
	c, act, t0 := newROSTestCore(t)
	c.ros.recoverFull = 0
	c.ROSSync(true, 80000, 30000, false, t0)
	lowLoad(c, t0, 0, 300*time.Second, 5000, 1000)
	if got := dlWrites(act); len(got) != 6 || got[5] != 200000 || c.ros.recoverFullWrites != 0 {
		t.Fatalf("writes %v, want 6 steps", act.writes)
	}
}
