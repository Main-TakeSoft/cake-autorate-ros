// SPDX-License-Identifier: GPL-2.0

package main

import (
	"bytes"
	"fmt"
	"io"
	"strings"
	"testing"
	"time"
)

// An episode of high load below the base rate: the steps go only to the
// base rate (one each up_interval_s), the episode is blocked by below_base.
func TestROS_Blocked_BelowBase(t *testing.T) {
	c, act, t0, buf := newBaseCore(t)
	c.ROSSync(true, 160000, 30000, false, t0)
	c.dl.shaperRateKbps = 200000
	// 20 s of high load from 10 s: up_interval_s (45 s) since the sync.
	highLoad(c, t0, 10*time.Second, 30*time.Second, 150000)
	lowLoad(c, t0, 30*time.Second, 34*time.Second, 5000, 1000)
	if len(act.writes) != 0 {
		t.Fatalf("writes %v", act.writes)
	}
	if got := c.ros.blocked[0][rosBlockBelowBase]; got != 1 {
		t.Fatalf("blocked %v, want 1 below_base", c.ros.blocked[0])
	}
	if !strings.Contains(buf.String(), "[dl] high load 20s (>= 15s) without a step above base 200000 kbps: below_base (limit 160000 kbps; below_base 100%)") {
		t.Fatalf("log:\n%s", buf.String())
	}
}

// At the base rate, the rate of the algorithm below the next step: blocked
// by rate. A short episode (below blockMin) is not counted.
func TestROS_Blocked_RateAndShort(t *testing.T) {
	c, act, t0, _ := newBaseCore(t)
	c.dl.shaperRateKbps = 210000 // below the next step (220000)
	highLoad(c, t0, 50*time.Second, 54*time.Second, 190000)
	lowLoad(c, t0, 54*time.Second, 58*time.Second, 5000, 1000)
	if c.ros.blocked[0] != [rosBlockCauses]int{} {
		t.Fatalf("blocked %v after 4 s, want none", c.ros.blocked[0])
	}
	highLoad(c, t0, 60*time.Second, 80*time.Second, 190000)
	lowLoad(c, t0, 80*time.Second, 84*time.Second, 5000, 1000)
	if len(act.writes) != 0 || c.ros.blocked[0][rosBlockRate] != 1 {
		t.Fatalf("writes %v blocked %v, want rate 1", act.writes, c.ros.blocked[0])
	}
}

// An episode with a step above the base rate is not blocked.
func TestROS_Blocked_NotWhenStepped(t *testing.T) {
	c, act, t0, _ := newBaseCore(t)
	highLoad(c, t0, 46*time.Second, 70*time.Second, 190000)
	lowLoad(c, t0, 70*time.Second, 74*time.Second, 5000, 1000)
	if len(act.writes) != 1 {
		t.Fatalf("writes %v, want one step", act.writes)
	}
	if c.ros.blocked[0] != [rosBlockCauses]int{} {
		t.Fatalf("blocked %v, want none", c.ros.blocked[0])
	}
}

// No step up while the delay window has bufferbloat; the episode is
// blocked by bufferbloat.
func TestROS_NoUpWithBufferbloatInWindow(t *testing.T) {
	c, act, t0, _ := newBaseCore(t)
	c.dl.delayWindowCount = c.cfg.BufferbloatDetectionThr
	highLoad(c, t0, 46*time.Second, 70*time.Second, 190000)
	if len(act.writes) != 0 {
		t.Fatalf("writes %v with bufferbloat in the window", act.writes)
	}
	lowLoad(c, t0, 70*time.Second, 74*time.Second, 5000, 1000)
	if c.ros.blocked[0][rosBlockBufferbloat] != 1 {
		t.Fatalf("blocked %v, want bufferbloat 1", c.ros.blocked[0])
	}
	c.dl.delayWindowCount = 0
	highLoad(c, t0, 74*time.Second, 90*time.Second, 190000)
	if len(act.writes) != 1 {
		t.Fatalf("writes %v without bufferbloat, want one step", act.writes)
	}
}

// The stats line: the counts of the period, then a new period.
func TestROS_StatsLine(t *testing.T) {
	c, _, t0, _ := newBaseCore(t)
	highLoad(c, t0, 46*time.Second, 62*time.Second, 190000) // one step up
	for i := 0; i < 10; i++ {
		c.HandlePing(PingResult{Reflector: "1.1.1.1", Timeout: i < 2, RTT: 20 * time.Millisecond, Timestamp: t0.Add(62*time.Second + time.Duration(i)*100*time.Millisecond)})
	}
	g := &rosReflectorGuard{replaced: 3, held: 1, lossEpisodes: 2}
	line := c.ROSStatsLine(g, t0.Add(15*time.Minute))
	for _, want := range []string{
		"stats since start: limit 220000/30000 kbps (dl/ul), RUNNING, gate open",
		"writes 1;", "up high 1, recover 0, full 0", "held bb 0, samples 0, grace 0, decay 0, up 1",
		"blocked 0;", "reflectors replaced 3, postponed 1, link loss 2", "pings 10, missed 2 (20.0%)",
	} {
		if !strings.Contains(line, want) {
			t.Errorf("stats line %q, no %q", line, want)
		}
	}
	line = c.ROSStatsLine(g, t0.Add(30*time.Minute))
	for _, want := range []string{"stats 15m:", "writes 0;", "up high 0,", "reflectors replaced 0, postponed 0, link loss 0", "pings 0, missed 0;"} {
		if !strings.Contains(line, want) {
			t.Errorf("second stats line %q, no %q", line, want)
		}
	}
}

// With the stats line, RUNNING <-> IDLE goes to the debug log and is
// counted.
func TestROS_QuietTransitions(t *testing.T) {
	c, _, t0, buf := newBaseCore(t)
	c.cfg.EnableSleepFunction = true
	lowLoad(c, t0, time.Second, time.Duration(c.cfg.SustainedIdleSleepThrS+3)*time.Second, 0, 0)
	if c.State() != StateIdle {
		t.Fatalf("state %s, want IDLE", c.State())
	}
	if strings.Contains(buf.String(), "state: RUNNING -> IDLE") {
		t.Fatalf("transition in the INFO log:\n%s", buf.String())
	}
	if c.ros.toIdle != 1 {
		t.Fatalf("toIdle %d, want 1", c.ros.toIdle)
	}
	c.ros.quiet = false
	c.HandleRate(RateStats{DlRateKbps: 50000, UlRateKbps: 1000, Timestamp: t0.Add(time.Hour)})
	if !strings.Contains(buf.String(), "state: IDLE -> RUNNING") || c.ros.toRunning != 1 {
		t.Fatalf("toRunning %d, log:\n%s", c.ros.toRunning, buf.String())
	}
}

// "N of M active reflectors": M is the pinger count, not the reflectors
// with a baseline.
func TestROS_DescribeActiveReflectors(t *testing.T) {
	c, _, t0 := newROSTestCore(t)
	for _, r := range []string{"a", "b", "c", "d", "e", "f", "g", "h", "i"} {
		c.reflectors[r] = &reflectorDelay{}
	}
	w := rosWhy{decays: 1, maxDeltaUs: 50000, thrUs: 40000, maxDeltaRefl: "a", overThr: map[string]int{"a": 1}}
	got := w.describe(c, DL, 220000, 200000, t0.Add(30*time.Second))
	want := fmt.Sprintf("of %d active reflectors", c.activeReflectors())
	if !strings.Contains(got, want) || !strings.Contains(got, "since the last change (30s)") {
		t.Fatalf("describe = %q, want %q", got, want)
	}
}

func TestROSConfig_StatsInterval(t *testing.T) {
	cfg := rosTestConfig()
	if got := cfg.RouterOS.statsInterval(); got != 15*time.Minute {
		t.Fatalf("default %v, want 15m", got)
	}
	for _, v := range []float64{-1, 0.5} {
		cfg := rosTestConfig()
		cfg.RouterOS.StatsIntervalMin = &v
		if err := cfg.RouterOS.validate(cfg); err == nil {
			t.Errorf("stats_interval_min %g accepted", v)
		}
	}
	zero := 0.0
	cfg.RouterOS.StatsIntervalMin = &zero
	if err := cfg.RouterOS.validate(cfg); err != nil {
		t.Fatalf("0 (off): %v", err)
	}
}

// down_max_steps: bufferbloat at the start of a load (achieved 100M, load
// 50%) wants 200M -> 80M; the write goes 2 steps down, the next cut needs a
// new decrease of the rate.
func TestROS_DownMaxSteps(t *testing.T) {
	for _, tc := range []struct {
		maxSteps int
		want     int
	}{{0, 80000}, {2, 160000}, {1, 180000}} {
		c, act, t0, buf := newBaseCore(t)
		c.ros.downMaxSteps = [2]int{tc.maxSteps, tc.maxSteps}
		ts := t0.Add(10 * time.Second)
		c.dl.shaperRateKbps = 75000 // achieved 100M x 0.75
		c.dl.lastBBTime = ts
		c.dl.delayWindowCount = 3
		c.rosAfterPing(PingResult{Reflector: "1.1.1.1", RTT: 90 * time.Millisecond, Timestamp: ts})
		if len(act.writes) != 1 || act.writes[0][0] != tc.want {
			t.Fatalf("down_max_steps %d: writes %v, want dl %d", tc.maxSteps, act.writes, tc.want)
		}
		if tc.maxSteps > 0 {
			if !strings.Contains(buf.String(), "down_max_steps") || c.ros.cuts[0] != (rosCuts{n: 1, steps: tc.maxSteps, maxSteps: tc.maxSteps, capped: 1}) {
				t.Fatalf("cuts %+v, log:\n%s", c.ros.cuts[0], buf.String())
			}
			// R follows the limit; without a new decrease, no next cut.
			if c.dl.shaperRateKbps != float64(tc.want) {
				t.Fatalf("rate %.0f, want %d", c.dl.shaperRateKbps, tc.want)
			}
			c.rosAfterPing(PingResult{Reflector: "1.1.1.1", RTT: 20 * time.Millisecond, Timestamp: ts.Add(3 * time.Second)})
			if len(act.writes) != 1 {
				t.Fatalf("writes %v without a new detection", act.writes)
			}
			// A new detection: the next cut, again at most N steps.
			ts2 := ts.Add(4 * time.Second)
			c.dl.shaperRateKbps = 75000
			c.dl.lastBBTime = ts2
			c.rosAfterPing(PingResult{Reflector: "1.1.1.1", RTT: 90 * time.Millisecond, Timestamp: ts2})
			if len(act.writes) != 2 || act.writes[1][0] != tc.want-tc.maxSteps*20000 {
				t.Fatalf("writes %v, want a second cut of %d steps", act.writes, tc.maxSteps)
			}
		}
	}
}

// down_max_steps_ul: in steps of the upload (5M), default down_max_steps.
func TestROS_DownMaxStepsUl(t *testing.T) {
	cfg := rosTestConfig()
	cfg.RouterOS.DownMaxSteps = 2
	if got := cfg.RouterOS.downMaxStepsUl(); got != 2 {
		t.Fatalf("default %d, want 2", got)
	}
	one := 1
	cfg.RouterOS.DownMaxStepsUl = &one
	act := &limitActuator{}
	c := NewCore(&cfg.Links[0], cfg, defaultMTU, defaultMTU, act, testLogger(t))
	c.EnableROS(cfg.RouterOS)
	t0 := time.Unix(1000, 0)
	c.Start(t0)
	c.ROSSync(true, 200000, 40000, false, t0)
	ts := t0.Add(10 * time.Second)
	c.ul.shaperRateKbps = 20000
	c.ul.lastBBTime = ts
	c.ul.delayWindowCount = 3
	c.rosAfterPing(PingResult{Reflector: "1.1.1.1", RTT: 90 * time.Millisecond, Timestamp: ts})
	if len(act.writes) != 1 || act.writes[0] != [2]int{200000, 35000} {
		t.Fatalf("writes %v, want [[200000 35000]] (1 step of 5M)", act.writes)
	}
	neg := -1
	cfg.RouterOS.DownMaxStepsUl = &neg
	if err := cfg.RouterOS.validate(cfg); err == nil {
		t.Fatal("down_max_steps_ul -1 accepted")
	}
}

// down_grace_s: bufferbloat in the first seconds of high load (the TCP
// slow start of a speed test) does not decrease the limit; later it does.
func TestROS_DownGrace(t *testing.T) {
	c, act, t0, buf := newBaseCore(t)
	c.ros.downGrace = 4 * time.Second
	c.dl.shaperRateKbps = 200000
	bb := func(at time.Duration) {
		ts := t0.Add(at)
		c.dl.shaperRateKbps = 150000
		c.dl.lastBBTime = ts
		c.dl.delayWindowCount = 6
		c.rosAfterPing(PingResult{Reflector: "1.1.1.1", RTT: 250 * time.Millisecond, Timestamp: ts})
	}
	highLoad(c, t0, 10*time.Second, 11*time.Second, 290000) // the episode starts at 10 s
	bb(11 * time.Second)
	bb(13 * time.Second)
	if len(act.writes) != 0 || c.ros.graceHeld != 2 || c.dl.shaperRateKbps != 200000 {
		t.Fatalf("writes %v graceHeld %d rate %.0f in the grace", act.writes, c.ros.graceHeld, c.dl.shaperRateKbps)
	}
	if n := strings.Count(buf.String(), "decrease held: bufferbloat"); n != 1 {
		t.Fatalf("%d log lines of the grace, want 1:\n%s", n, buf.String())
	}
	highLoad(c, t0, 11*time.Second, 15*time.Second, 290000)
	bb(15 * time.Second)
	if len(act.writes) != 1 || act.writes[0][0] != 140000 {
		t.Fatalf("writes %v after the grace, want a cut", act.writes)
	}
	// Without high load (no episode), no grace.
	c2, act2, t2, _ := newBaseCore(t)
	c2.ros.downGrace = 4 * time.Second
	c2.dl.shaperRateKbps = 150000
	c2.dl.lastBBTime = t2.Add(time.Second)
	c2.dl.delayWindowCount = 6
	c2.rosAfterPing(PingResult{Reflector: "1.1.1.1", RTT: 250 * time.Millisecond, Timestamp: t2.Add(time.Second)})
	if len(act2.writes) != 1 {
		t.Fatalf("writes %v without high load, want a cut", act2.writes)
	}
}

// eofAPI fails the first n commands with EOF (a broken session).
type eofAPI struct {
	fakeROSAPI
	fails int
	sets  []string
}

func (f *eofAPI) Run(args ...string) ([]map[string]string, error) {
	if f.fails > 0 {
		f.fails--
		return nil, io.EOF
	}
	if args[0] == "/queue/simple/set" {
		f.sets = append(f.sets, args[2])
	}
	return f.fakeROSAPI.Run(args...)
}

// After EOF the write reconnects and tries once more.
func TestROSLink_WriteRetry(t *testing.T) {
	cfg := rosTestConfig().RouterOS
	var buf bytes.Buffer
	logger, _ := newLogger(false, "", 0, &buf)
	api := &eofAPI{fakeROSAPI: fakeROSAPI{limit: "30M/200M"}, fails: 1}
	r := &rosLink{cfg: cfg, name: "lte", logger: logger, writeAPI: api, queueID: "*1"}
	if err := r.writeLimit("30000000/200000000"); err != nil {
		t.Fatalf("write after one EOF: %v", err)
	}
	if len(api.sets) != 1 || !strings.Contains(buf.String(), "reconnecting, one more try") || !strings.Contains(buf.String(), "set after a reconnect") {
		t.Fatalf("sets %v log:\n%s", api.sets, buf.String())
	}
	api.fails = 2
	if err := r.writeLimit("30000000/200000000"); err == nil {
		t.Fatal("two EOFs: no error")
	}
}

// The time of the stepper does not go back: a write from an event with an
// older time (a slow read of the counters) does not open min_write_interval_s
// for the next event (03.12 23:02: two writes in 150 ms).
func TestROS_ClockMonotonic(t *testing.T) {
	c, act, t0, _ := newBaseCore(t)
	c.dl.shaperRateKbps = 200000
	c.rosFlush(t0.Add(10 * time.Second)) // a ping: no change
	c.dl.shaperRateKbps = 150000         // bufferbloat on a late sample
	c.dl.lastBBTime = t0.Add(8 * time.Second)
	c.ros.why[0].bbDecreases = 1
	c.rosFlush(t0.Add(8 * time.Second))
	if len(act.writes) != 1 || c.ros.lastWrite != t0.Add(10*time.Second) {
		t.Fatalf("writes %v lastWrite %v, want one write at 10 s", act.writes, c.ros.lastWrite.Sub(t0))
	}
	c.dl.shaperRateKbps = 100000
	c.ros.why[0].bbDecreases = 1
	c.rosFlush(t0.Add(10200 * time.Millisecond))
	if len(act.writes) != 1 {
		t.Fatalf("writes %v 0.2 s after the write", act.writes)
	}
	c.rosFlush(t0.Add(12 * time.Second))
	if len(act.writes) != 2 {
		t.Fatalf("writes %v after min_write_interval_s", act.writes)
	}
}

// min_write_interval_s counts from the end of a write: a write that
// blocked the loop for 2 s (its event at 50 s, the end at 52 s) does not let
// a ping received meanwhile (51 s) or right after it write at once
// (03.12 23:18: 18 ms).
func TestROS_WriteIntervalFromWriteEnd(t *testing.T) {
	c, act, t0, _ := newBaseCore(t)
	c.ros.minHigh = [2]time.Duration{}
	act.end = t0.Add(52 * time.Second)
	highLoad(c, t0, 50*time.Second, 50500*time.Millisecond, 190000) // the step up at 50 s
	if len(act.writes) != 1 || act.writes[0][0] != 220000 || c.ros.lastWrite != act.end {
		t.Fatalf("writes %v lastWrite %v, want the step up, lastWrite 52 s", act.writes, c.ros.lastWrite.Sub(t0))
	}
	bb := func(at time.Duration) {
		ts := t0.Add(at)
		c.dl.shaperRateKbps = 150000
		c.dl.lastBBTime = ts
		c.dl.delayWindowCount = 3
		c.rosAfterPing(PingResult{Reflector: "1.1.1.1", RTT: 250 * time.Millisecond, Timestamp: ts})
	}
	bb(51 * time.Second)
	bb(52020 * time.Millisecond)
	if len(act.writes) != 1 {
		t.Fatalf("writes %v right after the write", act.writes)
	}
	bb(54 * time.Second)
	if len(act.writes) != 2 {
		t.Fatalf("writes %v after min_write_interval_s from the end", act.writes)
	}
}

// up_block_window (default 2): no step up with 2 of 6 pings over the
// threshold; 0: bufferbloat_detection_thr.
func TestROS_UpBlockWindow(t *testing.T) {
	c, act, t0, _ := newBaseCore(t)
	c.ros.minHigh = [2]time.Duration{}
	if c.ros.upBlockWindow != 2 {
		t.Fatalf("default %d, want 2", c.ros.upBlockWindow)
	}
	c.dl.delayWindowCount = 2
	highLoad(c, t0, 50*time.Second, 55*time.Second, 190000)
	if len(act.writes) != 0 {
		t.Fatalf("writes %v with 2/6 over the threshold", act.writes)
	}
	if c.ros.upWinHeld != 1 {
		t.Fatalf("upWinHeld %d, want 1 (one hold)", c.ros.upWinHeld)
	}
	c.dl.delayWindowCount = 1
	highLoad(c, t0, 55*time.Second, 56*time.Second, 190000)
	if len(act.writes) != 1 {
		t.Fatalf("writes %v with 1/6, want the step", act.writes)
	}
	r := rosTestConfig().RouterOS
	zero, seven := 0, 7
	r.UpBlockWindow = &zero
	if got := r.upBlockWindow(3); got != 3 {
		t.Fatalf("0: %d, want thr 3", got)
	}
	cfg := rosTestConfig()
	cfg.RouterOS.UpBlockWindow = &seven
	if err := cfg.RouterOS.validate(cfg); err == nil {
		t.Fatal("up_block_window 7 > window 6 accepted")
	}
}

// A throughput sample that covers the time before a decrease is measured
// against the old limit (03.12 23:39:27: "load 187%" at 40M).
func TestROS_LoadAfterDecrease(t *testing.T) {
	c, act, t0, buf := newBaseCore(t)
	c.ros.sampleSpan = 1200 * time.Millisecond
	ts := t0.Add(10 * time.Second)
	c.ul.shaperRateKbps = 20000
	c.ul.lastBBTime = ts
	c.ul.delayWindowCount = 3
	c.rosAfterPing(PingResult{Reflector: "1.1.1.1", RTT: 90 * time.Millisecond, Timestamp: ts})
	if len(act.writes) != 1 || act.writes[0][1] != 20000 {
		t.Fatalf("writes %v, want UL 30M -> 20M", act.writes)
	}
	if !strings.Contains(buf.String(), "achieved") || !strings.Contains(buf.String(), "no high load") {
		t.Fatalf("log:\n%s", buf.String())
	}
	c.HandleRate(RateStats{DlRateKbps: 1000, UlRateKbps: 28000, Timestamp: ts.Add(800 * time.Millisecond)})
	if got := c.ul.loadPercent; got < 0.93 || got > 0.94 {
		t.Fatalf("load %.2f in the sample over the change, want 28/30", got)
	}
	c.HandleRate(RateStats{DlRateKbps: 1000, UlRateKbps: 19000, Timestamp: ts.Add(2 * time.Second)})
	if got := c.ul.loadPercent; got != 0.95 {
		t.Fatalf("load %.2f after the change, want 19/20", got)
	}
}

// The episode of down_grace_s starts at down_grace_min_load_pct, below
// high_load_thr (04.12 00:13: bufferbloat at a load of 50%, "no high
// load", 200 -> 160M). With the threshold at high_load_thr, the cut goes.
func TestROS_DownGraceMinLoad(t *testing.T) {
	for _, tc := range []struct {
		minLoad float64 // fraction; 0: high_load_thr
		writes  int
	}{{0.3, 0}, {0, 1}} {
		c, act, t0, buf := newBaseCore(t)
		c.ros.downGrace = 4 * time.Second
		c.ros.graceMinLoad = tc.minLoad
		if tc.minLoad == 0 {
			c.ros.graceMinLoad = c.cfg.HighLoadThr
		}
		highLoad(c, t0, 10*time.Second, 11*time.Second, 100000) // 50% of 200M
		if !c.ros.high[0].since.IsZero() {
			t.Fatal("high load at 50%")
		}
		ts := t0.Add(11 * time.Second)
		c.dl.shaperRateKbps = 150000
		c.dl.lastBBTime = ts
		c.dl.delayWindowCount = 6
		c.rosAfterPing(PingResult{Reflector: "1.1.1.1", RTT: 250 * time.Millisecond, Timestamp: ts})
		if len(act.writes) != tc.writes {
			t.Fatalf("min load %.2f: writes %v, want %d\n%s", tc.minLoad, act.writes, tc.writes, buf.String())
		}
		if tc.writes == 0 && !strings.Contains(buf.String(), "after the start of load >= 30% < down_grace_s 4s") {
			t.Fatalf("no grace line:\n%s", buf.String())
		}
	}
}

func TestROS_GraceMinLoadConfig(t *testing.T) {
	r := &RouterOSConfig{DownMinLoadPct: 30}
	if v := r.graceMinLoad(0.75); v != 0.3 {
		t.Fatalf("default %v, want down_min_load_pct", v)
	}
	x := 40.0
	r.DownGraceMinLoadPct = &x
	if v := r.graceMinLoad(0.75); v != 0.4 {
		t.Fatalf("set %v", v)
	}
	x = 0
	if v := r.graceMinLoad(0.75); v != 0.75 {
		t.Fatalf("0: %v, want high_load_thr", v)
	}
}

// A sample over 120% of the limit is a spike; isolated: the next sample is
// below high_load_thr (04.12 08:43:02: 414 Mbit/s at 240M).
func TestROS_LoadSpikes(t *testing.T) {
	c, _, t0, _ := newBaseCore(t)
	thr := c.cfg.HighLoadThr
	// 188% (next 50%: isolated), 150% (next 145%), 145% (next at thr), 130% at the end.
	for _, load := range []float64{0.75, 1.88, 0.5, 0.95, 1.5, 1.45, thr, 0.9, 1.3} {
		c.ros.spikes[0].add(load, thr)
	}
	sp := c.ros.spikes[0]
	if sp.n != 4 || sp.isolated != 1 || sp.max != 1.88 {
		t.Fatalf("spikes %+v, want 4, isolated 1, max 188%%", sp)
	}
	line := c.ROSStatsLine(nil, t0.Add(10*time.Second))
	if !strings.Contains(line, "; load spikes dl 4 (isolated 1), max 188%, ul 0") {
		t.Fatalf("stats line %q", line)
	}
	c.ros.spikes[0].add(0.5, thr) // the pending spike of 130%: isolated
	if line := c.ROSStatsLine(nil, t0.Add(20*time.Second)); !strings.Contains(line, "; load spikes dl 0, ul 0") || c.ros.spikes[0].isolated != 2 {
		t.Fatalf("second stats line %q, spikes %+v", line, c.ros.spikes[0])
	}
}
