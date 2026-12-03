// SPDX-License-Identifier: GPL-2.0

package main

import (
	"os"
	"path/filepath"
	"strings"
	"testing"
	"time"
)

// limitActuator is a fakeActuator that also writes limits.
type limitActuator struct {
	fakeActuator
	writes [][2]int
	fail   bool
	end    time.Time
}

// LimitWriteEnd implements limitWriteClock: end, if set (zero: no clock).
func (a *limitActuator) LimitWriteEnd() time.Time { return a.end }

func (a *limitActuator) SetLimit(dl, ul int) bool {
	a.writes = append(a.writes, [2]int{dl, ul})
	return !a.fail
}

func rosTestConfig() *Config {
	cfg := testConfig()
	l := &cfg.Links[0]
	l.Download.Adjust, l.Upload.Adjust = true, true
	l.Download.MinRateKbps, l.Download.BaseRateKbps, l.Download.MaxRateKbps = 80000, 200000, 300000
	l.Upload.MinRateKbps, l.Upload.BaseRateKbps, l.Upload.MaxRateKbps = 20000, 30000, 50000
	cfg.RouterOS = &RouterOSConfig{User: "autorate", UpOnlyHighLoad: true}
	if err := cfg.finishRouterOS(); err != nil {
		panic(err)
	}
	return cfg
}

func newROSTestCore(t *testing.T) (*Core, *limitActuator, time.Time) {
	t.Helper()
	cfg := rosTestConfig()
	act := &limitActuator{}
	c := NewCore(&cfg.Links[0], cfg, defaultMTU, defaultMTU, act, testLogger(t))
	c.EnableROS(cfg.RouterOS)
	t0 := time.Unix(1000, 0)
	c.Start(t0)
	c.ROSSync(true, 210000, 30000, false, t0)
	return c, act, t0
}

func TestROS_NoWriteBeforeSync(t *testing.T) {
	cfg := rosTestConfig()
	act := &limitActuator{}
	c := NewCore(&cfg.Links[0], cfg, defaultMTU, defaultMTU, act, testLogger(t))
	c.EnableROS(cfg.RouterOS)
	t0 := time.Unix(1000, 0)
	c.Start(t0)
	c.dl.shaperRateKbps = 100000
	c.rosFlush(t0.Add(10 * time.Second))
	if len(act.writes) != 0 || len(act.rates) != 0 {
		t.Fatalf("writes before the sync: %v %v", act.writes, act.rates)
	}
}

func TestROS_SyncTakesLimitOver(t *testing.T) {
	c, act, _ := newROSTestCore(t)
	if c.dl.shaperRateKbps != 210000 || c.ul.shaperRateKbps != 30000 {
		t.Fatalf("rates %v/%v, want 210000/30000", c.dl.shaperRateKbps, c.ul.shaperRateKbps)
	}
	if len(act.writes) != 0 {
		t.Fatalf("writes: %v", act.writes)
	}
}

func TestROS_DownSeveralStepsAndMinInterval(t *testing.T) {
	c, act, t0 := newROSTestCore(t)
	// The algorithm decreases far below the limit: one write, floor to
	// the step (several steps at once).
	c.dl.shaperRateKbps = 147000
	c.rosFlush(t0.Add(100 * time.Millisecond))
	if len(act.writes) != 1 || act.writes[0] != [2]int{140000, 30000} {
		t.Fatalf("writes %v, want [[140000 30000]]", act.writes)
	}
	if c.dl.shaperRateKbps != 140000 {
		t.Fatalf("R = %v, want 140000 (synced to the limit)", c.dl.shaperRateKbps)
	}
	// A next decrease waits min_write_interval_s (2 s).
	c.dl.shaperRateKbps = 119000
	c.rosFlush(t0.Add(1 * time.Second))
	if len(act.writes) != 1 {
		t.Fatalf("write before min_write_interval_s: %v", act.writes)
	}
	c.rosFlush(t0.Add(2200 * time.Millisecond))
	if len(act.writes) != 2 || act.writes[1] != [2]int{100000, 30000} {
		t.Fatalf("writes %v, want second [100000 30000]", act.writes)
	}
}

func TestROS_DownNotBelowMin(t *testing.T) {
	c, act, t0 := newROSTestCore(t)
	c.dl.shaperRateKbps = 10000
	c.rosFlush(t0.Add(time.Second))
	if len(act.writes) != 1 || act.writes[0][0] != 80000 {
		t.Fatalf("writes %v, want dl 80000", act.writes)
	}
}

func TestROS_UpOneStepAfterIntervalAtHighLoad(t *testing.T) {
	c, act, t0 := newROSTestCore(t)
	// The limit 210000 is not on the step: the next step is 220000.
	high := func(at time.Time) {
		c.HandleRate(RateStats{DlRateKbps: 200000, UlRateKbps: 1000, Timestamp: at})
	}
	c.dl.shaperRateKbps = 290000
	high(t0.Add(10 * time.Second))
	if len(act.writes) != 0 {
		t.Fatalf("increase before up_interval_s: %v", act.writes)
	}
	if c.dl.shaperRateKbps != 220000 {
		t.Fatalf("R = %v, want 220000 (one step above the limit)", c.dl.shaperRateKbps)
	}
	high(t0.Add(46 * time.Second))
	if len(act.writes) != 1 || act.writes[0] != [2]int{220000, 30000} {
		t.Fatalf("writes %v, want [[220000 30000]]", act.writes)
	}
	// The next step waits up_interval_s again.
	c.dl.shaperRateKbps = 260000
	high(t0.Add(60 * time.Second))
	if len(act.writes) != 1 {
		t.Fatalf("second increase too early: %v", act.writes)
	}
	c.dl.shaperRateKbps = 260000
	high(t0.Add(92 * time.Second))
	if len(act.writes) != 2 || act.writes[1][0] != 240000 {
		t.Fatalf("writes %v, want second dl 240000", act.writes)
	}
}

func TestROS_NoUpAtLowLoad(t *testing.T) {
	c, act, t0 := newROSTestCore(t)
	c.dl.shaperRateKbps = 290000
	// 100 of 210 Mbit/s: below high_load_thr (0.75) against the limit.
	c.HandleRate(RateStats{DlRateKbps: 100000, UlRateKbps: 1000, Timestamp: t0.Add(60 * time.Second)})
	if len(act.writes) != 0 {
		t.Fatalf("increase at low load: %v", act.writes)
	}
}

func TestROS_LoadAgainstAppliedLimit(t *testing.T) {
	c, _, t0 := newROSTestCore(t)
	c.dl.shaperRateKbps = 215000 // between the steps: no write
	c.HandleRate(RateStats{DlRateKbps: 105000, UlRateKbps: 15000, Timestamp: t0.Add(time.Second)})
	if c.dl.loadPercent != 0.5 || c.ul.loadPercent != 0.5 {
		t.Fatalf("load %v/%v, want 0.5/0.5 (against 210000/30000)", c.dl.loadPercent, c.ul.loadPercent)
	}
}

func TestROS_FailedWriteChangesNothing(t *testing.T) {
	c, act, t0 := newROSTestCore(t)
	act.fail = true
	c.dl.shaperRateKbps = 150000
	c.rosFlush(t0.Add(time.Second))
	if len(act.writes) != 1 {
		t.Fatalf("writes %v", act.writes)
	}
	if dl, ul := c.ROSApplied(); dl != 210000 || ul != 30000 {
		t.Fatalf("applied %d/%d after a failed write, want 210000/30000", dl, ul)
	}
	if c.dl.shaperRateKbps != 210000 {
		t.Fatalf("R = %v after a failed write, want 210000", c.dl.shaperRateKbps)
	}
	// The next try waits min_write_interval_s.
	c.dl.shaperRateKbps = 150000
	c.rosFlush(t0.Add(1500 * time.Millisecond))
	if len(act.writes) != 1 {
		t.Fatalf("retry too early: %v", act.writes)
	}
}

func TestROS_GateClosedNoWrites(t *testing.T) {
	c, act, t0 := newROSTestCore(t)
	c.ROSSync(false, 0, 0, false, t0.Add(time.Second))
	c.dl.shaperRateKbps = 100000
	c.rosFlush(t0.Add(10 * time.Second))
	if len(act.writes) != 0 {
		t.Fatalf("writes with a closed gate: %v", act.writes)
	}
	if c.dl.shaperRateKbps != 210000 {
		t.Fatalf("R = %v with a closed gate, want 210000", c.dl.shaperRateKbps)
	}
	// The gate opens again with the limit of the failover script.
	c.reflectors["1.1.1.1"] = &reflectorDelay{baselineUs: 50000}
	c.ROSSync(true, 210000, 30000, true, t0.Add(20*time.Second))
	if len(c.reflectors) != 0 {
		t.Fatalf("baselines not reset: %v", c.reflectors)
	}
	c.dl.shaperRateKbps = 190000
	c.rosFlush(t0.Add(21 * time.Second))
	if len(act.writes) != 1 || act.writes[0][0] != 180000 {
		t.Fatalf("writes %v, want dl 180000", act.writes)
	}
}

func TestROS_DownHysteresis(t *testing.T) {
	c, act, t0 := newROSTestCore(t)
	c.ros.downHysteresisKbp = 5000
	c.dl.shaperRateKbps = 207000
	c.rosFlush(t0.Add(time.Second))
	if len(act.writes) != 0 {
		t.Fatalf("write within the hysteresis: %v", act.writes)
	}
	c.dl.shaperRateKbps = 204000
	c.rosFlush(t0.Add(time.Second))
	if len(act.writes) != 1 || act.writes[0][0] != 200000 {
		t.Fatalf("writes %v, want dl 200000", act.writes)
	}
}

func TestROS_UploadStep(t *testing.T) {
	c, act, t0 := newROSTestCore(t)
	c.ul.shaperRateKbps = 23000
	c.rosFlush(t0.Add(time.Second))
	if len(act.writes) != 1 || act.writes[0] != [2]int{210000, 20000} {
		t.Fatalf("writes %v, want [[210000 20000]]", act.writes)
	}
}

func TestROSConfig_StepMultiples(t *testing.T) {
	cfg := rosTestConfig()
	cfg.Links[0].Download.BaseRateKbps = 210000
	if err := cfg.finishRouterOS(); err == nil {
		t.Fatal("base_rate_kbps not on the step: no error")
	}
}

func TestParseMaxLimit(t *testing.T) {
	for _, tc := range []struct {
		in     string
		dl, ul int
		bad    bool
	}{
		{"30000000/210000000", 210000, 30000, false},
		{"30M/210M", 210000, 30000, false},
		{"5000k/20000k", 20000, 5000, false},
		{"0/0", 0, 0, false},
		{"30M", 0, 0, true},
		{"x/y", 0, 0, true},
	} {
		dl, ul, err := parseMaxLimit(tc.in)
		if (err != nil) != tc.bad || dl != tc.dl || ul != tc.ul {
			t.Errorf("parseMaxLimit(%q) = %d, %d, %v", tc.in, dl, ul, err)
		}
	}
	if s := formatMaxLimit(210000, 30000); s != "30000000/210000000" {
		t.Errorf("formatMaxLimit = %q", s)
	}
}

func TestROSRouteInterface(t *testing.T) {
	for in, want := range map[string]string{
		"10.1.2.3%ether1":                 "ether1",
		"192.168.3.1%ether2":              "ether2",
		"10.1.2.3%ether1,10.1.2.4%ether2": "ether1",
		"":                                "",
		"10.1.2.3":                        "",
	} {
		if got := rosRouteInterface(in); got != want {
			t.Errorf("rosRouteInterface(%q) = %q, want %q", in, got, want)
		}
	}
}

// fakeROSAPI answers the commands of the gate and the queue.
type fakeROSAPI struct {
	gw    string
	limit string
}

func (f *fakeROSAPI) Run(args ...string) ([]map[string]string, error) {
	switch args[0] {
	case "/ip/route/print":
		if f.gw == "" {
			return nil, nil
		}
		return []map[string]string{{"immediate-gw": f.gw, "distance": "1"}}, nil
	case "/queue/simple/print":
		return []map[string]string{{".id": "*1", "max-limit": f.limit}}, nil
	}
	return nil, nil
}
func (f *fakeROSAPI) Close() {}

func TestROSLink_Gate(t *testing.T) {
	cfg := rosTestConfig().RouterOS
	api := &fakeROSAPI{gw: "10.0.0.1%ether1", limit: "30M/210M"}
	r := &rosLink{cfg: cfg, name: "lte", logger: testLogger(t), readAPI: api, events: make(chan rosEvent, 10)}
	ctx := t.Context()
	t0 := time.Unix(1000, 0)
	next := func() rosEvent {
		t.Helper()
		select {
		case ev := <-r.events:
			return ev
		default:
			t.Fatal("no event")
			return rosEvent{}
		}
	}
	none := func() {
		t.Helper()
		select {
		case ev := <-r.events:
			t.Fatalf("unexpected event %+v", ev)
		default:
		}
	}

	r.checkGate(ctx, t0)
	if ev := next(); ev.kind != rosEvSync || !ev.open || ev.dl != 210000 || ev.ul != 30000 {
		t.Fatalf("start: %+v", ev)
	}
	r.checkGate(ctx, t0.Add(5*time.Second))
	if ev := next(); ev.kind != rosEvObserve || ev.dl != 210000 {
		t.Fatalf("observe: %+v", ev)
	}
	// Failover to WAN2.
	api.gw, api.limit = "192.168.3.1%ether2", "10M/100M"
	r.checkGate(ctx, t0.Add(10*time.Second))
	if ev := next(); ev.kind != rosEvSync || ev.open {
		t.Fatalf("failover: %+v", ev)
	}
	r.checkGate(ctx, t0.Add(15*time.Second))
	none()
	// LTE again: the gate opens after resume_delay_s (20 s).
	api.gw = "10.0.0.9%ether1"
	r.checkGate(ctx, t0.Add(20*time.Second))
	none()
	api.limit = "30M/210M"
	r.checkGate(ctx, t0.Add(40*time.Second))
	if ev := next(); ev.kind != rosEvSync || !ev.open || !ev.reset || ev.dl != 210000 {
		t.Fatalf("resume: %+v", ev)
	}
}

// A recording of the RouterOS mode has the ros events, and the command
// replay reads it.
func TestROS_RecordAndReplay(t *testing.T) {
	cfg := rosTestConfig()
	path := filepath.Join(t.TempDir(), "rec.jsonl")
	t0 := time.Unix(1000, 0)
	rec, err := newRecorderAt(path, 0, cfg, t0, testLogger(t))
	if err != nil {
		t.Fatal(err)
	}
	act := &limitActuator{}
	rc := NewRecordingCore(&cfg.Links[0], cfg, defaultMTU, defaultMTU, act, rec, testLogger(t))
	rc.Core().EnableROS(cfg.RouterOS)
	rc.Start(t0)
	rc.ROSSync(true, 210000, 30000, false, t0)
	rc.Core().dl.shaperRateKbps = 150000
	rc.HandleRate(RateStats{DlRateKbps: 140000, UlRateKbps: 1000, Timestamp: t0.Add(time.Second)})
	rc.HandleRate(RateStats{DlRateKbps: 140000, UlRateKbps: 1000, Timestamp: t0.Add(3600 * time.Second)})
	if err := rec.Close(); err != nil {
		t.Fatal(err)
	}
	data, err := os.ReadFile(path)
	if err != nil {
		t.Fatal(err)
	}
	for _, want := range []string{`"type":"ros_sync"`, `"type":"ros_write"`, `"ok":true`} {
		if !strings.Contains(string(data), want) {
			t.Errorf("recording has no %s", want)
		}
	}
	if strings.Contains(string(data), `"password"`) {
		t.Error("recording has the password key")
	}

	recd, err := replayROSRecorded(path)
	if err != nil {
		t.Fatal(err)
	}
	if recd.writes != 1 || recd.down != 1 {
		t.Fatalf("recorded: %+v", recd)
	}
	res, err := replayROS(path, newReplayVariant(nil))
	if err != nil {
		t.Fatal(err)
	}
	if res.writes != 0 {
		// The replay does not set R: without pings, Core does not
		// decrease. The replay must run without errors and without writes.
		t.Fatalf("replay writes: %+v", res)
	}
	if res.hours < 0.99 {
		t.Fatalf("replay hours %v", res.hours)
	}
}

func TestROSConfig_NoPingInterface(t *testing.T) {
	cfg := rosTestConfig()
	cfg.Links[0].PingInterfaceName = "ether1"
	if err := cfg.finishRouterOS(); err != nil {
		t.Fatal(err)
	}
	if cfg.Links[0].PingInterfaceName != "" {
		t.Fatalf("ping_interface %q in the routeros mode", cfg.Links[0].PingInterfaceName)
	}
	cfg.PingInterfaceName = "ether1"
	if err := cfg.finishRouterOS(); err == nil {
		t.Fatal("top-level ping_interface: no error")
	}
}

// The log of a write tells the cause: bufferbloat with the reflectors
// above the threshold.
func TestROS_WhyBufferbloat(t *testing.T) {
	c, act, t0 := newROSTestCore(t)
	c.lastPingOWD = true
	ts := t0.Add(time.Second)
	c.dl.lastHighDelay = true
	c.dl.lastDeltaUs = 48000
	c.dl.lastBBTime = ts
	c.dl.delayWindowCount = 4
	c.dl.shaperRateKbps = 150000
	c.rosAfterPing(PingResult{Reflector: "1.1.1.1", RTT: 90 * time.Millisecond, Timestamp: ts})
	if len(act.writes) != 1 {
		t.Fatalf("writes %v", act.writes)
	}
	// The causes are cleared after the write; check the text before.
	w := rosWhy{bbDecreases: 1, windowCount: 4, maxDeltaUs: 48000, thrUs: 30000, maxDeltaRefl: "1.1.1.1",
		maxDeltaRTT: 90 * time.Millisecond, owdPings: 1, overThr: map[string]int{"1.1.1.1": 1}}
	got := w.describe(c, DL, 200000, 140000, time.Time{})
	for _, want := range []string{"bufferbloat", "1 decreases", "max delta 48.0 ms > thr 30.0 ms", "1.1.1.1×1", "OWD 1"} {
		if !strings.Contains(got, want) {
			t.Errorf("describe = %q, no %q", got, want)
		}
	}
	if c.ros.why[0].bbDecreases != 0 {
		t.Fatalf("causes not cleared after the write: %+v", c.ros.why[0])
	}
}
