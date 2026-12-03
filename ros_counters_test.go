// SPDX-License-Identifier: GPL-2.0

package main

import (
	"bytes"
	"context"
	"strconv"
	"strings"
	"testing"
	"time"
)

func TestCounterKbps(t *testing.T) {
	// 100 Mbit/s: 12.5 MB in 1 s, 6.25 MB in 0.5 s.
	if got := counterKbps(12_500_000, 1); got != 100000 {
		t.Fatalf("1 s: %v kbps, want 100000", got)
	}
	if got := counterKbps(6_250_000, 0.5); got != 100000 {
		t.Fatalf("0.5 s: %v kbps, want 100000", got)
	}
}

// counterAPI: rx-byte grows by dlBps/8 each second of the clock, tx by
// ulBps/8; monitor-traffic reports monRx/monTx.
type counterAPI struct {
	now          *time.Time
	t0           time.Time
	dlBps, ulBps int64
	monRx, monTx int64
}

func (a *counterAPI) Run(args ...string) ([]map[string]string, error) {
	sec := a.now.Sub(a.t0).Seconds()
	switch args[0] {
	case "/interface/print":
		return []map[string]string{{
			"rx-byte": strconv.FormatInt(int64(sec*float64(a.dlBps/8)), 10),
			"tx-byte": strconv.FormatInt(int64(sec*float64(a.ulBps/8)), 10),
		}}, nil
	case "/queue/simple/print":
		// The queue passes half of the interface rate.
		return []map[string]string{{
			"bytes": strconv.FormatInt(int64(sec*float64(a.ulBps/16)), 10) + "/" + strconv.FormatInt(int64(sec*float64(a.dlBps/16)), 10),
		}}, nil
	case "/interface/monitor-traffic":
		return []map[string]string{{
			"rx-bits-per-second": strconv.FormatInt(a.monRx, 10),
			"tx-bits-per-second": strconv.FormatInt(a.monTx, 10),
		}}, nil
	}
	return nil, nil
}
func (a *counterAPI) Close() {}

// The command "counters": the same rates as monitor-traffic for counters
// that match, and the ratio when they do not.
func TestROSCompareCounters(t *testing.T) {
	t0 := time.Unix(1000, 0)
	now := t0
	api := &counterAPI{now: &now, t0: t0, dlBps: 200_000_000, ulBps: 40_000_000, monRx: 100_000_000, monTx: 20_000_000}
	var out bytes.Buffer
	err := rosCompareCounters(api, "ether1", "wan", time.Second, 1500*time.Millisecond, 5, &out, func() time.Time { return now }, func(d time.Duration) { now = now.Add(d) })
	if err != nil {
		t.Fatal(err)
	}
	s := out.String()
	for _, want := range []string{"200.0", "40.0", "mean: counters rx 200.0 tx 40.0; monitor-traffic rx 100.0 tx 20.0; ratio counters/monitor rx 2.00 tx 2.00; queue dl 100.0 ul 20.0"} {
		if !strings.Contains(s, want) {
			t.Fatalf("no %q in:\n%s", want, s)
		}
	}
	for _, in := range []struct {
		s    string
		want int64
	}{{"123456", 123456}, {"98.5Mbps", 98_500_000}, {"512kbps", 512_000}} {
		if got, err := parseRate(in.s); err != nil || got != in.want {
			t.Errorf("parseRate(%q) = %d, %v; want %d", in.s, got, err, in.want)
		}
	}
}

type queueBytesAPI struct{ bytes string }

func (a *queueBytesAPI) Run(args ...string) ([]map[string]string, error) {
	if args[0] == "/queue/simple/print" {
		return []map[string]string{{"bytes": a.bytes}}, nil
	}
	return []map[string]string{{"rx-byte": "111", "tx-byte": "222"}}, nil
}
func (a *queueBytesAPI) Close() {}

// counters_source queue: the bytes of the simple queue (UL/DL as
// max-limit); interface: rx-byte/tx-byte.
func TestROSCountersSource(t *testing.T) {
	cfg := rosTestConfig()
	if cfg.RouterOS.CountersSource != "monitor" {
		t.Fatalf("default %q", cfg.RouterOS.CountersSource)
	}
	api := &queueBytesAPI{bytes: "5000/90000"}
	r := &rosLink{cfg: cfg.RouterOS, readAPI: api}
	cfg.RouterOS.CountersSource = "interface"
	if rx, tx, err := r.readCounters(); err != nil || rx != 111 || tx != 222 {
		t.Fatalf("interface: %d %d %v", rx, tx, err)
	}
	cfg.RouterOS.CountersSource = "queue"
	if err := cfg.RouterOS.validate(cfg); err != nil {
		t.Fatal(err)
	}
	if rx, tx, err := r.readCounters(); err != nil || rx != 90000 || tx != 5000 {
		t.Fatalf("queue: dl %d ul %d %v, want 90000/5000", rx, tx, err)
	}
	api.bytes = "bad"
	if _, _, err := r.readCounters(); err == nil {
		t.Fatal("bad bytes accepted")
	}
	// monitor: counters_interval_ms has no effect, and the config is valid.
	cfg.RouterOS.CountersSource, cfg.RouterOS.CountersIntervalMs = "monitor", 500
	if err := cfg.RouterOS.validate(cfg); err != nil || len(cfg.Warnings()) != 0 {
		t.Fatalf("monitor with counters_interval_ms 500: %v %v", err, cfg.Warnings())
	}
	cfg.RouterOS.CountersSource = "x"
	if err := cfg.RouterOS.validate(cfg); err == nil {
		t.Fatal("counters_source x accepted")
	}
}

// The window: counters that RouterOS updates in portions each 1 s (rate
// 1000 units/s), read each 500 ms. One difference gives 0 or 2000; a
// window of 2 s gives 1000; a counter that went back starts it again.
func TestROSCounterWindow(t *testing.T) {
	t0 := time.Unix(1000, 0)
	counter := func(d time.Duration) float64 { return 1000 * float64(int(d.Seconds())) }
	single := rosCounterWindow{window: 500 * time.Millisecond}
	win := rosCounterWindow{window: 2 * time.Second}
	var gotSingle, gotWin []float64
	for d := time.Duration(0); d <= 6*time.Second; d += 500 * time.Millisecond {
		if r, _, ok := single.add(t0.Add(d), counter(d), 0); ok {
			gotSingle = append(gotSingle, r)
		}
		if r, _, ok := win.add(t0.Add(d), counter(d), 0); ok && d >= 2*time.Second {
			gotWin = append(gotWin, r)
		}
	}
	for _, r := range gotSingle {
		if r != 0 && r != 2000 {
			t.Fatalf("one difference: %v, want 0 or 2000", gotSingle)
		}
	}
	for _, r := range gotWin {
		if r != 1000 {
			t.Fatalf("window 2 s: %v, want 1000", gotWin)
		}
	}
	// Not enough history: the oldest read is the base.
	w := rosCounterWindow{window: 1500 * time.Millisecond}
	w.add(t0, 0, 0)
	if r, _, ok := w.add(t0.Add(500*time.Millisecond), 500, 0); !ok || r != 1000 {
		t.Fatalf("first rate %v %v, want 1000", r, ok)
	}
	// A reset of the counter: no rate, then a new window.
	if _, _, ok := w.add(t0.Add(time.Second), 10, 0); ok {
		t.Fatal("rate across a reset")
	}
	if r, _, ok := w.add(t0.Add(1500*time.Millisecond), 510, 0); !ok || r != 1000 {
		t.Fatalf("after the reset %v %v, want 1000", r, ok)
	}
	if len(w.pts) > 4 {
		t.Fatalf("%d points kept", len(w.pts))
	}
}

// counters_source monitor: the replies of the stream are the throughput
// samples; the loop still checks the gate.
func TestROSLink_Monitor(t *testing.T) {
	cfg := rosTestConfig().RouterOS
	api := &fakeROSAPI{gw: "10.0.0.1%ether1", limit: "30M/210M"}
	r := &rosLink{cfg: cfg, name: "lte", logger: testLogger(t), readAPI: api, events: make(chan rosEvent, 10)}
	r.monitor = func(ctx context.Context, on func(rxBps, txBps int64)) error {
		on(150_000_000, 40_000_000)
		<-ctx.Done()
		return nil
	}
	ctx, cancel := context.WithCancel(t.Context())
	rateCh := make(chan RateStats, 1)
	done := make(chan struct{})
	go func() { r.run(ctx, rateCh); close(done) }()
	select {
	case st := <-rateCh:
		if st.DlRateKbps != 150000 || st.UlRateKbps != 40000 {
			t.Fatalf("sample %+v, want 150000/40000 kbps", st)
		}
	case <-time.After(3 * time.Second):
		t.Fatal("no sample")
	}
	select {
	case ev := <-r.events:
		if ev.kind != rosEvSync || !ev.open || ev.dl != 210000 {
			t.Fatalf("gate event %+v", ev)
		}
	case <-time.After(3 * time.Second):
		t.Fatal("no gate event")
	}
	cancel()
	<-done
}
