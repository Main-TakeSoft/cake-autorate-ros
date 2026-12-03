// SPDX-License-Identifier: GPL-2.0

package main

import (
	"bytes"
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
	err := rosCompareCounters(api, "ether1", time.Second, 5, &out, func() time.Time { return now }, func(d time.Duration) { now = now.Add(d) })
	if err != nil {
		t.Fatal(err)
	}
	s := out.String()
	for _, want := range []string{"200.0", "40.0", "mean: counters rx 200.0 tx 40.0; monitor-traffic rx 100.0 tx 20.0; ratio counters/monitor rx 2.00 tx 2.00"} {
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
