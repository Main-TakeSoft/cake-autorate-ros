// SPDX-License-Identifier: GPL-2.0

package main

import (
	"fmt"
	"math/rand"
	"testing"
	"time"
)

// newReflTestManager: 12 reflectors, 6 active, a window of 60 replies,
// threshold 3 (the defaults).
func newReflTestManager(t *testing.T) *PingerManager {
	t.Helper()
	cfg := rosTestConfig()
	cfg.Links[0].Reflectors = nil
	for i := 1; i <= 12; i++ {
		cfg.Links[0].Reflectors = append(cfg.Links[0].Reflectors, fmt.Sprintf("10.0.0.%d", i))
	}
	cfg.PingerCount = 6
	cfg.ReflectorMisbehavingDetectionWindow = 60
	cfg.ReflectorMisbehavingDetectionThr = 3
	return NewPingerManager(&cfg.Links[0], cfg, testLogger(t))
}

func setMissed(pm *PingerManager, r string, n int) {
	st := pm.states[r]
	st.MissedWindow = make([]bool, len(st.MissedWindow))
	for i := 0; i < n; i++ {
		st.MissedWindow[i] = true
	}
}

// (a) Half of the active reflectors above the threshold: loss on the link,
// nothing is replaced (upstream needs more than half and replaces all 3).
func TestROSReflector_HalfIsLinkLoss(t *testing.T) {
	pm := newReflTestManager(t)
	up := newReflTestManager(t)
	up.reflectors = append([]string(nil), pm.reflectors...)
	for _, m := range []*PingerManager{pm, up} {
		for _, r := range m.reflectors[:3] {
			setMissed(m, r, 4)
		}
	}
	g := &rosReflectorGuard{minInterval: 30 * time.Second, maxPerMin: 2}
	if p := pm.rosReplaceUnhealthy(g, time.Unix(1000, 0)); len(p) != 0 || !g.linkLoss {
		t.Fatalf("promoted %v linkLoss %v, want nothing on loss on the link", p, g.linkLoss)
	}
	if p := up.ReplaceUnhealthy(); len(p) != 3 {
		t.Fatalf("upstream promoted %v, want 3 (the case of the bug)", p)
	}
}

// A reflector that misses half of its window or more is replaced also in a
// loss on the link, while another one is healthy.
func TestROSReflector_DeadReplacedInLinkLoss(t *testing.T) {
	pm := newReflTestManager(t)
	dead := pm.reflectors[3]
	for _, r := range pm.reflectors[:3] {
		setMissed(pm, r, 4)
	}
	setMissed(pm, dead, 40)
	g := &rosReflectorGuard{minInterval: 30 * time.Second, maxPerMin: 2}
	p := pm.rosReplaceUnhealthy(g, time.Unix(1000, 0))
	if len(p) != 1 || indexOf(pm.reflectors[:6], dead) >= 0 {
		t.Fatalf("promoted %v, active %v; want %s replaced", p, pm.reflectors[:6], dead)
	}
	// The counts of all the active reflectors start again.
	for _, r := range pm.reflectors[:6] {
		if n := pm.missedLocked(r); n != 0 {
			t.Fatalf("%s missed %d after the replacement, want 0", r, n)
		}
	}
}

// (b, c) The minimum interval and the limit per minute.
func TestROSReflector_Limits(t *testing.T) {
	g := &rosReflectorGuard{minInterval: 30 * time.Second, maxPerMin: 2}
	t0 := time.Unix(1000, 0)
	one := []int{5, 0, 0, 0, 0, 0}
	for _, c := range []struct {
		at   time.Duration
		want bool
	}{{0, true}, {10 * time.Second, false}, {30 * time.Second, true}, {50 * time.Second, false}, {59 * time.Second, false}, {60 * time.Second, true}} {
		p := g.plan(one, 60, 3, t0.Add(c.at))
		if (len(p.replace) == 1) != c.want {
			t.Fatalf("at %v: replace %v, want %v", c.at, p.replace, c.want)
		}
	}
	g = &rosReflectorGuard{maxPerMin: 2}
	got := 0
	for s := 0; s < 60; s++ {
		got += len(g.plan(one, 60, 3, t0.Add(time.Duration(s)*time.Second)).replace)
	}
	if got != 2 {
		t.Fatalf("%d replacements in 60 s, want 2 (reflector_replace_max_per_min)", got)
	}
}

// The case of 2 December 17:39:52-17:41:57: a loss on the link, each active
// reflector misses some replies, not at the same time. Upstream replaced a
// reflector each ~3 s (42 in two minutes); the guard replaces nothing in a
// loss on the link, and at most one each 30 s, at most 2 in a minute.
func TestROSReflector_Avalanche(t *testing.T) {
	run := func(replace func(pm *PingerManager, now time.Time) []string) []time.Duration {
		pm := newReflTestManager(t)
		rng := rand.New(rand.NewSource(1))
		t0 := time.Unix(1000, 0)
		// A clean minute, then 125 s with a loss of 6 % on each reflector.
		var at []time.Duration
		for s := 0; s < 185; s++ {
			now := t0.Add(time.Duration(s) * time.Second)
			for _, r := range pm.ActiveReflectors() {
				pm.recordHealth(r, s >= 60 && rng.Float64() < 0.06)
			}
			for range replace(pm, now) {
				at = append(at, now.Sub(t0))
			}
		}
		return at
	}
	upstream := run(func(pm *PingerManager, _ time.Time) []string { return pm.ReplaceUnhealthy() })
	g := &rosReflectorGuard{minInterval: 30 * time.Second, maxPerMin: 2}
	guarded := run(func(pm *PingerManager, now time.Time) []string { return pm.rosReplaceUnhealthy(g, now) })
	t.Logf("upstream: %d replacements %v; guard: %d %v", len(upstream), upstream, len(guarded), guarded)
	if len(upstream) < 10 {
		t.Fatalf("upstream: %d replacements, the test does not show the avalanche", len(upstream))
	}
	if len(guarded) > 4 {
		t.Fatalf("guard: %d replacements %v, want at most 4 in 125 s", len(guarded), guarded)
	}
	for i := 1; i < len(guarded); i++ {
		if guarded[i]-guarded[i-1] < 30*time.Second {
			t.Fatalf("guard: replacements %v less than 30 s apart", guarded)
		}
		if i >= 2 && guarded[i]-guarded[i-2] < time.Minute {
			t.Fatalf("guard: 3 replacements in a minute: %v", guarded)
		}
	}
}

// The simulation of the replay: the same pings, with and without the
// guard.
func TestReplayReflectors(t *testing.T) {
	run := func(minInterval float64, maxPerMin int) int {
		cfg := rosTestConfig()
		cfg.Links[0].Reflectors = nil
		for i := 1; i <= 12; i++ {
			cfg.Links[0].Reflectors = append(cfg.Links[0].Reflectors, fmt.Sprintf("10.0.0.%d", i))
		}
		cfg.PingerCount = 6
		cfg.RouterOS.ReflectorReplaceMinIntervalS = &minInterval
		cfg.RouterOS.ReflectorReplaceMaxPerMin = &maxPerMin
		r := newReplayReflectors(cfg, cfg)
		rng := rand.New(rand.NewSource(1))
		t0 := time.Unix(1000, 0)
		for ms := 0; ms < 185000; ms += 50 {
			ts := t0.Add(time.Duration(ms) * time.Millisecond)
			if ms%300 == 0 { // each reflector each 300 ms
				for i := 1; i <= 6; i++ {
					r.ping(fmt.Sprintf("10.0.0.%d", i), ms >= 60000 && rng.Float64() < 0.06, ts)
				}
			}
			r.check(ts)
		}
		return r.guard.replaced
	}
	off, on := run(0, 0), run(30, 2)
	t.Logf("replacements without the limits %d, with %d", off, on)
	if on > 4 || on >= off {
		t.Fatalf("replacements with the guard %d, without %d", on, off)
	}
}

func TestReplay_BadFlags(t *testing.T) {
	for _, f := range []string{"-minhigh", "-recoverfull", "-replmin"} {
		if code := runReplay([]string{f, "x", "none.jsonl"}); code != 2 {
			t.Fatalf("%s x: exit %d, want 2", f, code)
		}
	}
}
