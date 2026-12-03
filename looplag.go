// SPDX-License-Identifier: GPL-2.0
//
// This file is part of cake-autorate-ros, a fork of cake-autorate-go
// (https://github.com/megglos/cake-autorate-go), itself a Go rewrite of
// cake-autorate (https://github.com/lynxthecat/cake-autorate).
// Licensed under GPL-2.0

package main

import (
	"fmt"
	"sort"
	"strings"
	"sync"
	"time"
)

// The lag of the events. The loop of a LinkController handles the events
// one after the other: a step that blocks (a write of the limit, a connect,
// a write to a slow disk) delays all the next events. On 03.12 23:38:30 a
// decrease came ~3 s after the pings that gave it. lagWatch logs such a lag
// and the operations that took long at that time.

// stallMin is the shortest operation that noteStall keeps.
const stallMin = 100 * time.Millisecond

// lagWarn is the lag of an event that gives the warning; lagOver is the
// time without such a lag that ends an episode.
const (
	lagWarn = time.Second
	lagOver = 5 * time.Second
)

// stallRec is an operation that took at least stallMin.
type stallRec struct {
	what       string
	start, end time.Time
}

func (s stallRec) d() time.Duration { return s.end.Sub(s.start) }

// stalls are the last slow operations of all goroutines (the writes of the
// limit and the connects in the loop, the log and recording writes in their
// own goroutines).
var stalls struct {
	mu   sync.Mutex
	ring [64]stallRec
	n    int
}

// noteStall keeps an operation that started at start and ends now, if it
// took at least stallMin.
func noteStall(what string, start time.Time) {
	end := time.Now()
	if end.Sub(start) < stallMin {
		return
	}
	stalls.mu.Lock()
	stalls.ring[stalls.n%len(stalls.ring)] = stallRec{what: what, start: start, end: end}
	stalls.n++
	stalls.mu.Unlock()
}

// stallsIn returns the kept operations that overlap [from, to].
func stallsIn(from, to time.Time) []stallRec {
	stalls.mu.Lock()
	defer stalls.mu.Unlock()
	var out []stallRec
	for i := max(0, stalls.n-len(stalls.ring)); i < stalls.n; i++ {
		s := stalls.ring[i%len(stalls.ring)]
		if s.end.Before(from) || s.start.After(to) {
			continue
		}
		out = append(out, s)
	}
	return out
}

// loopStep is a step of the loop that took at least stallMin.
type loopStep struct {
	what       string
	start, end time.Time
}

// lagWatch follows the lag of the events of one loop. Only the goroutine of
// the loop uses it.
type lagWatch struct {
	steps [16]loopStep
	n     int

	since, last time.Time     // the episode: the first and the last late event
	max         time.Duration // the largest lag of the episode
	late        int           // the late events of the episode

	// For the stats line: the episodes and the largest lag since the
	// last stats line.
	episodes int
	statsMax time.Duration
}

// step notes a step of the loop.
func (w *lagWatch) step(what string, start, end time.Time) {
	if end.Sub(start) < stallMin {
		return
	}
	w.steps[w.n%len(w.steps)] = loopStep{what: what, start: start, end: end}
	w.n++
}

// event checks the lag of an event of time at, handled at now. It returns
// a line to log (or ""), and warn for the start of an episode.
func (w *lagWatch) event(kind string, at, now time.Time) (msg string, warn bool) {
	lag := now.Sub(at)
	if lag < lagWarn {
		if !w.since.IsZero() && now.Sub(w.last) >= lagOver {
			msg := fmt.Sprintf("event lag over: max %.1fs, %d late events in %.1fs", w.max.Seconds(), w.late, w.last.Sub(w.since).Seconds())
			w.since = time.Time{}
			return msg, false
		}
		return "", false
	}
	w.last = now
	w.statsMax = max(w.statsMax, lag)
	if !w.since.IsZero() {
		w.late++
		w.max = max(w.max, lag)
		return "", false
	}
	w.since, w.max, w.late = now, lag, 1
	w.episodes++
	return fmt.Sprintf("event lag %.1fs (%s): %s", lag.Seconds(), kind, w.cause(now.Add(-lag-time.Second), now)), true
}

// cause describes the slow steps of the loop and the slow operations in
// [from, to].
func (w *lagWatch) cause(from, to time.Time) string {
	ops := stallsIn(from, to)
	var steps []loopStep
	for i := max(0, w.n-len(w.steps)); i < w.n; i++ {
		s := w.steps[i%len(w.steps)]
		if !s.end.Before(from) && !s.start.After(to) {
			steps = append(steps, s)
		}
	}
	sort.Slice(steps, func(i, j int) bool { return steps[i].end.Sub(steps[i].start) > steps[j].end.Sub(steps[j].start) })
	var b strings.Builder
	in := make([]bool, len(ops))
	if len(steps) == 0 {
		fmt.Fprintf(&b, "no step of the loop took %v or more in the last %.1fs: the events came late to the loop (CPU, the pingers or the reads)", stallMin, to.Sub(from).Seconds())
	} else {
		b.WriteString("the loop stalled:")
		for k, s := range steps {
			if k == 3 {
				fmt.Fprintf(&b, " (and %d more)", len(steps)-k)
				break
			}
			if k > 0 {
				b.WriteString(",")
			}
			fmt.Fprintf(&b, " %s %.1fs at %s", s.what, s.end.Sub(s.start).Seconds(), s.start.Format("15:04:05.000"))
			var parts []string
			for i, o := range ops {
				// An operation of the step: inside the time of the step.
				if !o.start.Before(s.start) && !o.end.After(s.end) {
					in[i] = true
					parts = append(parts, fmt.Sprintf("%s %.1fs", o.what, o.d().Seconds()))
				}
			}
			if len(parts) > 0 {
				fmt.Fprintf(&b, " (%s)", strings.Join(parts, ", "))
			}
		}
	}
	var other []string
	for i, o := range ops {
		if !in[i] {
			other = append(other, fmt.Sprintf("%s %.1fs at %s", o.what, o.d().Seconds(), o.start.Format("15:04:05.000")))
		}
	}
	if len(other) > 0 {
		fmt.Fprintf(&b, "; meanwhile: %s", strings.Join(other, ", "))
	}
	return b.String()
}

// statsPart returns the part of the stats line and starts a new period.
func (w *lagWatch) statsPart() string {
	s := fmt.Sprintf("; event lag %d", w.episodes)
	if w.statsMax > 0 {
		s += fmt.Sprintf(" (max %.1fs)", w.statsMax.Seconds())
	}
	w.episodes, w.statsMax = 0, 0
	return s
}
