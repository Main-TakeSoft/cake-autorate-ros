// SPDX-License-Identifier: GPL-2.0
//
// This file is part of cake-autorate-ros, a fork of cake-autorate-go
// (https://github.com/megglos/cake-autorate-go), itself a Go rewrite of
// cake-autorate (https://github.com/lynxthecat/cake-autorate).
// Licensed under GPL-2.0

package main

import (
	"fmt"
	"strings"
	"time"
)

// The statistics of the RouterOS mode:
//
//   - Blocked episodes: an episode of high load (as for
//     above_base_min_high_s, with above_base_min_high_gap_s) of at least
//     blockMin without a step up to a limit above the base rate. At each
//     event of the episode after blockMin, the stepper notes what holds the
//     step (rosBlockCause); at the end of the episode the most frequent
//     cause is its cause. One log line each, and a count in the stats line
//     and in the replay.
//   - The stats line (routeros.stats_interval_min): one INFO line with the
//     limit, the state and the counts of the period. It is also a heartbeat
//     for a watchdog that reads the log.

// rosBlockMinDefault is the shortest episode that can be blocked, when
// above_base_min_high_s is shorter (or off): a short burst is not a missed
// step.
const rosBlockMinDefault = 5 * time.Second

// The causes that hold a step above the base rate, in the order of the
// check.
const (
	rosBlockGate          = iota // the gate is closed
	rosBlockPaused               // the direction is paused or not adjusted
	rosBlockState                // not RUNNING
	rosBlockBelowBase            // the limit is below the base rate: the next step goes at most to the base rate
	rosBlockMax                  // the next step is above the maximum rate
	rosBlockBufferbloat          // bufferbloat in the delay window or since the start of the episode
	rosBlockRate                 // the rate of the algorithm is below the next step
	rosBlockUpInterval           // up_interval_s after the last change
	rosBlockMinHigh              // above_base_min_high_s (high load with a break)
	rosBlockWriteInterval        // min_write_interval_s
	rosBlockCauses
)

var rosBlockNames = [rosBlockCauses]string{
	"gate", "paused", "state", "below_base", "max_rate", "bufferbloat", "rate", "up_interval", "min_high", "write_interval",
}

// rosCuts counts the decreases on bufferbloat of a direction.
type rosCuts struct {
	n, steps, maxSteps, capped int
}

func (k *rosCuts) add(steps int, capped bool) {
	k.n++
	k.steps += steps
	k.maxSteps = max(k.maxSteps, steps)
	if capped {
		k.capped++
	}
}

// rosUpEpisode is the state of the episode of high load of a direction.
type rosUpEpisode struct {
	stepped bool                // a step to a limit above the base rate
	causes  [rosBlockCauses]int // events after blockMin by the cause that held the step
	limit   int                 // the limit at the last noted event
}

// noteUpBlock notes the cause that holds a step above the base rate now, in
// an episode of high load after blockMin. upNow: the stepper decided such a
// step at this event; writeWait: min_write_interval_s holds the writes.
func (s *rosState) noteUpBlock(c *Core, dir Direction, now time.Time, upNow, writeWait bool) {
	i := dirIdx(dir)
	ep := &s.ep[i]
	if ep.stepped || s.high[i].length(now) < s.blockMin[i] {
		return
	}
	ds := c.getDirState(dir)
	if ds.loadPercent < c.cfg.HighLoadThr {
		return // a dip in the episode (shorter than the gap)
	}
	dc := c.link.DirConfig(dir)
	step := s.step[i]
	a := s.applied[i]
	upQ := floorStep(float64(a), step) + step
	var cause int
	switch {
	case !s.open:
		cause = rosBlockGate
	case ds.paused || !dc.Adjust:
		cause = rosBlockPaused
	case c.state != StateRunning:
		cause = rosBlockState
	case a < dc.BaseRateKbps:
		cause = rosBlockBelowBase
	case upQ > floorStep(float64(dc.MaxRateKbps), step):
		cause = rosBlockMax
	case ds.delayWindowCount >= s.upBlockWindow || s.lastBB[i].After(s.high[i].since):
		cause = rosBlockBufferbloat
	case upNow && writeWait:
		cause = rosBlockWriteInterval
	case upNow:
		return // the step goes now
	case ds.shaperRateKbps < float64(upQ):
		cause = rosBlockRate
	case now.Sub(s.lastChange[i]) < s.upInterval[i]:
		cause = rosBlockUpInterval
	case s.minHigh[i] > 0 && a <= dc.BaseRateKbps && s.high[i].length(now) < s.minHigh[i]:
		cause = rosBlockMinHigh
	default:
		cause = rosBlockWriteInterval
	}
	ep.causes[cause]++
	ep.limit = a
}

// rosEpisodeEnd ends the episode of high load of a direction (d: its
// length) and counts and logs it if it was blocked.
func (c *Core) rosEpisodeEnd(dir Direction, d time.Duration) {
	s := c.ros
	i := dirIdx(dir)
	ep := s.ep[i]
	s.ep[i] = rosUpEpisode{}
	if ep.stepped || d < s.blockMin[i] {
		return
	}
	total, top := 0, -1
	for k, n := range ep.causes {
		total += n
		if n > 0 && (top < 0 || n > ep.causes[top]) {
			top = k
		}
	}
	if top < 0 {
		return // no event after blockMin (e.g. the episode ended at once)
	}
	s.blocked[i][top]++
	parts := make([]string, 0, rosBlockCauses)
	for k, n := range ep.causes {
		if n > 0 {
			parts = append(parts, fmt.Sprintf("%s %.0f%%", rosBlockNames[k], 100*float64(n)/float64(total)))
		}
	}
	c.logger.Infof("[%s] routeros: [%s] high load %.0fs (>= %.0fs) without a step above base %d kbps: %s (limit %d kbps; %s)",
		c.name, dir, d.Seconds(), s.blockMin[i].Seconds(), c.link.DirConfig(dir).BaseRateKbps,
		rosBlockNames[top], ep.limit, strings.Join(parts, ", "))
}

// rosTransition counts a change of the state and reports whether its log
// line goes to the debug log (RUNNING <-> IDLE with the stats line). Core
// calls it in transitionTo (ROS hook).
func (c *Core) rosTransition(to State) (quiet bool) {
	s := c.ros
	if s == nil {
		return false
	}
	switch {
	case c.state == StateRunning && to == StateIdle:
		s.toIdle++
	case c.state == StateIdle && to == StateRunning:
		s.toRunning++
	default:
		return false
	}
	return s.quiet
}

// rosSpikeLoad is the load of a throughput sample that is a spike: on
// 04.12 08:43:02 monitor-traffic gave 414 Mbit/s at the limit 240M (load
// 188%), between samples at the limit.
const rosSpikeLoad = 1.2

// rosSpikes counts the samples over rosSpikeLoad of a direction. isolated
// are the spikes with the next sample below high_load_thr: alone, such a
// spike starts an episode of high load (and of down_grace_s).
type rosSpikes struct {
	n, isolated    int
	max, periodMax float64 // the largest load: of all samples, of the period of the stats line
	pending        bool    // the last sample was a spike
}

// add counts a sample with the load load (a fraction).
func (k *rosSpikes) add(load, highLoadThr float64) {
	if k.pending {
		k.pending = false
		if load < highLoadThr {
			k.isolated++
		}
	}
	if load > rosSpikeLoad {
		k.n++
		k.max = max(k.max, load)
		k.periodMax = max(k.periodMax, load)
		k.pending = true
	}
}

// part is the text of n spikes, isolated of them, with the largest load mx
// (the stats line and replay).
func (k rosSpikes) part(n, isolated int, mx float64) string {
	if n == 0 {
		return "0"
	}
	return fmt.Sprintf("%d (isolated %d), max %.0f%%", n, isolated, 100*mx)
}

// rosCounters are the counts of the stats line.
type rosCounters struct {
	writes, failed                    int
	downBB, decay                     int
	bbCapped                          int // decreases limited by down_max_steps
	upHigh, recoverStep, recoverFull  int
	idle                              int
	held, aboveHeld, minHighHeld      int
	heldSamples                       int // of held: by down_min_load_samples
	graceHeld                         int
	upWinHeld                         int
	blocked                           [rosBlockCauses]int
	pings, timeouts                   int
	toIdle, toRunning                 int
	replaced, replPostponed, linkLoss int // from the reflector guard
	spikes, spikesIsolated            [2]int
}

func (s *rosState) counters() rosCounters {
	k := rosCounters{
		writes: s.writes, failed: s.failed,
		downBB: s.downBBWrites, decay: s.decayWrites,
		bbCapped:    s.cuts[0].capped + s.cuts[1].capped,
		upHigh:      s.upWrites - s.recoverWrites,
		recoverStep: s.recoverWrites - s.recoverFullWrites,
		recoverFull: s.recoverFullWrites,
		idle:        s.idleWrites,
		held:        s.held, aboveHeld: s.aboveHeld, minHighHeld: s.minHighHeld,
		graceHeld: s.graceHeld, heldSamples: s.heldSamples,
		upWinHeld: s.upWinHeld,
		pings:     s.pings, timeouts: s.timeouts,
		toIdle: s.toIdle, toRunning: s.toRunning,
	}
	for i, sp := range s.spikes {
		k.spikes[i], k.spikesIsolated[i] = sp.n, sp.isolated
	}
	for i := range s.blocked {
		for c, n := range s.blocked[i] {
			k.blocked[c] += n
		}
	}
	return k
}

func (k rosCounters) sub(o rosCounters) rosCounters {
	d := k
	d.writes -= o.writes
	d.failed -= o.failed
	d.downBB -= o.downBB
	d.decay -= o.decay
	d.bbCapped -= o.bbCapped
	d.upHigh -= o.upHigh
	d.recoverStep -= o.recoverStep
	d.recoverFull -= o.recoverFull
	d.idle -= o.idle
	d.held -= o.held
	d.heldSamples -= o.heldSamples
	d.aboveHeld -= o.aboveHeld
	d.minHighHeld -= o.minHighHeld
	d.graceHeld -= o.graceHeld
	d.upWinHeld -= o.upWinHeld
	for c := range d.blocked {
		d.blocked[c] -= o.blocked[c]
	}
	d.pings -= o.pings
	d.timeouts -= o.timeouts
	d.toIdle -= o.toIdle
	d.toRunning -= o.toRunning
	d.replaced -= o.replaced
	d.replPostponed -= o.replPostponed
	d.linkLoss -= o.linkLoss
	for i := range d.spikes {
		d.spikes[i] -= o.spikes[i]
		d.spikesIsolated[i] -= o.spikesIsolated[i]
	}
	return d
}

// ROSStatsLine returns the stats line of the period since the last call
// (or the start) and starts a new period. g is the reflector guard (nil:
// no counts of the reflectors).
func (c *Core) ROSStatsLine(g *rosReflectorGuard, now time.Time) string {
	s := c.ros
	if s == nil {
		return ""
	}
	k := s.counters()
	if g != nil {
		k.replaced, k.replPostponed, k.linkLoss = g.replaced, g.held, g.lossEpisodes
	}
	d := k.sub(s.statsPrev)
	period := "since start"
	if !s.statsAt.IsZero() {
		period = fmt.Sprintf("%.0fm", now.Sub(s.statsAt).Minutes())
	}
	s.statsPrev, s.statsAt = k, now

	var b strings.Builder
	fmt.Fprintf(&b, "[%s] routeros: stats %s: ", c.name, period)
	if s.known {
		fmt.Fprintf(&b, "limit %d/%d kbps (dl/ul)", s.applied[0], s.applied[1])
	} else {
		b.WriteString("limit unknown")
	}
	fmt.Fprintf(&b, ", %s, gate %s", c.state, map[bool]string{true: "open", false: "closed"}[s.open])
	fmt.Fprintf(&b, "; writes %d", d.writes)
	if d.failed > 0 {
		fmt.Fprintf(&b, " (failed %d)", d.failed)
	}
	fmt.Fprintf(&b, "; down bb %d", d.downBB)
	if d.bbCapped > 0 {
		fmt.Fprintf(&b, " (down_max_steps %d)", d.bbCapped)
	}
	fmt.Fprintf(&b, ", decay %d; up high %d, recover %d, full %d; idle %d",
		d.decay, d.upHigh, d.recoverStep, d.recoverFull, d.idle)
	fmt.Fprintf(&b, "; held bb %d, samples %d, grace %d, decay %d, up %d, up window %d", d.held, d.heldSamples, d.graceHeld, d.aboveHeld, d.minHighHeld, d.upWinHeld)
	blocked, causes := 0, []string{}
	for cause, n := range d.blocked {
		if n > 0 {
			blocked += n
			causes = append(causes, fmt.Sprintf("%s %d", rosBlockNames[cause], n))
		}
	}
	fmt.Fprintf(&b, "; blocked %d", blocked)
	if blocked > 0 {
		fmt.Fprintf(&b, " (%s)", strings.Join(causes, ", "))
	}
	fmt.Fprintf(&b, "; reflectors replaced %d, postponed %d, link loss %d", d.replaced, d.replPostponed, d.linkLoss)
	fmt.Fprintf(&b, "; pings %d, missed %d", d.pings, d.timeouts)
	if d.pings > 0 {
		fmt.Fprintf(&b, " (%.1f%%)", 100*float64(d.timeouts)/float64(d.pings))
	}
	fmt.Fprintf(&b, "; idle %d, running %d", d.toIdle, d.toRunning)
	fmt.Fprintf(&b, "; load spikes dl %s, ul %s",
		s.spikes[0].part(d.spikes[0], d.spikesIsolated[0], s.spikes[0].periodMax),
		s.spikes[1].part(d.spikes[1], d.spikesIsolated[1], s.spikes[1].periodMax))
	s.spikes[0].periodMax, s.spikes[1].periodMax = 0, 0
	return b.String()
}
