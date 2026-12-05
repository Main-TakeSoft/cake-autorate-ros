// SPDX-License-Identifier: GPL-2.0
//
// This file is part of cake-autorate-ros, a fork of cake-autorate-go
// (https://github.com/megglos/cake-autorate-go), itself a Go rewrite of
// cake-autorate (https://github.com/lynxthecat/cake-autorate).
// Licensed under GPL-2.0

package main

import (
	"fmt"
	"math"
	"sort"
	"strings"
	"time"
)

// The stepper puts the rate of the algorithm on a RouterOS queue. Each write
// of max-limit is a flash write on RouterOS. Thus:
//
//   - The applied limit (A) is a multiple of the step. The algorithm keeps its
//     own rate (R), but the load is measured against A (see loadBaseKbps).
//   - R is not more than one step above A: R does not run away while an
//     increase waits.
//   - Down: when R < A, A goes to R rounded down to the step (also several
//     steps at once), at most one write each min_write_interval_s.
//   - Up: when R reaches the next step, at high load (against A), one step,
//     at most each up_interval_s after the last change of the direction.
//   - Recovery: below the base rate, without high load and without
//     bufferbloat, one step toward the base rate, at most each
//     base_recover_interval_s (never above the base rate). Without it, with
//     up_only_high_load, the limit stays low after a decrease until the
//     next high load (upstream moves the rate toward the base rate at low
//     load in both directions).
//   - Hold above the base rate (above_base_hold_s): above the base rate, a
//     decrease that comes only from the decay (low load, no bufferbloat)
//     waits until the load is below high_load_thr for above_base_hold_s
//     without a break (after the last change of the direction and the last
//     sample with high load), then goes one step, never below the base
//     rate. Without it, each step up at high load gave a step down some
//     seconds later: the decay of R (0.99 each second) rounded down to the
//     step. A decrease on bufferbloat is not held.
//   - First step above the base rate (above_base_min_high_s): from the base
//     rate (or below) to above it only after this high load without a
//     break. A break is low load longer than above_base_min_high_gap_s: on
//     LTE the samples (each 500 ms) jump around high_load_thr, and one low
//     sample must not start the time again. A short burst does not lift the limit above the base rate (and
//     with above_base_hold_s, it stayed there for a long time). The next
//     steps above the base rate wait only up_interval_s.
//   - Full recovery (base_recover_full_after_s): below the base rate, after
//     this low load without a break and without bufferbloat, one write to
//     the base rate instead of the remaining steps.
//   - IDLE (idle_restore_base): the base rates with one write. In IDLE there
//     are no pings, and the limit before the sleep is old.
//   - One write sets the two directions (max-limit=UL/DL).
//   - A failed write changes nothing: R goes back to A.
//   - No writes while the gate is closed (another link is active, or the
//     limit is not known yet).
//
// The stepper is part of Core: it is deterministic and reads no clock.

// limitWriteClock is implemented by an actuator that knows the time at the
// end of its last write (LinkController: the clock; a replay has none).
type limitWriteClock interface {
	LimitWriteEnd() time.Time
}

// LimitActuator writes the limit of the two directions. It returns false if
// the write failed. RecordingCore and LinkController implement it.
type LimitActuator interface {
	SetLimit(dlKbps, ulKbps int) bool
}

type rosState struct {
	step              [2]int
	minWriteInterval  time.Duration
	upInterval        [2]time.Duration // up_interval_s (UL: ul_up_interval_s)
	upOnlyHighLoad    bool
	downHysteresisKbp float64
	downGrace         time.Duration // 0: off
	downMaxSteps      [2]int        // in steps of the direction; 0: a decrease on bufferbloat has no limit of steps
	downMinLoad       float64       // fraction, 0: off
	downLoadWindow    time.Duration
	// downMinLoadSamples: down_min_load_pct needs this many samples at or
	// above it in downLoadWindow (1: the peak).
	downMinLoadSamples int
	recoverInterval    time.Duration    // 0: no recovery
	aboveHold          time.Duration    // 0: no hold of the decay above the base rate
	minHigh            [2]time.Duration // 0: the first step above the base rate does not wait (UL: ul_above_base_min_high_s)
	recoverFull        time.Duration    // 0: no full recovery to the base rate
	idleRestoreBase    bool
	// quiet: the changes RUNNING <-> IDLE go to the debug log (the stats
	// line counts them).
	quiet bool
	// blockMin is the length of high load from which an episode without a
	// step above the base rate is counted as blocked (above_base_min_high_s,
	// at least rosBlockMinDefault).
	blockMin [2]time.Duration

	// samples are the throughput samples of the last downLoadWindow.
	samples []rosSample

	// open: the program can write the limit.
	open bool
	// known: applied has the limit of the queue.
	known      bool
	applied    [2]int
	lastWrite  time.Time
	lastChange [2]time.Time
	// lastBB is the time of the last bufferbloat of each direction that
	// down_min_load_pct does not hold (it blocks the recovery).
	lastBB [2]time.Time
	// highLoadAt is the time of the last throughput sample with high load
	// of each direction (for above_base_hold_s).
	highLoadAt [2]time.Time
	// high is the high load (at or above high_load_thr) of each direction
	// without a break longer than minHighGap.
	high       [2]rosHighStreak
	minHighGap time.Duration
	// lowSince is the start of the low load without a break of each
	// direction (zero: not now).
	lowSince [2]time.Time
	// upHeld: the first step above the base rate is held now (one log line
	// and one count for each episode of high load).
	upHeld [2]bool
	// decayHeld: the decay of the direction is held now (one log line and
	// one count for each episode, until the next change).
	decayHeld [2]bool
	// clock is the latest time of an event (rosFlush).
	clock time.Time
	// upBlockWindow: no step up at high load with this many pings over the
	// threshold in the delay window (up_block_window).
	upBlockWindow int
	// sampleSpan is the time that a throughput sample covers before its
	// time; prevApplied and changedAt are the limit before the last change
	// of each direction and the time of the change (loadBaseKbps).
	sampleSpan  time.Duration
	prevApplied [2]int
	changedAt   [2]time.Time
	// upWinHeld: the steps up that up_block_window held (upWinFlag: the
	// hold of the direction is counted).
	upWinHeld int
	upWinFlag [2]bool
	// idlePending: Core was in IDLE, the base rates are not written yet.
	idlePending bool

	writes     int
	failed     int
	downWrites int
	upWrites   int
	// recoverWrites: increases toward the base rate (also in upWrites).
	recoverWrites int
	// idleWrites: changes of a direction to the base rate in IDLE.
	idleWrites int
	// held: decreases on bufferbloat that down_min_load_pct held back.
	held         int
	heldLoggedAt time.Time
	// heldSamples: of held, the decreases with the peak load at or above
	// down_min_load_pct, held by down_min_load_samples.
	heldSamples  int
	heldSinceLog int
	// aboveHeld: episodes of decay above the base rate that
	// above_base_hold_s held back (at least for some time).
	aboveHeld int
	// minHighHeld: episodes of high load in which above_base_min_high_s
	// held the first step above the base rate (at least for some time).
	minHighHeld int
	// recoverFullWrites: writes to the base rate by
	// base_recover_full_after_s (also in recoverWrites).
	recoverFullWrites int
	// downBBWrites, decayWrites: decreases on bufferbloat and by the decay
	// (in downWrites; a decrease of another cause, e.g. above the maximum
	// rate, is in neither).
	downBBWrites, decayWrites int
	// graceHeld: decreases on bufferbloat that down_grace_s held (events);
	// graceLogged: the hold of the episode of high load is logged.
	graceHeld   int
	graceLogged [2]bool
	// graceEp is the episode of load for down_grace_s: the load at least
	// graceMinLoad (down_grace_min_load_pct), with the gap minHighGap.
	graceEp      [2]rosHighStreak
	graceMinLoad float64
	// spikes are the throughput samples over rosSpikeLoad (ros_stats.go).
	spikes [2]rosSpikes
	// cuts are the decreases on bufferbloat of each direction: their
	// number of steps (sum, max) and how many down_max_steps limited.
	cuts [2]rosCuts
	// pings, timeouts: the pings and the missed replies in RUNNING.
	pings, timeouts int
	// toIdle, toRunning: the changes of the state RUNNING <-> IDLE.
	toIdle, toRunning int
	// ep is the episode of high load of each direction, for the count of
	// the episodes without a step above the base rate (blocked).
	ep [2]rosUpEpisode
	// blocked: episodes of high load of at least blockMin without a step
	// above the base rate, by direction and by cause.
	blocked [2][rosBlockCauses]int
	// statsPrev: the counters at the last stats line.
	statsPrev rosCounters
	statsAt   time.Time

	// why collects the causes of the rate changes of each direction since
	// its last write, for the log of the next write.
	why [2]rosWhy
}

// rosWhy are the causes of the rate changes of a direction.
type rosWhy struct {
	bbDecreases  int // decreases on bufferbloat
	decays       int // steps toward the base rate at low load
	maxDeltaUs   float64
	maxDeltaRTT  time.Duration // RTT of the ping with maxDeltaUs
	maxDeltaRefl string
	thrUs        float64 // threshold at maxDeltaUs
	windowCount  int     // delay window at the last decrease
	owdPings     int     // pings above the threshold with one-way delays
	rttPings     int     // pings above the threshold with RTT/2
	overThr      map[string]int
	achievedKbps float64       // at the last decrease
	recover      bool          // the change is a step toward the base rate
	recoverFull  time.Duration // the change is the full recovery after this low load
	lowLoadFor   time.Duration // decay above the base rate after this low load (above_base_hold_s)
	idle         bool          // the change is the base rate after IDLE
	cappedFrom   int           // down_max_steps limited the decrease to this limit (kbps)
}

type rosSample struct {
	at     time.Time
	dl, ul float64
}

// rosAfterRate keeps the throughput samples for down_min_load_pct, then
// flushes. Core calls it after each throughput sample (ROS hook in
// HandleRate).
func (c *Core) rosAfterRate(stats RateStats) {
	s := c.ros
	if s == nil {
		return
	}
	if s.downMinLoad > 0 {
		s.samples = append(s.samples, rosSample{stats.Timestamp, stats.DlRateKbps, stats.UlRateKbps})
		n := 0
		for n < len(s.samples) && stats.Timestamp.Sub(s.samples[n].at) > s.downLoadWindow {
			n++
		}
		s.samples = s.samples[n:]
	}
	for _, dir := range Directions() {
		i := dirIdx(dir)
		high := c.getDirState(dir).loadPercent >= c.cfg.HighLoadThr
		if d, ended := s.high[i].update(stats.Timestamp, high, s.minHighGap); ended {
			s.upHeld[i] = false
			c.rosEpisodeEnd(dir, d)
		}
		s.spikes[i].add(c.getDirState(dir).loadPercent, c.cfg.HighLoadThr)
		if s.downGrace > 0 {
			if _, ended := s.graceEp[i].update(stats.Timestamp, c.getDirState(dir).loadPercent >= s.graceMinLoad, s.minHighGap); ended {
				s.graceLogged[i] = false
			}
		}
		if high {
			s.highLoadAt[i] = stats.Timestamp
			s.lowSince[i] = time.Time{}
		} else {
			if s.lowSince[i].IsZero() {
				s.lowSince[i] = stats.Timestamp
			}
		}
	}
	c.rosFlush(stats.Timestamp)
}

// loadSamples is the number of the throughput samples of a direction in
// the last downLoadWindow with the load (against the applied limit) at or
// above thr.
func (s *rosState) loadSamples(i int, thr float64) int {
	if s.applied[i] <= 0 {
		return 0
	}
	n := 0
	for _, smp := range s.samples {
		v := smp.dl
		if i == 1 {
			v = smp.ul
		}
		if v/float64(s.applied[i]) >= thr {
			n++
		}
	}
	return n
}

// minLoadOK: down_min_load_pct lets a decrease on bufferbloat of the
// direction through: off, or at least downMinLoadSamples samples at or
// above it in the window (1: the peak).
func (s *rosState) minLoadOK(i int) bool {
	return s.downMinLoad == 0 || s.loadSamples(i, s.downMinLoad) >= max(1, s.downMinLoadSamples)
}

// peakLoad is the peak throughput of a direction in the last
// downLoadWindow against the applied limit.
func (s *rosState) peakLoad(i int) float64 {
	var peak float64
	for _, smp := range s.samples {
		v := smp.dl
		if i == 1 {
			v = smp.ul
		}
		peak = max(peak, v)
	}
	if s.applied[i] <= 0 {
		return 0
	}
	return peak / float64(s.applied[i])
}

// rosAfterPing collects the causes of the decisions of a ping, then
// flushes. Core calls it after each ping (ROS hook in HandlePing).
func (c *Core) rosAfterPing(p PingResult) {
	s := c.ros
	if s == nil {
		return
	}
	if c.state == StateRunning {
		s.pings++
		if p.Timeout {
			s.timeouts++
		}
	}
	if !p.Timeout && c.state == StateRunning {
		for _, dir := range Directions() {
			ds := c.getDirState(dir)
			w := &s.why[dirIdx(dir)]
			if ds.lastHighDelay {
				if w.overThr == nil {
					w.overThr = make(map[string]int)
				}
				w.overThr[p.Reflector]++
				if c.lastPingOWD {
					w.owdPings++
				} else {
					w.rttPings++
				}
				if ds.lastDeltaUs > w.maxDeltaUs {
					w.maxDeltaUs = ds.lastDeltaUs
					w.maxDeltaRTT = p.RTT
					w.maxDeltaRefl = p.Reflector
					dc := c.link.DirConfig(dir)
					w.thrUs = dc.OWDDeltaDelayThrMs*1000 + WirePacketCompensationUs(ds.mtuBytes, int(ds.shaperRateKbps))
				}
			}
			if ds.lastBBTime.Equal(p.Timestamp) {
				if s.minLoadOK(dirIdx(dir)) {
					s.lastBB[dirIdx(dir)] = p.Timestamp
				}
				w.bbDecreases++
				w.windowCount = ds.delayWindowCount
				w.achievedKbps = ds.achievedKbps
			}
			if ds.lastDecayTime.Equal(p.Timestamp) {
				w.decays++
			}
		}
	}
	c.rosFlush(p.Timestamp)
}

// describe returns the causes of a change of the direction for the log.
func (w *rosWhy) describe(c *Core, dir Direction, from, to int, now time.Time) string {
	ds := c.getDirState(dir)
	var b strings.Builder
	base := c.link.DirConfig(dir).BaseRateKbps
	switch {
	case w.idle:
		fmt.Fprintf(&b, "idle: restore base %d kbps (state %s)", base, c.state)
	case to > from && w.recover && w.recoverFull > 0:
		fmt.Fprintf(&b, "up: recover to base (full, %.0fs low load); base %d kbps, load %.0f%%", w.recoverFull.Seconds(), base, 100*ds.loadPercent)
	case to > from && w.recover:
		fmt.Fprintf(&b, "up: recover to base %d kbps (1 step; load %.0f%%)", base, 100*ds.loadPercent)
	case to > from:
		fmt.Fprintf(&b, "up: high load %.0f%%, window %d/%d (thr %d)",
			100*ds.loadPercent, ds.delayWindowCount, len(ds.delayWindow), c.cfg.BufferbloatDetectionThr)
		if w.bbDecreases > 0 {
			fmt.Fprintf(&b, ", %d decreases on bufferbloat before", w.bbDecreases)
		}
	case w.bbDecreases > 0:
		fmt.Fprintf(&b, "down: bufferbloat, %d decreases, window %d/%d (thr %d), achieved %.0f kbps",
			w.bbDecreases, w.windowCount, len(ds.delayWindow), c.cfg.BufferbloatDetectionThr, w.achievedKbps)
		if w.cappedFrom > 0 {
			fmt.Fprintf(&b, ", down_max_steps %d (rate %d kbps)", c.ros.downMaxSteps[dirIdx(dir)], w.cappedFrom)
		}
		if h := c.ros.high[dirIdx(dir)]; h.since.IsZero() {
			b.WriteString("; no high load")
		} else {
			fmt.Fprintf(&b, "; high load for %.1fs", now.Sub(h.since).Seconds())
		}
		if s := c.ros; s.downGrace > 0 {
			if g := s.graceEp[dirIdx(dir)]; g.since.IsZero() {
				fmt.Fprintf(&b, ", no load >= %.0f%% (down_grace_s)", 100*s.graceMinLoad)
			} else {
				fmt.Fprintf(&b, ", load >= %.0f%% for %.1fs (down_grace_s)", 100*s.graceMinLoad, now.Sub(g.since).Seconds())
			}
		}
	case w.decays > 0:
		fmt.Fprintf(&b, "down: decay to base %d kbps (%d steps", base, w.decays)
		if w.lowLoadFor > 0 {
			fmt.Fprintf(&b, "; 1 step after %.0fs low load", w.lowLoadFor.Seconds())
		}
		b.WriteString(")")
	default:
		fmt.Fprintf(&b, "down: rate reset (state %s)", c.state)
	}
	if w.maxDeltaUs > 0 {
		// The pings over the threshold since the last change of the
		// direction (the start of the collection), not only at the
		// decision.
		fmt.Fprintf(&b, "; since the last change (%.0fs): max delta %.1f ms > thr %.1f ms (%s, RTT %.1f ms)",
			now.Sub(c.ros.lastChange[dirIdx(dir)]).Seconds(),
			w.maxDeltaUs/1000, w.thrUs/1000, w.maxDeltaRefl, float64(w.maxDeltaRTT.Microseconds())/1000)
		refl := make([]string, 0, len(w.overThr))
		for r := range w.overThr {
			refl = append(refl, r)
		}
		sort.Strings(refl)
		parts := make([]string, len(refl))
		for i, r := range refl {
			parts[i] = fmt.Sprintf("%s×%d", r, w.overThr[r])
		}
		fmt.Fprintf(&b, "; over thr: %s (%d of %d active reflectors; OWD %d, RTT/2 %d pings)",
			strings.Join(parts, " "), len(refl), c.activeReflectors(), w.owdPings, w.rttPings)
	}
	return b.String()
}

// activeReflectors is the number of the pingers (the active reflectors).
// c.reflectors also keeps the baselines of the reflectors that a
// replacement made inactive.
func (c *Core) activeReflectors() int {
	return min(c.cfg.PingerCount, len(c.link.Reflectors))
}

func dirIdx(dir Direction) int {
	if dir == DL {
		return 0
	}
	return 1
}

// EnableROS turns the stepper on. Call it before Start.
func (c *Core) EnableROS(r *RouterOSConfig) {
	c.ros = &rosState{
		step:               [2]int{r.DlStepKbps, r.UlStepKbps},
		minWriteInterval:   secondsDur(r.MinWriteIntervalS),
		upInterval:         [2]time.Duration{secondsDur(r.UpIntervalS), r.ulUpInterval()},
		upOnlyHighLoad:     r.UpOnlyHighLoad,
		downHysteresisKbp:  float64(r.DownHysteresisKbps),
		downGrace:          secondsDur(r.DownGraceS),
		graceMinLoad:       r.graceMinLoad(c.cfg.HighLoadThr),
		upBlockWindow:      r.upBlockWindow(c.cfg.BufferbloatDetectionThr),
		sampleSpan:         r.sampleSpan(),
		downMaxSteps:       [2]int{r.DownMaxSteps, r.downMaxStepsUl()},
		downMinLoad:        r.DownMinLoadPct / 100,
		downLoadWindow:     secondsDur(r.DownLoadWindowS),
		downMinLoadSamples: r.downMinLoadSamples(),
		recoverInterval:    r.recoverInterval(),
		aboveHold:          r.aboveBaseHold(),
		minHigh:            [2]time.Duration{r.aboveBaseMinHigh(), r.ulAboveBaseMinHigh()},
		minHighGap:         r.aboveBaseMinHighGap(),
		recoverFull:        r.recoverFullAfter(),
		idleRestoreBase:    r.idleRestoreBase(),
		quiet:              r.statsInterval() > 0,
		blockMin:           [2]time.Duration{max(r.aboveBaseMinHigh(), rosBlockMinDefault), max(r.ulAboveBaseMinHigh(), rosBlockMinDefault)},
	}
}

// ROSSync is an input of the stepper: the state of the gate and, if
// dlKbps > 0, the limit that is on the queue now (at the start, after the
// gate opens again, or after a change by another program). With
// resetDelays, Core forgets the delay baselines (the pings went through
// another link).
func (c *Core) ROSSync(open bool, dlKbps, ulKbps int, resetDelays bool, now time.Time) {
	s := c.ros
	if s == nil {
		return
	}
	if open != s.open {
		c.logger.Infof("[%s] routeros: gate %s", c.name, map[bool]string{true: "open", false: "closed"}[open])
	}
	s.open = open
	if dlKbps > 0 && ulKbps > 0 {
		if !s.known || s.applied != [2]int{dlKbps, ulKbps} {
			c.logger.Infof("[%s] routeros: limit on the queue %d/%d kbps (dl/ul)", c.name, dlKbps, ulKbps)
		}
		s.known = true
		s.applied = [2]int{dlKbps, ulKbps}
		s.why = [2]rosWhy{}
		// The next increase waits the full interval.
		s.lastChange = [2]time.Time{now, now}
		s.decayHeld = [2]bool{}
		c.dl.shaperRateKbps = float64(dlKbps)
		c.ul.shaperRateKbps = float64(ulKbps)
	}
	if resetDelays {
		c.reflectors = make(map[string]*reflectorDelay)
		for _, ds := range []*dirState{&c.dl, &c.ul} {
			for i := range ds.delayWindow {
				ds.delayWindow[i] = false
			}
			ds.delayWindowCount = 0
		}
		c.logger.Infof("[%s] routeros: delay baselines reset", c.name)
	}
}

// ROSApplied returns the applied limit (0, 0 if not known).
func (c *Core) ROSApplied() (dlKbps, ulKbps int) {
	if c.ros == nil || !c.ros.known {
		return 0, 0
	}
	return c.ros.applied[0], c.ros.applied[1]
}

// loadBaseKbps is the rate against which Core measures the load of a
// throughput sample at ts: the applied limit with the stepper, else the
// shaper rate. A sample covers sampleSpan before ts: if the limit went down
// in that time, the old limit applied for a part of it, and the sample is
// measured against the old limit (03.12 23:39:27: "load 187%" at 40M).
func (c *Core) loadBaseKbps(dir Direction, ts time.Time) float64 {
	if s := c.ros; s != nil && s.known {
		i := dirIdx(dir)
		if !s.changedAt[i].IsZero() && ts.Sub(s.changedAt[i]) < s.sampleSpan && s.prevApplied[i] > s.applied[i] {
			return float64(s.prevApplied[i])
		}
		return float64(s.applied[i])
	}
	return c.getDirState(dir).shaperRateKbps
}

func floorStep(v float64, step int) int {
	return int(math.Floor(v/float64(step))) * step
}

func ceilStep(v float64, step int) int {
	return int(math.Ceil(v/float64(step))) * step
}

// rosFlush decides and makes the write of the limit. Core calls it after
// each event.
func (c *Core) rosFlush(now time.Time) {
	s := c.ros
	if s == nil {
		return
	}
	// The time of the stepper does not go back. The events do not come in
	// the order of their times: a throughput sample has the time of its
	// read, and a slow read of the API comes after newer pings. On 03.12
	// a write from such a sample set lastWrite in the past, and the next
	// ping wrote again 150 ms later (min_write_interval_s 2).
	if now.Before(s.clock) {
		now = s.clock
	} else {
		s.clock = now
	}
	if !s.known {
		return
	}
	if c.state == StateIdle {
		s.idlePending = true
		// The causes from before the sleep are old.
		s.why = [2]rosWhy{}
	} else if !s.open || s.why[0].bbDecreases > 0 || s.why[1].bbDecreases > 0 {
		// Awake again: with the gate closed, the limit is taken over at
		// the gate; with bufferbloat, the normal control decides.
		s.idlePending = false
	}
	if !s.open {
		// No writes: the algorithm stays at the applied limit.
		c.dl.shaperRateKbps = float64(s.applied[0])
		c.ul.shaperRateKbps = float64(s.applied[1])
		return
	}

	restore := s.idleRestoreBase && s.idlePending
	target := s.applied
	var down, up, rec, idle [2]bool
	var full [2]time.Duration
	for _, dir := range Directions() {
		i := dirIdx(dir)
		ds := c.getDirState(dir)
		dc := c.link.DirConfig(dir)
		if ds.paused || !dc.Adjust {
			continue
		}
		step := s.step[i]
		a := s.applied[i]
		minQ := ceilStep(float64(dc.MinRateKbps), step)
		maxQ := floorStep(float64(dc.MaxRateKbps), step)
		upQ := floorStep(float64(a), step) + step

		if restore {
			if a != dc.BaseRateKbps {
				target[i] = dc.BaseRateKbps
				idle[i] = true
			}
			continue
		}

		// R is at most one step above the applied limit.
		if ds.shaperRateKbps > float64(upQ) {
			ds.shaperRateKbps = float64(upQ)
		}
		r := ds.shaperRateKbps

		switch {
		case r < float64(a)-s.downHysteresisKbp && a <= maxQ && s.downGrace > 0 &&
			s.why[i].bbDecreases > 0 && !s.graceEp[i].since.IsZero() && now.Sub(s.graceEp[i].since) < s.downGrace:
			// The start of a load: the delay of the slow start, not
			// a lower capacity. No decrease.
			s.graceHeld++
			if !s.graceLogged[i] {
				s.graceLogged[i] = true
				c.logger.Infof("[%s] routeros: [%s] decrease held: bufferbloat %.1fs after the start of load >= %.0f%% < down_grace_s %.0fs; %s",
					c.name, dir, now.Sub(s.graceEp[i].since).Seconds(), 100*s.graceMinLoad, s.downGrace.Seconds(), s.why[i].describe(c, dir, a, floorStep(r, step), now))
			}
			ds.shaperRateKbps = float64(a)
			s.why[i] = rosWhy{}
		case r < float64(a)-s.downHysteresisKbp && a <= maxQ && s.downMinLoad > 0 &&
			s.why[i].bbDecreases > 0 && !s.minLoadOK(i):
			// Bufferbloat without load (or one burst of a second): a
			// delay jump of the link, not a queue. No decrease.
			s.held++
			s.heldSinceLog++
			peak := s.peakLoad(i)
			if peak >= s.downMinLoad {
				s.heldSamples++
			}
			// At most one line each minute: on LTE, the delay jumps often.
			if s.heldLoggedAt.IsZero() || now.Sub(s.heldLoggedAt) >= time.Minute {
				c.logger.Infof("[%s] routeros: [%s] held %d decrease(s): bufferbloat at peak load %.0f%%, %d/%d samples >= %.0f%% (down_min_load_pct, down_min_load_samples); last: %s",
					c.name, dir, s.heldSinceLog, 100*peak, s.loadSamples(i, s.downMinLoad), max(1, s.downMinLoadSamples), 100*s.downMinLoad,
					s.why[i].describe(c, dir, a, floorStep(r, step), now))
				s.heldLoggedAt = now
				s.heldSinceLog = 0
			}
			ds.shaperRateKbps = float64(a)
			s.why[i] = rosWhy{}
		case r < float64(a)-s.downHysteresisKbp || a > maxQ:
			q := floorStep(r, step)
			q = max(q, minQ)
			q = min(q, maxQ)
			if q >= a {
				break
			}
			if s.aboveHold > 0 && a > dc.BaseRateKbps && a <= maxQ &&
				s.why[i].bbDecreases == 0 && s.why[i].decays > 0 {
				// Only the decay above the base rate: one step after
				// above_base_hold_s without high load.
				since := s.lastChange[i]
				if s.highLoadAt[i].After(since) {
					since = s.highLoadAt[i]
				}
				low := now.Sub(since)
				if low < s.aboveHold {
					if !s.decayHeld[i] {
						s.decayHeld[i] = true
						s.aboveHeld++
						c.logger.Infof("[%s] routeros: [%s] decay held: limit %d kbps above base %d kbps, %.0fs low load of above_base_hold_s %.0fs",
							c.name, dir, a, dc.BaseRateKbps, low.Seconds(), s.aboveHold.Seconds())
					}
					continue
				}
				q = max(q, ceilStep(float64(a), step)-step, dc.BaseRateKbps)
				s.why[i].lowLoadFor = low
			}
			if s.downMaxSteps[i] > 0 && s.why[i].bbDecreases > 0 && a <= maxQ {
				// At most down_max_steps below the limit in one write: the
				// new rate comes from the achieved rate, and at the start
				// of a load (the rate still increases) it is far below the
				// capacity. A next decrease needs a new detection (after
				// the refractory period).
				if floor := max(ceilStep(float64(a), step)-s.downMaxSteps[i]*step, minQ); q < floor {
					s.why[i].cappedFrom = q
					q = floor
				}
			}
			target[i] = q
			down[i] = true
		case upQ <= maxQ:
			highLoad := ds.loadPercent >= c.cfg.HighLoadThr
			// No step up with bufferbloat in the delay window now: R can
			// stay one step above A from before (it is not decreased in
			// the refractory period of the bufferbloat).
			bb := ds.delayWindowCount >= s.upBlockWindow
			if r >= float64(upQ) && (highLoad || !s.upOnlyHighLoad) && now.Sub(s.lastChange[i]) >= s.upInterval[i] {
				// The count of the steps that up_block_window held: one
				// for each time without a step between the holds.
				if bb && !s.upWinFlag[i] {
					s.upWinFlag[i] = true
					s.upWinHeld++
				} else if !bb {
					s.upWinFlag[i] = false
				}
			}
			if r >= float64(upQ) && (highLoad || !s.upOnlyHighLoad) && !bb && now.Sub(s.lastChange[i]) >= s.upInterval[i] {
				if s.minHigh[i] > 0 && a <= dc.BaseRateKbps && upQ > dc.BaseRateKbps {
					// The first step above the base rate: only after
					// above_base_min_high_s of high load without a break.
					if high := s.high[i].length(now); high < s.minHigh[i] {
						if !s.upHeld[i] {
							s.upHeld[i] = true
							s.minHighHeld++
							c.logger.Infof("[%s] routeros: [%s] up held: high load %.0fs of above_base_min_high_s %.0fs",
								c.name, dir, high.Seconds(), s.minHigh[i].Seconds())
						}
						continue
					}
				}
				target[i] = upQ
				up[i] = true
			} else if !highLoad && a < dc.BaseRateKbps && r >= float64(a) && s.canRecoverFull(c, ds, i, now) {
				target[i] = dc.BaseRateKbps
				up[i] = true
				rec[i] = true
				full[i] = now.Sub(s.lowSince[i])
			} else if !highLoad && upQ <= dc.BaseRateKbps && r >= float64(a) && s.canRecover(c, ds, i, now) {
				target[i] = upQ
				up[i] = true
				rec[i] = true
			}
		}
	}
	writeWait := !s.lastWrite.IsZero() && now.Sub(s.lastWrite) < s.minWriteInterval
	for _, dir := range Directions() {
		i := dirIdx(dir)
		upNow := up[i] && !rec[i] && target[i] > c.link.DirConfig(dir).BaseRateKbps
		s.noteUpBlock(c, dir, now, upNow, writeWait)
	}
	if target == s.applied {
		if restore && c.state != StateIdle {
			s.idlePending = false
		}
		return
	}
	if writeWait {
		return // a later event writes
	}
	la, ok := c.act.(LimitActuator)
	if !ok {
		return
	}
	for i := range target {
		s.why[i].recover = rec[i]
		s.why[i].idle = idle[i]
		s.why[i].recoverFull = full[i]
	}
	s.lastWrite = now
	s.writes++
	ok = la.SetLimit(target[0], target[1])
	// min_write_interval_s from the end of the write: a slow write blocks
	// the loop, and the events in the meantime keep their (older) times.
	// On 03.12 23:18 a write up that ended ~2 s after its event gave a
	// write down 18 ms after it.
	if wc, isWC := c.act.(limitWriteClock); isWC {
		if end := wc.LimitWriteEnd(); end.After(s.lastWrite) {
			s.lastWrite = end
			s.clock = end
		}
	}
	if !ok {
		s.failed++
		c.logger.Errorf("[%s] routeros: write %d/%d kbps failed, the limit stays %d/%d kbps",
			c.name, target[0], target[1], s.applied[0], s.applied[1])
		c.dl.shaperRateKbps = float64(s.applied[0])
		c.ul.shaperRateKbps = float64(s.applied[1])
		return
	}
	c.logger.Infof("[%s] routeros: limit %d/%d -> %d/%d kbps (dl/ul; load %.0f%%/%.0f%%, achieved %.0f/%.0f kbps)",
		c.name, s.applied[0], s.applied[1], target[0], target[1], 100*c.dl.loadPercent, 100*c.ul.loadPercent, c.dl.achievedKbps, c.ul.achievedKbps)
	for _, dir := range Directions() {
		i := dirIdx(dir)
		if target[i] == s.applied[i] {
			continue
		}
		c.logger.Infof("[%s] routeros: [%s] %s", c.name, dir, s.why[i].describe(c, dir, s.applied[i], target[i], now))
		if down[i] {
			s.downWrites++
			switch {
			case s.why[i].bbDecreases > 0:
				s.downBBWrites++
				s.cuts[i].add((s.applied[i]-target[i])/s.step[i], s.why[i].cappedFrom > 0)
			case s.why[i].decays > 0:
				s.decayWrites++
			}
		}
		s.why[i] = rosWhy{}
		if up[i] {
			s.upWrites++
			if target[i] > c.link.DirConfig(dir).BaseRateKbps {
				s.ep[i].stepped = true
			}
		}
		if rec[i] {
			s.recoverWrites++
		}
		if full[i] > 0 {
			s.recoverFullWrites++
		}
		if idle[i] {
			s.idleWrites++
		}
		s.lastChange[i] = now
		s.decayHeld[i] = false
		s.upHeld[i] = false
		c.getDirState(dir).shaperRateKbps = float64(target[i])
		ds := c.getDirState(dir)
		ds.lastRequestedKbps = target[i]
		ds.rateChanges++
	}
	for i := range target {
		if target[i] != s.applied[i] {
			s.prevApplied[i] = s.applied[i]
			s.changedAt[i] = s.lastWrite
		}
	}
	s.applied = target
	if restore && c.state != StateIdle {
		s.idlePending = false
	}
}

// canRecover reports whether direction i can go one step toward the base
// rate: RUNNING (the delays are measured), the interval after the last
// change and after the last bufferbloat, and no bufferbloat in the delay
// window now.
func (s *rosState) canRecover(c *Core, ds *dirState, i int, now time.Time) bool {
	return s.recoverInterval > 0 && c.state == StateRunning &&
		now.Sub(s.lastChange[i]) >= s.recoverInterval &&
		now.Sub(s.lastBB[i]) >= s.recoverInterval &&
		ds.delayWindowCount < c.cfg.BufferbloatDetectionThr
}

// canRecoverFull reports whether direction i can go to the base rate with
// one write: RUNNING, base_recover_full_after_s of low load without a break
// and without bufferbloat (as for the steps: the bufferbloat that
// down_min_load_pct does not hold), and no bufferbloat in the delay window
// now.
func (s *rosState) canRecoverFull(c *Core, ds *dirState, i int, now time.Time) bool {
	return s.recoverFull > 0 && c.state == StateRunning &&
		!s.lowSince[i].IsZero() && now.Sub(s.lowSince[i]) >= s.recoverFull &&
		now.Sub(s.lastBB[i]) >= s.recoverFull &&
		ds.delayWindowCount < c.cfg.BufferbloatDetectionThr
}

// rosHighStreak is a time of high load. Low load ends it only after the
// gap (since the last sample with high load); a shorter dip is a part of
// it. Gap 0: the first low sample ends it.
type rosHighStreak struct {
	since, last time.Time // zero since: no streak now
}

// update adds a throughput sample. It returns the length (from the first to
// the last sample with high load) of a streak that the sample ended.
func (h *rosHighStreak) update(ts time.Time, high bool, gap time.Duration) (time.Duration, bool) {
	if high {
		if h.since.IsZero() {
			h.since = ts
		}
		h.last = ts
		return 0, false
	}
	if h.since.IsZero() || ts.Sub(h.last) <= gap {
		return 0, false
	}
	d := h.last.Sub(h.since)
	h.since = time.Time{}
	return d, true
}

// length is the time from the start of the streak to now (0: no streak).
func (h *rosHighStreak) length(now time.Time) time.Duration {
	if h.since.IsZero() {
		return 0
	}
	return now.Sub(h.since)
}
