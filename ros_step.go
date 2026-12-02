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

// LimitActuator writes the limit of the two directions. It returns false if
// the write failed. RecordingCore and LinkController implement it.
type LimitActuator interface {
	SetLimit(dlKbps, ulKbps int) bool
}

type rosState struct {
	step              [2]int
	minWriteInterval  time.Duration
	upInterval        time.Duration
	upOnlyHighLoad    bool
	downHysteresisKbp float64
	downMinLoad       float64 // fraction, 0: off
	downLoadWindow    time.Duration
	recoverInterval   time.Duration // 0: no recovery
	aboveHold         time.Duration // 0: no hold of the decay above the base rate
	minHigh           time.Duration // 0: the first step above the base rate does not wait
	recoverFull       time.Duration // 0: no full recovery to the base rate
	idleRestoreBase   bool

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
		if _, ended := s.high[i].update(stats.Timestamp, high, s.minHighGap); ended {
			s.upHeld[i] = false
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
				if s.downMinLoad == 0 || s.peakLoad(dirIdx(dir)) >= s.downMinLoad {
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
func (w *rosWhy) describe(c *Core, dir Direction, from, to int) string {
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
		fmt.Fprintf(&b, "up: high load %.0f%%", 100*ds.loadPercent)
	case w.bbDecreases > 0:
		fmt.Fprintf(&b, "down: bufferbloat, %d decreases, window %d/%d (thr %d), achieved %.0f kbps",
			w.bbDecreases, w.windowCount, len(ds.delayWindow), c.cfg.BufferbloatDetectionThr, w.achievedKbps)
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
		fmt.Fprintf(&b, "; max delta %.1f ms > thr %.1f ms (%s, RTT %.1f ms)",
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
		fmt.Fprintf(&b, "; over thr: %s (%d of %d reflectors; OWD %d, RTT/2 %d pings)",
			strings.Join(parts, " "), len(refl), len(c.reflectors), w.owdPings, w.rttPings)
	}
	return b.String()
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
		step:              [2]int{r.DlStepKbps, r.UlStepKbps},
		minWriteInterval:  secondsDur(r.MinWriteIntervalS),
		upInterval:        secondsDur(r.UpIntervalS),
		upOnlyHighLoad:    r.UpOnlyHighLoad,
		downHysteresisKbp: float64(r.DownHysteresisKbps),
		downMinLoad:       r.DownMinLoadPct / 100,
		downLoadWindow:    secondsDur(r.DownLoadWindowS),
		recoverInterval:   r.recoverInterval(),
		aboveHold:         r.aboveBaseHold(),
		minHigh:           r.aboveBaseMinHigh(),
		minHighGap:        r.aboveBaseMinHighGap(),
		recoverFull:       r.recoverFullAfter(),
		idleRestoreBase:   r.idleRestoreBase(),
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

// loadBaseKbps is the rate against which Core measures the load: the
// applied limit with the stepper, else the shaper rate.
func (c *Core) loadBaseKbps(dir Direction) float64 {
	if c.ros != nil && c.ros.known {
		return float64(c.ros.applied[dirIdx(dir)])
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
		case r < float64(a)-s.downHysteresisKbp && a <= maxQ && s.downMinLoad > 0 &&
			s.why[i].bbDecreases > 0 && s.peakLoad(i) < s.downMinLoad:
			// Bufferbloat without load: a delay jump of the link, not
			// a queue. No decrease.
			s.held++
			s.heldSinceLog++
			// At most one line each minute: on LTE, the delay jumps often.
			if s.heldLoggedAt.IsZero() || now.Sub(s.heldLoggedAt) >= time.Minute {
				c.logger.Infof("[%s] routeros: [%s] held %d decrease(s): bufferbloat at peak load %.0f%% < down_min_load_pct %.0f%%; last: %s",
					c.name, dir, s.heldSinceLog, 100*s.peakLoad(i), 100*s.downMinLoad, s.why[i].describe(c, dir, a, floorStep(r, step)))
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
			target[i] = q
			down[i] = true
		case upQ <= maxQ:
			highLoad := ds.loadPercent >= c.cfg.HighLoadThr
			if r >= float64(upQ) && (highLoad || !s.upOnlyHighLoad) && now.Sub(s.lastChange[i]) >= s.upInterval {
				if s.minHigh > 0 && a <= dc.BaseRateKbps && upQ > dc.BaseRateKbps {
					// The first step above the base rate: only after
					// above_base_min_high_s of high load without a break.
					if high := s.high[i].length(now); high < s.minHigh {
						if !s.upHeld[i] {
							s.upHeld[i] = true
							s.minHighHeld++
							c.logger.Infof("[%s] routeros: [%s] up held: high load %.0fs of above_base_min_high_s %.0fs",
								c.name, dir, high.Seconds(), s.minHigh.Seconds())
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
	if target == s.applied {
		if restore && c.state != StateIdle {
			s.idlePending = false
		}
		return
	}
	if !s.lastWrite.IsZero() && now.Sub(s.lastWrite) < s.minWriteInterval {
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
	if !la.SetLimit(target[0], target[1]) {
		s.failed++
		c.logger.Errorf("[%s] routeros: write %d/%d kbps failed, the limit stays %d/%d kbps",
			c.name, target[0], target[1], s.applied[0], s.applied[1])
		c.dl.shaperRateKbps = float64(s.applied[0])
		c.ul.shaperRateKbps = float64(s.applied[1])
		return
	}
	c.logger.Infof("[%s] routeros: limit %d/%d -> %d/%d kbps (dl/ul; load %.0f%%/%.0f%%)",
		c.name, s.applied[0], s.applied[1], target[0], target[1], 100*c.dl.loadPercent, 100*c.ul.loadPercent)
	for _, dir := range Directions() {
		i := dirIdx(dir)
		if target[i] == s.applied[i] {
			continue
		}
		c.logger.Infof("[%s] routeros: [%s] %s", c.name, dir, s.why[i].describe(c, dir, s.applied[i], target[i]))
		s.why[i] = rosWhy{}
		if down[i] {
			s.downWrites++
		}
		if up[i] {
			s.upWrites++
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
