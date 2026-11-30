// SPDX-License-Identifier: GPL-2.0
//
// This file is part of cake-autorate-ros, a fork of cake-autorate-go
// (https://github.com/megglos/cake-autorate-go), itself a Go rewrite of
// cake-autorate (https://github.com/lynxthecat/cake-autorate).
// Licensed under GPL-2.0

package main

import (
	"math"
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

	// open: the program can write the limit.
	open bool
	// known: applied has the limit of the queue.
	known      bool
	applied    [2]int
	lastWrite  time.Time
	lastChange [2]time.Time

	writes     int
	failed     int
	downWrites int
	upWrites   int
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
		// The next increase waits the full interval.
		s.lastChange = [2]time.Time{now, now}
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
	if !s.open {
		// No writes: the algorithm stays at the applied limit.
		c.dl.shaperRateKbps = float64(s.applied[0])
		c.ul.shaperRateKbps = float64(s.applied[1])
		return
	}

	target := s.applied
	var down, up [2]bool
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

		// R is at most one step above the applied limit.
		if ds.shaperRateKbps > float64(upQ) {
			ds.shaperRateKbps = float64(upQ)
		}
		r := ds.shaperRateKbps

		switch {
		case r < float64(a)-s.downHysteresisKbp || a > maxQ:
			q := floorStep(r, step)
			q = max(q, minQ)
			q = min(q, maxQ)
			if q < a {
				target[i] = q
				down[i] = true
			}
		case r >= float64(upQ) && upQ <= maxQ:
			if s.upOnlyHighLoad && ds.loadPercent < c.cfg.HighLoadThr {
				continue
			}
			if now.Sub(s.lastChange[i]) < s.upInterval {
				continue
			}
			target[i] = upQ
			up[i] = true
		}
	}
	if target == s.applied {
		return
	}
	if !s.lastWrite.IsZero() && now.Sub(s.lastWrite) < s.minWriteInterval {
		return // a later event writes
	}
	la, ok := c.act.(LimitActuator)
	if !ok {
		return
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
		if down[i] {
			s.downWrites++
		}
		if up[i] {
			s.upWrites++
		}
		s.lastChange[i] = now
		c.getDirState(dir).shaperRateKbps = float64(target[i])
		ds := c.getDirState(dir)
		ds.lastRequestedKbps = target[i]
		ds.rateChanges++
	}
	s.applied = target
}
