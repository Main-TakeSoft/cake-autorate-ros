// SPDX-License-Identifier: GPL-2.0
//
// This file is part of cake-autorate-ros, a fork of cake-autorate-go
// (https://github.com/megglos/cake-autorate-go), itself a Go rewrite of
// cake-autorate (https://github.com/lynxthecat/cake-autorate).
// Licensed under GPL-2.0

package main

import (
	"sort"
	"time"
)

// The replacement of the reflectors in the RouterOS mode. On 2 December, a
// loss on the LTE link gave 42 replacements in two minutes (one each ~3 s):
// each active reflector missed 3-6 of 60 replies, but not at the same time,
// thus "more than half of the active reflectors miss replies" (pinger.go)
// did not see a loss on the link. Each replacement put a spare with a clean
// window in place of a bad reflector, and restarted all the pingers. Here:
//
//   - Loss on the link: when at least half of the active reflectors (and at
//     least 2) are at or above reflector_misbehaving_detection_thr in the
//     same window, nothing is replaced, except a reflector that misses half
//     of its window or more while another one is healthy (it does not
//     operate: upstream also replaces it in a loss on the link).
//   - After a replacement, the loss counts of all the active reflectors
//     start again (the restart of the pingers and the old window say
//     nothing about the new set), and the next replacement waits at least
//     reflector_replace_min_interval_s.
//   - At most reflector_replace_max_per_min replacements in 60 s.
//
// With a limit (one of the two keys set), one reflector is replaced at each
// health check: the one with the most missed replies.

// rosReflectorGuard limits the replacements of the reflectors.
type rosReflectorGuard struct {
	minInterval time.Duration // 0: no minimum interval, no reset of the counts
	maxPerMin   int           // 0: no limit
	last        []time.Time   // the replacements of the last 60 s
	postponed   bool          // a postponement is logged
	linkLoss    bool
	replaced    int
	held        int // health checks with a candidate that the limits held
	// lossEpisodes: the starts of a loss on the link (most of the active
	// reflectors miss replies in the same window).
	lossEpisodes int
}

func newROSReflectorGuard(r *RouterOSConfig) *rosReflectorGuard {
	return &rosReflectorGuard{minInterval: r.reflectorReplaceMinInterval(), maxPerMin: r.reflectorReplaceMaxPerMin()}
}

// limited reports whether the guard replaces one reflector at a time.
func (g *rosReflectorGuard) limited() bool {
	return g.minInterval > 0 || g.maxPerMin > 0
}

// wait returns why a replacement must wait now ("" if it can go).
func (g *rosReflectorGuard) wait(now time.Time) string {
	n := 0
	for _, t := range g.last {
		if now.Sub(t) < time.Minute {
			g.last[n] = t
			n++
		}
	}
	g.last = g.last[:n]
	if g.minInterval > 0 && n > 0 && now.Sub(g.last[n-1]) < g.minInterval {
		return "reflector_replace_min_interval_s"
	}
	if g.maxPerMin > 0 && n >= g.maxPerMin {
		return "reflector_replace_max_per_min"
	}
	return ""
}

func (g *rosReflectorGuard) note(now time.Time) {
	g.last = append(g.last, now)
	g.postponed = false
	g.replaced++
}

// rosReplaceCandidates returns the indexes of the active reflectors to
// replace (the most missed replies first) and whether the loss is on the
// link. missed are the missed replies of the active reflectors in their
// windows of the given size.
func rosReplaceCandidates(missed []int, window, thr int) (cand []int, linkLoss bool) {
	bad, healthy := 0, 0
	for _, m := range missed {
		if m >= thr {
			bad++
		} else {
			healthy++
		}
	}
	linkLoss = bad >= 2 && 2*bad >= len(missed)
	for i, m := range missed {
		if m < thr {
			continue
		}
		if linkLoss && !(healthy > 0 && 2*m >= window) {
			continue
		}
		cand = append(cand, i)
	}
	sort.SliceStable(cand, func(a, b int) bool { return missed[cand[a]] > missed[cand[b]] })
	return cand, linkLoss
}

// rosReplacePlan is the decision of one health check.
type rosReplacePlan struct {
	replace     []int  // the indexes of the active reflectors to replace now
	linkLoss    bool   // the loss is on the link
	lossStarted bool   // linkLoss, and not at the last check
	bad         int    // active reflectors at or above the threshold
	postpone    int    // the candidate that the limits hold (-1: none)
	postponeLog bool   // log the postponement (the first of an episode)
	why         string // the limit that holds it
}

// plan decides the replacements of one health check. missed are the missed
// replies of the active reflectors in their windows of the given size. It
// counts the replacements as done.
func (g *rosReflectorGuard) plan(missed []int, window, thr int, now time.Time) rosReplacePlan {
	cand, linkLoss := rosReplaceCandidates(missed, window, thr)
	p := rosReplacePlan{linkLoss: linkLoss, lossStarted: linkLoss && !g.linkLoss, postpone: -1}
	g.linkLoss = linkLoss
	if p.lossStarted {
		g.lossEpisodes++
	}
	for _, m := range missed {
		if m >= thr {
			p.bad++
		}
	}
	for _, i := range cand {
		if g.limited() {
			if why := g.wait(now); why != "" {
				g.held++
				p.postpone, p.why, p.postponeLog = i, why, !g.postponed
				g.postponed = true
				break
			}
		}
		p.replace = append(p.replace, i)
		g.note(now)
		if g.limited() {
			break
		}
	}
	return p
}

// rosReplaceUnhealthy is ReplaceUnhealthy of the RouterOS mode (see the top
// of the file). It returns the spares that it made active. Without a spare,
// nothing changes.
func (pm *PingerManager) rosReplaceUnhealthy(g *rosReflectorGuard, now time.Time) []string {
	pm.mu.Lock()
	defer pm.mu.Unlock()

	activeCount := min(pm.cfg.PingerCount, len(pm.reflectors))
	if len(pm.reflectors) <= activeCount {
		return nil
	}
	thr := pm.cfg.ReflectorMisbehavingDetectionThr
	window := pm.cfg.ReflectorMisbehavingDetectionWindow
	missed := make([]int, activeCount)
	for i, r := range pm.reflectors[:activeCount] {
		missed[i] = pm.missedLocked(r)
	}
	p := g.plan(missed, window, thr, now)
	pm.linkLoss = p.linkLoss
	if p.lossStarted {
		pm.logger.Infof("[%s] %d of %d reflectors miss replies in the same window: loss on the link, no replacement (only reflectors that do not reply)",
			pm.link.Name, p.bad, activeCount)
	}
	if p.postponeLog {
		pm.logger.Infof("[%s] replacement of reflector %s (missed %d/%d) postponed: %s",
			pm.link.Name, pm.reflectors[p.postpone], missed[p.postpone], window, p.why)
	}
	if len(p.replace) == 0 {
		return nil
	}

	names := make([]string, len(p.replace))
	for k, i := range p.replace {
		names[k] = pm.reflectors[i]
	}
	var promoted []string
	for k, name := range names {
		i := indexOf(pm.reflectors[:activeCount], name)
		pm.logger.Infof("[%s] replacing misbehaving reflector %s (missed %d/%d)", pm.link.Name, name, missed[p.replace[k]], window)
		if state := pm.states[name]; state != nil {
			state.mu.Lock()
			state.Active = false
			state.mu.Unlock()
		}
		pm.reflectors = append(pm.reflectors[:i], pm.reflectors[i+1:]...)
		pm.reflectors = append(pm.reflectors, name)
		promoted = append(promoted, pm.reflectors[activeCount-1])
	}
	// The spares start with a clean window; with
	// reflector_replace_min_interval_s, so do the other active reflectors.
	reset := promoted
	if g.minInterval > 0 {
		reset = pm.reflectors[:activeCount]
	}
	for _, r := range reset {
		if state := pm.states[r]; state != nil {
			state.mu.Lock()
			state.MissedWindow = make([]bool, window)
			state.MissedIdx = 0
			state.mu.Unlock()
		}
	}
	return promoted
}

// missedLocked returns the missed replies in the window of a reflector.
func (pm *PingerManager) missedLocked(r string) int {
	state := pm.states[r]
	if state == nil {
		return 0
	}
	state.mu.Lock()
	defer state.mu.Unlock()
	n := 0
	for _, m := range state.MissedWindow {
		if m {
			n++
		}
	}
	return n
}

func indexOf(l []string, v string) int {
	for i, s := range l {
		if s == v {
			return i
		}
	}
	return -1
}

// replaceUnhealthy replaces the reflectors that do not operate: with the
// guard in the RouterOS mode, else as upstream. The health check of the
// LinkController calls it (ROS hook in loop).
func (c *LinkController) replaceUnhealthy(now time.Time) []string {
	if c.ros == nil {
		return c.pingerMgr.ReplaceUnhealthy()
	}
	return c.pingerMgr.rosReplaceUnhealthy(c.ros.reflGuard, now)
}
