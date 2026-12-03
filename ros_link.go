// SPDX-License-Identifier: GPL-2.0
//
// This file is part of cake-autorate-ros, a fork of cake-autorate-go
// (https://github.com/megglos/cake-autorate-go), itself a Go rewrite of
// cake-autorate (https://github.com/lynxthecat/cake-autorate).
// Licensed under GPL-2.0

package main

import (
	"context"
	"errors"
	"fmt"
	"sync"
	"time"

	"github.com/go-routeros/routeros/v3"
)

type rosEventKind int

const (
	// rosEvSync: the gate state and (if dl > 0) the limit on the queue.
	rosEvSync rosEventKind = iota
	// rosEvObserve: the limit on the queue, read while the gate is open.
	rosEvObserve
)

type rosEvent struct {
	kind   rosEventKind
	open   bool
	dl, ul int
	reset  bool
	at     time.Time
}

// rosLink is the RouterOS side of a LinkController: a goroutine that reads
// the counters and the gate (readAPI), and the writes of the limit from the
// goroutine of the controller (writeAPI).
type rosLink struct {
	cfg    *RouterOSConfig
	name   string
	logger *Logger

	readAPI  rosAPI
	writeAPI rosAPI
	events   chan rosEvent

	// writeMu guards writeAPI, queueID and writeUsed: the goroutine of the
	// controller writes the limit, keepWrite keeps the session.
	writeMu   sync.Mutex
	writeUsed time.Time // the last command of writeAPI
	queueID   string

	// Only the goroutine of the controller uses these.
	lastWriteAt time.Time
	reflGuard   *rosReflectorGuard
	statsTicker *time.Ticker // routeros.stats_interval_min (nil: not started or off)
	// monitor is the stream of monitor-traffic (nil: rosMonitorTraffic;
	// tests set it). It calls on for each reply until an error or ctx.
	monitor func(ctx context.Context, on func(rxBps, txBps int64)) error

	// Only the goroutine of run uses these.
	started   bool
	gateOpen  bool
	lteSince  time.Time
	errLogged time.Time
	failing   bool
}

func newROSLink(cfg *RouterOSConfig, name string, logger *Logger) *rosLink {
	return &rosLink{
		cfg:       cfg,
		name:      name,
		logger:    logger,
		readAPI:   newROSConn(cfg, "read", logger),
		writeAPI:  newROSConn(cfg, "write", logger),
		events:    make(chan rosEvent, 10),
		reflGuard: newROSReflectorGuard(cfg),
	}
}

// rosWriteKeepalive is the most time without a command on the session of
// the writes: then keepWrite runs a command (and connects again after an
// error). On 03.12 23:38:30 the first write after 73 s connected again.
const rosWriteKeepalive = 10 * time.Second

// keepWrite keeps the session of the writes open until ctx ends: it
// connects at the start, and runs a command after rosWriteKeepalive without
// a write. A broken session connects again here, not at the next write in
// the loop. It does not wait for a write: then it tries later.
func (r *rosLink) keepWrite(ctx context.Context) {
	tick := time.NewTicker(time.Second)
	defer tick.Stop()
	for {
		if r.writeMu.TryLock() {
			if time.Since(r.writeUsed) >= rosWriteKeepalive {
				r.keepalive()
			}
			r.writeMu.Unlock()
		}
		select {
		case <-ctx.Done():
			return
		case <-tick.C:
		}
	}
}

// keepalive runs a command on writeAPI; after an error of the session it
// connects again at once. The caller holds writeMu.
func (r *rosLink) keepalive() {
	r.writeUsed = time.Now()
	_, err := r.writeAPI.Run("/system/identity/print")
	if err == nil {
		return
	}
	r.queueID = ""
	if _, err2 := r.writeAPI.Run("/system/identity/print"); err2 != nil {
		r.logger.Debugf("[%s] routeros write: keepalive: %v; %v", r.name, err, err2)
		return
	}
	r.logger.Infof("[%s] routeros write: the session was broken (%v), connected again", r.name, err)
}

// logErr logs a read error: the first one, then at most each minute.
func (r *rosLink) logErr(now time.Time, format string, args ...any) {
	if !r.failing || now.Sub(r.errLogged) >= time.Minute {
		r.logger.Errorf("[%s] routeros: "+format, append([]any{r.name}, args...)...)
		r.errLogged = now
	}
	r.failing = true
}

func (r *rosLink) ok() {
	if r.failing {
		r.logger.Infof("[%s] routeros: reads work again", r.name)
		r.failing = false
	}
}

func (r *rosLink) send(ctx context.Context, ev rosEvent) {
	select {
	case r.events <- ev:
	case <-ctx.Done():
	}
}

// run reads the counters of the interface and sends the throughput to
// rateCh. Each gate_interval_s, it checks the gate. It ends with ctx.
func (r *rosLink) run(ctx context.Context, rateCh chan<- RateStats) {
	defer r.readAPI.Close()
	if r.cfg.CountersSource == rosCountersMonitor {
		r.runMonitor(ctx, rateCh)
		return
	}
	interval := time.Duration(r.cfg.CountersIntervalMs) * time.Millisecond
	ticker := time.NewTicker(interval)
	defer ticker.Stop()

	// The throughput over counters_window_ms (ros_counters.go).
	win := rosCounterWindow{window: time.Duration(r.cfg.CountersWindowMs) * time.Millisecond}
	var nextGate time.Time
	for {
		select {
		case <-ctx.Done():
			return
		case <-ticker.C:
		}
		now := time.Now()
		if !now.Before(nextGate) {
			nextGate = now.Add(secondsDur(r.cfg.GateIntervalS))
			r.checkGate(ctx, now)
		}
		t0 := time.Now()
		rx, tx, err := r.readCounters()
		// The time of the counters: the middle of the request (a slow
		// reply does not move the sample).
		t := t0.Add(time.Since(t0) / 2)
		if err != nil {
			r.logErr(t, "reading counters (%s): %v", r.counterName(), err)
			win.reset()
			continue
		}
		r.ok()
		if dlBps, ulBps, ok := win.add(t, float64(rx), float64(tx)); ok {
			stats := RateStats{
				DlRateKbps: counterKbps(int64(dlBps), 1),
				UlRateKbps: counterKbps(int64(ulBps), 1),
				Timestamp:  t,
			}
			select {
			case rateCh <- stats:
			case <-ctx.Done():
				return
			}
		}
	}
}

// runMonitor is run with counters_source monitor: a goroutine gets the
// stream of /interface/monitor-traffic (one reply each second, on its own
// API connection), and this loop checks the gate.
func (r *rosLink) runMonitor(ctx context.Context, rateCh chan<- RateStats) {
	monitor := r.monitor
	if monitor == nil {
		monitor = func(ctx context.Context, on func(rxBps, txBps int64)) error {
			return rosMonitorTraffic(ctx, r.cfg, r.cfg.Interface, r.logger, on)
		}
	}
	go func() {
		var failing bool
		var logged time.Time
		for ctx.Err() == nil {
			err := monitor(ctx, func(rxBps, txBps int64) {
				if failing {
					r.logger.Infof("[%s] routeros: monitor-traffic works again", r.name)
					failing = false
				}
				select {
				case rateCh <- RateStats{DlRateKbps: float64(rxBps) / 1000, UlRateKbps: float64(txBps) / 1000, Timestamp: time.Now()}:
				case <-ctx.Done():
				}
			})
			if ctx.Err() != nil {
				return
			}
			if now := time.Now(); !failing || now.Sub(logged) >= time.Minute {
				r.logger.Errorf("[%s] routeros: monitor-traffic %s: %v", r.name, r.cfg.Interface, err)
				logged = now
			}
			failing = true
			select {
			case <-ctx.Done():
				return
			case <-time.After(time.Second):
			}
		}
	}()
	ticker := time.NewTicker(time.Second)
	defer ticker.Stop()
	var nextGate time.Time
	for {
		select {
		case <-ctx.Done():
			return
		case <-ticker.C:
		}
		if now := time.Now(); !now.Before(nextGate) {
			nextGate = now.Add(secondsDur(r.cfg.GateIntervalS))
			r.checkGate(ctx, now)
		}
	}
}

// readCounters reads the byte counters of the source (counters_source):
// rx is the download, tx the upload.
func (r *rosLink) readCounters() (rx, tx int64, err error) {
	if r.cfg.CountersSource == rosCountersQueue {
		return rosReadQueueBytes(r.readAPI, r.cfg.Queue)
	}
	return rosReadCounters(r.readAPI, r.cfg.Interface)
}

func (r *rosLink) counterName() string {
	switch r.cfg.CountersSource {
	case rosCountersQueue:
		return "queue " + r.cfg.Queue
	case rosCountersMonitor:
		return "monitor-traffic " + r.cfg.Interface
	}
	return "interface " + r.cfg.Interface
}

// checkGate reads the active default route and, if needed, the limit of
// the queue, and sends the events of the gate.
func (r *rosLink) checkGate(ctx context.Context, now time.Time) {
	iface, err := rosActiveInterface(r.readAPI)
	if err != nil {
		r.logErr(now, "reading the default route: %v", err)
		return
	}
	active := iface == r.cfg.GateInterface
	readQueue := func() (int, int, bool) {
		_, dl, ul, err := rosReadQueue(r.readAPI, r.cfg.Queue)
		if err != nil {
			r.logErr(now, "reading queue %s: %v", r.cfg.Queue, err)
			return 0, 0, false
		}
		return dl, ul, true
	}

	switch {
	case !r.started:
		if active {
			dl, ul, ok := readQueue()
			if !ok {
				return
			}
			r.gateOpen = true
			r.send(ctx, rosEvent{kind: rosEvSync, open: true, dl: dl, ul: ul, at: now})
		} else {
			r.logger.Infof("[%s] routeros: the active default route goes through %q, not %q: no writes", r.name, iface, r.cfg.GateInterface)
			r.gateOpen = false
			r.send(ctx, rosEvent{kind: rosEvSync, open: false, at: now})
		}
		r.started = true

	case r.gateOpen && !active:
		r.logger.Infof("[%s] routeros: the active default route goes through %q, not %q: no writes", r.name, iface, r.cfg.GateInterface)
		r.gateOpen = false
		r.lteSince = time.Time{}
		r.send(ctx, rosEvent{kind: rosEvSync, open: false, at: now})

	case !r.gateOpen && active:
		if r.lteSince.IsZero() {
			r.lteSince = now
			r.logger.Infof("[%s] routeros: %s is active again, writes in %.0fs", r.name, r.cfg.GateInterface, r.cfg.ResumeDelayS)
		}
		if now.Sub(r.lteSince) < secondsDur(r.cfg.ResumeDelayS) {
			return
		}
		dl, ul, ok := readQueue()
		if !ok {
			return
		}
		r.gateOpen = true
		r.lteSince = time.Time{}
		r.send(ctx, rosEvent{kind: rosEvSync, open: true, dl: dl, ul: ul, reset: true, at: now})

	case !r.gateOpen && !active:
		r.lteSince = time.Time{}

	default: // open and active
		dl, ul, ok := readQueue()
		if !ok {
			return
		}
		r.send(ctx, rosEvent{kind: rosEvObserve, dl: dl, ul: ul, at: now})
	}
}

// initROS sets up a LinkController for a RouterOS queue: no CAKE and no
// sysfs on this host. NewLinkController calls it.
func (c *LinkController) initROS(recorder *Recorder) {
	r := c.cfg.RouterOS
	c.shaper = nil
	c.monitor = nil
	c.ros = newROSLink(r, c.name, c.logger)
	c.core = NewRecordingCore(c.link, c.cfg, r.MTUDl, r.MTUUl, c, recorder, c.logger)
	c.core.Core().EnableROS(r)
	c.pingerMgr.quietRestarts = r.statsInterval() > 0
	mode := "writes"
	if r.DryRun {
		mode = "DRY RUN (no writes)"
	}
	c.logger.Infof("[%s] routeros: %s, queue %s, interface %s, gate %s, steps %d/%d kbps, throughput from %s, %s",
		c.name, r.Address, r.Queue, r.Interface, r.GateInterface, r.DlStepKbps, r.UlStepKbps, c.ros.counterName(), mode)
}

// rosEvents returns the channel of the RouterOS events (nil without
// RouterOS: a nil channel never receives).
func (c *LinkController) rosEvents() <-chan rosEvent {
	if c.ros == nil {
		return nil
	}
	return c.ros.events
}

func (c *LinkController) handleROSEvent(ev rosEvent) {
	switch ev.kind {
	case rosEvSync:
		c.core.ROSSync(ev.open, ev.dl, ev.ul, ev.reset, ev.at)
	case rosEvObserve:
		dl, ul := c.core.Core().ROSApplied()
		if dl == ev.dl && ul == ev.ul {
			return
		}
		if c.ros.cfg.DryRun {
			c.logger.Debugf("[%s] routeros: DRY: queue %d/%d kbps, simulated %d/%d kbps", c.name, ev.dl, ev.ul, dl, ul)
			return
		}
		// A read near a write can show the limit before the write.
		if ev.at.Before(c.ros.lastWriteAt.Add(time.Second)) {
			return
		}
		c.logger.Infof("[%s] routeros: another program changed the limit: %d/%d kbps (dl/ul), takes it over", c.name, ev.dl, ev.ul)
		c.core.ROSSync(true, ev.dl, ev.ul, false, ev.at)
	}
}

// rosStatsC returns the ticks of the stats line (nil without RouterOS or
// with stats_interval_min 0). The first call (in the loop) starts the
// ticker.
func (c *LinkController) rosStatsC() <-chan time.Time {
	if c.ros == nil {
		return nil
	}
	if c.ros.statsTicker == nil {
		d := c.ros.cfg.statsInterval()
		if d <= 0 {
			return nil
		}
		c.ros.statsTicker = time.NewTicker(d)
	}
	return c.ros.statsTicker.C
}

// LimitWriteEnd implements limitWriteClock: the end of the last write.
func (c *LinkController) LimitWriteEnd() time.Time {
	if c.ros == nil {
		return time.Time{}
	}
	return c.ros.lastWriteAt
}

// SetLimit implements LimitActuator. Only the goroutine of Run calls it.
func (c *LinkController) SetLimit(dlKbps, ulKbps int) bool {
	r := c.ros
	if r == nil {
		return false
	}
	ml := formatMaxLimit(dlKbps, ulKbps)
	if r.cfg.DryRun {
		c.logger.Infof("[%s] routeros: DRY: /queue simple set %s max-limit=%s", c.name, r.cfg.Queue, ml)
		return true
	}
	start := time.Now()
	defer func() { r.lastWriteAt = time.Now() }()
	err := r.writeLimit(ml)
	// A slow write blocks the loop (the events wait).
	if d := time.Since(start); d >= time.Second {
		c.logger.Infof("[%s] routeros: the write of max-limit=%s took %.1fs", c.name, ml, d.Seconds())
	}
	return err == nil
}

// writeLimit sets max-limit. After an error of the connection (EOF, a
// timeout: rosConn closes it), it connects again and tries once more: on
// 03.12 a broken API session gave "EOF" and a failed write. A second write
// is safe also if the first one came through (it sets a value). An error
// of RouterOS (!trap) is not tried again.
func (r *rosLink) writeLimit(ml string) error {
	r.writeMu.Lock()
	defer r.writeMu.Unlock()
	defer func() { r.writeUsed = time.Now() }()
	var err error
	for attempt := 1; attempt <= 2; attempt++ {
		err = r.writeOnce(ml)
		if err == nil {
			if attempt > 1 {
				r.logger.Infof("[%s] routeros: max-limit=%s set after a reconnect", r.name, ml)
			}
			return nil
		}
		var devErr *routeros.DeviceError
		if attempt == 1 && !errors.As(err, &devErr) {
			r.logger.Infof("[%s] routeros: setting max-limit=%s: %v; reconnecting, one more try", r.name, ml, err)
			continue
		}
		break
	}
	r.logger.Errorf("[%s] routeros: setting max-limit=%s: %v", r.name, ml, err)
	return err
}

func (r *rosLink) writeOnce(ml string) error {
	if r.queueID == "" {
		id, _, _, err := rosReadQueue(r.writeAPI, r.cfg.Queue)
		if err != nil {
			return fmt.Errorf("finding queue %s: %w", r.cfg.Queue, err)
		}
		r.queueID = id
	}
	if _, err := r.writeAPI.Run("/queue/simple/set", "=.id="+r.queueID, "=max-limit="+ml); err != nil {
		r.queueID = ""
		return err
	}
	return nil
}

// rosStop sets the stop limit (if configured) at a normal stop, while the
// gate is open.
func (c *LinkController) rosStop() {
	r := c.ros
	if r == nil {
		return
	}
	defer func() {
		r.writeMu.Lock()
		r.writeAPI.Close()
		r.writeMu.Unlock()
	}()
	if r.statsTicker != nil {
		r.statsTicker.Stop()
		c.logger.Infof("%s%s", c.core.Core().ROSStatsLine(r.reflGuard, time.Now()), c.lag.statsPart())
	}
	s := c.core.Core().ros
	if r.cfg.StopDlKbps == 0 || !s.open || !s.known {
		return
	}
	if c.SetLimit(r.cfg.StopDlKbps, r.cfg.StopUlKbps) {
		c.logger.Infof("[%s] routeros: stop limit %d/%d kbps (dl/ul) set", c.name, r.cfg.StopDlKbps, r.cfg.StopUlKbps)
	}
}
