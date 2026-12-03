// SPDX-License-Identifier: GPL-2.0
//
// This file is part of cake-autorate-ros, a fork of cake-autorate-go
// (https://github.com/megglos/cake-autorate-go), itself a Go rewrite of
// cake-autorate (https://github.com/lynxthecat/cake-autorate).
// Licensed under GPL-2.0

package main

import "time"

// Recording events of the RouterOS mode. ros_sync is an input (gate, limit
// on the queue); ros_write is a decision with its result (the result is an
// input for a replay).
const (
	recROSSync  = "ros_sync"
	recROSWrite = "ros_write"
)

type recROSSyncEvent struct {
	T      int64  `json:"t"`
	Type   string `json:"type"`
	Link   string `json:"link"`
	Open   bool   `json:"open"`
	DlKbps int    `json:"dl_kbps,omitempty"`
	UlKbps int    `json:"ul_kbps,omitempty"`
	Reset  bool   `json:"reset,omitempty"`
}

type recROSWriteEvent struct {
	T      int64  `json:"t"`
	Type   string `json:"type"`
	Link   string `json:"link"`
	DlKbps int    `json:"dl_kbps"`
	UlKbps int    `json:"ul_kbps"`
	OK     bool   `json:"ok"`
}

// ROSSync records a ros_sync event.
func (r *Recorder) ROSSync(link string, open bool, dl, ul int, reset bool, ts time.Time) {
	if r == nil {
		return
	}
	r.write(recROSSyncEvent{T: r.since(ts), Type: recROSSync, Link: link, Open: open, DlKbps: dl, UlKbps: ul, Reset: reset})
}

// ROSWrite records a ros_write event.
func (r *Recorder) ROSWrite(link string, dl, ul int, ok bool, ts time.Time) {
	if r == nil {
		return
	}
	r.write(recROSWriteEvent{T: r.since(ts), Type: recROSWrite, Link: link, DlKbps: dl, UlKbps: ul, OK: ok})
}

// ROSSync records the state of the gate and the limit on the queue, and
// sends them to the Core.
func (rc *RecordingCore) ROSSync(open bool, dl, ul int, reset bool, ts time.Time) {
	rc.record(func(r *Recorder) { r.ROSSync(rc.name, open, dl, ul, reset, ts) })
	rc.process(ts, func() { rc.core.ROSSync(open, dl, ul, reset, ts) })
}

// SetLimit implements LimitActuator: it writes the limit and records the
// write and its result.
func (rc *RecordingCore) SetLimit(dl, ul int) bool {
	la, ok := rc.act.(LimitActuator)
	res := ok && la.SetLimit(dl, ul)
	rc.record(func(r *Recorder) { r.ROSWrite(rc.name, dl, ul, res, rc.eventTime) })
	return res
}

// LimitWriteEnd implements limitWriteClock when the actuator does.
func (rc *RecordingCore) LimitWriteEnd() time.Time {
	if wc, ok := rc.act.(limitWriteClock); ok {
		return wc.LimitWriteEnd()
	}
	return time.Time{}
}
