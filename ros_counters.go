// SPDX-License-Identifier: GPL-2.0
//
// This file is part of cake-autorate-ros, a fork of cake-autorate-go
// (https://github.com/megglos/cake-autorate-go), itself a Go rewrite of
// cake-autorate (https://github.com/lynxthecat/cake-autorate).
// Licensed under GPL-2.0

package main

import (
	"flag"
	"fmt"
	"io"
	"os"
	"strconv"
	"time"
)

// counterKbps is the throughput from a change of a byte counter in el
// seconds. rosLink.run uses it for the throughput samples.
func counterKbps(deltaBytes int64, el float64) float64 {
	return float64(deltaBytes) * 8 / 1000 / el
}

// rosCounterWindow computes the throughput from cumulative counters over a
// sliding window: (the counter now - the counter at the newest read at
// least window ago) / the time between them. RouterOS updates rx-byte and
// tx-byte in portions: on 03.12 one difference of 500 ms had 0 or 2
// portions (tx 73.0 vs 37.7 Mbit/s of monitor-traffic, the next sample
// lower), and the peak of the load was ~2 times the real load. A window not
// longer than the interval of the reads is one difference (as before).
type rosCounterWindow struct {
	window time.Duration
	pts    []rosCounterPoint
}

type rosCounterPoint struct {
	t      time.Time
	dl, ul float64
}

// add adds a read of the counters (any unit) and returns the rates per
// second over the window. ok is false for the first read and after a
// counter went back (a reset): then the window starts again.
func (w *rosCounterWindow) add(t time.Time, dl, ul float64) (dlRate, ulRate float64, ok bool) {
	if n := len(w.pts); n > 0 && (dl < w.pts[n-1].dl || ul < w.pts[n-1].ul || !t.After(w.pts[n-1].t)) {
		w.pts = w.pts[:0]
	}
	w.pts = append(w.pts, rosCounterPoint{t, dl, ul})
	base := 0
	for i := len(w.pts) - 2; i >= 0; i-- {
		if t.Sub(w.pts[i].t) >= w.window {
			base = i
			break
		}
	}
	w.pts = w.pts[base:]
	if len(w.pts) < 2 {
		return 0, 0, false
	}
	b := w.pts[0]
	el := t.Sub(b.t).Seconds()
	return (dl - b.dl) / el, (ul - b.ul) / el, true
}

// reset forgets the reads (after an error of a read).
func (w *rosCounterWindow) reset() { w.pts = w.pts[:0] }

// runCounters is the command "counters": it reads the byte counters of the
// interface as the controller does (rx-byte/tx-byte of /interface/print),
// and, at the same time, /interface/monitor-traffic, and prints the two
// rates. On 03.12 (v0.1.3) the load in the log was about two times the
// speed tests: this command shows if the counters of RouterOS or the
// program make the difference. It does not write anything.
func runCounters(args []string) int {
	fs := flag.NewFlagSet("counters", flag.ContinueOnError)
	configPath := fs.String("config", "/etc/cake-autorate/config.yaml", "path to the configuration file (routeros section)")
	iface := fs.String("interface", "", "interface (default: routeros.interface)")
	queue := fs.String("queue", "", "simple queue (default: routeros.queue)")
	seconds := fs.Int("s", 30, "duration in seconds")
	windowMs := fs.Int("window-ms", 0, "window of the columns w* in ms (default: routeros.counters_window_ms)")
	intervalMs := fs.Int("interval-ms", 1000, "interval of the reads in ms (the controller reads each counters_interval_ms)")
	if err := fs.Parse(args); err != nil {
		return 2
	}
	cfg, err := LoadConfig(*configPath)
	if err != nil {
		fmt.Fprintf(os.Stderr, "error: %v\n", err)
		return 1
	}
	if cfg.RouterOS == nil {
		fmt.Fprintf(os.Stderr, "error: the config has no routeros section\n")
		return 1
	}
	if *iface == "" {
		*iface = cfg.RouterOS.Interface
	}
	if *queue == "" {
		*queue = cfg.RouterOS.Queue
	}
	if *windowMs == 0 {
		*windowMs = cfg.RouterOS.CountersWindowMs
	}
	if *intervalMs < 100 || *seconds < 1 {
		fmt.Fprintf(os.Stderr, "error: -interval-ms must be 100 or more, -s 1 or more\n")
		return 2
	}
	logger := NewDiscardLogger()
	defer logger.Close()
	api := newROSConn(cfg.RouterOS, "counters", logger)
	defer api.Close()
	interval := time.Duration(*intervalMs) * time.Millisecond
	n := int(time.Duration(*seconds) * time.Second / interval)
	window := time.Duration(*windowMs) * time.Millisecond
	if err := rosCompareCounters(api, *iface, *queue, interval, window, n, os.Stdout, time.Now, time.Sleep); err != nil {
		fmt.Fprintf(os.Stderr, "error: %v\n", err)
		return 1
	}
	return 0
}

// rosCounterSample is one read of the counters and of monitor-traffic.
type rosCounterSample struct {
	at                     time.Time
	rx, tx, fpRx, fpTx     int64
	monRx, monTx           int64 // bits per second
	monFpRx, monFpTx       int64
	qDl, qUl               int64 // bytes of the simple queue
	haveFp, haveMon, monFp bool
	haveQ                  bool
}

func rosReadCounterSample(api rosAPI, iface, queue string, now func() time.Time) (rosCounterSample, error) {
	var s rosCounterSample
	t0 := now()
	res, err := api.Run("/interface/print", "?name="+iface, "=.proplist=rx-byte,tx-byte,fp-rx-byte,fp-tx-byte")
	// The time of the counters: the middle of the request.
	s.at = t0.Add(now().Sub(t0) / 2)
	if err != nil {
		return s, err
	}
	if len(res) != 1 {
		return s, fmt.Errorf("interface %q: %d entries", iface, len(res))
	}
	var err1, err2 error
	s.rx, err1 = strconv.ParseInt(res[0]["rx-byte"], 10, 64)
	s.tx, err2 = strconv.ParseInt(res[0]["tx-byte"], 10, 64)
	if err1 != nil || err2 != nil {
		return s, fmt.Errorf("interface %q: bad counters %q/%q", iface, res[0]["rx-byte"], res[0]["tx-byte"])
	}
	fr, e1 := strconv.ParseInt(res[0]["fp-rx-byte"], 10, 64)
	ft, e2 := strconv.ParseInt(res[0]["fp-tx-byte"], 10, 64)
	if e1 == nil && e2 == nil {
		s.fpRx, s.fpTx, s.haveFp = fr, ft, true
	}
	if queue != "" {
		if dl, ul, err := rosReadQueueBytes(api, queue); err == nil {
			s.qDl, s.qUl, s.haveQ = dl, ul, true
		}
	}
	mon, err := api.Run("/interface/monitor-traffic", "=interface="+iface, "=once=")
	if err == nil && len(mon) > 0 {
		r, e1 := parseRate(mon[0]["rx-bits-per-second"])
		t, e2 := parseRate(mon[0]["tx-bits-per-second"])
		if e1 == nil && e2 == nil {
			s.monRx, s.monTx, s.haveMon = r, t, true
		}
		fr, e1 := parseRate(mon[0]["fp-rx-bits-per-second"])
		ft, e2 := parseRate(mon[0]["fp-tx-bits-per-second"])
		if e1 == nil && e2 == nil {
			s.monFpRx, s.monFpTx, s.monFp = fr, ft, true
		}
	}
	return s, nil
}

// parseRate parses a rate of monitor-traffic: bits per second, a plain
// number through the API (or with a unit, as in the terminal: 98.5Mbps).
func parseRate(s string) (int64, error) {
	if v, err := strconv.ParseInt(s, 10, 64); err == nil {
		return v, nil
	}
	if n := len(s); n > 3 && s[n-3:] == "bps" {
		s = s[:n-3]
	}
	mult := 1.0
	if n := len(s); n > 0 {
		switch s[n-1] {
		case 'k', 'K':
			mult, s = 1e3, s[:n-1]
		case 'M':
			mult, s = 1e6, s[:n-1]
		case 'G':
			mult, s = 1e9, s[:n-1]
		}
	}
	v, err := strconv.ParseFloat(s, 64)
	if err != nil || v < 0 {
		return 0, fmt.Errorf("bad rate %q", s)
	}
	return int64(v*mult + 0.5), nil
}

// rosCompareCounters reads n+1 samples each interval and prints, for each
// interval, the rates from the counters (as the controller computes them)
// and the rates of monitor-traffic, in Mbit/s, then the means and the
// ratio counters / monitor-traffic.
func rosCompareCounters(api rosAPI, iface, queue string, interval, window time.Duration, n int, out io.Writer,
	now func() time.Time, sleep func(time.Duration)) error {
	prev, err := rosReadCounterSample(api, iface, queue, now)
	if err != nil {
		return err
	}
	fmt.Fprintf(out, "interface %s, queue %s, interval %v; Mbit/s. cnt: rx-byte/tx-byte (counters_source interface: dl = rx, ul = tx); fp: fp-rx-byte/fp-tx-byte; mon: /interface/monitor-traffic; q: bytes of the simple queue (counters_source queue); w: cnt and q over the window %v (counters_window_ms)\n", iface, queue, interval, window)
	fmt.Fprintf(out, "%8s %9s %9s %9s %9s %9s %9s %9s %9s %9s %9s %9s %9s %9s %9s\n", "t", "cnt rx", "cnt tx", "fp rx", "fp tx", "mon rx", "mon tx", "monfp rx", "monfp tx", "q dl", "q ul", "w rx", "w tx", "w q dl", "w q ul")
	var sum [14]float64
	var k [14]int
	wc := rosCounterWindow{window: window}
	wq := rosCounterWindow{window: window}
	wc.add(prev.at, float64(prev.rx), float64(prev.tx))
	if prev.haveQ {
		wq.add(prev.at, float64(prev.qDl), float64(prev.qUl))
	}
	start := prev.at
	var maxv [14]float64
	mb := func(i int, have bool, v float64) string {
		if !have {
			return "-"
		}
		sum[i] += v
		k[i]++
		maxv[i] = max(maxv[i], v)
		return fmt.Sprintf("%.1f", v)
	}
	for j := 0; j < n; j++ {
		sleep(interval)
		cur, err := rosReadCounterSample(api, iface, queue, now)
		if err != nil {
			return err
		}
		el := cur.at.Sub(prev.at).Seconds()
		if el <= 0 {
			prev = cur
			continue
		}
		fp := cur.haveFp && prev.haveFp
		// A queue counter that went back (a reset): no rate.
		q := cur.haveQ && prev.haveQ && cur.qDl >= prev.qDl && cur.qUl >= prev.qUl
		wrx, wtx, wok := wc.add(cur.at, float64(cur.rx), float64(cur.tx))
		var wqd, wqu float64
		wqok := false
		if cur.haveQ {
			wqd, wqu, wqok = wq.add(cur.at, float64(cur.qDl), float64(cur.qUl))
		}
		fmt.Fprintf(out, "%7.1fs %9s %9s %9s %9s %9s %9s %9s %9s %9s %9s %9s %9s %9s %9s\n", cur.at.Sub(start).Seconds(),
			mb(0, true, counterKbps(cur.rx-prev.rx, el)/1000),
			mb(1, true, counterKbps(cur.tx-prev.tx, el)/1000),
			mb(2, fp, counterKbps(cur.fpRx-prev.fpRx, el)/1000),
			mb(3, fp, counterKbps(cur.fpTx-prev.fpTx, el)/1000),
			mb(4, cur.haveMon, float64(cur.monRx)/1e6),
			mb(5, cur.haveMon, float64(cur.monTx)/1e6),
			mb(6, cur.monFp, float64(cur.monFpRx)/1e6),
			mb(7, cur.monFp, float64(cur.monFpTx)/1e6),
			mb(8, q, counterKbps(cur.qDl-prev.qDl, el)/1000),
			mb(9, q, counterKbps(cur.qUl-prev.qUl, el)/1000),
			mb(10, wok, wrx*8/1e6),
			mb(11, wok, wtx*8/1e6),
			mb(12, wqok, wqd*8/1e6),
			mb(13, wqok, wqu*8/1e6))
		prev = cur
	}
	mean := func(i int) float64 {
		if k[i] == 0 {
			return 0
		}
		return sum[i] / float64(k[i])
	}
	fmt.Fprintf(out, "mean: counters rx %.1f tx %.1f; monitor-traffic rx %.1f tx %.1f", mean(0), mean(1), mean(4), mean(5))
	if k[4] > 0 && mean(4) > 0 && mean(5) > 0 {
		fmt.Fprintf(out, "; ratio counters/monitor rx %.2f tx %.2f", mean(0)/mean(4), mean(1)/mean(5))
	}
	if k[8] > 0 {
		fmt.Fprintf(out, "; queue dl %.1f ul %.1f", mean(8), mean(9))
	}
	fmt.Fprintln(out)
	// The jumps: the largest sample against the mean, for each source.
	peak := func(i int) string {
		if k[i] == 0 || mean(i) <= 0 {
			return "-"
		}
		return fmt.Sprintf("%.2f", maxv[i]/mean(i))
	}
	fmt.Fprintf(out, "peak/mean (jumps): cnt rx %s tx %s; mon rx %s tx %s; q dl %s ul %s; w rx %s tx %s; w q dl %s ul %s",
		peak(0), peak(1), peak(4), peak(5), peak(8), peak(9), peak(10), peak(11), peak(12), peak(13))
	fmt.Fprintln(out)
	return nil
}
