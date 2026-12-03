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
	seconds := fs.Int("s", 30, "duration in seconds")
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
	if err := rosCompareCounters(api, *iface, interval, n, os.Stdout, time.Now, time.Sleep); err != nil {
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
	haveFp, haveMon, monFp bool
}

func rosReadCounterSample(api rosAPI, iface string, now func() time.Time) (rosCounterSample, error) {
	var s rosCounterSample
	s.at = now()
	res, err := api.Run("/interface/print", "?name="+iface, "=.proplist=rx-byte,tx-byte,fp-rx-byte,fp-tx-byte")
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
func rosCompareCounters(api rosAPI, iface string, interval time.Duration, n int, out io.Writer,
	now func() time.Time, sleep func(time.Duration)) error {
	prev, err := rosReadCounterSample(api, iface, now)
	if err != nil {
		return err
	}
	fmt.Fprintf(out, "interface %s, interval %v; Mbit/s. counters: rx-byte/tx-byte as the controller (dl = rx, ul = tx); fp: fp-rx-byte/fp-tx-byte; mon: /interface/monitor-traffic\n", iface, interval)
	fmt.Fprintf(out, "%8s %9s %9s %9s %9s %9s %9s %9s %9s\n", "t", "cnt rx", "cnt tx", "fp rx", "fp tx", "mon rx", "mon tx", "monfp rx", "monfp tx")
	var sum [8]float64
	var k [8]int
	start := prev.at
	mb := func(i int, have bool, v float64) string {
		if !have {
			return "-"
		}
		sum[i] += v
		k[i]++
		return fmt.Sprintf("%.1f", v)
	}
	for j := 0; j < n; j++ {
		sleep(interval)
		cur, err := rosReadCounterSample(api, iface, now)
		if err != nil {
			return err
		}
		el := cur.at.Sub(prev.at).Seconds()
		if el <= 0 {
			prev = cur
			continue
		}
		fp := cur.haveFp && prev.haveFp
		fmt.Fprintf(out, "%7.1fs %9s %9s %9s %9s %9s %9s %9s %9s\n", cur.at.Sub(start).Seconds(),
			mb(0, true, counterKbps(cur.rx-prev.rx, el)/1000),
			mb(1, true, counterKbps(cur.tx-prev.tx, el)/1000),
			mb(2, fp, counterKbps(cur.fpRx-prev.fpRx, el)/1000),
			mb(3, fp, counterKbps(cur.fpTx-prev.fpTx, el)/1000),
			mb(4, cur.haveMon, float64(cur.monRx)/1e6),
			mb(5, cur.haveMon, float64(cur.monTx)/1e6),
			mb(6, cur.monFp, float64(cur.monFpRx)/1e6),
			mb(7, cur.monFp, float64(cur.monFpTx)/1e6))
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
	fmt.Fprintln(out)
	return nil
}
