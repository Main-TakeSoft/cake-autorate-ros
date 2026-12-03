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
	"net"
	"strconv"
	"strings"
	"time"

	"github.com/go-routeros/routeros/v3"
)

// rosAPI runs one RouterOS API command and returns the !re sentences.
type rosAPI interface {
	Run(args ...string) ([]map[string]string, error)
	Close()
}

// rosConn is a RouterOS API connection with a deadline on each call. It
// connects again on the next call after an error. Use it from one
// goroutine only.
type rosConn struct {
	addr, user string
	password   func() (string, error)
	timeout    time.Duration
	logger     *Logger
	name       string

	conn   net.Conn
	client *routeros.Client
}

func newROSConn(r *RouterOSConfig, name string, logger *Logger) *rosConn {
	return &rosConn{
		addr:     r.Address,
		user:     r.User,
		password: r.password,
		timeout:  r.timeout(),
		logger:   logger,
		name:     name,
	}
}

func (c *rosConn) connect() error {
	defer noteStall("connect "+c.name, time.Now())
	pass, err := c.password()
	if err != nil {
		return err
	}
	conn, err := net.DialTimeout("tcp", c.addr, c.timeout)
	if err != nil {
		return err
	}
	_ = conn.SetDeadline(time.Now().Add(c.timeout))
	client, err := routeros.NewClient(conn)
	if err != nil {
		conn.Close()
		return err
	}
	if err := client.Login(c.user, pass); err != nil {
		client.Close()
		return fmt.Errorf("login: %w", err)
	}
	c.conn, c.client = conn, client
	c.logger.Infof("routeros %s: connected to %s", c.name, c.addr)
	return nil
}

// Run runs a command. After a network error or a timeout, the connection
// closes; the next Run connects again.
func (c *rosConn) Run(args ...string) ([]map[string]string, error) {
	if len(args) > 0 {
		defer noteStall("api "+c.name+" "+args[0], time.Now())
	}
	if c.client == nil {
		if err := c.connect(); err != nil {
			return nil, fmt.Errorf("connecting to %s: %w", c.addr, err)
		}
	}
	_ = c.conn.SetDeadline(time.Now().Add(c.timeout))
	reply, err := c.client.RunArgs(args)
	if err != nil {
		// A !trap (for example "no such item") leaves the connection
		// usable. Other errors (timeout, EOF) do not.
		var devErr *routeros.DeviceError
		if !errors.As(err, &devErr) {
			c.Close()
		}
		return nil, err
	}
	out := make([]map[string]string, 0, len(reply.Re))
	for _, re := range reply.Re {
		out = append(out, re.Map)
	}
	return out, nil
}

func (c *rosConn) Close() {
	if c.client != nil {
		c.client.Close()
		c.client, c.conn = nil, nil
	}
}

// parseMaxLimit parses the max-limit of a simple queue ("UL/DL" in bit/s,
// also with k/M/G) and returns the limits in kbit/s.
func parseMaxLimit(s string) (dlKbps, ulKbps int, err error) {
	parts := strings.Split(s, "/")
	if len(parts) != 2 {
		return 0, 0, fmt.Errorf("max-limit %q: not UL/DL", s)
	}
	ul, err := parseBits(parts[0])
	if err != nil {
		return 0, 0, fmt.Errorf("max-limit %q: %w", s, err)
	}
	dl, err := parseBits(parts[1])
	if err != nil {
		return 0, 0, fmt.Errorf("max-limit %q: %w", s, err)
	}
	return int(dl / 1000), int(ul / 1000), nil
}

func parseBits(s string) (int64, error) {
	s = strings.TrimSpace(s)
	mult := int64(1)
	if n := len(s); n > 0 {
		switch s[n-1] {
		case 'k', 'K':
			mult, s = 1000, s[:n-1]
		case 'M':
			mult, s = 1000000, s[:n-1]
		case 'G':
			mult, s = 1000000000, s[:n-1]
		}
	}
	v, err := strconv.ParseInt(s, 10, 64)
	if err != nil || v < 0 {
		return 0, fmt.Errorf("bad rate %q", s)
	}
	return v * mult, nil
}

// formatMaxLimit returns the max-limit for RouterOS (UL/DL in bit/s).
func formatMaxLimit(dlKbps, ulKbps int) string {
	return fmt.Sprintf("%d/%d", int64(ulKbps)*1000, int64(dlKbps)*1000)
}

// rosRouteInterface returns the interface of an immediate gateway such as
// "10.1.2.3%ether1" (empty if there is none).
func rosRouteInterface(immediateGw string) string {
	// Several gateways (ECMP) are separated by commas: take the first.
	gw := strings.SplitN(immediateGw, ",", 2)[0]
	if i := strings.LastIndexByte(gw, '%'); i >= 0 {
		return strings.TrimSpace(gw[i+1:])
	}
	return ""
}

// rosReadQueue returns the .id and the limit of a simple queue.
func rosReadQueue(api rosAPI, queue string) (id string, dlKbps, ulKbps int, err error) {
	res, err := api.Run("/queue/simple/print", "?name="+queue, "=.proplist=.id,max-limit")
	if err != nil {
		return "", 0, 0, err
	}
	if len(res) != 1 {
		return "", 0, 0, fmt.Errorf("simple queue %q: %d entries", queue, len(res))
	}
	dlKbps, ulKbps, err = parseMaxLimit(res[0]["max-limit"])
	return res[0][".id"], dlKbps, ulKbps, err
}

// rosReadQueueBytes returns the byte counters of a simple queue (the
// traffic that went through it, after its drops). "bytes" is UL/DL, as
// max-limit.
func rosReadQueueBytes(api rosAPI, queue string) (dl, ul int64, err error) {
	res, err := api.Run("/queue/simple/print", "=stats=", "?name="+queue, "=.proplist=bytes")
	if err != nil {
		return 0, 0, err
	}
	if len(res) != 1 {
		return 0, 0, fmt.Errorf("simple queue %q: %d entries", queue, len(res))
	}
	parts := strings.Split(res[0]["bytes"], "/")
	if len(parts) != 2 {
		return 0, 0, fmt.Errorf("simple queue %q: bytes %q not UL/DL", queue, res[0]["bytes"])
	}
	ul, err1 := strconv.ParseInt(parts[0], 10, 64)
	dl, err2 := strconv.ParseInt(parts[1], 10, 64)
	if err1 != nil || err2 != nil {
		return 0, 0, fmt.Errorf("simple queue %q: bad bytes %q", queue, res[0]["bytes"])
	}
	return dl, ul, nil
}

// rosMonitorTraffic streams /interface/monitor-traffic of iface (without
// once: one reply each second) on its own connection and calls on with the
// rates in bits per second. It returns at an error, at the end of the
// stream or without a reply in rosMonitorSilence (nil at the end of ctx).
func rosMonitorTraffic(ctx context.Context, cfg *RouterOSConfig, iface string, logger *Logger, on func(rxBps, txBps int64)) error {
	c := newROSConn(cfg, "monitor", logger)
	if err := c.connect(); err != nil {
		return fmt.Errorf("connecting to %s: %w", c.addr, err)
	}
	defer c.Close()
	// No deadline for the stream: the silence timer below ends it.
	_ = c.conn.SetDeadline(time.Time{})
	ctx2, cancel := context.WithCancel(ctx)
	defer cancel()
	errC := c.client.AsyncContext(ctx2)
	l, err := c.client.ListenArgsContext(ctx2, []string{"/interface/monitor-traffic", "=interface=" + iface})
	if err != nil {
		return err
	}
	silence := time.NewTimer(rosMonitorSilence)
	defer silence.Stop()
	for {
		select {
		case <-ctx.Done():
			return nil
		case err := <-errC:
			if err == nil {
				err = errors.New("connection closed")
			}
			return err
		case sen, ok := <-l.Chan():
			if !ok {
				if l.Done != nil {
					return fmt.Errorf("the stream ended: %s", l.Done)
				}
				return errors.New("the stream ended")
			}
			rx, err1 := parseRate(sen.Map["rx-bits-per-second"])
			tx, err2 := parseRate(sen.Map["tx-bits-per-second"])
			if err1 != nil || err2 != nil {
				return fmt.Errorf("bad reply %v", sen.Map)
			}
			on(rx, tx)
			silence.Reset(rosMonitorSilence)
		case <-silence.C:
			return fmt.Errorf("no reply in %v", rosMonitorSilence)
		}
	}
}

// rosMonitorSilence ends a stream of monitor-traffic without a reply.
const rosMonitorSilence = 5 * time.Second

// rosActiveInterface returns the interface of the active default route
// (empty if there is no active default route).
func rosActiveInterface(api rosAPI) (string, error) {
	res, err := api.Run("/ip/route/print", "?dst-address=0.0.0.0/0", "?active=true", "=.proplist=immediate-gw,distance")
	if err != nil {
		return "", err
	}
	best, bestDist := "", -1
	for _, r := range res {
		d, _ := strconv.Atoi(r["distance"])
		if bestDist < 0 || d < bestDist {
			best, bestDist = rosRouteInterface(r["immediate-gw"]), d
		}
	}
	return best, nil
}

// rosReadCounters returns the rx and tx bytes of an interface.
func rosReadCounters(api rosAPI, iface string) (rx, tx int64, err error) {
	res, err := api.Run("/interface/print", "?name="+iface, "=.proplist=rx-byte,tx-byte")
	if err != nil {
		return 0, 0, err
	}
	if len(res) != 1 {
		return 0, 0, fmt.Errorf("interface %q: %d entries", iface, len(res))
	}
	rx, err1 := strconv.ParseInt(res[0]["rx-byte"], 10, 64)
	tx, err2 := strconv.ParseInt(res[0]["tx-byte"], 10, 64)
	if err1 != nil || err2 != nil {
		return 0, 0, fmt.Errorf("interface %q: bad counters %q/%q", iface, res[0]["rx-byte"], res[0]["tx-byte"])
	}
	return rx, tx, nil
}
