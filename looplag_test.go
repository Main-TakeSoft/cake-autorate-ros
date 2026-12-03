package main

import (
	"bytes"
	"context"
	"os"
	"path/filepath"
	"strings"
	"sync/atomic"
	"testing"
	"time"
)

// resetStalls empties the kept slow operations (test helper).
func resetStalls(t *testing.T) {
	t.Helper()
	stalls.mu.Lock()
	stalls.n = 0
	stalls.mu.Unlock()
}

// A late event names the slow step of the loop and the operations in it,
// and the end of the episode gives one line with the largest lag.
func TestLagWatch_Stall(t *testing.T) {
	resetStalls(t)
	var w lagWatch
	t0 := time.Now()
	// The write of the limit with a connect, in a step of 2.8 s.
	w.step("ping", t0.Add(-3*time.Second), t0.Add(-200*time.Millisecond))
	stalls.mu.Lock()
	stalls.ring[0] = stallRec{what: "connect write", start: t0.Add(-2900 * time.Millisecond), end: t0.Add(-400 * time.Millisecond)}
	stalls.ring[1] = stallRec{what: "recording fsync", start: t0.Add(-5 * time.Second), end: t0.Add(-3500 * time.Millisecond)}
	stalls.n = 2
	stalls.mu.Unlock()
	w.step("throughput", t0.Add(-100*time.Millisecond), t0.Add(-90*time.Millisecond)) // fast: not kept

	msg, warn := w.event("ping", t0.Add(-3*time.Second), t0)
	if !warn || !strings.Contains(msg, "event lag 3.0s (ping)") || !strings.Contains(msg, "the loop stalled: ping 2.8s") ||
		!strings.Contains(msg, "(connect write 2.5s)") || !strings.Contains(msg, "meanwhile: recording fsync 1.5s") {
		t.Fatalf("warn %v: %s", warn, msg)
	}
	// More late events: no line.
	if msg, _ := w.event("ping", t0.Add(-1500*time.Millisecond), t0.Add(time.Second)); msg != "" {
		t.Fatalf("a second line: %s", msg)
	}
	if msg, _ := w.event("ping", t0.Add(2*time.Second), t0.Add(2100*time.Millisecond)); msg != "" {
		t.Fatalf("over too early: %s", msg)
	}
	msg, warn = w.event("ping", t0.Add(6*time.Second), t0.Add(6100*time.Millisecond))
	if warn || !strings.Contains(msg, "event lag over: max 3.0s, 2 late events in 1.0s") {
		t.Fatalf("warn %v: %s", warn, msg)
	}
	if s := w.statsPart(); s != "; event lag 1 (max 3.0s)" {
		t.Fatalf("stats %q", s)
	}
	if s := w.statsPart(); s != "; event lag 0" {
		t.Fatalf("stats after a reset %q", s)
	}
}

// Without a slow step, the events came late to the loop.
func TestLagWatch_NoStall(t *testing.T) {
	resetStalls(t)
	var w lagWatch
	t0 := time.Now()
	msg, warn := w.event("throughput", t0.Add(-1500*time.Millisecond), t0)
	if !warn || !strings.Contains(msg, "no step of the loop took 100ms or more") {
		t.Fatalf("warn %v: %s", warn, msg)
	}
}

// slowWriter blocks each Write until release is closed.
type slowWriter struct {
	release chan struct{}
	n       atomic.Int64
}

func (s *slowWriter) Write(p []byte) (int, error) {
	<-s.release
	s.n.Add(1)
	return len(p), nil
}

// With a log file, a slow output does not block the logging goroutine; the
// lines over the queue are lost and counted.
func TestLogger_AsyncSlowDisk(t *testing.T) {
	path := filepath.Join(t.TempDir(), "test.log")
	slow := &slowWriter{release: make(chan struct{})}
	l, err := newLogger(false, path, 0, slow)
	if err != nil {
		t.Fatal(err)
	}
	start := time.Now()
	for i := 0; i < logQueue+10; i++ {
		l.Infof("line %d", i)
	}
	if d := time.Since(start); d > 2*time.Second {
		t.Fatalf("logging took %v with a blocked output", d)
	}
	close(slow.release)
	l.Flush()
	l.Close()
	data, _ := os.ReadFile(path)
	if !strings.Contains(string(data), "log lines lost: the disk was too slow") {
		t.Fatalf("no note of the lost lines; %d lines on stderr", slow.n.Load())
	}
}

// A slow disk does not block the events of the recorder.
func TestRecorder_SlowDiskDoesNotBlock(t *testing.T) {
	path := filepath.Join(t.TempDir(), "rec.jsonl")
	start := time.Now()
	rec, err := newRecorderAt(path, 0, testConfig(), start, testLogger(t))
	if err != nil {
		t.Fatal(err)
	}
	rec.ioMu.Lock() // the disk is busy
	done := make(chan struct{})
	go func() {
		rec.Shaper("test", DL, 10000, start)
		close(done)
	}()
	select {
	case <-done:
	case <-time.After(2 * time.Second):
		rec.ioMu.Unlock()
		t.Fatal("an event waited for the disk")
	}
	rec.ioMu.Unlock()
	if err := rec.Close(); err != nil {
		t.Fatal(err)
	}
	if n := len(readRecording(t, path)); n != 2 {
		t.Fatalf("%d lines, want 2 (header, shaper)", n)
	}
}

// keepalive connects again after a broken session; keepWrite does not wait
// for a write that holds the session.
func TestROSLink_Keepalive(t *testing.T) {
	cfg := rosTestConfig().RouterOS
	var buf bytes.Buffer
	logger, _ := newLogger(false, "", 0, &buf)
	api := &eofAPI{fakeROSAPI: fakeROSAPI{limit: "30M/200M"}, fails: 1}
	r := &rosLink{cfg: cfg, name: "lte", logger: logger, writeAPI: api, queueID: "*1"}
	r.writeMu.Lock()
	r.keepalive()
	r.writeMu.Unlock()
	if !strings.Contains(buf.String(), "the session was broken (EOF), connected again") || r.queueID != "" || r.writeUsed.IsZero() {
		t.Fatalf("queueID %q log:\n%s", r.queueID, buf.String())
	}

	// A write holds the session: keepWrite goes on.
	r.writeMu.Lock()
	r.writeUsed = time.Time{}
	ctx, cancel := context.WithTimeout(t.Context(), 1500*time.Millisecond)
	defer cancel()
	ended := make(chan struct{})
	go func() {
		r.keepWrite(ctx)
		close(ended)
	}()
	<-ended
	used := r.writeUsed
	r.writeMu.Unlock()
	if !used.IsZero() {
		t.Fatal("keepalive during a write")
	}
}
