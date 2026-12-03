// SPDX-License-Identifier: GPL-2.0
//
// This file is part of cake-autorate-go, a Go rewrite of cake-autorate.
// Original project: https://github.com/lynxthecat/cake-autorate
// Original author: lynxthecat and contributors
// Licensed under GPL-2.0

package main

import (
	"fmt"
	"io"
	"log"
	"os"
	"sync"
	"sync/atomic"
	"time"
)

// LogLevel represents the severity of a log message.
type LogLevel int

const (
	LogDebug LogLevel = iota
	LogInfo
	LogError
)

// Logger provides leveled logging to file and stderr. With a file, a
// goroutine writes the lines (logWriter): a slow disk does not stop the
// goroutine that logs (the control loop). On 03.12 the log is on a USB
// drive of the router.
type Logger struct {
	mu       sync.Mutex
	debugOn  atomic.Bool // lock-free check for debug fast path
	file     *os.File    // the goroutine of out owns it after newLogger
	path     string
	stderr   io.Writer
	logger   *log.Logger
	maxBytes int64
	out      *logWriter // nil without a file
}

// logQueue is the number of lines that wait for the disk; more are lost
// (and counted).
const logQueue = 4096

// logWriter writes the lines of a Logger with a file in its own goroutine.
type logWriter struct {
	l       *Logger
	lines   chan []byte
	flush   chan chan struct{}
	done    chan struct{}
	closing sync.Once
	lost    atomic.Int64
}

// Write queues a line (log.Logger calls it once for each line).
func (w *logWriter) Write(p []byte) (int, error) {
	line := append([]byte(nil), p...)
	select {
	case w.lines <- line:
	default:
		w.lost.Add(1)
	}
	return len(p), nil
}

func (w *logWriter) run() {
	defer close(w.done)
	for {
		select {
		case line, ok := <-w.lines:
			if !ok {
				return
			}
			w.write(line)
		case ack := <-w.flush:
			for n := len(w.lines); n > 0; n-- {
				w.write(<-w.lines)
			}
			close(ack)
		}
	}
}

func (w *logWriter) write(line []byte) {
	l := w.l
	if n := w.lost.Swap(0); n > 0 {
		w.put([]byte(fmt.Sprintf("%s [ERROR] %d log lines lost: the disk was too slow\n", time.Now().Format("2006/01/02 15:04:05.000000"), n)))
	}
	w.put(line)
	l.maybeRotate()
}

func (w *logWriter) put(line []byte) {
	l := w.l
	start := time.Now()
	_, _ = l.stderr.Write(line)
	if l.file != nil {
		_, _ = l.file.Write(line)
	}
	noteStall("log write", start)
}

// Flush waits until the queued lines are written.
func (l *Logger) Flush() {
	if l.out == nil {
		return
	}
	ack := make(chan struct{})
	select {
	case l.out.flush <- ack:
		<-ack
	case <-l.out.done:
	}
}

// NewLogger creates a new Logger. If filePath is non-empty, logs are also
// written to that file. maxSizeKB controls log file rotation (0 = no limit):
// at this size the file becomes filePath.1 (an older .1 is lost) and a new
// file starts. Thus the log takes up to two times maxSizeKB.
func NewLogger(debug bool, filePath string, maxSizeKB int) (*Logger, error) {
	return newLogger(debug, filePath, maxSizeKB, os.Stderr)
}

// NewDiscardLogger creates a logger that discards all output.
// Useful for tests that don't want log noise on stderr.
func NewDiscardLogger() *Logger {
	l, _ := newLogger(false, "", 0, io.Discard)
	return l
}

func newLogger(debug bool, filePath string, maxSizeKB int, stderr io.Writer) (*Logger, error) {
	l := &Logger{
		maxBytes: int64(maxSizeKB) * 1024,
		path:     filePath,
		stderr:   stderr,
	}
	l.debugOn.Store(debug)

	if filePath == "" {
		l.logger = log.New(stderr, "", log.LstdFlags|log.Lmicroseconds)
		return l, nil
	}
	f, err := os.OpenFile(filePath, os.O_CREATE|os.O_WRONLY|os.O_APPEND, 0644)
	if err != nil {
		return nil, fmt.Errorf("opening log file: %w", err)
	}
	l.file = f
	l.out = &logWriter{
		l:     l,
		lines: make(chan []byte, logQueue),
		flush: make(chan chan struct{}),
		done:  make(chan struct{}),
	}
	go l.out.run()
	l.logger = log.New(l.out, "", log.LstdFlags|log.Lmicroseconds)
	return l, nil
}

// Close writes the queued lines and closes the log file if open. Lines
// logged after Close are lost.
func (l *Logger) Close() {
	if l.out != nil {
		l.out.closing.Do(func() {
			l.mu.Lock()
			l.logger.SetOutput(io.Discard)
			close(l.out.lines)
			l.mu.Unlock()
			<-l.out.done
		})
	}
	l.mu.Lock()
	defer l.mu.Unlock()
	if l.file != nil {
		l.file.Close()
		l.file = nil
	}
}

// Debugf logs a debug message (only if debug mode is enabled).
// Uses an atomic check to avoid mutex contention when debug is disabled.
func (l *Logger) Debugf(format string, args ...interface{}) {
	if !l.debugOn.Load() {
		return
	}
	l.logf("DEBUG", format, args...)
}

// Infof logs an informational message.
func (l *Logger) Infof(format string, args ...interface{}) {
	l.logf("INFO", format, args...)
}

// Warnf logs a warning.
func (l *Logger) Warnf(format string, args ...interface{}) {
	l.logf("WARN", format, args...)
}

// Errorf logs an error message.
func (l *Logger) Errorf(format string, args ...interface{}) {
	l.logf("ERROR", format, args...)
}

func (l *Logger) logf(level, format string, args ...interface{}) {
	l.mu.Lock()
	defer l.mu.Unlock()

	msg := fmt.Sprintf(format, args...)
	l.logger.Printf("[%s] %s", level, msg)
}

// maybeRotate rotates the log file at its size limit. Only the goroutine of
// the logWriter calls it.
func (l *Logger) maybeRotate() {
	if l.file == nil || l.maxBytes <= 0 {
		return
	}
	info, err := l.file.Stat()
	if err != nil {
		return
	}
	if info.Size() < l.maxBytes {
		return
	}

	// Rotate: the file becomes path.1, a new file starts. If the rename
	// fails, truncate the file (the old behavior).
	size := info.Size()
	l.file.Close()
	l.file = nil
	flags := os.O_CREATE | os.O_WRONLY | os.O_APPEND
	renamed := true
	if err := os.Rename(l.path, l.path+".1"); err != nil {
		fmt.Fprintf(l.stderr, "[ERROR] log rotation rename failed: %v\n", err)
		flags |= os.O_TRUNC
		renamed = false
	}
	f, err := os.OpenFile(l.path, flags, 0644)
	if err != nil {
		fmt.Fprintf(l.stderr, "[ERROR] log rotation: opening the log file failed: %v\n", err)
		return
	}
	l.file = f
	note := fmt.Sprintf("log file truncated (exceeded %d KB)", l.maxBytes/1024)
	if renamed {
		note = fmt.Sprintf("log file rotated: %d KB of the last log in %s.1", size/1024, l.path)
	}
	l.out.put([]byte(fmt.Sprintf("%s [INFO] %s\n", time.Now().Format("2006/01/02 15:04:05.000000"), note)))
}
