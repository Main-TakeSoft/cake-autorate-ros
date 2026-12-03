// SPDX-License-Identifier: GPL-2.0
//
// This file is part of cake-autorate-ros, a fork of cake-autorate-go
// (https://github.com/megglos/cake-autorate-go), itself a Go rewrite of
// cake-autorate (https://github.com/lynxthecat/cake-autorate).
// Licensed under GPL-2.0

package main

import (
	"log"
	"time"

	// The time zone database in the binary: the image (alpine) has no
	// tzdata package. With it, the variable TZ (e.g. Europe/Warsaw) sets
	// time.Local, thus the time in the log. The recordings stay in UTC.
	_ "time/tzdata"
)

// SetTimestamps turns the date and time at the start of each log line on or
// off. RouterOS and the log collectors add their own time.
func (l *Logger) SetTimestamps(on bool) {
	l.mu.Lock()
	defer l.mu.Unlock()
	if on {
		l.logger.SetFlags(log.LstdFlags | log.Lmicroseconds)
	} else {
		l.logger.SetFlags(0)
	}
}

// rosLogStartup logs the time from the start of the process to the first
// log line if it is long (03.12 23:16: 30 s after "started" of the
// container): the read of the config and the open of the log file (on a
// USB disk) are the steps before it.
func rosLogStartup(logger *Logger, cfg *Config, startedAt, configLoaded time.Time) {
	if cfg.RouterOS == nil {
		return
	}
	if total := time.Since(startedAt); total >= 2*time.Second {
		logger.Infof("routeros: %.1fs from the start of the process to the first log line: config %.1fs, log file %.1fs",
			total.Seconds(), configLoaded.Sub(startedAt).Seconds(), time.Since(configLoaded).Seconds())
	}
}

// rosSetupLogger applies routeros.log_timestamps and logs the time zone.
// main calls it after it makes the logger (ROS hook).
func rosSetupLogger(logger *Logger, cfg *Config) {
	if cfg.RouterOS == nil {
		return
	}
	logger.SetTimestamps(cfg.RouterOS.LogTimestamps == nil || *cfg.RouterOS.LogTimestamps)
	now := time.Now()
	logger.Infof("routeros: time zone %s (%s, UTC%s); recordings in UTC", time.Local, now.Format("MST"), now.Format("-07:00"))
}
