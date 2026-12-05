// SPDX-License-Identifier: GPL-2.0
//
// This file is part of cake-autorate-ros, a fork of cake-autorate-go
// (https://github.com/megglos/cake-autorate-go), itself a Go rewrite of
// cake-autorate (https://github.com/lynxthecat/cake-autorate).
// Licensed under GPL-2.0

package main

import (
	"fmt"
	"os"
	"strings"
	"time"
)

// RouterOSConfig is the section "routeros" of the config. With it, the
// program does not shape on this host: it reads the counters of a RouterOS
// interface and sets the max-limit of a simple queue through the RouterOS
// API (plain, port 8728). Only one link is supported in this mode.
type RouterOSConfig struct {
	// Address of the API, host:port.
	Address string `yaml:"address" json:"address"`
	User    string `yaml:"user" json:"user"`
	// Password. Prefer PasswordEnv or PasswordFile: the config is in the
	// recordings (without the password).
	Password     string `yaml:"password" json:"-"`
	PasswordEnv  string `yaml:"password_env" json:"password_env,omitempty"`
	PasswordFile string `yaml:"password_file" json:"password_file,omitempty"`
	// TimeoutMs is the deadline of one API call (connect, login, command).
	TimeoutMs int `yaml:"timeout_ms" json:"timeout_ms"`

	// Queue is the name of the simple queue. Its max-limit is UL/DL.
	Queue string `yaml:"queue" json:"queue"`
	// Interface is the RouterOS interface of the link: rx-byte is the
	// download, tx-byte the upload.
	Interface string `yaml:"interface" json:"interface"`
	// CountersSource is the source of the throughput: "monitor" (the
	// stream of /interface/monitor-traffic of Interface, one rate each
	// second), "interface" (rx-byte and tx-byte of Interface, each
	// counters_interval_ms over counters_window_ms) or "queue" (the bytes
	// of the simple queue Queue). On 03.12 the counters of RouterOS grew
	// in portions and the samples were up to ~2 times the rate of
	// monitor-traffic (= the speed test); the queue counters went back to
	// 0 often. Default: monitor.
	CountersSource string `yaml:"counters_source" json:"counters_source,omitempty"`
	// CountersWindowMs: the throughput is the change of the counters over
	// the last this many ms (a sliding window over the reads), not over
	// one interval: RouterOS updates the counters in portions, and one
	// difference of 500 ms jumped to ~2 times the rate. Default: 1500. Not
	// longer than counters_interval_ms: one difference (as before).
	CountersWindowMs int `yaml:"counters_window_ms" json:"counters_window_ms,omitempty"`
	// CountersIntervalMs is the interval of the counter reads (sources
	// interface and queue). With monitor it has no effect (the stream gives
	// one rate each second; the gate goes by gate_interval_s), and it is
	// still accepted.
	CountersIntervalMs int `yaml:"counters_interval_ms" json:"counters_interval_ms"`
	// MTUs for the serialization delay compensation (no sysfs here).
	MTUDl int `yaml:"mtu_dl" json:"mtu_dl"`
	MTUUl int `yaml:"mtu_ul" json:"mtu_ul"`

	// Steps of the limit. min, base and max rates must be multiples.
	DlStepKbps int `yaml:"dl_step_kbps" json:"dl_step_kbps"`
	UlStepKbps int `yaml:"ul_step_kbps" json:"ul_step_kbps"`
	// MinWriteIntervalS is the minimum time between two writes of the
	// limit (each write is a flash write on RouterOS).
	MinWriteIntervalS float64 `yaml:"min_write_interval_s" json:"min_write_interval_s"`
	// UpIntervalS is the minimum time between a change of a direction and
	// the next increase of this direction (one step).
	UpIntervalS float64 `yaml:"up_interval_s" json:"up_interval_s"`
	// UpBlockWindow: no step up at high load while at least this many pings
	// of the delay window are over the threshold (bufferbloat on the way).
	// On 03.12 23:18 a step 200 -> 220M at a window 2/6 came 18 ms before a
	// decrease (window 3/6). 0: bufferbloat_detection_thr (as up to
	// v0.1.6). Default: 2.
	UpBlockWindow *int `yaml:"up_block_window" json:"up_block_window,omitempty"`
	// UpOnlyHighLoad: an increase only at high load (against the applied
	// limit). Without it, the slow return to the base rate also increases.
	UpOnlyHighLoad bool `yaml:"up_only_high_load" json:"up_only_high_load"`
	// DownHysteresisKbps: a decrease only when the rate of the algorithm is
	// this much below the applied limit.
	DownHysteresisKbps int `yaml:"down_hysteresis_kbps" json:"down_hysteresis_kbps"`
	// DownMaxSteps: one decrease on bufferbloat goes at most this many
	// steps below the applied limit; the next decrease waits for a new
	// detection. The rate of the algorithm comes from the achieved rate:
	// at the start of a load (a speed test), bufferbloat at a load of 50%
	// gave one write from 200M to the minimum rate. 0: no limit.
	DownMaxSteps int `yaml:"down_max_steps" json:"down_max_steps,omitempty"`
	// DownGraceS: in the first this many seconds of an episode of high load
	// (after low load, as for above_base_min_high_s with
	// above_base_min_high_gap_s), bufferbloat does not decrease the limit
	// (held "grace"): at the start of a TCP load (slow start), the delay
	// jumps before the queue limits the rate. On 03.12 22:02 (speed test,
	// achieved 294M at the limit 200M, window 6/6) it gave 200 -> 160 ->
	// 120M in 2 s and 137 Mbit/s instead of 191. 0: off.
	DownGraceS float64 `yaml:"down_grace_s" json:"down_grace_s,omitempty"`
	// DownGraceMinLoadPct: the episode of down_grace_s starts at this load
	// (percent of the applied limit), not only at high_load_thr: on 04.12
	// 00:13 a speed test gave bufferbloat at a load of 50% ("no high
	// load") and 200 -> 160M. Default: down_min_load_pct; 0 (or
	// down_min_load_pct 0): high_load_thr (as up to v0.1.9).
	DownGraceMinLoadPct *float64 `yaml:"down_grace_min_load_pct" json:"down_grace_min_load_pct,omitempty"`
	// DownMaxStepsUl: down_max_steps of the upload (in steps of the
	// upload). Default: down_max_steps.
	DownMaxStepsUl *int `yaml:"down_max_steps_ul" json:"down_max_steps_ul,omitempty"`
	// DownMinLoadPct: a decrease on bufferbloat only when the load of the
	// direction (the peak throughput in the last DownLoadWindowS, against
	// the applied limit) is at least this percentage. 0: always. On LTE,
	// the delay also jumps without traffic: this is not a queue.
	DownMinLoadPct  float64 `yaml:"down_min_load_pct" json:"down_min_load_pct"`
	DownLoadWindowS float64 `yaml:"down_load_window_s" json:"down_load_window_s"`
	// DownMinLoadSamples: down_min_load_pct holds when fewer than this many
	// throughput samples in the last DownLoadWindowS are at or above it
	// (for both directions). On 05.12 (LTE, RTT 165-257 ms at a load of
	// 0-7%) one sample of 35% (one burst of 1 s) let 200 -> 160M through.
	// Default 2; 1: the peak of the window (as up to v0.1.11).
	DownMinLoadSamples *int `yaml:"down_min_load_samples" json:"down_min_load_samples,omitempty"`
	// BaseRecoverIntervalS: below the base rate, without high load and
	// without bufferbloat, one step up toward the base rate at most each
	// this many seconds (after the last change of the direction and the
	// last bufferbloat). The rate of the algorithm goes to the base rate at
	// low load (decay), but with up_only_high_load the limit does not
	// follow it. Default: up_interval_s. 0: off.
	BaseRecoverIntervalS *float64 `yaml:"base_recover_interval_s" json:"base_recover_interval_s,omitempty"`
	// AboveBaseHoldS: above the base rate, a decrease at low load (decay,
	// not bufferbloat) only after this many seconds without high load
	// (after the last change of the direction and the last sample with
	// high load), and one step each time, never below the base rate. A
	// decrease on bufferbloat is not held. Without it, each step above the
	// base rate at high load gave a second write some seconds later: the
	// decay of the rate of the algorithm, rounded down to the step.
	// Default: up_interval_s. 0: off.
	AboveBaseHoldS *float64 `yaml:"above_base_hold_s" json:"above_base_hold_s,omitempty"`
	// AboveBaseMinHighS: the first step above the base rate (from the base
	// rate or below) only after this many seconds of high load without a
	// break (each throughput sample at or above high_load_thr). A sample
	// below high_load_thr starts the time again. The next steps above the
	// base rate wait only up_interval_s. Default: 15. 0: off.
	AboveBaseMinHighS *float64 `yaml:"above_base_min_high_s" json:"above_base_min_high_s,omitempty"`
	// UlAboveBaseMinHighS: above_base_min_high_s of the upload (the upload
	// phase of a speed test is ~10 s, the step is small). Default:
	// above_base_min_high_s.
	UlAboveBaseMinHighS *float64 `yaml:"ul_above_base_min_high_s" json:"ul_above_base_min_high_s,omitempty"`
	// UlUpIntervalS: up_interval_s of the upload. Default: up_interval_s.
	UlUpIntervalS *float64 `yaml:"ul_up_interval_s" json:"ul_up_interval_s,omitempty"`
	// AboveBaseMinHighGapS: low load shorter than this (since the last
	// sample with high load) does not break the high load of
	// above_base_min_high_s. On LTE the samples jump around high_load_thr.
	// Default: 2. 0: each low sample is a break.
	AboveBaseMinHighGapS *float64 `yaml:"above_base_min_high_gap_s" json:"above_base_min_high_gap_s,omitempty"`
	// BaseRecoverFullAfterS: below the base rate, after this many seconds
	// of low load (below high_load_thr) without a break and without
	// bufferbloat, one write straight to the base rate instead of the steps
	// of base_recover_interval_s. High load in this time starts it again;
	// the steps go on meanwhile. Default: 90. 0: off.
	BaseRecoverFullAfterS *float64 `yaml:"base_recover_full_after_s" json:"base_recover_full_after_s,omitempty"`
	// ReflectorReplaceMinIntervalS: after a replacement of a reflector, the
	// loss counts of the active reflectors start again and the next
	// replacement waits at least this many seconds. Default: 30. 0: off.
	ReflectorReplaceMinIntervalS *float64 `yaml:"reflector_replace_min_interval_s" json:"reflector_replace_min_interval_s,omitempty"`
	// ReflectorReplaceMaxPerMin: at most this many replacements of
	// reflectors in 60 s. Default: 2. 0: no limit.
	ReflectorReplaceMaxPerMin *int `yaml:"reflector_replace_max_per_min" json:"reflector_replace_max_per_min,omitempty"`
	// IdleRestoreBase: in IDLE (no pings, the state before the sleep is
	// old), set the base rates with one write. Default: true.
	IdleRestoreBase *bool `yaml:"idle_restore_base" json:"idle_restore_base,omitempty"`
	// StatsIntervalMin: each this many minutes, one INFO line with the
	// limit, the state and the counts of the period (writes by cause, holds,
	// blocked episodes of high load, reflectors, missed replies, IDLE <->
	// RUNNING). It is also a heartbeat. With it, the changes IDLE <->
	// RUNNING and the restarts of the pingers go to the debug log.
	// Default: 15. 0: off.
	StatsIntervalMin *float64 `yaml:"stats_interval_min" json:"stats_interval_min,omitempty"`
	// LogTimestamps: the date and time at the start of each log line.
	// RouterOS and the log collectors add their own time. Default: true.
	LogTimestamps *bool `yaml:"log_timestamps" json:"log_timestamps,omitempty"`

	// Gate: the program writes only while the active default route goes
	// out through GateInterface.
	GateInterface string  `yaml:"gate_interface" json:"gate_interface"`
	GateIntervalS float64 `yaml:"gate_interval_s" json:"gate_interval_s"`
	// ResumeDelayS is the time with the link active again before the
	// program takes the limit over (the failover script sets its limit first).
	ResumeDelayS float64 `yaml:"resume_delay_s" json:"resume_delay_s"`

	// DryRun: log the writes, do not send them. The program assumes that
	// each write succeeds.
	DryRun bool `yaml:"dry_run" json:"dry_run"`

	// StopDlKbps/StopUlKbps: the limit that the program sets at a normal
	// stop (0: no change).
	StopDlKbps int `yaml:"stop_dl_kbps" json:"stop_dl_kbps"`
	StopUlKbps int `yaml:"stop_ul_kbps" json:"stop_ul_kbps"`
}

// applyRouterOSDefaults sets the defaults of the keys that the config does
// not set.
func (r *RouterOSConfig) applyDefaults() {
	if r.Address == "" {
		r.Address = "172.17.0.1:8728"
	}
	if r.TimeoutMs == 0 {
		r.TimeoutMs = 2000
	}
	if r.Queue == "" {
		r.Queue = "wan"
	}
	if r.Interface == "" {
		r.Interface = "ether1"
	}
	if r.CountersSource == "" {
		r.CountersSource = rosCountersMonitor
	}
	if r.CountersWindowMs == 0 {
		r.CountersWindowMs = defaultCountersWindowMs
	}
	if r.CountersIntervalMs == 0 {
		r.CountersIntervalMs = 500
	}
	if r.MTUDl == 0 {
		r.MTUDl = defaultMTU
	}
	if r.MTUUl == 0 {
		r.MTUUl = defaultMTU
	}
	if r.DlStepKbps == 0 {
		r.DlStepKbps = 20000
	}
	if r.UlStepKbps == 0 {
		r.UlStepKbps = 5000
	}
	if r.MinWriteIntervalS == 0 {
		r.MinWriteIntervalS = 2
	}
	if r.UpIntervalS == 0 {
		r.UpIntervalS = 45
	}
	if r.DownLoadWindowS == 0 {
		r.DownLoadWindowS = 5
	}
	if r.BaseRecoverIntervalS == nil {
		v := r.UpIntervalS
		r.BaseRecoverIntervalS = &v
	}
	if r.AboveBaseHoldS == nil {
		v := r.UpIntervalS
		r.AboveBaseHoldS = &v
	}
	if r.AboveBaseMinHighS == nil {
		v := defaultAboveBaseMinHighS
		r.AboveBaseMinHighS = &v
	}
	if r.AboveBaseMinHighGapS == nil {
		v := defaultAboveBaseMinHighGapS
		r.AboveBaseMinHighGapS = &v
	}
	if r.BaseRecoverFullAfterS == nil {
		v := defaultBaseRecoverFullAfterS
		r.BaseRecoverFullAfterS = &v
	}
	if r.ReflectorReplaceMinIntervalS == nil {
		v := defaultReflectorReplaceMinIntervalS
		r.ReflectorReplaceMinIntervalS = &v
	}
	if r.ReflectorReplaceMaxPerMin == nil {
		v := defaultReflectorReplaceMaxPerMin
		r.ReflectorReplaceMaxPerMin = &v
	}
	if r.IdleRestoreBase == nil {
		v := true
		r.IdleRestoreBase = &v
	}
	if r.StatsIntervalMin == nil {
		v := defaultStatsIntervalMin
		r.StatsIntervalMin = &v
	}
	if r.LogTimestamps == nil {
		v := true
		r.LogTimestamps = &v
	}
	if r.GateInterface == "" {
		r.GateInterface = r.Interface
	}
	if r.GateIntervalS == 0 {
		r.GateIntervalS = 5
	}
	if r.ResumeDelayS == 0 {
		r.ResumeDelayS = 20
	}
}

func (r *RouterOSConfig) validate(c *Config) error {
	if len(c.Links) != 1 {
		return fmt.Errorf("routeros: exactly one link is supported, the config has %d", len(c.Links))
	}
	if r.User == "" {
		return fmt.Errorf("routeros: user must be set")
	}
	if r.CountersSource != rosCountersInterface && r.CountersSource != rosCountersQueue && r.CountersSource != rosCountersMonitor {
		return fmt.Errorf("routeros: counters_source must be %q, %q or %q", rosCountersMonitor, rosCountersInterface, rosCountersQueue)
	}
	if r.CountersWindowMs < 0 || r.CountersWindowMs > 10000 {
		return fmt.Errorf("routeros: counters_window_ms must be 0 to 10000")
	}
	if r.CountersIntervalMs < 100 {
		return fmt.Errorf("routeros: counters_interval_ms must be 100 or more")
	}
	if r.MinWriteIntervalS < 1 {
		return fmt.Errorf("routeros: min_write_interval_s must be 1 or more")
	}
	if r.UpIntervalS < r.MinWriteIntervalS {
		return fmt.Errorf("routeros: up_interval_s must be >= min_write_interval_s")
	}
	if r.DownMinLoadPct < 0 || r.DownMinLoadPct > 100 || r.DownLoadWindowS < 0 {
		return fmt.Errorf("routeros: down_min_load_pct must be 0 to 100, down_load_window_s not negative")
	}
	if n := r.DownMinLoadSamples; n != nil && (*n < 1 || float64(*n) > r.DownLoadWindowS) {
		return fmt.Errorf("routeros: down_min_load_samples must be 1 to down_load_window_s (%g)", r.DownLoadWindowS)
	}
	if v := r.recoverInterval(); v < 0 || (v > 0 && v < secondsDur(r.MinWriteIntervalS)) {
		return fmt.Errorf("routeros: base_recover_interval_s must be 0 (off) or >= min_write_interval_s")
	}
	if r.aboveBaseHold() < 0 {
		return fmt.Errorf("routeros: above_base_hold_s must not be negative (0: off)")
	}
	if r.aboveBaseMinHigh() < 0 {
		return fmt.Errorf("routeros: above_base_min_high_s must not be negative (0: off)")
	}
	if r.ulAboveBaseMinHigh() < 0 {
		return fmt.Errorf("routeros: ul_above_base_min_high_s must not be negative (0: off)")
	}
	if r.ulUpInterval() < secondsDur(r.MinWriteIntervalS) {
		return fmt.Errorf("routeros: ul_up_interval_s must be >= min_write_interval_s")
	}
	if r.aboveBaseMinHighGap() < 0 {
		return fmt.Errorf("routeros: above_base_min_high_gap_s must not be negative")
	}
	if r.recoverFullAfter() < 0 {
		return fmt.Errorf("routeros: base_recover_full_after_s must not be negative (0: off)")
	}
	if r.reflectorReplaceMinInterval() < 0 || r.reflectorReplaceMaxPerMin() < 0 {
		return fmt.Errorf("routeros: reflector_replace_min_interval_s and reflector_replace_max_per_min must not be negative (0: off)")
	}
	if v := r.statsInterval(); v < 0 || (v > 0 && v < time.Minute) {
		return fmt.Errorf("routeros: stats_interval_min must be 0 (off) or 1 or more")
	}
	if v := r.upBlockWindow(c.BufferbloatDetectionThr); v < 0 || (r.UpBlockWindow != nil && *r.UpBlockWindow > c.BufferbloatDetectionWindow) {
		return fmt.Errorf("routeros: up_block_window must be 0 to bufferbloat_detection_window (%d)", c.BufferbloatDetectionWindow)
	}
	if r.DownGraceS < 0 {
		return fmt.Errorf("routeros: down_grace_s must not be negative (0: off)")
	}
	if v := r.DownGraceMinLoadPct; v != nil && (*v < 0 || *v > 100) {
		return fmt.Errorf("routeros: down_grace_min_load_pct must be 0 to 100 (0: high_load_thr)")
	}
	if r.DownMaxSteps < 0 || r.downMaxStepsUl() < 0 {
		return fmt.Errorf("routeros: down_max_steps and down_max_steps_ul must not be negative (0: no limit)")
	}
	if r.DownHysteresisKbps < 0 {
		return fmt.Errorf("routeros: down_hysteresis_kbps must not be negative")
	}
	if r.GateIntervalS < 1 || r.ResumeDelayS < 0 {
		return fmt.Errorf("routeros: gate_interval_s must be 1 or more, resume_delay_s not negative")
	}
	if (r.StopDlKbps == 0) != (r.StopUlKbps == 0) {
		return fmt.Errorf("routeros: set both stop_dl_kbps and stop_ul_kbps, or none")
	}
	l := &c.Links[0]
	for _, d := range []struct {
		name string
		dc   *DirectionConfig
		step int
	}{{"download", &l.Download, r.DlStepKbps}, {"upload", &l.Upload, r.UlStepKbps}} {
		if d.step <= 0 {
			return fmt.Errorf("routeros: the %s step must be positive", d.name)
		}
		if d.dc.Unshaped {
			return fmt.Errorf("routeros: %s: unshaped is not supported", d.name)
		}
		for _, v := range []struct {
			key string
			val int
		}{{"min_rate_kbps", d.dc.MinRateKbps}, {"base_rate_kbps", d.dc.BaseRateKbps}, {"max_rate_kbps", d.dc.MaxRateKbps}} {
			if v.val%d.step != 0 {
				return fmt.Errorf("routeros: %s %s (%d) must be a multiple of the step (%d)", d.name, v.key, v.val, d.step)
			}
		}
	}
	// auto_max_rate (mode bandwidth) can raise the rate of the algorithm
	// above max_rate_kbps, but the stepper never writes more than
	// max_rate_kbps: it is a hard limit here.
	if c.ControlSocket != "" {
		return fmt.Errorf("routeros: control_socket is not supported")
	}
	return nil
}

// password returns the API password: password_file, then password_env,
// then password.
func (r *RouterOSConfig) password() (string, error) {
	if r.PasswordFile != "" {
		data, err := os.ReadFile(r.PasswordFile)
		if err != nil {
			return "", fmt.Errorf("routeros: reading password_file: %w", err)
		}
		return strings.TrimRight(string(data), "\r\n"), nil
	}
	if r.PasswordEnv != "" {
		p, ok := os.LookupEnv(r.PasswordEnv)
		if !ok {
			return "", fmt.Errorf("routeros: environment variable %s is not set", r.PasswordEnv)
		}
		return p, nil
	}
	return r.Password, nil
}

// recoverInterval is base_recover_interval_s (default: up_interval_s; 0:
// off). The config of an old recording does not have the key.
func (r *RouterOSConfig) recoverInterval() time.Duration {
	if r.BaseRecoverIntervalS == nil {
		return secondsDur(r.UpIntervalS)
	}
	return secondsDur(*r.BaseRecoverIntervalS)
}

// aboveBaseHold is above_base_hold_s (default: up_interval_s; 0: off). The
// config of an old recording does not have the key.
func (r *RouterOSConfig) aboveBaseHold() time.Duration {
	if r.AboveBaseHoldS == nil {
		return secondsDur(r.UpIntervalS)
	}
	return secondsDur(*r.AboveBaseHoldS)
}

// The values of counters_source.
const (
	rosCountersInterface = "interface"
	rosCountersQueue     = "queue"
	rosCountersMonitor   = "monitor"
)

// Defaults of the keys that an old recording does not have.
const (
	defaultAboveBaseMinHighS            = 15.0
	defaultStatsIntervalMin             = 15.0
	defaultCountersWindowMs             = 1500
	defaultUpBlockWindow                = 2
	defaultDownMinLoadSamples           = 2
	defaultAboveBaseMinHighGapS         = 2.0
	defaultBaseRecoverFullAfterS        = 90.0
	defaultReflectorReplaceMinIntervalS = 30.0
	defaultReflectorReplaceMaxPerMin    = 2
)

// aboveBaseMinHigh is above_base_min_high_s (default 15; 0: off).
func (r *RouterOSConfig) aboveBaseMinHigh() time.Duration {
	if r.AboveBaseMinHighS == nil {
		return secondsDur(defaultAboveBaseMinHighS)
	}
	return secondsDur(*r.AboveBaseMinHighS)
}

// aboveBaseMinHighGap is above_base_min_high_gap_s (default 2).
func (r *RouterOSConfig) aboveBaseMinHighGap() time.Duration {
	if r.AboveBaseMinHighGapS == nil {
		return secondsDur(defaultAboveBaseMinHighGapS)
	}
	return secondsDur(*r.AboveBaseMinHighGapS)
}

// recoverFullAfter is base_recover_full_after_s (default 90; 0: off).
func (r *RouterOSConfig) recoverFullAfter() time.Duration {
	if r.BaseRecoverFullAfterS == nil {
		return secondsDur(defaultBaseRecoverFullAfterS)
	}
	return secondsDur(*r.BaseRecoverFullAfterS)
}

// reflectorReplaceMinInterval is reflector_replace_min_interval_s (default
// 30; 0: off).
func (r *RouterOSConfig) reflectorReplaceMinInterval() time.Duration {
	if r.ReflectorReplaceMinIntervalS == nil {
		return secondsDur(defaultReflectorReplaceMinIntervalS)
	}
	return secondsDur(*r.ReflectorReplaceMinIntervalS)
}

// reflectorReplaceMaxPerMin is reflector_replace_max_per_min (default 2; 0:
// no limit).
func (r *RouterOSConfig) reflectorReplaceMaxPerMin() int {
	if r.ReflectorReplaceMaxPerMin == nil {
		return defaultReflectorReplaceMaxPerMin
	}
	return *r.ReflectorReplaceMaxPerMin
}

// idleRestoreBase is idle_restore_base (default: true).
// ulAboveBaseMinHigh is ul_above_base_min_high_s (default:
// above_base_min_high_s).
func (r *RouterOSConfig) ulAboveBaseMinHigh() time.Duration {
	if r.UlAboveBaseMinHighS == nil {
		return r.aboveBaseMinHigh()
	}
	return secondsDur(*r.UlAboveBaseMinHighS)
}

// ulUpInterval is ul_up_interval_s (default: up_interval_s).
func (r *RouterOSConfig) ulUpInterval() time.Duration {
	if r.UlUpIntervalS == nil {
		return secondsDur(r.UpIntervalS)
	}
	return secondsDur(*r.UlUpIntervalS)
}

// downMaxStepsUl is down_max_steps_ul (default: down_max_steps).
func (r *RouterOSConfig) downMaxStepsUl() int {
	if r.DownMaxStepsUl == nil {
		return r.DownMaxSteps
	}
	return *r.DownMaxStepsUl
}

// upBlockWindow is up_block_window (default 2); 0, or a value above thr
// (bufferbloat_detection_thr), gives thr: at thr the window is bufferbloat.
func (r *RouterOSConfig) upBlockWindow(thr int) int {
	v := defaultUpBlockWindow
	if r.UpBlockWindow != nil {
		v = *r.UpBlockWindow
	}
	if v == 0 || v > thr {
		return thr
	}
	return v
}

// sampleSpan is the time that a throughput sample covers: 1 s of
// monitor-traffic (and a margin for the delivery), else the window of the
// counters (at least one interval).
func (r *RouterOSConfig) sampleSpan() time.Duration {
	if r.CountersSource == rosCountersMonitor {
		return 1200 * time.Millisecond
	}
	return time.Duration(max(r.CountersWindowMs, r.CountersIntervalMs)+200) * time.Millisecond
}

// graceMinLoad is down_grace_min_load_pct as a fraction: by default
// down_min_load_pct; 0 gives highLoadThr (a fraction).
func (r *RouterOSConfig) graceMinLoad(highLoadThr float64) float64 {
	v := r.DownMinLoadPct
	if r.DownGraceMinLoadPct != nil {
		v = *r.DownGraceMinLoadPct
	}
	if v <= 0 {
		return highLoadThr
	}
	return v / 100
}

// downMinLoadSamples is down_min_load_samples (default 2, at most
// down_load_window_s, at least 1).
func (r *RouterOSConfig) downMinLoadSamples() int {
	if r.DownMinLoadSamples == nil {
		return max(1, min(defaultDownMinLoadSamples, int(r.DownLoadWindowS)))
	}
	return *r.DownMinLoadSamples
}

// statsInterval is stats_interval_min (default 15; 0: off).
func (r *RouterOSConfig) statsInterval() time.Duration {
	m := defaultStatsIntervalMin
	if r.StatsIntervalMin != nil {
		m = *r.StatsIntervalMin
	}
	return time.Duration(m * float64(time.Minute))
}

func (r *RouterOSConfig) idleRestoreBase() bool {
	return r.IdleRestoreBase == nil || *r.IdleRestoreBase
}

func (r *RouterOSConfig) timeout() time.Duration {
	return time.Duration(r.TimeoutMs) * time.Millisecond
}

func secondsDur(s float64) time.Duration {
	return time.Duration(s * float64(time.Second))
}

// finishRouterOS sets the defaults and checks the section. LoadConfig calls
// it after the other checks.
func (c *Config) finishRouterOS() error {
	if c.RouterOS == nil {
		return nil
	}
	c.RouterOS.applyDefaults()
	if err := c.RouterOS.validate(c); err != nil {
		return err
	}
	// The interfaces of the link are RouterOS interfaces, not interfaces
	// of the container: the pings go through the routing of the router
	// (no ping interface, no policy routing rules).
	if c.PingInterfaceName != "" {
		return fmt.Errorf("routeros: ping_interface is not supported (the pings use the routing of the router)")
	}
	for i := range c.Links {
		c.Links[i].PingInterfaceName = ""
	}
	return nil
}

// printROSDefaults prints the section routeros with the defaults, as
// comments: the section turns the RouterOS mode on (main.go -defaults).
func printROSDefaults() {
	r := RouterOSConfig{}
	r.applyDefaults()
	fmt.Printf("\n# ── RouterOS mode ─────────────────────────────────────────────────────────\n")
	fmt.Printf("# cake-autorate-ros %s\n", version)
	fmt.Printf("# The limit of a RouterOS simple queue through the API instead of CAKE on\n")
	fmt.Printf("# this host. Exactly one link; rates must be multiples of the steps.\n")
	fmt.Printf("# routeros:\n")
	fmt.Printf("#   address: %s\n", r.Address)
	fmt.Printf("#   user: autorate\n")
	fmt.Printf("#   password_env: ROS_PASSWORD\n")
	fmt.Printf("#   timeout_ms: %d\n", r.TimeoutMs)
	fmt.Printf("#   queue: %s\n", r.Queue)
	fmt.Printf("#   interface: %s\n", r.Interface)
	fmt.Printf("#   counters_source: %s  # monitor (monitor-traffic of interface), interface (rx/tx-byte) or queue (bytes of the simple queue)\n", r.CountersSource)
	fmt.Printf("#   counters_interval_ms: %d\n", r.CountersIntervalMs)
	fmt.Printf("#   counters_window_ms: %d  # throughput over this window of the reads; <= counters_interval_ms: one difference\n", r.CountersWindowMs)
	fmt.Printf("#   mtu_dl: %d\n", r.MTUDl)
	fmt.Printf("#   mtu_ul: %d\n", r.MTUUl)
	fmt.Printf("#   dl_step_kbps: %d\n", r.DlStepKbps)
	fmt.Printf("#   ul_step_kbps: %d\n", r.UlStepKbps)
	fmt.Printf("#   min_write_interval_s: %g\n", r.MinWriteIntervalS)
	fmt.Printf("#   up_interval_s: %g\n", r.UpIntervalS)
	fmt.Printf("#   up_only_high_load: %t\n", r.UpOnlyHighLoad)
	fmt.Printf("#   up_block_window: %d  # no step up with this many pings over the threshold in the delay window; 0: bufferbloat_detection_thr\n", defaultUpBlockWindow)
	fmt.Printf("#   down_hysteresis_kbps: %d\n", r.DownHysteresisKbps)
	fmt.Printf("#   down_grace_s: %g  # no decrease on bufferbloat in the first seconds of a load; 0: off\n", r.DownGraceS)
	fmt.Printf("#   down_grace_min_load_pct: %g  # the load that starts the episode of down_grace_s; default down_min_load_pct; 0: high_load_thr\n", r.DownMinLoadPct)
	fmt.Printf("#   down_max_steps: %d  # one decrease on bufferbloat at most this many steps; 0: no limit\n", r.DownMaxSteps)
	fmt.Printf("#   down_max_steps_ul: %d  # default down_max_steps\n", r.downMaxStepsUl())
	fmt.Printf("#   down_min_load_pct: %g  # 0: off\n", r.DownMinLoadPct)
	fmt.Printf("#   down_load_window_s: %g\n", r.DownLoadWindowS)
	fmt.Printf("#   down_min_load_samples: %d  # a decrease on bufferbloat needs this many samples >= down_min_load_pct in down_load_window_s (dl and ul); 1: the peak (as up to v0.1.11)\n", r.downMinLoadSamples())
	fmt.Printf("#   base_recover_interval_s: %g  # default up_interval_s; 0: off\n", *r.BaseRecoverIntervalS)
	fmt.Printf("#   above_base_hold_s: %g  # decay above base: 1 step after this low load; default up_interval_s; 0: off\n", *r.AboveBaseHoldS)
	fmt.Printf("#   above_base_min_high_s: %g  # first step above base after this high load; 0: off\n", *r.AboveBaseMinHighS)
	fmt.Printf("#   above_base_min_high_gap_s: %g  # low load shorter than this is no break of the high load\n", *r.AboveBaseMinHighGapS)
	fmt.Printf("#   ul_above_base_min_high_s: %g  # default above_base_min_high_s\n", r.ulAboveBaseMinHigh().Seconds())
	fmt.Printf("#   ul_up_interval_s: %g  # default up_interval_s\n", r.ulUpInterval().Seconds())
	fmt.Printf("#   base_recover_full_after_s: %g  # below base: one write to base after this low load; 0: off\n", *r.BaseRecoverFullAfterS)
	fmt.Printf("#   reflector_replace_min_interval_s: %g  # 0: off\n", *r.ReflectorReplaceMinIntervalS)
	fmt.Printf("#   reflector_replace_max_per_min: %d  # 0: no limit\n", *r.ReflectorReplaceMaxPerMin)
	fmt.Printf("#   idle_restore_base: %t\n", *r.IdleRestoreBase)
	fmt.Printf("#   stats_interval_min: %g  # stats line (heartbeat); 0: off\n", r.statsInterval().Minutes())
	fmt.Printf("#   log_timestamps: %t\n", *r.LogTimestamps)
	fmt.Printf("#   gate_interface: %s\n", r.GateInterface)
	fmt.Printf("#   gate_interval_s: %g\n", r.GateIntervalS)
	fmt.Printf("#   resume_delay_s: %g\n", r.ResumeDelayS)
	fmt.Printf("#   dry_run: %t\n", r.DryRun)
	fmt.Printf("#   stop_dl_kbps: %d  # 0: no change at a stop\n", r.StopDlKbps)
	fmt.Printf("#   stop_ul_kbps: %d\n", r.StopUlKbps)
}
