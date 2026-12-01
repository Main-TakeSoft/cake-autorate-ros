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
	// CountersIntervalMs is the interval of the counter reads.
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
	// UpOnlyHighLoad: an increase only at high load (against the applied
	// limit). Without it, the slow return to the base rate also increases.
	UpOnlyHighLoad bool `yaml:"up_only_high_load" json:"up_only_high_load"`
	// DownHysteresisKbps: a decrease only when the rate of the algorithm is
	// this much below the applied limit.
	DownHysteresisKbps int `yaml:"down_hysteresis_kbps" json:"down_hysteresis_kbps"`
	// DownMinLoadPct: a decrease on bufferbloat only when the load of the
	// direction (the peak throughput in the last DownLoadWindowS, against
	// the applied limit) is at least this percentage. 0: always. On LTE,
	// the delay also jumps without traffic: this is not a queue.
	DownMinLoadPct  float64 `yaml:"down_min_load_pct" json:"down_min_load_pct"`
	DownLoadWindowS float64 `yaml:"down_load_window_s" json:"down_load_window_s"`
	// BaseRecoverIntervalS: below the base rate, without high load and
	// without bufferbloat, one step up toward the base rate at most each
	// this many seconds (after the last change of the direction and the
	// last bufferbloat). The rate of the algorithm goes to the base rate at
	// low load (decay), but with up_only_high_load the limit does not
	// follow it. Default: up_interval_s. 0: off.
	BaseRecoverIntervalS *float64 `yaml:"base_recover_interval_s" json:"base_recover_interval_s,omitempty"`
	// IdleRestoreBase: in IDLE (no pings, the state before the sleep is
	// old), set the base rates with one write. Default: true.
	IdleRestoreBase *bool `yaml:"idle_restore_base" json:"idle_restore_base,omitempty"`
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
	if r.IdleRestoreBase == nil {
		v := true
		r.IdleRestoreBase = &v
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
	if v := r.recoverInterval(); v < 0 || (v > 0 && v < secondsDur(r.MinWriteIntervalS)) {
		return fmt.Errorf("routeros: base_recover_interval_s must be 0 (off) or >= min_write_interval_s")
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

// idleRestoreBase is idle_restore_base (default: true).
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
