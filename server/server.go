// Package server exposes the Phase 1 simulation for local real-time operation.
package server

import (
	"encoding/json"
	"errors"
	"fmt"
	"io"
	"math"
	"mime"
	"net/http"
	"strings"
	"sync"
	"time"

	"rios/simulation"
)

type Snapshot struct {
	SimulationSeconds    float64                `json:"simulation_seconds"`
	State                simulation.State       `json:"state"`
	Controls             simulation.Controls    `json:"controls"`
	Environment          simulation.Environment `json:"environment"`
	Maintenance          map[string]Maintenance `json:"maintenance"`
	MaintenanceCompleted map[string]uint64      `json:"maintenance_completed"`
}

type Command struct {
	OperationID string          `json:"operation_id"`
	Field       string          `json:"field"`
	Value       json.RawMessage `json:"value"`
}
type receipt struct {
	OperationID string `json:"operation_id"`
	ApplyTick   uint64 `json:"apply_tick"`
}
type queued struct {
	equipment string
	command   Command
	receipt   receipt
}

// Engine serializes both control acceptance and tick updates under one lock.
type Engine struct {
	mu                    sync.Mutex
	config                simulation.Config
	state                 simulation.State
	controls              simulation.Controls
	environment           simulation.Environment
	scenario              string
	economy               economyEngine
	queue                 []queued
	operations            map[string]queued
	maintenance           map[string]Maintenance
	maintenanceOperations map[string]Maintenance
	maintenanceCompleted  map[string]uint64
	mail                  []Mail
}

func New(c simulation.Config) (*Engine, error) {
	return NewWithScenario(c, "variable")
}

func NewWithScenario(c simulation.Config, scenario string) (*Engine, error) {
	s, err := simulation.InitialState(c)
	if err != nil {
		return nil, err
	}
	environment, err := environmentAt(scenario, 0)
	if err != nil {
		return nil, err
	}
	return &Engine{config: c, state: s, controls: simulation.Controls{MinerOn: true, MinerSpeed: 0.8, MinerExport: 1, PumpOn: true, PumpSpeed: 0.8, PumpValve: 1, GeneratorOn: true, GeneratorLoad: 0.6}, environment: environment, scenario: scenario, economy: newEconomy(), operations: make(map[string]queued), maintenance: make(map[string]Maintenance), maintenanceOperations: make(map[string]Maintenance), maintenanceCompleted: make(map[string]uint64)}, nil
}

func (e *Engine) snapshot() Snapshot {
	m := make(map[string]Maintenance, len(e.maintenance))
	for id, item := range e.maintenance {
		m[id] = item
	}
	completed := make(map[string]uint64, len(e.maintenanceCompleted))
	for id, tick := range e.maintenanceCompleted {
		completed[id] = tick
	}
	return Snapshot{SimulationSeconds: float64(e.state.Tick) * e.config.TickSeconds, State: e.state, Controls: e.controls, Environment: e.environment, Maintenance: m, MaintenanceCompleted: completed}
}

func apply(u *simulation.Controls, equipment string, c Command) error {
	if c.Field == "on" {
		var v bool
		if err := json.Unmarshal(c.Value, &v); err != nil || string(c.Value) == "null" {
			return errors.New("on must be a boolean")
		}
		switch equipment {
		case "miner-01":
			u.MinerOn = v
		case "pump-01":
			u.PumpOn = v
		case "generator-01":
			u.GeneratorOn = v
		default:
			return errors.New("unknown equipment")
		}
		return nil
	}
	var v float64
	if err := json.Unmarshal(c.Value, &v); err != nil || string(c.Value) == "null" || math.IsNaN(v) || math.IsInf(v, 0) || v < 0 || v > 1 {
		return errors.New("value must be a number between 0 and 1")
	}
	switch equipment + "/" + c.Field {
	case "miner-01/speed":
		u.MinerSpeed = v
	case "miner-01/export":
		u.MinerExport = v
	case "pump-01/speed":
		u.PumpSpeed = v
	case "pump-01/valve":
		u.PumpValve = v
	case "generator-01/load":
		u.GeneratorLoad = v
	default:
		return errors.New("unknown equipment or control")
	}
	return nil
}

// Advance applies all accepted commands in acceptance order at a tick boundary.
func (e *Engine) Advance() error {
	e.mu.Lock()
	defer e.mu.Unlock()
	u := e.controls
	for _, q := range e.queue {
		if err := apply(&u, q.equipment, q.command); err != nil {
			return err
		}
	}
	environment, err := environmentAt(e.scenario, float64(e.state.Tick)*e.config.TickSeconds)
	if err != nil {
		return err
	}
	n, err := simulation.Step(e.state, u, environment, e.config)
	if err != nil {
		return err
	}
	e.economy.advance(n, environment.DemandKW, e.config.TickSeconds, e.config.GeneratorMaxKW)
	e.state = n
	e.completeMaintenance()
	e.controls = u
	e.environment = environment
	e.queue = nil
	return nil
}

// Run uses wall-clock ticks; if the process is delayed, missed ticker events are
// not replayed, so time never jumps forward unexpectedly.
func (e *Engine) Run(done <-chan struct{}, interval time.Duration) error {
	if interval <= 0 {
		return errors.New("tick interval must be positive")
	}
	t := time.NewTicker(interval)
	defer t.Stop()
	for {
		select {
		case <-done:
			return nil
		case <-t.C:
			if err := e.Advance(); err != nil {
				return err
			}
		}
	}
}

func respond(w http.ResponseWriter, status int, v any) {
	w.Header().Set("Content-Type", "application/json; charset=utf-8")
	w.WriteHeader(status)
	_ = json.NewEncoder(w).Encode(v)
}
func fail(w http.ResponseWriter, status int, code, message string) {
	respond(w, status, map[string]string{"code": code, "message": message})
}

func (e *Engine) ServeHTTP(w http.ResponseWriter, r *http.Request) {
	if r.URL.Path == "/v1/mail" || r.URL.Path == "/v1/mail/maintenance" {
		e.serveMail(w, r)
		return
	}
	if r.URL.Path == "/v1/company" {
		if r.Method != http.MethodGet {
			fail(w, 405, "method_not_allowed", "GET required")
			return
		}
		e.mu.Lock()
		s := e.economy.snapshot
		e.mu.Unlock()
		respond(w, 200, s)
		return
	}
	if r.URL.Path == "/v1/status" {
		if r.Method != http.MethodGet {
			fail(w, 405, "method_not_allowed", "GET required")
			return
		}
		e.mu.Lock()
		s := e.snapshot()
		e.mu.Unlock()
		respond(w, 200, s)
		return
	}
	parts := strings.Split(strings.Trim(r.URL.Path, "/"), "/")
	if len(parts) != 4 || parts[0] != "v1" || parts[1] != "equipment" || parts[3] != "commands" {
		fail(w, 404, "not_found", "endpoint not found")
		return
	}
	if r.Method != http.MethodPost {
		fail(w, 405, "method_not_allowed", "POST required")
		return
	}
	if parts[2] != "miner-01" && parts[2] != "pump-01" && parts[2] != "generator-01" {
		fail(w, 404, "not_found", "equipment not found")
		return
	}
	contentType, _, err := mime.ParseMediaType(r.Header.Get("Content-Type"))
	if err != nil || contentType != "application/json" {
		fail(w, 415, "unsupported_media_type", "application/json required")
		return
	}
	var c Command
	decoder := json.NewDecoder(http.MaxBytesReader(w, r.Body, 4096))
	decoder.DisallowUnknownFields()
	if err := decoder.Decode(&c); err != nil {
		fail(w, 400, "invalid_json", err.Error())
		return
	}
	if err := decoder.Decode(new(any)); err != io.EOF {
		fail(w, 400, "invalid_json", "expected one JSON object")
		return
	}
	if strings.TrimSpace(c.OperationID) == "" || len(c.OperationID) > 128 {
		fail(w, 400, "invalid_operation_id", "operation_id must contain 1 to 128 characters")
		return
	}
	e.mu.Lock()
	defer e.mu.Unlock()
	if old, ok := e.operations[c.OperationID]; ok {
		if old.equipment != parts[2] || old.command.Field != c.Field || string(old.command.Value) != string(c.Value) {
			fail(w, 409, "operation_id_conflict", "operation_id already used with different command")
			return
		}
		respond(w, 200, old.receipt)
		return
	}
	if _, ok := e.maintenance[parts[2]]; ok {
		fail(w, 409, "maintenance_in_progress", "equipment under maintenance")
		return
	}
	if c.Field == "on" && string(c.Value) == "true" && e.equipmentWear(parts[2]) >= 1 {
		fail(w, 409, "equipment_failed", "maintenance required before starting")
		return
	}
	test := e.controls
	if err := apply(&test, parts[2], c); err != nil {
		fail(w, 400, "invalid_command", err.Error())
		return
	}
	if e.state.Tick == ^uint64(0) {
		fail(w, 503, "tick_overflow", "simulation cannot advance")
		return
	}
	q := queued{equipment: parts[2], command: c, receipt: receipt{OperationID: c.OperationID, ApplyTick: e.state.Tick + 1}}
	e.queue = append(e.queue, q)
	e.operations[c.OperationID] = q
	respond(w, 202, q.receipt)
}

func TickInterval(c simulation.Config) (time.Duration, error) {
	seconds := c.TickSeconds * float64(time.Second)
	if seconds < 1 || seconds > float64(math.MaxInt64) {
		return 0, fmt.Errorf("tick_seconds cannot be represented as a duration")
	}
	return time.Duration(seconds), nil
}
