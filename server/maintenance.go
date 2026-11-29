package server

import (
	"encoding/json"
	"io"
	"mime"
	"net/http"
	"strings"
)

const maintenanceTicks = uint64(100)

type Maintenance struct {
	Equipment string `json:"equipment_id"`
	StartTick uint64 `json:"start_tick"`
	EndTick   uint64 `json:"end_tick"`
}

type Mail struct {
	Tick      uint64 `json:"tick"`
	Direction string `json:"direction"`
	Subject   string `json:"subject"`
	Body      string `json:"body"`
}

type maintenanceRequest struct {
	OperationID string `json:"operation_id"`
	Equipment   string `json:"equipment_id"`
}

func knownEquipment(id string) bool {
	return id == "miner-01" || id == "pump-01" || id == "generator-01"
}
func (e *Engine) equipmentOn(id string) bool {
	switch id {
	case "miner-01":
		return e.controls.MinerOn
	case "pump-01":
		return e.controls.PumpOn
	case "generator-01":
		return e.controls.GeneratorOn
	}
	return false
}
func (e *Engine) equipmentWear(id string) float64 {
	switch id {
	case "miner-01":
		return e.state.MinerWear
	case "pump-01":
		return e.state.PumpWear
	case "generator-01":
		return e.state.GeneratorWear
	}
	return 0
}

func (e *Engine) serveMail(w http.ResponseWriter, r *http.Request) {
	if r.URL.Path == "/v1/mail" {
		if r.Method != http.MethodGet {
			fail(w, 405, "method_not_allowed", "GET required")
			return
		}
		e.mu.Lock()
		messages := append([]Mail{}, e.mail...)
		e.mu.Unlock()
		respond(w, 200, messages)
		return
	}
	if r.Method != http.MethodPost {
		fail(w, 405, "method_not_allowed", "POST required")
		return
	}
	contentType, _, err := mime.ParseMediaType(r.Header.Get("Content-Type"))
	if err != nil || contentType != "application/json" {
		fail(w, 415, "unsupported_media_type", "application/json required")
		return
	}
	var req maintenanceRequest
	decoder := json.NewDecoder(http.MaxBytesReader(w, r.Body, 4096))
	decoder.DisallowUnknownFields()
	if err := decoder.Decode(&req); err != nil {
		fail(w, 400, "invalid_json", err.Error())
		return
	}
	if err := decoder.Decode(new(any)); err != io.EOF {
		fail(w, 400, "invalid_json", "expected one JSON object")
		return
	}
	if strings.TrimSpace(req.OperationID) == "" || len(req.OperationID) > 128 {
		fail(w, 400, "invalid_operation_id", "operation_id must contain 1 to 128 characters")
		return
	}
	if !knownEquipment(req.Equipment) {
		fail(w, 404, "not_found", "equipment not found")
		return
	}
	e.mu.Lock()
	defer e.mu.Unlock()
	if old, ok := e.maintenanceOperations[req.OperationID]; ok {
		if old.Equipment != req.Equipment {
			fail(w, 409, "operation_id_conflict", "operation_id already used for another equipment")
			return
		}
		respond(w, 200, old)
		return
	}
	if _, ok := e.maintenance[req.Equipment]; ok {
		fail(w, 409, "maintenance_in_progress", "equipment already under maintenance")
		return
	}
	if e.equipmentOn(req.Equipment) {
		fail(w, 409, "equipment_running", "stop equipment and wait for the command to apply")
		return
	}
	for _, q := range e.queue {
		if q.equipment == req.Equipment {
			fail(w, 409, "commands_pending", "wait for pending equipment commands")
			return
		}
	}
	if e.state.Tick > ^uint64(0)-maintenanceTicks {
		fail(w, 503, "tick_overflow", "maintenance cannot finish")
		return
	}
	m := Maintenance{Equipment: req.Equipment, StartTick: e.state.Tick, EndTick: e.state.Tick + maintenanceTicks}
	e.maintenance[req.Equipment] = m
	delete(e.maintenanceCompleted, req.Equipment)
	e.maintenanceOperations[req.OperationID] = m
	e.mail = append(e.mail, Mail{Tick: e.state.Tick, Direction: "sent", Subject: "整備依頼", Body: req.Equipment + " の整備を依頼しました。"})
	respond(w, 202, m)
}

func (e *Engine) completeMaintenance() {
	// Fixed ordering ensures simultaneous completions produce deterministic mail.
	for _, id := range []string{"miner-01", "pump-01", "generator-01"} {
		m, ok := e.maintenance[id]
		if !ok || e.state.Tick < m.EndTick {
			continue
		}
		switch id {
		case "miner-01":
			e.state.MinerWear = 0
		case "pump-01":
			e.state.PumpWear = 0
		case "generator-01":
			e.state.GeneratorWear = 0
		}
		delete(e.maintenance, id)
		e.maintenanceCompleted[id] = e.state.Tick
		e.mail = append(e.mail, Mail{Tick: e.state.Tick, Direction: "received", Subject: "整備完了", Body: id + " の整備が完了しました。"})
	}
}
