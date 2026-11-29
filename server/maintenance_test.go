package server

import (
	"encoding/json"
	"net/http"
	"testing"
)

func TestMaintenanceLifecycleAndPendingCommands(t *testing.T) {
	e := newTestEngine(t)
	path := "/v1/mail/maintenance"
	body := `{"operation_id":"repair-1","equipment_id":"miner-01"}`
	if w := request(e, "POST", path, body); w.Code != 409 {
		t.Fatal(w.Code, w.Body)
	}
	if w := request(e, "POST", "/v1/equipment/miner-01/commands", `{"operation_id":"stop","field":"on","value":false}`); w.Code != 202 {
		t.Fatal(w.Code, w.Body)
	}
	if err := e.Advance(); err != nil {
		t.Fatal(err)
	}
	e.state.MinerWear = 0.8
	start := e.state.Tick
	if w := request(e, "POST", path, body); w.Code != 202 {
		t.Fatal(w.Code, w.Body)
	}
	if w := request(e, "POST", path, body); w.Code != 200 {
		t.Fatal(w.Code, w.Body)
	}
	if w := request(e, "POST", path, `{"operation_id":"other","equipment_id":"miner-01"}`); w.Code != 409 {
		t.Fatal(w.Code, w.Body)
	}
	if w := request(e, "POST", "/v1/equipment/miner-01/commands", `{"operation_id":"restart","field":"on","value":true}`); w.Code != 409 {
		t.Fatal(w.Code, w.Body)
	}
	for i := 0; i < 99; i++ {
		if err := e.Advance(); err != nil {
			t.Fatal(err)
		}
	}
	if e.state.MinerWear != 0.8 || len(e.maintenance) != 1 || len(e.mail) != 1 {
		t.Fatal("completed too early")
	}
	if err := e.Advance(); err != nil {
		t.Fatal(err)
	}
	if e.state.Tick != start+100 || e.state.MinerWear != 0 || len(e.maintenance) != 0 || len(e.mail) != 2 || e.mail[1].Direction != "received" {
		t.Fatalf("completion: %+v %+v", e.state, e.mail)
	}
	var status Snapshot
	if w := request(e, http.MethodGet, "/v1/status", ""); json.Unmarshal(w.Body.Bytes(), &status) != nil || status.MaintenanceCompleted["miner-01"] != start+100 {
		t.Fatalf("completion missing from status: %s", w.Body)
	}
	w := request(e, http.MethodGet, "/v1/mail", "")
	var mail []Mail
	if err := json.Unmarshal(w.Body.Bytes(), &mail); err != nil || len(mail) != 2 {
		t.Fatal(w.Body, err)
	}
	if w := request(e, "POST", "/v1/equipment/miner-01/commands", `{"operation_id":"restart","field":"on","value":true}`); w.Code != 202 {
		t.Fatal(w.Code, w.Body)
	}
}

func TestMaintenanceRejectsPendingAndFailureNeedsRepair(t *testing.T) {
	e := newTestEngine(t)
	e.controls.PumpOn = false
	if w := request(e, "POST", "/v1/equipment/pump-01/commands", `{"operation_id":"start","field":"on","value":true}`); w.Code != 202 {
		t.Fatal(w.Code, w.Body)
	}
	if w := request(e, "POST", "/v1/mail/maintenance", `{"operation_id":"m","equipment_id":"pump-01"}`); w.Code != 409 {
		t.Fatal(w.Code, w.Body)
	}
	e.queue = nil
	e.state.PumpWear = 1
	if w := request(e, "POST", "/v1/equipment/pump-01/commands", `{"operation_id":"new-start","field":"on","value":true}`); w.Code != 409 {
		t.Fatal(w.Code, w.Body)
	}
	if w := request(e, "POST", "/v1/mail/maintenance", `{"operation_id":"m","equipment_id":"pump-01"}`); w.Code != 202 {
		t.Fatal(w.Code, w.Body)
	}
}

func TestStockSupportsSequentialMaintenance(t *testing.T) {
	e := newTestEngine(t)
	e.scenario = "fixed"
	for i := 0; i < 1200; i++ {
		if err := e.Advance(); err != nil {
			t.Fatal(err)
		}
	}
	for _, id := range []string{"miner-01", "pump-01"} {
		w := request(e, "POST", "/v1/equipment/"+id+"/commands", `{"operation_id":"stop-`+id+`","field":"on","value":false}`)
		if w.Code != 202 {
			t.Fatal(w.Code, w.Body)
		}
		if err := e.Advance(); err != nil {
			t.Fatal(err)
		}
		w = request(e, "POST", "/v1/mail/maintenance", `{"operation_id":"repair-`+id+`","equipment_id":"`+id+`"}`)
		if w.Code != 202 {
			t.Fatal(w.Code, w.Body)
		}
		for i := 0; i < 100; i++ {
			if err := e.Advance(); err != nil {
				t.Fatal(err)
			}
			if e.state.Power.ShortfallKW > 0.001 {
				t.Fatalf("%s maintenance caused shortfall: %+v", id, e.state.Power)
			}
		}
		w = request(e, "POST", "/v1/equipment/"+id+"/commands", `{"operation_id":"start-`+id+`","field":"on","value":true}`)
		if w.Code != 202 {
			t.Fatal(w.Code, w.Body)
		}
		for i := 0; i < 120; i++ {
			if err := e.Advance(); err != nil {
				t.Fatal(err)
			}
		}
	}
	if request(e, "POST", "/v1/equipment/generator-01/commands", `{"operation_id":"stop-gen","field":"on","value":false}`).Code != 202 {
		t.Fatal("generator stop rejected")
	}
	for i := 0; i < 2; i++ {
		if err := e.Advance(); err != nil {
			t.Fatal(err)
		}
	}
	if e.state.Power.ShortfallKW < 1 {
		t.Fatal("stopped generator should cause shortage after previous-tick supply is exhausted")
	}
}
