package server

import (
	"encoding/json"
	"math"
	"net/http"
	"rios/simulation"
	"testing"
)

func closeEnough(a, b float64) bool { return math.Abs(a-b) < 1e-8 }
func TestEconomyAccountingAndStock(t *testing.T) {
	e := newEconomy()
	s := simulation.State{Tick: 1, Power: simulation.Power{SoldKW: 25, GeneratedKW: 50}, Flows: simulation.Flows{MinedKG: 1, WaterPumpedL: 2}}
	e.advance(s, 50, 60, 100)
	x := e.snapshot
	if !closeEnough(x.Last.SoldKWh, 25.0/60) || !closeEnough(x.Last.Revenue, 50) || !closeEnough(x.Last.Cost, 0.4+0.16+2.5/60) || !closeEnough(x.Last.Balance, x.Last.Revenue-x.Last.Cost) {
		t.Fatalf("accounting: %+v", x.Last)
	}
	if x.PeriodSupplyRate == nil || !closeEnough(*x.PeriodSupplyRate, 0.5) || !closeEnough(x.SharePrice, 99.5) {
		t.Fatalf("evaluation: %+v", x)
	}
	s.Power.SoldKW = 50
	e.advance(s, 50, 60, 100)
	if !closeEnough(e.snapshot.SharePrice, 99.5) {
		t.Fatal("full supply must not directly recover share price")
	}
}
func TestEconomyWindowAndCompanyEndpoint(t *testing.T) {
	e := newTestEngine(t)
	for i := 0; i < 61; i++ {
		if err := e.Advance(); err != nil {
			t.Fatal(err)
		}
	}
	w := request(e, http.MethodGet, "/v1/company", "")
	var x Economy
	if w.Code != 200 {
		t.Fatal(w.Code, w.Body)
	}
	if err := json.Unmarshal(w.Body.Bytes(), &x); err != nil {
		t.Fatal(err)
	}
	if x.Tick != 61 || x.WindowTicks != 60 || x.PeriodSupplyRate == nil || x.Total.Cost <= 0 || x.Total.Revenue <= 0 {
		t.Fatalf("unexpected economy: %+v", x)
	}
	if !closeEnough(x.Total.Balance, x.Total.Revenue-x.Total.Cost) {
		t.Fatal("inconsistent totals")
	}
	if request(e, http.MethodPost, "/v1/company", "").Code != 405 {
		t.Fatal("POST must be rejected")
	}
}
func TestEconomyEvaluationAcrossTickBoundary(t *testing.T) {
	e := newEconomy()
	e.advance(simulation.State{Power: simulation.Power{SoldKW: 0}}, 50, 40, 100)
	e.advance(simulation.State{Power: simulation.Power{SoldKW: 50}}, 50, 40, 100)
	if e.snapshot.PeriodSupplyRate == nil || !closeEnough(*e.snapshot.PeriodSupplyRate, 1.0/3) || !closeEnough(e.snapshot.SharePrice, 100-2.0/3) || !closeEnough(e.snapshot.EvaluationElapsedSeconds, 20) {
		t.Fatalf("evaluation: %+v", e.snapshot)
	}
}
