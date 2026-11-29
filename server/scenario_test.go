package server

import (
	"reflect"
	"rios/simulation"
	"testing"
)

func TestScenarioBoundariesAndRepeat(t *testing.T) {
	cases := []struct {
		seconds float64
		want    simulation.Environment
	}{
		{0, simulation.Environment{WaterLevel: 1, MiningAvailability: 1, DemandKW: 40}},
		{180, simulation.Environment{WaterLevel: 1, MiningAvailability: 1, DemandKW: 50}},
		{360, simulation.Environment{WaterLevel: 0.5, MiningAvailability: 1, DemandKW: 50}},
		{600, simulation.Environment{WaterLevel: 1, MiningAvailability: 0.5, DemandKW: 45}},
		{840, simulation.Environment{WaterLevel: 1, MiningAvailability: 1, DemandKW: 35}},
	}
	for _, tc := range cases {
		for _, seconds := range []float64{tc.seconds, tc.seconds + 1200} {
			got, err := environmentAt("variable", seconds)
			if err != nil || got != tc.want {
				t.Fatalf("%v: %+v, %v", seconds, got, err)
			}
		}
	}
	if _, err := environmentAt("missing", 0); err == nil {
		t.Fatal("unknown scenario accepted")
	}
}

func TestScenarioEngineAndDemandAccounting(t *testing.T) {
	a, b := newTestEngine(t), newTestEngine(t)
	for i := 0; i < 650; i++ {
		if err := a.Advance(); err != nil {
			t.Fatal(err)
		}
		if err := b.Advance(); err != nil {
			t.Fatal(err)
		}
	}
	if !reflect.DeepEqual(a.snapshot(), b.snapshot()) || !reflect.DeepEqual(a.economy.snapshot, b.economy.snapshot) {
		t.Fatal("scenario is not reproducible")
	}
	if a.environment.MiningAvailability != 0.5 || a.environment.DemandKW != 45 {
		t.Fatal(a.environment)
	}
	if !closeEnough(a.economy.snapshot.Last.DemandKWh, 45.0/3600) {
		t.Fatal(a.economy.snapshot.Last)
	}
	e := newEconomy()
	e.advance(simulation.State{Power: simulation.Power{SoldKW: 20}}, 40, 30, 100)
	e.advance(simulation.State{Power: simulation.Power{SoldKW: 50}}, 50, 30, 100)
	if e.snapshot.PeriodSupplyRate == nil || !closeEnough(*e.snapshot.PeriodSupplyRate, 70.0/90) {
		t.Fatal(e.snapshot)
	}
}
