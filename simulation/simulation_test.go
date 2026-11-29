package simulation

import (
	"math"
	"reflect"
	"testing"
)

func setup(t *testing.T) (Config, State, Controls, Environment) {
	t.Helper()
	c, err := DefaultConfig()
	if err != nil {
		t.Fatal(err)
	}
	s, err := InitialState(c)
	if err != nil {
		t.Fatal(err)
	}
	return c, s, Controls{MinerOn: true, MinerSpeed: 0.8, MinerExport: 1, PumpOn: true, PumpSpeed: 0.8, PumpValve: 1, GeneratorOn: true, GeneratorLoad: 0.6}, Environment{WaterLevel: 1, MiningAvailability: 1, DemandKW: 50}
}

func step(t *testing.T, s State, u Controls, e Environment, c Config) State {
	t.Helper()
	n, err := Step(s, u, e, c)
	if err != nil {
		t.Fatal(err)
	}
	return n
}

func near(a, b float64) bool { return math.Abs(a-b) < 1e-8 }

func TestStartupConservationAndPower(t *testing.T) {
	c, s, u, e := setup(t)
	for i := 0; i < 500; i++ {
		before := s
		s = step(t, s, u, e, c)
		f, p := s.Flows, s.Power
		if !near(before.MinerCoalKG+before.GeneratorCoalKG+f.MinedKG-f.CoalBurnedKG, s.MinerCoalKG+s.GeneratorCoalKG) {
			t.Fatalf("coal balance at %d", i)
		}
		if !near(before.PumpWaterL+before.GeneratorWaterL+f.WaterPumpedL-f.WaterConsumedL, s.PumpWaterL+s.GeneratorWaterL) {
			t.Fatalf("water balance at %d", i)
		}
		if p.WaterwheelUsedKW > c.WaterwheelKW || !near(p.WaterwheelUsedKW+p.AvailableGenerationKW, p.MinerKW+p.PumpKW+p.GeneratorAuxKW+p.SoldKW+p.SurplusKW) {
			t.Fatalf("power balance at %d: %+v", i, p)
		}
		if s.MinerCoalKG < 0 || s.MinerCoalKG > c.MinerCapacityKG || s.PumpWaterL < 0 || s.PumpWaterL > c.PumpCapacityL || s.GeneratorCoalKG < 0 || s.GeneratorCoalKG > c.GeneratorCoalCapacityKG || s.GeneratorWaterL < 0 || s.GeneratorWaterL > c.GeneratorWaterCapacityL {
			t.Fatalf("inventory out of bounds at %d: %+v", i, s)
		}
	}
	if s.Power.GeneratedKW <= 0 || s.Power.SoldKW <= 0 {
		t.Fatalf("failed to start: %+v", s.Power)
	}
}

func TestEmptyRecoveryAndNoWaterwheelSales(t *testing.T) {
	c, s, u, e := setup(t)
	s.GeneratorCoalKG = 0
	s.GeneratorWaterL = 0
	for i := 0; i < 100; i++ {
		s = step(t, s, u, e, c)
		if i == 0 && s.Power.SoldKW != 0 {
			t.Fatal("waterwheel power sold")
		}
	}
	if s.Power.GeneratedKW <= 0 {
		t.Fatalf("failed to recover from empty buffers: %+v", s)
	}
}

func TestResourceShortagePropagates(t *testing.T) {
	for _, resource := range []string{"coal", "water"} {
		t.Run(resource, func(t *testing.T) {
			c, s, u, e := setup(t)
			for i := 0; i < 100; i++ {
				s = step(t, s, u, e, c)
			}
			if resource == "coal" {
				e.MiningAvailability = 0
			} else {
				e.WaterLevel = 0
			}
			for i := 0; i < 1000; i++ {
				s = step(t, s, u, e, c)
			}
			if s.Power.GeneratedKW > 1e-8 {
				t.Fatalf("%s shortage did not stop generation: %+v", resource, s)
			}
		})
	}
}

func TestDelayDeterminismAndPriorTickInventory(t *testing.T) {
	c, s, u, e := setup(t)
	s.GeneratorCoalKG = 0
	s.GeneratorWaterL = 0
	s.MinerCoalKG = 1
	s.PumpWaterL = 2
	a := step(t, s, u, e, c)
	b := step(t, s, u, e, c)
	if !reflect.DeepEqual(a, b) {
		t.Fatal("same input gave different output")
	}
	if a.MinerSpeed >= u.MinerSpeed || a.GeneratorLoad >= u.GeneratorLoad {
		t.Fatal("response did not lag")
	}
	if a.Flows.CoalTransferredKG <= 0 || a.Flows.WaterTransferredL <= 0 || a.Power.GeneratedKW != 0 {
		t.Fatalf("transferred resources used in same tick: %+v", a)
	}
	b = step(t, a, u, e, c)
	if b.Power.GeneratedKW <= 0 {
		t.Fatal("transferred resources unavailable next tick")
	}
}

func TestValidation(t *testing.T) {
	c, s, u, e := setup(t)
	u.PumpSpeed = math.NaN()
	if _, err := Step(s, u, e, c); err == nil {
		t.Fatal("NaN accepted")
	}
	if _, err := ParseConfig([]byte(`{"tick_seconds":0}`)); err == nil {
		t.Fatal("invalid config accepted")
	}
	if _, err := Step(s, Controls{}, Environment{WaterLevel: 1, MiningAvailability: 1, DemandKW: -1}, c); err == nil {
		t.Fatal("negative demand accepted")
	}
}

func TestPowerLossStopsProduction(t *testing.T) {
	c, s, u, e := setup(t)
	c.WaterwheelKW = 0
	s = step(t, s, u, e, c)
	if s.Flows.MinedKG != 0 || s.Flows.WaterPumpedL != 0 || s.Power.GeneratedKW != 0 {
		t.Fatalf("production continued without power: %+v", s)
	}
}

func TestWearWarningPreparationAndFailure(t *testing.T) {
	c, s, u, e := setup(t)
	s.MinerSpeed, s.PumpSpeed, s.GeneratorLoad = 1, 1, 1
	s.MinerWear = 0.9999
	u.MinerSpeed = 1
	n := step(t, s, u, e, c)
	if n.MinerWear != 1 || n.Flows.MinedKG <= 0 {
		t.Fatal("failure must occur after the current tick", n)
	}
	n = step(t, n, u, e, c)
	if n.Flows.MinedKG != 0 || n.Power.MinerKW != 0 {
		t.Fatal("failed equipment operated", n)
	}
	low := s
	low.MinerWear = 0
	high := low
	high.MinerWear = 0.7
	if step(t, high, u, e, c).Flows.MinedKG >= step(t, low, u, e, c).Flows.MinedKG {
		t.Fatal("wear did not reduce production")
	}
}

func TestWearRateRespondsToLoad(t *testing.T) {
	c, s, u, e := setup(t)
	low := u
	low.MinerSpeed = 0.4
	var lowState = s
	for i := 0; i < 1000; i++ {
		s = step(t, s, u, e, c)
		lowState = step(t, lowState, low, e, c)
	}
	if s.MinerWear <= lowState.MinerWear || lowState.MinerWear <= 0 {
		t.Fatalf("load did not affect wear: %f %f", s.MinerWear, lowState.MinerWear)
	}
}
