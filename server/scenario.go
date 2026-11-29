package server

import (
	"fmt"
	"math"

	"rios/simulation"
)

// environmentAt returns the conditions for the tick beginning at seconds.
// The repeating trial scenario is deliberately deterministic and piecewise constant.
func environmentAt(name string, seconds float64) (simulation.Environment, error) {
	switch name {
	case "fixed":
		return simulation.Environment{WaterLevel: 1, MiningAvailability: 1, DemandKW: 50}, nil
	case "variable":
		t := math.Mod(seconds, 1200)
		switch {
		case t < 180:
			return simulation.Environment{WaterLevel: 1, MiningAvailability: 1, DemandKW: 40}, nil
		case t < 360:
			return simulation.Environment{WaterLevel: 1, MiningAvailability: 1, DemandKW: 50}, nil
		case t < 600:
			return simulation.Environment{WaterLevel: 0.5, MiningAvailability: 1, DemandKW: 50}, nil
		case t < 840:
			return simulation.Environment{WaterLevel: 1, MiningAvailability: 0.5, DemandKW: 45}, nil
		default:
			return simulation.Environment{WaterLevel: 1, MiningAvailability: 1, DemandKW: 35}, nil
		}
	default:
		return simulation.Environment{}, fmt.Errorf("unknown scenario %q (choose fixed or variable)", name)
	}
}
