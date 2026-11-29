// Package simulation implements the provisional, deterministic Phase 1 model.
package simulation

import (
	"embed"
	"encoding/json"
	"errors"
	"fmt"
	"math"
)

//go:embed parameters.json
var defaults embed.FS

// Config holds provisional parameters. Rates and capacities use the units in
// their names; settings and environmental factors are dimensionless fractions.
type Config struct {
	TickSeconds             float64 `json:"tick_seconds"`
	ResponsePerSecond       float64 `json:"response_per_second"`
	WaterwheelKW            float64 `json:"waterwheel_kw"`
	MinerCapacityKG         float64 `json:"miner_capacity_kg"`
	PumpCapacityL           float64 `json:"pump_capacity_l"`
	GeneratorCoalCapacityKG float64 `json:"generator_coal_capacity_kg"`
	GeneratorWaterCapacityL float64 `json:"generator_water_capacity_l"`
	InitialGeneratorCoalKG  float64 `json:"initial_generator_coal_kg"`
	InitialGeneratorWaterL  float64 `json:"initial_generator_water_l"`
	MinerMaxKGS             float64 `json:"miner_max_kg_s"`
	MinerExportKGS          float64 `json:"miner_export_kg_s"`
	PumpMaxLS               float64 `json:"pump_max_l_s"`
	PumpExportLS            float64 `json:"pump_export_l_s"`
	GeneratorCoalKGS        float64 `json:"generator_coal_kg_s"`
	GeneratorWaterLS        float64 `json:"generator_water_l_s"`
	GeneratorMaxKW          float64 `json:"generator_max_kw"`
	MinerMaxKW              float64 `json:"miner_max_kw"`
	PumpMaxKW               float64 `json:"pump_max_kw"`
	GeneratorAuxKW          float64 `json:"generator_aux_kw"`
}

// DefaultConfig loads the provisional parameters shipped with the program.
func DefaultConfig() (Config, error) {
	b, err := defaults.ReadFile("parameters.json")
	if err != nil {
		return Config{}, err
	}
	return ParseConfig(b)
}

// ParseConfig validates external parameter data before it can be used.
func ParseConfig(b []byte) (Config, error) {
	var c Config
	if err := json.Unmarshal(b, &c); err != nil {
		return c, err
	}
	if err := c.Validate(); err != nil {
		return Config{}, err
	}
	return c, nil
}

func (c Config) Validate() error {
	positive := []float64{c.TickSeconds, c.ResponsePerSecond, c.MinerCapacityKG, c.PumpCapacityL, c.GeneratorCoalCapacityKG, c.GeneratorWaterCapacityL, c.MinerMaxKGS, c.MinerExportKGS, c.PumpMaxLS, c.PumpExportLS, c.GeneratorCoalKGS, c.GeneratorWaterLS, c.GeneratorMaxKW, c.MinerMaxKW, c.PumpMaxKW, c.GeneratorAuxKW}
	for _, v := range positive {
		if math.IsNaN(v) || math.IsInf(v, 0) || v <= 0 {
			return errors.New("positive finite configuration values required")
		}
	}
	for _, v := range []float64{c.WaterwheelKW, c.InitialGeneratorCoalKG, c.InitialGeneratorWaterL} {
		if math.IsNaN(v) || math.IsInf(v, 0) || v < 0 {
			return errors.New("nonnegative finite configuration values required")
		}
	}
	if c.InitialGeneratorCoalKG > c.GeneratorCoalCapacityKG || c.InitialGeneratorWaterL > c.GeneratorWaterCapacityL {
		return errors.New("initial inventory exceeds capacity")
	}
	return nil
}

type Controls struct {
	MinerOn       bool    `json:"miner_on"`
	MinerSpeed    float64 `json:"miner_speed"`
	MinerExport   float64 `json:"miner_export"`
	PumpOn        bool    `json:"pump_on"`
	PumpSpeed     float64 `json:"pump_speed"`
	PumpValve     float64 `json:"pump_valve"`
	GeneratorOn   bool    `json:"generator_on"`
	GeneratorLoad float64 `json:"generator_load"`
}

type Environment struct {
	WaterLevel         float64 `json:"water_level"`
	MiningAvailability float64 `json:"mining_availability"`
	DemandKW           float64 `json:"demand_kw"`
}

// State and controls are values: Step never mutates its input state.
type State struct {
	Tick                 uint64  `json:"tick"`
	MinerSpeed           float64 `json:"miner_speed"`
	MinerExport          float64 `json:"miner_export"`
	PumpSpeed            float64 `json:"pump_speed"`
	PumpValve            float64 `json:"pump_valve"`
	GeneratorLoad        float64 `json:"generator_load"`
	MinerCoalKG          float64 `json:"miner_coal_kg"`
	PumpWaterL           float64 `json:"pump_water_l"`
	GeneratorCoalKG      float64 `json:"generator_coal_kg"`
	GeneratorWaterL      float64 `json:"generator_water_l"`
	PreviousGenerationKW float64 `json:"previous_generation_kw"`
	MinerWear            float64 `json:"miner_wear"`
	PumpWear             float64 `json:"pump_wear"`
	GeneratorWear        float64 `json:"generator_wear"`
	Power                Power   `json:"power"`
	Flows                Flows   `json:"flows"`
}

type Power struct {
	WaterwheelUsedKW      float64 `json:"waterwheel_used_kw"`
	AvailableGenerationKW float64 `json:"available_generation_kw"`
	MinerKW               float64 `json:"miner_kw"`
	PumpKW                float64 `json:"pump_kw"`
	GeneratorAuxKW        float64 `json:"generator_aux_kw"`
	SoldKW                float64 `json:"sold_kw"`
	SurplusKW             float64 `json:"surplus_kw"`
	ShortfallKW           float64 `json:"shortfall_kw"`
	GeneratedKW           float64 `json:"generated_kw"`
}

type Flows struct {
	MinedKG           float64 `json:"mined_kg"`
	CoalTransferredKG float64 `json:"coal_transferred_kg"`
	WaterPumpedL      float64 `json:"water_pumped_l"`
	WaterTransferredL float64 `json:"water_transferred_l"`
	CoalBurnedKG      float64 `json:"coal_burned_kg"`
	WaterConsumedL    float64 `json:"water_consumed_l"`
}

func InitialState(c Config) (State, error) {
	if err := c.Validate(); err != nil {
		return State{}, err
	}
	return State{GeneratorCoalKG: c.InitialGeneratorCoalKG, GeneratorWaterL: c.InitialGeneratorWaterL}, nil
}

func fraction(v float64) bool          { return !math.IsNaN(v) && !math.IsInf(v, 0) && v >= 0 && v <= 1 }
func finiteNonnegative(v float64) bool { return !math.IsNaN(v) && !math.IsInf(v, 0) && v >= 0 }
func approach(current, target, limit float64) float64 {
	return current + math.Max(-limit, math.Min(limit, target-current))
}
func target(on bool, v float64) float64 {
	if !on {
		return 0
	}
	return v
}
func ratio(allocated, requested float64) float64 {
	if requested == 0 {
		return 0
	}
	return math.Min(1, allocated/requested)
}

// Step advances one tick. The command applies at its beginning; transfers and
// production are based on the starting inventory and are usable next tick.
func Step(s State, u Controls, e Environment, c Config) (State, error) {
	if err := c.Validate(); err != nil {
		return s, err
	}
	for _, v := range []float64{u.MinerSpeed, u.MinerExport, u.PumpSpeed, u.PumpValve, u.GeneratorLoad, e.WaterLevel, e.MiningAvailability, s.MinerSpeed, s.MinerExport, s.PumpSpeed, s.PumpValve, s.GeneratorLoad, s.MinerWear, s.PumpWear, s.GeneratorWear} {
		if !fraction(v) {
			return s, errors.New("settings, environment factors and actual controls must be between 0 and 1")
		}
	}
	if !finiteNonnegative(e.DemandKW) {
		return s, errors.New("demand must be finite and nonnegative")
	}
	for _, item := range []struct{ v, max float64 }{{s.MinerCoalKG, c.MinerCapacityKG}, {s.PumpWaterL, c.PumpCapacityL}, {s.GeneratorCoalKG, c.GeneratorCoalCapacityKG}, {s.GeneratorWaterL, c.GeneratorWaterCapacityL}, {s.PreviousGenerationKW, c.GeneratorMaxKW}} {
		if !finiteNonnegative(item.v) || item.v > item.max {
			return s, errors.New("invalid state inventory or generation")
		}
	}
	if s.Tick == ^uint64(0) {
		return s, fmt.Errorf("tick overflow")
	}
	n := s
	n.Tick++
	// A failed machine is physically stopped until maintenance repairs it.
	if s.MinerWear >= 1 {
		u.MinerOn = false
	}
	if s.PumpWear >= 1 {
		u.PumpOn = false
	}
	if s.GeneratorWear >= 1 {
		u.GeneratorOn = false
	}
	limit := c.ResponsePerSecond * c.TickSeconds
	n.MinerSpeed = approach(s.MinerSpeed, target(u.MinerOn, u.MinerSpeed), limit)
	n.MinerExport = approach(s.MinerExport, target(u.MinerOn, u.MinerExport), limit)
	n.PumpSpeed = approach(s.PumpSpeed, target(u.PumpOn, u.PumpSpeed), limit)
	n.PumpValve = approach(s.PumpValve, target(u.PumpOn, u.PumpValve), limit)
	n.GeneratorLoad = approach(s.GeneratorLoad, target(u.GeneratorOn, u.GeneratorLoad), limit)
	// Stop commands cut power immediately; the displayed actuators wind down.
	mreq, preq, greq := 0.0, 0.0, 0.0
	if u.MinerOn {
		mreq = c.MinerMaxKW * n.MinerSpeed
	}
	if u.PumpOn {
		preq = c.PumpMaxKW * n.PumpSpeed
	}
	if u.GeneratorOn && n.GeneratorLoad > 0 {
		greq = c.GeneratorAuxKW
	}
	available := c.WaterwheelKW + s.PreviousGenerationKW
	group := math.Min(available, mreq+preq)
	mp, pp := group*ratio(mreq, mreq+preq), group*ratio(preq, mreq+preq)
	gp := math.Min(greq, available-group)
	internal := mp + pp + gp
	// Use waterwheel for internal demand first; it can never be sold.
	wheelUsed := math.Min(c.WaterwheelKW, internal)
	remainingGeneration := math.Max(0, s.PreviousGenerationKW-(internal-wheelUsed))
	sold := math.Min(e.DemandKW, remainingGeneration)
	n.Power = Power{WaterwheelUsedKW: wheelUsed, AvailableGenerationKW: s.PreviousGenerationKW, MinerKW: mp, PumpKW: pp, GeneratorAuxKW: gp, SoldKW: sold, SurplusKW: remainingGeneration - sold, ShortfallKW: e.DemandKW - sold}
	dt := c.TickSeconds
	coalTransfer := math.Min(s.MinerCoalKG, math.Min(c.MinerExportKGS*n.MinerExport*ratio(mp, mreq)*dt, c.GeneratorCoalCapacityKG-s.GeneratorCoalKG))
	waterTransfer := math.Min(s.PumpWaterL, math.Min(c.PumpExportLS*ratio(pp, preq)*dt, c.GeneratorWaterCapacityL-s.GeneratorWaterL))
	mined := math.Min(c.MinerMaxKGS*n.MinerSpeed*e.MiningAvailability*ratio(mp, mreq)*(1-0.2*s.MinerWear)*dt, c.MinerCapacityKG-s.MinerCoalKG)
	pumped := math.Min(c.PumpMaxLS*n.PumpSpeed*n.PumpValve*e.WaterLevel*ratio(pp, preq)*(1-0.2*s.PumpWear)*dt, c.PumpCapacityL-s.PumpWaterL)
	load := n.GeneratorLoad * ratio(gp, greq)
	if load > 0 {
		load = math.Min(load, math.Min(s.GeneratorCoalKG/(c.GeneratorCoalKGS*dt), s.GeneratorWaterL/(c.GeneratorWaterLS*dt)))
	}
	coalBurned, waterConsumed := c.GeneratorCoalKGS*load*dt, c.GeneratorWaterLS*load*dt
	n.MinerCoalKG = s.MinerCoalKG - coalTransfer + mined
	n.PumpWaterL = s.PumpWaterL - waterTransfer + pumped
	n.GeneratorCoalKG = s.GeneratorCoalKG + coalTransfer - coalBurned
	n.GeneratorWaterL = s.GeneratorWaterL + waterTransfer - waterConsumed
	n.PreviousGenerationKW = c.GeneratorMaxKW * load * (1 - 0.2*s.GeneratorWear)
	n.Power.GeneratedKW = n.PreviousGenerationKW
	n.Flows = Flows{MinedKG: mined, CoalTransferredKG: coalTransfer, WaterPumpedL: pumped, WaterTransferredL: waterTransfer, CoalBurnedKG: coalBurned, WaterConsumedL: waterConsumed}
	// Trial rate: full-load operation reaches failure after 2,000 simulated seconds.
	n.MinerWear = math.Min(1, s.MinerWear+0.0005*n.MinerSpeed*n.MinerSpeed*ratio(mp, mreq)*dt)
	n.PumpWear = math.Min(1, s.PumpWear+0.0005*n.PumpSpeed*n.PumpSpeed*ratio(pp, preq)*dt)
	n.GeneratorWear = math.Min(1, s.GeneratorWear+0.0005*load*load*dt)
	return n, nil
}
