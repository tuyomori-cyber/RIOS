package server

import (
	"math"
	"rios/simulation"
)

// Provisional values use credits; resource costs exclude electricity.
const (
	contractKW               = 50.0
	tariffPerKWh             = 120.0
	coalCostPerKG            = 0.4
	waterCostPerL            = 0.08
	generatorCostPerHour     = 5.0
	initialSharePrice        = 100.0
	evaluationSeconds        = 60.0
	shortagePenaltyPerPeriod = 1.0
	economyWindowTicks       = 60
)

type EconomyTick struct {
	SoldKWh       float64 `json:"sold_kwh"`
	DemandKWh     float64 `json:"demand_kwh"`
	Revenue       float64 `json:"revenue"`
	MiningCost    float64 `json:"mining_cost"`
	WaterCost     float64 `json:"water_cost"`
	GeneratorCost float64 `json:"generator_cost"`
	Cost          float64 `json:"cost"`
	Balance       float64 `json:"balance"`
}

type Economy struct {
	Tick                     uint64      `json:"tick"`
	SimulationSeconds        float64     `json:"simulation_seconds"`
	ContractKW               float64     `json:"contract_kw"`
	TariffPerKWh             float64     `json:"tariff_per_kwh"`
	SharePrice               float64     `json:"share_price"`
	CurrentSupplyRate        float64     `json:"current_supply_rate"`
	PeriodSupplyRate         *float64    `json:"period_supply_rate"`
	Last                     EconomyTick `json:"last_tick"`
	Total                    EconomyTick `json:"total"`
	Window                   EconomyTick `json:"window"`
	WindowTicks              int         `json:"window_ticks"`
	EvaluationElapsedSeconds float64     `json:"evaluation_elapsed_seconds"`
}

type economyEngine struct {
	snapshot                          Economy
	window                            []EconomyTick
	periodDemand, periodSold, elapsed float64
}

func newEconomy() economyEngine {
	return economyEngine{snapshot: Economy{ContractKW: contractKW, TariffPerKWh: tariffPerKWh, SharePrice: initialSharePrice}}
}

func addEconomy(a *EconomyTick, b EconomyTick, sign float64) {
	a.SoldKWh += sign * b.SoldKWh
	a.DemandKWh += sign * b.DemandKWh
	a.Revenue += sign * b.Revenue
	a.MiningCost += sign * b.MiningCost
	a.WaterCost += sign * b.WaterCost
	a.GeneratorCost += sign * b.GeneratorCost
	a.Cost += sign * b.Cost
	a.Balance += sign * b.Balance
}

func (e *economyEngine) advance(s simulation.State, demandKW, seconds, generatorMaxKW float64) {
	// Power sold uses the preceding tick's generation, as reported by Step.
	hours := seconds / 3600
	x := EconomyTick{SoldKWh: s.Power.SoldKW * hours, DemandKWh: demandKW * hours,
		MiningCost: s.Flows.MinedKG * coalCostPerKG, WaterCost: s.Flows.WaterPumpedL * waterCostPerL,
		GeneratorCost: generatorCostPerHour * (s.Power.GeneratedKW / generatorMaxKW) * hours}
	x.Revenue = x.SoldKWh * tariffPerKWh
	x.Cost = x.MiningCost + x.WaterCost + x.GeneratorCost
	x.Balance = x.Revenue - x.Cost
	e.snapshot.Tick = s.Tick
	e.snapshot.SimulationSeconds = float64(s.Tick) * seconds
	e.snapshot.Last = x
	e.snapshot.CurrentSupplyRate = 1
	if demandKW > 0 {
		e.snapshot.CurrentSupplyRate = math.Min(1, s.Power.SoldKW/demandKW)
	}
	addEconomy(&e.snapshot.Total, x, 1)
	addEconomy(&e.snapshot.Window, x, 1)
	e.window = append(e.window, x)
	if len(e.window) > economyWindowTicks {
		addEconomy(&e.snapshot.Window, e.window[0], -1)
		e.window = e.window[1:]
	}
	e.snapshot.WindowTicks = len(e.window)
	// Split a tick across evaluation periods so the rule also works with long ticks.
	remaining := seconds
	for remaining > 0 {
		part := math.Min(remaining, evaluationSeconds-e.elapsed)
		e.periodDemand += demandKW * part
		e.periodSold += s.Power.SoldKW * part
		e.elapsed += part
		remaining -= part
		if e.elapsed >= evaluationSeconds-1e-9 {
			rate := 1.0
			if e.periodDemand > 0 {
				rate = math.Min(1, e.periodSold/e.periodDemand)
			}
			e.snapshot.PeriodSupplyRate = &rate
			e.snapshot.SharePrice = math.Max(0, e.snapshot.SharePrice-shortagePenaltyPerPeriod*(1-rate))
			e.periodDemand = 0
			e.periodSold = 0
			e.elapsed = 0
		}
	}
	e.snapshot.EvaluationElapsedSeconds = e.elapsed
}
