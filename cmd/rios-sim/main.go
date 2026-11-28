// rios-sim runs a provisional deterministic scenario for model inspection.
package main

import (
	"encoding/json"
	"flag"
	"fmt"
	"os"

	"rios/simulation"
)

func run() error {
	ticks := flag.Int("ticks", 120, "number of simulation ticks")
	configPath := flag.String("config", "", "path to JSON parameters (default: embedded provisional values)")
	flag.Parse()
	if *ticks < 0 {
		return fmt.Errorf("ticks must be nonnegative")
	}
	c, err := simulation.DefaultConfig()
	if err != nil {
		return err
	}
	if *configPath != "" {
		data, err := os.ReadFile(*configPath)
		if err != nil {
			return err
		}
		c, err = simulation.ParseConfig(data)
		if err != nil {
			return err
		}
	}
	s, err := simulation.InitialState(c)
	if err != nil {
		return err
	}
	u := simulation.Controls{MinerOn: true, MinerSpeed: 0.8, MinerExport: 1, PumpOn: true, PumpSpeed: 0.8, PumpValve: 1, GeneratorOn: true, GeneratorLoad: 0.6}
	e := simulation.Environment{WaterLevel: 1, MiningAvailability: 1, DemandKW: 50}
	for i := 0; i < *ticks; i++ {
		s, err = simulation.Step(s, u, e, c)
		if err != nil {
			return err
		}
	}
	enc := json.NewEncoder(os.Stdout)
	enc.SetIndent("", "  ")
	return enc.Encode(s)
}

func main() {
	if err := run(); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
}
