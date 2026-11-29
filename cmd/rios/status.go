package main

import (
	"context"
	"encoding/json"
	"fmt"
	"io"
	"net/http"
	"os"
	"os/signal"
	"time"
)

// This is the public HTTP response shape, not a reference to the engine state.
type statusSnapshot struct {
	Seconds float64 `json:"simulation_seconds"`
	State   struct {
		Tick            uint64  `json:"tick"`
		MinerSpeed      float64 `json:"miner_speed"`
		MinerExport     float64 `json:"miner_export"`
		PumpSpeed       float64 `json:"pump_speed"`
		PumpValve       float64 `json:"pump_valve"`
		GeneratorLoad   float64 `json:"generator_load"`
		MinerCoalKG     float64 `json:"miner_coal_kg"`
		PumpWaterL      float64 `json:"pump_water_l"`
		GeneratorCoalKG float64 `json:"generator_coal_kg"`
		GeneratorWaterL float64 `json:"generator_water_l"`
		MinerWear       float64 `json:"miner_wear"`
		PumpWear        float64 `json:"pump_wear"`
		GeneratorWear   float64 `json:"generator_wear"`
		Power           struct {
			WaterwheelUsedKW      float64 `json:"waterwheel_used_kw"`
			AvailableGenerationKW float64 `json:"available_generation_kw"`
			MinerKW               float64 `json:"miner_kw"`
			PumpKW                float64 `json:"pump_kw"`
			GeneratorAuxKW        float64 `json:"generator_aux_kw"`
			SoldKW                float64 `json:"sold_kw"`
			SurplusKW             float64 `json:"surplus_kw"`
			ShortfallKW           float64 `json:"shortfall_kw"`
			GeneratedKW           float64 `json:"generated_kw"`
		} `json:"power"`
		Flows struct {
			MinedKG           float64 `json:"mined_kg"`
			CoalTransferredKG float64 `json:"coal_transferred_kg"`
			WaterPumpedL      float64 `json:"water_pumped_l"`
			WaterTransferredL float64 `json:"water_transferred_l"`
			CoalBurnedKG      float64 `json:"coal_burned_kg"`
			WaterConsumedL    float64 `json:"water_consumed_l"`
		} `json:"flows"`
	} `json:"state"`
	Controls struct {
		MinerOn       bool    `json:"miner_on"`
		MinerSpeed    float64 `json:"miner_speed"`
		MinerExport   float64 `json:"miner_export"`
		PumpOn        bool    `json:"pump_on"`
		PumpSpeed     float64 `json:"pump_speed"`
		PumpValve     float64 `json:"pump_valve"`
		GeneratorOn   bool    `json:"generator_on"`
		GeneratorLoad float64 `json:"generator_load"`
	} `json:"controls"`
	Environment struct {
		WaterLevel         float64 `json:"water_level"`
		MiningAvailability float64 `json:"mining_availability"`
		DemandKW           float64 `json:"demand_kw"`
	} `json:"environment"`
	Maintenance map[string]struct {
		EndTick uint64 `json:"end_tick"`
	} `json:"maintenance"`
	MaintenanceCompleted map[string]uint64 `json:"maintenance_completed"`
}

func onOff(on bool) string {
	if on {
		return "運転指示"
	}
	return "停止指示"
}

// The API reports control targets and flows, not authoritative fault states.
// Describe only directly observed conditions and avoid diagnosing their cause.
func observations(s statusSnapshot) []string {
	var result []string
	for _, item := range []struct {
		id   string
		name string
		wear float64
	}{{"miner-01", "採掘機", s.State.MinerWear}, {"pump-01", "ポンプ", s.State.PumpWear}, {"generator-01", "発電機", s.State.GeneratorWear}} {
		if _, ok := s.Maintenance[item.id]; ok {
			continue
		}
		if item.wear >= 1 {
			result = append(result, item.name+" 故障・整備が必要")
		} else if item.wear >= 0.7 {
			result = append(result, item.name+" 劣化警報")
		}
	}
	if s.State.Power.ShortfallKW > 0.001 {
		result = append(result, fmt.Sprintf("供給不足 %.2f kW", s.State.Power.ShortfallKW))
	}
	if !s.Controls.MinerOn {
		result = append(result, "採掘機に停止を指示中")
	}
	if !s.Controls.PumpOn {
		result = append(result, "ポンプに停止を指示中")
	}
	if !s.Controls.GeneratorOn {
		result = append(result, "発電機に停止を指示中")
	} else if s.State.Tick > 0 {
		if s.State.GeneratorCoalKG < 0.001 {
			result = append(result, "発電機の石炭在庫なし")
		}
		if s.State.GeneratorWaterL < 0.001 {
			result = append(result, "発電機の水在庫なし")
		}
		if s.State.Power.GeneratedKW < 0.001 {
			result = append(result, "発電機の発電出力なし")
		}
	}
	return result
}

func renderStatus(w io.Writer, s statusSnapshot) {
	p, f, c, e := s.State.Power, s.State.Flows, s.Controls, s.Environment
	a := s.State
	fmt.Fprintf(w, "RIOS 状態モニター    tick: %d    経過: %.0f 秒\n", s.State.Tick, s.Seconds)
	fmt.Fprintln(w, "1秒更新 / Ctrl+C で終了（サーバーは継続）")
	for _, id := range []string{"miner-01", "pump-01", "generator-01"} {
		if m, ok := s.Maintenance[id]; ok {
			remaining := uint64(0)
			if m.EndTick > s.State.Tick {
				remaining = m.EndTick - s.State.Tick
			}
			fmt.Fprintf(w, "[整備予定] %s 完了 tick %d / 残り %d tick\n", id, m.EndTick, remaining)
		} else if tick, ok := s.MaintenanceCompleted[id]; ok {
			fmt.Fprintf(w, "[受信メール] %s 整備完了 (tick %d)\n", id, tick)
		}
	}
	if notes := observations(s); len(notes) > 0 {
		fmt.Fprintln(w, "[要確認]")
		for _, note := range notes {
			fmt.Fprintf(w, "  ! %s\n", note)
		}
	}
	fmt.Fprintf(w, "[電力 kW] 需要 %.2f 販売 %.2f 不足 %.2f 余剰 %.2f\n", e.DemandKW, p.SoldKW, p.ShortfallKW, p.SurplusKW)
	fmt.Fprintf(w, "  今回発電 %.2f 配分可能(前tick) %.2f 水車 %.2f\n", p.GeneratedKW, p.AvailableGenerationKW, p.WaterwheelUsedKW)
	fmt.Fprintln(w, "[設備] 設定 → 実測")
	fmt.Fprintf(w, "  miner-01 %s 速度 %5.1f%% → %5.1f%% 劣化 %.1f%%\n", onOff(c.MinerOn), c.MinerSpeed*100, a.MinerSpeed*100, a.MinerWear*100)
	fmt.Fprintf(w, "    搬出 %.0f%%→%.0f%% 在庫 %.2f kg 消費 %.2f kW\n", c.MinerExport*100, a.MinerExport*100, s.State.MinerCoalKG, p.MinerKW)
	fmt.Fprintf(w, "  pump-01 %s 回転 %5.1f%% → %5.1f%% 劣化 %.1f%%\n", onOff(c.PumpOn), c.PumpSpeed*100, a.PumpSpeed*100, a.PumpWear*100)
	fmt.Fprintf(w, "    弁 %.0f%%→%.0f%% 在庫 %.2f L 消費 %.2f kW\n", c.PumpValve*100, a.PumpValve*100, s.State.PumpWaterL, p.PumpKW)
	fmt.Fprintf(w, "  generator-01 %s 負荷 %5.1f%% → %5.1f%%\n", onOff(c.GeneratorOn), c.GeneratorLoad*100, a.GeneratorLoad*100)
	fmt.Fprintf(w, "    劣化 %.1f%%\n", a.GeneratorWear*100)
	fmt.Fprintf(w, "    石炭 %7.2f kg   水 %7.2f L   補機 %7.2f kW\n", s.State.GeneratorCoalKG, s.State.GeneratorWaterL, p.GeneratorAuxKW)
	fmt.Fprintln(w, "[資源の移動] 最後の1 tick")
	fmt.Fprintf(w, "  石炭  採掘 %6.2f kg   搬送 %6.2f kg   消費 %6.2f kg\n", f.MinedKG, f.CoalTransferredKG, f.CoalBurnedKG)
	fmt.Fprintf(w, "  水    取水 %6.2f L    搬送 %6.2f L    消費 %6.2f L\n", f.WaterPumpedL, f.WaterTransferredL, f.WaterConsumedL)
	fmt.Fprintf(w, "[環境] 水位 %.0f%%   採掘可能量 %.0f%%\n", e.WaterLevel*100, e.MiningAvailability*100)
}

func runStatus(client *http.Client, url string) error {
	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt)
	defer stop()
	info, err := os.Stdout.Stat()
	// TERM can be set to "dumb" even when a terminal supports ANSI sequences.
	// A real terminal still needs the in-place display in that situation.
	terminal := err == nil && info.Mode()&os.ModeCharDevice != 0
	return monitor(ctx, client, url, os.Stdout, terminal, time.Second)
}

func monitor(ctx context.Context, client *http.Client, url string, out io.Writer, terminal bool, interval time.Duration) error {
	var history statusHistory
	return monitorJSON(ctx, client, url, out, terminal, interval, "RIOS 状態モニター", func(w io.Writer, s statusSnapshot) {
		history.add(s)
		renderStatus(w, s)
		history.render(w)
	})
}

func monitorJSON[T any](ctx context.Context, client *http.Client, url string, out io.Writer, terminal bool, interval time.Duration, title string, render func(io.Writer, T)) error {
	if interval <= 0 {
		return fmt.Errorf("update interval must be positive")
	}
	ticker := time.NewTicker(interval)
	defer ticker.Stop()
	if terminal {
		// Use the alternate screen so redraws never accumulate in scrollback,
		// including when the status display is taller than the terminal.
		fmt.Fprint(out, "\033[?1049h\033[?25l")
		defer fmt.Fprint(out, "\033[?25h\033[?1049l")
	}
	for {
		req, err := http.NewRequestWithContext(ctx, http.MethodGet, url, nil)
		if err != nil {
			return err
		}
		resp, err := client.Do(req)
		var s T
		if err == nil {
			if resp.StatusCode != http.StatusOK {
				err = fmt.Errorf("HTTP %s", resp.Status)
			} else {
				data, readErr := io.ReadAll(io.LimitReader(resp.Body, 1<<20))
				if readErr != nil {
					err = readErr
				} else {
					err = json.Unmarshal(data, &s)
				}
			}
			resp.Body.Close()
		}
		if ctx.Err() != nil {
			return nil
		}
		if terminal {
			fmt.Fprint(out, "\033[H\033[2J")
		} else {
			fmt.Fprintln(out, "---")
		}
		if err != nil {
			fmt.Fprintf(out, "%s\n状態を取得できません: %v\n1秒後に再試行します。Ctrl+C で終了。\n", title, err)
		} else {
			render(out, s)
		}
		select {
		case <-ctx.Done():
			return nil
		case <-ticker.C:
		}
	}
}
