package main

import (
	"fmt"
	"io"
	"math"
	"strings"
)

const statusHistoryLimit = 20
const statusEventLimit = 3

// History contains only observations made by this monitor, not server history.
type statusHistory struct {
	samples []statusSnapshot
	events  []string
}

func (h *statusHistory) add(s statusSnapshot) {
	if len(h.samples) > 0 {
		prev := h.samples[len(h.samples)-1]
		if s.State.Tick < prev.State.Tick || s.Seconds < prev.Seconds {
			h.samples, h.events = nil, nil
		} else if s.State.Tick == prev.State.Tick {
			return
		} else {
			event := func(message string) { h.events = append(h.events, fmt.Sprintf("tick %d %s", s.State.Tick, message)) }
			if s.State.Tick > prev.State.Tick+1 {
				event("観測間に未取得の tick あり")
			}
			if s.Environment.DemandKW != prev.Environment.DemandKW {
				event(fmt.Sprintf("需要 %.1f → %.1f kW", prev.Environment.DemandKW, s.Environment.DemandKW))
			}
			if s.Environment.WaterLevel != prev.Environment.WaterLevel {
				event(fmt.Sprintf("水位 %.0f → %.0f%%", prev.Environment.WaterLevel*100, s.Environment.WaterLevel*100))
			}
			if s.Environment.MiningAvailability != prev.Environment.MiningAvailability {
				event(fmt.Sprintf("採掘可能量 %.0f → %.0f%%", prev.Environment.MiningAvailability*100, s.Environment.MiningAvailability*100))
			}
			if (s.State.Power.ShortfallKW > 0.001) != (prev.State.Power.ShortfallKW > 0.001) {
				if s.State.Power.ShortfallKW > 0.001 {
					event("供給不足を観測")
				} else {
					event("供給不足が解消")
				}
			}
		}
	}
	h.samples = append(h.samples, s)
	if len(h.samples) > statusHistoryLimit {
		h.samples = h.samples[len(h.samples)-statusHistoryLimit:]
	}
	if len(h.events) > statusEventLimit {
		h.events = h.events[len(h.events)-statusEventLimit:]
	}
}

func direction(current, previous float64) string {
	if current > previous+0.001 {
		return "↑"
	}
	if current < previous-0.001 {
		return "↓"
	}
	return "→"
}

func depletion(current, previous, seconds float64) string {
	if seconds <= 0 || current >= previous-0.001 {
		return "算出なし"
	}
	return fmt.Sprintf("約 %.0f 秒", current*seconds/(previous-current))
}

func (h *statusHistory) render(w io.Writer) {
	if len(h.samples) == 0 {
		return
	}
	last := h.samples[len(h.samples)-1]
	fmt.Fprintln(w, "[観測履歴] 最大20点 / 左が古い")
	maxKW := 0.0
	for _, s := range h.samples {
		maxKW = math.Max(maxKW, math.Max(s.Environment.DemandKW, s.State.Power.SoldKW+s.State.Power.SurplusKW))
	}
	graph := func(value func(statusSnapshot) float64) string {
		var b strings.Builder
		for _, s := range h.samples {
			digit := 0
			if maxKW > 0 {
				digit = int(math.Round(9 * value(s) / maxKW))
			}
			fmt.Fprint(&b, digit)
		}
		return b.String()
	}
	fmt.Fprintf(w, "  共通目盛 0〜9 = 0〜%.1f kW\n", maxKW)
	fmt.Fprintf(w, "  需要     %s\n", graph(func(s statusSnapshot) float64 { return s.Environment.DemandKW }))
	fmt.Fprintf(w, "  販売可能 %s\n", graph(func(s statusSnapshot) float64 { return s.State.Power.SoldKW + s.State.Power.SurplusKW }))
	fmt.Fprintln(w, "  販売可能 = 販売 + 余剰（前tickの発電）")
	if len(h.samples) > 1 {
		prev := h.samples[len(h.samples)-2]
		fmt.Fprintf(w, "  前回比 需要 %s  販売可能 %s\n", direction(last.Environment.DemandKW, prev.Environment.DemandKW), direction(last.State.Power.SoldKW+last.State.Power.SurplusKW, prev.State.Power.SoldKW+prev.State.Power.SurplusKW))
		fmt.Fprintf(w, "  在庫 前回比 採掘%s ポンプ%s 発電機 石炭%s 水%s\n", direction(last.State.MinerCoalKG, prev.State.MinerCoalKG), direction(last.State.PumpWaterL, prev.State.PumpWaterL), direction(last.State.GeneratorCoalKG, prev.State.GeneratorCoalKG), direction(last.State.GeneratorWaterL, prev.State.GeneratorWaterL))
		dt := last.Seconds - prev.Seconds
		fmt.Fprintf(w, "  発電機在庫切れ目安 石炭 %s / 水 %s\n", depletion(last.State.GeneratorCoalKG, prev.State.GeneratorCoalKG, dt), depletion(last.State.GeneratorWaterL, prev.State.GeneratorWaterL, dt))
		fmt.Fprintln(w, "  ※直近の増減が続く仮定")
	} else {
		fmt.Fprintln(w, "  前回比・在庫切れ目安: 次の観測後に表示")
	}
	fmt.Fprintln(w, "[観測イベント] この画面で観測した変化のみ")
	if len(h.events) == 0 {
		fmt.Fprintln(w, "  まだありません")
	}
	for _, event := range h.events {
		fmt.Fprintf(w, "  %s\n", event)
	}
}
