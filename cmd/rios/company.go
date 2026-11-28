package main

import (
	"context"
	"fmt"
	"io"
	"net/http"
	"os"
	"os/signal"
	"time"
)

type companyAmounts struct {
	SoldKWh       float64 `json:"sold_kwh"`
	DemandKWh     float64 `json:"demand_kwh"`
	Revenue       float64 `json:"revenue"`
	MiningCost    float64 `json:"mining_cost"`
	WaterCost     float64 `json:"water_cost"`
	GeneratorCost float64 `json:"generator_cost"`
	Cost          float64 `json:"cost"`
	Balance       float64 `json:"balance"`
}
type companySnapshot struct {
	Tick                     uint64         `json:"tick"`
	Seconds                  float64        `json:"simulation_seconds"`
	ContractKW               float64        `json:"contract_kw"`
	Tariff                   float64        `json:"tariff_per_kwh"`
	SharePrice               float64        `json:"share_price"`
	CurrentSupplyRate        float64        `json:"current_supply_rate"`
	PeriodSupplyRate         *float64       `json:"period_supply_rate"`
	Last                     companyAmounts `json:"last_tick"`
	Total                    companyAmounts `json:"total"`
	Window                   companyAmounts `json:"window"`
	WindowTicks              int            `json:"window_ticks"`
	EvaluationElapsedSeconds float64        `json:"evaluation_elapsed_seconds"`
}

func renderCompany(w io.Writer, s companySnapshot) {
	fmt.Fprintf(w, "RIOS 経営モニター    tick: %d    経過: %.0f 秒\n", s.Tick, s.Seconds)
	fmt.Fprintln(w, "1秒ごとに更新 / Ctrl+C で終了（サーバーは動き続けます）")
	fmt.Fprintf(w, "\n[供給契約] 契約電力 %.2f kW   売電単価 %.2f cr/kWh\n", s.ContractKW, s.Tariff)
	fmt.Fprintf(w, "  今回の需要充足率 %.1f%%", s.CurrentSupplyRate*100)
	if s.Tick == 0 {
		fmt.Fprint(w, "（未計算）")
	}
	if s.PeriodSupplyRate == nil {
		fmt.Fprintln(w, "   前回の評価期間: 未評価")
	} else {
		fmt.Fprintf(w, "   前回の評価期間: %.1f%%\n", *s.PeriodSupplyRate*100)
	}
	fmt.Fprintf(w, "  株価 %.2f   次の評価まで %.0f 秒（シミュレーション時間）\n", s.SharePrice, 60-s.EvaluationElapsedSeconds)
	fmt.Fprintln(w, "\n[売電収支] 単位: cr（仮想通貨）")
	fmt.Fprintln(w, "                       売電量 kWh       収益       費用       収支")
	fmt.Fprintf(w, "  今回の tick       %12.4f %10.3f %10.3f %+10.3f\n", s.Last.SoldKWh, s.Last.Revenue, s.Last.Cost, s.Last.Balance)
	fmt.Fprintf(w, "  直近 %2d tick 合計 %12.4f %10.3f %10.3f %+10.3f\n", s.WindowTicks, s.Window.SoldKWh, s.Window.Revenue, s.Window.Cost, s.Window.Balance)
	fmt.Fprintf(w, "  開始からの累計    %12.4f %10.3f %10.3f %+10.3f\n", s.Total.SoldKWh, s.Total.Revenue, s.Total.Cost, s.Total.Balance)
	if s.WindowTicks > 0 {
		n := float64(s.WindowTicks)
		fmt.Fprintf(w, "  直近の1 tick平均  %12.4f %10.3f %10.3f %+10.3f\n", s.Window.SoldKWh/n, s.Window.Revenue/n, s.Window.Cost/n, s.Window.Balance/n)
	}
	fmt.Fprintf(w, "\n[費用内訳] 今回 / 直近 %d tick 合計（cr）\n", s.WindowTicks)
	fmt.Fprintf(w, "  採掘 %8.3f / %8.3f   取水 %8.3f / %8.3f   発電設備 %8.3f / %8.3f\n", s.Last.MiningCost, s.Window.MiningCost, s.Last.WaterCost, s.Window.WaterCost, s.Last.GeneratorCost, s.Window.GeneratorCost)
	fmt.Fprintln(w, "  自家消費電力は売電量の減少に反映。数値と契約は試作用の仮値です。")
	fmt.Fprintln(w, "  株価は60秒ごとに供給不足で下落。回復・倒産は未実装です。")
}

func runCompany(client *http.Client, url string) error {
	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt)
	defer stop()
	info, err := os.Stdout.Stat()
	terminal := err == nil && info.Mode()&os.ModeCharDevice != 0
	return monitorJSON(ctx, client, url, os.Stdout, terminal, time.Second, "RIOS 経営モニター", renderCompany)
}
