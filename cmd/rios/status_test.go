package main

import (
	"bytes"
	"context"
	"errors"
	"io"
	"net/http"
	"strings"
	"testing"
	"time"
)

type roundTripFunc func(*http.Request) (*http.Response, error)

func (f roundTripFunc) RoundTrip(r *http.Request) (*http.Response, error) { return f(r) }

func TestMonitorReconnectAndDisplay(t *testing.T) {
	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()
	count := 0
	client := &http.Client{Transport: roundTripFunc(func(r *http.Request) (*http.Response, error) {
		count++
		if count == 1 {
			return nil, errors.New("offline")
		}
		if count == 3 {
			cancel()
			return nil, context.Canceled
		}
		body := `{"simulation_seconds":12,"state":{"tick":12,"pump_speed":0.3,"power":{"sold_kw":45},"flows":{"water_pumped_l":0.6}},"controls":{"pump_on":true,"pump_speed":0.8},"environment":{"demand_kw":50}}`
		return &http.Response{StatusCode: 200, Status: "200 OK", Body: io.NopCloser(strings.NewReader(body)), Header: make(http.Header)}, nil
	})}
	var out bytes.Buffer
	if err := monitor(ctx, client, "http://example.test/v1/status", &out, false, time.Millisecond); err != nil {
		t.Fatal(err)
	}
	for _, expected := range []string{"状態を取得できません", "tick: 12", "80.0% →  30.0%", "45.00", "0.60", "Ctrl+C"} {
		if !strings.Contains(out.String(), expected) {
			t.Fatalf("missing %q in %s", expected, out.String())
		}
	}
	if strings.Contains(out.String(), "\x1b[") {
		t.Fatal("escape codes in non-terminal output")
	}
}

func TestMonitorRedrawsAndRestoresTerminal(t *testing.T) {
	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()
	count := 0
	client := &http.Client{Transport: roundTripFunc(func(r *http.Request) (*http.Response, error) {
		count++
		if count == 3 {
			cancel()
			return nil, context.Canceled
		}
		return &http.Response{StatusCode: 200, Status: "200 OK", Body: io.NopCloser(strings.NewReader(`{"state":{"tick":1}}`)), Header: make(http.Header)}, nil
	})}
	var out bytes.Buffer
	if err := monitor(ctx, client, "http://example.test/v1/status", &out, true, time.Millisecond); err != nil {
		t.Fatal(err)
	}
	output := out.String()
	if !strings.HasPrefix(output, "\033[?1049h\033[?25l") || !strings.HasSuffix(output, "\033[?25h\033[?1049l") {
		t.Fatal("alternate screen or cursor was not restored")
	}
	if strings.Count(output, "\033[H\033[2J") != 2 {
		t.Fatalf("expected two in-place redraws: %q", output)
	}
}

func TestObservationsReflectSnapshotWithoutInventingCause(t *testing.T) {
	var s statusSnapshot
	s.State.Tick = 10
	s.State.Power.ShortfallKW = 50
	s.State.GeneratorWaterL = 200
	s.Controls.PumpOn = true
	s.Controls.GeneratorOn = true
	notes := strings.Join(observations(s), " / ")
	for _, want := range []string{"供給不足 50.00 kW", "採掘機に停止を指示中", "発電機の石炭在庫なし", "発電機の発電出力なし"} {
		if !strings.Contains(notes, want) {
			t.Fatalf("missing %q: %s", want, notes)
		}
	}
	if strings.Contains(notes, "水在庫なし") || strings.Contains(notes, "故障") {
		t.Fatalf("unsupported conclusion: %s", notes)
	}
}

func TestMaintenanceCountdownAndCompletionNotice(t *testing.T) {
	var s statusSnapshot
	s.State.Tick = 12
	s.Maintenance = map[string]struct {
		EndTick uint64 `json:"end_tick"`
	}{"miner-01": {EndTick: 112}}
	var out bytes.Buffer
	renderStatus(&out, s)
	if !strings.Contains(out.String(), "残り 100 tick") {
		t.Fatal(out.String())
	}
	s.State.Tick = 111
	out.Reset()
	renderStatus(&out, s)
	if !strings.Contains(out.String(), "残り 1 tick") {
		t.Fatal(out.String())
	}
	s.State.Tick = 112
	s.Maintenance = nil
	s.MaintenanceCompleted = map[string]uint64{"miner-01": 112}
	out.Reset()
	renderStatus(&out, s)
	if !strings.Contains(out.String(), "[受信メール] miner-01 整備完了 (tick 112)") || strings.Contains(out.String(), "[整備予定]") {
		t.Fatal(out.String())
	}
}
