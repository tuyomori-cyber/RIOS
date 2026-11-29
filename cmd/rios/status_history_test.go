package main

import (
	"bytes"
	"strings"
	"testing"
	"unicode"
)

func TestStatusHistoryScaleEventsAndReset(t *testing.T) {
	var h statusHistory
	var a statusSnapshot
	a.State.Tick, a.Seconds = 1, 1
	a.Environment.DemandKW = 40
	a.State.Power.SoldKW, a.State.Power.SurplusKW = 40, 20
	a.State.GeneratorCoalKG = 10
	h.add(a)
	h.add(a) // repeated polling must not add a sample
	b := a
	b.State.Tick, b.Seconds = 3, 3
	b.Environment.DemandKW = 50
	b.State.Power.SoldKW, b.State.Power.SurplusKW = 45, 0
	b.State.Power.ShortfallKW = 5
	b.State.GeneratorCoalKG = 9
	h.add(b)
	var out bytes.Buffer
	h.render(&out)
	for _, want := range []string{"0〜60.0 kW", "需要     68", "販売可能 97", "未取得の tick", "供給不足を観測", "石炭↓", "約 18 秒"} {
		if !strings.Contains(out.String(), want) {
			t.Fatalf("missing %q: %s", want, out.String())
		}
	}
	if len(h.samples) != 2 {
		t.Fatalf("samples: %d", len(h.samples))
	}
	a.State.Tick, a.Seconds = 0, 0
	h.add(a)
	if len(h.samples) != 1 || len(h.events) != 0 {
		t.Fatal("history was not reset on restart")
	}
}

func TestStatusFits80ColumnsForTypicalValues(t *testing.T) {
	var s statusSnapshot
	s.State.Tick, s.Seconds = 1234, 1234
	s.Controls.MinerOn, s.Controls.PumpOn, s.Controls.GeneratorOn = true, true, true
	var out bytes.Buffer
	renderStatus(&out, s)
	var h statusHistory
	h.add(s)
	h.render(&out)
	for _, line := range strings.Split(out.String(), "\n") {
		width := 0
		for _, r := range line {
			width++
			if unicode.Is(unicode.Han, r) || unicode.Is(unicode.Hiragana, r) || unicode.Is(unicode.Katakana, r) || r == '（' || r == '）' || r == '、' || r == '。' || r == '〜' || r == '※' {
				width++
			}
		}
		if width > 80 {
			t.Errorf("line width %d: %s", width, line)
		}
	}
}

func TestStatusHistoryBoundsAndNoFalseDepletion(t *testing.T) {
	var h statusHistory
	var s statusSnapshot
	for i := 0; i < 30; i++ {
		s.State.Tick = uint64(i)
		s.Seconds = float64(i)
		s.Environment.DemandKW = float64(i)
		h.add(s)
	}
	if len(h.samples) != statusHistoryLimit || len(h.events) != statusEventLimit {
		t.Fatalf("history not bounded: %+v", h)
	}
	if depletion(10, 10, 1) != "算出なし" || depletion(10, 11, 0) != "算出なし" {
		t.Fatal("invalid depletion estimate")
	}
}
