package main

import (
	"bytes"
	"strings"
	"testing"
)

func TestCompanyDisplay(t *testing.T) {
	var b bytes.Buffer
	rate := 0.75
	renderCompany(&b, companySnapshot{Tick: 60, ContractKW: 50, SharePrice: 99.75, PeriodSupplyRate: &rate, WindowTicks: 60, Last: companyAmounts{Revenue: 2, Cost: 1, Balance: 1}})
	for _, want := range []string{"経営モニター", "50.00 kW", "99.75", "75.0%", "採掘", "取水", "発電設備"} {
		if !strings.Contains(b.String(), want) {
			t.Errorf("missing %q: %s", want, b.String())
		}
	}
}
