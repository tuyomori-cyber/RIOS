package server

import (
	"bytes"
	"encoding/json"
	"net/http"
	"net/http/httptest"
	"sync"
	"testing"
	"time"

	"rios/simulation"
)

func newTestEngine(t *testing.T) *Engine {
	t.Helper()
	c, err := simulation.DefaultConfig()
	if err != nil {
		t.Fatal(err)
	}
	e, err := New(c)
	if err != nil {
		t.Fatal(err)
	}
	return e
}
func request(e *Engine, method, path, body string) *httptest.ResponseRecorder {
	r := httptest.NewRequest(method, path, bytes.NewBufferString(body))
	r.Header.Set("Content-Type", "application/json")
	w := httptest.NewRecorder()
	e.ServeHTTP(w, r)
	return w
}

func TestCommandBoundaryAndIdempotency(t *testing.T) {
	e := newTestEngine(t)
	path := "/v1/equipment/pump-01/commands"
	body := `{"operation_id":"a","field":"speed","value":0.3}`
	w := request(e, "POST", path, body)
	if w.Code != 202 {
		t.Fatal(w.Code, w.Body)
	}
	var got receipt
	if err := json.Unmarshal(w.Body.Bytes(), &got); err != nil || got.ApplyTick != 1 {
		t.Fatal(got, err)
	}
	w = request(e, "POST", path, body)
	if w.Code != 200 {
		t.Fatal(w.Code, w.Body)
	}
	w = request(e, "POST", path, `{"operation_id":"a","field":"speed","value":0.4}`)
	if w.Code != 409 {
		t.Fatal(w.Code, w.Body)
	}
	w = request(e, "GET", "/v1/status", "")
	var before Snapshot
	if err := json.Unmarshal(w.Body.Bytes(), &before); err != nil {
		t.Fatal(err)
	}
	if before.Controls.PumpSpeed != 0.8 {
		t.Fatal("changed before tick")
	}
	if err := e.Advance(); err != nil {
		t.Fatal(err)
	}
	w = request(e, "GET", "/v1/status", "")
	var after Snapshot
	if err := json.Unmarshal(w.Body.Bytes(), &after); err != nil {
		t.Fatal(err)
	}
	if after.State.Tick != 1 || after.Controls.PumpSpeed != 0.3 || after.State.PumpSpeed != 0.1 {
		t.Fatalf("unexpected state: %+v", after)
	}
}

func TestBadRequests(t *testing.T) {
	e := newTestEngine(t)
	for _, tc := range []struct {
		path, body string
		status     int
	}{
		{"/v1/equipment/pump-01/commands", `{"operation_id":"a","field":"speed","value":2}`, 400},
		{"/v1/equipment/pump-01/commands", `{"operation_id":"a","field":"speed","value":null}`, 400},
		{"/v1/equipment/pump-01/commands", `{"operation_id":"a","field":"on","value":"true"}`, 400},
		{"/v1/equipment/pump-01/commands", `{"operation_id":"a","field":"missing","value":1}`, 400},
		{"/v1/equipment/missing/commands", `{"operation_id":"a","field":"on","value":true}`, 404},
		{"/v1/equipment/pump-01/commands", `{"operation_id":"a","field":"on","value":true} {}`, 400},
	} {
		w := request(e, http.MethodPost, tc.path, tc.body)
		if w.Code != tc.status {
			t.Fatalf("%s: %d %s", tc.body, w.Code, w.Body)
		}
	}
	if len(e.queue) != 0 {
		t.Fatal("invalid commands queued")
	}
}

func TestRealTimeAndConcurrentAccess(t *testing.T) {
	e := newTestEngine(t)
	done := make(chan struct{})
	stopped := make(chan error, 1)
	go func() { stopped <- e.Run(done, time.Millisecond) }()
	var wg sync.WaitGroup
	for i := 0; i < 5; i++ {
		wg.Add(1)
		go func() {
			defer wg.Done()
			for j := 0; j < 100; j++ {
				request(e, "GET", "/v1/status", "")
			}
		}()
	}
	wg.Wait()
	time.Sleep(15 * time.Millisecond)
	close(done)
	if err := <-stopped; err != nil {
		t.Fatal(err)
	}
	w := request(e, "GET", "/v1/status", "")
	var s Snapshot
	if err := json.Unmarshal(w.Body.Bytes(), &s); err != nil {
		t.Fatal(err)
	}
	if s.State.Tick < 1 {
		t.Fatal("timer did not advance")
	}
}
