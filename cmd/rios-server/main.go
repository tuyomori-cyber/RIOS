package main

import (
	"context"
	"errors"
	"flag"
	"fmt"
	"log"
	"net"
	"net/http"
	"os"
	"os/signal"
	"syscall"
	"time"

	"rios/server"
	"rios/simulation"
)

func run() error {
	port := flag.String("port", "8080", "local TCP port")
	configPath := flag.String("config", "", "JSON parameter file")
	scenario := flag.String("scenario", "variable", "environment scenario: variable or fixed")
	flag.Parse()
	c, err := simulation.DefaultConfig()
	if err != nil {
		return err
	}
	if *configPath != "" {
		b, err := os.ReadFile(*configPath)
		if err != nil {
			return err
		}
		c, err = simulation.ParseConfig(b)
		if err != nil {
			return err
		}
	}
	interval, err := server.TickInterval(c)
	if err != nil {
		return err
	}
	e, err := server.NewWithScenario(c, *scenario)
	if err != nil {
		return err
	}
	ln, err := net.Listen("tcp", net.JoinHostPort("127.0.0.1", *port))
	if err != nil {
		return err
	}
	srv := &http.Server{Handler: e, ReadHeaderTimeout: 5 * time.Second}
	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()
	errs := make(chan error, 2)
	go func() { errs <- e.Run(ctx.Done(), interval) }()
	go func() {
		err := srv.Serve(ln)
		if errors.Is(err, http.ErrServerClosed) {
			err = nil
		}
		errs <- err
	}()
	log.Printf("RIOS listening at http://%s; tick %s; scenario %s", ln.Addr(), interval, *scenario)
	var result error
	select {
	case <-ctx.Done():
	case result = <-errs:
	}
	stop()
	shutdownCtx, cancel := context.WithTimeout(context.Background(), 5*time.Second)
	defer cancel()
	if err := srv.Shutdown(shutdownCtx); err != nil && result == nil {
		result = err
	}
	return result
}
func main() {
	if err := run(); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
}
