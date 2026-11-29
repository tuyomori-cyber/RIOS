package main

import (
	"bytes"
	"crypto/rand"
	"encoding/hex"
	"encoding/json"
	"errors"
	"flag"
	"fmt"
	"io"
	"net/http"
	"os"
	"strconv"
	"strings"
	"time"
)

func run() error {
	url := flag.String("server", "http://127.0.0.1:8080", "RIOS server URL")
	flag.Parse()
	args := flag.Args()
	if len(args) == 0 {
		return errors.New("usage: rios [-server URL] status | company | mail | maintain EQUIPMENT | set EQUIPMENT FIELD VALUE")
	}
	client := &http.Client{Timeout: 5 * time.Second}
	var req *http.Request
	var err error
	switch args[0] {
	case "mail":
		if len(args) != 1 {
			return errors.New("usage: rios mail")
		}
		req, err = http.NewRequest(http.MethodGet, strings.TrimRight(*url, "/")+"/v1/mail", nil)
	case "maintain":
		if len(args) != 2 {
			return errors.New("usage: rios maintain EQUIPMENT")
		}
		var random [16]byte
		if _, err = rand.Read(random[:]); err != nil {
			return err
		}
		var body []byte
		body, err = json.Marshal(map[string]string{"operation_id": hex.EncodeToString(random[:]), "equipment_id": args[1]})
		if err == nil {
			req, err = http.NewRequest(http.MethodPost, strings.TrimRight(*url, "/")+"/v1/mail/maintenance", bytes.NewReader(body))
		}
		if err == nil {
			req.Header.Set("Content-Type", "application/json")
		}
	case "status":
		if len(args) != 1 {
			return errors.New("usage: rios status")
		}
		return runStatus(client, strings.TrimRight(*url, "/")+"/v1/status")
	case "company":
		if len(args) != 1 {
			return errors.New("usage: rios company")
		}
		return runCompany(client, strings.TrimRight(*url, "/")+"/v1/company")
	case "set":
		if len(args) != 4 {
			return errors.New("usage: rios set EQUIPMENT FIELD VALUE")
		}
		if args[1] != "miner-01" && args[1] != "pump-01" && args[1] != "generator-01" {
			return errors.New("unknown equipment")
		}
		var value any
		if args[2] == "on" {
			value, err = strconv.ParseBool(args[3])
		} else {
			value, err = strconv.ParseFloat(args[3], 64)
		}
		if err != nil {
			return fmt.Errorf("invalid value: %w", err)
		}
		var random [16]byte
		if _, err = rand.Read(random[:]); err != nil {
			return err
		}
		body, err := json.Marshal(map[string]any{"operation_id": hex.EncodeToString(random[:]), "field": args[2], "value": value})
		if err != nil {
			return err
		}
		req, err = http.NewRequest(http.MethodPost, strings.TrimRight(*url, "/")+"/v1/equipment/"+args[1]+"/commands", bytes.NewReader(body))
		if err == nil {
			req.Header.Set("Content-Type", "application/json")
		}
	default:
		return errors.New("usage: rios [-server URL] status | company | mail | maintain EQUIPMENT | set EQUIPMENT FIELD VALUE")
	}
	if err != nil {
		return err
	}
	resp, err := client.Do(req)
	if err != nil {
		return err
	}
	defer resp.Body.Close()
	data, err := io.ReadAll(io.LimitReader(resp.Body, 1<<20))
	if err != nil {
		return err
	}
	var pretty bytes.Buffer
	if json.Indent(&pretty, data, "", "  ") == nil {
		fmt.Println(pretty.String())
	} else {
		fmt.Print(string(data))
	}
	if resp.StatusCode >= 400 {
		return fmt.Errorf("server returned %s", resp.Status)
	}
	return nil
}
func main() {
	if err := run(); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
}
