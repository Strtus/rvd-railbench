# Wall-clock stream and fault trials

Run these commands from the repository root. The stream trial uses the node and its HTTP client, stream lease and heartbeat, the Modbus TCP driver, and a local positioning PLC emulator with an X pulse axis and a Z servo axis. Both servers bind to loopback on temporary ports. The trajectory oscillates about a fixed center. The script takes no device address or site profile.

## Run a stream

Use a new output directory for each run. The first command is a short smoke test. The second schedules a four-hour run at five commands per second.

```sh
python -I tools/soak/run_stream.py --duration-s 4 --period-s 0.2 --output out/stream-smoke
python -I tools/soak/run_stream.py --duration-s 14400 --period-s 0.2 --output out/stream-four-hours
```

The script requires only Python and this checkout. It waits in real elapsed time. A successful exit requires confirmed commands, no missed schedule slots or late acknowledgments, released control and the expected simulated servo stop and brake state. A failed run retains its recorded cycles and reports the failure in `summary.json`.

## Read the records

`cycles.csv` is flushed after every attempted cycle. `slot` is the zero-based scheduled index, positions and targets are metres, and all `_s` fields are seconds. An empty field means that stage produced no measurement. `sample_seq_delta` counts node poll sequence increments between observations. The node polls independently, so a delta greater than one includes intervening polls. The PLC emulator does not provide a device-frame loss counter.

| Column | Measurement |
| --- | --- |
| `scheduled_s`, `schedule_lag_s` | Intended time since stream start and actual start lateness, measured against the same monotonic origin. Missed slots are skipped. |
| `fresh_request_s`, `node_read_s`, `sample_age_at_client_s` | Fresh HTTP state request round trip, duration of the node's PLC read, and elapsed time from read start until the client has the sample. |
| `command_ack_s`, `node_receive_to_applied_s`, `cycle_s` | Client command round trip, node request receipt through completion of the driver call, and cycle start through client acknowledgment. An ACK confirms command processing; encoder position is measured separately. |

`summary.json` records requested duration, measured stream and total elapsed time, planned and acknowledged cycles, missed slots, late ACKs, poll sequence deltas, successful heartbeats and the release outcome. The stream duration starts after acquiring the lease; total time includes setup and teardown. Timing distributions use nearest-rank p50, p95 and p99 plus extremes, over the samples recorded for each stage. Inspect the counts and the CSV alongside the percentiles, especially after failure.

## Fault trials and CI

With the node test dependencies installed (`python -m pip install -e "./node[test]"`), generate the fault report or run the short CI regressions:

```sh
python -I tools/soak/run_faults.py --output fault-report.json
python -m pytest -q node/tests/test_stream_soak_cli.py node/tests/test_partial_plc_write.py node/tests/test_lost_stream_ack.py node/tests/test_release_fencing.py
```

The Modbus fault trial interrupts a multi-axis command before or after applying one register write. The emulator tracks each write and drive state, allowing the test to distinguish a partial application from a lost reply, verify stopping, and detect any automatic replay.

The HTTP fault trials use the node's in-memory motion simulator and a real loopback HTTP server. The server witnesses application while the client receives an uncertain acknowledgment. The client abandons the stream and attempts lease release. If release is lost as well, the node's stream watchdog stops the command. Stop behavior follows each axis's configured hold policy.

Both tiers measure software behavior on one host. The TCP emulator models a register protocol and a simplified plant; the in-memory simulator isolates the client and node protocol. Real network latency, PLC scan timing, simultaneous axis response, mechanical braking and motion accuracy require a separate test on the deployed rig.

### Comparing overlapping streams

In GitHub Actions, select **Rail node endurance test** and **Run workflow**. The default `linux-single` mode runs one stream on Ubuntu. Select `windows-pair` to run two independent loopback rigs concurrently on the same Windows runner. The duration input applies to each stream. Both modes archive the full `soak-report/` directory on success or failure under the `modbus-endurance-report` artifact.

To run the pair locally for ten minutes per stream:

```sh
python -I tools/soak/run_pair.py --duration-s 600 --period-s 0.2 --output soak-report
```

The pair writes each stream's records under `soak-report/a/` and `soak-report/b/`, and writes the comparison to `soak-report/pair-summary.json`. A passing pair confirms every scheduled setpoint on both streams, observes HTTP connection reuse on each node and overlaps at least 90% of the requested duration on the host's monotonic clock.

Each summary includes the stream's absolute monotonic start and end and their difference in seconds. For two runs on the same host, the intersection of those intervals measures actual overlap. `attempted_cycles` counts started slots. `setpoints_attempted` counts calls to the client after fresh feedback has been obtained. A call can fail before reaching the server. A failed CSV row includes its `error_stage`; a failure at `fresh_state` made no setpoint call in that slot.

`http_server` covers the entire trial, including startup, heartbeats and release. It records TCP sockets accepted, successfully parsed request lines and headers (also counted by method and route), and requests following the first parsed request on the same socket. A parsed request can still be rejected or lose its response. `peak_active_handlers` includes connection handlers waiting for another request. These counters persist in failure summaries when the server has been created. The separate `modbus_tcp_requests` field counts Modbus protocol requests handled by the PLC emulator.
