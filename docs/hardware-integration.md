# Hardware integration

The hardware path is:

```text
rail_main <-> RVDLAB bridge <-> HTTPS rail-node <-> Modbus TCP PLC
                                      ^
                                      |
                                  VRPN mocap
```

`rail-node` runs on the computer wired to the PLC and owns device I/O. Other
computers connect with a personal token and the node's CA certificate. RVDLAB
launches `rail_main --bridge PORT` against a local TCP peer and forwards its
commands to the node. The legacy C++ `--lab` route is unused.

## Set up a node

Install `rvd-railbench[node]`, then create a node directory outside the checkout:

```sh
rail-node init --directory rail-node-demo --address localhost --users alice
rail-node serve --config rail-node-demo/node.json
```

Without `--profile`, init creates a simulated rail. For a PLC, supply
`--profile /path/to/profile.json` and the hostname/IP that clients will use.
Init creates `node.json`, the profile, TLS keys/certificates, `users.json`, and
an `access/<name>/` folder for each user, including `local` for the node PC.
Give each user only their access folder. Init refuses an existing directory.

`serve` starts read-only unless `--allow-motion` or `node.json`'s `allow_motion`
is true. The generated config sets it false. Before starting the service, use
`rail-node probe --profile /path/to/profile.json` to read the device without
writing. Once the node owns I/O, use its status command instead.

```sh
rail-node status --config rail-node-demo/node.json --diagnostics
rail-node add-user bob --config rail-node-demo/node.json
rail-node remove-user bob --config rail-node-demo/node.json
```

User changes take effect without restarting. Remote clients use
`--connection /path/to/access/alice/connection.json` instead of `--config`.
A non-loopback listener requires TLS.

## Hardware profile

Profiles are JSON; `node/rvd_railnode/profile.py` validates them. Keep site
addresses, register maps and access credentials outside the repository.

| Section | Fields |
|---|---|
| `driver` | `modbus`, `simulator`, `coordinated-simulator`, `corexy-simulator` or an installed device driver |
| `device_kind` | Optional site declaration, `physical` or `simulated`. Use `simulated` for a PLC emulator. |
| `modbus` | `host`, `d_base`, `m_base`; optional `port`, `unit`, `d_stride`, `word_order`, `timeout_s` |
| `axes` | A subset of `x`, `y`, `z`, `pitch`, `yaw`, `roll`; linear units are m, angular units rad |
| Each axis | `max_speed`, `tolerance`, optional `motion`, `hold`, `park`, `park_speed` |
| Modbus axis | `type` (`pulse`/`servo`), `target_d`, `speed_d`, `encoder_d`, `zero`, `scale`, `min_count`, `max_count` |
| Pulse control | `start_m`, `stop_m` |
| Servo control | `enable_m`, `stop_m`, `enabled_d`, `closed_d` |
| Optional axis checks | `ready` entries with `d`/`value`, `quickstop_m`, `pending_d`, `sample_count_d` |
| `interlock` | Optional `identity` (`d`/`value`) and `emergency_m` |
| `diagnostics` | Labels mapped to D register numbers; shown by `status --diagnostics` |
| Simulator axis | `minimum`, `maximum`; optional `start`, `acceleration`, `resolution` |

For Modbus axes, position is `(count - zero) * scale`; the sign of `scale`
sets direction. Count limits determine travel limits. The driver reads signed
32-bit D values with configurable word order and maps M bits to coils.
Diagnostics are read after positions, using block reads with single-read
fallback; their errors are reported separately from position feedback.

Profile `poll_s` and `stall_timeout_s` feed node settings; `enable_timeout_s`
and `stop_timeout_s` configure the driver. Other supervision settings go in
`node.json`'s `settings` object. Defaults and stop behavior are in
[safety](safety.md).

## Choose a motion architecture

All four built-in drivers use the same node, leases, waypoint and streaming protocol.
The controller sends positions and maximum speed magnitudes in rail coordinates.
Choose the driver according to how the motion controller accepts and executes those positions.

| Driver | How a setpoint moves the axes | Evidence |
| --- | --- | --- |
| `modbus` | Independent positioning drives with target, speed and encoder registers. Drive-specific enable, pulse and stop signals live in the profile. | Modbus transport. Identify the installed device separately since a PLC emulator can serve the same protocol. |
| `simulator` | Each axis accelerates toward its individual target and can arrive at a different time. | Software simulation |
| `coordinated-simulator` | The backend validates the proposed group, then installs one segment with a shared progress variable. Moving axes arrive together. A partial update carries forward existing targets and speed bounds for omitted axes. Group stop freezes all axes. | Software simulation |
| `corexy-simulator` | X and Y share two motor coordinates. The backend checks the combined motor targets and motor limits before accepting a group segment. | Software simulation |

Start a read-only probe of the group backend from the repository or from the exported portability example directory.
Use the appropriate profile path for that directory.

```sh
rail-node probe --profile examples/portability/xy-coordinated-node.json
rail-node probe --profile examples/portability/xy-corexy-node.json
```

Both group models return ideal continuous positions. Their speed and acceleration limits apply within each segment. A new point during motion starts a new segment at the current position with zero initial velocity, and a stop freezes the group immediately. Measuring a physical stopping distance or verifying a brake requires a bench test. The coordinated simulator rejects profiles that request holding or parking. CoreXY can retain selected simulated holds and validate Cartesian parking targets against belt travel. See [the repeatable X and XY approaches](../examples/portability/README.md) for the shared controller and per-axis scoring.

## Add a laboratory driver

Install a Python distribution in the environment running `rail-node`. Register its driver object in the package's `pyproject.toml`. A hardware profile selects only an installed driver name.

```toml
[project.entry-points."rvd_railnode.drivers"]
lab-stage = "lab_stage.driver:DRIVER"
```

In `lab_stage/driver.py`, export one `DriverSpec`. The following wiring assumes your `StageBackend` implements the `Backend` protocol in `rvd_railnode.backend`. The bounds function returns minimum, maximum and encoder resolution in metres or radians.

```python
from rvd_railnode.drivers import DriverSpec
from .stage import StageBackend, validate_profile

def axis_bounds(axis):
    return axis["minimum"], axis["maximum"], axis["resolution"]

DRIVER = DriverSpec(
    name="lab-stage",
    open=StageBackend,
    validate=validate_profile,
    bounds=axis_bounds,
    command_model="independent-position",
)
```

With that distribution installed, set `"driver": "lab-stage"` in the node profile. Exercise the same entry points used with a built-in driver:

```sh
rail-node probe --profile lab-stage.json
rail-node init --directory lab-node --profile lab-stage.json --address localhost --users researcher
rail-node serve --config lab-node/node.json
```

The validator and bounds function run without device I/O. The opener receives `(profile, allow_motion, *, clock)`, produces the declared axes and permission, and leaves the device at rest. An unknown or conflicting name fails before opening a driver.

| Session operation | Driver responsibility |
| --- | --- |
| `read()` | Return `Sample` with a finite SI position for exactly the advertised axes. Measure acquisition start and duration within the call on the injected monotonic clock. Report active drive dropouts in `dropped`. Invalid frames leave the last complete positions, sample time and sequence unchanged and mark feedback unavailable. |
| `arm(names)` | Take control of the requested axes, initialize them at their current positions and expose the armed set. Enforce read-only mode here and on motion commands. |
| `command(targets, speeds)` | Validate the whole request before moving. Define partial-axis updates and transport-failure behavior. Return after the command call finishes. The node checks arrival from later feedback. |
| `stop(force=..., keep=...)` | Stop all motion. When the profile declares held axes, preserve only the supported holds in `keep`. Raise an error when the stop cannot be confirmed. |
| `adopt(names)` | Required for held axes. Detect drives still enabled after a restart and hold them at their measured positions. |
| `close()` | Release transport resources after the node's stop or parking sequence. Creating or closing a session must never start motion. |

The node checks the timing of the driver's read call. For a cached or subscribed sensor, the driver must check advancing device frame numbers or acquisition timestamps when available and report stale device data. A stationary axis can legitimately return the same position in consecutive fresh frames.

The node reports the driver ID, command model, driver's claim and effective evidence class. A lab driver defaults to `unknown`. A simulated driver can declare `evidence="simulated"`. For a real controller, the installed driver declares `evidence="physical"` and the operator sets `"device_kind": "physical"` in the matching site profile. The research client checks that declaration against the hashed public profile. A physical driver alone leaves the evidence unknown. A simulated site declaration identifies an emulator even when it uses the Modbus transport. Existing Modbus profiles without the new field retain the original driver-reported label.

The portable snapshot contains normalized SI axes and timing and omits third-party vendor settings. Reading an archived external snapshot on a research computer does not require installing its driver. The positive physical label records what the driver and the site reported. Use an independent acceptance record to identify the commissioned device and verify its measurements.

## Control and operation

Protocol `rail-node/1` grants one exclusive lease at a time on selected axes.
It arms those axes before returning the lease. A client either streams position
and speed setpoints with increasing sequence numbers and deadlines, or submits
waypoint tasks. The Python client maintains a heartbeat. Any authenticated user
can stop the node.

On a motion-enabled node:

```sh
rail-node move --connection /path/to/connection.json --by x=0.01 --speed 0.01
rail-node stop --connection /path/to/connection.json
rail-node park --connection /path/to/connection.json
rail-node reset --connection /path/to/connection.json
rvdlab --node /path/to/connection.json
```

`move` also accepts absolute `--to AXIS=VALUE` targets. It releases its lease
on completion; held axes remain enabled. `park` moves enabled held axes to
configured resting positions, then releases their drives. `reset` clears a
node fault; remote reset is enabled by init and can be disabled with
`remote_reset: false`.

RVDLAB Motion Control offers moves, Level platform, Park platform and Reset
fault. Autonomous Rendezvous offers simulation, rail node, and rail node with
Z simulated. A node run starts where the rail stands; use **To start** to move
first. F9 stops the rail on either page; F6 also stops a rendezvous run.
Level platform moves held axes to zero at their parking speeds and keeps them
enabled; Park platform moves them to their configured rest positions and releases them.

## Feedback and bridge behavior

`GET /v1/state?fresh=1` waits for a poll started after the request and returns
its sequence number. The bridge uses encoder positions for both the runtime
position and encoder fields. VRPN data is displayed separately and does not
currently feed the PFCR control loop.

The default bridge leases XYZ. For single-axis or planar rigs, declare a source
for each coordinate. Both **To start** and the controller send targets only
to the node-driven axes. Fixed and simulated coordinates receive no node commands.
The legacy simulated-Z selector takes its initial Z from an existing encoder.
An explicit source layout can start virtual axes from configured coordinates
even when the device omits the corresponding encoders.
[Run the X and XY examples](axis-sources.md).

An explicit layout rejects a moving-axis request below the effective speed
minimum. The legacy PFCR bridge applies a floor of
`max(0.1 * max_speed, min_speed)` to each driven axis. The bridge checks the
final speed and its signed change against the experiment limits. For every
audited step, `bridge_commands.csv` lists requested and dispatched values,
the acknowledgment status and any timing information the node returned.

The line protocol is defined in `include/rvd/bridge.hpp`: `READ`, `SEND`, `HOLD`.
`HOLD` releases the lease. Timestamp age is estimated from the node sample and
half a clock-request round trip; uncertainty adds 16 ms for coarse Windows
clocks. The legacy bridge uses 0.1 s clock uncertainty tolerance, 0.8 s
communication timeout and 0.5 s measurement lateness. Explicit axis layouts
honor values declared in the selected INIs, falling back to these defaults.
The node publishes its permitted periods and polling interval. The bridge
checks the advertised range, watchdog and configured timing budget before
arming. Runtime deadlines still apply to every sample and command.
The bridge acknowledgment means the node completed the command call, not that
the axis reached its target.

## Motion capture

An optional profile `mocap` object selects `driver: "vrpn"`, `host`, optional
`port` (3883) and `local_ip`, and named `trackers` with a sensor index (default 0).
Each tracker can supply `to_rail.matrix` (3x3) and `to_rail.offset` (three values).
The receiver implements VRPN TCP directly, without a compiled VRPN dependency.

State includes raw position, `quaternion_xyzw`, source time, receipt age and
validity, plus mapped rail position when configured. Defaults are 0.25 s for
`max_age_s`, 0.5 s for `max_repeat_s`, and 5 s for `reconnect_after_s`.
Bit-identical poses with advancing source timestamps become invalid after the
repeat threshold; `max_repeat_s: null` disables that check. Use probe's
`--mocap-seconds` option to change the listening interval.

The C++ `Pose` type uses w,x,y,z quaternion order. Its camera, LiDAR,
motion-capture and target-platform interfaces remain abstract; the node's VRPN
receiver and PLC axes are separate implementations.
