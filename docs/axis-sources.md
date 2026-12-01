# Run a three-dimensional reference on an X or XY stage

The controller exchanges three rail coordinates. An axis-source file specifies how the bridge obtains each coordinate and which targets can reach the node. The node profile separately describes the axes and limits exposed by the device driver.

| Source | Controller feedback | Effect of a command |
| --- | --- | --- |
| `physical` | Node position in metres | Acquire this axis and send its target and speed to the node. A simulator node supplies a simulated device position. |
| `simulated` | Bridge position starting at `initial_m` | Integrate towards the target at the requested speed and stop at the target. |
| `fixed` | Constant `position_m` | Reject the step before issuing a node command if its target differs by more than `tolerance_m` or it requests a nonzero velocity. |

Set each source in **rail coordinates** after the Hill-to-rail mapping. Each experiment must have at least one node-controlled axis. The examples use the simulator node's advertised minimum speed. A physical axis can set a higher limit in `min_speed_m_s`. The default policy rejects nonzero speed requests below that limit.

## Run an editable Python controller

From the environment where RVDLAB is installed, export the matching controller and start a loopback simulator. The exported example includes its node profiles, control law, parameters and scoring script.

```sh
rvdlab example python my-controller
python my-controller/run_approach.py --layout x
python my-controller/run_approach.py --layout xy
python my-controller/run_approach.py --layout xy --architecture coordinated
python my-controller/run_approach.py --layout xy --architecture corexy
```

All four commands run the same `controller.py`. Edit its `ApproachController.__call__` or change `parameters.json` and run again. The experiment records their SHA-256 fingerprints. Each score names the layout's measured axes and reports signed terminal errors and next-tick tracking RMS from the simulated node's encoders. [Python example and scoring guide](../examples/portability/README.md)

## Try a simulated XY node

From a checkout with `rvd-railbench[node]` installed, run the following commands in one terminal. Use a new directory for each node identity.

```sh
rail-node init --directory demo-xy --profile examples/portability/xy-node.json --address localhost --users researcher
rail-node serve --config demo-xy/node.json --allow-motion
```

Open a second terminal in the same checkout. The first command checks a 10 mm waypoint on the simulator's X axis. The second opens the experiment.

```sh
rail-node move --connection demo-xy/access/researcher/connection.json --by x=-0.01 --speed 0.01
rvdlab --config examples/portability/xy.ini --node demo-xy/access/researcher/connection.json
```

In **Autonomous Rendezvous**, choose **rail node**. **To start** sends X and Y to their configured start positions. **Run** starts from the current X and Y encoder readings and initializes simulated Z at −0.02 m. The example requests two PFCR steps. A `LIMIT_REACHED` result with two commands demonstrates that the bridge can run the controller on this axis layout. Docking performance requires a separate experiment.

## Try a simulated X node

Stop the XY simulator or use a second port. These commands use port 8766.

```sh
rail-node init --directory demo-x --profile examples/portability/x-node.json --address localhost --users researcher --port 8766
rail-node serve --config demo-x/node.json --allow-motion
```

In a second terminal, run the X waypoint and open the single-axis experiment.

```sh
rail-node move --connection demo-x/access/researcher/connection.json --by x=-0.01 --speed 0.01
rvdlab --config examples/portability/x.ini --node demo-x/access/researcher/connection.json
```

Choose **rail node**, then **To start** and **Run**. Only X is leased. The bridge supplies Y and Z using the initial values in `x.axes.json`. The node configuration intentionally contains no Y or Z encoder.

## Use an axis-source file

Each example loads the `<name>.axes.json` next to its `<name>.ini`. Use `--axis-sources PATH` to select a file explicitly for the TUI or `rvdlab external`. This example constrains the external controller to a plane.

```json
{
  "axes": {
    "x": {"source": "physical", "min_speed_m_s": 0.001},
    "y": {"source": "physical", "min_speed_m_s": 0.001},
    "z": {"source": "fixed", "position_m": 0, "tolerance_m": 0.00001}
  }
}
```

The external controller must request Z = 0 within the configured tolerance and zero Z velocity after mapping. **To start** applies the same position check before moving any axis. The ordinary **rail node** option without an axis-source file retains XYZ control. In that case the legacy **rail node, z simulated** option initializes Z from an existing node Z reading.

## Check the dispatched commands

Ordinary PFCR runs without an axis-source file retain the original speed floor. The bridge raises each dispatched speed magnitude to at least the larger of the node's minimum and 10% of its maximum speed. With a source file, the default floor is the node's minimum. Commands requesting a nonzero speed below the effective floor are rejected. External control also rejects such requests.

The node protocol requires a positive speed even while holding a position. A zero-speed request on the explicit-source or external path can represent a quantized hold when the previous target and the new target are each within one quarter of the encoder resolution of the measured position. The bridge then sends the node's minimum speed with the hold target. Compare `requested_velocity_*` and `sent_speed_*` in `bridge_commands.csv`. An acknowledged row means the node finished its backend command call. Use subsequent encoder observations to check the motion and arrival.

## Score an approach from the CSVs

For each simulator example, set **steps** to **4**, run the approach, and locate its directory in the experiment history. Pass that directory to the standard-library scorer.

```sh
python examples/portability/score_approach.py PATH/TO/EXPERIMENT
```

The scorer selects the node-controlled axes from `rail_node.json` and uses the matching `enc_x` or `enc_x`, `enc_y` columns. It joins fresh trajectory rows to raw `sensors.csv` samples by `frame_id` and uses `t_encoder` for elapsed time. A duplicate, absent or nonfinite sample prevents a score. A simulated node reports simulated evidence even for the axes it controls.

The provenance labels follow the node's reported backend. A Modbus driver can also connect to a PLC emulator. Record the commissioned device identity and independent measurements when reporting a physical run.

| Result | Interpretation |
| --- | --- |
| `net_approach_m` | Initial minus last observed distance to the configured rail docking target, using only the selected axes. Positive values indicate closing over the sampled interval. |
| `distance_integral_m_s` | Trapezoidal integral of that distance over encoder time, in m·s. For comparisons use the same axes, docking target, start and observation duration. |
| `next_tick_tracking_rms_m` | Root mean square of the selected-axis error between each acknowledged tick's rail reference and the encoder sample at the next control tick. `tracking_pairs` counts the comparisons. |

The two-step smoke run may show two acknowledgments and zero net approach. Its final moving reference can be issued after the last encoder sample. The four-step run captures subsequent motion. Both templates stop at the step limit and report `LIMIT_REACHED`. For a scientific terminal result on a real rig, define tolerances and the terminal observation window before the run, evaluate independent position and velocity measurements, and report missing dimensions, coverage and interrupted attempts. An X-only test supplies X evidence. An XY test can also supply lateral error in its plane.
