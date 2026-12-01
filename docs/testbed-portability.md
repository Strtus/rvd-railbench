# Bring a motion stage to RVDLAB

Given the same approach reference, where did your stage actually go, when did it get there, and what stopped the run? RVDLAB lets you keep a controller and its scoring method while changing the device interface. Choose that interface by how the rig accepts commands, measures motion and stops.

## Choose the device interface

| Rig | What the node must do | Available evidence |
|---|---|---|
| Independent X or XY axes | Give each moving axis its own target and speed. An X-only stage needs only an X encoder. | Independent X and XY simulator runs. |
| XY stage accepting a coordinated point | Submit one group target. Specify how a partial update affects the other axis and how to stop the group. | Coordinated XY simulator with common arrival and retained targets for omitted axes. |
| Mechanically coupled CoreXY | Transform X/Y to A = X + Y and B = X − Y. Check both motors’ travel, velocity and acceleration. Reconstruct X/Y from both motor measurements. | CoreXY simulator with A/B limits and simultaneous motor stop. |
| Modbus TCP rail with pulse or servo drives | Match the register map, encoder scale, readiness and drive-specific stop, hold or park feedback. | Physical XY motion on one XYZ rig. Independent optical tracking gave 6.73 mm RMS to the path and 108.92 mm RMS against its timing in the [500 mm experiment](../examples/measured-approach/README.md). |

The [external controller](external-control.md#step-exchange) receives a 3D Hill-frame position in metres and returns Hill-frame position and signed velocity references. After the Hill-to-rail mapping, the [axis-source file](axis-sources.md) assigns each rail coordinate to the node, a bridge simulation or a fixed value. A node-controlled axis can have simulated feedback. Check its recorded source before reporting a measurement.

Compare the node profiles for [independent](../examples/portability/xy-node.json), [coordinated](../examples/portability/xy-coordinated-node.json) and [CoreXY](../examples/portability/xy-corexy-node.json) devices. For another protocol or command model, register a matching node driver’s `DriverSpec` in the `rvd_railnode.drivers` entry-point group.

The [stage comparison test](../node/tests/test_architecture_contrast.py) sends the same XY target of (120, 90) mm to two nodes. Both admit up to 500 mm on each Cartesian axis. The coordinated stage reaches the target on both axes together. With 200 mm of positive travel on motor A, CoreXY rejects the move because A would need 210 mm. Two subsequent samples confirm that both motors stayed at their start positions.

**What the two group simulators measure.** Each synchronized cubic segment starts and ends at rest and respects its configured speed and acceleration limits within that segment. A new target during motion starts another segment at the current position with zero initial velocity. A stop freezes the group immediately. Velocity can therefore jump at either transition. Measure braking distance and transient acceleration on the real rig.

Both simulators return continuous ideal positions. The advertised axis `resolution` informs minimum-speed and tolerance checks while the reported positions retain sub-count values. Node status `hardware_connected` reports backend availability. Both backends report `driver_evidence` as `simulated`. Use the per-axis provenance to identify each observation’s source.

## Run the same controller on different stages

Download the repository revision containing this guide. In a Python 3.10+ virtual environment, install the combined package from its root with `python -m pip install ".[node]"` (see [build requirements](development.md#build-from-source)). For a release that includes the Python example, install its wheel with the `node` extra instead. Check that `rvdlab example --help` lists `python`. The following commands start local simulator nodes.

```sh
rvdlab --check
rvdlab example python my-controller
python my-controller/run_approach.py --layout x  --architecture independent --output out/x
python my-controller/run_approach.py --layout xy --architecture independent --output out/xy
python my-controller/run_approach.py --layout xy --architecture coordinated --output out/coordinated
python my-controller/run_approach.py --layout xy --architecture corexy --output out/corexy
```

With the supplied parameters, expect six acknowledged commands and seven sampled positions. Inspect `out/xy/<run-id>.score.json` beside the run directory for per-axis final error, next-tick tracking RMS and evidence source. Compare the three XY scores. The X score covers only X. Edit `my-controller/controller.py` and `my-controller/parameters.json` to try a different controller. The launcher uses [the Python step exchange](../tui/rvdlab/external_client.py) for each model.

## Commission a laboratory rig

1. **Describe the device.** Supply the drive model, firmware, protocol, axis groups, travel and speed limits, encoder units and zero, feedback cadence and timestamps. Document stop confirmation, powered holding and response to communication loss. For a coupled stage add its motor transform and measured directions.
2. **Start read-only.** Run `rail-node probe --profile lab-profile.json` before starting the node. For an active node use `rail-node status --config lab-node/node.json --diagnostics`. Check device identity, stationary position and interlock state. See [node setup and driver integration](hardware-integration.md).
3. **Check motion and stops.** Configure the Hill mapping, axis sources and device bounds. Exercise valid and unreachable points, stale feedback and stop behavior in simulation. On the actual device, record a supervised low-speed move from a known pose, measure time and distance to rest, and confirm any powered hold.
4. **Save the evidence.** Keep the run directory and its score. For physical validation, add the calibrated measurement point, sensor clock relationship and independent measurements. A command acknowledgment establishes that the backend call returned. Use subsequent feedback to establish arrival. Below, replace `RUN_DIR` with the recorded experiment directory.

```sh
rvdlab verify RUN_DIR --controller-file my-controller/controller.py --parameters-file my-controller/parameters.json
```

| Observation | First check |
|---|---|
| A fixed coordinate rejects the first step | Inspect the reference after Hill-to-rail mapping. The fixed coordinate needs the configured position within tolerance and zero requested velocity. |
| An XY point is rejected on CoreXY | Transform the target into A/B, then check both motor travels and the requested segment timing. |
| An acknowledged coordinated command produces unexpected motion | Compare the complete group target and subsequent timestamped feedback. Check the other axis's retained target and group stop semantics. |
| A stop cannot be confirmed | Inspect the latched fault and drive feedback locally. Confirm rest and the holding state before fault reset and reacquisition. |
| A score is missing, or verification fails | Read the reported file or sample error. Keep the original directory intact; inspect the manifest, feedback freshness, frame IDs and controller/parameter digests. |
