# A measured approach on a simulated X or XY stage

Use `rvdlab example python my-controller` to export the Python example from your installed runtime. In that directory, run the XY experiment.

```sh
python run_approach.py
```

The default XY stage moves 12 mm in X and 6 mm in Y. Select the X layout to repeat the approach on a single-axis stage.

```sh
python run_approach.py --layout x
```

Each run creates a simulator node on loopback with a temporary identity. It takes four half-second steps towards the destination and holds for two further steps. At each tick the external controller reads the measured position and sets the next target and direction of travel. The logged endpoint is the final encoder observation following the sixth command. Coordinates and distances use metres.

## Change the controller

Edit `ApproachController.__call__` in `controller.py`. Its argument provides `step`, `acquired_s`, `frame_id`, `position_m` and `period_s`. Return two triples containing the next Hill-frame target in metres and signed velocity in m/s. Return `None` to request an operator-style stop. Each run creates a new controller instance, so the instance can retain an estimator or an integral between samples.

The supplied law moves its reference towards the Hill origin, uses feedback to set the sign of the speed and holds each uncommanded coordinate. For a first change, set `ramp_steps` to 6 in `parameters.json` and rerun the same command. The approach then takes eight ticks including the two holds. The run's `metadata.json` records `controller.VERSION` and SHA-256 hashes of the selected Python source and parameter file.

## Compare motion architectures

The same Python controller and parameter file run on the independent X/XY axes, a coordinated XY simulator, and a two-motor CoreXY simulator. The two latter models require XY. Put results in separate directories for comparison.

```sh
python run_approach.py --architecture independent --output out/independent
python run_approach.py --architecture coordinated --output out/coordinated
python run_approach.py --architecture corexy --output out/corexy
```

When working directly from a matching checkout, invoke the same runner as `python examples/portability/run_approach.py`. The supplied controller uses only the Python standard library and RVDLAB's installed synchronous client, `rvdlab.external_client.run_controller(ready_file, callback)`.

## Read the results

`COMPLETE MAX_STEPS` records that the planned commands finished. The example also scores the motion independently. It prints `PASS` when it observes feedback for each acknowledged command plus a final measurement, the node-controlled axes have approached at least 11 mm, final error is at most 1 mm, and next-tick tracking RMS is at most 2 mm. X-only scoring uses X. XY scoring uses the Euclidean error in the plane. The signed per-axis terminal errors are also saved. All encoder readings in this example come from the simulated device.

By default, `out/approaches/` contains the timestamped experiment directory and an adjacent `.score.json` report. Use `--output PATH` to choose another directory. The scoring script recomputes the tracking and approach metrics directly from the saved record.

```sh
python score_approach.py out/approaches/<experiment-id>
```
