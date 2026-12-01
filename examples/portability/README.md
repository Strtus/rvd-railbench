# A measured approach on a simulated X or XY stage

Install the matching runtime from this checkout with `python -m pip install ".[node]"`, then run the XY experiment.

```sh
python examples/portability/run_approach.py
```

The default XY stage moves 12 mm in X and 6 mm in Y. Select the X layout to repeat the approach on a single-axis stage.

```sh
python examples/portability/run_approach.py --layout x
```

Each run creates a simulator node on loopback with a temporary identity. It takes four half-second steps towards the destination and holds for two further steps. At each tick the external controller reads the measured position and sets the next target and direction of travel. The logged endpoint is the final encoder observation following the sixth command. Coordinates and distances use metres.

`COMPLETE MAX_STEPS` records that the planned six commands finished. The example also scores the motion independently. It prints `PASS` when it observes all seven positions and six acknowledged commands on the requested axis layout, the node-controlled axes have approached at least 11 mm, final error is at most 1 mm, and next-tick tracking RMS is at most 2 mm. X-only scoring uses X. XY scoring uses the Euclidean error in the plane. The signed per-axis terminal errors are also saved. All encoder readings in this example come from the simulated device.

By default, `out/approaches/` contains the timestamped experiment directory and an adjacent `.score.json` report. Use `--output PATH` to choose another directory. The scoring script recomputes the tracking and approach metrics directly from the saved record.

```sh
python examples/portability/score_approach.py out/approaches/<experiment-id>
```
