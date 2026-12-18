

https://github.com/user-attachments/assets/78a03067-83ca-4c72-aa84-37bfebc03a6e

# ESP-Drone fixed-wing SIL

The Three.js viewer replays flights from the C/C++ six-degree-of-freedom simulator.
Python runs the selected scenario locally, then sends a single JSON recording to the
browser. The simulation runs at 1 kHz and the viewer interpolates 50 Hz telemetry
using the recorded timestamps. Playback speed has no effect on the controller.

## Run on Windows

Use Python 3.10 or later with NumPy, MinGW-w64 GCC and G++, CMake 3.16 or later,
Ninja, and a WebGL 2 browser. Put the MinGW tools on PATH. The launcher can find
CMake and Ninja from Visual Studio Build Tools through vswhere.

From the repository root, run

```powershell
python -B python/run_viewer.py
```

Open [the viewer](http://127.0.0.1:8765/). Keep the terminal open and use Ctrl+C
to stop it. Add `--port 8766` to choose another port. The launcher builds into
`build-viewer` so it leaves the existing CMake cache in `build` alone.
If NumPy is missing, install it with `python -m pip install "numpy>=1.24"`.
The bundled [Three.js r172 and OrbitControls](python/esp_drone_sil/web/vendor/three/LICENSE)
are served locally. No npm installation is needed.

## Takeoff, cruise and landing

Open [Runway flight](http://127.0.0.1:8765/?flight=runway), then choose **Flight setup**.
The flight starts from rest on a straight strip aligned with the selected heading.

| Phase | Editable settings | Default profile |
| --- | --- | --- |
| Takeoff | Rotation speed, ground throttle, climb speed and climb angle | Rotate at 13 m/s with 80% throttle, climb at 16 m/s and 8° |
| Cruise | Speed, height above the runway and duration | 16 m/s at 24 m for 10 s |
| Landing | Approach speed, positive descent angle, flare height, flare pitch and braking | 14 m/s at 3° down, flare at 1.5 m to 3° pitch, brake at 2.5 m/s² |

**Calculate trim** checks three steady operating points using the native force
and moment model. Each point must maintain its expected path with fixed controls
for two seconds. Climb and approach angles describe the velocity vector.
Pitch includes angle of attack. **Redesign PID** uses the cruise point.

**Apply & fly** runs the entire sequence without resetting position or velocity.
Use **Phase** to pause at rotation, climb, cruise, approach, flare or rollout.
The altitude plot marks each transition. The phase supervisor uses simulated
height and airspeed at 50 Hz. The selected feedback source drives the native
stabilizer. The cruise height correction uses true altitude and vertical speed.
The flare commands idle throttle and the selected nose attitude.

Ground motion uses a flat rigid contact constraint, rolling resistance and a
constant braking deceleration. The displayed runway scales to the recorded
distance. It does not check whether a real runway is long enough. The replay
stops on unexpected ground contact before approach. The simulation has a
240-second limit for this scenario.

## Flight setup

Open **Flight setup** in the top bar. Playback pauses while you work.

1. Set airspeed, altitude and heading. Edit mass, wing geometry, inertia,
   propulsion, aerodynamic coefficients, air density or servo lag. Use the
   arrow keys for small adjustments. The model treats area, span and chord
   as independent inputs. Air density stays at the entered value.
2. Select **Calculate trim**. The C plant balances pitch moment with elevator,
   solves body Z force with the nonlinear flight model, then solves thrust
   for zero body X force. The viewer reports pitch, angle of attack, elevator,
   throttle, dynamic pressure and wing loading. It checks two seconds of flight
   with fixed actuators and rejects saturated or infeasible trim conditions.
3. Edit the proportional, integral and derivative gains directly, or select
   **Redesign PID**. Choose a target time constant in seconds for the reference
   response. Smaller values request faster tracking. Inspect the before and
   after curves for roll, pitch change and airspeed change. Changed gains
   are highlighted. **Undo redesign** restores the preceding gain table.
4. Choose **Apply & fly** to verify trim and start a fresh run. The mission
   rotates with heading and uses the selected airspeed and initial altitude
   plus the original waypoint height offsets. Settings carry across scenarios
   and feedback changes until you reload the page. Closing the dialog discards
   draft changes. **Reset defaults** resets the draft.

The redesign uses a six-second ground-truth stabilization test with a 15°
bank command, a 2° pitch increase and a 1 m/s airspeed increase. Each of six
loops tries gain multipliers of 0.7 and 1.35 and the native defaults in turn.
It keeps changes that lower the combined score for normalized tracking errors,
sideslip and changes in control commands. The altitude PID remains editable
separately because waypoint guidance is inactive during this test. Improvement
on this step does not establish stability in other flight conditions or with
Kalman feedback. Check the full flight after tuning.

## Explore a flight

- **Waypoint circuit** defaults to 100 m and 16 m/s, visits four targets and
  enters a loiter around the last one. Try seeking to 12.5 s for the first turn.
- **Climbing turn** commands 20° of bank for 30 seconds. Pitch is 5° or
  3° above trim, whichever is higher.
- **Level flight** holds the initial trim for 20 seconds.
- **Chase** follows the heading. **Orbit** lets you drag and zoom.
  **Overview** looks north-up and enlarges the aircraft for visibility.
- Use the timeline to pause and seek. Play resumes from the selected time.
  Changing the flight or feedback source runs a new simulation.

The **Feedback** selector chooses which state drives the controller. Ground truth
is the viewer default. The native Kalman stabilization test currently fails and
Kalman feedback can lead to ground contact on the circuit. The viewer reports
ground contact when the recorded altitude reaches zero. The native engine
continues integrating with its ground clamp enabled.

The aircraft and readouts always show the simulated true state. The cyan line
shows the flown path. **Kalman track** overlays estimated positions in amber
without changing the controller. The viewer maps north, east, down to Three.js
coordinates (east, up, negative north). The terrain is illustrative. Altitude
is relative to the simulator origin. The control surfaces show actuator commands.

## Development

For an existing build, launch the server directly from PowerShell.

```powershell
$env:PYTHONPATH = "python"
python -B -m esp_drone_sil.viewer
```

Use `--lib` or `ESP_DRONE_SIL_LIB` to select a library explicitly. Source-tree
discovery checks `build-viewer/bin`, `build/bin` and `build` in order.
The local server binds to 127.0.0.1. Try [a sample flight](http://127.0.0.1:8765/api/waypoint/truth)
to inspect the JSON. Flight names are `runway`, `waypoint`, `stabilize` and `trim`.
Feedback names are `truth` and `kalman`.
Use `GET /api/design` to retrieve field ranges and default values. Send a
JSON object containing any subset of the default keys to `POST /api/trim`,
`POST /api/redesign` or `POST /api/waypoint/truth` (or another flight URL).
Omitted inputs use native defaults on each request. Responses to invalid
settings include an `error` message.
For the runway profile, use `POST /api/runway-trim`, `POST /api/runway-redesign`
and `POST /api/runway/truth` or `POST /api/runway/kalman`.

Run the viewer tests after building. The interpolation tests use Node.js 24.

```powershell
$env:PYTHONPATH = "python"
python -B -m unittest discover -s tests/python -v
node --test tests/replay.test.mjs
```

Run the separate native verification suite with `ctest --test-dir build-viewer --output-on-failure`
when CTest is on PATH.
