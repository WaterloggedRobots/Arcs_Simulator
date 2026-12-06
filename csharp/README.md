# AUBO ARCS Simulator, C# edition

A C# (.NET 8) rewrite of the sandbox, ported from branch `is7-cursor-accel-fixes`
(iS7 model, per-model joint limits). On branch `c-sharp-avalonia` it runs as a
native Windows desktop app: the panels are Avalonia UI laid out like the
original page (menus, hierarchy, sidebar, Object Properties, timeline, speed
graph), and the 3D view is drawn with OpenGL through Silk.NET (ANGLE on
Windows). No browser or WebView2 is involved. OpenCV camera scripts and gimbal
drivers stay Python and run in child processes.

This is a first phase: the core workflow (waypoints, bake, Simulate, upload
and run on the arm, scene objects, cameras, files) is ported. See
"Not ported yet" below.

## Build (Windows, one click)

Double-click `csharp\build.bat`. It:

1. checks for the .NET 8 SDK (installs it with `winget` if missing),
2. builds the solution in Release,
3. publishes the app self-contained to `csharp\dist\ArcsSimulator\`
   (`ArcsSimulator.exe`, no .NET install needed on the target PC),
4. optionally makes `.venv-py` at the repo root with the Python packages for
   camera scripts (`csharp\python\requirements.txt`).

`build.bat --no-pause` skips the final pause (for scripts / CI).

The app needs nothing else installed: Avalonia, Skia and ANGLE (OpenGL ES on
Direct3D) ship in the publish folder.

## Run

- `dist\ArcsSimulator\ArcsSimulator.exe`: desktop app. The core runs
  in-process: the window calls the same handlers as the `/api/...` routes
  directly (`Routes.Call`), no HTTP. Options: `--web` also starts the web server
  on a free port (View > Open web page shows the old page), `--trace` prints
  Avalonia warnings to the console.
- `ArcsSim.Server.exe [--port=5000]`: headless server; open
  http://127.0.0.1:5000 in a browser.
- From source: `dotnet run --project src/ArcsSim.Server`.

Files: `user_files/` and `backend/state/` of the repo are used when the app
runs inside the repo (it walks up from the exe to find them); otherwise they
sit next to the exe. `ARCS_USER_DIR`, `ARCS_STATE_DIR`, `ARCS_REPO_DIR`,
`ARCS_ROBOT_DIR`, `ARCS_PYTHON_DIR` and `ARCS_PYTHON` (python.exe) override
the defaults. Settings and `.arcspath` files are the same format as the Python
app's, so both can open each other's work.

## Layout

| Project | What it is |
|---|---|
| `src/ArcsSim.Core` | Everything except the web layer: maths, URDF + FK / IK (`Robot/Kinematics.cs`), the ARCS RPC client (`Robot/ArcsRpcClient.cs`, `RobotArcs.cs`; talks the controller's JSON-RPC wire protocol directly, no `pyaubo_sdk`), path bake / timing (`Runtime/Sim.Bake.cs`), Simulate and real runs (`Sim.Play.cs`), scene objects, cameras, files, gimbals, the Python host (`Python/PyHost.cs`). |
| `src/ArcsSim.Server` | ASP.NET Core minimal API with the same `/api/...` routes as `webui.py` (`Routes.cs`), the threads (`ServerHost.cs`), and `wwwroot/` (the page, i18n, and the three.js 3D view `viewer.html` / `viewer.js` that replaces Viser). Routes not ported answer `{ok: false, not_ported: true}`. |
| `src/ArcsSim.Desktop` | Avalonia window (`ArcsSimulator.exe`): `MainWindow*.cs` (layout, hierarchy, sidebar, properties, menus / actions), `Controls/` (timeline, speed graph, view cube), `Viewer/` (OpenGL viewport, orbit camera, gizmo, scene builder from `Sim.SceneFrame()`, Collada / STL loaders), `Dialogs/` (confirm / prompt, Preferences, Console). The WinForms + WebView2 `ArcsSim.App` of branch `C-Sharp` is gone here. |
| `python/` | `script_host.py` (runs one camera script or gimbal driver per process), `webcam_proc.py`, `aubo_login_blob.py`, `requirements.txt`. |

## Threads (same shape as the Python app)

| Thread | Python | C# |
|---|---|---|
| Global lock | `arms.LOCK` | `Sim.Lock`: every request and the viewer loop take it |
| Viewer loop (~60 Hz) | `robot_sim_run` | `viewer`: Simulate clock, real-run tick, bake requests, cameras, pushes the scene to the 3D view over `/ws/scene` |
| Real arm | RPC reads in the runtime | `real-arm`: connect, read joints ~25 Hz, hold moves |
| Path upload | upload thread | `path-upload`: resample, `pathBufferAppend`, wait valid |
| Gimbal (10 Hz) | `gimbal` | `gimbal`: all gimbal I/O, requests queued |
| Autosave | `_autosave_loop` | `autosave`: every 60 s and ~2 s after an edit |
| UI | Flask requests from the page | Avalonia UI thread; every backend call runs on a worker (`Backend.Call` -> `Routes.Call` under `Sim.Lock`) so a bake never freezes the window. Status polled every 250 ms, clock every 50 ms; the 3D scene is rebuilt from `Sim.SceneFrame()` when `Sim.Version` changes (16 ms pump, `Monitor.TryEnter`), gizmo drags go through one coalescing worker to `Sim.ViewerInput` |
| Camera scripts / webcams / gimbal drivers | threads / processes | one Python process each (`script_host.py`, `webcam_proc.py`), read by a C# thread per process |

Python bridge: commands go to the process as JSON lines on stdin; replies come
back on stdout as a type byte + 4-byte big-endian length + body (`F` JPEG frame,
`T` targets JSON, `R` reply, `L` log, `E` error). Camera scripts keep their
existing API (`get_frame`, `set_target`, `set_box`, `primary_target`,
`targets`, `close`); gimbal drivers keep theirs (`connect`, `get_angles`,
`move_to`, `track_*`, `close`).

## Robot connection

The ARCS RPC wire format was decoded from `pyaubo_sdk` 0.24.1: a frame is
`SOF` + `0x01` + uint32 BE length + body; the body is JSON-RPC 2.0 with named
params (`rob1.MotionControl.moveJoint`, ...). Login sends the password as an
encoded blob; the blob for the default password `123456` is built in, other
passwords are encoded once through `python/aubo_login_blob.py` (needs
`pyaubo-sdk` in the Python used). Checked against a fake controller only
(connect, read, path-buffer upload and run), not yet on a real arm.

## Not ported yet

Multiple arms; Look At (cursor and waypoints) and Live aim / streaming
(`live_aim`, `stream_run`); Real Time Motion tuning; colliders; the Animate
component; gimbal frames, run drive, model files, Look At and calibration
(reading and plain moves work); keyframe Smooth, transitions other than
linear, dense IK, CineRobo import, Preview upload; saved
path GIF previews; Sony live view; FBX import; game controller; the Steam Deck
edition. The page shows these controls but the server answers "not ported".

Native window, not yet: camera panes with the live image, Path Window,
gimbal frame editing on the timeline, Look At panel, Real Time Motion and
Controller / Language preferences, clip bars and saved-path hover previews,
the measure tool's drag. The rest of the window matches the page.

Native window controls: left drag orbits the 3D view, right / middle drag pans,
the wheel zooms. Over the timeline the wheel scrolls sideways and Alt+wheel
zooms; the bar under the lanes scrolls too. The bars above the timeline and the
speed graph resize the panel below them. Timeline Mirror (⇋ in the timeline
header) appends the path, or the selected keyframes, played back from the
playhead (`/api/mirror_path`; the copies bake again rather than carrying
mirrored frames).

The ⟳ button right of Move is Auto level (hold, like Move): `/api/level_ee` ->
`Sim.LevelRealArm` turns the real arm's tool straight down with J4 and J5 only
(Gauss-Newton on the app's FK, the controller's TCP offset from `getTcpPose`),
J1-J3 and J6 as read; refused past 120 deg of wrist turn. Checked against a
small fake controller (moveJoint changes J4 / J5 only, release stops).

The 3D view's gizmo shows move arrows and rotate rings together (W / E only
favour one where they overlap). A selected waypoint shows its Bézier handles
and the far handles of its two spans; handles that sat on their waypoints
(keys added at one pose) unfold to thirds once the waypoints move apart.
Imported STL meshes are centred and, past 2 m across (mm CAD), scaled to
0.25 m, as in the Python app.

Numbers built in-process are `JsonValue<int>` / `<float>`, which `(double)node`
rejects: read them with `Sim.Num` (the window read every waypoint index as 0).

Avalonia colours with alpha are `#AARRGGBB` (not CSS `#RRGGBBAA`).

## Testing

Built and checked on Linux (the Windows app cross-built with
`EnableWindowsTargeting`): waypoints, bake, Simulate, upload / run against a
fake ARCS controller, page and 3D view in headless Chromium. Not yet run on
Windows hardware.

Native window on Linux: run under `Xvfb :99` with Mesa (`DISPLAY=:99 dotnet
bin/Release/net8.0/ArcsSimulator.dll`), drive it with `xdotool`, screenshot
with `import -window root`. Avalonia refuses llvmpipe by default; the app sets
`GlxRendererBlacklist` empty so software GL works. `dotnet publish -r win-x64`
cross-builds from Linux (ANGLE `av_libglesv2.dll` included).
