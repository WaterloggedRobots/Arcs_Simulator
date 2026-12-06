# AUBO ARCS Simulator, C# edition

A C# (.NET 8) rewrite of the sandbox, ported from branch `is7-cursor-accel-fixes`
(iS7 model, per-model joint limits). It runs as a Windows desktop app; the page
is the same `index.html` as the Python app, so the design is unchanged. OpenCV
camera scripts and gimbal drivers stay Python and run in child processes.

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

The app needs the WebView2 runtime (part of Windows 10/11 with Edge). Without
it the app opens the page in the default browser instead.

## Run

- `dist\ArcsSimulator\ArcsSimulator.exe`: desktop app (server in-process on a
  free local port, page in a WebView2 window, native Open / Save dialogs).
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
| `src/ArcsSim.App` | WinForms + WebView2 window (`ArcsSimulator.exe`) hosting the server. |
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
linear, dense IK, CineRobo import, Mirror, Auto level, Preview upload; saved
path GIF previews; Sony live view; FBX import; game controller; the Steam Deck
edition. The page shows these controls but the server answers "not ported".

## Testing

Built and checked on Linux (the Windows app cross-built with
`EnableWindowsTargeting`): waypoints, bake, Simulate, upload / run against a
fake ARCS controller, page and 3D view in headless Chromium. Not yet run on
Windows hardware.
