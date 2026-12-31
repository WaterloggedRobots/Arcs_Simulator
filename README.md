# AUBO ARCS Simulator (C#)

Path planning, baking and running for AUBO i-series arms (ARCS controllers).
This branch (`c-sharp-avalonia`) is the C# (.NET 8) edition only; the Python
app lives on the other branches. It was ported from `is7-cursor-accel-fixes`
(iS7 model, per-model joint limits) and runs as a
native Windows desktop app: the panels are Avalonia UI laid out like the
original page (menus, hierarchy, sidebar, Object Properties, timeline, speed
graph), and the 3D view is drawn with OpenGL through Silk.NET (ANGLE on
Windows). No browser or WebView2 is involved. OpenCV camera scripts and gimbal
drivers stay Python and run in child processes.

This is a first phase: the core workflow (waypoints, bake, Simulate, upload
and run on the arm, scene objects, cameras, files) is ported. See
"Not ported yet" below.

## Build (Windows, one click)

Double-click `build.bat` in the repo root. It makes `dist\ArcsSimulator\`, a
folder that runs on its own; copy it anywhere (another PC, a USB stick):

```
ArcsSimulator\
  ArcsSimulator.exe     the app: one file with .NET, Avalonia, Skia and ANGLE inside
  backend\              python\ (helpers run as child processes), robot\ (URDF + meshes),
                        native\ (SDL2.dll game controller, Assimp64.dll mesh import),
                        wwwroot\ (web page for --web), state\ (autosave, made at run time)
  user_files\           settings.json, paths\, exports\, recordings\, imported_meshes\, cam_scripts\,
                        gimbal_scripts\, gimbal_models\
  build\python\         a private Python 3.12 (embeddable) with the packages scripts need
  build\voice\          the speech model for voice control (offline, 230 MB)
```

Steps: checks for the .NET 8 SDK (installs it with `winget` if missing),
publishes the app as a single self-contained exe, replaces `backend\` (except
`state\`), copies `user_files\` from the repo **only for files the dist folder
doesn't have yet** (your paths and settings in dist are never overwritten),
except the camera scripts in `user_files\cam_scripts`, which are updated when
the repo's copy is newer (scripts of your own there stay). The first time it
downloads embeddable Python into `build\python`; every build then brings
its packages up to date: `backend\python\requirements.txt` (numpy,
opencv-python 4.10 to 4.x, python-can, pygrabber), `pyorbbecsdk2` (Orbbec depth
cameras; optional) and `pyaubo-sdk` (only for robot passwords other than the
default). No pip or copying by hand after a build. Delete `build\python` to
reinstall it.

Last, it downloads the speech model for voice control once (163 MB) into
`build\voice`; delete that folder to fetch it again.

`build.bat --no-pause` skips the final pause; `--no-python` skips the Python
step, `--no-voice` the speech model.

## Version number

The PC program and the phone app share one number, kept in the file `VERSION`. The window shows it in the corner of the speed
graph, the phone under Settings, About, next to the PC's. `python version.py BRANCH` raises it before a push to that branch
(it needs what [the phone app's build](phone-app/README.md#building-it) needs, because it makes the APK again):

- each push: +0.0.1
- each new branch: +0.1, and the last number starts at 0 again (0.21.0)

The numbers don't have to match for the two to work together: the PC lets any version of the app in, and an app older than the
PC program only lacks what changed in the app itself, as its pages come from the PC. App 1.0 and 1.1 are from before the shared
number and older than 0.20.2, which installs over them.

## Run

- `dist\ArcsSimulator\ArcsSimulator.exe`. The core runs in-process: the window
  calls the same handlers as the `/api/...` routes directly (`Routes.Call`), no
  HTTP. Options: `--web` also starts the web server on a free port from 5000
  (View > Open web page shows the old page), `--trace` prints Avalonia warnings
  to the console.
- From source: `dotnet run --project src/ArcsSim.Desktop -c Release` (the repo
  root has the same `backend/` + `user_files/` layout, so it finds everything;
  Python comes from `.venv-py` at the root or PATH).

Paths (`src/ArcsSim.Core/AppPaths.cs`): the app folder is the first folder,
from the exe upwards, holding both `backend/` and `user_files/`.
`ARCS_ROOT_DIR`, `ARCS_USER_DIR`, `ARCS_STATE_DIR`, `ARCS_ROBOT_DIR`,
`ARCS_PYTHON_DIR`, `ARCS_PYTHON` (python.exe) and `ARCS_VOICE_DIR` (speech
model) override them. Python is
`build/python/python.exe` of the app folder, else `.venv-py`, else PATH.
Settings and `.arcspath` files are the same format as the Python app's, so both
open each other's work.

## Layout

| Project | What it is |
|---|---|
| `src/ArcsSim.Core` | Everything except the web layer: maths, URDF + FK / IK (`Robot/Kinematics.cs`), the ARCS RPC client (`Robot/ArcsRpcClient.cs`, `RobotArcs.cs`; talks the controller's JSON-RPC wire protocol directly, no `pyaubo_sdk`), path bake / timing (`Runtime/Sim.Bake.cs`), Simulate and real runs (`Sim.Play.cs`), scene objects, cameras, files, gimbals, the Python host (`Python/PyHost.cs`). |
| `src/ArcsSim.Server` | ASP.NET Core minimal API with the same `/api/...` routes as the Python `webui.py` (`Routes.cs`) and the threads (`ServerHost.cs`). Routes not ported answer `{ok: false, not_ported: true}`. |
| `src/ArcsSim.Desktop` | Avalonia window (`ArcsSimulator.exe`): `MainWindow*.cs` (layout, hierarchy, sidebar, properties, menus / actions; `MainWindow.Sets.cs`: duplicate panels, each kind's further copies are built by another `MainWindow` that never opens), `Controls/` (timeline, speed graph, view cube), `Viewer/` (OpenGL viewport, orbit camera, gizmo, scene builder from `Sim.SceneFrame()`, Collada / STL / Assimp loaders), `Dialogs/` (confirm / prompt, Preferences, Console). The WinForms + WebView2 `ArcsSim.App` of branch `C-Sharp` is gone here. |
| `backend/python/` | `script_host.py` (runs one camera script or gimbal driver per process), `webcam_proc.py`, `func_host.py` and `run_script.py` (program mode scripts), `program_runtime.py` (the top of an exported program), `aubo_login_blob.py`, `requirements.txt`. |
| `backend/robot/` | AUBO's description package (`aubo_description/urdf`, `meshes`): i5 and iS7. |
| `backend/wwwroot/` | The web page (`index.html`, i18n, the three.js view `viewer.html` / `viewer.js`), served only with `--web`; the phone's pages `phone.html` and `app.html`. |
| `phone-app/` | The Android app: the APK, its sources and build scripts. |
| `user_files/` | Default user data shipped into dist (gimbal model, RS 4 driver, camera script notes) plus the owner's saved paths. |
| `docs/` | Reference material and example camera / gimbal scripts. |

## Threads (same shape as the Python app)

| Thread | Python | C# |
|---|---|---|
| Global lock | `arms.LOCK` | `Sim.Lock`: every request and the viewer loop take it |
| Viewer loop (~60 Hz) | `robot_sim_run` | `viewer`: Simulate clock, real-run tick, bake requests, cameras, pushes the scene to the 3D view over `/ws/scene` |
| Real arm | RPC reads in the runtime | `real-arm`: connect, read joints ~25 Hz, hold moves |
| Path upload | upload thread | `path-upload`: resample, `pathBufferAppend`, wait valid |
| Block program | - | `program`: runs program mode's blocks, one move at a time; `program-stop` sends a stop |
| Gimbal (10 Hz) | `gimbal` | `gimbal`: all gimbal I/O, requests queued |
| Voice | - | `voice`: loads the speech model and turns recordings into text without holding `Sim.Lock`, then does the command (moves run on `program`); `microphone`: reads the PC's microphone while listening |
| Autosave | `_autosave_loop` | `autosave`: every 60 s and ~2 s after an edit |
| UI | Flask requests from the page | Avalonia UI thread; every backend call runs on a worker (`Backend.Call` -> `Routes.Call` under `Sim.Lock`) so a bake never freezes the window. Status polled every 250 ms, clock every 50 ms; the 3D scene is rebuilt from `Sim.SceneFrame()` when `Sim.Version` changes (16 ms pump, `Monitor.TryEnter`), gizmo drags go through one coalescing worker to `Sim.ViewerInput` |
| Camera scripts / webcams / gimbal drivers | threads / processes | one Python process each (`script_host.py`, `webcam_proc.py`), read by a C# thread per process |

Python bridge: commands go to the process as JSON lines on stdin; replies come
back on stdout as a type byte + 4-byte big-endian length + body (`F` JPEG frame,
`T` targets JSON, `I` input fields, `A` asked inputs, `R` reply, `L` log, `E` error). Camera scripts keep their
existing API (`get_frame`, `set_target`, `set_box`, `primary_target`,
`targets`, `close`); gimbal drivers keep theirs (`connect`, `get_angles`,
`move_to`, `track_*`, `close`).

## Voice Control

Move Control has Voice Control under Move Robot to Pose, and Phone Control under that
(`MainWindow.Voice.cs`): the record button,
the command box and an Enter button (the ↵ symbol). Click the red dot, speak, click again; or
hold it while you speak. The key or controller button for "Voice Control: talk"
(Preferences > Keymapping, none by default) works as holding does. English,
Mandarin and Cantonese all work without switching.

- What was said appears in the box and is done 1 second later, or 2 seconds if it
  moves the real arm. The box fills up meanwhile, blue for the sim arm and orange
  for the real one; what the words were taken for is beside the label, and the
  line under the box says which arm and how many seconds are left. Enter, the key
  wherever the keyboard is (but in another text box), does it at once. Editing
  the text, clicking into it or Esc holds it back; Enter then does what the box says.
- A command can also be typed; Enter, the key or the button, does it at once, but
  on the real arm it counts down like a spoken one.
- From the start of a recording until its command is done, the Enter button is a
  red Cancel: it drops the recording or takes the command back.
- For 3 seconds the box is green with a tick once it is done, or grey when it was cancelled.
- A bubble at the top tells when it is done. What isn't understood shows an error bubble and stays in the box to be put right.
- A command whose row has "Ask first" ticked waits up to 15 s for Confirm or
  Cancel in a card above the row, or by saying so ("confirm", "确认", "確認"),
  on either arm.
- Speak once the box says "Listening…": some microphones take a moment to open.
- Moves go to the arm the Jog Mode switch is on. "Use real arm" / "use sim arm"
  flips that same switch, from the PC or a phone.
- In program mode "simulate" and "run robot" run the program, and "go to start"
  moves the arm to its start pose. A voice move leaves the Sim / Real tabs of the
  arm that plays alone. Commands for the timeline (bake, load path, add waypoint) say so.

- The arm the moves go to is shown at the right of the label, blue for sim and orange for real.

**When voice is off** (`VoiceCommands.Lock`): no command is taken, spoken or typed, on the PC or a phone,

- while a jog safety button is held or a device is jogging;
- while a command runs, the arm moves to a pose, or a path uploads;
- while a path or program plays, simulated or real, also when it is paused;
- on the real arm, until the robot is OK. The sim arm can still be used.

Voice Control is grey meanwhile and the line under the box says why; a recording under way is dropped. A
command counting down when one of these begins isn't done. The stop buttons, the phone's too, always work.

Preferences > Voice Control has the settings: language, microphone, limits, the phone
and the command table.

Speech to text runs on the PC, without internet or an LLM: the SenseVoice model
on ONNX Runtime (`src/ArcsSim.Core/Voice`). The sound is held against the command
table first (`VoiceGrammar.cs`): of everything the table's phrases, numbers and the
names of your points and paths can make up, the likeliest is taken, if it is close
enough to what was heard. So "control sim" isn't written down as "control s", and
a phrase added to the table is listened for from then on. Only when nothing in the
table is close is the box filled by free dictation. The log line of each command
says which it was, and what dictation would have written.

**The command table** has a row per command: what it does, its phrases in the
three languages, and whether it asks first. It is kept in
`user_files\voice_commands.json` once edited; "Reset to defaults" removes that.

- Several phrases in a cell are separated by `;`. `[word]` may be left out,
  `(one|other)` is either of them.
- `{distance}`, `{angle}`, `{percent}`, `{point}` or `{path}` is where the number
  or name goes. Value is what is meant when none is said; when it is empty, the
  app asks for it.
- Numbers: digits, words ("two point five", "二十五", "廿五", "兩", "五厘米半"), with
  mm, cm, m or inches. Without a unit it is cm (can be changed).
- Points and paths go by name or number: "load path 1" is the one called
  "Path 1", else the first in the list.
- Chinese is matched by sound, pinyin in the Mandarin column and jyutping in the
  Cantonese one, so 家在路径一 is still 加载路径一. Every other word has to
  fit: "don't move forward 10 cm" does nothing.
- Languages can be mixed in one sentence ("行前十 cm", "move forward 十厘米"), and
  both Chinese columns are always tried, so Mandarin wording works in Cantonese
  and the other way round. Right before a unit, a character that sounds just like
  a number is read as it: 向前移动时cm is 10 cm.

Moves are along the base's axes, as with the jog keys, at the Move to Pose
speed %, on the arm the Jog Mode switch is set to. Reach, joint limits and the
arm's safety state are checked as for a block program. A step over "Largest
move" (300 mm) or "Largest turn" (90°) is refused.

"Stop" acts
at once, also in the middle of a sentence. **It is not a safety stop**: it takes a
moment to be recognised and may be misheard. Keep the emergency stop within
reach.

**Phone as the microphone**: click Connect a phone (Phone Control, at the bottom of Move Control) and scan
the code with a phone on the same network. The window closes once the phone is
connected; closed before that, the phone server is off again. Preferences > Voice
Control > Phone has its on / off switch, Copy link and New code. Commands go through the same table and
limits as on the PC. It is off until switched on, and then stays on at the next
start. There is a web page for any phone, below, and an [Android app](#phone-app) with more in it. One phone is connected at a time, whichever of the two it uses:
another one reads "Occupied" until the first has left or was silent for 8 s. Disconnect, under Connect a phone, sends it away.
The page (`backend/wwwroot/phone.html`), from the top:

- The robot status bar as in Move Control, grey when the phone has lost the PC. The globe at its right end switches the whole page, jog
  panel included, between English and Chinese. It is this phone's own choice and is remembered on it; until then the page has the app's language.
- The colour of the whole page is the arm that voice moves go to: blue for sim, orange for real.
- **History**: the last 30 commands, from the PC and all phones, since the app was started, with the time and in the colour of the arm they went to. Swipe left for **Common commands**: a tap does one, like
  typing it. It lists only what the command table understands, then up to 4 saved points and 6 saved paths.
- One block for the sound while you record and then the command it was. It fills up while the command
  counts down (1 second, 2 for the real arm). Confirm is here when a row asks first.
- A text box, the talk button and Stop (the white square). Hold the talk button to speak; from letting go until the command
  is sent to the arm it is Cancel. It is grey while voice is off, and the block says why.
- **Jog Control** at the bottom edge: tap it or swipe the page up for the jog panel.

**Jog panel of the phone page**: for the phone lying on its side; on an upright screen it is drawn turned.

- **Lock buttons** in both top corners are the phone's jog safety button. Hold either one to jog; the padlocks
  open while one is held. Let go of it and the arm stops.
- Left stick x / y, right stick yaw / pitch (up Pitch−, left Yaw−), the same directions, dead zone and curve as the game controller's.
  Under the locks: Z− / Z+ (LT / LB) and Roll+ / Roll− (RT / RB). The speed is the one of Move Robot to Pose.
- **Sim / Real** is the PC's Jog Mode, and gives every outline its colour. It can't be switched while a lock is held,
  nor to Real without a robot.
- **Camera** shows a camera of the scene behind the controls, over Wi-Fi, with what its script draws on it; with more than one, the button
  beside it goes to the next, those on the Sim Arm Cursor first. The picture lags a little: watch the arm itself.
- **Gyro** (`wwwroot/gyro.js`): while a lock is held the tool turns as the phone does; the left stick still moves it. How the phone and the tool are when the
  lock is pressed is the reference, so let go to turn the phone back. The turn is about the base's axes, as if you look along the base's X. It follows no
  faster than the right stick would turn it at full deflection. The browser asks once for the phone's sensors on an iPhone. Off while Look At aims the tool.
- Swipe from the left, or tap Voice Control, to go back.
- Jogging is off while the robot is not OK (real arm), a voice command runs, or a path or program plays, and while another device or phone is unlocked ("Occupied").

The page sends what is held about 20 times a second (`/api/jog`, `PhoneJog.cs`). When the PC hears nothing new for 0.3 s
(Wi-Fi gone, page closed, phone asleep) the arm stops, and stays so until the lock is let go and pressed again; the same after a
change of Jog Mode or anything above that turns jogging off. **It is not a safety stop**: keep the emergency stop within reach.

About the connection:

- The code opens the page itself. If it stays black, the code may be open in a scanner app's own browser,
  which refuses the certificate below without a word: open the link in Chrome or
  Safari. If that doesn't load either, the phone can't reach the
  PC: other network, a guest Wi-Fi, a VPN, the firewall, or another PC address
  has to be picked under the code.
- Browsers only give a microphone to an https page (port 5443), so the app makes
  its own certificate and the phone warns about it once. Windows' firewall asks the first
  time: allow private networks.
- The QR code carries a key that every request needs. "New code" makes another
  one, which unpairs all phones. Key and certificate are in `backend\state`
  (`phone.json`, `phone.pfx`).
- This is a second server (`PhoneHost.cs`, port 5443 or the next free one) with
  nothing but the pages and what they need (`Routes.Phone.cs`): a phone can't edit the table, change
  the limits or use the rest of the API.

Other devices can use the same API. Send `Authorization: Bearer <key>` (the part
between `#k=` and `&c=` in Copy link). Each counts as a phone, so it gets 423 while another one is connected; `X-Phone: <name>` tells two behind one address apart:

```
curl -k -H "Authorization: Bearer KEY" --data-binary @command.wav https://PC:5443/api/voice/audio
curl -k -H "Authorization: Bearer KEY" -H "Content-Type: application/json" -d "{\"id\":3}" https://PC:5443/api/voice/confirm
```

`GET /api/voice` is the status; `POST /api/voice/audio` (WAV, up to 8 MB), `/say`
(`text`), `/confirm` and `/cancel` (`id` of the command waiting), `/stop`, `/warm`.
Answers are as in the table below.

On the PC itself: `/api/voice` (POST JSON, with `--web`; in the window `Routes.Call`), by `act`:

| act | What it does |
|---|---|
| `status` | state (`no_model`, `idle`, `loading`, `ready`, `opening` (the microphone), `listening`, `recognising`, `error`), input level, and `results` newer than the id in `after` |
| `start` / `stop` / `cancel` | record on the PC's microphone: `stop` recognises, `cancel` drops it. The text comes as a result |
| `warm` | loads the model ahead of the first word (1 to 2 s) |
| `say` | `text`: a typed command. Done at once, where a spoken one, or any for the real arm, is `auto` for `wait_s` first (`cancel_command` takes it back, `confirm` does it now); `ask` waits for `confirm` |
| `confirm` / `cancel_command` | yes / no to the command waiting, by its `id` |
| `table` / `table_set` / `table_reset` | the command table: read it, replace it (`commands`), back to the defaults |
| `phone` / `phone_set` / `phone_new_key` / `phone_remove` | the phone server: its state and addresses, `on`, a new key, send the connected phone away |
| `devices` | the microphones |
| `set` | `language` (`auto`, `zh`, `en`, `ja`, `ko`, `yue`), `mic` (a name from `devices`, empty = the system's default), `unit` (`mm`, `cm`, `m`), `max_move_mm`, `max_turn_deg`; kept in settings.json |

`POST /api/voice/audio` takes a WAV as its body (16-bit or float, any rate) and
answers with the text and the `command` it was (`state`: `ask`, `auto`, `running`,
`done`, `failed`, `cancelled`, `expired`, `none`); `status` has the latest one.
A recording is 0.2 to 20 s; a
longer one is refused rather than cut, as half a command could read as another.
The `--web` server itself listens on this PC only (127.0.0.1).

The model comes under its own licence (`build\voice\LICENSE`).

## Phone app

`phone-app/ArcsPhone.apk` is an Android app (Android 8 or newer). Copy it to the phone and open it there; Android asks once to allow installing from
that source. `phone-app/README.md` says how it is built and what is inside. Its pages come from the PC (`backend/wwwroot/app.html`), so they change with
the PC's program and the app itself seldom needs an update.

**Connecting**: click Connect a phone on the PC. The app lists the PCs it finds on the same Wi-Fi; tap one and the PC asks "Let this phone connect?" with the number the
phone shows. Or scan the QR code, which needs no question. After that it connects by itself whenever the PC's phone server is on. The app takes only the certificate it saw the first time.
Finding uses UDP port 5444, the rest is as for the web page.

The start page lists **Previous PCs** by name and what is **New on this Wi-Fi** with its address.

**Everywhere**: the bar at the bottom has the four pages Voice, Jog, Timeline and Camera, with Stop in the middle. The robot status is a bubble at the top left, Settings the round button at the top right.
Swipe sideways to go from page to page; on Voice the history and the commands come first, on Camera the picture swipes between cameras. Blue means the simulated arm, orange the real one. To swap the arm, hold one of the page buttons for 2 s: a ring fills round the
finger, then the new colour spreads over the page. This is the only switch for it on the phone. It doesn't swap while something plays or the lock is held.

**Jog and Timeline have an upright and a sideways layout** and follow how the phone is held, whatever Android's own rotation lock says; the other pages stay upright. The layout stands still under a finger,
and on Jog while the gyro is on, because the phone is tilted then to turn the tool. Any version of the app but the very first (1.0) can do this; 1.0 still works, with Jog always sideways and Timeline always upright.

**Picture on Jog and Timeline**: the camera button shows it. The flower switches it to the camera, the cube to the **sim view**, the PC's 3D view as it stands in the window (the picture stops while that window is
minimised). It can float as a small window that is dragged, or fill the screen: on Jog sideways it lies behind the controls (upright it has no full screen), on Timeline Play and Stop stay on it. With a click track script a
tap in the camera's picture picks the target here too. Without a camera that is on, the sim view comes up. Jog starts with the sim view on, Timeline without a picture; each keeps its own choice until the app is closed.

- **Voice**: hold the button and speak, or type. A command that waits shows its time, with a cross and Do It Now.
- **Jog**: hold the long lock button, with one finger or more, and use the sticks. The round ones move X / Y and Pitch / Yaw (up Pitch−, left Yaw−), the narrow ones Z and Roll. The gyro button turns the tool with the phone and locks the rotation sticks. The arrow to a bar is **Move to Pose**: hold it
  and the real arm goes to the sim arm's pose; let go and it stops. The two crossed arrows are **Auto level**, as beside Move on the PC: J4 turns to the End Effector Level. In orange hold it, the real arm stops when it is let go; in blue a tap
  levels the sim arm.
- **Timeline**: tap or drag to move the playhead, tap a waypoint for its time and the bin, tap a span for its transition and its speed-up and slow-down time. The yellow arrowheads
  on the speed track are the same as in the window. The blue + adds a waypoint from the sim arm at the playhead, the orange one from the real arm. The name of the path opens the saved paths. Only Auto, Speed points, Linear and Manual can be picked
  here. The big button bakes, then plays and pauses; for the real arm it is Upload, then the start pose (hold it), then Run. A real path can't be paused, only stopped.
  The record button starts a recording of the arm's camera at the playhead (or of the first camera when none is on the arm); pressed inside a recording it ends it there. The green track shows them, as the camera's track does on the PC.
  All this works also while the PC is in program mode: what is changed is there when the window goes back to the timeline. Whoever presses play decides what runs, one at a time: the other one has to stop first (the program's Stop button stops the phone's path too). Voice commands go by the PC's mode.
- **Program**: the button at the top left of Timeline swaps to it and back. The blocks look and work as in the window: drag them, tap one to copy or delete it, tap a value, a list or an empty input to fill it. The blocks list comes out at the left edge, the log at the
  right one; two fingers zoom, a double tap on the grid goes back to the start block. Run, pause, one block at a time, and the two + buttons for a Sim pose or Real pose block are at the bottom; there is no sim / real switch, the held page button does it.
  The whole program goes to the PC after every block that is joined, taken off or changed, and the PC's changes come here. The newest change is the program on both sides, one undo step each; where the stacks lie is each device's own affair. No editing while a program runs.
- **Camera**: the settings of the picked camera. Swipe the picture sideways for the next camera (the dots show which one it is); in full screen only those that are on come. The list of cameras swaps between all there are, those on the arm first. A phone can add one camera only, on the Sim Arm Cursor (at 0, 0, 0 and -90, 0, 180, which looks along the
  tool with the picture upright), and only while the cursor has none; further cameras are added on the PC. The place is on the arm, or in the scene for a camera without a parent. The round button records by hand. With a click track
  script, tap the thing in the picture; what the script wants to know (the distance) is asked in a pop-up. Swipe the picture up for full screen, down to leave it.
- **Look At**: the second tab of Camera, for the Sim Arm Cursor only. What looks is always a camera on the arm that is on: the picked one if it is one, else the one Look At uses now, else the first. There is no tool or offset to set
  here, and without such a camera the tab is off. Target None leaves the tool alone; *Live Tracking* shows for the primary target only. On the PC the tool and the offset stay free.
- **Settings**: the connection, the language (English / Chinese, this phone only), the jog speed, about.

The page is three files that `PhoneHost.cs` puts together, so a phone loads one: `app.html`, its look `app.css`, and `app_blocks.js`, which draws the blocks from what `/api/phone/blocks` tells of them. The typeface is Sofia Sans Semi Condensed
(SIL Open Font License, `backend/wwwroot/vendor/`); the start page inside the app has its own copy in `phone-app/assets/`.

**When the phone is lost** (`PhoneMove.cs`): jogging, Move to Pose and the move to the start pose stop after 0.3 s without word. A real path that the phone started is stopped after 3 s.

### Phone app without the PC

*Without the PC* on the app's start page connects the phone to the arm itself. It needs the default ARCS login of the controller.

- **Cable first**: a USB-C to Ethernet adapter to the control box. Wi-Fi is only used when no cable is connected. The arm's network usually gives out no addresses, so give the phone a fixed one near the arm's, for example 192.168.2.50 with
  mask 255.255.255.0 for an arm at 192.168.2.124 (Samsung: Settings > Connections > More connection settings > Ethernet). The app looks for arms on the phone's network (port 30004, the last 256 addresses); an address can be typed too.
- **What there is**: Jog (sticks, gyro, Auto level, jog speed), Timeline (upload, to the start, run, stop) and Settings, always with the real arm. The pendant's speed is taken into account and put back after a move, also after a lost connection.
- **What needs the PC**: Voice, cameras, Look At, programs, the simulated arm, Move to Pose, editing and baking.
- **Paths**: while the phone is connected to the PC and nothing moves, it copies the PC's saved paths that can run (`/api/phone/solo`, `/api/phone/solo/path?id=`), and changes again later. They play on the arm at the baked times. Settings shows how many there are.
- The phone doesn't connect to an arm that is moving, and warns when it sees the PC's program on the network: two devices could move the arm.
- **When the page goes quiet** the rules are the same: 0.3 s for jogging and held moves, 3 s for a path.
- **When the cable comes off**: jogging stops by itself within 0.5 s, because the arm drops a speed command that isn't renewed. A path, Auto level or the move to the start **runs on**: the arm has it already and the phone can't reach it. The app stops
  it once the connection is back. Keep the emergency stop within reach.
**None of this is a safety stop**: keep the emergency stop within reach.

| Call (`https`, port 5443) | What it does |
|---|---|
| `POST /api/phone/ask` `{name}`, `GET ?token=` | asks to be let in, without a key: the PC shows the question for 60 s; the answer is `wait`, `no`, or `yes` with the key |
| `POST /api/phone/move` | a held move, repeated while the button is held: `to` = `pose`, `start`, `prog` (the program's start pose) or `level` (Auto level) |
| `POST /api/phone/do` | `act` of the timeline, camera, Look At and program pages (`prog_set`, `prog_run`, `prog_step`, `prog_stop`, ...) |
| `GET /api/phone/blocks` | every block there is, to draw them |
| `GET /api/voice?page=time` (`paths`, `cam`, `look`, `prog`) | the status with what that page shows |

## Robot connection

The ARCS RPC wire format was decoded from `pyaubo_sdk` 0.24.1: a frame is
`SOF` + `0x01` + uint32 BE length + body; the body is JSON-RPC 2.0 with named
params (`rob1.MotionControl.moveJoint`, ...). Login sends the password as an
encoded blob; the blob for the default password `123456` is built in, other
passwords are encoded once through `python/aubo_login_blob.py` (needs
`pyaubo-sdk` in the Python used). Checked against a fake controller only
(connect, read, path-buffer upload and run), not yet on a real arm.

## Components

The "+" under Object Properties adds components, with the same rules as the
Python page:

| Selected | Components |
| --- | --- |
| Sim Arm Cursor | Look At, Camera |
| Waypoint | Look At, Camera |
| Aubo Arm | Collider (the arm's links, grown by a margin) |
| Scene object (empty, sphere, cube, camera, import, gimbal) | Camera, Collider, Animate |
| Cylinder | Camera, Collider |
| Sim gimbal part | Look At, Collider |

Components already on the object are greyed out in the menu; each section's ✕
removes it.

- **Look At**: (target *None*, or the tick off, leaves it alone) the cursor (or waypoint) turns its tool axis (+z) at the target
  object, turned by the rot offset, from the pos offset. The cursor follows a
  moving target; Look At waypoints re-aim now and before every bake. A
  waypoint added from the cursor keeps the cursor's Look At. Tool: aim from an
  object parented to the Sim Arm Cursor instead (a camera aims along its view);
  its local transform fills the offsets and they follow it when it moves.
- **Collider**: objects carry a list of cube / sphere boxes (centre, rotation,
  size or diameter; "+ Add collider box" adds one, "−" deletes it). A new box
  wraps the object (an imported mesh gets its bounding box), and boxes grow
  with the object when it is scaled. The Aubo Arm
  carries one convex hull per link, built from the URDF collision meshes and
  grown by the margin. Clicking a Collider panel (or adding one) outlines that
  collider in green until the selection changes. While Simulate runs, any two
  colliders that touch turn their owners red (a child with "Ignore parent
  collider" ticked skips the nearest collider above it), and
  a new contact pauses Simulate when either side has "Stop simulation if
  collide" ticked.
- **Animate**: keys of position, rotation and scale at timeline times. Each
  span between keys is a Bézier curve (orange handles in the 3D view, drag
  them to bend it; click a key's sphere to move or turn it with the gizmo).
  Bake samples the curves into frames, checked against the Max speed / Max
  accel limits (red hops are too fast). Each animated object gets a row under
  the Arm row on the timeline: drag keys, right click for Insert key, Copy,
  Cut, Paste and Delete. Under the keys is the row's speed track, as the
  Arm's (see Transitions) but without Smooth blocks, and spans start as
  Linear (constant speed). Sample dots drag only in Manual spans. Simulate plays animations, even
  with no arm path.

## Gimbals

Add > Gimbal adds the mount (grey handle), the Sim Gimbal Cursor (blue, the
model at its target angles), the Real Gimbal Cursor (orange, while the driver
reads) and a camera on the sim lens. The model comes from
`user_files/gimbal_models/*.json` (picked on the mount's panel; edits to the
file reload it), and the driver script is a Python process like the camera
scripts.

- **Target**: the Sim Gimbal Cursor's panel sets joint angles, or a world
  aim (Joints / World switch; the gizmo turns it too, and the model's IK
  solves the joints). "Move real to sim" moves the real gimbal, each joint by
  the direction picked (shortest, clockwise, anticlockwise); "Copy real pose
  to sim" takes the reading.
- **Look At** on the Sim Gimbal Cursor turns only the model's aim joints so
  the lens points at the target (an object, the Sim Arm Cursor or a camera
  script's primary target), live; it overrides the frames. During a run the
  real gimbal follows in short moves.
- **Frames**: each gimbal gets a timeline row under the Arm row. The row's
  sim + inserts a frame at the playhead from the target, the real + from the
  reading. A frame can be live (hollow: aims at the Look At target at that
  time). Drag frames, right click for Edit… (angles and turn direction per
  joint), Copy, Cut, Paste, Delete. Bake checks each hop against the joint
  speed limits (red hops are too fast) and the run is blocked until they pass.
- **Runs**: Simulate plays the frames with the arm path (or alone, with no
  arm path). A real run moves the gimbal to its first frame on Upload, then
  drives it with the arm (or alone), as the Python app: tracked by joint
  speed when the driver supports it (`track_begin` / `track_speed`, pitch
  through `track_j3`), otherwise in absolute moves.
- **Calibration**: with the real camera at the home pose (looking along
  world +x, level, the mount turned as in the scene), "Recalibrate" on the
  mount panel reads the gimbal and stores the home offsets in the model file (keeping `.orig`
  and `.bak` copies).

## Opening other paths

File > Open also takes a document of points instead of editor waypoints (an
Export, a raw ARCS / pose list such as `eight_points.json`): the points marked
`is_waypoint` become waypoints (every point, when none is marked) and the
points between them are fitted into the Bézier handles. Times come from `t`,
`dur`, or the point's speed and acceleration. Snap to grid is switched off for
the session, since such times are off the grid.

CineRobo files open the same way, as the Python app:

- `trajectory` (dense camera positions every `delta_t`) and `trajpoints` (a
  few positions, timed at 0.2 m/s): a waypoint every second of the source
  timing (every point for trajpoints). The camera is on the flange, looking
  along world +x with +z up at J (0, 0, 90, 0, 90, 0)°, and aims at the
  metadata's `object_position_world` (or along `camera_forward_world`).
  CineRobo's world sits at the camera's y at that pose.
- The joint command export (`points[].pose` = J1–J6 in radians): Simulate and
  Run play the file's own joints and times, with no IK, until a span is edited
  (it is then baked the usual way).

## Program mode

The blue `</>` button at the right of the timeline's header swaps the timeline for a workspace of
blocks (Scratch style) that drives the arm; the orange clock button swaps back.
Each keeps what is on it, and one `.arcspath` holds both; Simulate and Run play
the one that is shown. The window-and-arrow button beside it moves
the panel, in either mode, into its own window (`MainWindow.PanelWindow.cs`);
a note stands in its place (none when it was dragged out, see "Moving panels"): "Show window" brings that window to the front, and "Put back" or closing it returns the panel. That window stays above the main
one, so saved points and paths still drag over, and shortcuts work in both. Code: `Core/Blocks` (block list, values),
`Sim.Program.cs`, `Sim.ProgramRun.cs`, `Desktop/Controls/ProgramCanvas*.cs`,
`MainWindow.Program.cs`; everything goes through `POST /api/program`.

- **Block list**: drag its right edge to make it narrower or wider (up to its widest block); the `«` button folds
  it to a strip, `»` brings it back. While a program plays, on either arm, the list is dark and says "Program is Playing"
  (or Paused). Width and state are kept in `settings.json` (`prog_list_w`, `prog_list_min`).
  *Search blocks* over the list shows only the blocks whose text, choices or category have the typed words, in English or
  the app's language; Esc or a click on a greyed-out category ends the search.
- **Floating sim view** (`Controls/FloatView.cs`, only in the popped-out window): the 3D view, from the same side as the
  main one, in a small window over the workspace. In the picture, left drag turns, right drag pans and the wheel zooms, as in the
  main view, which turns with it. Drag its title ("Robot Arm") to move it anywhere on the workspace (never over the block list, the log or out of
  the window); near an edge it is pulled to it. Its edges and corners stretch it (at least 200 × 150), the button in its
  corner minimises it to its title, a double-click in its middle brings the main window to the front. The picture-in-picture
  button in the header turns it on and off (`prog_float`, `prog_float_on`).
- **Workspace**: drag blocks in from the list, back onto it to delete. A stack
  block takes the ones under it along. A block within about 30 px of a place it
  fits, or laid over an input it fits, snaps to it. What was in that input moves
  to the side: its block, or a typed value as a value block of its own (not when
  it was still the starting value). Right-drag pans, the wheel scrolls (Shift: sideways), Alt or
  Ctrl + wheel zooms. Click a value to type it (Tab: next one). Right-click, or
  Ctrl+C / X / V and Delete, for copy, paste and delete.
- **Shapes** say what fits: notched blocks stack, pills are numbers, hexagons
  conditions, arrows speeds, cut-corner boxes poses, slanted boxes joints;
  square inputs take a number or a condition. Only the stack under *start at* runs.
- **Start at** a pose: the first block holds where the arm stands when the program
  starts. Its input starts empty: drag in a Sim pose, a Real pose, a typed pose or a saved
  point (all of these but a typed pose also fix the joints). It must be a fixed pose. The sim arm is put there at each start, the real arm has to be
  moved there first (`Sim.ProgramStart.cs`).
- **Moves**: *move to* is `moveLine`, *move joints to* is `moveJoint`, one at a
  time with a stop at each. The program waits for a move to arrive, unless the
  block says *and go on*: then the next blocks run while the arm is on its way.
  *isMoving* tells whether it still is, and *interrupt motion* stops it and lets
  the program go on. A second move after one the program didn't wait for needs an
  *isMoving* (or an *interrupt motion*) somewhere in between, or the program
  doesn't start. Moves aren't blended. *Set speed* holds until the next one; before the
  first, the pendant's % is used. 100 % is 0.25 m/s (`program_max_mps` in
  settings.json) and 60 °/s, AUBO's own defaults. A run puts the controller's
  speed fraction at 100 % so the block's % is the real one, and restores it
  after. *Set move time* makes every move after it take that many seconds
  instead: the distance is measured as each move starts, and the last *set
  speed* or *set move time* wins. A time the arm can't make runs at 100 % with a
  warning.
- **Move arc** goes along a circle: from where the tool is, through the first
  pose's place, to the second pose. The rx, ry, rz of the first pose aren't used:
  the tool turns evenly to the second's (with Look At on, to the ones that face the
  target from there). Three places on a line, or two in one place, are an error.
  **Move spline** is one smooth curve (a natural cubic spline) through two or more
  poses or joints without a stop; a filled input gets a blank one after it. It runs
  in the joints, so between two poses the tool isn't on a straight line, and Look At
  doesn't change it. Both take their speed or time from the speed blocks and have no
  other settings. The robot gets them like a saved path: the sim arm's own joints, a
  point every 10 ms, through the path buffer, so both arms take the same way in the
  same time. The upload adds about a second before the curve starts. AUBO's
  `moveCircle` and `moveSpline` aren't used: on a real arm `moveCircle` took about twice as long
  and ended away from its target. After a pause the rest of the curve is sent
  (`Sim.ProgramCurves.cs`).
- **Move path** plays a saved path: drag one in from Bookmarks. The arm first goes
  to the path's start at the set speed, then the path runs at its own times. Every
  path is baked when the program starts, so one that can't run stops it before
  anything moves. On the robot the block uploads the path to the controller's
  buffer, waits 0.5 s, runs it, and the next block starts 0.5 s after the path's
  time (and not before the arm has arrived). A pause stops the arm; going on
  uploads the rest of the path. Resting the pointer on the block shows the path's
  preview, as in Bookmarks. Look At doesn't change a path
  (`Sim.ProgramPath.cs`).
- **Empty inputs**: before anything moves, every input that needs something is
  checked, in the start block, the blocks under it and the threads and own blocks they use: one without a block, a
  pose whose six values are all 0, a Sim / Real pose that was never read, a script, function or name
  not chosen. Each one is a line in the log (a click goes to the block) and the program doesn't
  start. An empty text is allowed, and so is an all-0 pose in *offset*
  (`EmptyInputs` in `Sim.ProgramStart.cs`).
- **Comments**: the *#* block, in its own category at the bottom of the list, holds a
  note and does nothing; it can stand between blocks or loose.
- **Poses** are the flange in the arm's base frame (m, and deg or rad by the
  switch on the block). *Sim pose* and *Real pose* (blue and orange
  `↻`) store an arm's pose when they are added: from the list, with the `+` buttons of
  the waypoints list (E / R; in program mode they add these blocks, not
  waypoints), or, for the real arm, by dragging Real pose in from Bookmarks. The
  block shows what it holds and keeps it, joints included, when the arm moves;
  its `↻` stores the arm's pose again. *Offset* adds along the base's axes or the first pose's
  own (tool) axes. *Read pose* and *primary target* are read when the program
  reaches the block; the target gives the position, the tool keeps its
  orientation. With no primary target it is *None* (see None and try). *Read pose* is meant for *Offset* and *IK solvable*: dropped straight into any
  other input, the window asks whether you meant the sim cursor's pose (Cancel
  undoes the drop). Saved points drag in from Bookmarks and follow the bookmark.
- **Variables**: *name → value*, so `i → i + 1` counts up. A click on the name lists
  the ones the program has, with "Add new +" at the bottom. A variable holds any value: a number, a condition,
  a text, a pose, joints or *None*, and fits every input that takes a value; what is in it is checked when the block runs.
  So the last seen primary target is kept with `spot → primary target`, `if spot ≠ None`, `last → spot`.
- **None and try**: *None* is no value: what *primary target* gives while no target is seen, and a Python function that
  returns nothing. `=` and `≠` compare any two values, so `spot = None` asks for it. As a condition None counts as False.
  Any other block that gets None (a move, a sum, *looks at*, and a *move to* while Look At follows the primary target) stops the program with
  an error. *Try / if it fails*: when a block inside *try* (also in an own block it runs) can't be done, the rest of it is skipped, the reason goes in the log and the
  blocks under *if it fails* run; *pass* there ignores it. It catches None, places out of reach, a *wait until* that times out,
  script errors and *error* blocks. It does not catch trouble with the robot itself (a stop, a refused move, a lost connection)
  or an error in another thread or in a move the program doesn't wait for: those always end the program. *And* and *or* look at the
  second condition only when the first doesn't decide, so `p ≠ None and x of p > 0` is safe.
- **Conditions, maths**: *if*, *if / else* and *if / else if / else*; remainder,
  rounding, sin / cos / tan (degrees), min / max, random, one value of a pose or
  of joints, and a timer that doesn't count pauses. *Wait for continue* pauses the program until Resume.
- **IK solvable** *from* one pose *to* another (in Conditions) is *True* when the arm can get from the first to the second, else
  *False*. Nothing moves. *Straight line* checks both poses and the whole line between them, every 5 mm or 1°, just as *move to* does before it
  sets off: a singularity or a joint limit on the way is *False* too. *End pose only* checks the two poses and not the way, which is what counts
  for *move joints*. The poses are taken as they are, also while Look At is on. A pose that is *None* stops the program, as in every other
  block. The answer is under the block once it has run.
- **Threads**: *split into a new thread* makes a *thread start* an arrow points
  to; its blocks run beside the main program and share its variables. Blocks that
  move the arm only work in the main program (checked before the start). An error in
  a thread ends everything, and the program ends when its threads have. The red
  *stop* ends only the thread it is in (the main program or a *thread start*'s),
  and nothing can stand under it. Paused, a step forward runs one block of every thread; stepping
  back undoes the main program's blocks only (`Sim.ProgramThreads.cs`).
- **Columns**: *continue to...* carries the same program on in
  another column, only for looks. Blocks under it move there. Deleting either end
  of an arrow deletes the other; the blocks stay.
- **While editing**, conversion blocks show their result (the program is walked
  from its start pose), and picking a pose or joints block
  shows the sim arm there; picking something else puts it back.
- **Running**: Play Control's buttons are step back, play / pause /
  resume (grey), step forward and stop in program mode, in place of the timeline's. Popped out, the program window has the same four in
  its header, with the Sim / Real switch and a small emergency stop. A button that can't do anything now is dark, like step back before the first step. A step runs one block and
  pauses; stepping back undoes the last block (variables, IOs, and the arm
  drives back to where it was), but not a script, a recording or a log line.
  Stop ends the program and puts the sim arm back where it started; the real arm
  stays where it stopped.
- **Sim / Real** picks the arm they work on, blue on Sim and orange on Real. It is the same choice as
  Play Control's Sim / Real tabs (see "Sim / Real tabs"), and separate from Jog Mode. On Real the play button shows **M** until the
  arm is at the start pose: hold it to move there (letting go stops, the pendant's
  speed % applies). It then turns into the play triangle, and a new press runs the
  program.
  The running block is outlined yellow. An unreachable pose, a singularity or
  limit on the straight line, a *wait until* that times out, a refused move or a
  lost connection stops the program and shows why on the block, in red (the first three not inside a *try* block).
- **Emergency stop** (the red button with a stop sign in the Emergency Stop panels, in both modes, and the small one in the popped-out program window's header, `/api/estop`): ends the program, sends every connected
  arm a quick stop whatever moves it (program, path, hold to move, jogging) and powers it off; power it on again from the teach pendant.
  It goes over the network, because AUBO's SDK has no call for the safety
  circuit, so it doesn't replace the pendant's red button.
- **Log** (in Play Control, where the timeline has Bake; popped out, also at the right of the program window): *print*, *warning* and *error* blocks and the
  program's own messages, headed Log:, Warning: and Error:. Warnings (yellow
  text) and errors (red text) also show as a grey bubble at the top of the
  window. An *error* block stops the program, a *warning* block doesn't. "xx:xx" shows or hides each line's time. A
  message that repeats is counted on one line, or with "n/" on gets a line each time. *Join* puts texts and
  values together.
- **Objects as inputs**: drag them in from the Objects list. One without the
  component the input needs shows an error and the drop is undone.
- **Look At**: a Look At component that is on works from the program's start.
  *Looks at* turns to a target (an object, primary target or a pose) at the given
  speed (100 % is 60 °/s) and is always finished before the next block; *stop
  looking* ends it.
  Only the arm's Sim Arm Cursor and gimbals can look. After it every *move to*
  arrives facing the target: when the block runs, its rx, ry, rz are replaced by
  the ones that look at the target from there (shown under the block; an error if
  the arm can't reach that). The values typed in the block stay as they are and
  count again once Look At is off. *Move arc* does the same for its end. *Move joints*, *move spline* and *move path* go as they are.
  The tool doesn't follow a target that moves between blocks (`Sim.ProgramLook.cs`).
- **Primary target**: with several cameras it is the one of the camera that was
  added to the scene first; while that one sees none, the next one's.
- **Cameras**: components run by themselves; blocks enable, disable, set up,
  switch the script and record, and a condition tells whether one is on, sending pictures or recording. Webcam and OpenCV recordings go to
  `user_files/recordings` (.avi), a Sony camera records on its own card, and a
  simulated camera can't be recorded. Everything is put back after the program. *Enable* and *disable* count only while the
  camera's own switch (Enabled in its Camera component) is on; off, blocks that would run the camera give a warning.
- **Python scripts**: *run* opens a file browser on click. A `.py` file dragged in from
  the file manager and dropped on a block with a script input (run, a Python function,
  a camera's script) goes into that input; dropped anywhere else on the workspace it becomes a *run* block, joined to a stack
  that is close by (several files: one block each). *Wait until program
  finishes* (default) stops the program if the script fails; *run independently*
  goes on, and stopping the program ends the script too. What a script prints is
  in the log. The book button at the panel's top right installs a
  requirements.txt one library at a time and lists the result of each. They go
  into the app's own Python (`build/python`, or `.venv-py`, which is made if
  there is only a system Python).
- **Python functions**: *script . function ( inputs )* calls a function of a script
  and gives what it returns, *call* does so without using it. Click the script to
  choose the file and the function's name to pick another one. Filling an input adds a blank one
  after it. Numbers, True / False / None and anything in `[ ]`, `{ }`, `( )` or quotes
  go in as typed; other text gets quotes. A pose is a list of 6 numbers (m and
  rad), joints a list of 6 (rad), both ways. The scripts are loaded before
  anything moves and stay loaded for the run (`backend/python/func_host.py`).
- **Photos**: *take a photo* saves a webcam, OpenCV or Sony live view picture to
  `user_files/photos`.
- **End effector** blocks set and read the tool flange's four digital IOs
  (`setToolDigitalOutput` 0 to 3, switched to outputs first). On the robot the set
  block waits until the arm reports the new states (up to 1.5 s, with a second try);
  an output that doesn't follow gives a warning with the reason when the arm knows one:
  it is set as an input, or the controller uses it for a function of its own.
- **Files**: the workspace is saved in the `.arcspath` (`program`), next to the timeline. File ›
  Import / Export handle a workspace `.json` (`"format": "arcs_workspace"`) in
  program mode (with the saved paths its blocks play) and a path `.json` in timeline
  mode; each refuses the other's.
- **Export as a Python program** (the arrow-out-of-a-tray button, or File; `Sim.ProgramExport.cs`): a `.zip` that runs
  without this app. Unpack it and start `run.bat`. `main.py` has the robot's class on top (AUBO's `pyaubo_sdk`,
  kinematics, Look At, cameras: `backend/python/program_runtime.py`), then the connection and the cameras as set in the
  app, then the program with one line for each block. `data/` holds the arm's model, objects, points and baked saved
  paths; `scripts/` and `cam_scripts/` the used scripts with the files beside them that they import or name; `python/`
  the app's own Python (without the large camera libraries when nothing uses them). An export made without it, from
  source, installs the libraries at its first start. It asks before the arm starts (`--yes` doesn't), moves slowly to the start pose first, and
  `--simulate` runs it without a robot. Ctrl+C is an emergency stop: quick stop, then power off. The robot's
  address and password are in `main.py` as plain text: the window warns about that first. Not in it: gimbals, simulated camera views,
  pause and step.

`user_files/paths/Block demo <date time>.arcspath` is a demo program with every type of block, one part after another as My
Blocks; it checks its own results and needs no camera or robot. It uses `user_files/scripts/block_demo.py` and
`user_files/cam_scripts/block_demo_cam.py`. The date in its name says when it was last updated; `build.bat` copies it
to dist, and git tracks it though the rest of `user_files/paths` is ignored.

The web page (`--web`) has no block workspace.
To do:

- sensors and the control cabinet's IO as blocks (can't be tested yet);
- inputs for My Blocks;
- a grid / pallet block;
- gimbal operations.

## Several arms

Add > Aubo Arm puts another arm in the scene, a metre along y from the last
one, each with its own Sim / Real Arm Cursor, waypoints, bake, undo, joint
limits, model and controller link (Robot Settings edits the active arm; an
added arm's IP and port stay in the file, not in `settings.json`, and a blank
IP means sim only). Selecting anything of an arm (in the hierarchy, the 3D
view or its timeline row) makes it the active arm: the waypoint list, the
timeline's top row, Bake and the Properties panel work on it. The other arms
show see-through with their waypoints and path, and get a read-only row under
the top one. Simulate, Upload, Run, Pause and Stop act on every arm at once.
Right-click an added arm to rename or remove it. The Aubo Arm base has no move
gizmo (dragging it moved the whole arm by accident): type its pose in
Properties. Files keep the first arm in
the usual keys (older builds open them as one arm) and the rest under `arms`.

While an arm reads its controller, whatever rides on its Sim Arm Cursor (any
depth, gimbals aside: they have their Real Gimbal Cursor) is drawn as a
see-through orange ghost on the Real Arm Cursor, at the same offset, and listed
read-only under it ("(ghost)"). Preferences > Simulator > Ghosts on the real
side turns them off.

## Not ported yet

The Offset component (switched off in the
Python app too, `OFFSETS_ENABLED = False`); the Live stream's separate Python process
(here the stream gets its own connection inside the app instead); recording
sim camera views to video files; the Steam Deck edition
(kept on its own branch). The page shows these controls but the server answers "not
ported".

Camera views: the panel Camera View shows the pictures of the Camera
components. **Enabled** at the top of an object's Camera section is the camera's master switch: off, nothing runs the camera, and
Camera View has "Camera is off" and a Turn on button in its place. A block that enables, records or takes a photo with it, a
record key the timeline plays over (Simulate or the real arm, once per run) and the Manual record button then only show a
warning bubble; a film that is being recorded ends (`Sim.CamMaster`, `TickCamKeys`) and doesn't go on when the camera is switched on again. The switch also counts in exported programs. Without a camera the panel is as thin as a drag bar; with one it opens to a third of the
window's height in a row of its own, or to an equal share of its row beside others. Once a bar beside
it is dragged it keeps that size. Click the thin bar and tick Expand to open the panel without a camera and
arrange it beforehand; unticked, it goes thin again and opens in that size later. Tabs pick All (every
camera stacked) or one camera. Sim cameras render only the 3D objects (arms, cubes, spheres, cylinders,
imported meshes, gimbals) and the floor: no cursors, waypoints, path curves, sample dots, Bezier handles,
Animate paths, saved points, gizmos, camera frustums, axes, measure line or collider outlines
(camera objects look along their -z with y up, the Sim Arm Cursor's camera
along the tool's +z); webcam / OpenCV / Sony cameras show their latest frame,
or their error.

Sony cameras: `backend/python/sony_proc.py` runs `sony_liveview.py` (the
Python app's module, PTP over USB with `pyusb` + libusb, then Sony's
`control` binary) in its own process. The Camera panel's Record button
(with Manual ticked) starts and stops the camera's own movie recording;
otherwise the camera's record keys on the timeline do, during a real run (not
a Preview), each command sent 0.5 s before its key. The camera needs Remote Shooting / PTP mode, not USB Streaming,
to record on its card.

Videos of the other real cameras (webcams, and script cameras such as Orbbec and RealSense) are saved on the PC, in
`user_files/recordings`, as `<camera>_<date>_<time>.avi` (motion JPEG, 25 frames a second, no sound; the picture as Camera View
shows it, a new file every 1.9 GB). As with a Sony camera, *Manual* and the record button record at once, on the PC or the phone;
otherwise the record keys do while the real arm plays the timeline, right at their times: Simulate and Preview save nothing,
and Pause ends the file. "● Recording" shows while frames are saved, and a bubble says where the file went, or why there is none. Undo,
opening a file and restarting the app never start a recording; closing the app finishes the file. A simulated camera
can't be recorded: its Manual record button only shows a warning (`Sim.Films.cs`; the blocks' recordings are the program's own).

Timeline rows (`Sim.Tracks.cs`): under the Arm row, each Camera component gets
a record row (`cam_<id>`): green keys start recording, red keys stop it, and
the stretch between them is shaded. Its ▶ / ❚❚ buttons (or the Camera panel's
▶, or right-click in the row) add a start / stop key at the playhead; keys
select, drag (0.02 s apart), copy, cut, paste and delete like Animate keys.
With the Sim Arm Cursor's Look At added, or any waypoint looking at
something, a **Look At** row shows a solid bar per target (one colour per
target), named after its 3D object, for every run of time aimed at it (hover for target, tool and
offsets; a lone waypoint gets a thin bar). On a span whose two waypoints look
at different targets the two bars overlap under a **blend block**: drag its
ends to set when the aim starts and finishes turning from the first target to
the second (`look_blend`, fractions of the span, so it follows the keyframes).
Changing it turns the span white; Bake re-aims every frame of spans whose two
waypoints both look at something (at the target, where an animated target is
at that frame's time, blended across the block) and the waypoints at their
own targets. In Developer
Mode a **+** under the names adds a free track with record keys (✕ deletes
it). Drag the names column's right edge to resize it (kept as `tl_names_w`);
the wheel over the names (or Shift+wheel) scrolls the rows up and down, under
the ruler.

Properties: an object's rotation shows as Euler (rad or deg) or as a
quaternion (w, x, y, z), and ↻ at the end of the position and rotation rows
sets them back to 0. Look At's ○ beside Tool waits for a click on the tool in
the 3D view or the object list (Esc cancels). A Camera's Device list has "Auto" (what a
new camera starts with: the first real camera that gives a picture), "Sim" (the scene as
this camera sees it) and the cameras Windows lists (↻ lists them again); *Enter index…* at
its bottom asks for a number instead, for a camera that isn't listed, and Device then shows
that number. A real camera's picture is shown as it comes, or, with *Use OpenCV script*
ticked, goes through a script: its list and input fields then show underneath. The script
gets the index as `camera_index` (and `ARCS_CAM_INDEX` while it loads; -1 with "Auto": it
picks the camera itself), and a new Device restarts it.

The book button beside a camera's *Script* list installs a requirements.txt for its script, like the one in program mode;
cameras that failed are then opened again (`RetryCameras`). The camera record's `type` is `sim`, `webcam`
(a real camera without a script) or `opencv` (with one). `webcam` is any DirectShow video device: webcams, HDMI-to-USB dongles and
capture cards (Elgato, Magewell, and Blackmagic with Desktop Video, which ship
DirectShow drivers), so there is no separate Capture Card type. `webcam_proc.py`
asks for 1920 x 1080 (MJPG first, then the device's raw format) instead of
DirectShow's 640 x 480 default. Sony is hidden from the list (a camera that
already uses it keeps it until another Device is picked).

Saved paths: only a baked path with a clear status can be stored (every span
green: IK found, no hop over a joint's speed or acceleration limit, no frame
outside its span); otherwise a pop-up says what is wrong and nothing is stored
(`Sim.SavePathError`). File > Save keeps work in progress, so it doesn't check.
Right-click a saved path for Local (kept in the file) or Global (kept in
`settings.json` as `stored_paths`, shown in every file, marked "· global"); a
Global path has to be made Local before it can be deleted.

The speed graph shows the timeline's playhead (white line with a head and its
time; click or drag on the graph to move it, snapped like the timeline's);
hovering it puts a dot on the Sim and the Real (actual) speed lines at the
pointer's time, with both speeds in a hint box drawn beside the pointer. Its
time axis is the timeline's: zooming or scrolling the timeline zooms and
scrolls the graph, so the two playheads always line up. The app's version is at
its bottom right. During a real run the
sim arm plays the uploaded points on the run's clock, so the graph draws the
planned (Sim) and measured (Real) speeds together.

The speed graph's export button (arrow out of a tray) writes `exports/speed_export.json`: the Sim and Real EE
speeds, the bake's overspeed report (every hop over a joint's speed or
acceleration limit, also written as `exports/bake_overspeed.csv`, no .xlsx),
each gimbal's frames and pose every 0.1 s, `gimbal_runs` (each gimbal's last
real run), `plan` (every point the arm is sent: time, tool speed, joints in
degrees), `real_joints` (the real arm's joints read during the last run, about
25 a second), the waypoints and the bake / upload settings.

The window matches the page. Saved paths: storing a path (Bookmarks > Saved
Paths +) records its baked motion from the world view's camera into
`user_files/path_previews/<id>.gif` (rendered at 640 x 400, stored at
320 x 200, about 10 frames a second up to 120 frames), shown while the pointer rests on the path's row; deleting the path
deletes it. Drag a saved path's row onto the timeline to place it where you let
go (a dashed green line shows the time, snapped to the grid); Place (↓) puts it at
the playhead. Measure: select two items with Ctrl+click (any kinds: Sim Arm
Cursor, Aubo Arm, objects, waypoints, saved points) and the view's bottom left
shows their x / y / z offset and distance over a dotted yellow line,
following them while either is dragged.

Preferences (Edit > Preferences) has eight tabs: Robot Settings, Simulator,
Path Bake, Keymapping, Real Time Motion, End Effector Level, Program Settings and Developer Mode (the
page's Timeline tab is a Timeline section at the bottom of Path Bake). Path
Bake > Smoothen Speed > Smooth blocks (`smooth_blocks`) turns the speed
track's Smooth blocks on or off (on by default; Keyframe Smooth is otherwise a hidden
function since the speed track and Auto acceleration replaced it): off hides them and smooths no keyframe (each
keyframe keeps its Smooth for when it is on again). Every field saves to `settings.json` as on the page (Real Time
Motion as `live_tuning`, clamped to the page's ranges, each value with the page's
"Higher:" / "This choice:" line of green and red arrows). Keyframes, sample
frames and keys snap to the grid the timeline draws at its current zoom (the
"tick" in the timeline header); Path Bake > Timeline > Grid spacing is only the fallback
before the timeline has been drawn. Language is the wireframe globe, always the rightmost item of the menu bar: it
opens a small window (bold "Language" header, the language list and Apply, no tab list). It switches the whole window at once
(`Desktop/I18n.cs`, the page's `wwwroot/i18n/*.json` dictionaries; names you
typed stay as typed) and is applied again at start. Languages: English, Simplified
Chinese (`zh-CN.json`), Japanese (`ja.json`) and Korean (`ko.json`). A translation
wider than the room its English text had is shrunk to fit (smaller font, down to 60%;
wrapping text is left to wrap), and goes back to full size in English. Every tab's
settings work in this edition.

Ported with those settings (`Sim.Dense.cs`, `Sim.Pad.cs`, `Sim.Live.cs`,
`LiveAim.cs`, `Desktop/Gamepad.cs`):

- **Timeline hints**: hovering a baked bar between two keyframes shows the
  hop's max linear speed and acceleration and the joint speed / acceleration
  nearest its limit (as % of the limit).
- **Auto Sample** (Path Bake): each span is baked with the fewest samples that
  pass, from the curvature minimum up to the spacing count. **Dense IK**:
  after a bake, a second pass solves IK every 10 ms along the curve (Hermite
  position over arc length, slerp rotation); Simulate, Upload and Export use it
  when at least half the points solve without a joint jump. Where each 10 ms
  point lies comes from the span's transition profile itself (the Auto
  trapezoid, ease, custom curve), with each frame's own time kept, not from a
  curve through the frames' times: a ramp to rest is often only one or two
  frames long, and that curve made the arm speed up just before slowing down.
  These points are solved to 0.02 mm / 0.01° (the bake's 0.5 mm let slow parts
  move in steps). The upload's joint curve (`JointSpline`) is a monotone cubic,
  so it never swings past the frames either. Dense points that are out of date
  (a keyframe moved, a transition changed or a file opened since the bake) are
  solved again before Simulate / Upload / Export, and a span without dense
  points (Dense IK off, or too few solved) runs its baked frames' joints every
  10 ms along the same timing profile (`JointDense`), not a curve through them.
- **Path Window** (switch in the 3D view, radius in Simulator): hides the
  waypoints, spans and sample dots within that many seconds of the playhead.
  **Afterburner** (Simulator): the real tool's recent trail (purple) as one of
  three profiles: None (default), Weak (last 2 s, thin line) or Strong (last
  4 s, thicker and brighter line).
- **Keymapping** (`Keymap.cs`, `MainWindow.Keys.cs`, `Dialogs/PreferencesWindow.Keymap.cs`):
  every shortcut except Ctrl+C / X / V / Z / Y, Ctrl+O / S / Shift+S (file),
  F11 (fullscreen), Backspace and Esc is an action
  with a key bind and a controller button, stored as overrides in
  `settings.json` `keymap` {`keyboard`, `pad`} and only saved on **Apply**
  (bottom right of the tab; Defaults puts them all back). *Keyboard* lists the
  binds by group; click one and press the new key or keys (a combo, shown as
  `Ctrl + Shift + S`) under a dark "Press New Key Bind Button(s)" cover over the
  whole app; Esc alone cancels, × clears. Two actions on one combo are filled red. Defaults: arm jog Y / H (±x), G / J (±y), T / U (±z), O / L (∓pitch),
  K / ; (∓yaw), I / P (±roll), only while the keyboard's jog safety button M is held; R / E add a waypoint at the sim / real cursor;
  Delete; Ctrl+B bake; Space Simulate / Pause; Tab switches Jog Mode
  between Sim and Real; F front view (the only View action). **Jog safety button** (keyboard M, controller
  LS = the left stick pressed in): a device jogs only while its own one is held. With its button taken
  away (a red warning asks first) it jogs freely.
  Holding one device's button never lets another jog. If LS already had another action in your
  settings, the controller's is RS (both taken: LS does both). Left empty
  for now: **Speed override** (hold: the teach pendant's speed % and the jog
  speed go to Robot Settings > Speed override (%), the Move to Pose slider
  turns red at that value, letting go puts the old % back). Jog speed has no setting of its own: full input is the
  Move to Pose speed % (the pendant's %, or the held override) of 0.25 m/s and
  60°/s. Keys and buttons go at that speed; a stick goes from 0 to it with how
  far it is pushed. The speed changes no faster than Arm jog speed > Linear /
  Rotation acceleration (`jog_lin_acc`, `jog_rot_acc`), so a stick moved more
  gently is followed as it is (sim cursor and real arm both ramp, and slow to a
  stop when let go; with servoJoint the app keeps sending the last target until
  the arm has reached it before leaving servo mode, and speedLine / speedJoint
  stop with one stopLine / stopJoint at the jog deceleration). Real jog command
  is on this tab too.
  *Controller* (the window widens for it and goes back to its size on leaving):
  Xbox / PS4 menu (PS4 is empty for now); the Xbox picture has a menu for each
  button with a line to it. Sticks stay on x / y and yaw / pitch (right stick up −pitch, left −yaw).
- **Messages** (`MainWindow.Toasts.cs`): every message (errors, "jog moves the …",
  controller connected, saved, upload phase …) drops down as a small bubble at
  the top middle of the window and fades after about 4 s. A new bubble drops in
  at the top and pushes the others down (they slide); clicking one fades it at
  once and the ones below rise. At most five show (orange edge: a warning).
- **Which device is jogging** (`MainWindow.Devices.cs`): while the jog safety button of a device (keyboard, controller, phone) is held, the
  Move button is off and reads "Controlled by" with that device's icon and name in grey; it comes back when the button is let go.
  Only one device can be unlocked at a time (`JogLock.cs`): the first one keeps the arm until its button is let go, and the others'
  buttons do nothing meanwhile. One pressed too early has to be let go and pressed again.
- **Connected devices** (top left of the 3D view): the arm, the game controller, the
  keyboard (always there) and the phone. A green icon is on, a dark one off (arm powered off), orange or red a fault
  of the arm. One that isn't connected isn't listed. **Connected**: its jog safety button is not held. **Unlocked**: it is held,
  or the device has none. **Occupied** (orange): the same, but another device has the arm. **Jogging**: it is moving the arm. The one that has the arm is framed, blue for the
  sim arm and orange for the real one. A narrow view shows only the icons, a very narrow one nothing.
- **Jog Mode** (the Sim / Real switch in the 3D view, always shown, Tab): which bot the jog keys,
  the controller and the phone move. All three feed one jog loop
  (`Sim.PadStep`, 100 Hz on a steady clock): the sim cursor along base axes, or the real arm
  (servoJoint stream, speedLine or speedJoint).
- **Game controller**: Xbox / PlayStation through SDL2 (bundled); buttons run
  whatever Keymapping > Controller puts on them (defaults: A add waypoint, B
  delete, X bake, Y sim / real run flow, D-pad playhead / zoom (held: repeat),
  View holds the real arm to the sim pose, Menu toggles sim / real, LB / LT ±z,
  RB / RT ∓roll). Connecting / disconnecting and controller warnings show as message bubbles.
- **Timeline edits** (`Sim.Timeline.cs`, right-click a keyframe): Merge (two
  keyframes at one pose), Force FK (the span moves in joint space; only its
  keyframes are solved) and, on a placed saved path, Unwrap path.
- **Typed-in joints** (Properties › FK on a keyframe): kept as typed (`Waypoint.JointsSet`, saved as
  `joints_set`); the bake does not re-solve them by IK. When the path arrives at the same arm pose a whole
  turn away (J6 typed as -20° but reached at 340° after turning past 180°) the keyframe takes the path's
  value; any other configuration (wrist or elbow flipped), or an IK failure next to such a keyframe, moves
  that span in joint space, as Force FK does. Moving the keyframe by gizmo or the IK fields clears it.
- **Joint limits** come from the URDF. The i3 / i5 / i5L / i10 files hold the owner's arm's ranges:
  J1 ±350°, J2 ±180°, J3 ±300°, J4 / J5 / J6 ±350° (the iS7 file: ±360° on all). Placed saved paths show as a named bar; clicking the bar or
  one of its keyframes selects and drags the whole clip.
  Reset Path Curve: the spans either side of the keyframe (or of its pause)
  go straight again, bend handles at thirds of the lines to the keyframes
  before and after, on the points inside a pause (`/api/reset_curve`).
- **Pauses** (`Sim.Pauses.cs`, `TimelineControl.Pauses.cs`): keyframes in a
  row at one pose. Inside a pause the bend handles sit on the keyframes; the
  first keeps the bend in from the keyframe before, the last the bend out to
  the next. Adding or pasting a keyframe at a neighbour's pose (copy the middle
  point of three, paste it later) splits that bend around the new stop, so the
  path keeps its shape; deleting either keyframe fuses it back. The timeline
  draws a pause as one block (its length, the keyframe count past two); hovering
  opens it to show its keyframes. Clicking the block (or the pause in the 3D
  view) selects its first keyframe in chain mode: dragging it in time or in 3D
  moves the whole pause. A keyframe clicked inside the opened block moves alone;
  moving it off the pause (gizmo or Properties) asks Break pause (keep it there),
  Move all (the rest follow, the pause stays) or Cancel (back where it was),
  `/api/pause_break`.
- **Timeline scroll bar**: with more than 3 lanes (the Arm row counts as 2),
  a vertical scroll bar shows right of the rows; the wheel over the names
  scrolls them too. The header counts the tracks.
- **Undo** (`Sim.Undo.cs`): every action is one step. Each POST route (and
  each gizmo drag, on release) compares the state with the last step and adds
  one when it changed, so edits that forget `PushHistory` still undo. The state
  is the waypoints (handles, times, profiles, Look At, hand-set frame times),
  objects with their cameras, tracks, the arm base, the Sim Arm Cursor's Look
  At and Camera, the arm collider and the saved points. Baked spans are kept by
  curve signature: undo puts back each span's frames and times instead of
  showing the undone state's frames. A bake is never a step.
- **Speed track** (`Sim.Speed.cs`, `TimelineControl.Speed.cs`): the lower
  half of the Arm row (one label covers both). It draws the speed as one
  line from rest through the middle of every baked hop back to rest (the
  smoothed path buffer changes speed gradually, not in steps), or the planned
  shape dashed before a bake, and two yellow
  arrowheads per span: ▶ where speeding up ends, ◀ where slowing down
  starts. Hover a span for its cruise speed, acceleration and deceleration
  (m/s, m/s², over how many seconds, from / to what speed). Dragging an
  arrowhead turns the span's profile into **Speed points** with the ramps
  where you put them (`speed_a`, `speed_d`, fractions of the span, so they
  follow the keyframes); the ramps run from rest at the path's ends and next
  to pauses, else from / to the mean speed of the two spans at that keyframe.
  Bake (and every timeline change) spaces the frames from this speed.
  Right-click a span for its Transition (below) and Linear speed…. Manual
  spans are greyed out and their arrowheads don't move. Each inner keyframe
  has a **Smooth block** (labelled "smooth", dashed when off): drag its ends to set the range
  (strength stays, 100 % for a new one), right-click for Smooth… (strength
  and range, previewed as a joint-speed graph) or Remove smooth. Smooth
  re-times the frames either side of the keyframe and blends the joints
  across it with a quintic; it is kept as a setting of the keyframe and
  applied again whenever the frames are re-spaced (off next to a Manual
  span).
- **Transitions** (how a span's sample frames are spaced in time). Every
  profile but Manual spaces the frames again whenever the timeline changes
  (a keyframe dragged, added, deleted or re-timed).
  - **Auto** (default; files from before profiles open as Auto): constant
    speed, with speed-up from rest over "Speed up / slow down" seconds (Path
    Bake tab, `end_decel_s`) at the path's start and after every pause, and
    slow-down to rest before every pause and the path's end. A pause is two
    keyframes in a row at one pose. With "Carry speed through keyframes"
    (`flow_timing`) the speed at every other keyframe is the mean of the two
    spans' speeds, so it doesn't jump. Both settings only act on Auto spans.
  - **Linear**: frames evenly spaced in time, no ramps.
  - **Manual**: frames stay at their path times whatever happens to the
    keyframes (a frame left outside its span turns red and blocks runs).
    Switching to Manual keeps the frames where they are; frames a bake adds
    get even spacing and then stay. Saved as `manual_times`. Only Manual
    frames can be dragged on the timeline.
  - **Speed points**: the arrowheads' trapezoid (above).
  - Ease / Sine / Cubic in, out, in-out, and **Custom…** (a two-handle curve
    of progress over time).
  - Auto's ramps and the Speed points' ramps are sine-shaped (smooth start
    and end of each ramp). The arrowheads of the Ease / Sine / Cubic and
    Custom profiles show roughly where their speeding up and slowing down
    are; dragging one switches the span to Speed points.
- **Look At Live Tracking** (Real Time Motion tab): pick "Primary target" (the camera
  script's primary target) as a Look At target and tick Live Tracking. Spans whose two
  waypoints both look at it are re-aimed at the target where it is now: in
  Simulate by an aimer on the baked joints, and on the real arm by streaming
  the path from the app (`trackJoint` every 20 ms, kept a few points ahead
  using `getTrajectoryQueueSize`) instead of the controller's path buffer.
  Upload opens the stream's own connection when Sender is "Own connection";
  Start needs the arm on the first point; Pause stops a stream. Repeat
  (∞ included) streams on without stopping when the path ends where it starts
  (within 0.5°), holding the last pose through the Delay; any other path plays
  once. In Simulate such a path also loops on without the aim jumping back to
  the bake. The Look At panel shows how far the aim turned from the bake and how
  far it lags. Checked against a fake controller only.

Repeat and Delay (under Simulate / Run) are saved in the `.arcspath`
(`"repeat": {"loops": -1, "delay": 0}`, -1 = ∞) and set again when the file is
opened; files without them open with 0 / 0.

### Camera scripts

An OpenCV camera's *Script* list has the scripts in `user_files/cam_scripts`: the six default ones first, then your own, then
*Open file…* (copies a script there). A `.py` file dropped on *Script*, or on *Use OpenCV script* (which it switches on), does the same. Defaults (`CamScripts.cs`), named after what they do and the camera they need:

| | Webcam | Orbbec 335 | RealSense D435i |
|---|---|---|---|
| **Face track**: follows a face (click one to follow that one; the others are plain targets) | distance from the face's size | depth | depth |
| **Click track**: follows whatever you click or drag a box around | typed distance, corrected while the arm moves the camera | depth | depth |

What is followed is the primary target (Look At > Primary target). Each is a few lines around the `tracking/` folder beside it:
`camera.py` (opens the camera in a thread of its own and says in the picture what it is trying or why there is none),
`faces.py` (YuNet), `clicks.py` (optical flow, held to the picture of the box as it was clicked, which also finds the object
again after it was hidden), `place.py` (3D).

- **Which camera**: Device; "Auto" is the first Orbbec / RealSense, or webcam 0. An Orbbec (335 and the rest of the 330 series, Gemini 2, Femto,
  Astra) is opened with OpenCV's own Orbbec backend, then pyorbbecsdk (loaded first, the script froze after one frame on the
  owner's Gemini 335), then as a plain webcam. A RealSense needs `pyrealsense2`, which `build.bat` installs.
- **HFOV / VFOV (deg)**: the picture's field of view, which turns pixels and depth into places in the scene. Filled in from the
  script's own `HFOV` and `VFOV`: 86 x 55 for the Orbbec scripts (Gemini 335), 69.4 x 42.5 for the RealSense ones (D435i), both
  the data sheets' for the 16:9 colour picture, and once the camera is open the values it tells itself; 70 for webcams (type
  yours), where VFOV follows HFOV. What is typed wins; an emptied field takes the script's again; another script starts afresh.
- **Webcam faces**: the distance comes from *Face width*. Type how far your face is in *Real distance (m)* once, and the
  width is worked out from it (the field empties itself).
- **Webcam clicks**: a click asks how far the object is. When the arm carries the camera (make the Camera object a child of the
  arm's cursor) and the object stands still, it is seen from several places and its real distance comes out of that; when the
  object itself moves, its size in the picture tells how much nearer or farther it went.

Checked with drawn pictures and stand-ins for the cameras' libraries only. With the drawn pictures, a distance typed 0.3 to 0.4 m
wrong at 0.9 m came down to about 3 mm once the camera had moved around, and to 30 to 40 mm with a field of view 8 to 10 degrees off.

**Writing one**: `user_files/cam_scripts/README.md`. A script's `inputs` show as fields under it in the Camera component,
read like the inputs of program blocks (`12` a number, `cup` or `'12'` a text, `[1, 2]` a list; empty = the default), kept in the
camera object by name (`camera.inputs`), so scripts with the same field share it (not HFOV / VFOV). A target is `[x px, y px, depth m]` unless
`target_space` says "camera" or "world" (metres); the app places it with HFOV, VFOV and where the camera was when the picture was taken
(`Sim.ScriptTargets`; `Camera._place` in exported programs), so an arm that carries the camera doesn't shake it. `ask` opens them in a pop-up. `app` tells every script where
its camera is, what the arms do and the time. Programs exported to Python pass both on as well; nobody clicks there, so use Face track in them.
`orbbec_face_track.py` is now "Face track Orbbec 335" ("... Orbbec 330" and "... RealSense D400" became 335 and D435i): saves with an old
name open the new one, and old files left in a dist aren't listed. `user_files/paths/Face track home.arcspath`
uses it: two Home-pose keyframes with Look At Live on the Primary target from an Empty at the cursor, Repeat ∞, and the Orbbec as
a free Camera object right of the arm base (move it to where the real camera stands). More examples: `docs/examples/cam_scripts/`.

The bar of Saved Paths is the handle between the two lists of Bookmarks: drag it up or down to share the height
(`bookmarks_split`). Bookmarks › Saved Points always starts with two built-in points that can't be
removed: **Real pose** (orange; Go (→) moves the sim arm to the real arm's current
reading, greyed out while offline) and **Home**. A point's → follows Jog Mode: blue
in Sim, a click puts the sim arm there; orange in Real, the real arm moves there while
the button is held (`/api/point_go` with target `real`, released by `/api/move_release`)
and stops when it is let go. It is the same joint move as Move, at the Move to Pose speed,
and off whenever Move is off; it doesn't move the sim arm, and jogging doesn't re-aim it.

The floor and its grid are left out while the eye is under them (a white
outline of the floor shows instead): the world view checks only when its camera
moves (orbit, pan, zoom, view cube), a camera pane only when that camera moves.

Audio tracks: Add › Audio Track adds one under the timeline's rows (♪ Audio N;
✕ removes it, + adds .mp3 files at the playhead, one after another). Dropping
.mp3 files from Explorer onto the timeline puts them where they are dropped, on
the audio track under the pointer (a new track when there's none). Each clip is
a block showing its waveform (decoded with NLayer, scaled to the file's loudest
peak): drag it to move it (also onto another audio track), drag its ends to trim
it (never past the file's length), right-click for Copy / Cut / Paste / Delete.
Clips snap to the grid. Imported files are copied into `user_files/audio`; the
tracks live in the document's `tracks` (`aud_...`, clips {t, start, len, dur}),
so they save, load and undo with it (`/api/audio`, `Sim.Audio.cs`). The audio is
not played back yet.

A placed saved path is a solid block with its name on the Arm track; hovering it
(or dragging / selecting it) opens it up see-through to show its keyframes and
frames.

View › Fullscreen (F11; Esc or F11 leaves) is true fullscreen: it covers the
Windows taskbar and the title bar. View › All collision boxes outlines every
enabled collider (the arm's hulls and each object's boxes / spheres,
`/api/show_colliders`); off, only the collider whose panel is open shows, as
before.

Preferences › App (`AppLimits.cs`) caps what the app uses, with a live readout
of memory, CPU and threads: the 3D view / sim camera pane frame rate (60; it only
draws on change), a lower rate while the window is in the background (10;
nothing while minimised), the live camera readers' frame rate (30, passed to
`webcam_proc.py`), CPU cores (processor affinity, 0 = all), process priority,
thread-pool size (never under 8), and a .NET heap cap / low-memory mode, which
apply at the next start (the exe starts itself again with
`DOTNET_GCHeapHardLimit` / `DOTNET_GCConserveMemory`; graphics drivers and
Python camera processes are not counted). Measured in the cloud container
(software OpenGL): about 550 MB and 15-20% of one core idle, 650 MB and 2.3
cores during Simulate; capped at 20 fps on 2 cores, about 1 core.

Every Camera component (Sim, USB, OpenCV, Sony) has a Marker list: None,
Crosshair, Centre dot, 2x2, 3x3 (thirds), 4x4, Golden ratio, Diagonals, Safe
areas (90% / 80%). The marks are drawn over that camera's view in the camera
pane, fitted to the picture (`Controls/CameraMarkers.cs`, camera key `marker`).

Native window controls: left drag orbits the 3D view, right / middle drag pans,
the wheel zooms. The real arm is drawn in its meshes' own Collada colours
(AUBO orange and black, as Viser showed it); the Sim arm stays see-through
blue. The move gizmo has a small square between each pair of
arrows to drag on that plane. In Objects, the Aubo Arm lists its Sim / Real
Arm Cursors (↳, "Robot Not Connected" while offline) and what rides on them, a gimbal lists its Sim (and, while
reading, Real) Gimbal Cursor, and dragging a row onto another parents it to
that row (onto empty space: no parent). Over the timeline the wheel scrolls sideways and Alt+wheel
zooms; the bar under the lanes scrolls too. The bar between two panels
gives one of them what the other loses; hiding the speed graph (View menu) gives its room to its neighbour. Timeline Mirror (⇋ in the timeline
header) appends the path, or the selected keyframes, played back from the
playhead (`/api/mirror_path`; the copies bake again rather than carrying
mirrored frames).

**Moving panels** (`Controls/DockArea.cs`, `MainWindow.Dock.cs`): the window has three
columns, each with any number of rows, and each row with one or more panels side by side: Scene List, Camera View,
Main View, Object Properties, Timeline / Program, Speed
Graph, Move Control (robot status, Move Robot to Pose, voice control), Play
Control and Emergency Stop. Drag a panel by its header. Blue shows where it will land, and white borders show the three columns, the one it lands in thicker. If the other panels close up after the move, blue marks the spot at the mouse:

- near the top or bottom of another panel: a row of its own above or below that row;
- near the left or right side of another panel: beside it, in the same row;
- at the left or right edge of the window, or between the two other columns, when that column is empty: the column opens again;
- on the middle of a panel, or outside the window: a window of its own. Dragged by its header (not its
  title bar) it snaps in again; closing it puts it back where it was. Shortcuts work there too.

Esc cancels a drag. The bars between rows and between the panels in a row resize those; the
edges between the columns (white while dragged) always resize the whole column.
Main View's column takes the width the others leave.

**3 columns or 3 rows**: Layout > Format > "3 rows" turns the layout into its transposed form: three
rows from top to bottom, each with any number of panels side by side, and there with any number on
top of each other. The edges between the rows then always resize the whole row. "3 columns" turns it back. Every
panel stays as near its place as the other base allows (`DockArea.OnBase` tries every way to cut the window and
takes the one that moves the panels least); a layout that only fits one of them doesn't come back exactly. The
ticked entry is the format in use. A saved layout keeps its base, shown by the icon before its name.

**Adding and deleting panels**: the × at the right of a panel's header deletes it, after a
question. Layout > Add panel brings a deleted one back where it was, or adds one
more of a kind that is there already, up to nine (a Main View or Camera View beside the one there, others under it). Panels of the same kind show the same: what
is edited, typed or switched in one is in the others too, and all Main Views share one
camera. Only the tab, zoom and scroll position are each panel's own
(`MainWindow.Sets.cs`). View > Speed graph hides or shows the speed graph
without asking. Layout > Reset layout goes back to the chosen layout, as it was shipped or saved.

**Default layouts**: Default, Program, Align Left, Align Right, Z and Z Reverse come with the app
(`backend/layouts.json`, replaced by each build; to add one, copy its entry there from `layouts` in a `settings.json`). They
can't be deleted or saved over. The tick shows the layout chosen last (`settings.json`, `layout`).

**Saved layouts** (`MainWindow.Layouts.cs`), under a line below the default ones: Layout > Save layout… keeps the panels' places, sizes, duplicates and own windows
under a name (`settings.json`, `layouts`). Click the name in the menu to use it, or the "-" beside it to delete it.
The main window itself stays where it is.

**The layout is saved by itself** a moment after each change: places, sizes, duplicates,
deleted panels, the panels' own windows and the main window's size and place
(`settings.json`, `dock`).

**Emergency Stop** (by default one on each side, over Move Control and over Play
Control): always the same height. Dragging a bar beside it resizes the panels above and below and moves it along;
its own window only gets wider. Deleting the last one says so first.

**Move Control** (by default at the bottom left): the robot status, Move Robot to Pose, Voice Control and Phone Control,
spaced equally over its height.

**Play Control** (by default at the bottom right):
Bake (in program mode the log), the Sim / Real tabs with Preview, the play buttons, Repeat and Delay, spaced equally over
its height. By default the emergency stops reach up to the top of the timeline.

**Sim / Real tabs** (Play Control, over the play buttons): the arm that plays,
for the timeline and for programs; the Program panel's switch shows the same
choice. Jog Mode is separate: jogging can stay on the sim arm while the path runs
on the real one, and the other way round. On Sim there are four: step back, play /
pause / resume (grey), step forward and stop. Step forward plays the path to the
next keyframe and pauses there (from the start when nothing plays); step back
plays it backwards to the keyframe before, and is dark at the first one
(`/api/sim/step`, `dir` 1 / -1). A step on from the last keyframe begins the next
repeat, if one is left; play starts over there. Without an arm path the
animations' and gimbals' keyframes count. On Real it is Upload, Move
to start (hold), Run on robot, then Stop; Clear drops the uploaded path. In program mode the row holds the program's step back, play, step forward and stop. The tabs can't be changed during a run,
follow a run started by a key, the controller or voice (a single voice move leaves them alone), and go back to Sim when
the robot disconnects or after an emergency stop. The controller's run button (Y)
runs on the arm the tabs are on. While a path or program runs on the real arm,
jogging it does nothing.

**Preview** (checkbox right of the Sim / Real tabs; hint "Runs path at constant
speed with no pauses"): ticked, Simulate plays and Upload sends the arm's path
at Robot Settings > Preview speed, without its pauses. A sim preview leaves the
playhead, animations, gimbals and Live aim alone, as their times no longer
match the path. The switch labels in the 3D view's top right box are all white.

Move Robot to Pose (hold) sends one `moveJoint` at AUBO's own defaults (60°/s,
80°/s²), scaled by the controller's speed fraction, which is the teach pendant's
speed %. The blue slider under Move shows and sets that same % (`/api/speed_fraction`,
read every 0.5 s, so a change on the pendant shows here too); the app no longer
writes a speed on connect or on Move (the Speed override key changes it only
while held, in red). Path runs, Live streams and game-controller
jogs need 100% for their timing: they remember the pendant's value and put it
back when they end. Releasing Move decelerates at the move's own acceleration
(`stopJoint`, then wait for `isSteady`, then `clearPath`) instead of a quick
`stopMove`, and press / release go through one ordered command lane per arm, so
a short click can't jerk the arm or let the stop overtake the move.

Arm state: the real-arm thread reads AUBO
`RobotState` every 0.5 s (`getRobotModeType`, `getSafetyModeType`, `isPowerOn`,
`isCollisionOccurred`, `isSteady`, `isWithinSafetyLimits`, speed fraction) into
`real.arm_state` in the status and `/api/arm_state` (`state`: operational /
emergency_stop / collision / error / the robot mode). `/api/arm_manage {action}`
calls `RobotManage`: `unlock` (`setUnlockProtectiveStop`, clears a collision or
protective stop), `reset` (`restartInterfaceBoard`, after an e-stop / fault),
`poweron`, `startup`, `release_brake`, `lock_brake`, `poweroff`; refused while a
run or Move is active (no buttons for these yet). The row at the top of
Move Control shows the state: green = OK (operational, or idle with a normal
safety mode), red = emergency stop, orange = anything else (collision /
protective stop, fault, powered off, booting...), grey = not connected; the robot
and safety modes are on its right. It replaces the old "Robot not connected"
warning in the 3D view's top right box. Tested against a fake controller only.

The arrows button right of Move (hint "Auto level (Hold)") is Auto level (hold, like Move): `/api/level_ee` ->
`Sim.LevelRealArm` turns the real arm's J4 to the End Effector Level (below),
the other joints as read; refused past 120 deg of J4 turn.

Preferences > End Effector Level (`ee_level_j4_deg`, default 0, `Dialogs/PreferencesWindow.EeLevel.cs`)
is the J4 Auto level turns to, drawn as the angle of the tool's line (owner's rule):
0 = line forwards (right), 90 = up, -90 = down, -180 to 180. A side view of the last
three joints turns with it (drag anywhere on it, Shift for 0.1° steps, or type in the
box at the end of the line); Cancel / Confirm beside OK, nothing saved before Confirm.
`Sim.LevelJoints` (also for calibration) sets J4 to the value exactly; J1-J3, J5 and J6
stay as read, nothing is added for them. Checked against a
small fake controller (moveJoint changes J4 / J5 only, release stops).

The 3D view's gizmo shows move arrows and rotate rings together (no key
picks one). A selected waypoint shows its Bézier handles
and the far handles of its two spans; handles that sat on their waypoints
(keys added at one pose) unfold to thirds once the waypoints move apart.
Imported meshes (STL, plus FBX, OBJ, glTF, PLY, DAE and 3DS read through
Assimp, `MathUtil/MeshFile.cs`, whose native library ships in backend\native) are
centred and, past 2 m across (mm CAD), scaled to 0.25 m, as in the Python app.

Numbers built in-process are `JsonValue<int>` / `<float>`, which `(double)node`
rejects: read them with `Sim.Num` (the window read every waypoint index as 0).

Avalonia colours with alpha are `#AARRGGBB` (not CSS `#RRGGBBAA`).

Colours of the window: neutral greys (panel `#242424` on `#1b1b1b`), text `#dedede` rather than white, so the contrast
(about 11.6:1) stays easy on the eyes over a long session, blue `#5791db` = sim, orange `#d98a45` = real. The phone app
has its own darker, stronger set. Buttons are dark with a coloured outline and a weak light from the top left
(`App.axaml`, `ButtonLight.cs`).

## Testing

Built and checked on Linux (the Windows app cross-built with
`EnableWindowsTargeting`): waypoints, bake, Simulate, upload / run against a
fake ARCS controller, page and 3D view in headless Chromium. Not yet run on
Windows hardware. Program mode has only run on the sim arm and the fake
controller, not on a real arm.

Native window on Linux: run under `Xvfb :99` with Mesa (`DISPLAY=:99 dotnet
bin/Release/net8.0/ArcsSimulator.dll`), drive it with `xdotool`, screenshot
with `import -window root`. Avalonia refuses llvmpipe by default; the app sets
`GlxRendererBlacklist` empty so software GL works. `dotnet publish -r win-x64`
cross-builds from Linux. Check the dist layout on Linux with a `linux-x64`
single-file publish copied into a folder with `backend/` and `user_files/`
(no repo above it), run there with `--web`.
