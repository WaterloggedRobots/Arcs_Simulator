# Sandbox

**A 3D sandbox for planning, validating and running robot motion paths — and for designing camera moves shot by a real arm.**

Sandbox is a robot motion-planning workspace. You build a move in a 3D simulation, check it against real joint limits and speeds, then upload and run it on the physical arm. Everything a move needs — waypoints, saved poses, reusable path blocks, camera recording and target tracking — lives on one timeline and one 3D scene.

---

## Table of contents

- [What Sandbox is for](#what-sandbox-is-for)
- [The main window at a glance](#the-main-window-at-a-glance)
- [Basic controls](#basic-controls)
- [List of Elements](#list-of-elements)
  - [3D objects](#3d-objects)
  - [Waypoints](#waypoints)
  - [Bookmarks and saved points](#bookmarks-and-saved-points)
- [Control panel](#control-panel)
- [Path baking](#path-baking)
- [Simulate and Run](#simulate-and-run)
- [Timeline](#timeline)
  - [Linear speed](#linear-speed)
  - [Transitions](#transitions)
- [Saved paths](#saved-paths)
- [Object properties](#object-properties)
- [Components](#components)
  - [Camera](#camera)
  - [Look At](#look-at)
  - [Offset](#offset)
  - [Collider](#collider)
  - [Animate](#animate)
- [Gimbal (DJI RS4)](#gimbal-dji-rs4)
- [Miscellaneous features](#miscellaneous-features)
- [Language](#language)
- [Game controller (Xbox / PlayStation)](#game-controller-xbox--playstation)
- [Steam Deck edition](#steam-deck-edition)
- [Feature map](#feature-map)
- [Current limitations](#current-limitations)
- [Project layout](#project-layout)

---

## What Sandbox is for

- **Plan a move in 3D.** Lay down waypoints by hand in the simulator or by capturing poses from the real arm, then shape the path with Bezier curves.
- **Check it before you shoot or run it.** Baking samples the path, verifies every sample point is a reachable pose, and flags speed problems — so a bad move is visible before the arm ever moves.
- **Run it on the real robot.** Upload the baked path, move the arm to its init pose, and run. Simulate and Run are two separate steps by design.
- **Reuse work.** Saved points and whole saved paths can be stored per project or globally, then dropped onto any timeline.
- **Add cameras and targets.** Cameras can be simulated, USB/OpenCV or Sony, each with its own record track. A Look At component keeps the arm aimed at a designated object along the path.

---

## The main window at a glance

| Panel | What it does |
| --- | --- |
| **Main View** | The 3D world. Robot, objects, waypoints and paths, plus camera previews. |
| **List of Elements** | Every waypoint, bookmarked pose and 3D object in the scene, in tabs, with per-item and global visibility toggles. |
| **Control Panel** | Bake, simulate, run, and hand the real arm over to the simulator's pose. |
| **Timeline** | The move over time: an arm track and a camera track, with waypoint frames and generated sample points. |
| **Speed Graph** | How fast the arm travels along the path. Each speed is a straight-line fit through the last 0.2 s of the arm's positions (a difference of two readings 50 ms apart swung with network timing and repeated readings, and held its last value through a gap: steps and plateaus). The vertical axis fits the fastest sample on the graph, so the whole line always shows (it squeezes down instead of running off the top). Its **Export** downloads `speed_export.json`: the Sim and Real EE speed samples, the bake's overspeed report (also written as `exports/bake_overspeed.csv`) and each gimbal's frames and pose every 0.1 s, plus `gimbal_runs`: each gimbal's last real run, ten samples a second (path time, the track as played, the reading, the J1 speed sent, the handle's tilt), with the way it was driven and the driver's longest gap between speed commands. |
| **Object Properties** | Transform, joint poses and components for whatever is selected in the world view. Every number field can be typed in or **scrubbed**: drag its label left or right (Shift ×10, Alt ×0.1); the change is applied when you let go. |

---

## Basic controls

- **Left-click drag** in the 3D view to orbit the camera around the scene.
- **Right-click drag** to pan.
- **Select the EE controller** — the simulator's robot cursor — to bring up a transform gizmo.
- **Drag the gizmo axes** to move and rotate the robot pose. Inverse kinematics is solved in real time; if IK fails, the robot freezes until a solution is found again.
- **Switch axes mode** between *world axes* (absolute positional changes) and *local axes* (changes relative to the current end-effector pose) World axes stay world-aligned while Look At turns the Sim Arm Cursor (they used to turn with its aim).
- **Ctrl+click** adds an item to the selection (or takes it out), **Shift+click** selects a range, in the lists and in the 3D view alike (objects, the Aubo Arm, the Sim Arm Cursor, a gimbal, waypoints). With two items selected, a yellow dotted line joins them and Properties shows the distance between them (x, y, z and straight).

---

## List of Elements

The elements list shows everything present in the scene, grouped into tabs:

- **Waypoints** — points that build the robot's motion path
- **Bookmarked positions** — saved important poses
- **3D objects** — imported and primitive geometry

Add items with the **+** button in the relevant tab. Each item has its own visibility toggle (the **eye** button), and there is a global "toggle all" control. Item counts are shown per tab.

### 3D objects

- The simulated robot appears as the **Sim Arm Cursor** — the draggable handle that stands in for the real arm's end effector.
- **Aubo Arm** is the robot base, shown as a blue marker at the foot of the arm. The **Sim Arm Cursor** and, while the robot is connected, the **Real Arm Cursor** sit under it in the hierarchy, each with a dot in its colour (blue Sim, orange Real), as a gimbal's **Sim / Real Gimbal Cursors** have. Select it to get a gizmo at the base, or type its position and rotation in Properties: both the real and the sim arm move with it, and the Sim Arm Cursor keeps its joint angles. IK values, MoveL targets and the IK fields stay relative to the arm's base, as on the teach pendant; saved points (Bookmarks) always move with the arm. After a move, if there are waypoints, the app asks whether they should **move with the arm** or **stay in place**. Waypoints that stay turn red and lose their joint angles; the next bake solves them again and turns each one white once IK is found. The base pose is saved with the project and can be undone (together with the waypoint choice).
- **More Aubo Arms.** *Add object > Aubo Arm* adds another arm, named **Aubo Arm 1**, **Aubo Arm 2** and so on, placed beside the last one (the first arm keeps the name **Aubo Arm**). Each arm has its own base, Sim and Real Arm Cursors, IK (relative to its own base) and waypoints. Objects, cameras and saved paths are shared, in one world frame. Saved points are shared too, but relative to the base: each one is drawn once in front of every arm, and going to it moves the active arm to its own copy. Selecting an arm's cursor or base, clicking its timeline row, clicking one of its waypoints, or picking it in *Preferences > Robot Settings* makes it the **active arm**, named in brackets in the Waypoints header. The Waypoints list shows every arm's waypoints, each arm under its own name, and the **+** buttons add to the active arm. Double-click an arm in the object list to rename it; select an added arm and press Delete to remove it (the first arm stays). Bake, Simulate and Run work on every arm that has a path, on one clock.
- Add simple primitives, or import custom **`.stl`** meshes to build a simulation environment around the robot.
- **Empty** objects are drawn as grey, see-through waypoint markers (sphere with forward and side arrows), so their orientation is visible.
- Add advanced objects such as **cameras**, to reproduce a real camera's position in the simulated world. A new Camera object starts at rotation 90 / 0 / −90 (rx / ry / rz), looking along +x (the world's front), level.
- Add a **Gimbal** to drive a DJI RS4 gimbal over CAN from the timeline (see [Gimbal (DJI RS4)](#gimbal-dji-rs4)).
- **Real side.** What rides on the Sim Arm Cursor (its children, at any depth) is mirrored onto the **Real Arm Cursor**, under the same hierarchy: each object keeps, relative to the real cursor, the transform it has relative to the sim cursor, so it shows where it really is on the real arm. While the robot isn't connected, the real side hangs on **Robot Not Connected**, an empty placed on the Sim Arm Cursor, so both sides overlap.
  - An object with a Sim / Real pair (a gimbal) puts its real cursor there: the **Real Gimbal Cursor** is listed (and drawn) on the mirrored gimbal, posed by the angles read; objects on the Sim Gimbal Cursor (its Camera) mirror onto the Real Gimbal Cursor's camera. Not on an arm, a gimbal keeps its Real Gimbal Cursor under itself as before.
  - Every other object gets a **ghost**: the same shape, half as opaque, listed in grey italics. Ghosts hold a transform only (no components). Select one to see its world or local transform (the Local / Global switch) in Properties, read only: it follows its sim object, never the other way round.
  - *Preferences > Simulator > Ghost Models > Ghosts on the real side* turns the ghosts off; the Real Gimbal Cursors stay (directly under the Real Arm Cursor or Robot Not Connected).
  - Snapping the sim arm to the real pose (the Snap prompt, the *Real* Sim Go pose, a run's end, start-up) also snaps every gimbal: its Sim target becomes the angles read. A gimbal that isn't reading yet (at start-up and on reconnect the arm usually connects first) takes its first reading in the next 30 s.
- **Parent hierarchy.** Objects can be parented to one another so a child moves with its parent. This is how you bind objects to the end effector — an EE-parented camera, for example, follows every move the arm makes.

### Waypoints

Waypoints are the points that define the robot's motion path in 3D space. They can be added from two sources:

- **From the real robot pose (orange)** — capture where the arm physically is. Good for finding a shot on set.
- **From the sim bot pose (blue)** — capture where the simulated arm is. Good for defining positions inside the simulator.

Both control styles switch freely, so you can set some points on the real arm and others in the simulator within a single path.

**Why curves instead of hand-dragging.** Recording a genuine hand-drag would mean capturing a point every few milliseconds — well over 200 points for a simple path — which also records every hand tremor and every wobble in speed and timing, and leaves 200 points that each need fine-tuning. Sandbox solves this with **Bezier curve path design** instead:

- Click a waypoint to reveal its curve handles: the two of each span it ends (four for a middle waypoint).
- A span between two waypoints with the same pose (a pause) has its handles on the waypoints; move one of them away and the span gets handles at its thirds again.
- Drag the handles to shape the path between waypoints.
- The result is a clean, smooth curve that stays easy to adjust — nudging one waypoint does not distort the whole move.

### Bookmarks and saved points

**Saved points** store important poses for the sim bot to return to.

- Add them with the same logic as waypoints (real-arm pose or simulator pose). Either way the point stores the **arm's end effector** (its flange) and joints, so a point from the sim arm and one from the real arm in the same pose are the same point; going to a point puts the end effector there. (Points from the sim arm used to store the Sim Arm Cursor, which sits 5 cm out from the flange or wherever its gizmo was dragged.)
- Click the **arrow** button to teleport the sim bot straight to that pose.
- Two poses are provided by default: **Home pose** (the right-angle pose) and **Real pose** (where the real arm currently is).

In the 3D view, **saved points are pink** and **waypoints are white**; the arm's forward direction and right-hand direction are shown for orientation.

Bookmarks can be stored **locally per project** or **globally** so they are shared across multiple files.

**Saved path video hint.** Hold the pointer over a saved path in the Bookmarks list, or over a placed saved path's bar on the timeline, to see a short looping clip of the arm moving along it. The clip is made when the path is stored: the baked path is replayed on the sim arm and the 3D view is recorded from the world view's camera, then kept as a small animated GIF (rendered at 320 × 200, stored at 160 × 100 with one shared palette, up to 48 frames, typically under 100 KB; `user_files/path_previews/<path id>.gif`); it takes a few seconds, and the hint says *Recording the preview…* meanwhile. Deleting the path deletes its clip. When there is none (the path wasn't baked when it was stored, no 3D view was open, or a render failed) the hint says *No preview available*.

---

## Control panel

| Control | Function |
| --- | --- |
| **Move real robot to sim bot pose** | Sends the real arm to wherever the simulator's cursor is. Linear speed is adjustable in Settings. |
| **Auto level** (refresh icon, right of **Move**) | Hold it, like **Move**: tilts the real tool straight down, the controller's **rx 3.14, ry 0**, by turning **J4 and J5 only**; J1–J3 and J6 stay as they are, so the heading (rz) stays about the same (within a few degrees). Letting go stops the arm; hold until it stops, or it is left part-way. The AUBO wrist is offset, so the tool tip moves a little (typically 15–60 mm for a 10–30° tilt); the status line gives the tilt, the pose it ends at and how far the tip moves. Refused when J4 / J5 alone can't point the tool down there, or it would take them out of range or turn them more than 120°. Needs the robot connected. |
| **Bake path** | Generates the sample points that approximate the path and validates them (see below). One click is enough: the button stays disabled until the bake has finished and the status line then gives its result (it used to answer before the bake ran, showing *Bake 0/0*, so a click looked missed). A click while Simulate or a run is active says to stop it first. |
| **Simulate** | Plays the baked path in the 3D world. It needs the whole path baked as it is now: an edit that unbakes a span (a new waypoint, a mirror, a transition: grey) turns it off until the next **Bake**, so it never plays the motion from before the edit. Paths that bake with spans too fast can still be previewed. |
| **Run** | Runs the path on the real robot (after **Upload**; **Move** first takes the arm to the path's start). The arm turns its joints exactly as Simulate shows, long way round included (a J6 turn of 300° or more stays a full turn; uploads used to take the short way between two far-apart samples). |
| **Preview** | Between **Simulate** and **Upload**, outlined in orange: uploads the baked path as a constant-speed version with no pauses (dwells and still stretches dropped), at *Preferences > Robot Settings > Preview speed* (m/s, default 0.1; joints are kept to 30 % of their speed limit, so sharp turns go slower). **Run** then plays it. A preview run never uses Live, doesn't record cameras and leaves gimbals still. |
| **Clear** | Right of **Move** / **Run** once a path is uploaded: empties the robot's path buffer and cancels the upload (back to **Upload**), without running it. For a Live run it also ends the waiting sender process. |
| **Repeatable** | Marks the motion path as repeatable *(untested)*. |

---

## Path baking

Baking converts a hand-shaped path of waypoints into a dense set of evenly spaced sample points the robot can actually follow, and checks that it is safe. It does three things:

1. **Generates sample points** to approximate the path. Points are spaced by **distance**, not time — segment timing is adjusted afterwards on the timeline, so baking does not have to be redone just to change speed.
2. **Checks reachability (IK).** Every sample point must be a valid pose for the arm.
3. **Checks speed.** Sample points must be spaced and timed so the arm never exceeds its limits.

> **Any change to the timeline, or to a waypoint's position, requires a full rebake.**

After the sample points, the bake (with **IK every 10 ms at bake** on, Edit > Preferences > Path Bake, the default) solves the arm's joints **every 10 ms** along the path for Simulate and the upload, to a tighter tolerance than the sample points. Positions and rotations there follow one smooth curve through the sample points across waypoints, aimed again where a span has Look At; a point that won't solve, or would jump more than 3° from the joints around it, is skipped, and a span keeping less than half its points uses its sample points. **The path starts from rest and slows to a stop.** When the path's first and last spans get new sample points at a bake (their first bake, or after their shape changed), the tool speeds up smoothly over the first **0.5 s** and slows smoothly to a stop over the last 0.5 s instead of starting and halting at full speed (the rest of each span runs a little faster to keep its time). Set the time in **Edit > Preferences > Path Bake > Speed up / slow down at the path's ends (s)**; 0 turns both off. It is applied once: sample points you move by hand, another transition on that span, or a later bake keep their timing. On CineRobo's figure-eight the arm used to stop dead from 41°/s at the end of the path; it now slows to rest.

**Speed and turning carry on through keyframes.** With **Carry speed through keyframes** on (Path Bake, the default), a linear span getting new sample points no longer runs at one constant speed: its speed at each keyframe is shared with the span on the other side (their average, or what that span already does: its existing sample points, 0 next to a pause, the ramp at the path's ends), still taking exactly its time. The camera's rotation between keyframes is one smooth curve through all of them, so its turning rate carries on through each keyframe too (before, each span turned at its own constant rate and the rate changed at once at the keyframe); a span that doesn't turn stays still. IK every 10 ms is solved about 500 times more precisely (to 0.001 mm), since at 10 ms apart tiny differences between neighbouring points become joint acceleration. On CineRobo's figure-eight the fastest joint's peak acceleration went from 767 to 242 deg/s² (CineRobo's own: 286), with no spikes left at the keyframes.

If a few sample points inside a span won't solve, the bake leaves them out (up to a quarter of the span's points, at most two in a row) instead of failing the span, and says how many it skipped: a little smoothness traded for a path that runs. It takes about 6 ms per point (12 s for a 17 s path); the status line shows the bake's progress (span, points solved, time), and View > Console logs each span. Spans that didn't change since the last bake keep their points.

### Bake states

Baked points are colour-coded in the 3D view:

| Colour | Meaning |
| --- | --- |
| White / grey | Not yet baked |
| Red | IK failed — pose not reachable |
| Green | Everything OK |
| Blue | Force FK mode (see below) |
| Orange | IK is fine, but the arm would be moving too fast |
| Yellow | IK checked, speed not yet checked |

### Force FK mode

Some moves care more about the **destination** than the shape of the path to it — and some waypoint arrangements are simply too complex for IK to solve reliably in between. Marking a waypoint segment **Force FK** skips sample-point generation inside that segment entirely and issues a direct **moveJ** between the two waypoints.

---

## Simulate and Run

Both actions only become available after a clean bake.

**Simulate**
- Plays the motion path in the 3D world view, up to the last gimbal frame when a gimbal's frames go on past the arm's path (the arm holds its end pose).
- **Pause** is available.
- Drag the timeline cursor to replay any part of the path.
- When it ends, the Sim Arm Cursor and every Sim gimbal go back to the pose they had before it started.

**Run**
- **Uploads the path to the robot controller first** — the arm does not move until the upload is complete. With **Smooth path upload** on (Preferences > Path Bake, the default) the points sent every 10 ms lie on a smooth curve through the path's joints (speed and acceleration have no jumps; pauses stay still, and a joint never passes the joints either side of it by more than 0.5°); off, they lie on straight lines between the sample points, as before, which made the arm's speed turn a corner at every sample point.
- Press and hold the button to move the robot to its init pose. Every Gimbal with frames moves to its initial pose (its track at 0 s) at the same time. The run only starts once the arm is there and every gimbal that reads is within 3° of its first frame (J1 and J3; J2 too unless the handle is tilted, when J2 can't be driven and is only noted); until then the button does the move phase again, and the status line says which joint is off.
- Then run the path. As with Simulate, the run goes on to the last gimbal frame when the gimbal's frames end after the arm's path (Repeat waits for them too).
- **Pause is not available** during a run, but the run can be interrupted.

**Streamed run (test script, not in the GUI yet)**: `python backend/robot_sim/stream_run.py PATH.json` (an Export or a saved project with a baked path, or `--sandbox http://127.0.0.1:5000` for the open one) sends the baked path to the arm point by point with ARCS `trackJoint` (50 Hz) instead of uploading it, so its speed and direction can change while it runs: type `f` / `r` (forward / backwards along the path), Enter or `p` (hold), `+` / `-`, a rate such as `-0.5` (path seconds per second), `b` (turn round at the ends), `q` (stop smoothly), `x` (hard stop). Speed changes are ramped (`--acc`, `--smooth`), capped by `--max-dps`, and the arm brakes to rest at the path's ends; it lags the keys by about 0.1 s plus the ramp. `--dry` runs it with a stand-in arm, `--script "0:1,3:-1"` sets rates over time; each run writes a CSV log to `exports/`. The arm is moved to the first point first (after asking) if it is more than 1° away. Not yet tried on the arm.

---

## Timeline

The timeline is where a move is timed and refined.

**Scrolling.** Track names and tracks are one scroll area with one set of scrollbars: scrolling up or down moves both together, and the names stay on the left when scrolling sideways. The time ruler stays on top however far down you scroll (click it to move the playhead). The mouse wheel over the tracks moves the playhead (Shift+wheel scrolls sideways, Alt+wheel zooms); over the names it scrolls the tracks up and down. Dragging a scrollbar only scrolls (it used to move the playhead too).

**Speed graph panel.** *Panel > Speed graph* shows or hides the speed graph under the timeline; hidden, the timeline takes its room. The choice is remembered in this browser.

**Reordering.** Dragging a keyframe or a placed saved path before or after another one reorders them: on release the waypoints are sorted by time and the path between them is rebuilt (new neighbours get fresh curve handles; bake again afterwards). A dragged key snaps out of a saved path's block rather than landing inside it, and a saved path can't be dropped inside another one.

**Mirror.** The mirror button in the timeline toolbar (right of the magnet, the snap-to-grid toggle) adds the robot's motion path mirrored about the playhead: each waypoint before the playhead gets a copy at 2 × playhead − *t*, so after the playhead the arm goes back the way it came (a return trip); the originals stay, and a waypoint on the playhead is the turning point. Put the playhead at the end of the part to mirror: it is refused while waypoints after the playhead are in the way. It mirrors the selected keyframes (2 or more; a placed saved path whole), else every waypoint of the active arm; gimbal, animation and camera tracks stay where they are. The copies' curve handles swap sides, so the curves keep their shape backwards. One undo step; bake again afterwards. The sample frames stay: the originals keep theirs and the copies get them mirrored (adding waypoints, and undo / redo, keep the frames too; only the bake state goes back to unbaked).

**Track names.** Drag the right edge of the track-name column to widen or narrow it (the width is remembered in this browser). Right of the names is a column of small **+** buttons, the same as the lists' **+**: on an arm's row, orange adds a waypoint from the Real Arm Cursor and blue from the Sim Arm Cursor at the playhead (on another arm's row, that arm becomes the active arm first); on a gimbal's row, orange inserts a frame with the real gimbal's angles and blue with the Sim gimbal's; on a camera's row, the green ▶ and red ❚❚ add a start / stop recording key at the playhead. Only tracks you added (dev mode **+** under the names) have a 🗑; camera, gimbal and Look At tracks go with their object or component.

**Arm track**
- **Diamond frames** are your waypoints.
- **Circle frames** are the sample points generated by baking.
- On the first bake, sample points are spaced evenly: with linear timing, by distance, so the arm moves at one speed through the span (samples sit every spacing step, and the last hop before a waypoint takes what is left, up to 1.5× as long; timing it like the others made a speed bump at every waypoint, and a span still timed that way is re-timed on the next bake unless its samples were dragged). Drag them to customise speed, then rebake to run the speed check again. A sample left outside its span (a waypoint dragged past it) turns red, and the path can't run: the bake fails on that span and the status line says how many frames are out and in which span, until they (or the waypoint) are dragged back inside.
- Adding or deleting a waypoint unbakes the whole path (every diamond turns white; bake again), but the sample points stay where you put them: spans that didn't change keep theirs, a span split by a new waypoint keeps the timing of the old frames inside each half, and two spans joined by a deleted waypoint keep the timing of the frames of both. Until the next bake they show as white circles. Only timing edits keep sample points: a spatial edit (moving or turning a waypoint, dragging a curve handle, as soon as it is let go, editing its pose in Properties) clears the sample points of the spans whose curve changed (they turn white with no circles, spaced evenly again on the next bake); the other spans are unbaked and keep theirs.

**Camera track**
- **Green diamond** — start recording.
- **Red diamond** — stop recording.
- Note that there is a delay in sending the command to a Sony camera, so the recorded range can differ slightly from the marked one.
- Click a key to select it (yellow outline; Ctrl+click adds or removes one) and drag to retime the selected keys (they stop 0.02 s short of the keys that stay). Delete removes them; Ctrl+C / Ctrl+X copy / cut them and Ctrl+V pastes them at the playhead, keeping their spacing, on the selected camera row or the one they came from. Tracks added with the dev-mode **+** work the same way.

**Selecting, deleting, copying and pasting.** Delete, Ctrl+C, Ctrl+X and Ctrl+V act on what is selected on the timeline after a click on it (a click in a list, in Properties or in the 3D view gives them back to that). On the arm track, Delete removes every selected waypoint (Ctrl+click several) in one undo step, and a placed saved path is removed whole when its bar is selected. Ctrl+C on a saved path copies it whole; Ctrl+V pastes the copied waypoints at the playhead, or, when the playhead's range is already taken by waypoints or sample frames, at the first free room after it (the status line says where). Animate keys and gimbal frames copy and paste the same way, on their own rows.

A **snap-to-grid toggle** (the magnet in the timeline toolbar) is available for frame placement — snap to the grid for simplicity, or place frames freely for fine tuning. A **cursor** marks the current position in time.

### Linear speed

For irregular paths that still need a constant travel speed, select a range of waypoints and apply the **linear speed** option. Sandbox measures the distance of the selected path segments and approximates the time needed for the arm to cover them at the speed you specify, setting those segments to run at a constant speed.

### Transitions

Rather than dragging every sample point by hand, you can apply a transition to control a segment's acceleration:

- **Custom drag** — shape it yourself on the timeline
- **Linear** — constant speed
- **Ease in** — slow to fast
- **Ease out** — fast to slow

Select a start waypoint, the sample points and an end waypoint, and adjust the curve between them. Transitions can also be customised with **Bezier curves** *(untested)*.

> Transitions are spaced mathematically and do not yet take path distance or the robot's maximum speed into account, so a short, fast segment can end up very fast. A safety check for this is in progress.

**Smooth…** (right-click a keyframe > Transition > Smooth…) rounds the motion through that keyframe. Where the path turns at a keyframe, each joint's speed changes within a fraction of a second (on CineRobo's figure-eight, J4 went from +20 to −30°/s in 0.2 s), and that is what the arm feels as a jolt. A small window opens above the timeline, over the keyframe, so the track stays in view:

- **Strength** (0–100 %) and **Range** (± seconds either side of the keyframe, at most half of each span next to it). Dragging either one previews at once: the moved sample frames on the timeline (blue, over a shaded window), and in the window the speed of the joint that changes most (grey before, blue after), with how far the keyframe's joints move.
- Over the range each joint follows one smooth curve (matching position, speed and acceleration at both ends of the range), mixed with the original by Strength; the sample frames either side are also moved so the tool's speed has no step at the keyframe (the keyframe and every span's end stay at their times). The arm then **rounds the keyframe a little** instead of passing exactly through it, like a blend radius: on the figure-eight, ±0.6 s at full strength cut the peak joint acceleration there by 3–9× (J4 605 → 167°/s²) and moved the keyframe's joints by up to 3.8°.
- **Apply** sets it (one undo step; the keyframe keeps the setting, saved with the project, and reopening Smooth shows it; Strength 0 removes it); **Cancel**, ✕ or Esc leave the path as it was. The path stays playable; Apply answers at once and then runs a **Bake** (with its progress in the status line) to solve the two spans' IK every 10 ms again (about 1.5 s; other spans are kept). Simulate and Run play the rounded motion; the bake's speed colours don't include it yet.
- With snap on, the range is a whole number of grid steps and the moved times land on the grid; with snap off they are rounded to 1 ms.
- It needs a keyframe with a span either side, both baked, and neither a pause.

---

## Saved paths

A **saved path** is an entire timeline segment captured as a single reusable block.

- Save locally (per project) or globally (shared across files).
- Drag a saved path onto the timeline to reuse it, or load one of the provided default paths — handy for users who just want a ready-made move.
- Saved paths and regular waypoints can be used together in the same timeline.
- Segments connected to a saved path default to **Force FK** mode, which keeps things simple for users who rely on ready-made paths.
- Experienced users can **unwrap** a saved path back into individual waypoints for detailed edits.

Hovering over a saved path reveals the original waypoints it was built from.

---

## Object properties

The properties panel shows the transform and other relevant data for whatever is selected in the world view.

**Cursors (the robot)**
- Name, EE position and rotation, and joint poses.
- Transforms are editable, and drive the simulated robot — they do not move the real arm.

**3D objects**
- Name, position and rotation (in world space, or relative to a parent if one exists), and scale.
- A reset button (↻) at the end of the position row and of the rotation row sets those values back to 0.
- When the parent has an enabled Offset component, **snap object to parent offset** appears under the rotation row. It moves the object onto the offset once and switches it to Local; it does not keep following.

**Waypoints and saved points**
- Name, the EE position and rotation needed to reach the point, and joint poses.
- Transforms can be edited to move waypoints, but not saved points.

**Angle and orientation handling** — most angle properties convert between **radians and degrees**, and orientation properties convert between **Euler angles and quaternions**.

---

## Components

Components attach extra behaviour to a 3D object — turning plain geometry into something functional.

### Camera

Adding a **Camera component** converts a 3D object into a working camera and automatically generates its view, its track on the timeline, and its properties panel.

Four camera types are supported:

| Type | Use |
| --- | --- |
| **Sim** | Preview the camera inside the simulator and rehearse the video shoot against simulated 3D objects. |
| **OpenCV** | Attach a custom Python script for USB webcams and advanced tracking — useful for vision work beyond shooting. |
| **Webcam** | Show a plain USB or built-in webcam, no script needed. Pick the camera by name in **Device** (the cameras Windows lists, ↻ lists them again; needs `pygrabber`, or `ffmpeg` on the PATH) or type its number in **Index** (0 is usually the built-in camera); changing it switches the feed at once. A number with no camera says so in the camera pane (*no webcam at index N*). Each webcam is read with OpenCV (DirectShow on Windows) in a small process of its own and streamed to the pane, so a camera that hangs while opening can't freeze the app; it records like the other cameras. A depth camera (Orbbec, RealSense) also shows up as a webcam: while an OpenCV camera's script runs, the Webcam type won't open it (opening the Orbbec's colour camera took it from the tracking script and froze the app) and says so. A webcam used by another program may not open. |
| **Sony** | Control a real Sony camera through the Sony SDK. |

Camera recording controls:
- **Record keyframes** on the timeline to define when the camera rolls.
- A **manual override toggle** records or stops independently of the timeline keyframes.
- Explicit **start record** and **stop record** buttons.

#### Script targets

An OpenCV camera script can publish targets as module variables, read every frame:

- `primary_target = [x, y, z]` — shown as a large red sphere.
- `targets = [[x, y, z], ...]` — shown as small yellow spheres.

By default each point is `[x_px, y_px, depth_m]` in the camera image, the same format as the older `tracked_cam_pos` (which is still read as `targets` when a script has no `targets`). Set `target_space = "camera"` for metres in the OpenCV camera frame (x right, y down, z forward), or `"world"` for world metres. All points are listed in the **Tracked Points** tab of the hierarchy, primary target first; its eye button hides the spheres.

A script attached from the GUI is copied to `user_files/cam_scripts/`, and that copy is what runs: a newer version of an example in `docs/examples/cam_scripts/` has to be attached again (or copied over the copy). An OpenCV camera runs only the script you attach (there is no default script any more: it used to fall back to `d435i_track.py`, which without a RealSense took the camera over whatever script was chosen). The ✕ beside the script's name in Properties removes it from the camera: the script is closed (releasing the device), the pane goes blank and the camera doesn't fall back to the default script; choose a .py again to attach one. The sandbox reloads a script when its file changes (calling its `close()` first, if it has one, to release the camera), so no restart is needed.

The live image reaches the page as a stream (MJPEG): the server pushes each frame as the camera makes it, up to 30 per second, over one connection per pane (at most 3 panes stream; others, and a camera whose stream fails, fall back to fetching frame by frame). Fetching each frame and waiting for it before asking again slowed the picture to a crawl while a run kept the browser and the server busy, even though tracking (which runs on the server) kept up.

Clicking the live image of a camera pane calls the script's `set_target(u, v)` (image pixels), and the last click is passed again on every frame, so a script should act only on a new point (`orbbec_box_track.py` does: re-boxing the same spot every frame kept its tracker from following). Clicks and boxes are printed in the console (*View > Console*), as is the Orbbec script's tracker start and loss. **Dragging a rectangle** over the live image calls `set_box(x0, y0, x1, y1)` once (a script without `set_box` gets the box's centre as a click). The pane fills its area by cropping the image's sides, so a target must be inside the visible part to be boxed.

**Orbbec box tracking** (`docs/examples/cam_scripts/orbbec_box_track.py`): drag a box around the object in the camera view; an OpenCV tracker (CSRT with opencv-contrib-python, else KCF / MIL) follows it every frame, and its distance is the median depth of the box's middle, from the Orbbec depth stream aligned to colour. The primary target is published in camera metres (`target_space = "camera"`, from the colour intrinsics), so 🎯 **select primary target** in Look At aims at it in 3D. A click boxes a square of `CLICK_BOX_PX` around the point; when the tracker loses the object the box turns red and the primary target is cleared until a new box is dragged. Install it with `pip install pyorbbecsdk2 opencv-contrib-python` (Orbbec's SDK v2 package is named `pyorbbecsdk2` on PyPI and imported as `pyorbbecsdk`; the `pyorbbecsdk` package there is the old 1.x with no Python 3.12 wheels). Without it, or with no Orbbec plugged in, it opens webcam `WEBCAM_INDEX` with no depth (pixel targets, `FALLBACK_DEPTH_M` if set). Run it on its own (`python orbbec_box_track.py`) to try it in an OpenCV window.

### Look At

*(Formerly "Tracker" / "Track Object".)* Given a target, the Sim Arm Cursor keeps **looking at** a designated object — both while you drag it by hand and along the path segments it generates. Combined with an OpenCV camera, the arm can track and centre real targets as well as simulated ones *(in progress)*.

Move the target object in the simulator and the arm's orientation follows it, so aiming does not depend on whether face detection succeeded on any given run.

> Tracking is computed from the target's position **before** baking. The arm does not follow a moving target during a run yet — live tracking is in progress.

The aiming point sits at the **Pos offset** (cursor-local) and the cursor is turned by the **Rot offset** after aiming. **Offset from tool** lists the objects parented to the Sim Arm Cursor (swappable EE tools such as a lens or gripper tip). Pick one from the list, or press the ○ button beside it and click the child in the 3D view or the object list: its **local** transform is copied once into the pos and rot offset, so that child is what aims at the target: its +z, or for a Camera object its view direction (−z, y up; copying the transform alone used to point a camera straight away from the target). Look At follows the tool: moving or turning the child on the cursor later moves the aim with it (the cursor's Look At and every waypoint's that uses that tool, worked out again on each bake). Editing the offset fields by hand drops the tool name and keeps them as typed. Waypoints added from the cursor keep the Look At target, offset and tool they were added with, so the tool can change along the path. While **Simulate** or a **Run** plays, the cursor's own Look At waits: the path's samples already carry their Look At (and **Live** re-aims them); it used to keep re-aiming the sim arm from the cursor's place whenever the target moved, so the arm stopped following the path. Select a waypoint to see its stored Look At in Object Properties (target, pos / rot offset, tool), read-only; a waypoint without one says so. The Live and smoothing settings belong to the arm, so they show only on the Sim Arm Cursor. Where a pose can be reached with a joint turned a whole turn either way (J6 at −90° or +270°), the arm takes the one furthest inside the joint's limits, rather than the one nearest its current angle (which could leave it at a limit for the rest of the path). The bake keeps every sample inside the joint limits too: a path goes from one waypoint's joints to the next the way that stays in range, even when the other way round is shorter. A sample that can't stay in range (the sim arm would stop at the limit and stop following the path) fails the bake; the bake then tries the span's waypoints once in the arm's other configuration (shoulder facing the target, solved from the home pose; a waypoint with the shoulder turned back over the base made J1 pass 180°), and keeps it if the span then bakes. Otherwise the status line names the span, the joint and the angle it would need. If a waypoint's own Look At no longer gives its rotation (its offset was changed after it was placed), the bake turns it to its aim, with new joints, and says so in the console: its span's samples were aimed while its joints kept the old rotation, and the IK of the next sample failed.

**Smoothing** (*smooth s* and *dead mm*, under the target): while Look At follows a target live (the Sim Arm Cursor's own Look At, and Live below), the target is held still while it moves less than the deadband and is then followed through a low-pass with that time constant, so tracking jitter (a camera script's primary target) doesn't shake the arm. 0 turns either off. The bake always aims at the exact positions. These and every other live-tracking value are **Edit > Preferences > Real Time Motion** (global, saved in settings.json; values saved in older projects are ignored): target smoothing / deadband / prediction (between a camera target's updates it is carried on at its speed, so the aim doesn't step at the camera's frame rate), aim deadband, aim response time, aim turn speed / acceleration, joint smoothing, joint speed / acceleration caps, aim answers per second (the streamed Run), and trackJoint's smooth / delay scales. Under each field a small grey line says what raising it does, like gear stats in a game: one word per effect with ↑ / ↓ (⇈ / ⇊ for a big change), green for a gain and red for a cost (e.g. *Target smoothing: Jitter ⇊ Lag ↑*; for the two choices, the effect of the one picked). Each field's tooltip says more; they apply at once, also during a run. **Least lag** turns the smoothing almost off (speed and acceleration limits stay), **Defaults** puts the defaults back and **Smoothest** trades lag for calm.

**Live** (tick *Live: follow the moving target during Simulate / Run* under the target; it shows only when the Look At target is **Primary target**, the camera script's tracked point: every other target is still or animated, and the bake already aims at it, so Live applies only to the spans aimed at the primary target) keeps the path as baked but aims at the target where it is *now*, for a target that moves during the shot (an object you move, an animated object, the camera script's primary target). Every frame, the cursor's place on the baked path is aimed at the target of that span's Look At and the joints are solved again; the aim turns away from the baked one at most 60° in all, and goes back to the baked aim outside Look At spans. It moves smoothly, with the Real Time Motion values: aim changes under the aim deadband (default 2°) are ignored and past it the aim follows at that distance (it never stops and waits, which followed a moving target in steps); the turn eases in over the response time (default 0.8 s), turns at most the turn speed (20°/s) and accelerates at most the turn acceleration (40°/s²); the joints follow through a filter (0.15 s, at most 45°/s and 180°/s² on top of the baked path). The joints are solved precisely (0.05 mm / 0.03°): the local IK's usual stop at 2 mm / 3° gave no movement for small aim changes and then a jump. **Aim solver** (Real Time Motion): *Wrist first* (the default) points the lens with a few smooth steps from the last answer, using the wrist (J4–J6) before the base, shoulder and elbow, letting the tool drift up to *Position give* (20 mm) from the baked path, and bringing the camera's horizon back level gently (*Horizon correction*, 1.5 s, tilts under *Horizon deadband*, 2°, left alone); *Exact pose* holds the baked position and a level horizon exactly. Holding the horizon exactly can take large J6 turns for small aim changes (17° of J6 for a 3° aim change in a test pose), so target jitter became J6 swings; wrist first made J6 about 6 x smoother there with the horizon within about 2° of level. The defaults put smoothness before accuracy (the general direction is enough for live tracking): in a test with a wandering, jittery target they made the joints' acceleration 4–20 x smaller than the earlier, tighter defaults, for a pointing error of about 4–6° instead of about 1°. **Smoothest** sets them; **Least lag** goes the other way. A project's Real Time Motion values are global preferences: after updating, press **Defaults** or **Smoothest** to take the new ones (saved values are kept otherwise). A pose it can't solve (IK failure, a joint limit, a jump of more than 4°) keeps the last good aim, and the aim goes back to it, and the panel says so (*held: …*) with how far the aim is turned from the bake and how far it trails the target. During **Simulate** the sim arm shows it. Live is the arm's setting and is saved in the project, also with the Sim Arm Cursor's own Look At removed (it used to be lost on save then, so a reopened project ran the baked aim), and its switch is also on a selected waypoint that has Look At. Only a path with **Look At spans** is streamed: with Live on and no Look At on the path, Upload uses the controller's own path buffer as usual (Live is saved in the project, and a plain path in such a project used to be streamed by the app, which made the arm grind). The status line under the timeline says which one a run uses (*buffer on controller* or *streamed by the app (Live Look At)*), as does the console at Upload. A **Run** with Live on streams the path to the controller point by point (ARCS `trackJoint`, 50 points/s, aimed every other point) instead of uploading it as a path buffer; the sim arm shows the aimed points sent. **Sender in its own process** (*Sender* in Real Time Motion: *Own process*, the default, or *In the app*): Python runs one thread at a time, so inside the app the sender waited for its turn after every network call while the aiming, the 3D view, the camera script and the web server computed (about 14 points a second on the arm's PC instead of 50). With *Own process*, **Upload** starts a small program (`stream_proc.py`) that opens its own connection to the controller (a second TCP session to the same address, over the same cable) and waits; **Run** hands it the path, and it sends the points while the app keeps aiming and sends it the aim answers, about 10 a second. It reports every point it sent back to the app (the 3D view and the export show them). If it can't start, or the controller doesn't accept the second connection, the run uses the in-app sender and the console says why. If the app goes quiet for 1 s (a crash, a hang), the program stops the arm by itself. The export's `live_stream.sender` says which one ran. In the app, the stream runs as two threads: a sender that only sends (a point every 20 ms: the baked joints plus the aim's joint change, smoothed there) and an aimer that solves the aim on its own copy of the arm model (loaded at **Upload**, about 1 s) on a fixed rhythm: at evenly spaced path times (*Aim answers per second* in Real Time Motion, default 10), each solved a little before the sender gets there and nothing in between, while the sender follows a smooth curve through the answers either side of each point (it used to carry the latest answer on and then hold it, which made the commanded speed jump at every answer); a reaction to the target comes that much later, so neither the IK nor the 3D view's own work delays a point (in one loop with the IK, points went out 80–360 ms apart: jittery motion, and a 30 s path took over 40 s). Timing: the stream uses the 1 ms Windows timer (Windows' usual 15.6 ms sleeps turned its 20 ms ticks into ~31 ms ones: the arm ran each point and waited, moving in steps, and the run ended long after the timeline), keeps 3 points queued on the controller, and when it falls behind the clock a point covers the missed time with a matching duration (same speed), so it ends with the timeline. Safety: a point the controller refuses (queue full) is sent again and the path waits for it (it used to be dropped while the clock ran on, and the arm then caught up fast); each point may move only as far as the baked path plus the aim's limits allow (plus 20°/s), and the run stops (stopJoint) when the aim asks for more than 3° beyond that, when the arm is more than 10° behind the points sent, or when the controller refuses points for 1 s. The run ends once the last point is sent and the aim has settled (not at the wall-clock end, which stopped the arm with points still queued). **Pause** stops a Live run. Each streamed point (joints, controller answer, arm lag, gap since the last point, controller queue) is in the Speed graph's **Export** as `live_stream`, with `stats` (`aims`, `max_aim_ms`: how often and how slowly the aim was solved); the export's `app` says which commit made it and whether Live was on (a run without `live_stream` wasn't streamed: Live is read at **Upload**). Repeat isn't supported in a Live run yet (it plays once), and the arm has to be on the path's first point. Not yet tried on the arm.

**🎯 select primary target** (right of the pick button) makes Look At follow the OpenCV camera script's primary target (the big red sphere) instead of an object. The Sim Arm Cursor re-aims live as the target moves; if the script loses the target for a frame, it keeps aiming at the last place it was seen.

Adding Look At also adds a **Look At** track to the timeline. On each bake it shows a bar over every run of spans aimed at the same target with the same offset, labelled with the target and the tool (or "offset" when the offset was typed in). A change of offset starts a new bar even when the target stays the same. A waypoint with Look At on that shares it with neither neighbour gets a thin bar with no label; hover any bar to see its target, tool and offsets. Stretches with no target stay empty. The bars only change when you bake.

### Offset

> The Offset component is switched off for now: it can't be added, and existing Offset data in files is kept but not shown or used.

The **Offset component** can be added to any 3D object and to the Sim Arm Cursor. It adds a yellow, waypoint-like frame fixed to its owner, shown only while the owner is selected. Click the yellow sphere, or click the Offset panel in Properties, to get its move/rotate gizmo (click the owner again to get the owner's gizmo back; deselecting hides it). It never joins the waypoint list or the path.

The properties panel shows its **local** position and rotation relative to the owner's origin; edit them there or with the gizmo. New offsets start 10 cm along the owner's local z axis. Offsets are saved with the project and covered by undo for scene objects.

### Collider

The **Collider component** can be added to any 3D object and to the **Aubo Arm** (the sim robot's base). The Sim Arm Cursor has no Collider of its own: it is part of the Aubo Arm's robot collider. Each Aubo Arm has its own.

- **Aubo Arm:** the collider covers the whole sim robot in the shape of its URDF (one convex hull per link). Its shape and size can't be changed; **Margin** (default 0 m) makes it thicker.
- **Other objects:** the component holds a list of collider boxes. Each box has a shape (**Cube** or **Sphere**), a position and rotation relative to the object, and a size in meters (a diameter for spheres). A box follows the object's scale: scaling the object after adding its collider stretches the box (and its offset) with it; before, the box kept its first size, so a scaled-up obstacle had a small collider deep inside it and the arm passed through without a hit. The fields show the box as it is now. A new box starts wrapped around the object as it is at that moment. Use **+** to add a box and the **−** at the top right of a box to delete it; several boxes on one object make a custom shape. Rotation has the same Quat/Euler and rad/deg toggles as Offset.
- **Green outlines** of the boxes (or of the robot hull) show only while you click the Collider panel. Selecting the object again hides them. Collider boxes can't be moved in the 3D view yet.
- **During a simulation** (any arm playing, or a gimbal / animation-only timeline), when colliders of two different objects touch, both models turn red. Every Aubo Arm's robot collider counts, not only the active arm's (it used to test only the arm selected in Robot Settings, and nothing during a gimbal / animation-only Simulate). Boxes of the same object never count against each other. A parent and its child do collide (the arm can hit its own end effector) unless the child ticks **ignore parent collider**, which shows for parented objects and skips the nearest parent above it that has a collider (for a tool on the Sim Arm Cursor or the Aubo Arm, the robot). If either object has **stop simulation if collide** ticked, the simulation pauses (same as the Pause button) when the contact starts; Resume plays on while they stay touching.

Colliders are saved with the project and covered by undo for scene objects.

Components in the properties panel are listed in the order they were added, newest at the bottom.

---

### Animate

The **Animate component** (**+** in Properties > Animate) can be added to any 3D object (Empty, Sphere, Cube, Camera, imported mesh, Gimbal), not the Aubo Arm or its cursors. It adds a timeline row named after the object, and the object can then be keyframed in position, rotation and scale, with the same path tools as the Sim Arm Cursor:

- **Keys**: place the object (gizmo or Properties), then press the **+** on its timeline row (or **+ Key at playhead** in the component) to key its transform at the playhead; a key at the same time is replaced. The object stays selected with its own gizmo, so you can move it straight on to the next pose (keys are only edited after you click one). Each key is a waypoint in the 3D view: a sphere with arrows (its rotation), joined to the next by a lavender curve; keys stay where they were set when the object moves.
- **Bezier handles**: a new span gets two handles at its thirds, like a cursor path span. While the object (or one of its keys) is selected, every span's two handles show as orange dots with dotted lines to their keys; click one for its move gizmo (it turns yellow). Click a key (in 3D or on the timeline) to select it: its gizmo moves and turns it (its handles move with it). Properties shows the selected key's time, position, rotation and scale, editable.
- **Sample frames**: like the arm's track, a new span is unbaked (white, no frames) until **Bake**, which spreads its frames evenly along the curve, so the object moves at a steady speed. Bake runs as soon as any track has 2 keys or more (an empty arm track is skipped). Hover a frame for its speed and acceleration; hops and frames over the component's **v** (m/s) or **a** (m/s²) limits are orange. Drag a frame to retime it (between its neighbours). Moving a key or a handle in space unbakes its spans again (white); retiming keeps the frames.
- **Dragging a key on the timeline stretches its two spans' frames with it** (they keep their share of the span), unlike the cursor track, where frames keep their times and turn red outside their span (that rule is kept in the code, `animate._cursor_rule_times`, switched off by `STRETCH_SAMPLES`). Ctrl / Shift select several keys; Delete removes the selected keys; Ctrl+C / Ctrl+X / Ctrl+V copy, cut and paste them at the playhead (on the selected Animate row, or the object they came from).
- **Playback**: when the playhead moves (scrubbing, Simulate, a run), every animated object takes its pose at that time (an unbaked span moves at a steady rate in time). **Simulate** needs a bake; with no arm path it plays the baked animations (and gimbal frames) on their own, to the last key. Moved by hand, an object stays put until the playhead moves again, so it can be placed and keyed. Keys of a parented object are in its parent's frame.
- **Look At**: when an animated object is a Look At target, the bake aims each sample and waypoint at where the target is at that sample's time (only on bake, so editing stays quick); bake again after changing the animation. The live Look At (no bake) follows the object where it is.
- Keys are saved with the object and are undo steps.

## Gimbal (DJI RS4)

*Add > Gimbal* (or **+** in the Objects tab) adds a gimbal, named **Gimbal**, then **Gimbal 1**, **Gimbal 2** and so on. Like an Aubo Arm with its Sim and Real Arm Cursors, it has a mount and two twins, listed under it:

- **Gimbal** (the mount) — the gimbal's **handle** (grey). This is what you move, and it stores the handle's pose: gizmo, Properties transform, parenting (for example to the Sim Arm Cursor, so the gimbal rides on the arm). Unrotated, the hand end faces up and the camera end down.
- **Sim Gimbal Cursor** (the *Sim gimbal*) — the gimbal's arms and motors built from boxes, in blue, with a long lens arrow at the camera, posed by the **target** angles: what you set, and the track when the playhead moves. A new gimbal gets a **Camera** object (*<name> camera*) parented to the Sim gimbal at its camera centre, so it turns with the gimbal: give it the real camera's type (sim, OpenCV, Sony). Other objects can be parented to the Sim gimbal too (drag them onto its row). A new gimbal's Sim gimbal starts at the real gimbal's pose: its target takes the first angles read (unless you set the target or add frames first).
- **Real Gimbal Cursor** (the *Real gimbal*) — the same in orange, posed by the angles **read from the gimbal**. The app tries to read them all the time (about 10 times a second, reconnecting every 2 s). Each cursor's 👁 in the object list hides or shows it. The Real gimbal is drawn only while reading works (on a Sim Arm Cursor it is listed on the real side, "(not reading)" meanwhile; see *Real side* under 3D objects); when a read fails it disappears and red text under the Sim gimbal's properties says why.

The twins can't be moved, renamed or deleted on their own; their angles come from the target and from the gimbal.

Angles are the gimbal's three motors, **J1–J3**, in degrees, numbered from the handle: **J1** the handle motor, **J2** the middle motor, **J3** the camera motor (the DJI SDK calls them joint yaw / roll / pitch; saved files keep those keys). Values are kept as read, in ±180 (the SDK's ±30 / −56…+146 are limits for move commands, not for the joints: an RS4 with the camera looking along the handle reads J3 = −90). They are motor angles, fixed to the gimbal, not world directions, so they mean the same however the gimbal is mounted.

**Handle and camera.** The mount stores the handle's pose; J1–J3 store the camera's orientation relative to the handle. With the mount unrotated (hand end up, camera end down) and J1–J3 at 0, the camera looks along the front arrow, level, at right angles to the handle. J3 is tilt. The values shown are the RS 4's own readings, which the model file maps to model angles (model = `sign` × reading + `offset`): all model angles 0 is the gimbal's **home pose** (camera looking at the front, +x, level, no roll), which the RS 4 reads as about J1 173.5 / J2 −179 / J3 −69.4 (set from your gimbal with **Recalibrate gimbal**); a rising J3 reading tilts the lens away from the hand end (J3 `sign` −1). **J1** turns the camera around the handle axis, J2 around the lens. To fit the gimbal to the arm, parent it to the Sim Arm Cursor and rotate the mount to how the handle is fixed to the flange: the example project *gimbal pose* has the hand end towards the robot and the camera end forward, so the home pose looks straight ahead.

**Gimbal models.** The shape, the joint axes and the offsets are not built into the sandbox: they come from a **model file** in `user_files/gimbal_models/`, picked in the Gimbal's **Model** list (saved with the project by file name). `dji_rs4.json` is the DJI RS 4. A file holds, in millimetres in the handle's frame with all joints at 0:

- **joints**, from the handle out: each with an **axis** direction (any direction, so a joint that is not at right angles to the one before, like the RS 4's J2, is just a different vector, e.g. `[1, 0, -0.2]`), a **point** on the axis, which reading it is (`sdk`: yaw / roll / pitch) and its range;
- **aim_joints**: the two joints Look At may turn;
- **camera**: its centre and lens and right directions (no camera body is drawn: the Gimbal's Camera object sits there);
- **parts**: boxes, bars and spheres to draw, each on a **link** (0 = the handle, drawn grey; 1, 2, 3 = moving with that joint);
- **driver**: the default driver script.

On a balanced gimbal all three axes pass through the camera's centre of gravity, so the camera's direction depends only on the axis directions and its position only on the camera centre's place below the pan motor; the arms only change the look. DJI publishes no CAD or axis dimensions for the RS 4 (only its overall size, about 370 × 191 × 189 mm unfolded), so the sizes in `dji_rs4.json` are estimates: measure your gimbal (camera centre below the pan motor, arm positions) and edit the file, or copy it for another gimbal or rig. J2's axis is along the lens in the home pose ([1, 0, 0]), square to J1 and J3.

**Joints / World.** The switch beside the Sim gimbal's **Target** (and the Real gimbal's readout) shows the angles as the motors' **J1–J3** or as the camera's **world** yaw (heading), pitch (lens above the horizon) and roll (picture turned, positive = right side down). Typing world angles solves J1–J3 for them (inverse kinematics, from the current angles so the gimbal doesn't flip); frames and the track are still joint angles. If the gimbal can't reach that orientation it goes to the nearest one and says how far off it is.

**Turning the gimbal by hand.** Select the **Sim Gimbal Cursor**: a rotate-only gizmo appears at its camera frame (the frame its Camera and other children hang on, which holds the gimbal's pose). Turning it solves J1–J3 so the gimbal points that way, the model and its children move with it, and each drag is one undo step. The Camera is an ordinary child: moving or turning it (gizmo or Properties, Local or Global) only changes its offset on the gimbal, never the gimbal. Not while Look At aims the gimbal.

Joints to world needs the handle's pose (the mount: on the arm, the flange) and the model's axes; world to joints also needs them to be right.

**Recalibrate gimbal.** Sets where the model's zero pose is on your gimbal, from one reading; nothing moves and nothing is recorded. With the gimbal connected (the Real gimbal showing), put it in its **home pose**: handle vertical, hand end up, camera looking at the front (+x, the Sim gimbal's front arrow), level, with no roll (the RS 4's recentre puts it there; adjust with the joystick if needed). Press **Recalibrate gimbal**: each joint's `offset` in the model file is set so that, at this reading, the camera looks along **world +x**, level, with no roll, with the handle where the Gimbal object is in the scene (signs and axes stay; with the object unrotated the reading becomes the all-zero pose). The Sim gimbal's target is set to the reading, so the Sim and Real gimbals both look along world +x. If the object's rotation makes that pose impossible for the model (e.g. it is tilted while the real handle is vertical), it says so and changes nothing. If the gimbal's own attitude says the camera wasn't level (roll or pitch over 3°), the note says so. Before writing, the file is copied to `<file>.<date-time>.bak`, and the first time also to `<file>.orig`, which is never overwritten (to start over, copy `.orig` back, or restore the file from git). The note under the button gives the reading and the new and previous offsets, and can be selected and copied. If the Sim gimbal tilts or pans the opposite way to the real one, flip that joint's `sign` in the model file and recalibrate. The sandbox re-reads a model file when it changes, so edits show at once; a file it can't read shows its error in red under **Model** and the gimbal is drawn as plain axes.

**Properties**

| Selected | Shows |
| --- | --- |
| **Gimbal** | Name, transform, scale, components; **Model** (the model file); **Recalibrate gimbal** (the reading in the home pose becomes the model's zero pose, see above); **Off / Drive** (send moves to the real gimbal: Move gimbal, the initial pose and Run; angles are read either way); the connection state; **Connection**: driver script (empty = the bundled `rs4_can.py`), python-can interface, channel, bitrate and *Move time* (for Move gimbal and the move to the initial pose). |
| **Sim Gimbal Cursor** | **Collider** (+ menu: shaped by the model's arms and motors, not the handle, so the gimbal on the flange doesn't count as hitting the arm; margin, stop simulation if collide); **Target** J1 / J2 / J3 (the moves you type; the track sets them when the playhead moves); **Move real to sim** (sends the real gimbal to the Sim gimbal's angles, taking *Move time*; needs the real gimbal reading and Drive on), with a line saying how far the real gimbal is from the sim one; a **Shortest / CW / CCW** choice under it for each joint (all Shortest: one absolute move, each joint the short way, at most 180°; a joint on CW / CCW turns that way round, any amount: J1 by speed commands like during Run, J3 in absolute steps of at most 90°, so the gimbal can't take the short way; J2 only moves the short way while J1 turns by speed, and gets its direction when J1 stays; CW / CCW are seen as the model file's `view` for each joint says (RS 4: J1 from the hand end looking down the handle, J2 from behind the camera looking along the lens, J3 from the tilt motor on the camera's right; hover a joint's label to see it); if nothing reads, it moves the short way and says so); **Copy real pose to sim** (the angles read become the target); a **Look At** component (**+** at the bottom); (frames are edited on the timeline, see *Timeline*); red **Angle read failed: …** text when reading fails. |
| **Real Gimbal Cursor** | The angles read, and **Use as target**. |

After about 2 s of failed reads the CAN bus is reopened.

**Real-pose frames.** A frame's **Type** (in its **Edit…** window) is **Fixed pose** (its angles) or **Real pose at run**: the frame takes the real gimbal's angles when the run starts, so the timeline can start from (or come back to) wherever the gimbal is. In Simulate, when scrubbing, in the bake's speed check and in exports it plays as the camera pointing along world +x, level (worked out for the gimbal's mount; the angles the Edit window and the hint show). With one as the first frame there is no move to an initial pose and the start check doesn't check the gimbal: any pose is its start. In a run the frames after a real-pose frame move with it (by the reading minus the angles the frame plays in the sim, worked out with the gimbal's mount where the arm has it at that frame's time), so the run makes the same turns from wherever the gimbal is: a frame 12 s on at +360° J1 is one full turn from the gimbal's pose, whatever J1 reads at the start, and J2 / J3 stay where they were unless later frames change them. They are drawn hollow; right-click an empty spot of a gimbal's row for **Insert real-pose frame**. Copy / paste keep the type.

**Frame directions.** Each frame has a direction per joint (J1, J2, J3; set in the frame's **Edit…** window), saying how that joint gets there from the frame before: **As set** (straight from one stored value to the next, as before), **Shortest**, **CW** or **CCW** (seen as for Move real to sim). With a direction the joint takes the turn of its angle that goes that way: frames J1 −0.7°, 180°, −0.6° with CW on the last two make one full turn (the last frame is stored as 359.4°, and its value in the frame list shows that). A joint on As set keeps its step from the frame before, so it moves along when an earlier frame's turn changes. The first frame's directions are for the move from the real gimbal's pose to the initial pose (Upload): there As set means Shortest. On the real gimbal, J1 follows its directions in a run (it turns by speed) and J3 too (absolute moves of at most 90° at a time); J2 isn't driven while J1 turns by speed, so its directions show in Simulate and on the twin only. Directions are saved with the frames and are undo steps.

**Look At on the Sim gimbal.** Select the Sim gimbal and add **Look At** with **+**. Pick a **Look At Target** (any other scene object by name, the **Sim Arm Cursor**, or a camera script's **Primary target**): while it is on, the Sim gimbal's target aims the lens at it, live (roll 0; pitch is held to the gimbal's range, and straight above or below the mount yaw keeps its last value). The target fields are locked while it aims; the frame **+** keys the aimed angles and **Move real to sim** sends them. During **Run** with Look At on, the real gimbal follows the aim live in short moves instead of the frames. Off or 🗑 gives the target fields back.

**Timeline.** Adding a gimbal adds its track, named by the gimbal's place in the scene (**Gimbal**, **Gimbal 1**, …): teal diamonds are frames, and the gimbal moves linearly from one frame to the next. The blue **+** on the gimbal's row inserts a frame with the Sim gimbal's angles at the playhead (replacing one already there), the orange **+** one with the real gimbal's reading. Click a frame to select it (yellow outline; Ctrl+click adds or removes one, Shift+click selects the frames in between), drag to retime the selected frames (they stop 0.02 s short of the frames that stay). Hover a frame to see its time, angles and directions. Right-click a frame for **Edit…** (also a double-click: a window with the frame's time, J1–J3 angles and direction per joint), **Copy**, **Cut**, **Paste** and **Delete** (Ctrl+C, Ctrl+X, Ctrl+V and Delete do the same; Paste puts the copied frames at the playhead, keeping their spacing, on the selected gimbal's row or the one they came from, replacing frames at the same times; right-click an empty spot of a gimbal's row to paste there). The track goes with the gimbal object (delete the object to remove it). Changes to the gimbal's settings, target and frames are undo steps (Ctrl+Z), as are pose edits of objects in Properties and each gizmo drag of an object (one step per drag). Undo keeps what rides on an arm's cursor on it: moving the Sim Arm Cursor (snap to real, jog, Go to) is not an undo step, so Undo puts its children back at their offset from the cursor where it is now, and their copies on the Real Arm Cursor stay put, unless the step undone changed that offset. Every undo step also triggers an autosave a couple of seconds later (as well as the one every minute). During **Simulate** and when scrubbing, the target (and the Sim gimbal) follows the track. During **Run**, the gimbal is driven along the track in one way for the whole run, chosen when the run starts (the handle's tilt changes as the arm moves; switching mid-run made J1 turn in bursts): *joint drive* (below) when the driver can and the frames don't change J2, or the handle is tilted; otherwise J1 follows the track with speed commands (resent every tick, closing on the J1 reading, up to 180°/s, so any number of turns), and J3 is sent the next frame's pitch with a move time that makes it arrive on time, only when it changes (gaps longer than 25 s are split). The SDK's absolute move is in camera attitude, not joints: an absolute roll would pull a turning camera back the short way once J1 passes 180°, so no roll (and nothing at all while J2 / J3 hold still) is sent while J1 turns; J2's frames are not driven during a run. For this the driver puts the RS 4 in its 3D ROLL 360 mode at the start of the run (where its yaw speed turns J1 only) and back to normal at the end, on pause and on stop; the direction of the speed command is learnt from J1's readings (reversed once if J1 turns the wrong way). Not yet tried on the gimbal: the RS 4 tests showed it can swing J1 back by itself when the mode changes with J1 far from 0, and how its J2 / J3 moves behave in that mode is still to be checked. A driver without `track_begin / track_speed / track_end` gets absolute moves for all three joints, so J1 can't turn more than 180° per frame. When the run waits to start (uploaded) and its first frame is a real-pose frame, the gimbal is already put in that mode, holding J1 (with a fixed first frame the hold after the move to the initial pose does it; changing the mode under that move kept the gimbal off its first frame and Run stuck in the move phase), so it follows from the first moment (the RS 4 took about 0.6 s after the mode change to follow speed commands, and J1 trailed the frames for the whole run); a J1 that is behind catches up at most 15°/s. While J1 turns by speed, `rs4_can.py` runs a streamer thread that sends the speed every 50 ms and asks for the angles without waiting for replies, as `rs4_spin_360.py` does (the spin that ran smoothly); waiting for each reply between speed commands left gaps of a quarter second and more, and J1 turned in bursts. Before the run, while the arm moves to its init pose, the gimbal goes to its initial pose. Simulate never moves the real gimbal.

**Speed check.** Each **Bake** also checks every gimbal track: the speed of each joint between frames against the model file's `max_dps` (360°/s on the RS 4, DJI's maximum controlled rotation speed; J1 is held to 180°/s, the run drive's own top speed), and segments shorter than 0.1 s (the shortest absolute move). A segment that fails is drawn red on the gimbal's row with the worst joint and its speed, and the bake hint under the Bake button says how many failed and the first one. Moving or adding frames clears the check until the next bake. Like the arm's path, **Upload** needs a bake since the last change to any gimbal's frames and a passing check (the bake hint says which); Simulate needs the bake only.

**Full turns.** J1 isn't limited to ±180 on the timeline: a frame with J1 360° further on than the one before is one full turn (frames J1 0 → 360 → 720 turn it twice), and the gimbal goes round linearly like any other move between frames. For a roll around the lens, set J3 so the camera looks along the handle and give the next frame J1 + 360. The Target's J1 field takes any value; frames inserted from the real gimbal's reading (orange +) or from Look At / World mode take the J1 nearest the track there, not turns back. (Older project files with a per-frame *spin* setting load as J1 that many turns further on.)

**Gimbal-only timeline.** With no arm path (fewer than 2 waypoints on every arm) and a gimbal track with 2 frames or more, the timeline plays on the gimbal frames alone, up to the last frame, once baked (the bake runs the gimbal speed check). **Simulate** plays them (the Sim gimbal follows, the playhead moves; Pause, Stop, Repeat and Delay work as for the arm). **Upload** sends every gimbal with frames to its initial pose (shown as *Uploading…* for the *Move time*) and needs a real gimbal reading but not the arm; then **Run** drives the real gimbal along the frames, and Repeat sends it back to the initial pose before each new play. Pausing a run stops the clock; the gimbal finishes the move it was sent.

**Driver script.** `user_files/gimbal_scripts/rs4_can.py` is the RS4 reference script (`rs4_can_demo.py`: its `DjiGimbal` class and demo unchanged, except that `move_abs` can skip its wait), with four functions added at the end for the sandbox. It talks to a DJI RS4 through the DJI R SDK (v2.5) over CAN: a CANalyst-II USB adapter by default, 1 Mbit/s, CAN ids 0x223 (to the gimbal) / 0x222 (from it). It needs `pip install python-can pyusb libusb-package`. `docs/examples/gimbal/rs4_spin_360.py` rolls the camera a measured amount around its lens with only J1 turning, for a handle pointing at the target (J3 at about −90°): 3D ROLL 360 mode and the SDK's **yaw** command (in that mode it turns only J1; the roll command pans the camera with all three joints, and in normal mode the roll is held to about ±30°). Default 360° (`--turn -360` the other way; on the test gimbal +J1 looked anticlockwise). The default speed method is smooth: angle requests don't wait for replies, so a speed command goes out every 50 ms, and it ramps up, cruises and slows down onto the target J1 angle (unwrapped across ±180). `--home` turns J1 to 0 first (with J1 far from 0 the gimbal swung back on its own when the mode changed). `--method incr` uses incremental steps (at most 90°, at least 8°: tiny steps are ignored), which pause between steps. It stops with a message if J1 stops following. `docs/examples/gimbal/rs4_axis_probe.py` shows which command moves which joints (absolute yaw only with `--with-abs`: in 3D ROLL 360 it flipped the camera upside down). Run it with the sandbox closed (one program at a time on the CAN adapter). `docs/examples/gimbal/rs4_spin_test.py` spins yaw a full circle with speed commands and prints whether the yaw reading wraps at ±180, how far it really turned and which way (to check multi-turn behaviour on the hardware). Run the driver on its own (`python user_files/gimbal_scripts/rs4_can.py`) to run the reference demo (read the angles, spin yaw 360°, level the pitch). If it stops with *'import can' did not load python-can*, python-can is not installed in that Python and a folder or file named `can` is in the way; the message names both. Another gimbal or adapter can use its own script with the same four functions: `connect(cfg)`, `get_angles()` → (yaw, roll, pitch) in degrees, `move_to(yaw, roll, pitch, duration)` (returns at once) and `close()`; optional: `get_world()`, `track_begin()` / `track_speed(dps)` / `track_j3(delta, duration)` / `track_end()` (the run drive) and `track_stats()`. The sandbox calls them from one thread only (the RS4 driver's own streamer thread owns the bus between `track_begin` and `track_end`; `get_angles` then returns its latest reading). The code is `backend/robot_sim/gimbal.py`.

---

## Miscellaneous features

- **File save and load**, with **autosave and automatic backup**.
- **CineRobo paths** — *File > Open* also takes CineRobo's JSON documents: a `trajectory` (dense camera positions every `delta_t`), a `trajpoints` (a few points, no timing: timed at 0.2 m/s along the straight hops, so its spans may need retiming) and its joint command export (`points[].pose` are J1-J6 in radians). Positions are CineRobo's camera (CMOS) in its world frame (robot base shifted by the camera's y at J 0 / 0 / 90 / 0 / 90 / 0); the camera is the flange, pointing along +x, z up, at that pose, and aims at the file's `object_position_world` (or `camera_forward_world`). A waypoint is made every 1 s of the file's timing (every point of a trajpoints), with the points between used to fit each span's Bezier handles (least squares), so the curve follows CineRobo's path (corners at the waypoints as gentle as CineRobo's own); the sandbox then bakes it its own way. Between waypoints the rotation is blended, not re-aimed, so the camera can be a few degrees off CineRobo's aim there. A **joint command export** is played **as it is**: each span between waypoints keeps the file's joints and times as its sample points (no IK, nothing to bake), so Simulate and Run follow CineRobo's motion exactly. The waypoints can still be edited: a span whose waypoints, handles or times change is baked the usual way, and the others keep the file's joints.
- **Settings menu** for robot type and joint limits. *Robot Settings* holds the robot IP and port for one arm, chosen in its **Aubo Arm** select (it follows the active arm both ways). The first arm falls back to the address in `arcscontrol.py`, so scripts run on their own keep working; an added arm is sim only until it gets an IP. Robot type, IP, port and the joint speed and acceleration limits are per arm (all on the *Robot Settings* tab, under its **Aubo Arm** select); the first arm's are kept in `settings.json`, added arms' in the project file. **Robot type** is *aubo i5* or *aubo iS7* (the iS7's model is AUBO's own, so an iS7's sim arm and cursor sit where the real arm is; the old *aubo i7* entry was an enlarged i5 and is replaced by *aubo iS7*). Switching type takes that arm's factory limits (the iS7 runs at 148.8 / 178.2 °/s, J1-J3 / J4-J6) unless its limits were edited here. On upload and on Move to Sim Pose / Home, the path is never driven faster than the speeds and accelerations the controller reports as its own limits, even when these fields say more.
- **Automatic reconnection** to the robot.
- **Multi-camera handling** — the simulator, computer webcams and Sony cameras are handled separately, with split-screen views and an individual recording track for each.
- **View console** for debugging.
- **Path window** — render only a range of waypoints in the 3D viewer at a time, to keep busy scenes readable.
- **Preferences** (*Edit > Preferences*) tabs, in order: **Robot Settings** (arm, type, address, joint limits, move / preview speeds); **Simulator** (sections *Path Window*: path window radius and afterburner; *Offline Mode*: offline IK; *Ghost Models*: the real-side ghosts switch); **Path Bake** (sections *Sample Points*: bake spacing and Auto Sample; *Smoothen Speed*: smooth path upload, carry speed through keyframes, speed up / slow down at the path's ends, IK every 10 ms at bake); **Controller**; **Timeline**; **Real Time Motion**; **Language**; **Developer Mode**.
- **View cube** — displays and controls the camera's viewing angle, as in CAD software.
- **Dev mode toggle** with a password lock, to hide development features from regular users.

---

## Language

**Edit > Preferences > Language** (the tab with the globe) picks the language of the whole page: English or 简体中文 (Simplified Chinese), each named in its own language. **Apply** switches at once, with no reload, and the choice is kept for the next start (settings.json `language`; the page then opens already translated). Everything is translated (menus, buttons, tabs, Properties, tooltips, dialogs, the status line, messages from the app, the speed graph and Real Time Motion labels), except:

- the **console's log lines** (View > Console), and error text that comes from a library (for example python-can's), as written;
- **names you give things** (objects, saved points and paths, the file name), which stay as typed; built-in names that can't be renamed, like *Sim Arm Cursor*, are translated;
- the 3D view's own panels inside the viewer (*Joint Angles* and the like), which are a separate page;
- technical names: IK / FK, `trackJoint`, `servoJoint`, URDF, file types, key names (Ctrl+Z) and camera types (opencv, sony, webcam).

The translations are in `backend/i18n/zh-CN.json`.

## Game controller (Xbox / PlayStation)

The sandbox can jog the arm with an Xbox or PlayStation (4 / 5) controller connected to the PC it runs on, the same way as the Steam Deck edition. Nothing to set up: the first controller found is used, and it can be plugged in or turned on at any time. The controls are the Deck's, with the shoulder buttons in place of the Deck's back buttons:

| Control | Xbox | PlayStation | Action |
|---|---|---|---|
| Left stick | | | up = +x, left = +y |
| L1 / L2 | LB / LT | L1 / L2 | +z / -z |
| Right stick | | | left = +roll (about the base x), up = +pitch (about the base y), at the tool |
| R1 / R2 | RB / RT | R1 / R2 | +yaw / -yaw (about the base z) |
| A | A | Cross | add a waypoint from the cursor the controller drives (Sim Arm Cursor, or the real arm in Real) |
| B | B | Circle | delete the selected waypoint(s) (a placed saved path whole), else the waypoint on the playhead |
| X | X | Square | Bake |
| Y | Y | Triangle | **Sim:** Simulate; Pause / Resume while playing. **Real:** one button for the whole run: press to Upload, then (once it is on the controller) hold to move the arm to the path's start (gimbals to their first frame too; letting go stops the arm), then press to Run; while running, press to Stop |
| D-pad left / right | | | playhead back / on one timeline mark (hold to keep moving) |
| D-pad up / down | | | zoom the timeline in / out around the playhead (hold to keep zooming) |
| View (⧉, the double squares) | View | Share / Create | hold to move the real arm to the sim pose (as **Move**; letting go stops it) |
| Menu (☰, three lines) | Menu | Options | switch the controller between the Sim bot and the Real bot |

The buttons do what the page's own buttons do, with the same checks: one that isn't available (no bake, robot not connected, a run going) says so in the status line. The two hold-to-move buttons (View, and Y's move to the start) run in the app itself and stop the arm when the button is let go, or when the controller drops out.

The top right of the 3D view shows a **Controller** Sim / Real switch (the same as the Menu button; only while a controller is connected) and the controller in use, for example *Xbox Wireless Controller · Xbox Series X|S* or *PS4 Controller · PS4 (DualShock 4 v2)*, or a warning (no controller, no IK solution, robot not connected). **Preferences > Controller** names the device (with its USB ids), lists the buttons with that controller's own labels, and holds the speeds, shared with the Steam Deck edition: **Stick speed**, **Rotation speed**, **Real ramp time** and **Real jog command**. Sim jogging moves the Sim Arm Cursor along the robot base's axes (stick forward = +x, left = +y, L1 = +z, L2 = −z) and turns it about the same axes at the tool (right stick left = +rx, up = +ry, R1 = +rz, R2 = −rz), whatever Axes Mode is; Real jogging moves the real arm directly, exactly as on the Deck (see below).

Controllers are read through SDL (the `pygame` package, in `requirements.txt`), which knows Xbox, PlayStation and most other pads and maps them all to the same button positions. Without pygame only Xbox (XInput) controllers work. The code is `backend/gamepad.py` (device, mapping) and `start_controller()` in `backend/deck_webui.py` (the Deck's jog).

**Connecting the controller to the PC**

- **USB cable:** works with any Xbox One / Series or PS4 / PS5 controller. Use a data cable (some charge-only cables do not work).
- **Bluetooth:** Xbox controllers with Bluetooth (Xbox One S and later, and every Xbox Series controller: those have a USB-C port) pair like any Bluetooth device. Hold the small pair button on top until the Xbox button flashes fast, then add it in Windows Settings > Bluetooth. PS4: hold Share + PS until the light bar flashes; PS5: Create + PS.
- **Xbox Wireless Adapter for Windows (the dongle):** controllers are not tied to one adapter; any Xbox One / Series controller can be paired to a new adapter (press the adapter's button, then the controller's pair button). A used controller re-pairs the same way, which also replaces whatever it was paired with before. A controller paired to the adapter or an Xbox console again needs a new pairing for Bluetooth, and the other way round.


A stripped-down controller for running the real arm from a Steam Deck on Windows. Start it with `python backend/deck_webui.py` instead of `webui.py` (it runs the same backend, so don't run both at once).

### ArcsDeck.exe (packaged build)

The Deck edition also ships as one Windows file, **ArcsDeck.exe**, with Python, every package, the robot models, the page and default settings inside it; nothing else needs installing. On start it shows the preloader (`backend/deck/preloader.png`) with the loading log in black on the left of its white strip, for at least 4 seconds, then opens the Deck page in its own window (Edge WebView2, part of Windows 10 / 11). Closing the window quits the app and gives the Steam Deck its previous controller profile back. `ArcsDeck.exe --console` also opens a console window with the full log (`real jog:` lines and so on).

Nothing is saved between runs: the .exe unpacks to a temporary folder that is deleted when it exits, so Settings changes (robot IP, speeds) last for that run only. Defaults, including the Saved Points list, come from `user_files/settings.json` at build time.

To build it:

- **On GitHub:** every push to a `steamdeck/...` branch that touches the app runs the *Build ArcsDeck.exe* workflow (it can also be started by hand from the Actions tab); download `ArcsDeck` from the run's Artifacts.
- **On a Windows PC:** install Python 3.12 from python.org (pyaubo-sdk has no wheels for newer versions) and run `packaging\deck\build_deck.bat`. It makes a build venv (`.venv-deck-build`) and writes `dist\ArcsDeck.exe`.

`python backend/deck_app.py` runs the same launcher from source (preloader and app window; needs `pip install pywebview pillow`). The packaging lives in `packaging/deck/` (`ArcsDeck.spec` for PyInstaller, `requirements-build.txt`, `build_deck.bat`).

The page shows only the 3D viewer, the **Saved Points** list on the left (click one to move the Sim Arm Cursor there), the **Hold to move** button bottom left (the real arm goes to the sim pose while it is held, and keeps following the sticks), and **Object Properties** on the right with the IK pose and joints of the Sim Arm Cursor (editable) and the actual robot (read only, shown while connected). The top bar has **Axes Mode** (Local / Global) and **Settings** (robot IP, port, type, Hold to move speed, stick speed, rotation speed, real ramp time and the real jog command). There are no waypoints, bake, timeline, added objects or components, and nothing is autosaved.

| Deck control | Action |
|---|---|
| Left stick | up = +x, left = +y (the robot base's x / y, whatever Axes Mode is) |
| L4 / L5 | +z / -z |
| Right stick | left = +roll (about x), up = +pitch (about y) |
| R4 / R5 | +yaw / -yaw (about z) |
| X | switch the controller between the Sim bot and the Real bot (also the **Control** switch in the top bar) |
| Right trackpad | mouse (drag the Sim Arm Cursor gizmo as in the sandbox) |
| R2 / L2 (or right pad click) | left / right click |
| Left trackpad | scroll (zoom) |

In **Real** control the sticks jog the real arm directly. Each jog first calls `RobotArcs.PrepareJog` (`startMove`, so a paused motion queue does not swallow the jog, servo mode off, speed fraction 100 %). The **Real jog command** setting picks `servoJoint` (servo mode, on its own thread at a fixed 20 ms with 1 ms Windows timers: each tick moves a target TCP pose one period along the ramped stick speed and sends the controller's IK of it with t = 20 ms; the target is held only if it gets 8 cm ahead of the arm), `speedLine` (TCP velocity) or `speedJoint` (joint velocities toward the controller's IK of a pose 0.25 s ahead). Each speed command restarts the controller's move, so speedLine and speedJoint are re-sent only when the sticks change by a tenth of full tilt or every 0.8 s (1 s timeout, `StopSpeed` on release). servoJoint is the default. Real jogs accelerate and decelerate: **Real ramp time** (default 0.5 s) is the time from stop to full stick speed, and the same rate eases the arm to a stop when you let go (servoJoint keeps streaming until the speed reaches zero; speedLine / speedJoint pass the matching acceleration to the controller). If the joints have not moved after about 3 cm of commanded travel the page says so, and a jog is refused while the robot is not Running or its safety mode is not Normal (for example a protective stop, which is cleared on the teach pendant). Return codes and the controller state (robot, safety and operational mode, runtime state) are printed as `real jog:` lines in the console; the sim bot snaps to the real arm when you switch to Real and when you let go. Real control needs a connected robot and drops back to Sim if it disconnects. Moves and turns are always along / about the robot base's x / y / z, the teach pendant's (left stick forward = +x, left = +y, up shoulder = +z; right stick left = +rx, up = +ry, right up shoulder = +rz), turning about the tool point, whatever Axes Mode is. They used to follow Local too, the tool's own axes: with the tool pointing down these are turned (tool x is base y and tool z is down), so the sticks seemed swapped and up went down. While jogging, a `real jog:` line each second shows the sticks, the base-frame speed sent and, for servoJoint, how often the target waited for the arm or had no IK. Speeds are the *Stick speed* (default 0.1 m/s at full tilt, linear stick response) and *Rotation speed* settings, sim and real; a move with no IK solution is dropped and the panel says so.

The controls come from [Steam Deck Tools](https://github.com/WaterloggedRobots/steam-deck-tools)' `SteamController.exe`, which needs its hidden **Arcs Deck** profile (a build from that repository that includes it). On start the app switches `SteamController.exe` to Arcs Deck and switches back to the previous profile on exit; if the app is killed, the profile turns itself off. The Deck reaches the app as an Xbox 360 pad over XInput (`backend/deck/pad.py`); the profile switch is in `backend/deck/steam_profile.py`.

If the controls are not on the Arcs Deck profile, a red banner over the 3D view says why and what still works: **Steam Deck Tools is not running** (sticks and back buttons do nothing; the app switches over by itself once Steam Controller starts), **wrong Steam Deck Tools build** (no Arcs Deck profile: in X360 the sticks still jog but up / down and yaw sit on L1 / R1 and L2 / R2, in Desktop the sticks do nothing), or **the profile was changed** while the app runs. **Retry** tries the switch again; the cross hides the banner until the problem changes. The profile is checked every 3 seconds.

---

## Feature map

| Function | What Sandbox provides |
| --- | --- |
| **Timeline keyframes** | Waypoints can be re-timed and reordered; moving one point's timing does not scramble the order of the rest of the path. |
| **Path shape and 3D preview** | Bezier curves drawn directly in the 3D view, with a simulated camera view — so you can judge framing before shooting instead of reasoning about joint angles. |
| **Finding points on set** | Two interchangeable control styles: drive the real arm to a position and capture it, or place the pose in the simulator. Switch between them freely. |
| **Simple path building** | Save and open your own paths, or load factory example paths to start from something that works. Reuse one move across scenes. |
| **Teaching by hand-dragging** | Only confirmed points are captured, joined by curves — so hand tremor, uneven speed and drag timing never end up in the path. Adjusting one point does not drag the whole gesture out of shape. |
| **Speed ramps** | Each segment can be linear or use a custom transition curve — slow the start or stop hard on one segment without redrawing its neighbours. |
| **Target lock** | Path points can be bound to a target in the scene so the arm's orientation follows it, independent of whether per-run recognition succeeds. |
| **Vision-based following** | The OpenCV camera can compute a 3D point from selected pixels with a depth camera for 3D tracking, and can run custom external scripts — not just face detection, but tasks like parcel recognition. |
| **Bake debugger** | Every segment is checked for joint and linear velocity limit violations, and speed logs can be exported — so an overspeed is visible before the shoot rather than as a shaky take. Simulation and real-run data can be exported to diagnose speed and position problems. |
| **Separate upload and run** | The path transfers to the controller first and only then runs; the stop control stays inactive until the transfer finishes — so the software clock never runs ahead of the physical arm. |
| **Scene hierarchy** | Objects can be parented, with local or global coordinates, and the Sim Arm Cursor can act as a parent — letting you mount additional items and execute a wider range of tasks. |
| **Multi-camera** | Simulated, computer webcam and Sony cameras as separate types, with split-screen views and per-camera recording tracks: which camera is recording, and from which second to which second, is written on the timeline. |
| **Virtual production output** | A simulated camera inside the software. |

---

## Current limitations

The following are known to be rough or incomplete at this stage:

| Area | Status |
| --- | --- |
| Speed check during baking | Currently passes regardless of the path. |
| Bake "yellow" state (IK checked, speed not yet checked) | Unreliable. |
| Transitions | Spaced mathematically without regard to path distance or the arm's maximum speed; the safety check is in progress. |
| Bezier-customised transitions | Untested. |
| Repeatable motion path | Untested. |
| Timeline snap-to-grid | Not working. |
| Path window (rendering a range of waypoints) | Not working. |
| Real-robot cursor in Object Properties | Displays incorrectly. |
| Live target tracking during a run | Look At **Live** re-aims the baked path at a moving target (Simulate and a streamed Run); the positions stay as baked (a target that needs the arm to move elsewhere is out of scope). The streamed Run is untested on the arm, has no Repeat, and a pose the local IK can't reach holds the last aim. |
| Sony camera control | Noticeably laggy when driven through this program; for real shoots, use the dedicated Sony workflow. |
| Automatic reconnection | Laggy. |
| Gimbal | **Move real to sim**, the initial pose, J2 / J3 during Run and Look At send the target with the SDK's absolute move, which the RS4 tests showed is taken as the camera's *world* angles (against gravity, the gimbal holding its heading), not J1–J3. They only match with the handle upright: with the gimbal mounted sideways (handle horizontal, e.g. on the arm's flange) a J3-only frame made the RS 4 swing J1 to reach the tilt, and some poses (a camera roll past ±30°) can't be sent at all. So with the real gimbal's handle more than 20° from upright no absolute move is sent; instead the gimbal is turned as joints (*joint drive*, said in the Properties status line): in 3D ROLL 360 mode J1 by speed and J3 by short incremental pitch steps, each from the J3 reading (the axis probe, `docs/examples/gimbal/rs4_axis_probe.py --axes pitch`, showed both turn their joint only; the pitch speed command turned J1 too). Move real to sim and the move to the initial pose use it closing on the readings. A run only adds the frames' own changes (J1's speed follows the frames' slope, corrected against the speeds already sent so the turn adds up to the frames' own, not against the readings; J3's steps follow the frames) on top of the RS 4's own stabilising, which holds the camera while the arm moves the handle; correcting from the readings fought it and spun the gimbal. Frames that never change send nothing during the run, and the gimbal is left in its own mode, as with Move to pose. The move to the initial pose waits until the arm has stopped (the handle still for 0.6 s), so the gimbal isn't driven while the arm turns the handle and the RS 4 stabilises against it, and the choice of joint drive is made with the handle where the run has it (deciding while the arm was on its way once sent it as an absolute move, and with J2 near 180° the RS 4 took the other solution for the same camera angles: J1 180° off). Then J1 and J3 are held on the first frame until the run starts (paused while the handle moves); pressing Run or Upload again doesn't start the move over or change the gimbal's mode. If J1 goes more than 45° further from its target instead of closing in (its speed command's direction learnt the wrong way round), the drive stops, says so in the status line, and learns the direction again on the next move. J2 has no command that turns it alone, so it holds where it is. Look At during a run still needs absolute moves and isn't sent then. Not yet tried on the gimbal in a run. J2's sign and J1's direction as seen on the twins are not yet checked against the hardware. |
| Animate component | Animating the scale of an imported mesh rebuilds the mesh on every frame (slow). A dwell span (two waypoints with one pose) aimed at an animated target only aims at its two ends. Keys of an object on the arm's cursor are in the cursor's frame, so they move with it. Gizmo drags of keys and handles are not yet tried in a browser with a GPU (tested with a stand-in server). |
| Simplified Chinese | A message the app builds that isn't in the dictionary stays in English (none were left in the tested screens, but error paths that weren't triggered may have some). Four labels use short forms to fit their boxes: *smooth s* / *dead mm* (Look At) are 平滑 / 死区, *Quat* / *Euler* are 四元 / 欧拉. |
| Several Aubo Arms | Undo and redo belong to the active arm. Timeline extra tracks are shared by all arms; the Look At track shows the active arm only. |

---

## Project layout

Run the app with `python backend/webui.py`. Every file the app reads or writes is resolved in `backend/app_paths.py`, so it works from any working directory. The tree is split three ways with a future Electron build in mind:

```
backend/                  everything needed to run the app
  webui.py                Flask web UI (entry point)
  deck_webui.py           Steam Deck edition (entry point), templates/deck.html
  deck_app.py             Steam Deck edition as a desktop app (ArcsDeck.exe entry point: preloader + window)
  gamepad.py              Xbox / PlayStation controller for the sandbox (SDL via pygame, XInput fallback)
  deck/                   Steam Deck controls (XInput) and Steam Deck Tools profile switch
  app_paths.py            folder constants
  templates/index.html    the page
  cameras/                sony_liveview.py, libusb-1.0.dll (Sony camera support), webcam.py (Webcam cameras)
  state/temp.json         autosave (internal, not for hand editing)
  robot_sim/
    robot_sim_run.py      Viser viewer loop and request queues
    robot_runtime.py      sim/real robot state, IK, Simulate / Run, path buffer
    waypoints.py          waypoints, Bezier handles, bookmarked points, saved paths, selection, undo/redo
    simulatorview.py      other scene objects: primitives, meshes, parenting, measure, cameras
    gimbal.py             Gimbal objects: Sim / Real twins, gimbal track, driver script thread (DJI RS4)
    gimbal_model.py       gimbal model files: loading, kinematics, Look At aim, box models
    path_bake.py          path sampling, IK and speed checks, baking
    timeline.py           timeline control: keyframe drag/snap, sample times, transitions, copy/paste
    live_aim.py           Look At Live: re-aims the baked path at a moving target (Simulate, streamed Run)
    animate.py            Animate component: object keys, Bezier spans, sample frames, playback, Look At at bake
    file_manage.py        save / open / export
    cinerobo_import.py    CineRobo trajectory / trajpoints / joint command JSON as waypoints
    arcscontrol.py        AUBO SDK wrapper
    stream_run.py         test script: stream a baked path with trackJoint, live speed / direction
    aubo-i5-full-master/  robot URDFs and meshes
user_files/               ships with the app, editable by the user
  settings.json           settings, global saved points and paths
  cam_scripts/            OpenCV / RealSense scripts added from the GUI
  gimbal_scripts/         gimbal driver scripts (rs4_can.py: DJI RS4 over CAN)
  gimbal_models/          gimbal models: joint axes, offsets, boxes (dji_rs4.json)
  paths/                  saved .arcspath projects
  exports/                speed_export.json (Speed Graph Export), export.json (arm points, scene objects, and per gimbal its frames and its J1-J3 pose every 0.1 s; each point also has the gimbals' angles at its time), bake_overspeed.csv / .xlsx
  recordings/             camera recordings
  imported_meshes/        meshes added with Import mesh
packaging/deck/           ArcsDeck.exe build: PyInstaller spec, build requirements, build_deck.bat
docs/                     not needed at runtime
  examples/cam_scripts/   example camera scripts (YOLO / RealSense / Orbbec box tracking), models/ holds yolov8n.pt
  examples/gimbal/        rs4_axis_probe.py: which RS4 command turns one joint only; rs4_spin_360.py: RS4 closed-loop camera roll (measured 360°, 3D ROLL 360); rs4_spin_test.py: diagnostics (wrap, direction, resend timing)
  CameraRemoteCommand-2.00.02/   Sony PTP SDK reference and examples
  archive/, demo/, export-format/, Function List, slides, SDK manual, bug log
```

A packaged build can move the writable folders with the `ARCS_USER_DIR` (for `user_files`) and `ARCS_STATE_DIR` (for `backend/state`) environment variables.

Functions moved into `simulatorview.py` and `timeline.py` are still reachable through their old module (for example `wp.add_scene_object` or `bake.pin_key_times`), so existing calls keep working.
