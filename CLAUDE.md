# CLAUDE.md

Notes for working on this branch. The README is the user manual (build, run, layout, threads, what is not ported); read the relevant section before changing a feature, and update it in the same change.

## What this is

Branch `c-sharp-avalonia`: the C# (.NET 8) edition of the AUBO ARCS Simulator, and nothing else. The Python app (Flask + Viser, Steam Deck edition, ArcsDeck.exe) lives on the other branches (`main`, `is7-cursor-accel-fixes`, `steamdeck/latest`, `C-Sharp`); its CLAUDE.md there documents the behaviour this edition ports. Target platform is **Windows**.

- `src/ArcsSim.Core`: everything except UI and web (maths, URDF FK / IK, ARCS RPC client, bake, Simulate / real runs, objects, cameras, gimbals, files, `AppPaths`, `Python/PyHost`).
- `src/ArcsSim.Server`: the `/api/...` routes (`Routes.cs`, also registered in `Routes.Local` so the window calls them in-process via `Routes.Call`) and the threads (`ServerHost`). Kestrel only starts with `--web`.
- `src/ArcsSim.Desktop`: the Avalonia 11 window (`ArcsSimulator.exe`) with a Silk.NET OpenGL 3D view.
- `backend/`: runtime assets, not code to build: `python/` (child-process helpers: `script_host.py`, `webcam_proc.py`, `run_script.py`, `aubo_login_blob.py`; `program_runtime.py` is no helper but the top part of exported programs), `robot/aubo-i5-full-master/aubo_description` (URDF + meshes), `wwwroot/` (web page for `--web`), `layouts.json` (the default panel layouts), `state/` (autosave, git-ignored).
- `phone-app/`: the Android app, a thin Java frame (find the PC, QR code, certificate, microphone) around `backend/wwwroot/app.html` (with `app.css` and `app_blocks.js` put in by `PhoneHost.Page`), which the PC serves at `/app`. Rebuild and commit `ArcsPhone.apk` after a change in there (`build.sh` works on Linux: apt `aapt apksigner zipalign dalvik-exchange`, `libandroid-23-java`). Same keystore always, or phones refuse the update.
  Without the PC the app shows its own copy of that page (`solo.html`, packed by `Build.java`) and `Solo.java` answers its `/api/...` calls: a change to those routes' shape has to go there too, and `Arm.points` has to give the same points as `BufferPoints` in Core.
- `user_files/`: default user data shipped into dist plus the owner's saved paths.

## Build and dist

- `build.bat` makes `dist/ArcsSimulator/`: `ArcsSimulator.exe` (single-file, self-contained, compressed, native libs inside except `SDL2.dll` and `Assimp64.dll`, which Silk.NET only finds on disk: the csproj publishes them loose, build.bat copies them to `backend/native/`, and `Program.PreloadNatives` loads them from there) on top, `backend/` (replaced each build, `state/` kept), `user_files/` (robocopy `/XC /XN /XO`: only files dist lacks, so the user's data there survives; `user_files/cam_scripts` again with `/XO`, so shipped scripts update when the repo's copy is newer; the same for `Block demo*.arcspath` and `block_demo.py`), `build/python/` (embeddable Python 3.12.10, `import site` enabled in `python312._pth`, get-pip; made once; every build runs `pip install --upgrade` on `backend/python/requirements.txt` and `pyorbbecsdk2`, so the owner never pips by hand), `build/voice/` (SenseVoice speech model for `Core/Voice`, 163 MB from sherpa-onnx's GitHub releases, SHA-256 checked, made once).
- `AppPaths.Root` = first folder from the exe upwards holding `backend/` and `user_files/` (dist folder, or the repo root from source). Python: `build/python/python.exe`, then `.venv-py`, then PATH (`PyHost.FindPython`).
- Cross-build on Linux: apt `dotnet-sdk-8.0`; `dotnet publish src/ArcsSim.Desktop -r win-x64 --self-contained -p:PublishSingleFile=true -p:IncludeNativeLibrariesForSelfExtract=true`. Set `AVALONIA_TELEMETRY_OPTOUT=1` (its telemetry host is blocked by the proxy).

## Testing (no test suite)

- Run the window under `Xvfb :99` (Mesa llvmpipe; Avalonia blacklists it unless `GlxRendererBlacklist` is empty, done in `Program.cs`), drive it with `xdotool`, screenshot with `import -window root`. Start it with `--web` to script it with curl on port 5000 (kill old instances first, or it takes 5001). Xvfb can die between shell calls: restart it.
- No arm here: a small fake ARCS controller (TCP, "SOF" 0x01 + uint32 BE length + JSON-RPC body; reply to the `__login__` frame with anything) is enough for connect / read / moveJoint.
- Phone pages: Playwright with an emulated phone against `https://127.0.0.1:5443/app#k=KEY` (key: `/api/voice` act `phone`); one phone at a time, so act `phone_remove` before the next one. Gyro: CDP `DeviceOrientation.setDeviceOrientationOverride` with the accelerometer / gyroscope / magnetometer permissions.
- Voice: unpack the model `build.bat` names into a folder and set `ARCS_VOICE_DIR`. `SDL_AUDIODRIVER=disk SDL_DISKAUDIOFILEIN=x.raw` (f32 16 kHz mono) stands in for a microphone; sherpa-onnx's Kokoro TTS model makes usable test speech, resampled with ffmpeg (Melo or naive resampling don't). `/api/voice` act `say` types a command without any audio; recordings go `VoiceHub` -> `VoiceGrammar` (the table held against the model's likelihoods; its limits were set with about 1,300 clips: commands, sentences, noise, so measure again before changing them) -> text; commands go `VoiceMatcher` (pure, Core) -> `Server/VoiceCommands.cs` -> the buttons' routes, or `Sim.Single.cs` for moves.
- Numbers built in-process are `JsonValue<int>` / `<float>`: `(double)node` throws for them. Read JSON numbers with `Sim.Num` (desktop `D`, routes `D`).
- Avalonia colours with alpha are `#AARRGGBB`. `OpenGlControlBase` needs `ICustomHitTest` to get pointer events.

## Conventions

- **Version, on every push** (owner's rule): right before pushing, run `python3 version.py BRANCH` with the owner's branch the push goes to (`phone-app`, not a `claude/...` helper copy) and commit `VERSION` and `phone-app/ArcsPhone.apk` with the change. +0.0.1 per push, 0.x.0 for the first push of a new branch; the PC program and the phone app always get the same number. If the push is refused because someone else pushed first: merge, settle a conflict in those two files with either side, run it again. A different number alone must never keep a phone out, only a change that really can't work with an older app. In replies to the owner, name the version pushed.
- Commit titles: short, sentence-style, describing the behaviour change. British spelling in UI text and docs ("colour", "centre").
- Hover hints say what the item is in a few words ("Emergency stop"), never how it works or what it does in detail; that goes in the README.
- A save (`.arcspath`) that is changed or added in `user_files/paths` always gets the time in its file name and title ("Block demo 2026-12-24 1010", Hong Kong time), never the old name again, so a build adds it to dist as a new save. Other than "Block demo*" they are git-ignored: `git add -f`.
- Default camera scripts: `user_files/cam_scripts/Face track|Click track <camera>.py`, listed in `Core/Runtime/CamScripts.cs` (a renamed one goes in `Old` there), shared code in `cam_scripts/tracking/`. No cameras here: test with drawn pictures (a stand-in `cv2.VideoCapture` / `pyrealsense2`; `ARCS_PYTHON` can point to a wrapper that sets them up).
- Do not commit `bin/`, `obj/`, `dist/`, `build/`, `backend/state/`, `user_files/exports/`.
