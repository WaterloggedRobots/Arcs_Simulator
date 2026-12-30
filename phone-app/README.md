# ARCS Simulator phone app (Android)

`ArcsPhone.apk` is the built app: copy it to the phone and open it there (Android 8 or newer). What the app does is in the main [README](../README.md#phone-app).

## Building it

Only needed after a change in this folder. The app's pages are not here but in `backend/wwwroot/app.html`; the PC serves them, so changing them needs no new APK.

- **Windows**: double-click `build.bat`. It uses the JDK and SDK of Android Studio if that is installed, else it downloads both once into `tools\` (about 500 MB); Google's licence has to be accepted once with `y`.
- **Linux**: `./build.sh` (packages: `openjdk-17-jdk-headless aapt apksigner zipalign dalvik-exchange libandroid-23-java`, or an Android SDK in `ANDROID_HOME`).

Both run `Build.java`, which compiles, packs and signs the app and puts `ArcsPhone.apk` here. The version is the PC program's, from the file `VERSION` one folder up; `version.py` there raises it and makes the APK.

## What is here

| File | |
|---|---|
| `src/.../Main.java` | the frame: the web view, the PCs it knows, the certificate check, the microphone, which pages turn with the phone |
| `src/.../Net.java` | finding the PC on the Wi-Fi, asking to be let in |
| `src/.../Scan.java` | the QR code scanner |
| `assets/start.html` | the loading screen and the list of PCs |
| `libs/zxing-core-3.5.3.jar` | reads QR codes (ZXing, Apache License 2.0) |
| `arcs-phone.keystore` | signs the app, password `android` |

**The keystore is not a secret**: it and its password are in the repository so that everyone's build can replace the installed app. Anyone with the repository can sign an app that Android takes as an update of this one, so don't put it in a store with this key.
