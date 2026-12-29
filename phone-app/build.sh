#!/bin/sh
# Makes ArcsPhone.apk. On Debian / Ubuntu: apt install openjdk-17-jdk-headless aapt apksigner zipalign dalvik-exchange google-android-platform-23-installer
# (or libandroid-23-java); elsewhere an Android SDK with build tools and a platform (ANDROID_HOME).
cd "$(dirname "$0")" && exec java Build.java
