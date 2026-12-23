"""Runs a user's script the way `python script.py` would. The app's own Python (the embeddable one build.bat installs)
doesn't look for modules in the script's folder by itself, so a script couldn't import the files beside it.

    python run_script.py <script.py>
"""
import os
import runpy
import sys

path = os.path.abspath(sys.argv[1])
sys.path[0:0] = [os.path.dirname(path)]
sys.argv = [path]
for out in (sys.stdout, sys.stderr):
    out.reconfigure(encoding="utf-8", errors="replace")
runpy.run_path(path, run_name="__main__")
