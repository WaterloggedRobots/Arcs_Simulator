"""Video hints for saved paths (Bookmarks): when a path is stored, its baked
motion is replayed on the sim arm and the 3D view is recorded, frame by frame,
from the world view's own camera (viser `ClientHandle.get_render`, 320 x 200),
into an animated GIF (160 x 100, half the render, to keep it small) in
user_files/path_previews/<path id>.gif. The page shows it when
the pointer is over the path in the Bookmarks list ("No preview available"
when there is none: the path wasn't baked, no 3D view was open, a render
failed). Deleting the path deletes its preview.
"""
from __future__ import annotations

import io
import threading
import time
from pathlib import Path

import numpy as np

import app_paths

PREVIEWS_DIR = app_paths.USER_DIR / "path_previews"
WIDTH, HEIGHT = 320, 200     # rendered at this size by the browser
STORE_W, STORE_H = 160, 100  # stored at half of it (smaller files; the page shows it at 240 x 150)
MAX_FRAMES = 48
MIN_FRAMES = 12
FRAMES_PER_S = 4.0         # frames per second of path, up to MAX_FRAMES
PLAY_S = (0.06, 0.15)      # each frame shown this long (s): long paths play faster
RENDER_TIMEOUT_S = 4.0
FIRST_TIMEOUT_S = 12.0     # the first render can take a while (shaders)

_jobs = {}                 # pid -> {"state": "recording" | "done" | "failed", "error"}
_lock = threading.Lock()


def path_file(pid):
    safe = "".join(c for c in str(pid) if c.isalnum() or c in "_-")
    return PREVIEWS_DIR / ("%s.gif" % safe)


def status(pid):
    j = _jobs.get(str(pid)) or {}
    f = path_file(pid)
    return {"state": j.get("state") or ("done" if f.is_file() else "none"),
            "error": j.get("error") or "", "has": f.is_file()}


def delete(pid):
    _jobs.pop(str(pid), None)
    try:
        path_file(pid).unlink()
    except FileNotFoundError:
        pass
    except Exception as e:
        print("path preview: delete failed", pid, e)


def _clients():
    """Connected viewers, the world view(s) first (camera panes render a camera's view)."""
    import robot_runtime as rr
    import waypoints as wp
    server = getattr(wp, "server", None)
    if server is None:
        return []
    clients = server.get_clients()
    ids = list(clients.keys())
    try:
        world = set(rr._world_ids(ids))
    except Exception:
        world = set(ids[:1])
    return [clients[c] for c in sorted(ids, key=lambda c: (c not in world, c))]


def _first_render(clients):
    """(client, frame) from the first viewer that answers a render request."""
    last = None
    for c in clients:
        try:
            return c, c.get_render(HEIGHT, WIDTH, timeout=FIRST_TIMEOUT_S)
        except Exception as e:
            last = e
    raise RuntimeError(str(last or "no viewer answered"))


def _frame_times(samples):
    t_end = float(samples[-1]["t"])
    n = int(min(MAX_FRAMES, max(MIN_FRAMES, round(t_end * FRAMES_PER_S))))
    return [t_end * k / (n - 1) for k in range(n)], t_end


def _q_at(samples, t):
    ts = [float(s["t"]) for s in samples]
    if t <= ts[0]:
        return np.asarray(samples[0]["q"], dtype=float)
    if t >= ts[-1]:
        return np.asarray(samples[-1]["q"], dtype=float)
    i = int(np.searchsorted(ts, t)) - 1
    a, b = samples[i], samples[i + 1]
    u = (t - ts[i]) / max(1e-9, ts[i + 1] - ts[i])
    return (1 - u) * np.asarray(a["q"], dtype=float) + u * np.asarray(b["q"], dtype=float)


def record(pid, samples):
    """Start recording path `pid` from its baked joint samples [{t, q}] on a
    thread. Returns False (and no preview) when there is nothing to replay."""
    pid = str(pid)
    if not samples or len(samples) < 2:
        _jobs[pid] = {"state": "failed", "error": "the path isn't baked"}
        return False
    _jobs[pid] = {"state": "recording", "error": ""}
    threading.Thread(target=_run, args=(pid, list(samples)), name="path-preview", daemon=True).start()
    return True


def _run(pid, samples):
    import robot_runtime as rr
    with _lock:
        model = getattr(rr, "robot_sim", None)
        viewer = getattr(rr, "viewer", None)
        clients = _clients()
        if model is None or viewer is None or not clients:
            _jobs[pid] = {"state": "failed", "error": "no 3D view open"}
            return
        saved = np.asarray(model.angle_vector(), dtype=float).copy()
        frames = []
        times, t_end = _frame_times(samples)
        err = ""
        client = None
        try:
            for t in times:
                # The replay: the sim arm at the path's pose at t, then the view
                # rendered by the world-view browser from its camera.
                model.angle_vector(_q_at(samples, t))
                try:
                    viewer.redraw()
                except Exception:
                    pass
                time.sleep(0.03)
                if client is None:
                    client, img = _first_render(clients)
                else:
                    img = client.get_render(HEIGHT, WIDTH, timeout=RENDER_TIMEOUT_S)
                frames.append(np.asarray(img)[..., :3].astype(np.uint8))
        except Exception as e:
            err = "render failed: %s" % e
        finally:
            model.angle_vector(saved)
            try:
                viewer.redraw()
            except Exception:
                pass
        if err or len(frames) < 2:
            _jobs[pid] = {"state": "failed", "error": err or "no frames"}
            print("path preview:", pid, _jobs[pid]["error"])
            return
        try:
            from PIL import Image
            ims = [Image.fromarray(f).resize((STORE_W, STORE_H), Image.LANCZOS) for f in frames]
            # One palette for every frame (from a strip of 8 frames, so colours
            # that appear later are in it) and no dithering: ~60 % smaller than
            # per-frame dithered palettes, and frames diff well.
            pick = ims[:: max(1, len(ims) // 8)][:8]
            strip = Image.new("RGB", (STORE_W, STORE_H * len(pick)))
            for k, im in enumerate(pick):
                strip.paste(im, (0, STORE_H * k))
            pal = strip.quantize(256, dither=Image.Dither.NONE)
            ims = [im.quantize(palette=pal, dither=Image.Dither.NONE) for im in ims]
            per = min(PLAY_S[1], max(PLAY_S[0], t_end / len(frames) / 4.0))
            app_paths.ensure_dir(PREVIEWS_DIR)
            buf = io.BytesIO()
            ims[0].save(buf, format="GIF", save_all=True, append_images=ims[1:], duration=int(per * 1000), loop=0, optimize=True)
            Path(path_file(pid)).write_bytes(buf.getvalue())
            _jobs[pid] = {"state": "done", "error": ""}
            print("path preview:", pid, len(frames), "frames")
        except Exception as e:
            _jobs[pid] = {"state": "failed", "error": "save failed: %s" % e}
            print("path preview:", pid, _jobs[pid]["error"])
