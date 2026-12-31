package arcs.simulator.phone;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.util.Iterator;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/** The app without the PC: answers the pages (app.html, packed into the app as solo.html) as the PC would, and moves the real arm itself. There
    is no sim arm, no voice, no camera and no block program here, and paths are only played: they were baked on the PC and copied over while the
    phone was connected to it (Routes.Solo.cs). `call` never waits for the arm. No Android in here either.
    What moves stops: a jog when the page is silent for 0.3 s, or by the controller itself when the cable is out (JOG_T); a held move when the page
    is silent for 0.3 s; a path when the page is silent for 3 s. With the cable out a held move and a path go on, as nobody can reach the arm then:
    they are stopped as soon as it is back. */
final class Solo {
    static final int FRESH = 300, LOST = 3000;
    static final double JOG_T = .5, KEEP = .25, STEP = .1, LIN = .25, ROT = Math.toRadians(60), HOLD_V = Math.toRadians(60), HOLD_A = Math.toRadians(80), LEVEL_MAX = Math.toRadians(120), J4_MAX = Math.toRadians(350), THERE = .012, START = Math.toRadians(2);
    private final Arm.Dial dial; private final File dir; final String ip; final int port;
    private volatile Arm arm; private volatile boolean closed, orphan; private volatile JSONObject look = Arm.look("Not connected", "", "#4a4a52", false); private volatile double[] q; private volatile double fraction = -1; private volatile double saved = -1;
    private final ExecutorService lane = Executors.newSingleThreadExecutor(), quick = Executors.newCachedThreadPool();   // one after the other; the stop waits for nobody
    private final Object lock = new Object(); private long heard = ms();
    private JSONObject info = new JSONObject(), path; private double head;
    private volatile int epoch;                                       // a stop makes everything begun before it void

    Solo(Arm.Dial d, File dir, String ip, int port) { dial = d; this.dir = dir; this.ip = ip; this.port = port; JSONObject o = read(new File(dir, "info.json")); if (o != null) info = o; saved = readFraction(); }

    static long ms() { return System.nanoTime() / 1000000; }

    /** Connects for the first time: null, or why not. From then on it connects again by itself. */
    String open() {
        Arm a = null;
        try {
            a = new Arm(dial, ip, port, 3000); a.login();
            if (Boolean.FALSE.equals(a.steady())) { a.close(); return "The arm is moving: something else controls it"; }
            hello(a);
        } catch (Arm.Refused e) { a.close(); return "The arm did not let the phone in"; } catch (IOException e) { if (a != null) a.close(); return "The arm did not answer"; }
        thread("arm-link", new Runnable() { @Override public void run() { link(); } }); thread("arm-jog", new Runnable() { @Override public void run() { jog(); } }); return null;
    }
    private static void thread(String n, Runnable r) { Thread t = new Thread(r, n); t.setDaemon(true); t.setPriority(Thread.MAX_PRIORITY - 2); t.start(); }

    private void hello(Arm a) throws IOException {
        if (orphan) { a.stop(); a.free(); orphan = false; note("The arm was stopped: the connection was lost while it moved"); }
        a.plainTool(); if (saved > 0 && a.setFraction(saved)) forget(); try { fraction = a.fraction(); } catch (Arm.Refused e) { fraction = -1; } double[] j = a.joints(); look = a.look(); q = j; arm = a;
    }

    /** Reads the arm 25 times a second and connects again when it is gone. */
    private void link() {
        long state = 0; int bad = 0;
        while (!closed) {
            Arm a = arm;
            if (a == null || !a.up()) {
                if (a != null) gone(); Arm n = null;
                try { n = new Arm(dial, ip, port, 1500); n.login(); hello(n); bad = 0; } catch (IOException e) { if (n != null) n.close(); Arm.nap(700); }
                if (closed && n != null) n.close(); continue;
            }
            try {
                double[] j = a.joints(); if (j != null) q = j; bad = 0;
                if (ms() - state > 500) { state = ms(); look = a.look(); if (saved < 0) try { fraction = a.fraction(); } catch (Arm.Refused ignored) { } }
                watch(a);
            } catch (IOException e) { if (++bad > (uploading ? 60 : 2)) a.close(); }
            Arm.nap(40);
        }
    }
    private void gone() { synchronized (lock) { orphan |= holding || running; stopAll(false); arm = null; q = null; fraction = -1; look = Arm.look("Not connected", "", "#4a4a52", false); } }

    // ------------------------------------------------------------------ the pendant's speed %: at 100 while it jogs or plays, then as it was. It is kept in a file, so that it comes back even when the app or the cable went meanwhile
    private File fractionFile() { return new File(dir, "fraction"); }
    private double readFraction() { JSONObject o = read(fractionFile()); return o == null ? -1 : o.optDouble("f", -1); }
    private void forget() { saved = -1; fractionFile().delete(); }
    private synchronized void full(Arm a) throws IOException { if (saved < 0) { double f; try { f = a.fraction(); } catch (Arm.Refused e) { f = fraction > 0 ? fraction : 1; } fraction = f; saved = f; try { write(fractionFile(), new JSONObject().put("f", f)); } catch (Exception ignored) { } } if (!a.setFraction(1)) throw new IOException("the speed could not be set"); }
    private synchronized void restore(Arm a) { if (saved > 0 && a.setFraction(saved)) { fraction = saved; forget(); } }

    // ------------------------------------------------------------------ jogging (PhoneJog.cs, and Sim.Pad.cs with its speedLine command)
    private String jogId = ""; private double jogSeq = -1; private boolean again; private double[] want; private double[] gyro; private long until; private volatile boolean jogging; private volatile String jogErr = "";

    /** Under lock. */
    private String block() { return holding ? "Jogging is off while a command runs" : running || uploading ? "Jogging is off during playback" : arm == null || !look.optBoolean("ok") ? "Jogging is off until the robot is OK" : null; }

    private JSONObject jogWord(JSONObject b) throws Exception {
        synchronized (lock) {
            String id = b.optString("id"), no = block(); boolean held = b.optBoolean("held"), live = want != null && ms() < until; double seq = b.optDouble("seq", -1); if (!id.equals(jogId)) { jogId = id; jogSeq = -1; want = null; live = false; }
            if (seq > jogSeq) {
                jogSeq = seq;
                if (!held) { again = false; want = null; jogErr = ""; }
                else {
                    if (want != null && !live || no != null) again = true;   // the input ended meanwhile: the lock has to be let go
                    if (again) want = null;
                    else { double[] v = Arm.arr(b.optJSONArray("v")), w = new double[6]; for (int i = 0; v != null && i < 6 && i < v.length; i++) w[i] = v[i] == v[i] ? Math.max(-1, Math.min(1, v[i])) : 0; double[] g = Arm.arr(b.optJSONArray("g")); gyro = g != null && g.length == 4 && Math.abs(Rot.dot(g, g) - 1) < .1 ? g : null; if (gyro != null) w[3] = w[4] = w[5] = 0; want = w; until = ms() + FRESH; }
                }
            }
            return ok().put("armed", want != null).put("again", again).put("block", no == null ? JSONObject.NULL : no).put("occupied", false).put("ik_fail", !jogErr.isEmpty()).put("aimed", false).put("robot", look);
        }
    }

    private void jog() {
        double[] from = null; double[] sent = null; long sentAt = 0; Arm a = null;
        for (; !closed; Arm.nap(20)) try {
            double[] v, g; synchronized (lock) { boolean live = want != null && ms() < until; if (want != null && !live) { want = null; again = true; } v = live ? want.clone() : null; g = gyro; if (live) jogging = true; }
            if (v == null) { if (a != null) { a.stopLine(.5, Math.toRadians(90)); restore(a); a = null; from = null; } jogging = false; continue; }
            if (a == null) { a = arm; if (a == null) continue; a.ready(); full(a); sent = null; }
            double f = Math.max(.01, Math.min(1, saved > 0 ? saved : 1)); for (int i = 0; i < 6; i++) v[i] *= f * (i < 3 ? LIN : ROT);
            if (g == null) from = null;
            else {   // turned as the phone has been since the lock was pressed; it can still brake from the speed it gets
                double[] now = a.turned(); if (now == null) continue; if (from == null) from = Rot.inv(now); double[] w = sent == null ? new double[6] : sent, at = Rot.mul(now, from); double top = ROT * f, acc = Math.toRadians(90), room = acc * Math.min(.25, Math.max(20, ms() - sentAt) / 1000.0);
                double[] e = Rot.log(Rot.mul(g, Rot.inv(at))), d = new double[3]; double n = Math.sqrt(Rot.dot(e, e)), s = Math.min(top, Math.min(4 * n, Math.sqrt(1.4 * acc * n))); if (s < .005 * ROT) s = 0;
                for (int i = 0; i < 3; i++) d[i] = (n > 1e-6 ? e[i] * s / n : 0) - w[3 + i]; double m = Math.sqrt(Rot.dot(d, d)); for (int i = 0; i < 3; i++) v[3 + i] = w[3 + i] + d[i] * (m <= room ? 1 : room / m);
            }
            // each command starts the controller's move again: only for a step of the stick, or to keep it going
            boolean step = sent == null; for (int i = 0; i < 6 && !step; i++) step = Math.abs(v[i] - sent[i]) > (g == null || i < 3 ? STEP : .04) * f * (i < 3 ? LIN : ROT) || v[i] == 0 != (sent[i] == 0);
            boolean moves = false; for (double x : v) moves |= x != 0; if (!step && (!moves || ms() - sentAt < KEEP * 1000) || ms() - sentAt < 40) continue;
            sent = v; sentAt = ms(); try { a.speedLine(v, .5, JOG_T); jogErr = ""; } catch (Arm.Refused e) { jogErr = e.getMessage(); }
        } catch (IOException e) { synchronized (lock) { if (want != null) { want = null; again = true; } } if (a != null && !a.up()) a = null; }
        if (a != null) { a.stopLine(.5, Math.toRadians(90)); restore(a); }
    }

    // ------------------------------------------------------------------ held moves: auto level, and to the start of the path (PhoneMove.cs)
    private volatile boolean holding; private double press = -1, ended = -1; private long holdUntil; private double[] goal; private boolean arrived; private String holdErr = "";

    private JSONObject moveWord(JSONObject b) throws Exception {
        synchronized (lock) {
            double n = b.optDouble("press", -1); boolean held = b.optBoolean("held"); String why = null;
            if (!held) { if (holding && n >= press) endHold(); ended = Math.max(ended, n); }
            else if (holding && n == press) { if (!holdErr.isEmpty()) { why = holdErr; endHold(); } else holdUntil = ms() + FRESH; }
            else if (n <= ended) why = holdErr.isEmpty() ? "Let go and press again" : holdErr;
            else if (holding || want != null || jogging) why = "Let go of the lock first";
            else if (running || uploading) why = "Stop playback first";
            else if (arm == null || q == null || !look.optBoolean("ok")) why = "The robot isn't ready";
            else {
                double[] to = null; if ("start".equals(b.optString("to"))) { if (path == null) why = "Load a path first"; else to = first(); }
                else if ("level".equals(b.optString("to"))) { to = q.clone(); to[3] = Math.toRadians(info.optDouble("level", 0)); double d = Math.abs(to[3] - q[3]); if (d < Math.toRadians(.05)) why = "Already level"; else if (d > LEVEL_MAX || Math.abs(to[3]) > J4_MAX) why = "Levelling would turn the wrist too far"; }
                else why = "This needs the PC";
                if (why == null) {
                    holding = true; press = n; holdUntil = ms() + FRESH; goal = to; arrived = false; holdErr = ""; final Arm a = arm; final double[] t = to; final int me = epoch;
                    lane.execute(new Runnable() { @Override public void run() { if (me != epoch || !holding) return; try { a.moveJoint(t, Math.min(HOLD_A, least("amax", HOLD_A)), Math.min(HOLD_V, least("vmax", HOLD_V))); if (me != epoch) a.stop(); } catch (IOException e) { holdErr = e.getMessage(); } } });
                } else ended = n;
            }
            JSONObject r = ok().put("ok", why == null).put("robot", look).put("move", move()); if (why != null) r.put("error", why); return r;
        }
    }
    /** Under lock. */
    private void endHold() {
        if (!holding) return; holding = false; ended = press; final Arm a = arm; final double acc = HOLD_A * Math.max(.2, fraction > 0 ? fraction : 1); if (a == null) return;
        lane.execute(new Runnable() { @Override public void run() { try { a.softStop(acc); } catch (IOException ignored) { } } });
    }
    private JSONObject move() throws Exception { return new JSONObject().put("holding", holding).put("arrived", arrived).put("mismatch", true); }
    private double least(String k, double or) { double[] v = Arm.arr(info.optJSONArray(k)); if (v == null || v.length < 6) return or; double m = v[0]; for (double x : v) m = Math.min(m, x); return m > 0 ? m : or; }

    // ------------------------------------------------------------------ a path: loaded, uploaded, played
    private volatile boolean uploading, uploaded, running; private String phase = ""; private long startAt; private double end;
    private double[] first() { return Arm.arr(path.optJSONArray("q").optJSONArray(0)); }

    private JSONObject upload() throws Exception {
        final JSONObject p = path; final Arm a = arm; if (p == null) return no("Load a path first"); if (a == null) return no("No connection to the arm"); if (uploading || running || holding || jogging) return no("Stop playback first"); if (!p.optString("fast").isEmpty()) return no("Too fast in places");
        final int me = epoch; uploading = true; uploaded = false; phase = "uploading";
        lane.execute(new Runnable() { @Override public void run() {
            String bad = null;
            try {
                JSONArray jq = p.getJSONArray("q"); double[][] pts = new double[jq.length()][]; for (int i = 0; i < pts.length; i++) pts[i] = Arm.arr(jq.getJSONArray(i));
                Arm.Points b = Arm.points(Arm.arr(p.getJSONArray("t")), pts);
                double[] v = Arm.arr(info.optJSONArray("vmax")), c = Arm.arr(info.optJSONArray("amax")); if (v == null || c == null || v.length < 6 || c.length < 6) throw new IOException("the arm's limits were not copied from the PC");
                a.upload(b.q, b.dt, v, c, new Arm.Going() { @Override public boolean on() { return me == epoch && a.up(); } });
            } catch (Exception e) { bad = String.valueOf(e.getMessage()); }
            synchronized (lock) { if (me != epoch) return; uploading = false; uploaded = bad == null; phase = bad == null ? "uploaded" : "upload failed: " + bad; }
        } });
        return ok();
    }
    private boolean atStart() { double[] j = q; return path != null && j != null && Arm.far(first(), j) < START; }
    private JSONObject run() throws Exception {
        final Arm a = arm; if (a == null) return no("No connection to the arm"); if (!look.optBoolean("ok")) return no("The robot isn't ready"); if (!uploaded) return no("Upload the path first"); if (!atStart()) return no("The arm is not at the start"); if (holding || jogging || want != null || running) return no("Let go of the lock first");
        final int me = epoch; running = true; phase = "running"; startAt = ms(); head = 0; double[] t = Arm.arr(path.getJSONArray("t")); end = t[t.length - 1];
        lane.execute(new Runnable() { @Override public void run() {
            String bad = null; if (me != epoch) return; try { full(a); if (me != epoch) return; a.play(); if (me != epoch) { a.stop(); return; } } catch (IOException e) { bad = e.getMessage(); }   // a stop that came meanwhile counts
            synchronized (lock) { if (me != epoch) return; startAt = ms(); if (bad != null) { running = uploaded = false; phase = "failed: " + bad; } } if (bad != null) { a.stop(); restore(a); }
        } });
        return ok();
    }
    /** From the link's thread: what has ended, and what nobody watches any more. */
    private void watch(final Arm a) throws IOException {
        boolean over; synchronized (lock) {
            if (holding) { double[] j = q; if (j != null && Arm.far(j, goal) < THERE) arrived = true; if (ms() > holdUntil) endHold(); }
            if (running) { head = Math.min(end, (ms() - startAt) / 1000.0); if (!look.optBoolean("ok")) { stopAll(true); phase = "stopped: " + look.optString("label"); return; } if (ms() - heard > LOST) { stopAll(true); phase = "stopped"; return; } }
            over = running && ms() - startAt > end * 1000 + 500;
        }
        if (over && a.task() == -1) synchronized (lock) { if (running) { running = uploaded = false; phase = "done"; lane.execute(new Runnable() { @Override public void run() { restore(a); } }); } }
    }

    // ------------------------------------------------------------------ stop
    /** Under lock: nothing goes on, and nothing that is under way in here goes to the arm any more. */
    private void stopAll(boolean tell) {
        epoch++; final boolean path = running || uploading || uploaded; if (want != null) { want = null; again = true; } if (holding) { holding = false; ended = press; } running = uploading = uploaded = false; if (path) phase = "stopped";
        final Arm a = arm; if (tell && a != null) quick.execute(new Runnable() { @Override public void run() { a.stop(); a.free(); for (int i = 0; i < 10; i++) { try { if (a.task() == -1) break; } catch (IOException e) { break; } a.stop(); } restore(a); } });
    }
    private JSONObject stop() throws Exception { synchronized (lock) { boolean on = arm != null; stopAll(true); return on ? ok().put("command", JSONObject.NULL) : no("The arm is out of reach: use the emergency stop"); } }
    /** The app is left or the arm is let go. */
    void close() { if (closed) return; closed = true; synchronized (lock) { stopAll(running || holding); } quick.execute(new Runnable() { @Override public void run() { Arm.nap(600); lane.shutdown(); Arm a = arm; if (a != null) { restore(a); a.close(); } quick.shutdown(); } }); }
    /** The page is not seen any more. */
    void hidden() { synchronized (lock) { if (want != null) { want = null; again = true; } if (holding) endHold(); } }

    // ------------------------------------------------------------------ what the page asks for
    private static JSONObject ok() throws Exception { return new JSONObject().put("ok", true); }
    private static JSONObject no(String why) throws Exception { return new JSONObject().put("ok", false).put("error", why); }
    private JSONArray news = new JSONArray(); private int newsNo;
    private void note(String s) { try { synchronized (lock) { news = new JSONArray().put(new JSONObject().put("no", ++newsNo).put("text", s)); } } catch (Exception ignored) { } }

    String call(String url, String body) {
        try {
            int at = url.indexOf('?'); String u = at < 0 ? url : url.substring(0, at), ask = at < 0 ? "" : url.substring(at + 1); JSONObject b = body == null || body.isEmpty() ? new JSONObject() : new JSONObject(body);
            if (u.equals("/api/voice/stop")) return stop().toString();
            synchronized (lock) {
                if (closed) return no("No connection to the arm").put("up", false).toString();
                heard = ms(); JSONObject r;
                if (u.equals("/api/jog")) r = jogWord(b); else if (u.equals("/api/phone/move")) r = moveWord(b);
                else if (u.equals("/api/voice")) { String p = ""; for (String x : ask.split("&")) if (x.startsWith("page=")) p = x.substring(5); r = page(ok(), p); }
                else if (u.equals("/api/phone/do")) r = page(act(b), b.optString("page")); else r = no("This needs the PC");
                return r.put("robot", look).put("up", arm != null).toString();
            }
        } catch (Exception e) { return "{\"ok\":false,\"up\":false,\"error\":" + JSONObject.quote(String.valueOf(e.getMessage())) + "}"; }
    }

    private JSONObject act(JSONObject b) throws Exception {
        String a = b.optString("act"); boolean busy = running || uploading;
        if (a.equals("fraction")) { final double f = Math.max(1, Math.min(100, b.optDouble("percent", 100))) / 100; final Arm x = arm; if (x == null) return no("No connection to the arm"); if (saved > 0) { saved = f; try { write(fractionFile(), new JSONObject().put("f", f)); } catch (IOException ignored) { } } else lane.execute(new Runnable() { @Override public void run() { if (saved < 0) x.setFraction(f); } }); fraction = f; return ok(); }
        if (a.equals("seek")) { if (!busy) head = Math.max(0, b.optDouble("t", 0)); return ok(); }
        if (a.equals("load")) { if (busy || holding) return no("Stop playback first"); JSONObject p = read(file(b.optString("id"))); if (p == null || p.optJSONArray("q") == null || p.getJSONArray("q").length() < 2) return no("This path is not on the phone"); path = p; uploaded = false; phase = ""; head = 0; return ok(); }
        if (a.equals("upload")) return upload(); if (a.equals("run")) return run(); return no("This needs the PC");
    }

    /** The parts of PhonePage in Routes.Phone.cs that there are without a PC. */
    private JSONObject page(JSONObject r, String which) throws Exception {
        JSONObject p = new JSONObject().put("fraction", fraction > 0 ? saved > 0 ? saved : fraction : JSONObject.NULL).put("move", move()).put("films", news)
            .put("play", new JSONObject().put("sim", false).put("paused", false).put("real", running).put("uploading", uploading).put("uploaded", uploaded).put("at_start", atStart()).put("phase", phase).put("head", head));
        if (which.equals("time")) p.put("keys", path == null ? new JSONArray() : path.getJSONArray("keys")).put("name", path == null ? "" : path.optString("name")).put("playable", true).put("runnable", path != null && path.optString("fast").isEmpty()).put("curve", path == null ? new JSONArray() : path.optJSONArray("curve"));
        if (which.equals("paths")) { JSONArray l = new JSONArray(), all = info.optJSONArray("paths"); for (int i = 0; all != null && i < all.length(); i++) { JSONObject x = all.getJSONObject(i); if (file(x.optString("id")).exists()) l.put(new JSONObject().put("id", x.optString("id")).put("name", x.optString("name")).put("n", x.optInt("n")).put("s", x.optDouble("s", 0)).put("loaded", path != null && path.optString("id").equals(x.optString("id")))); } p.put("paths", l); }
        return r.put("page", p);
    }

    // ------------------------------------------------------------------ what was copied from the PC: info.json (the arm's address, limits and level, and the list of paths) and a file for each path
    private File file(String id) { return file(dir, id); }
    private static File file(File dir, String id) { StringBuilder s = new StringBuilder("p_"); for (char c : id.toCharArray()) if (c < 128 && Character.isLetterOrDigit(c)) s.append(c); else s.append('_').append((int) c).append('_'); return new File(dir, s + ".json"); }
    /** The signatures of the paths that are here, by id. */
    static String kept(File dir) { JSONObject r = new JSONObject(), i = read(new File(dir, "info.json")); try { JSONArray l = i == null ? null : i.optJSONArray("paths"); for (int n = 0; l != null && n < l.length(); n++) { JSONObject x = l.getJSONObject(n); if (file(dir, x.getString("id")).exists()) r.put(x.getString("id"), x.optString("sig")); } } catch (Exception ignored) { } return r.toString(); }
    /** A path from the PC. */
    static boolean keepPath(File dir, String json) { try { JSONObject o = new JSONObject(json); if (o.getJSONArray("q").length() < 2 || o.getJSONArray("q").length() != o.getJSONArray("t").length()) return false; dir.mkdirs(); write(file(dir, o.getString("id")), o); return true; } catch (Exception e) { return false; } }
    /** The PC's list, once its paths are here: what isn't on it goes. */
    static boolean keepInfo(File dir, String json) {
        try {
            JSONObject o = new JSONObject(json); java.util.Set<String> on = new java.util.HashSet<String>(); JSONArray l = o.getJSONArray("paths"); for (int i = 0; i < l.length(); i++) on.add(file(dir, l.getJSONObject(i).getString("id")).getName());
            dir.mkdirs(); write(new File(dir, "info.json"), o); File[] all = dir.listFiles(); if (all != null) for (File f : all) if (f.getName().startsWith("p_") && !on.contains(f.getName())) f.delete(); return true;
        } catch (Exception e) { return false; }
    }
    static JSONObject read(File f) { try { FileInputStream in = new FileInputStream(f); try { java.io.ByteArrayOutputStream o = new java.io.ByteArrayOutputStream(); byte[] b = new byte[65536]; for (int n; (n = in.read(b)) > 0; ) o.write(b, 0, n); return new JSONObject(o.toString("UTF-8")); } finally { in.close(); } } catch (Exception e) { return null; } }
    /** Whole or not at all. */
    private static void write(File f, JSONObject o) throws IOException { File t = new File(f.getPath() + ".new"); FileOutputStream s = new FileOutputStream(t); try { s.write(o.toString().getBytes("UTF-8")); s.getFD().sync(); } finally { s.close(); } if (!t.renameTo(f)) throw new IOException("not written"); }

    /** Rotations as w, x, y, z. */
    static final class Rot {
        static double dot(double[] a, double[] b) { double s = 0; for (int i = 0; i < a.length; i++) s += a[i] * b[i]; return s; }
        static double[] inv(double[] q) { return new double[]{q[0], -q[1], -q[2], -q[3]}; }
        static double[] mul(double[] a, double[] b) { return new double[]{a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2], a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]}; }
        static double[] exp(double x, double y, double z) { double a = Math.sqrt(x * x + y * y + z * z), s = a < 1e-9 ? .5 : Math.sin(a / 2) / a; return new double[]{Math.cos(a / 2), x * s, y * s, z * s}; }
        static double[] log(double[] q) { double s = q[0] < 0 ? -1 : 1, n = Math.sqrt(q[1] * q[1] + q[2] * q[2] + q[3] * q[3]), k = n < 1e-9 ? 2 : 2 * Math.atan2(n, s * q[0]) / n; return new double[]{s * q[1] * k, s * q[2] * k, s * q[3] * k}; }
    }
}
