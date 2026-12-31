package arcs.simulator.phone;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.DataInputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;

/** The arm's controller, spoken to directly: what ArcsRpcClient.cs and RobotArcs.cs are on the PC, as far as the phone needs it. A frame is
    "SOF" 1, the length (4 bytes, big-endian), then JSON-RPC 2.0 with named parameters; only the login is no JSON. No Android in here, so that
    it can be tried on a desktop. */
final class Arm {
    static final int PORT = 30004;
    private static final String LOGIN = "__login__\naubo\n3353545435353664345433434443435463466335333566235443434253142434333426365553\n0.24.0\n";   // the factory password, as pyaubo_sdk writes it
    private static final int LONG = 120000;

    /** Opens the socket: on a phone over the cable or the Wi-Fi, whichever the address belongs to. */
    interface Dial { Socket socket(String ip) throws IOException; }

    private static final class Wait { final CountDownLatch done = new CountDownLatch(1); JSONObject reply; }

    private final Socket s; private final OutputStream out; private final Map<String, Wait> waits = new HashMap<String, Wait>(); private long seq; private volatile boolean up = true;
    String name = "rob1";

    Arm(Dial d, String ip, int port, int ms) throws IOException {
        s = d.socket(ip); boolean ok = false;
        try { s.connect(new InetSocketAddress(ip, port), ms); s.setTcpNoDelay(true); out = s.getOutputStream(); ok = true; } finally { if (!ok) try { s.close(); } catch (IOException ignored) { } }
        Thread t = new Thread("arm-read") { @Override public void run() { listen(); } }; t.setDaemon(true); t.start();
    }

    /** Is there an AUBO controller at this address? Other robots have the port as well. */
    static boolean answers(Dial d, String ip, int port, int ms) {
        Arm a = null; try { a = new Arm(d, ip, port, ms); a.call("SystemInfo.getInterfaceVersionCode", 1200); return true; } catch (Refused e) { return true; } catch (IOException e) { return false; } finally { if (a != null) a.close(); }
    }

    /** Lets this phone in and asks which robot there is. */
    void login() throws IOException {
        try { call("SystemInfo.getInterfaceVersionCode", 1500); } catch (Refused ignored) { }
        Wait w = new Wait(); synchronized (waits) { waits.put("login", w); } send(LOGIN); try { w.done.await(1500, TimeUnit.MILLISECONDS); } catch (InterruptedException e) { throw new IOException(e); }
        synchronized (waits) { waits.remove("login"); }
        Object n = call("getRobotNames", 1500); if (!(n instanceof JSONArray) || ((JSONArray) n).length() == 0) throw new Refused("there is no robot on the controller", 0); name = ((JSONArray) n).optString(0);
    }

    boolean up() { return up; }
    void close() { up = false; try { s.close(); } catch (IOException ignored) { } synchronized (waits) { for (Wait w : waits.values()) w.done.countDown(); waits.clear(); } }

    private void send(String text) throws IOException {
        byte[] b = text.getBytes("UTF-8"), f = new byte[8 + b.length]; f[0] = 'S'; f[1] = 'O'; f[2] = 'F'; f[3] = 1; for (int i = 0; i < 4; i++) f[4 + i] = (byte) (b.length >> 24 - 8 * i); System.arraycopy(b, 0, f, 8, b.length);
        try { synchronized (out) { out.write(f); out.flush(); } } catch (IOException e) { close(); throw e; }
    }

    private void listen() {
        try {
            DataInputStream in = new DataInputStream(new java.io.BufferedInputStream(s.getInputStream()));
            while (up) {
                if (in.readByte() != 'S' || in.readByte() != 'O' || in.readByte() != 'F') break; in.readByte(); int n = in.readInt(); if (n < 0 || n > 64 << 20) break; byte[] b = new byte[n]; in.readFully(b);
                JSONObject o = null; try { o = new JSONObject(new String(b, "UTF-8")); } catch (Exception ignored) { }
                Wait w; synchronized (waits) { w = o == null ? null : waits.remove(o.optString("id")); if (w == null) w = waits.remove("login"); }   // the login's answer has no id
                if (w != null) { w.reply = o; w.done.countDown(); }
            }
        } catch (IOException ignored) { } finally { close(); }
    }

    /** The controller answered, but not with what was asked for. */
    static final class Refused extends IOException { final int code; Refused(String s, int code) { super(s); this.code = code; } }

    /** `args`: name, value, name, value... */
    Object call(String method, int ms, Object... args) throws IOException {
        if (!up) throw new IOException("the arm is gone"); Wait w = new Wait(); String id;
        try {
            JSONObject r = new JSONObject(); synchronized (waits) { id = "ph" + ++seq; waits.put(id, w); }
            r.put("id", id).put("jsonrpc", "2.0").put("method", method); if (args.length > 0) { JSONObject p = new JSONObject(); for (int i = 0; i < args.length; i += 2) p.put((String) args[i], args[i + 1] instanceof double[] ? list((double[]) args[i + 1]) : args[i + 1]); r.put("params", p); }
            send(r.toString());
        } catch (org.json.JSONException e) { throw new IOException(e); }
        try { if (!w.done.await(ms, TimeUnit.MILLISECONDS)) throw new java.net.SocketTimeoutException(method + ": no answer"); } catch (InterruptedException e) { throw new IOException(e); } finally { synchronized (waits) { waits.remove(id); } }
        if (w.reply == null) throw new IOException("the arm is gone"); if (w.reply.opt("error") != null && !w.reply.isNull("error")) throw new Refused(method + ": " + w.reply.opt("error"), -1);
        Object o = w.reply.opt("result"); return o == JSONObject.NULL ? null : o;
    }

    static JSONArray list(double[] v) throws org.json.JSONException { JSONArray a = new JSONArray(); for (double x : v) a.put(x); return a; }
    static double[] arr(Object o) { if (!(o instanceof JSONArray)) return null; JSONArray a = (JSONArray) o; double[] v = new double[a.length()]; for (int i = 0; i < v.length; i++) v[i] = a.optDouble(i); return v; }

    private Object m(String f, Object... a) throws IOException { return call(name + ".MotionControl." + f, 1500, a); }
    private Object st(String f) throws IOException { return call(name + ".RobotState." + f, 1000); }
    private boolean tried(String f, Object... a) { try { m(f, a); return true; } catch (IOException e) { return false; } }
    private static int code(Object o) { return o instanceof Number ? ((Number) o).intValue() : 0; }
    private void must(Object o, String what) throws IOException { int c = code(o); if (c != 0) throw new Refused(what + " (code " + c + ")", c); }

    // ------------------------------------------------------------------ what it says
    /** Null when the controller has no joints to tell; an IOException when it is silent. */
    double[] joints() throws IOException { double[] q; try { q = arr(call(name + ".RobotState.getJointPositions", 600)); } catch (Refused e) { return null; } return q == null || q.length < 6 ? null : java.util.Arrays.copyOf(q, 6); }
    /** How the tool is turned, w, x, y, z about the base's axes. */
    double[] turned() throws IOException { double[] p = arr(st("getTcpPose")); return p == null || p.length < 6 ? null : Solo.Rot.mul(Solo.Rot.exp(0, 0, p[5]), Solo.Rot.mul(Solo.Rot.exp(0, p[4], 0), Solo.Rot.exp(p[3], 0, 0))); }
    /** Null: it didn't say. */
    Boolean steady() { try { Object o = st("isSteady"); return o instanceof Boolean ? (Boolean) o : null; } catch (IOException e) { return null; } }
    /** What the controller works on, -1 for nothing. */
    int task() throws IOException { Object o = m("getExecId"); return o instanceof Number ? ((Number) o).intValue() : -1; }
    double fraction() throws IOException { Object o = m("getSpeedFraction"); if (o instanceof Number) return ((Number) o).doubleValue(); throw new Refused("no speed", 0); }
    boolean setFraction(double f) { return tried("setSpeedFraction", "fraction", f); }

    private static final String[] MODES = {"NoController", "Disconnected", "ConfirmSafety", "Booting", "PowerOff", "PowerOn", "Idle", "BrakeReleasing", "BackDrive", "Running", "Maintaince", "Error", "PowerOffing"};   // -1..11
    private static final String[] SAFE = {"Undefined", "Normal", "ReducedMode", "Recovery", "Violation", "ProtectiveStop", "SafeguardStop", "SystemEmergencyStop", "RobotEmergencyStop", "Fault"};
    private static String word(Object o, String[] l, int from) { if (o instanceof Number) { int i = ((Number) o).intValue() - from; return i >= 0 && i < l.length ? l[i] : "Unknown"; } String s = String.valueOf(o); s = s.substring(s.lastIndexOf('.') + 1); for (String x : l) if (x.equalsIgnoreCase(s)) return x; return "Unknown"; }
    private static final String[][] LABELS = {{"PowerOff", "Powered off"}, {"PowerOffing", "Powering off"}, {"PowerOn", "Powered on (brakes on)"}, {"Idle", "Idle"}, {"Booting", "Booting"}, {"BrakeReleasing", "Releasing brakes"}, {"BackDrive", "Back drive"}, {"ConfirmSafety", "Confirm safety"}, {"Maintaince", "Maintenance"}, {"Running", "Running"}, {"Disconnected", "Controller disconnected"}, {"NoController", "No controller"}};

    /** The robot status bar as on the PC (RobotArcs.ReadState, Sim.ArmLook): label, detail, colour, ok. */
    JSONObject look() throws IOException {
        Object[] v = new Object[3]; String[] q = {"getRobotModeType", "getSafetyModeType", "isCollisionOccurred"}; for (int i = 0; i < 3; i++) try { v[i] = st(q[i]); } catch (Refused ignored) { }
        return look(word(v[0], MODES, -1), word(v[1], SAFE, 0), Boolean.TRUE.equals(v[2]));
    }
    static JSONObject look(String mode, String safe, boolean hit) {
        boolean estop = safe.endsWith("EmergencyStop"), stop = safe.equals("ProtectiveStop") || safe.equals("SafeguardStop"), fault = safe.equals("Fault") || safe.equals("Violation") || mode.equals("Error"), fine = safe.equals("Normal") || safe.equals("ReducedMode"), ok = fine && !hit && (mode.equals("Running") || mode.equals("Idle"));
        String l = estop ? "Emergency stop" : hit || stop ? "Collision / protective stop" : fault ? "Fault" : ok ? mode.equals("Idle") ? "OK (idle)" : "OK" : mode; if (l.equals(mode)) for (String[] x : LABELS) if (x[0].equals(mode)) l = x[1];
        return look(l, mode + " · " + safe, estop ? "#c0392b" : ok ? "#2e8b57" : "#d9822b", ok);
    }
    static JSONObject look(String label, String detail, String colour, boolean ok) { try { return new JSONObject().put("label", label).put("detail", detail).put("colour", colour).put("ok", ok).put("target", "real"); } catch (Exception e) { return new JSONObject(); } }

    // ------------------------------------------------------------------ what it does
    void ready() { tried("startMove"); try { if (Boolean.TRUE.equals(m("isServoModeEnabled"))) m("setServoMode", "enable", false); } catch (IOException ignored) { } }
    /** The PC sets this on every connection too: the jog turns the tool about the flange on both. */
    void plainTool() { try { call(name + ".RobotConfig.setTcpOffset", 1500, "offset", new double[6]); } catch (IOException ignored) { } }
    /** Along and about the base's axes, m/s and rad/s, for `t` seconds; without a new word it brakes by itself then. */
    void speedLine(double[] v, double acc, double t) throws IOException { must(m("speedLine", "xd", v, "a", acc, "t", t), "speedLine"); }
    void stopLine(double acc, double rot) { tried("stopLine", "acc", acc, "acc_rot", rot); }
    void moveJoint(double[] q, double acc, double vel) throws IOException { tried("clearPath"); tried("startMove"); must(m("moveJoint", "q", q, "a", acc, "v", vel, "blend_radius", 0.0, "duration", 0.0), "moveJoint"); }
    void softStop(double acc) throws IOException { tried("stopJoint", "acc", acc); for (long end = System.nanoTime() + 3000000000L; System.nanoTime() < end && up; nap(20)) if (Boolean.TRUE.equals(steady())) break; tried("clearPath"); }
    /** As fast as it can: the first call counts, the others make sure. False: none of them got there. */
    boolean stop() { boolean ok = tried("stopMove", "quick", true, "all_tasks", true); ok |= tried("stopJoint", "acc", 8.0); ok |= tried("stopLine", "acc", 4.0, "acc_rot", 8.0); tried("clearPath"); return ok; }
    void free() { tried("pathBufferFree", "name", "rec"); }

    interface Going { boolean on(); }
    /** Loads a path (a point every `dt` seconds) into the controller. Nothing moves yet. */
    void upload(List<double[]> q, double dt, double[] vmax, double[] amax, Going go) throws IOException {
        free(); String b = name + ".MotionControl.pathBuffer"; call(b + "Alloc", LONG, "name", "rec", "type", 2, "size", q.size());
        for (int i = 0; i < q.size(); i += 40) { if (!go.on()) throw new IOException("stopped"); JSONArray l = new JSONArray(); try { for (double[] x : q.subList(i, Math.min(q.size(), i + 40))) l.put(list(x)); } catch (org.json.JSONException e) { throw new IOException(e); } must(call(b + "Append", LONG, "name", "rec", "waypoints", l), "pathBufferAppend"); }
        must(call(b + "Eval", LONG, "name", "rec", "v", vmax, "a", amax, "t", dt), "pathBufferEval");
        for (long end = System.nanoTime() + (long) (Math.max(20, Math.min(120, 10 + q.size() * .008)) * 1e9); ; nap(50)) {
            if (!go.on()) throw new IOException("stopped"); Object ok = null; try { ok = call(b + "Valid", LONG, "name", "rec"); } catch (Refused ignored) { } if (Boolean.TRUE.equals(ok)) return; if (System.nanoTime() > end) throw new IOException("the controller did not take the path in time");
        }
    }
    void play() throws IOException { tried("startMove"); must(m("movePathBuffer", "name", "rec"), "movePathBuffer"); }
    static void nap(int ms) { try { Thread.sleep(ms); } catch (InterruptedException e) { Thread.currentThread().interrupt(); } }

    // ------------------------------------------------------------------ a path as the buffer takes it (RobotArcs.BufferPoints, JointSpline.cs)
    static final class Points { double dt; List<double[]> q = new ArrayList<double[]>(); }
    static Points points(double[] t, double[][] q) throws IOException {
        List<double[]> kq = new ArrayList<double[]>(); List<Double> kt = new ArrayList<Double>(); if (q.length < 2 || q.length != t.length) throw new IOException("the path is empty"); kq.add(q[0]); kt.add(t[0]);
        for (int i = 1; i < q.length; i++) { int e = kq.size() - 1; if (far(q[i], kq.get(e)) < 1e-4 && t[i] - kt.get(e) < 1e-3) { kt.set(e, t[i]); continue; } kq.add(q[i]); kt.add(t[i]); }
        int n = kq.size(); if (n < 2) throw new IOException("the path is empty"); double[] x = new double[n]; double[][] y = kq.toArray(new double[0][]); for (int i = 0; i < n; i++) x[i] = kt.get(i);
        Points p = new Points(); p.dt = .01; double end = Math.max(x[n - 1] - x[0], p.dt); int c = Math.max(2, (int) Math.rint(end / p.dt) + 1); if (c > 4000) { p.dt = end / 3999; c = 4000; }
        double[][] m = n < 3 ? null : new double[n][6]; boolean[] still = new boolean[n];   // still[j]: nothing moves from j to j + 1
        if (m != null) for (int a = 0; a < n - 1; ) { if (far(y[a], y[a + 1]) < 1e-6) { still[a++] = true; continue; } int b = a + 1; while (b < n - 1 && far(y[b], y[b + 1]) >= 1e-6) b++; for (int k = 0; k < 6; k++) slopes(x, y, a, b, k, m); a = b; }   // two stretches never share a point: there is a hold between them
        for (int i = 0, j = 0; i < c; i++) {
            double at = x[0] + Math.min(i * p.dt, end); while (j + 1 < n && x[j + 1] < at) j++; if (j + 1 >= n) { p.q.add(y[n - 1].clone()); continue; } double h = x[j + 1] - x[j]; if (h < 1e-9 || still[j]) { p.q.add(y[j].clone()); continue; }
            double u = Math.max(0, Math.min(1, (at - x[j]) / h)), u2 = u * u, u3 = u2 * u; double[] r = new double[6];
            for (int k = 0; k < 6; k++) r[k] = m == null ? y[j][k] + (y[j + 1][k] - y[j][k]) * u : y[j][k] * (2 * u3 - 3 * u2 + 1) + m[j][k] * h * (u3 - 2 * u2 + u) + y[j + 1][k] * (-2 * u3 + 3 * u2) + m[j + 1][k] * h * (u3 - u2);
            p.q.add(r);
        }
        return p;
    }
    /** Fritsch-Carlson slopes of one joint from point a to point b: no overshoot; an end much slower than what is next to it rests. */
    private static void slopes(double[] x, double[][] y, int a, int b, int k, double[][] m) {
        int n = b - a; double[] h = new double[n], d = new double[n]; for (int i = 0; i < n; i++) { h[i] = Math.max(1e-12, x[a + i + 1] - x[a + i]); d[i] = (y[a + i + 1][k] - y[a + i][k]) / h[i]; }
        if (n == 1) { m[a][k] = m[b][k] = d[0]; return; }
        for (int i = 1; i < n; i++) { double v = 2 * h[i] + h[i - 1], w = h[i] + 2 * h[i - 1]; m[a + i][k] = d[i - 1] * d[i] <= 0 ? 0 : (v + w) / (v / d[i - 1] + w / d[i]); }
        m[a][k] = end(h[0], h[1], d[0], d[1]); m[b][k] = end(h[n - 1], h[n - 2], d[n - 1], d[n - 2]);
    }
    private static double end(double h0, double h1, double d0, double d1) { double e = ((2 * h0 + h1) * d0 - h0 * d1) / (h0 + h1); if (e * d0 <= 0) return 0; if (d0 * d1 <= 0 && Math.abs(e) > Math.abs(3 * d0)) e = 3 * d0; return Math.abs(e) < .5 * Math.abs(d0) ? 0 : e; }
    static double far(double[] a, double[] b) { double d = 0; for (int i = 0; i < 6; i++) d = Math.max(d, Math.abs(a[i] - b[i])); return d; }
}
