package arcs.simulator.phone;

import android.Manifest;
import android.app.Activity;
import android.content.Intent;
import android.content.SharedPreferences;
import android.content.pm.ActivityInfo;
import android.content.pm.PackageManager;
import android.graphics.Rect;
import android.net.Uri;
import android.net.http.SslCertificate;
import android.net.http.SslError;
import android.os.Build;
import android.os.Bundle;
import android.provider.Settings;
import android.view.View;
import android.view.WindowInsets;
import android.view.WindowManager;
import android.webkit.JavascriptInterface;
import android.webkit.PermissionRequest;
import android.webkit.SslErrorHandler;
import android.webkit.ValueCallback;
import android.webkit.WebChromeClient;
import android.webkit.WebResourceError;
import android.webkit.WebResourceRequest;
import android.webkit.WebResourceResponse;
import android.webkit.WebSettings;
import android.webkit.WebView;
import android.webkit.WebViewClient;
import android.widget.FrameLayout;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.net.InetAddress;
import java.util.Collections;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/** The app is a frame for three pages: its own start page (assets/start.html: loading, PCs on this Wi-Fi, QR code) and the PC's (/app, which is
    backend/wwwroot/app.html there, so the pages always fit the PC's program), and the same page from inside the app for the mode without the PC, which Solo.java answers. It finds the PC, remembers it, lets only its certificate through
    and gives the page the microphone. */
public final class Main extends Activity {
    private static final int CAMERA = 1, MICROPHONE = 2, SCAN = 3;
    private WebView web;
    private SharedPreferences store;
    private final ExecutorService work = Executors.newCachedThreadPool();
    private volatile JSONObject pc;                                   // whose page is open; null on the start page
    private volatile Solo solo;                                       // the arm, while the page without the PC is open
    private static final String HERE = "https://appassets.androidplatform.net/";   // this app's own pages, as an address that counts as safe (gyro)
    private Cable cable;
    private volatile boolean shown, searching, knocking;
    private volatile int asking;
    private String note = "";                                         // why the start page is back
    private boolean auto = true;                                      // the start page goes on to the last PC by itself
    private PermissionRequest mic;

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        store = getSharedPreferences("pcs", MODE_PRIVATE); cable = new Cable(this);
        final FrameLayout root = new FrameLayout(this); web = new WebView(this); web.setBackgroundColor(0xff161616); web.setOverScrollMode(View.OVER_SCROLL_NEVER);
        root.addView(web, -1, -1); setContentView(root);
        root.setOnApplyWindowInsetsListener(new View.OnApplyWindowInsetsListener() {   // full screen: the keyboard pushes the page up only this way
            @Override public WindowInsets onApplyWindowInsets(View v, WindowInsets i) { v.setPadding(i.getSystemWindowInsetLeft(), i.getSystemWindowInsetTop(), i.getSystemWindowInsetRight(), i.getSystemWindowInsetBottom()); return i; }
        });
        web.addOnLayoutChangeListener(new View.OnLayoutChangeListener() {   // a swipe from the edge turns the page, it isn't Android's "back"
            @Override public void onLayoutChange(View v, int l, int t, int r, int bo, int a, int c, int d, int e) {
                if (Build.VERSION.SDK_INT >= 29) try { View.class.getMethod("setSystemGestureExclusionRects", java.util.List.class).invoke(v, Collections.singletonList(new Rect(0, 0, r - l, bo - t))); } catch (Exception ignored) { }
            }
        });
        WebSettings s = web.getSettings(); s.setJavaScriptEnabled(true); s.setDomStorageEnabled(true); s.setMediaPlaybackRequiresUserGesture(false); s.setTextZoom(100); s.setSupportZoom(false);
        s.setAllowFileAccess(false); s.setAllowContentAccess(false); s.setGeolocationEnabled(false); s.setCacheMode(WebSettings.LOAD_NO_CACHE);
        web.addJavascriptInterface(new Shell(), "ArcsShell"); web.setWebViewClient(new Pages()); web.setWebChromeClient(new Chrome());
        if ((getApplicationInfo().flags & 2) != 0) WebView.setWebContentsDebuggingEnabled(true);   // debuggable builds only
        full(); start("", true);
    }

    @SuppressWarnings("deprecation") private void full() {
        getWindow().getDecorView().setSystemUiVisibility(View.SYSTEM_UI_FLAG_IMMERSIVE_STICKY | View.SYSTEM_UI_FLAG_FULLSCREEN | View.SYSTEM_UI_FLAG_HIDE_NAVIGATION | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION);
    }
    @Override public void onWindowFocusChanged(boolean on) { super.onWindowFocusChanged(on); if (on) full(); }
    @Override protected void onResume() { super.onResume(); shown = true; web.onResume(); search(); }
    @Override protected void onPause() { shown = false; Solo s = solo; if (s != null) s.hidden(); web.onPause(); super.onPause(); }   // the page hears that it is hidden: it lets go of the arm
    @Override protected void onDestroy() { shown = false; drop(); work.shutdownNow(); web.destroy(); super.onDestroy(); }

    @Override public void onBackPressed() {
        web.evaluateJavascript("!!(window.arcsBack&&arcsBack())", new ValueCallback<String>() { @Override public void onReceiveValue(String v) { if (!"true".equals(v)) moveTaskToBack(true); } });
    }

    private boolean open() { return pc != null || solo != null; }
    private void drop() { Solo s = solo; solo = null; if (s != null) s.close(); }
    private void start(String why, boolean go) { pc = null; drop(); setRequestedOrientation(ActivityInfo.SCREEN_ORIENTATION_PORTRAIT); note = why; auto = go; mic = null; awake(false); web.loadUrl("file:///android_asset/start.html"); search(); }
    private void awake(boolean on) { if (on) getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON); else getWindow().clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON); }
    private void js(final String f, final Object a) { runOnUiThread(new Runnable() { @Override public void run() { if (!open() && !isDestroyed()) web.evaluateJavascript("window." + f + "&&" + f + "(" + a + ")", null); } }); }

    // ------------------------------------------------------------------ the PCs that let this phone in: {fingerprint: {name, ip, port, cert, key}}
    private synchronized JSONObject known() { try { return new JSONObject(store.getString("pcs", "{}")); } catch (Exception e) { return new JSONObject(); } }
    private synchronized void keep(JSONObject o) { try { store.edit().putString("pcs", known().put(o.getString("cert"), o).toString()).putString("last", o.getString("cert")).apply(); } catch (Exception ignored) { } }
    private synchronized void forget(String cert) { JSONObject k = known(); k.remove(cert); store.edit().putString("pcs", k.toString()).apply(); }

    private void open(final JSONObject o) {
        runOnUiThread(new Runnable() { @Override public void run() { if (isDestroyed() || solo != null) return; asking++; keep(o); pc = o; note = ""; web.loadUrl("https://" + o.optString("ip") + ":" + o.optInt("port") + "/app#k=" + o.optString("key")); } });
    }

    /** While the start page is up: calls out for PCs every second. */
    private void search() {
        if (searching || open()) return; searching = true;
        work.execute(new Runnable() { @Override public void run() {
            try { while (shown && !open()) Net.find(null, 1000, new Net.Found() { @Override public void pc(JSONObject o) { js("found", o); } }); } finally { searching = false; }
            if (shown && !open()) runOnUiThread(new Runnable() { @Override public void run() { search(); } });
        } });
    }

    /** What the pages can ask of the app. The start page's calls do nothing while the PC's page is open, and the other way round. */
    private final class Shell {
        // both
        @JavascriptInterface public void lang(String l) { if (l != null && l.matches("[A-Za-z-]{2,8}")) store.edit().putString("lang", l).apply(); }
        @JavascriptInterface public String name() { String n = null; try { n = Settings.Global.getString(getContentResolver(), "device_name"); } catch (Exception ignored) { } return n == null || n.trim().isEmpty() ? Build.MODEL : n.trim(); }
        @JavascriptInterface public String version() { try { return getPackageManager().getPackageInfo(getPackageName(), 0).versionName; } catch (Exception e) { return ""; } }

        // the PC's page
        @JavascriptInterface public String pc() { JSONObject o = pc; return o == null ? "" : o.optString("name"); }
        @JavascriptInterface public void ready(final boolean on) { runOnUiThread(new Runnable() { @Override public void run() { awake(on && Main.this.open()); } }); }
        /** How the window follows the phone: "up" always upright, "free" as it is held (Android's own rotation lock doesn't count), "stay" as it is now. */
        @JavascriptInterface public void turn(final String how) {
            final int o = "free".equals(how) ? ActivityInfo.SCREEN_ORIENTATION_SENSOR : "stay".equals(how) ? ActivityInfo.SCREEN_ORIENTATION_LOCKED : ActivityInfo.SCREEN_ORIENTATION_PORTRAIT;
            runOnUiThread(new Runnable() { @Override public void run() { if (Main.this.open()) setRequestedOrientation(o); } });
        }
        @JavascriptInterface public void leave() { back("", false); }
        @JavascriptInterface public void unpaired() { JSONObject o = pc; if (o != null) forget(o.optString("cert")); back("The PC has a new key: connect again", false); }
        private void back(final String why, final boolean go) { runOnUiThread(new Runnable() { @Override public void run() { if (Main.this.open()) start(why, go); } }); }

        // the PC's page, for the time without the PC
        private File solos() { return new File(getFilesDir(), "solo"); }
        @JavascriptInterface public String kept() { return Solo.kept(solos()); }
        @JavascriptInterface public boolean keepPath(String json) { return pc != null && Solo.keepPath(solos(), json); }
        @JavascriptInterface public boolean keepInfo(String json) { return pc != null && Solo.keepInfo(solos(), json); }

        // the page without the PC
        @JavascriptInterface public String solo(String path, String body) { Solo s = solo; return s == null ? "{\"ok\":false,\"up\":false}" : s.call(path, body); }
        @JavascriptInterface public String soloArm() { Solo s = solo; return s == null ? "" : s.ip; }
        @JavascriptInterface public String tongue() { return store.getString("lang", Locale.getDefault().getLanguage().equals("zh") ? "zh-CN" : "en"); }

        // the start page: the arm
        @JavascriptInterface public String arms() {
            JSONObject o = new JSONObject(), i = Solo.read(new File(solos(), "info.json"));
            try {
                o.put("paths", new JSONObject(kept()).length()).put("ip", store.getString("arm", i == null ? "" : i.optString("ip"))).put("cable", "").put("wifi", "");
                for (Cable.Way w : cable.ways()) if (o.optString(w.cable ? "cable" : "wifi").isEmpty()) o.put(w.cable ? "cable" : "wifi", w.ip);
            } catch (Exception ignored) { }
            return o.toString();
        }
        @JavascriptInterface public void knock(final String first) {
            if (knocking || Main.this.open()) return; knocking = true;
            work.execute(new Runnable() { @Override public void run() { try { cable.find(ip(first) ? first : null, new Cable.Found() { @Override public void arm(String ip, boolean c) { try { js("arm", new JSONObject().put("ip", ip).put("cable", c)); } catch (Exception ignored) { } } }); } finally { knocking = false; js("knocked", null); } } });
        }
        @JavascriptInterface public void openArm(final String ip) {
            if (Main.this.open() || !ip(ip)) return; final int me = ++asking;
            work.execute(new Runnable() { @Override public void run() {
                final Solo s = new Solo(cable, solos(), ip, Arm.PORT); solos().mkdirs(); final String no = s.open();
                runOnUiThread(new Runnable() { @Override public void run() {
                    if (no != null) { if (me == asking) js("refused", JSONObject.quote(no)); return; }
                    if (me != asking || Main.this.open() || isDestroyed()) { s.close(); return; }
                    store.edit().putString("arm", ip).apply(); note = ""; solo = s; web.loadUrl(HERE + "solo.html");
                } });
            } });
        }
        @JavascriptInterface public void networks() { runOnUiThread(new Runnable() { @Override public void run() { try { startActivity(new Intent(Settings.ACTION_WIRELESS_SETTINGS)); } catch (Exception ignored) { } } }); }

        // the start page
        @JavascriptInterface public String state() {
            JSONObject o = new JSONObject();
            try {
                JSONArray l = new JSONArray(); JSONObject k = known(); for (java.util.Iterator<String> i = k.keys(); i.hasNext(); ) { JSONObject p = new JSONObject(k.getJSONObject(i.next()).toString()); p.remove("key"); l.put(p); }
                o.put("lang", store.getString("lang", Locale.getDefault().getLanguage().equals("zh") ? "zh-CN" : "en")).put("pcs", l).put("last", store.getString("last", "")).put("note", note).put("auto", auto);
            } catch (Exception ignored) { }
            return o.toString();
        }
        /** A PC that let this phone in before: straight on. `ip` and `port` are where it was found now. */
        @JavascriptInterface public void open(String cert, String ip, int port) {
            JSONObject o = known().optJSONObject(cert); if (Main.this.open() || o == null || !ip(ip) || port < 1 || port > 65535) return;
            try { Main.this.open(o.put("ip", ip).put("port", port)); } catch (Exception ignored) { }
        }
        /** Is a remembered PC still where it was? For a Wi-Fi that lets no call to everyone through. */
        @JavascriptInterface public void probe(final String cert) {
            final JSONObject o = known().optJSONObject(cert); if (Main.this.open() || o == null) return;
            work.execute(new Runnable() { @Override public void run() { boolean ok = false; try { ok = Net.call(o.optString("ip"), o.optInt("port"), cert, "/app", null).status == 200; } catch (Exception ignored) { } js("probed", ok); } });
        }
        /** Asks a PC to let this phone in: the PC shows a question with the number that `code` gets. */
        @JavascriptInterface public void ask(final String cert, final String ip, final int port, final String name) {
            if (Main.this.open() || !Net.isPrint(cert) || !ip(ip)) return; final int me = ++asking;
            work.execute(new Runnable() { @Override public void run() {
                try {
                    JSONObject r = new JSONObject(Net.call(ip, port, cert, "/api/phone/ask", new JSONObject().put("name", name()).toString()).body);
                    if (!r.optBoolean("ok")) { if (me == asking) js("refused", JSONObject.quote(r.optString("error"))); return; }
                    js("code", JSONObject.quote(r.optString("code"))); String at = "/api/phone/ask?token=" + Uri.encode(r.getString("token")); int lost = 0;
                    while (me == asking && !Main.this.open() && !isDestroyed()) {
                        Thread.sleep(700);
                        JSONObject a; try { a = new JSONObject(Net.call(ip, port, cert, at, null).body); lost = 0; } catch (java.io.IOException e) { if (++lost > 4) throw e; continue; }
                        String w = a.optString("state"); if (me != asking) return;
                        if (w.equals("yes")) { Main.this.open(new JSONObject().put("name", name).put("ip", ip).put("port", port).put("cert", cert).put("key", a.getString("key"))); return; }
                        if (!w.equals("wait")) { js("refused", JSONObject.quote("The PC said no")); return; }
                    }
                } catch (InterruptedException ignored) { } catch (Exception e) { if (me == asking) js("refused", JSONObject.quote("The PC did not answer")); }
            } });
        }
        @JavascriptInterface public void stopAsking() { asking++; }
        @JavascriptInterface public void scan() { runOnUiThread(new Runnable() { @Override public void run() { if (!Main.this.open()) Main.this.scan(true); } }); }
        private boolean ip(String s) { return s != null && s.matches("[0-9]{1,3}(\\.[0-9]{1,3}){3}"); }
    }

    // ------------------------------------------------------------------ QR code
    private void scan(boolean ask) {
        if (checkSelfPermission(Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED) startActivityForResult(new Intent(this, Scan.class).putExtra("zh", state_lang().startsWith("zh")), SCAN);
        else if (ask) requestPermissions(new String[]{Manifest.permission.CAMERA}, CAMERA); else js("refused", JSONObject.quote("The camera is not allowed"));
    }
    private String state_lang() { return store.getString("lang", Locale.getDefault().getLanguage()); }

    @Override protected void onActivityResult(int code, int result, Intent d) {
        if (code != SCAN || d == null) return; if (d.getStringExtra("error") != null) { js("refused", JSONObject.quote(d.getStringExtra("error"))); return; }
        if (result != RESULT_OK) return; final Uri u = Uri.parse(d.getStringExtra("url")); final String[] kc = Scan.parts(d.getStringExtra("url")); if (kc == null) return;
        work.execute(new Runnable() { @Override public void run() {
            final String[] name = {u.getHost()};                       // the code has no name: the PC says it
            try { Net.find(InetAddress.getByName(u.getHost()), 600, new Net.Found() { @Override public void pc(JSONObject o) { if (o.optString("cert").equals(kc[1])) name[0] = o.optString("name"); } }); } catch (Exception ignored) { }
            try { open(new JSONObject().put("name", name[0]).put("ip", u.getHost()).put("port", u.getPort()).put("cert", kc[1]).put("key", kc[0])); } catch (Exception ignored) { }
        } });
    }

    @Override public void onRequestPermissionsResult(int code, String[] p, int[] r) {
        boolean ok = r.length > 0 && r[0] == PackageManager.PERMISSION_GRANTED;
        if (code == CAMERA) scan(false);
        if (code == MICROPHONE && mic != null) { if (ok && pc != null) mic.grant(new String[]{PermissionRequest.RESOURCE_AUDIO_CAPTURE}); else mic.deny(); mic = null; }
    }

    // ------------------------------------------------------------------ the web view
    private boolean ours(String url) { JSONObject o = pc; Uri u = url == null ? null : Uri.parse(url); return o != null && u != null && "https".equals(u.getScheme()) && o.optString("ip").equals(u.getHost()) && u.getPort() == o.optInt("port"); }

    private final class Pages extends WebViewClient {
        public boolean shouldOverrideUrlLoading(WebView v, WebResourceRequest r) { return !ours(r.getUrl().toString()) && !(solo != null && r.getUrl().toString().startsWith(HERE)); }   // nothing else opens in here (no @Override: Android 6's library, which build.sh may use, lacks it)

        /** This app's own files for the page without the PC; nothing of that address comes from the internet. */
        @Override public WebResourceResponse shouldInterceptRequest(WebView v, WebResourceRequest r) {
            String u = r.getUrl().toString(); if (!u.startsWith(HERE)) return null; String f = r.getUrl().getLastPathSegment();
            try { if (solo != null && ("solo.html".equals(f) || "sofia-sans-semi-condensed.woff2".equals(f))) return new WebResourceResponse(f.endsWith("html") ? "text/html" : "font/woff2", f.endsWith("html") ? "utf-8" : null, getAssets().open(f)); } catch (java.io.IOException ignored) { }
            return new WebResourceResponse("text/plain", "utf-8", 404, "Not found", null, new java.io.ByteArrayInputStream(new byte[0]));
        }
        @Override public void onReceivedSslError(WebView v, SslErrorHandler h, SslError e) {
            byte[] der = SslCertificate.saveState(e.getCertificate()).getByteArray("x509-certificate"); JSONObject o = pc;
            if (o != null && der != null && ours(e.getUrl()) && o.optString("cert").equals(Net.print(der))) { h.proceed(); return; }
            h.cancel(); if (o != null) lost("This is not the PC you connected to");
        }
        @Override public void onReceivedError(WebView v, WebResourceRequest r, WebResourceError e) { if (r.isForMainFrame() && ours(r.getUrl().toString())) lost("The PC did not answer"); }
        @Override public void onReceivedHttpError(WebView v, WebResourceRequest r, WebResourceResponse a) { if (r.isForMainFrame() && ours(r.getUrl().toString())) lost("The program on the PC is older than this app"); }
        private void lost(final String why) { final JSONObject was = pc; web.post(new Runnable() { @Override public void run() { if (pc != null && pc == was) start(why, false); } }); }
    }

    private final class Chrome extends WebChromeClient {
        @Override public void onPermissionRequest(final PermissionRequest r) {
            runOnUiThread(new Runnable() { @Override public void run() {
                boolean sound = false; for (String s : r.getResources()) sound |= PermissionRequest.RESOURCE_AUDIO_CAPTURE.equals(s);
                Uri u = r.getOrigin(); if (!sound || !ours(u.toString())) { r.deny(); return; }
                if (checkSelfPermission(Manifest.permission.RECORD_AUDIO) == PackageManager.PERMISSION_GRANTED) { r.grant(new String[]{PermissionRequest.RESOURCE_AUDIO_CAPTURE}); return; }
                if (mic != null) mic.deny(); mic = r; requestPermissions(new String[]{Manifest.permission.RECORD_AUDIO}, MICROPHONE);
            } });
        }
        @Override public void onPermissionRequestCanceled(PermissionRequest r) { if (mic == r) mic = null; }
    }
}
