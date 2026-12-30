package arcs.simulator.phone;

import android.app.Activity;
import android.content.Intent;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.graphics.RectF;
import android.graphics.drawable.GradientDrawable;
import android.hardware.Camera;
import android.os.Bundle;
import android.view.Gravity;
import android.view.SurfaceHolder;
import android.view.SurfaceView;
import android.view.View;
import android.view.WindowManager;
import android.widget.FrameLayout;
import android.widget.TextView;

import com.google.zxing.BinaryBitmap;
import com.google.zxing.PlanarYUVLuminanceSource;
import com.google.zxing.common.HybridBinarizer;
import com.google.zxing.qrcode.QRCodeReader;

import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/** The camera, looking for the QR code of "Connect a phone" on the PC. */
@SuppressWarnings("deprecation")   // the old camera interface works on every phone and needs no library
public final class Scan extends Activity implements SurfaceHolder.Callback, Camera.PreviewCallback {
    private static final Pattern CODE = Pattern.compile("https://[0-9]{1,3}(?:\\.[0-9]{1,3}){3}:[0-9]{1,5}/#k=([A-Za-z0-9_-]{20,64})&c=([A-Za-z0-9_-]{43})");
    private Camera cam;
    private SurfaceView view;
    private TextView hint;
    private boolean zh, there, done;
    private volatile boolean busy;
    private int w, h;
    private ExecutorService work;

    /** Key and fingerprint in the code's address, or null when it isn't one of ours. */
    static String[] parts(String url) { Matcher m = CODE.matcher(url == null ? "" : url); return m.matches() ? new String[]{m.group(1), m.group(2)} : null; }

    private int dp(float v) { return Math.round(v * getResources().getDisplayMetrics().density); }

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b); zh = getIntent().getBooleanExtra("zh", false); getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        FrameLayout root = new FrameLayout(this); root.setBackgroundColor(0xff000000);
        view = new SurfaceView(this); view.getHolder().addCallback(this); root.addView(view, new FrameLayout.LayoutParams(-1, -1, Gravity.CENTER));
        root.addView(new Frame(), -1, -1);
        hint = text(zh ? "对准电脑上的二维码" : "Point at the QR code on the PC"); FrameLayout.LayoutParams a = new FrameLayout.LayoutParams(-2, -2, Gravity.TOP | Gravity.CENTER_HORIZONTAL); a.topMargin = dp(70); root.addView(hint, a);
        TextView no = text(zh ? "取消" : "Cancel"); GradientDrawable g = new GradientDrawable(); g.setColor(0xff202020); g.setCornerRadius(dp(12)); g.setStroke(dp(2), 0xff3F8CFF); no.setBackground(g); no.setMinHeight(dp(56));
        no.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { finish(); } });
        FrameLayout.LayoutParams c = new FrameLayout.LayoutParams(-1, -2, Gravity.BOTTOM); c.setMargins(dp(20), 0, dp(20), dp(40)); root.addView(no, c);
        setContentView(root);
    }
    private TextView text(String s) { TextView t = new TextView(this); t.setText(s); t.setTextColor(0xffffffff); t.setTextSize(17); t.setGravity(Gravity.CENTER); t.setPadding(dp(16), dp(8), dp(16), dp(8)); t.setBackgroundColor(0xb0161616); return t; }

    private final class Frame extends View {
        private final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG);
        Frame() { super(Scan.this); }
        @Override protected void onDraw(Canvas c) { float s = getWidth() * .7f, x = (getWidth() - s) / 2, y = (getHeight() - s) / 2; p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(dp(3)); p.setColor(0xff3F8CFF); c.drawRoundRect(new RectF(x, y, x + s, y + s), dp(14), dp(14), p); }
    }

    @Override protected void onResume() { super.onResume(); work = Executors.newSingleThreadExecutor(); if (there) open(); }
    @Override protected void onPause() { close(); work.shutdown(); super.onPause(); }
    @Override public void surfaceCreated(SurfaceHolder s) { there = true; if (work != null && !work.isShutdown()) open(); }
    @Override public void surfaceChanged(SurfaceHolder s, int f, int a, int b) { }
    @Override public void surfaceDestroyed(SurfaceHolder s) { there = false; close(); }

    private void open() {
        if (cam != null || done) return;
        try {
            int id = 0; Camera.CameraInfo i = new Camera.CameraInfo(); for (int n = 0; n < Camera.getNumberOfCameras(); n++) { Camera.getCameraInfo(n, i); if (i.facing == Camera.CameraInfo.CAMERA_FACING_BACK) { id = n; break; } }
            Camera.getCameraInfo(id, i); cam = Camera.open(id); Camera.Parameters p = cam.getParameters(); Camera.Size best = null;
            for (Camera.Size s : p.getSupportedPreviewSizes()) if (s.width <= 1920 && s.height <= 1080 && (best == null || s.width * s.height > best.width * best.height)) best = s;
            if (best != null) p.setPreviewSize(best.width, best.height); if (p.getSupportedFocusModes().contains(Camera.Parameters.FOCUS_MODE_CONTINUOUS_PICTURE)) p.setFocusMode(Camera.Parameters.FOCUS_MODE_CONTINUOUS_PICTURE);
            cam.setParameters(p); w = cam.getParameters().getPreviewSize().width; h = cam.getParameters().getPreviewSize().height;
            int turn = (i.facing == Camera.CameraInfo.CAMERA_FACING_FRONT ? 360 - i.orientation : i.orientation - getWindowManager().getDefaultDisplay().getRotation() * 90 + 360) % 360; cam.setDisplayOrientation(turn);
            View root = (View) view.getParent(); float pw = turn % 180 == 0 ? w : h, ph = turn % 180 == 0 ? h : w, k = Math.max(root.getWidth() / pw, root.getHeight() / ph); FrameLayout.LayoutParams l = (FrameLayout.LayoutParams) view.getLayoutParams();
            if (k > 0) { l.width = Math.round(pw * k); l.height = Math.round(ph * k); view.setLayoutParams(l); }   // fills the screen, cut at the sides
            cam.setPreviewDisplay(view.getHolder()); cam.addCallbackBuffer(new byte[w * h * 3 / 2]); cam.setPreviewCallbackWithBuffer(this); cam.startPreview();
        } catch (Exception e) { close(); done = true; setResult(RESULT_CANCELED, new Intent().putExtra("error", "The camera can't be opened")); finish(); }
    }
    private void close() { if (cam == null) return; cam.setPreviewCallbackWithBuffer(null); cam.stopPreview(); cam.release(); cam = null; }

    @Override public void onPreviewFrame(final byte[] y, final Camera c) {
        if (y == null || busy || done || work.isShutdown()) return; busy = true; final int pw = w, ph = h;
        work.execute(new Runnable() { @Override public void run() {
            String s = null; try { s = new QRCodeReader().decode(new BinaryBitmap(new HybridBinarizer(new PlanarYUVLuminanceSource(y, pw, ph, 0, 0, pw, ph, false)))).getText(); } catch (Exception ignored) { }
            final String got = s; runOnUiThread(new Runnable() { @Override public void run() {
                busy = false; if (cam != c || done) return;
                if (parts(got) != null) { done = true; setResult(RESULT_OK, new Intent().putExtra("url", got)); finish(); return; }
                if (got != null) hint.setText(zh ? "这不是 ARCS 的二维码" : "Not the PC program's code");
                c.addCallbackBuffer(y);
            } });
        } });
    }
}
