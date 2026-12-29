package arcs.simulator.phone;

import android.util.Base64;

import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.net.InterfaceAddress;
import java.net.NetworkInterface;
import java.net.Proxy;
import java.net.SocketTimeoutException;
import java.net.URL;
import java.security.MessageDigest;
import java.security.cert.CertificateException;
import java.security.cert.X509Certificate;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

import javax.net.ssl.HostnameVerifier;
import javax.net.ssl.HttpsURLConnection;
import javax.net.ssl.SSLContext;
import javax.net.ssl.SSLSession;
import javax.net.ssl.TrustManager;
import javax.net.ssl.X509TrustManager;

/** Talks to the PC before its page is open: finds it on the Wi-Fi and asks to be let in. The PC makes its own certificate, so what counts is
    not who signed it but whether it is the very one whose fingerprint came with the QR code or was seen when the PC was allowed. */
final class Net {
    static final int FIND = 5444;                                     // PhoneLink.cs
    static final byte[] CALL = "ARCS phone app, is there a PC?".getBytes();

    static final class Reply { int status; String body = ""; }

    interface Found { void pc(JSONObject o); }

    static String print(byte[] der) {
        try { return Base64.encodeToString(MessageDigest.getInstance("SHA-256").digest(der), Base64.URL_SAFE | Base64.NO_PADDING | Base64.NO_WRAP); }
        catch (Exception e) { return ""; }
    }

    static boolean isPrint(String s) { return s != null && s.matches("[A-Za-z0-9_-]{43}"); }

    /** One call to the PC with this fingerprint; anyone else at that address gets nothing. */
    static Reply call(String ip, int port, final String cert, String path, String body) throws IOException {
        HttpsURLConnection c = (HttpsURLConnection) new URL("https://" + ip + ":" + port + path).openConnection(Proxy.NO_PROXY);
        try {
            SSLContext tls = SSLContext.getInstance("TLS");
            tls.init(null, new TrustManager[]{new X509TrustManager() {
                @Override public void checkClientTrusted(X509Certificate[] a, String b) throws CertificateException { throw new CertificateException(); }
                @Override public void checkServerTrusted(X509Certificate[] a, String b) throws CertificateException {
                    if (a == null || a.length == 0 || !isPrint(cert) || !cert.equals(print(a[0].getEncoded()))) throw new CertificateException("another PC");
                }
                @Override public X509Certificate[] getAcceptedIssuers() { return new X509Certificate[0]; }
            }}, null);
            c.setSSLSocketFactory(tls.getSocketFactory());
        } catch (java.security.GeneralSecurityException e) { throw new IOException(e); }
        c.setHostnameVerifier(new HostnameVerifier() { @Override public boolean verify(String h, SSLSession s) { return true; } });   // the fingerprint says more than a name
        c.setConnectTimeout(3000); c.setReadTimeout(4000); c.setUseCaches(false);
        try {
            if (body != null) { c.setDoOutput(true); c.setRequestProperty("Content-Type", "application/json"); c.getOutputStream().write(body.getBytes("UTF-8")); }
            Reply r = new Reply(); r.status = c.getResponseCode(); InputStream in = r.status < 400 ? c.getInputStream() : c.getErrorStream();
            if (in != null) { ByteArrayOutputStream o = new ByteArrayOutputStream(); byte[] b = new byte[4096]; for (int n; (n = in.read(b)) > 0 && o.size() < 65536; ) o.write(b, 0, n); r.body = o.toString("UTF-8"); }
            return r;
        } finally { c.disconnect(); }
    }

    private static List<InetAddress> everyone() {
        Set<InetAddress> l = new HashSet<InetAddress>();
        try {
            for (NetworkInterface n : Collections.list(NetworkInterface.getNetworkInterfaces())) {
                if (!n.isUp() || n.isLoopback()) continue;
                for (InterfaceAddress a : n.getInterfaceAddresses()) if (a.getBroadcast() != null) l.add(a.getBroadcast());
            }
        } catch (Exception ignored) { }
        try { l.add(InetAddress.getByName("255.255.255.255")); } catch (Exception ignored) { }
        return new ArrayList<InetAddress>(l);
    }

    /** Calls out once and hears the answers for a while. `to` null = everyone on the Wi-Fi. */
    static void find(InetAddress to, int ms, Found f) {
        DatagramSocket s = null;
        try {
            s = new DatagramSocket(); s.setBroadcast(true); s.setSoTimeout(150);
            for (InetAddress a : to != null ? Collections.singletonList(to) : everyone()) try { s.send(new DatagramPacket(CALL, CALL.length, a, FIND)); } catch (IOException ignored) { }
            byte[] b = new byte[1500];
            for (long end = System.nanoTime() + ms * 1000000L; System.nanoTime() < end; ) {
                DatagramPacket p = new DatagramPacket(b, b.length);
                try { s.receive(p); } catch (SocketTimeoutException e) { continue; }
                try {
                    JSONObject o = new JSONObject(new String(b, 0, p.getLength(), "UTF-8")); int port = o.optInt("port");
                    if (o.optInt("arcs") != 1 || port < 1 || port > 65535 || !isPrint(o.optString("cert"))) continue;
                    String n = o.optString("name").trim(), ip = p.getAddress().getHostAddress();
                    f.pc(new JSONObject().put("name", n.isEmpty() ? ip : n.length() > 40 ? n.substring(0, 40) : n).put("ip", ip).put("port", port).put("cert", o.optString("cert")).put("busy", o.optBoolean("busy")));
                } catch (Exception ignored) { }   // not a PC of ours
            }
        } catch (IOException ignored) { } finally { if (s != null) s.close(); }
    }

    private Net() { }
}
