package arcs.simulator.phone;

import android.content.Context;
import android.net.ConnectivityManager;
import android.net.LinkAddress;
import android.net.LinkProperties;
import android.net.Network;
import android.net.NetworkCapabilities;

import java.io.IOException;
import java.net.Inet4Address;
import java.net.Socket;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;

/** The networks to the arm for the mode without the PC: the cable (a USB-C to Ethernet adapter) first, the Wi-Fi as the backup. Android sends
    everything over the one with internet unless a socket is made for another, so each socket is made for the network its address belongs to. */
final class Cable implements Arm.Dial {
    static final class Way { Network net; boolean cable; String ip; int bits; }
    interface Found { void arm(String ip, boolean cable); }
    private final ConnectivityManager cm;
    Cable(Context c) { cm = (ConnectivityManager) c.getSystemService(Context.CONNECTIVITY_SERVICE); }

    List<Way> ways() {
        List<Way> l = new ArrayList<Way>();
        for (int pass = 0; pass < 2; pass++) for (Network n : cm.getAllNetworks()) try {
            NetworkCapabilities c = cm.getNetworkCapabilities(n); LinkProperties p = cm.getLinkProperties(n); if (c == null || p == null || c.hasTransport(NetworkCapabilities.TRANSPORT_VPN) || !c.hasTransport(pass == 0 ? NetworkCapabilities.TRANSPORT_ETHERNET : NetworkCapabilities.TRANSPORT_WIFI)) continue;
            for (LinkAddress a : p.getLinkAddresses()) if (a.getAddress() instanceof Inet4Address) { Way w = new Way(); w.net = n; w.cable = pass == 0; w.ip = a.getAddress().getHostAddress(); w.bits = a.getPrefixLength(); l.add(w); }
        } catch (RuntimeException ignored) { }   // it went away meanwhile
        return l;
    }
    static int number(String ip) { int v = 0; for (String x : ip.split("\\.")) v = v << 8 | Integer.parseInt(x) & 255; return v; }
    static boolean same(String a, String b, int bits) { int m = bits <= 0 ? 0 : -1 << 32 - bits; return (number(a) & m) == (number(b) & m); }

    @Override public Socket socket(String ip) throws IOException {
        List<Way> l = ways(); for (Way w : l) if (same(ip, w.ip, w.bits)) return w.net.getSocketFactory().createSocket();
        return l.isEmpty() ? new Socket() : l.get(0).net.getSocketFactory().createSocket();   // behind a router
    }

    /** Knocks at every address near the phone's own, on the cable and then on the Wi-Fi. */
    void find(String first, final Found f) {
        Set<String> done = new HashSet<String>();
        for (final Way w : ways()) {
            final Arm.Dial d = new Arm.Dial() { @Override public Socket socket(String ip) throws IOException { return w.net.getSocketFactory().createSocket(); } };
            ExecutorService many = Executors.newFixedThreadPool(48); int own = number(w.ip), base = own & 0xffffff00; List<String> l = new ArrayList<String>(); if (first != null && same(first, w.ip, w.bits)) l.add(first);
            for (int i = 1; i < 255; i++) { int v = base + i; String ip = (v >>> 24) + "." + (v >> 16 & 255) + "." + (v >> 8 & 255) + "." + i; if (v != own && same(ip, w.ip, w.bits) && !ip.equals(first)) l.add(ip); }
            for (final String ip : l) if (done.add((w.cable ? "c" : "w") + ip)) many.execute(new Runnable() { @Override public void run() { if (Arm.answers(d, ip, Arm.PORT, 700)) f.arm(ip, w.cable); } });
            many.shutdown(); try { many.awaitTermination(9, TimeUnit.SECONDS); } catch (InterruptedException e) { many.shutdownNow(); return; }
        }
    }
}
