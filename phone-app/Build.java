import java.io.*;
import java.nio.file.*;
import java.util.*;
import java.util.stream.*;
import java.util.zip.*;

/**
 * Makes ArcsPhone.apk from this folder: java Build.java. Needs a JDK (17 or newer) and the Android SDK's build tools and a platform:
 * ANDROID_HOME, else Android Studio's folder, else tools/sdk (build.bat puts them there), else Debian's /usr/lib/android-sdk.
 */
public class Build {
    static final boolean WIN = System.getProperty("os.name").startsWith("Windows");
    static final Path HERE = Path.of("").toAbsolutePath(), OUT = HERE.resolve("out"), TOOLS = HERE.resolve("tools");

    public static void main(String[] a) throws Exception {
        if (!Files.exists(HERE.resolve("AndroidManifest.xml"))) throw new Stop("run it in the phone-app folder");
        try { build(); } catch (Stop e) { System.err.println("\nFAILED: " + e.getMessage()); System.exit(1); }
    }
    static class Stop extends RuntimeException { Stop(String s) { super(s); } }

    static void build() throws Exception {
        Path sdk = sdk(), jar = newest(sdk.resolve("platforms")).resolve("android.jar"), bt = Files.isDirectory(sdk.resolve("build-tools")) ? newest(sdk.resolve("build-tools")) : null;
        System.out.println("SDK: " + sdk + "\nplatform: " + jar.getParent().getFileName() + (bt == null ? "" : ", build tools " + bt.getFileName()));
        // the PC program's number: 0.20.3 is 20003 for Android, which only installs a higher one over the app
        String version = Files.readString(HERE.resolveSibling("VERSION")).trim(); String[] n = version.split("\\.");
        String code = String.valueOf(Integer.parseInt(n[0]) * 1000000 + Integer.parseInt(n[1]) * 1000 + Integer.parseInt(n[2]));
        System.out.println("version " + version + " (" + code + ")");
        Path zxing = HERE.resolve("libs/zxing-core-3.5.3.jar");   // reads the QR code
        if (Files.exists(OUT)) try (Stream<Path> s = Files.walk(OUT)) { for (Path p : s.sorted(Comparator.reverseOrder()).toList()) Files.delete(p); }
        Path classes = Files.createDirectories(OUT.resolve("classes")), gen = Files.createDirectories(OUT.resolve("gen")), dex = Files.createDirectories(OUT.resolve("dex")), raw = OUT.resolve("raw.apk"), even = OUT.resolve("aligned.apk"), apk = OUT.resolve("ArcsPhone.apk");

        Path assets = Files.createDirectories(OUT.resolve("assets")); try (Stream<Path> s = Files.list(HERE.resolve("assets"))) { for (Path p : s.toList()) Files.copy(p, assets.resolve(p.getFileName())); }
        Files.writeString(assets.resolve("solo.html"), solo(version));
        run(List.of(tool(bt, "aapt"), "package", "-f", "-M", "AndroidManifest.xml", "-S", "res", "-A", assets.toString(), "-I", jar.toString(), "-J", gen.toString(), "-F", raw.toString(), "--target-sdk-version", "34", "--min-sdk-version", "26", "--version-name", version, "--version-code", code));
        List<String> javac = new ArrayList<>(List.of("-encoding", "UTF-8", "-source", "8", "-target", "8", "-Xlint:-options", "-nowarn", "-bootclasspath", jar.toString(), "-cp", zxing.toString(), "-d", classes.toString()));
        for (Path d : List.of(HERE.resolve("src"), gen)) try (Stream<Path> s = Files.walk(d)) { s.filter(p -> p.toString().endsWith(".java")).forEach(p -> javac.add(p.toString())); }
        if (javax.tools.ToolProvider.getSystemJavaCompiler() == null) throw new Stop("this is a Java without a compiler: a JDK is needed");
        if (javax.tools.ToolProvider.getSystemJavaCompiler().run(null, null, null, javac.toArray(new String[0])) != 0) throw new Stop("the Java code does not compile");
        Path own = OUT.resolve("app.jar"); zip(classes, own);
        String java = Path.of(System.getProperty("java.home"), "bin", WIN ? "java.exe" : "java").toString();
        if (bt != null && Files.exists(bt.resolve("lib/d8.jar"))) run(List.of(java, "-cp", bt.resolve("lib/d8.jar").toString(), "com.android.tools.r8.D8", "--release", "--min-api", "26", "--lib", jar.toString(), "--output", dex.toString(), own.toString(), zxing.toString()));
        else run(List.of(tool(bt, "dalvik-exchange"), "--dex", "--min-sdk-version=26", "--output=" + dex.resolve("classes.dex"), own.toString(), zxing.toString()));
        run(dex, List.of(tool(bt, "aapt"), "add", raw.toString(), "classes.dex"));
        run(List.of(tool(bt, "zipalign"), "-f", "-p", "4", raw.toString(), even.toString()));
        List<String> sign = new ArrayList<>(bt != null && Files.exists(bt.resolve("lib/apksigner.jar")) ? List.of(java, "-jar", bt.resolve("lib/apksigner.jar").toString()) : List.of(tool(bt, "apksigner")));
        sign.addAll(List.of("sign", "--ks", "arcs-phone.keystore", "--ks-pass", "pass:android", "--ks-key-alias", "arcs", "--key-pass", "pass:android", "--out", apk.toString(), even.toString())); run(sign);
        Files.copy(apk, HERE.resolve("ArcsPhone.apk"), StandardCopyOption.REPLACE_EXISTING);
        System.out.println("\nDone: " + HERE.resolve("ArcsPhone.apk") + " (" + Files.size(apk) / 1024 + " KB)");
    }

    /** The PC's page for the mode without the PC, put together as PhoneHost.Page does it there. */
    static String solo(String version) throws IOException {
        Path w = HERE.resolveSibling("backend").resolve("wwwroot"); String h = Files.readString(w.resolve("app.html"));
        for (String[] x : new String[][]{{"/*{{gyro}}*/", "gyro.js"}, {"/*{{css}}*/", "app.css"}, {"/*{{blocks}}*/", "app_blocks.js"}}) h = h.replace(x[0], Files.readString(w.resolve(x[1])));
        h = h.replace("data:font/woff2;base64,{{font}}", "sofia-sans-semi-condensed.woff2").replace("{{lang}}", "en").replace("{{version}}", version);
        return h.replace("\"{{dicts}}\"", "{\"zh-CN\":(" + Files.readString(w.resolve("i18n").resolve("zh-CN.json")).trim().replace("<", "\\u003C") + ").exact}");
    }

    static Path sdk() {
        String home = System.getenv("LOCALAPPDATA"); List<Path> l = new ArrayList<>();
        for (String v : new String[]{"ANDROID_HOME", "ANDROID_SDK_ROOT"}) if (System.getenv(v) != null && !System.getenv(v).isBlank()) l.add(Path.of(System.getenv(v)));
        if (home != null) l.add(Path.of(home, "Android", "Sdk"));
        l.add(TOOLS.resolve("sdk")); l.add(Path.of(System.getProperty("user.home"), "Android", "Sdk")); l.add(Path.of("/usr/lib/android-sdk"));
        for (Path p : l) if (full(p.resolve("platforms")) && (full(p.resolve("build-tools")) || !WIN)) return p;
        throw new Stop("no Android SDK with a platform and build tools found");
    }
    static boolean full(Path p) { try (Stream<Path> s = Files.list(p)) { return s.anyMatch(Files::isDirectory); } catch (IOException e) { return false; } }
    static Path newest(Path dir) throws IOException {
        try (Stream<Path> s = Files.list(dir)) { return s.filter(p -> Files.isDirectory(p) && (Files.exists(p.resolve("android.jar")) || !dir.endsWith("platforms"))).max(Comparator.comparing(Build::number)).orElseThrow(() -> new Stop("nothing in " + dir)); }
    }
    static double number(Path p) { var m = java.util.regex.Pattern.compile("(\\d+)(?:\\.(\\d+))?").matcher(p.getFileName().toString()); return m.find() ? Integer.parseInt(m.group(1)) + (m.group(2) == null ? 0 : Integer.parseInt(m.group(2)) / 100.0) : 0; }
    static String tool(Path bt, String n) { if (bt != null) for (String e : new String[]{".exe", ""}) if (Files.isRegularFile(bt.resolve(n + e))) return bt.resolve(n + e).toString(); return n; }

    static void run(List<String> c) throws Exception { run(HERE, c); }
    static void run(Path in, List<String> c) throws Exception {
        System.out.println("> " + Path.of(c.get(0)).getFileName() + " " + (c.size() > 4 && c.get(1).startsWith("-") ? c.get(3) : c.get(1)));
        Process p; try { p = new ProcessBuilder(c).directory(in.toFile()).inheritIO().start(); } catch (IOException e) { throw new Stop(c.get(0) + " is missing"); }
        if (p.waitFor() != 0) throw new Stop(Path.of(c.get(0)).getFileName() + " ended with " + p.exitValue());
    }
    static void zip(Path dir, Path to) throws IOException {
        try (ZipOutputStream z = new ZipOutputStream(Files.newOutputStream(to)); Stream<Path> s = Files.walk(dir)) { for (Path p : s.filter(Files::isRegularFile).sorted().toList()) { z.putNextEntry(new ZipEntry(dir.relativize(p).toString().replace('\\', '/'))); Files.copy(p, z); z.closeEntry(); } }
    }
}
