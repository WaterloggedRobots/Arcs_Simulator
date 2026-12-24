namespace ArcsSim;

/// <summary>
/// Every file the app reads or writes resolves through here. The app folder (<see cref="Root"/>) is the one
/// holding `backend/` and `user_files/`: next to ArcsSimulator.exe in dist/ArcsSimulator, or the repo root
/// when run from source (found by walking up from the executable). Layout:
///   ArcsSimulator.exe        the app (single file, .NET included)
///   backend/python/          Python helpers run as child processes (camera scripts, webcams, gimbal drivers)
///   backend/robot/           robot descriptions (URDF + meshes)
///   backend/wwwroot/         the web page (only for `--web`)
///   backend/state/           autosave
///   user_files/              settings, saved paths, exports, meshes, scripts, gimbal models
///   build/python/            the Python runtime build.bat installs (python.exe + packages)
///   build/voice/             the speech model build.bat downloads
/// ARCS_ROOT_DIR, ARCS_USER_DIR, ARCS_STATE_DIR, ARCS_ROBOT_DIR, ARCS_PYTHON_DIR, ARCS_PYTHON and ARCS_VOICE_DIR override them.
/// </summary>
public static class AppPaths
{
    public static readonly string Root = FindRoot();
    /// <summary>Old name of <see cref="Root"/>.</summary>
    public static string Repo => Root;
    public static string BackendDir => System.IO.Path.Combine(Root, "backend");
    public static string UserDir => Env("ARCS_USER_DIR", System.IO.Path.Combine(Root, "user_files"));
    public static string StateDir => Env("ARCS_STATE_DIR", System.IO.Path.Combine(BackendDir, "state"));
    public static string SettingsPath => System.IO.Path.Combine(UserDir, "settings.json");
    public static string PathsDir => System.IO.Path.Combine(UserDir, "paths");
    public static string ExportsDir => System.IO.Path.Combine(UserDir, "exports");
    public static string MeshesDir => System.IO.Path.Combine(UserDir, "imported_meshes");
    public static string PhotosDir => System.IO.Path.Combine(UserDir, "photos");
    public static string RecordingsDir => System.IO.Path.Combine(UserDir, "recordings");
    public static string AudioDir => System.IO.Path.Combine(UserDir, "audio");
    public static string CamScriptsDir => System.IO.Path.Combine(UserDir, "cam_scripts");
    public static string GimbalScriptsDir => System.IO.Path.Combine(UserDir, "gimbal_scripts");
    public static string GimbalModelsDir => System.IO.Path.Combine(UserDir, "gimbal_models");
    public static string AutosavePath => System.IO.Path.Combine(StateDir, "autosave.arcspath");
    /// <summary>The robot descriptions (aubo_description/urdf + meshes).</summary>
    public static string RobotDescriptionDir => Env("ARCS_ROBOT_DIR", System.IO.Path.Combine(BackendDir, "robot", "aubo-i5-full-master"));
    public static string UrdfDir => System.IO.Path.Combine(RobotDescriptionDir, "aubo_description", "urdf");
    public static string WwwRoot => System.IO.Path.Combine(BackendDir, "wwwroot");
    public static string I18nDir => System.IO.Path.Combine(WwwRoot, "i18n");
    /// <summary>Python helpers (camera / gimbal script hosts, webcam reader).</summary>
    public static string PythonDir => Env("ARCS_PYTHON_DIR", System.IO.Path.Combine(BackendDir, "python"));
    /// <summary>The Python runtime build.bat installs into the app folder.</summary>
    public static string BundledPythonDir => System.IO.Path.Combine(Root, "build", "python");

    /// <summary>The speech model build.bat downloads (Voice/SpeechModel.cs).</summary>
    public static string VoiceModelDir => Env("ARCS_VOICE_DIR", System.IO.Path.Combine(Root, "build", "voice"));

    static string Env(string k, string def) { var v = Environment.GetEnvironmentVariable(k); return string.IsNullOrWhiteSpace(v) ? def : v; }

    static string FindRoot()
    {
        var env = Environment.GetEnvironmentVariable("ARCS_ROOT_DIR") ?? Environment.GetEnvironmentVariable("ARCS_REPO_DIR");
        if (!string.IsNullOrWhiteSpace(env)) return env;
        var d = new DirectoryInfo(AppContext.BaseDirectory);
        while (d != null)
        {
            if (Directory.Exists(System.IO.Path.Combine(d.FullName, "backend")) && Directory.Exists(System.IO.Path.Combine(d.FullName, "user_files")))
                return d.FullName;
            d = d.Parent;
        }
        return AppContext.BaseDirectory;
    }

    public static string EnsureDir(string p) { Directory.CreateDirectory(p); return p; }
}
