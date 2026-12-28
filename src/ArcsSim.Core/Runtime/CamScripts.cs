namespace ArcsSim.Runtime;

/// <summary>The camera scripts in user_files/cam_scripts, for the Camera component's list.</summary>
public static class CamScripts
{
    static readonly string[] Defaults =
    {
        "Face track Webcam.py", "Face track Orbbec 335.py", "Face track RealSense D435i.py",
        "Click track Webcam.py", "Click track Orbbec 335.py", "Click track RealSense D435i.py",
    };
    /// <summary>Scripts that have a new name; saves with the old one open the new one.</summary>
    static readonly Dictionary<string, string> Old = new(StringComparer.OrdinalIgnoreCase) 
    {
        ["orbbec_face_track.py"] = "Face track Orbbec 335.py", ["Face track Orbbec 330.py"] = "Face track Orbbec 335.py", ["Click track Orbbec 330.py"] = "Click track Orbbec 335.py",
        ["Face track RealSense D400.py"] = "Face track RealSense D435i.py", ["Click track RealSense D400.py"] = "Click track RealSense D435i.py",
    };

    static string In(string name) => System.IO.Path.Combine(AppPaths.CamScriptsDir, name);

    /// <summary>The path of the script that took an old one's place, else null.</summary>
    public static string Renamed(string name) => name != null && Old.TryGetValue(name, out var n) && File.Exists(In(n)) ? In(n) : null;

    /// <summary>The default scripts first, then the user's own.</summary>
    public static List<string> List()
    {
        var all = Directory.Exists(AppPaths.CamScriptsDir) ? Directory.GetFiles(AppPaths.CamScriptsDir, "*.py").Select(System.IO.Path.GetFileName).ToList() : new();
        return Defaults.Where(d => all.Contains(d)).Concat(all.Except(Defaults).Where(n => !n.StartsWith('_') && Renamed(n) == null).OrderBy(n => n, StringComparer.OrdinalIgnoreCase)).Select(In).ToList();
    }
}
