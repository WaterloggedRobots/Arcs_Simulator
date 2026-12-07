using System.Text.Json.Nodes;

namespace ArcsSim.Runtime;

/// <summary>Saved paths kept per project ("local", in the file) or for every file ("global", settings.json
/// stored_paths), as waypoints.set_path_store / persist_saved_paths / load_global_saved_paths.</summary>
public partial class Sim
{
    static bool IsGlobal(JsonObject p) => (p["store"]?.ToString() ?? "local") == "global";

    /// <summary>Add the global saved paths from settings.json that the list doesn't hold yet.</summary>
    public void LoadGlobalPaths()
    {
        var have = SavedPaths.Select(p => p["id"]?.ToString()).ToHashSet();
        foreach (var rec in (Settings.Load()["stored_paths"] as JsonArray ?? new()).OfType<JsonObject>())
        {
            var id = rec["id"]?.ToString();
            if (string.IsNullOrEmpty(id) || !have.Add(id)) continue;
            var c = (JsonObject)rec.DeepClone(); c["store"] = "global";
            SavedPaths.Add(c);
        }
    }

    /// <summary>Write the global saved paths to settings.json.</summary>
    public void PersistGlobalPaths()
    {
        try { Settings.Save(new JsonObject { ["stored_paths"] = new JsonArray(SavedPaths.Where(IsGlobal).Select(p => (JsonNode)p.DeepClone()).ToArray()) }); }
        catch (Exception e) { Log.Error("persist saved paths", e); }
    }

    public JsonObject SetPathStore(string pid, string mode)
    {
        var rec = SavedPaths.FirstOrDefault(p => p["id"]?.ToString() == pid);
        if (rec == null) return null;
        rec["store"] = (mode ?? "").StartsWith("glob", StringComparison.OrdinalIgnoreCase) ? "global" : "local";
        PersistGlobalPaths();
        Version++;
        return rec;
    }

    /// <summary>A global path is not deleted from here: make it Local first (waypoints.delete_saved_path).</summary>
    public bool CanDeletePath(string pid) => SavedPaths.FirstOrDefault(p => p["id"]?.ToString() == pid) is not JsonObject r || !IsGlobal(r);
}
