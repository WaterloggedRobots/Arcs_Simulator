using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Interactivity;
using Avalonia.Media;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop;

/// <summary>Layout menu: the layouts shipped with the app (backend/layouts.json, which can't be deleted) and the ones saved under a name
/// (settings.json "layouts"), both [{name, dock}], the latter each with a "-" that deletes it. The chosen one has a tick (settings.json
/// "layout"), and Reset layout goes back to it. A saved one is what SaveDock keeps, but for the main window's own place, which stays as it is.</summary>
public sealed partial class MainWindow
{
    MenuItem _layoutMenu;

    /// <summary>The shipped layouts; the first is the built-in one (DefaultDock) and has no "dock".</summary>
    static readonly List<JsonObject> DefaultLayouts = LoadDefaultLayouts();
    static List<JsonObject> LoadDefaultLayouts()
    {
        try { return (JsonNode.Parse(File.ReadAllText(System.IO.Path.Combine(AppPaths.BackendDir, "layouts.json"))) as JsonArray ?? new()).OfType<JsonObject>().Where(o => !string.IsNullOrEmpty(Str(o["name"]))).ToList(); }
        catch { return new() { new JsonObject { ["name"] = "Default" } }; }
    }
    static bool IsDefaultLayout(string name) => DefaultLayouts.Any(o => Str(o["name"]) == name);

    static List<JsonObject> SavedLayouts() =>
        (Settings.Load()["layouts"] as JsonArray ?? new()).OfType<JsonObject>().Where(o => !string.IsNullOrEmpty(Str(o["name"])) && !IsDefaultLayout(Str(o["name"])) && o["dock"] is JsonObject).ToList();

    static JsonObject LayoutOf(string name) => DefaultLayouts.Concat(SavedLayouts()).FirstOrDefault(o => Str(o["name"]) == name);

    /// <summary>The layout last chosen or saved. Settings from before there was one: the layout that has the panels where they are now.</summary>
    static string ChosenLayout
    {
        get
        {
            var st = Settings.Load(); if (Str(st["layout"]) is { Length: > 0 } name && LayoutOf(name) != null) return name;
            static string Places(JsonNode d) => d?["cols"] == null ? null : (Str(d["base"]) ?? "columns") + d["cols"].ToJsonString();
            var now = Places(st["dock"]); return Str((now == null ? null : DefaultLayouts.Concat(SavedLayouts()).FirstOrDefault(o => Places(o["dock"]) == now) ?? DefaultLayouts[0])?["name"] ?? DefaultLayouts[0]["name"]);
        }
        set => Settings.Save(new JsonObject { ["layout"] = value });
    }

    static void KeepLayouts(IEnumerable<JsonObject> all) => Settings.Save(new JsonObject { ["layouts"] = new JsonArray(all.Select(o => o.DeepClone()).ToArray()) });

    static MenuItem MenuEntry(object header, Action act) { var m = new MenuItem { Header = header }; m.Click += (_, _) => act(); return m; }

    void FillLayoutMenu()
    {
        var addPanel = new MenuItem { Header = "Add panel" };
        foreach (var p in PanelMenu) addPanel.Items.Add(MenuEntry(DockPanels.First(d => d.id == p).title, () => AddPanel(p)));
        _layoutMenu.Items.Clear();
        _layoutMenu.Items.Add(addPanel);
        _layoutMenu.Items.Add(new Separator());
        _ticks.Clear();
        var format = new MenuItem { Header = "Format" }; format.Items.Add(FormatEntry("3 columns", false)); format.Items.Add(FormatEntry("3 rows", true));
        _layoutMenu.Items.Add(format);
        _layoutMenu.Items.Add(new Separator());
        foreach (var o in DefaultLayouts) _layoutMenu.Items.Add(LayoutEntry(Str(o["name"]), Str(o["dock"]?["base"]) == "rows", true));
        _layoutMenu.Items.Add(new Separator());
        var saved = SavedLayouts();
        foreach (var o in saved) _layoutMenu.Items.Add(LayoutEntry(Str(o["name"]), Str(o["dock"]?["base"]) == "rows", false));
        if (saved.Count > 0) _layoutMenu.Items.Add(new Separator());
        _layoutMenu.Items.Add(MenuEntry("Save layout…", async () => await SaveLayout()));
        _layoutMenu.Items.Add(MenuEntry("Reset layout", () => UseLayout(ChosenLayout)));
        SyncLayoutMenu();
    }

    readonly List<(Control tick, Func<bool> on)> _ticks = new();

    /// <summary>A tick's place before a menu entry; it shows while on() holds.</summary>
    Control Tick(Func<bool> on)
    {
        var t = new Avalonia.Controls.Shapes.Path { Data = Geometry.Parse("M1,6 L4.5,9.5 L11,2.5"), Stroke = Br("#5b8def"), StrokeThickness = 2, StrokeLineCap = PenLineCap.Round, StrokeJoin = PenLineJoin.Round, Width = 12, Height = 12, Stretch = Stretch.None, Margin = new Thickness(0, 0, 8, 0), VerticalAlignment = Avalonia.Layout.VerticalAlignment.Center };
        _ticks.Add((t, on)); return t;
    }

    /// <summary>Ticks beside the chosen layout and the format in use.</summary>
    void SyncLayoutMenu() { foreach (var (t, on) in _ticks) t.Opacity = _dock != null && on() ? 1 : 0; }

    /// <summary>What a layout is based on: three columns (bars standing) or three rows (bars lying).</summary>
    static Avalonia.Controls.Shapes.Path BaseIcon(bool rows) => new()
    {
        Data = Geometry.Parse(rows ? "M0,0 h13 v3 h-13 Z M0,5 h13 v3 h-13 Z M0,10 h13 v3 h-13 Z" : "M0,0 h3 v13 h-3 Z M5,0 h3 v13 h-3 Z M10,0 h3 v13 h-3 Z"),
        Fill = Br("#a5a6b0"), Width = 13, Height = 13, Stretch = Stretch.None, Margin = new Thickness(0, 0, 9, 0), VerticalAlignment = Avalonia.Layout.VerticalAlignment.Center,
    };

    MenuItem FormatEntry(string text, bool rows) =>
        MenuEntry(new StackPanel { Orientation = Avalonia.Layout.Orientation.Horizontal, Children = { Tick(() => _dock.Layout.ByRows == rows), BaseIcon(rows), new TextBlock { Text = text } } }, () => SetBase(rows));

    /// <summary>A layout's row: tick, format, name, and for a saved one the "-" at the right.</summary>
    MenuItem LayoutEntry(string name, bool rows, bool shipped)
    {
        var text = new TextBlock { Text = name, MaxWidth = 220, TextTrimming = TextTrimming.CharacterEllipsis, VerticalAlignment = Avalonia.Layout.VerticalAlignment.Center };
        var row = new DockPanel { MinWidth = 150, Margin = new Thickness(0, 0, -28, 0), Children = { Tick(() => ChosenLayout == name), BaseIcon(rows), text } };
        var m = MenuEntry(row, () => UseLayout(name)); if (shipped) return m;
        text.Classes.Add("noi18n");
        var less = Btn("", "close"); less.Focusable = false;
        less.Content = new Avalonia.Controls.Shapes.Path { Data = Geometry.Parse("M1,4.5 H8"), Stroke = Br("#d0d1d8"), StrokeThickness = 1.6, StrokeLineCap = PenLineCap.Round, Width = 9, Height = 9, Stretch = Stretch.None };
        ToolTip.SetTip(less, "Delete layout");
        row.Children.Insert(0, DockRight(less, new Thickness(16, 0, 0, 0)));
        // the whole press belongs to the "-": the row under it must not be chosen too
        less.Click += async (_, e) => { e.Handled = true; _menuBar.Close(); await DeleteLayout(name); };
        return m;
    }

    async Task SaveLayout()
    {
        var all = SavedLayouts(); bool Taken(string n) => all.Any(o => Str(o["name"]) == n);
        var name = (await Dialogs.Dialogs.Prompt(this, "Save layout", "Name:", Enumerable.Range(1, 999).Select(i => I18n.T("Layout") + " " + i).First(n => !Taken(n))))?.Trim();
        if (string.IsNullOrEmpty(name)) return;
        if (IsDefaultLayout(name)) { Toast(string.Format(I18n.T("{0} is a default layout"), I18n.T(name)), true); return; }
        if (Taken(name) && !await Dialogs.Dialogs.Confirm(this, "Replace layout?", string.Format(I18n.T("{0} is saved already."), name), "Replace")) return;
        var dock = DockNow(); dock.Remove("window");
        var entry = new JsonObject { ["name"] = name, ["dock"] = dock };
        int at = all.FindIndex(o => Str(o["name"]) == name);
        if (at >= 0) all[at] = entry; else all.Add(entry);
        KeepLayouts(all); ChosenLayout = name; FillLayoutMenu();
        Toast(string.Format(I18n.T("{0} saved"), name));
    }

    async Task DeleteLayout(string name)
    {
        if (!await Dialogs.Dialogs.Confirm(this, "Delete layout?", string.Format(I18n.T("{0} is deleted. The panels on the screen stay as they are."), name), "Delete")) return;
        KeepLayouts(SavedLayouts().Where(o => Str(o["name"]) != name)); FillLayoutMenu();
        Toast(string.Format(I18n.T("{0} deleted"), name));
    }

    void UseLayout(string name)
    {
        if (LayoutOf(name) is not { } o) return;
        ChosenLayout = name; CloseOwnWindows(); var saved = o["dock"] as JsonObject;   // none: the built-in one
        foreach (var id in PanelsIn(saved)) EnsurePanel(id);
        _dock.Forget(); _dock.Layout = ReadDock(saved); foreach (var s in _sets) s.SyncCamThin();
        OpenOwnWindows(saved);
        if (_status.Count > 0) foreach (var s in _sets) s.TakeStatus(_status);
        foreach (var s in _sets) s.SyncOwn();
        SyncSpeedMenu(); RedrawView(); SaveDock();
    }
}
