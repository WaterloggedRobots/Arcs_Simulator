using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Interactivity;
using Avalonia.Media;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop;

/// <summary>Layout menu: panel layouts saved under a name (settings.json "layouts": [{name, dock}]), each with a "-" that
/// deletes it. A saved one is what SaveDock keeps, but for the main window's own place, which stays as it is.</summary>
public sealed partial class MainWindow
{
    MenuItem _layoutMenu;

    static List<JsonObject> SavedLayouts() =>
        (Settings.Load()["layouts"] as JsonArray ?? new()).OfType<JsonObject>().Where(o => !string.IsNullOrEmpty(Str(o["name"])) && o["dock"] is JsonObject).ToList();

    static void KeepLayouts(IEnumerable<JsonObject> all) => Settings.Save(new JsonObject { ["layouts"] = new JsonArray(all.Select(o => o.DeepClone()).ToArray()) });

    static MenuItem MenuEntry(object header, Action act) { var m = new MenuItem { Header = header }; m.Click += (_, _) => act(); return m; }

    void FillLayoutMenu()
    {
        var addPanel = new MenuItem { Header = "Add panel" };
        foreach (var p in PanelMenu) addPanel.Items.Add(MenuEntry(DockPanels.First(d => d.id == p).title, () => AddPanel(p)));
        _layoutMenu.Items.Clear();
        _layoutMenu.Items.Add(addPanel);
        _layoutMenu.Items.Add(new Separator());
        _layoutMenu.Items.Add(_byCols = BaseEntry("3 columns", false)); _layoutMenu.Items.Add(_byRows = BaseEntry("3 rows", true)); SyncBase();
        _layoutMenu.Items.Add(new Separator());
        var saved = SavedLayouts();
        foreach (var o in saved) _layoutMenu.Items.Add(LayoutEntry(Str(o["name"]), Str(o["dock"]?["base"]) == "rows"));
        if (saved.Count > 0) _layoutMenu.Items.Add(new Separator());
        _layoutMenu.Items.Add(MenuEntry("Save layout…", async () => await SaveLayout()));
        _layoutMenu.Items.Add(MenuEntry("Reset layout", ResetDock));
    }

    MenuItem _byCols, _byRows;

    /// <summary>What a layout is based on: three columns (bars standing) or three rows (bars lying).</summary>
    static Avalonia.Controls.Shapes.Path BaseIcon(bool rows) => new()
    {
        Data = Geometry.Parse(rows ? "M0,0 h13 v3 h-13 Z M0,5 h13 v3 h-13 Z M0,10 h13 v3 h-13 Z" : "M0,0 h3 v13 h-3 Z M5,0 h3 v13 h-3 Z M10,0 h3 v13 h-3 Z"),
        Fill = Br("#a5a6b0"), Width = 13, Height = 13, Stretch = Stretch.None, Margin = new Thickness(0, 0, 9, 0), VerticalAlignment = Avalonia.Layout.VerticalAlignment.Center,
    };

    MenuItem BaseEntry(string text, bool rows) =>
        MenuEntry(new StackPanel { Orientation = Avalonia.Layout.Orientation.Horizontal, Children = { BaseIcon(rows), new TextBlock { Text = text } } }, () => SetBase(rows));

    /// <summary>The base of the layout on the screen is the lit one.</summary>
    void SyncBase()
    {
        if (_byCols == null || _dock == null) return;
        foreach (var (m, rows) in new[] { (_byCols, false), (_byRows, true) })
        {
            bool on = _dock.Layout.ByRows == rows; var p = (StackPanel)m.Header;
            ((Avalonia.Controls.Shapes.Path)p.Children[0]).Fill = Br(on ? "#5b8def" : "#a5a6b0"); ((TextBlock)p.Children[1]).FontWeight = on ? FontWeight.Bold : FontWeight.Normal;
        }
    }

    /// <summary>A saved layout's row: its base, its name, and the "-" at the right.</summary>
    MenuItem LayoutEntry(string name, bool rows)
    {
        var less = Btn("", "close"); less.Focusable = false;
        less.Content = new Avalonia.Controls.Shapes.Path { Data = Geometry.Parse("M1,4.5 H8"), Stroke = Br("#d0d1d8"), StrokeThickness = 1.6, StrokeLineCap = PenLineCap.Round, Width = 9, Height = 9, Stretch = Stretch.None };
        ToolTip.SetTip(less, "Delete layout");
        var text = new TextBlock { Text = name, MaxWidth = 220, TextTrimming = TextTrimming.CharacterEllipsis, VerticalAlignment = Avalonia.Layout.VerticalAlignment.Center, Classes = { "noi18n" } };
        var row = new DockPanel { MinWidth = 150, Margin = new Thickness(0, 0, -28, 0), Children = { DockRight(less, new Thickness(16, 0, 0, 0)), BaseIcon(rows), text } };
        var m = MenuEntry(row, () => UseLayout(name));
        // the whole press belongs to the "-": the row under it must not be chosen too
        less.Click += async (_, e) => { e.Handled = true; _menuBar.Close(); await DeleteLayout(name); };
        return m;
    }

    async Task SaveLayout()
    {
        var all = SavedLayouts(); bool Taken(string n) => all.Any(o => Str(o["name"]) == n);
        var name = (await Dialogs.Dialogs.Prompt(this, "Save layout", "Name:", Enumerable.Range(1, 999).Select(i => I18n.T("Layout") + " " + i).First(n => !Taken(n))))?.Trim();
        if (string.IsNullOrEmpty(name)) return;
        if (Taken(name) && !await Dialogs.Dialogs.Confirm(this, "Replace layout?", string.Format(I18n.T("{0} is saved already."), name), "Replace")) return;
        var dock = DockNow(); dock.Remove("window");
        var entry = new JsonObject { ["name"] = name, ["dock"] = dock };
        int at = all.FindIndex(o => Str(o["name"]) == name);
        if (at >= 0) all[at] = entry; else all.Add(entry);
        KeepLayouts(all); FillLayoutMenu();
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
        if (SavedLayouts().FirstOrDefault(o => Str(o["name"]) == name)?["dock"] is not JsonObject saved) return;
        CloseOwnWindows();
        foreach (var id in PanelsIn(saved)) EnsurePanel(id);
        _dock.Forget(); _dock.Layout = ReadDock(saved); foreach (var s in _sets) s.SyncCamThin();
        OpenOwnWindows(saved);
        if (_status.Count > 0) foreach (var s in _sets) s.TakeStatus(_status);
        foreach (var s in _sets) s.SyncOwn();
        SyncSpeedMenu(); RedrawView(); SaveDock();
    }
}
