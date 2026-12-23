using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Layout;
using Avalonia.Media;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop.Dialogs;

/// <summary>The timeline's popups from index.html: Custom transition (#trModal, a Bézier from 0,0 to 1,1 with two
/// handles; x = time, y = progress along the span) and Smooth keyframe (#smoothPop: strength, range, joint-speed graph).</summary>
public static class TimelineDialogs
{
    sealed class CurveEditor : Control
    {
        public double[] C1, C2;
        int _drag = -1;
        const double Pad = 18;
        double Sz => Math.Min(Bounds.Width, Bounds.Height) - 2 * Pad;
        Point P(double x, double y) => new(Pad + x * Sz, Pad + (1 - y) * Sz);
        (double, double) Back(Point p) => (Math.Clamp((p.X - Pad) / Sz, 0, 1), Math.Clamp(1 - (p.Y - Pad) / Sz, 0, 1));

        public override void Render(DrawingContext ctx)
        {
            ctx.FillRectangle(new SolidColorBrush(Color.Parse("#121318")), new Rect(Bounds.Size), 6);
            var grid = new Pen(new SolidColorBrush(Color.Parse("#26272e")), 1);
            for (int i = 0; i <= 4; i++)
            {
                ctx.DrawLine(grid, P(i / 4.0, 0), P(i / 4.0, 1));
                ctx.DrawLine(grid, P(0, i / 4.0), P(1, i / 4.0));
            }
            ctx.DrawLine(new Pen(new SolidColorBrush(Color.Parse("#3a3b44")), 1, new DashStyle(new double[] { 3, 3 }, 0)), P(0, 0), P(1, 1));
            var geo = new StreamGeometry();
            using (var g = geo.Open())
            {
                g.BeginFigure(P(0, 0), false);
                g.CubicBezierTo(P(C1[0], C1[1]), P(C2[0], C2[1]), P(1, 1));
                g.EndFigure(false);
            }
            ctx.DrawGeometry(null, new Pen(new SolidColorBrush(Color.Parse("#6ee08a")), 2.5), geo);
            var hp = new Pen(new SolidColorBrush(Color.Parse("#8d8e96")), 1);
            ctx.DrawLine(hp, P(0, 0), P(C1[0], C1[1])); ctx.DrawLine(hp, P(1, 1), P(C2[0], C2[1]));
            foreach (var c in new[] { C1, C2 }) ctx.DrawEllipse(new SolidColorBrush(Color.Parse("#ffd84a")), null, P(c[0], c[1]), 6, 6);
            var ft = new FormattedText("time →", System.Globalization.CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Typeface.Default, 10, Brushes.Gray);
            ctx.DrawText(ft, new Point(Bounds.Width - Pad - ft.Width, Bounds.Height - 15));
            ctx.DrawText(new FormattedText("progress ↑", System.Globalization.CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Typeface.Default, 10, Brushes.Gray), new Point(4, 3));
        }

        protected override void OnPointerPressed(PointerPressedEventArgs e)
        {
            var p = e.GetPosition(this);
            double d1 = Dist(p, P(C1[0], C1[1])), d2 = Dist(p, P(C2[0], C2[1]));
            _drag = Math.Min(d1, d2) < 16 ? (d1 <= d2 ? 0 : 1) : (d1 <= d2 ? 0 : 1);
            Move(p); e.Pointer.Capture(this);
        }
        protected override void OnPointerMoved(PointerEventArgs e) { if (_drag >= 0) Move(e.GetPosition(this)); }
        protected override void OnPointerReleased(PointerReleasedEventArgs e) { _drag = -1; e.Pointer.Capture(null); }
        void Move(Point p) { var (x, y) = Back(p); var c = _drag == 0 ? C1 : C2; c[0] = x; c[1] = y; InvalidateVisual(); }
        static double Dist(Point a, Point b) => Math.Sqrt((a.X - b.X) * (a.X - b.X) + (a.Y - b.Y) * (a.Y - b.Y));
    }

    /// <summary>Edit span idx's custom curve; Apply posts /api/transition mode custom.</summary>
    public static async Task<bool> CustomTransition(Window owner, int idx)
    {
        var cur = await Call("/api/custom_curve", new JsonObject { ["index"] = idx });
        var ed = new CurveEditor
        {
            Width = 320, Height = 320,
            C1 = (cur["c1"] as JsonArray)?.Select(n => D(n)).ToArray() ?? new[] { 1 / 3.0, 1 / 3.0 },
            C2 = (cur["c2"] as JsonArray)?.Select(n => D(n)).ToArray() ?? new[] { 2 / 3.0, 2 / 3.0 },
        };
        var body = new StackPanel { Spacing = 6, Children = { Dialogs.Note("Drag the two yellow handles. Steep = fast, flat = slow; the span's two keyframes keep their times."), ed } };
        var r = await Dialogs.Card("Custom transition", body, ("Cancel", "stop", null), ("Apply", "play", "ok")).ShowDialog<object>(Dialogs.Front(owner));
        if (r as string != "ok") return false;
        await Call("/api/transition", new JsonObject { ["index"] = idx, ["mode"] = "custom", ["c1"] = new JsonArray(ed.C1[0], ed.C1[1]), ["c2"] = new JsonArray(ed.C2[0], ed.C2[1]) });
        return true;
    }

    sealed class SpeedGraph : Control
    {
        public JsonArray Before, After; public string Label = "";
        public override void Render(DrawingContext ctx)
        {
            ctx.FillRectangle(new SolidColorBrush(Color.Parse("#16171b")), new Rect(Bounds.Size), 4);
            var all = (Before ?? new()).Concat(After ?? new()).OfType<JsonObject>().ToList();
            if (all.Count < 2) return;
            double t0 = all.Min(p => D(p["t"])), t1 = all.Max(p => D(p["t"])), v0 = Math.Min(0, all.Min(p => D(p["v"]))), v1 = Math.Max(0, all.Max(p => D(p["v"])));
            if (t1 - t0 < 1e-9 || v1 - v0 < 1e-9) return;
            double W = Bounds.Width, H = Bounds.Height;
            Point P(JsonObject p) => new((D(p["t"]) - t0) / (t1 - t0) * (W - 8) + 4, H - 4 - (D(p["v"]) - v0) / (v1 - v0) * (H - 8));
            if (v0 < 0) { double y = H - 4 - (0 - v0) / (v1 - v0) * (H - 8); ctx.DrawLine(new Pen(new SolidColorBrush(Color.Parse("#2e2f38")), 1), new Point(0, y), new Point(W, y)); }
            foreach (var (pts, col) in new[] { (Before, "#8d8e96"), (After, "#4aa3ff") })
            {
                var l = (pts ?? new()).OfType<JsonObject>().ToList();
                for (int k = 1; k < l.Count; k++) ctx.DrawLine(new Pen(new SolidColorBrush(Color.Parse(col)), 1.5), P(l[k - 1]), P(l[k]));
            }
            ctx.DrawText(new FormattedText(Label, System.Globalization.CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Typeface.Default, 10, Brushes.Gray), new Point(4, 2));
        }
    }

    /// <summary>Smooth keyframe idx: preview while the sliders move, Apply sets the frame times and the blend.</summary>
    public static async Task<bool> Smooth(Window owner, int idx, double? grid)
    {
        var strength = new Slider { Minimum = 0, Maximum = 100, Value = 100, Width = 200 };
        var range = new Slider { Minimum = 0.05, Maximum = 3, Value = 0.5, Width = 200 };
        var sv = new TextBlock { Width = 70, VerticalAlignment = VerticalAlignment.Center }; var rv = new TextBlock { Width = 70, VerticalAlignment = VerticalAlignment.Center };
        var graph = new SpeedGraph { Width = 300, Height = 70 };
        var note = Dialogs.Note("");
        Control Row(string l, Control c, Control v) => new StackPanel { Orientation = Orientation.Horizontal, Spacing = 8, Children = { new TextBlock { Text = l, Width = 60, VerticalAlignment = VerticalAlignment.Center }, c, v } };
        var body = new StackPanel { Spacing = 6, Children = { Row("Strength", strength, sv), Row("Range", range, rv), graph, note } };
        var w = Dialogs.Card($"Smooth keyframe {idx}", body, ("Cancel", "stop", null), ("Apply", "play", "ok"));
        int gen = 0;
        async Task Preview()
        {
            int my = ++gen;
            sv.Text = $"{strength.Value:F0} %"; rv.Text = $"± {range.Value:F2} s";
            await Task.Delay(120);
            if (my != gen) return;
            var r = await Call("/api/smooth_key", new JsonObject { ["index"] = idx, ["range"] = range.Value, ["strength"] = strength.Value / 100, ["grid"] = grid, ["apply"] = false });
            if (my != gen) return;
            if (!B(r["ok"])) { note.Text = Str(r["error"]) ?? "can't smooth here"; graph.Before = graph.After = null; graph.InvalidateVisual(); return; }
            bool joint = r["joint_before"] is JsonArray;
            graph.Before = (joint ? r["joint_before"] : r["speed_before"]) as JsonArray; graph.After = (joint ? r["joint_after"] : r["speed_after"]) as JsonArray;
            graph.Label = joint ? $"{Str(r["joint"])} speed (°/s): grey before, blue after" : "tool speed (m/s): grey before, blue after";
            graph.InvalidateVisual();
            note.Text = $"{(r["moves"] as JsonArray)?.Count ?? 0} sample frames move; the keyframe's joints move {D(r["dev_deg"]):F2}° (the arm rounds the keyframe).";
        }
        strength.PropertyChanged += (_, e) => { if (e.Property == Slider.ValueProperty) _ = Preview(); };
        range.PropertyChanged += (_, e) => { if (e.Property == Slider.ValueProperty) _ = Preview(); };
        w.Opened += (_, _) => _ = Preview();
        var res = await w.ShowDialog<object>(Dialogs.Front(owner));
        if (res as string != "ok") return false;
        var a = await Call("/api/smooth_key", new JsonObject { ["index"] = idx, ["range"] = range.Value, ["strength"] = strength.Value / 100, ["grid"] = grid, ["apply"] = true });
        if (!B(a["ok"])) await Dialogs.Info(owner, "Smooth", Str(a["error"]) ?? "Smooth failed");
        return B(a["ok"]);
    }

    /// <summary>The timeline's gimbal frame Edit window (#gimEditModal): time, type (fixed / real pose at run), and per
    /// joint its angle and its direction from the frame before. Posts /api/gimbal edit_frame.</summary>
    public static async Task<bool> GimbalFrame(Window owner, string oid, int index, JsonObject key, string[] names)
    {
        var inv = System.Globalization.CultureInfo.InvariantCulture;
        TextBox Num(double v) => new() { Text = v.ToString("0.###", inv), Width = 90 };
        var tBox = Num(D(key["t"]));
        var type = new ComboBox { ItemsSource = new[] { "Fixed", "Real pose at run" }, SelectedIndex = B(key["live"]) ? 1 : 0, Width = 200 };
        var dirKeys = new[] { "", "short", "cw", "ccw" }; var dirNames = new[] { "As set", "Shortest", "CW", "CCW" };
        var cur = (key["dir"] as JsonArray)?.Select(n => Str(n) ?? "").ToArray() ?? new[] { "", "", "" };
        var ang = new[] { "yaw", "roll", "pitch" }.Select(a => Num(D(key[a]))).ToArray();
        var dirs = Enumerable.Range(0, 3).Select(i => new ComboBox { ItemsSource = dirNames, SelectedIndex = Math.Max(0, Array.IndexOf(dirKeys, i < cur.Length ? cur[i] : "")), Width = 110 }).ToArray();
        var grid = new Grid { ColumnDefinitions = new ColumnDefinitions("80,100,120"), RowDefinitions = new RowDefinitions("Auto,Auto,Auto,Auto,Auto,Auto"), Margin = new Thickness(0, 4) };
        void At(Control c, int r, int col, int span = 1) { Grid.SetRow(c, r); Grid.SetColumn(c, col); Grid.SetColumnSpan(c, span); c.Margin = new Thickness(0, 3, 6, 3); grid.Children.Add(c); }
        TextBlock L(string t) => new() { Text = t, VerticalAlignment = VerticalAlignment.Center, FontSize = 12 };
        At(L(""), 0, 0); At(new TextBlock { Text = "Angle (°)", FontSize = 11, Foreground = Brushes.Gray }, 0, 1); At(new TextBlock { Text = "Direction", FontSize = 11, Foreground = Brushes.Gray }, 0, 2);
        At(L("Time (s)"), 1, 0); At(tBox, 1, 1);
        At(L("Type"), 2, 0); At(type, 2, 1, 2);
        for (int i = 0; i < 3; i++) { At(L(names[i]), 3 + i, 0); At(ang[i], 3 + i, 1); At(dirs[i], 3 + i, 2); }
        var note = Dialogs.Note(index == 0
            ? "The first frame's directions are for the move from the real gimbal's pose to this starting pose (Upload)."
            : "Direction: how the joint gets here from the frame before (As set: straight between the stored values; Shortest; or CW / CCW round, as the model's view for that joint).");
        void Live() { bool l = type.SelectedIndex == 1; foreach (var a in ang) a.IsEnabled = !l; }
        type.SelectionChanged += (_, _) => Live(); Live();
        var body = new StackPanel { Spacing = 6, Children = { grid, note } };
        var r = await Dialogs.Card("Edit gimbal frame", body, ("Cancel", "stop", null), ("OK", "play", "ok")).ShowDialog<object>(Dialogs.Front(owner));
        if (r as string != "ok") return false;
        double P(TextBox b, double def) => double.TryParse(b.Text, System.Globalization.NumberStyles.Float, inv, out var v) ? v : def;
        await Call("/api/gimbal", new JsonObject
        {
            ["id"] = oid, ["action"] = "edit_frame", ["index"] = index, ["t"] = Math.Max(0, P(tBox, D(key["t"]))),
            ["angles"] = new JsonArray(ang.Select((a, i) => (JsonNode)P(a, D(key[new[] { "yaw", "roll", "pitch" }[i]]))).ToArray()),
            ["dir"] = new JsonArray(dirs.Select(d => (JsonNode)dirKeys[Math.Max(0, d.SelectedIndex)]).ToArray()), ["live"] = type.SelectedIndex == 1,
        });
        return true;
    }
}
