using System.Globalization;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Input;
using Avalonia.Media;

namespace ArcsSim.Desktop.Controls;

/// <summary>
/// Pause blocks on the Arm row: keyframes in a row at one pose (keyframes' "pause" = the stop's first index) draw as
/// one solid block, like a placed saved path. Under the pointer it opens up, see-through, so its keyframes show.
/// A press on the block selects the stop's first keyframe in "chain" mode (moving it in 3D moves the whole stop) and
/// drags every keyframe of the stop in time; a press right on one of its keyframes picks that keyframe alone.
/// </summary>
public sealed partial class TimelineControl
{
    int? _hoverPause;

    /// <summary>Stops not inside a placed saved path (those draw as the path's block): first index, its keyframes by time.</summary>
    List<(int id, List<JsonObject> grp)> PauseGroups() => Keyframes.OfType<JsonObject>()
        .Where(k => k["pause"] != null && k["t"] != null && string.IsNullOrEmpty(k["clip_id"]?.ToString()))
        .GroupBy(k => (int)N(k["pause"])).Where(g => g.Count() >= 2)
        .Select(g => (g.Key, g.OrderBy(k => N(k["t"])).ToList())).ToList();

    double DragT(JsonObject k)
    {
        int i = (int)N(k["index"]); double t = N(k["t"]);
        return _drag != null && _dragRow == null && _drag.Any(d => d.idx == i) ? Math.Max(0, _drag.First(d => d.idx == i).t0 + _dragDt) : t;
    }

    Rect PauseRect(List<JsonObject> grp)
    {
        double x0 = TimeToX(grp.Min(DragT)), x1 = TimeToX(grp.Max(DragT));
        return new Rect(x0 - 12, ArmCy - 13, Math.Max(24, x1 - x0 + 24), 26);
    }

    int? PauseAt(Point p)
    {
        if (Math.Abs(p.Y - ArmCy) > 13) return null;
        foreach (var (id, grp) in PauseGroups()) if (PauseRect(grp).Contains(p)) return id;
        return null;
    }

    /// <summary>closed: solid blocks over the keyframes; open (under the pointer, or being dragged): a see-through bar under them.</summary>
    void DrawPauses(DrawingContext ctx, bool open)
    {
        double cy = ArmCy;
        foreach (var (id, grp) in PauseGroups())
        {
            bool isOpen = id == _hoverPause || (_drag != null && _dragRow == null && grp.Any(k => _drag.Any(d => d.idx == (int)N(k["index"]))));
            if (isOpen != open) continue;
            var r = PauseRect(grp);
            string st = grp.All(k => k["status"]?.ToString() == "ok") ? "ok" : grp.Any(k => k["status"]?.ToString() == "fail") ? "fail"
                : grp.Any(k => k["status"]?.ToString() == "too_fast") ? "too_fast" : grp.Any(k => Backend.B(k["force_fk"])) ? "force_fk" : "unbaked";
            var col = st == "unbaked" ? C("#e8c36a") : KfColor.GetValueOrDefault(st, C("#e8c36a"));
            if (Locked) col = C("#666666");
            bool sel = grp.Any(k => SelectedKeys.Contains((int)N(k["index"])));
            if (open) r = new Rect(r.X + 6, cy - 9, Math.Max(12, r.Width - 12), 18);
            ctx.DrawRectangle(new SolidColorBrush(col, open ? 0.35 : 1.0), sel ? new Pen(new SolidColorBrush(C("#ffd84a")), 2) : new Pen(new SolidColorBrush(C("#1d1e23")), 1), r, 6, 6);
            if (open) continue;
            // two bars: a pause
            double bx = r.X + 8;
            ctx.FillRectangle(new SolidColorBrush(C("#1d1e23")), new Rect(bx, cy - 5, 2.5, 10));
            ctx.FillRectangle(new SolidColorBrush(C("#1d1e23")), new Rect(bx + 4.5, cy - 5, 2.5, 10));
            double dur = grp.Max(DragT) - grp.Min(DragT);
            var lab = new FormattedText($"{dur.ToString("0.0#", CultureInfo.InvariantCulture)} s" + (grp.Count > 2 ? $" · {grp.Count}" : ""),
                CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 10.5, new SolidColorBrush(C("#1d1e23")));
            if (r.Width > lab.Width + 24) using (ctx.PushClip(r)) ctx.DrawText(lab, new Point(bx + 12, cy - lab.Height / 2));
        }
    }

    /// <summary>A press on the Arm row over a pause block. True when it was handled (the stop picked and dragged in time).</summary>
    bool PausePressed(Point p, PointerPressedEventArgs e)
    {
        if (PauseAt(p) is not int id) return false;
        var grp = PauseGroups().First(g => g.id == id).grp;
        // right on one of its keyframes (the block is open under the pointer): that keyframe alone
        foreach (var k in grp) if (Math.Abs(TimeToX(N(k["t"])) - p.X) <= 6) return false;
        var mods = e.KeyModifiers;
        if (mods.HasFlag(KeyModifiers.Control) || mods.HasFlag(KeyModifiers.Meta) || mods.HasFlag(KeyModifiers.Shift)) return false;
        int first = (int)N(grp[0]["index"]);
        KeySelected?.Invoke(first, "chain");
        SelectedKeys = new HashSet<int> { first };
        if (Locked) return true;
        _drag = grp.Select(k => ((int)N(k["index"]), N(k["t"]))).ToList();
        _dragRow = null; _dragX0 = p.X; _dragMoved = false; _dragDt = 0;
        e.Pointer.Capture(this);
        InvalidateVisual();
        return true;
    }

    void UpdateHoverPause(Point p)
    {
        int? hp = p.Y >= RowY(0) && p.Y < RowY(0) + TrackH ? PauseGroups().Where(g => { var r = PauseRect(g.grp); return p.X >= r.X && p.X <= r.Right; }).Select(g => (int?)g.id).FirstOrDefault() : null;
        if (hp != _hoverPause) { _hoverPause = hp; InvalidateVisual(); }
    }
}
