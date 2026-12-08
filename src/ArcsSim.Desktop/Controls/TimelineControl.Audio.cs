using System.Globalization;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Media;
using ArcsSim.Audio;

namespace ArcsSim.Desktop.Controls;

/// <summary>Audio tracks (rows of kind "audio"): each clip is a block with its file's waveform, like an editor's audio
/// clip. Drag the block to move it (also onto another audio track), drag its ends to trim; right-click for copy /
/// paste / delete. The name column has + (add an .mp3 at the playhead) and ✕ (remove the track).</summary>
public partial class TimelineControl
{
    public event Action<JsonObject> AudioAction;   // /api/audio body
    public event Action<string> AudioAddFile;      // track id: pick an .mp3 for the playhead
    public bool AudioClipboard;

    bool IsAudioRow(int r) => r >= 0 && r < Rows.Count && Rows[r]["kind"]?.ToString() == "audio";
    Rect AudioDel(int r) => new(NamesW - 34, RowY(r + 1) + RowH(r + 1) / 2 - 8, 16, 16);
    Rect AudioPlus(int r) => new(NamesW - 56, RowY(r + 1) + RowH(r + 1) / 2 - 8, 16, 16);

    IEnumerable<JsonObject> AudioClips(int r) => (Rows[r]["clips"] as JsonArray ?? new()).OfType<JsonObject>();

    // drag state: (row, clip id, what: "move" / "left" / "right", pointer x at press, clip json at press)
    (int row, string cid, string what, double x0, JsonObject c0)? _aud;
    double _audDx; int _audRow; bool _audMoved;

    Rect ClipBlock(int r, JsonObject c, double dt = 0, double dStart = 0, double dLen = 0)
    {
        double t = N(c["t"]) + dt, len = Math.Max(0.05, N(c["len"]) + dLen);
        double y = RowY(r + 1);
        return new Rect(TimeToX(t), y + 3, Math.Max(4, len * Pps), RowH(r + 1) - 6);
    }

    /// <summary>The clip's rectangle as drawn now (with a drag in progress applied).</summary>
    Rect ClipNow(int r, JsonObject c)
    {
        if (_aud is not { } ad || ad.cid != c["id"]?.ToString()) return ClipBlock(r, c);
        var (what, c0) = (ad.what, ad.c0);
        double dt = _audDx / Pps;
        double dur = N(c0["dur"]), start = N(c0["start"]), len = N(c0["len"]);
        switch (what)
        {
            case "move": return ClipBlock(_audRow, c0, Math.Max(-N(c0["t"]), dt));
            case "right": return ClipBlock(r, c0, 0, 0, Math.Clamp(dt, 0.05 - len, dur - start - len));
            default:
                double ds = Math.Clamp(dt, -start, len - 0.05); ds = Math.Max(ds, -N(c0["t"]));
                return new Rect(TimeToX(N(c0["t"]) + ds), RowY(r + 1) + 3, Math.Max(4, (len - ds) * Pps), RowH(r + 1) - 6);
        }
    }

    void DrawAudioRow(DrawingContext ctx, int r)
    {
        var accent = C("#4fb3a9");
        foreach (var c in AudioClips(r))
        {
            if (_aud is { } ad && ad.cid == c["id"]?.ToString() && ad.what == "move") continue;   // drawn on its target row
            DrawClip(ctx, r, c, ClipNow(r, c), accent);
        }
        if (_aud is { what: "move" } md && _audRow == r) DrawClip(ctx, r, md.c0, ClipNow(r, md.c0), accent);
    }

    void DrawClip(DrawingContext ctx, int r, JsonObject c, Rect rc, Color accent)
    {
        if (rc.Right < LanesX || rc.X > Bounds.Width) return;
        bool sel = SelRowOid == Rows[r]["oid"]?.ToString() && _selClip == c["id"]?.ToString();
        ctx.DrawRectangle(new SolidColorBrush(C("#1f4a46")), new Pen(new SolidColorBrush(sel ? C("#ffd84a") : accent), sel ? 2 : 1), rc, 3, 3);
        using (ctx.PushClip(rc.Deflate(1)))
        {
            // waveform: peaks of the part of the file this clip plays
            var info = AudioFile.Get(c["path"]?.ToString(), () => Avalonia.Threading.Dispatcher.UIThread.Post(InvalidateVisual));
            double start = N(c["start"]), len = N(c["len"]);
            if (_aud is { what: "left" } la && la.cid == c["id"]?.ToString())
            {
                double ds = Math.Clamp(_audDx / Pps, -N(la.c0["start"]), N(la.c0["len"]) - 0.05); ds = Math.Max(ds, -N(la.c0["t"]));
                start = N(la.c0["start"]) + ds;
            }
            double mid = rc.Y + 12 + (rc.Height - 12) / 2, half = (rc.Height - 14) / 2;
            if (info.Ready && info.Peaks.Length > 0)
            {
                // scaled to the file's loudest peak, so quiet files still read
                info.Max = info.Max > 0 ? info.Max : Math.Max(0.05f, info.Peaks.Max());
                half /= info.Max;
                var geo = new StreamGeometry();
                using (var g = geo.Open())
                {
                    double x0 = Math.Max(rc.X, LanesX), x1 = Math.Min(rc.Right, Bounds.Width);
                    for (double x = Math.Floor(x0); x <= x1; x += 1)
                    {
                        double ta = start + (x - rc.X) / Pps, tb = ta + 1 / Pps;
                        int ia = (int)(ta * AudioInfo.PeaksPerSecond), ib = Math.Max(ia + 1, (int)Math.Ceiling(tb * AudioInfo.PeaksPerSecond));
                        float pk = 0;
                        for (int i = Math.Max(0, ia); i < Math.Min(info.Peaks.Length, ib); i++) pk = Math.Max(pk, info.Peaks[i]);
                        double hgt = Math.Max(0.5, pk * half);
                        g.BeginFigure(new Point(x + 0.5, mid - hgt), false); g.LineTo(new Point(x + 0.5, mid + hgt)); g.EndFigure(false);
                    }
                }
                ctx.DrawGeometry(null, new Pen(new SolidColorBrush(accent), 1), geo);
            }
            else
            {
                var wait = new FormattedText(info.Error ?? "reading…", CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 10, new SolidColorBrush(C("#8fb8b3")));
                ctx.DrawText(wait, new Point(rc.X + 6, mid - wait.Height / 2));
            }
            var name = new FormattedText(c["name"]?.ToString() ?? "audio", CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 10, new SolidColorBrush(C("#d8f0ed")));
            ctx.DrawText(name, new Point(Math.Max(rc.X, LanesX) + 5, rc.Y + 1));
        }
        // trim handles
        var hb = new SolidColorBrush(accent, 0.8);
        ctx.FillRectangle(hb, new Rect(rc.X, rc.Y, 3, rc.Height));
        ctx.FillRectangle(hb, new Rect(rc.Right - 3, rc.Y, 3, rc.Height));
    }

    void DrawAudioName(DrawingContext ctx, int r, double y)
    {
        var tn = new FormattedText("♪ " + (Rows[r]["name"]?.ToString() ?? "Audio"), CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 11, new SolidColorBrush(C("#8fd8cf")));
        using (ctx.PushClip(new Rect(0, y, NamesW - 62, RowH(r + 1)))) ctx.DrawText(tn, new Point(10, y + RowH(r + 1) / 2 - tn.Height / 2));
        PlusButton(ctx, AudioPlus(r), C(!Locked ? "#3a8f86" : "#2f4442"));
        GlyphButton(ctx, AudioDel(r), C("#3a3b42"), "✕");
    }

    bool AudioNamePressed(Point p)
    {
        for (int r = 0; r < Rows.Count; r++)
        {
            if (!IsAudioRow(r)) continue;
            var id = Rows[r]["oid"]?.ToString();
            if (AudioPlus(r).Inflate(3).Contains(p)) { if (!Locked) AudioAddFile?.Invoke(id); return true; }
            if (AudioDel(r).Inflate(3).Contains(p)) { if (!Locked) AudioAction?.Invoke(new JsonObject { ["act"] = "remove_track", ["track"] = id }); return true; }
        }
        return false;
    }

    string _selClip;

    (JsonObject c, string part)? AudioHit(int r, Point p)
    {
        foreach (var c in AudioClips(r).Reverse())
        {
            var rc = ClipBlock(r, c);
            if (!rc.Inflate(new Thickness(3, 0)).Contains(p)) continue;
            string part = p.X <= rc.X + 6 ? "left" : p.X >= rc.Right - 6 ? "right" : "move";
            return (c, part);
        }
        return null;
    }

    bool AudioPressed(int r, Point p, PointerPoint pt, PointerPressedEventArgs e)
    {
        if (!IsAudioRow(r)) return false;
        var id = Rows[r]["oid"]?.ToString();
        var hit = AudioHit(r, p);
        if (hit is { } h0) { SelRowOid = id; _selClip = h0.c["id"]?.ToString(); }
        if (pt.Properties.IsRightButtonPressed) { ShowAudioMenu(id, hit?.c, XToTime(p.X)); InvalidateVisual(); return true; }
        if (hit is { } h1 && !Locked)
        {
            _aud = (r, h1.c["id"]?.ToString(), h1.part, p.X, (JsonObject)h1.c.DeepClone());
            _audDx = 0; _audRow = r; _audMoved = false;
            e.Pointer.Capture(this);
        }
        else if (hit == null) { _selClip = null; PlayheadSet?.Invoke(Math.Max(0, SnapT(XToTime(p.X)))); }
        InvalidateVisual();
        return true;
    }

    bool AudioMoved(Point p)
    {
        if (_aud is not { } ad) return false;
        var (what, x0, c0) = (ad.what, ad.x0, ad.c0);
        double dx = p.X - x0;
        if (Math.Abs(dx) > 3) _audMoved = true;
        if (!_audMoved) return true;
        // snap the edge being moved to the grid
        double edge = what switch { "right" => N(c0["t"]) + N(c0["len"]), _ => N(c0["t"]) };
        double snapped = SnapT(edge + dx / Pps);
        _audDx = (snapped - edge) * Pps;
        if (what == "move" && RowAt(p) is int rr && IsAudioRow(rr)) _audRow = rr;
        InvalidateVisual();
        return true;
    }

    bool AudioReleased(PointerReleasedEventArgs e)
    {
        if (_aud is not { } ad) return false;
        var (r, cid, what, c0) = (ad.row, ad.cid, ad.what, ad.c0);
        _aud = null; e.Pointer.Capture(null);
        if (_audMoved)
        {
            var track = Rows[r]["oid"]?.ToString();
            double dt = _audDx / Pps;
            var body = what switch
            {
                "move" => new JsonObject { ["act"] = "move_clip", ["track"] = track, ["clip"] = cid, ["t"] = Math.Max(0, N(c0["t"]) + dt), ["to_track"] = Rows[_audRow]["oid"]?.ToString() },
                "right" => new JsonObject { ["act"] = "trim", ["track"] = track, ["clip"] = cid, ["len"] = N(c0["len"]) + dt },
                _ => new JsonObject { ["act"] = "trim", ["track"] = track, ["clip"] = cid, ["start"] = N(c0["start"]) + dt },
            };
            AudioAction?.Invoke(body);
        }
        _audDx = 0;
        InvalidateVisual();
        return true;
    }

    void ShowAudioMenu(string track, JsonObject clip, double t)
    {
        var menu = new ContextMenu();
        MenuItem Item(string text, JsonObject body, bool on = true)
        {
            var m = new MenuItem { Header = text, IsEnabled = on && !Locked };
            m.Click += (_, _) => AudioAction?.Invoke(body);
            return m;
        }
        string cid = clip?["id"]?.ToString();
        menu.Items.Add(Item("Copy", new JsonObject { ["act"] = "copy", ["track"] = track, ["clip"] = cid }, clip != null));
        menu.Items.Add(Item("Cut", new JsonObject { ["act"] = "cut", ["track"] = track, ["clip"] = cid }, clip != null));
        menu.Items.Add(Item("Paste", new JsonObject { ["act"] = "paste", ["track"] = track, ["t"] = Math.Max(0, SnapT(t)) }, AudioClipboard));
        menu.Items.Add(Item("Delete", new JsonObject { ["act"] = "delete", ["track"] = track, ["clip"] = cid }, clip != null));
        menu.Items.Add(new Separator());
        var add = new MenuItem { Header = "Add .mp3 at the playhead…", IsEnabled = !Locked };
        add.Click += (_, _) => AudioAddFile?.Invoke(track);
        menu.Items.Add(add);
        menu.PlacementTarget = this; menu.Placement = Avalonia.Controls.PlacementMode.Pointer;
        menu.Open(this);
    }

    /// <summary>The audio track under a point (for dropping files), or null.</summary>
    public string AudioTrackAt(Point p) => RowAt(p) is int r && IsAudioRow(r) ? Rows[r]["oid"]?.ToString() : null;
}
