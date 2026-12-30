using System.Globalization;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Media;
using ArcsSim.Blocks;

namespace ArcsSim.Desktop.Controls;

/// <summary>Sizes, shapes and drawing of the blocks. Shapes say what fits where: stack blocks have a notch and a tab,
/// numbers are pills, conditions hexagons, speeds arrows, poses cut-corner boxes, joints slanted boxes.</summary>
public sealed partial class ProgramCanvas
{
    internal sealed class Piece { public ProgItem It; public double X, Y, W, H; public Node Child; public string Text; }
    internal sealed class Mouth { public string Key; public double X, Y, H; public List<Node> Nodes = new(); public JsonArray List; }
    internal sealed class Node
    {
        public JsonObject B; public ProgSpec Sp; public double X, Y, W, H, ResY;
        public List<Piece> Pieces = new(); public List<Mouth> Mouths = new();
        public string[] Res; public bool ResErr; public double ResH;
        public Node Parent; public string Slot;              // plugged into this input of Parent
        public JsonArray List; public int Index; public JsonObject Stack;   // or in this list (a stack's, or a mouth's)
        public string Id => ProgBlocks.Id(B);
        public Rect Rect => new(X, Y, W, H);
        public bool IsStack => Sp.Out is "stmt" or "hat";
    }

    const double Fs = 12, RowH = 22, Gap = 6, Indent = 14, FootH = 12, MouthMin = 24, NotchX = 14;
    static readonly Typeface Face = new(new FontFamily("Segoe UI, Inter, sans-serif"), FontStyle.Normal, FontWeight.SemiBold);
    static readonly Typeface FaceRes = new(new FontFamily("Consolas, Menlo, DejaVu Sans Mono, monospace"));
    readonly Dictionary<(string, double, uint, bool), FormattedText> _texts = new();

    FormattedText Txt(string s, IBrush br, double size = Fs, bool mono = false)
    {
        var key = (s, size, ((ISolidColorBrush)br).Color.ToUInt32(), mono);
        if (_texts.TryGetValue(key, out var t)) return t;
        if (_texts.Count > 3000) _texts.Clear();
        return _texts[key] = new FormattedText(s, CultureInfo.InvariantCulture, FlowDirection.LeftToRight, mono ? FaceRes : Face, size, br);
    }
    static double PadX(string o) => o switch { "bool" => 15, "joints" => 15, "path" => 13, "speed" => 12, "num" or "var" or "none" or "onoff" => 11, _ => 10 };
    static string Num(double v) => Math.Round(v, 4).ToString("0.####", CultureInfo.InvariantCulture);

    /// <summary>Words, cut short when they would make the block too wide.</summary>
    string Fit(string s, double max)
    {
        s = (s ?? "").Replace('\n', ' ');
        if (Txt(s, Brushes.White).Width <= max) return s;
        int n = s.Length; while (n > 1 && Txt(s[..n] + "…", Brushes.White).Width > max) n = n * 9 / 10;
        return s[..n] + "…";
    }

    /// <summary>What an empty input for an object asks for.</summary>
    static string Hint(string accepts) => accepts switch { "cam" => "camera", "look" => "cursor / gimbal", "aimat" => "target", "path" => "saved path", "point" => "pose / joints", _ => null };
    static bool Named(Node n) => n.Sp.Type is "saved" or "obj" or "path";

    string NameText(Node n, ProgItem it)
    {
        if (n.Sp.Type == "obj") return ObjectNames.GetValueOrDefault((n.B["ref"]?.ToString() ?? "").Split('#')[0]) is string on ? I18n.T(on) : I18n.T(n.B["label"]?.ToString() ?? "?");
        if (n.Sp.Type is "saved" or "path") return SavedNames.GetValueOrDefault(n.B["ref"]?.ToString() ?? "") ?? n.B["label"]?.ToString() ?? "?";
        return n.B[it.Key]?.ToString() ?? "";
    }

    /// <summary>A stored value of a Sim pose or Real pose block, in the block's unit.</summary>
    string ShowText(JsonObject b, string key)
    {
        if (!Kept.TryGetValue(ProgBlocks.Id(b) ?? "", out var v) || v.Length != 6 || ProgBlocks.Unset(b)) return "–";
        int i = Array.IndexOf(PoseKeys, key); bool deg = i > 2 && b["units"]?.ToString() != "rad";
        return (Math.Round(v[i] * (deg ? 180 / Math.PI : 1), deg ? 2 : 4) + 0.0).ToString(deg ? "0.##" : "0.####", System.Globalization.CultureInfo.InvariantCulture);
    }
    static readonly string[] PoseKeys = { "x", "y", "z", "rx", "ry", "rz" };

    Node Measure(JsonObject b)
    {
        var n = new Node { B = b, Sp = ProgBlocks.Get(ProgBlocks.Type(b)) };
        double pad = PadX(n.Sp.Out), y = n.Sp.Out == "hat" && n.Sp.Type != "ext" ? 12 : n.IsStack ? 6 : 3, w = 0;
        var rows = ProgBlocks.RowsOf(b); int heads = rows.Count - Math.Max(0, n.Sp.Bodies.Length - 1);   // the last rows stand between the mouths
        for (int i = 0; i < heads; i++) y += Row(rows[i], y);
        double Row(List<ProgItem> row, double y)
        {
            double x = pad, h = RowH; int first = n.Pieces.Count;
            foreach (var it in row)
            {
                var p = new Piece { It = it, X = x, H = 19 };
                switch (it.Kind)
                {
                    case "text": p.Text = I18n.T(it.Text); p.W = Txt(p.Text, Brushes.White).WidthIncludingTrailingWhitespace; break;
                    case "menu": p.Text = I18n.T(b[it.Key]?.ToString()); p.W = Txt(p.Text, Brushes.White).Width + 22; break;
                    case "name": p.Text = NameText(n, it); p.W = Math.Max(n.Sp.Type == "comment" ? 60 : 26, Txt(p.Text == "" ? I18n.T(it.Text) : p.Text, Brushes.White).Width + (Named(n) ? 0 : it.Variable ? 24 : 14)); break;
                    case "file": p.Text = b[it.Key]?.ToString() is { Length: > 0 } f ? Fit(System.IO.Path.GetFileName(f.Replace('\\', '/')), 220) : ""; p.W = Txt(p.Text == "" ? I18n.T(it.Text) : p.Text, Brushes.White).Width + 34; break;
                    case "units": p.W = 74; break;
                    case "here": p.W = 19; break;
                    case "show": p.Text = ShowText(b, it.Key); p.W = Math.Max(30, Txt(p.Text, Brushes.White).Width + 12); break;
                    case "slot":
                        if (ProgBlocks.Plugged(b, it.Key) is JsonObject c)
                        {
                            p.Child = Measure(c); p.Child.Parent = n; p.Child.Slot = it.Key; p.W = p.Child.W; p.H = p.Child.H;
                        }
                        else if (it.Texty) { p.Text = Fit(ProgBlocks.Text(ProgBlocks.SlotOf(b, it.Key)?["v"]), 260); p.W = Math.Max(it.Accepts == "arg" ? 34 : 56, Txt(p.Text, Dark).Width + 16); }
                        else if (it.Literal) { p.Text = Num(Runtime.Sim.Num(ProgBlocks.SlotOf(b, it.Key)?["v"]) ?? it.Def); p.W = Math.Max(30, Txt(p.Text, Dark).Width + 16); }
                        else if (Hint(it.Accepts) is string hint) p.W = Txt(I18n.T(hint), White60, 11).Width + 18;
                        else p.W = it.Accepts == "bool" ? 40 : 56;
                        break;
                }
                h = Math.Max(h, p.H + 4);
                x += p.W + Gap; n.Pieces.Add(p);
            }
            for (int i = first; i < n.Pieces.Count; i++) n.Pieces[i].Y = y + (h - n.Pieces[i].H) / 2;
            w = Math.Max(w, x - Gap + pad);
            return h;
        }
        // the rad / deg switch sits at the top right
        if (n.Pieces.FirstOrDefault(p => p.It.Kind == "units") is Piece un) un.X = w - pad - un.W + 4;
        // the result line(s)
        if (Results.TryGetValue(n.Id ?? "", out var r)) { n.Res = I18n.T(r.text).Split('\n'); n.ResErr = r.err; }
        int lines = Math.Max(n.Res?.Length ?? 0, !n.Sp.Result || n.Id == "" ? 0 : n.Sp.Out == "speed" ? 1 : 2);
        if (lines > 0)
        {
            n.ResY = y + 1; n.ResH = lines * 13 + 4; y += n.ResH + 3;
            if (n.Res != null) w = Math.Max(w, n.Res.Max(s => Txt(s, Brushes.White, 10.5, true).Width) + 2 * pad + 22);
        }
        y += n.IsStack ? 5 : 3;
        if (n.IsStack) w = Math.Max(w, 74);
        for (int k = 0; k < n.Sp.Bodies.Length; k++)
        {
            var m = new Mouth { Key = n.Sp.Bodies[k], X = Indent, Y = y, List = b[n.Sp.Bodies[k]] as JsonArray };
            double my = y;
            for (int i = 0; m.List != null && i < m.List.Count; i++)
            {
                var c = Measure((JsonObject)m.List[i]);
                c.X = Indent; c.Y = my; c.List = m.List; c.Index = i; my += c.H; m.Nodes.Add(c);
            }
            m.H = Math.Max(MouthMin, my - y); y += m.H; if (k < n.Sp.Bodies.Length - 1) y += Row(rows[heads + k], y); else y += FootH;
            n.Mouths.Add(m);
        }
        n.W = Math.Ceiling(w); n.H = Math.Ceiling(y);
        return n;
    }

    /// <summary>From positions within the block to positions in the workspace.</summary>
    static void Place(Node n, double x, double y)
    {
        n.X = x; n.Y = y; n.ResY += y;
        foreach (var p in n.Pieces) { p.X += x; p.Y += y; if (p.Child != null) Place(p.Child, p.X, p.Y); }
        foreach (var m in n.Mouths) { m.X += x; m.Y += y; foreach (var c in m.Nodes) Place(c, c.X + x, c.Y + y); }
    }

    List<Node> Chain(JsonArray blocks, double x, double y, JsonObject stack = null)
    {
        var o = new List<Node>();
        for (int i = 0; i < blocks.Count; i++)
        {
            var n = Measure((JsonObject)blocks[i]); n.List = blocks; n.Index = i; n.Stack = stack;
            Place(n, x, y); y += n.H; o.Add(n);
        }
        return o;
    }

    static IEnumerable<Node> Walk(IEnumerable<Node> nodes)
    {
        foreach (var n in nodes)
        {
            yield return n;
            foreach (var p in n.Pieces) if (p.Child != null) foreach (var c in Walk(new[] { p.Child })) yield return c;
            foreach (var m in n.Mouths) foreach (var c in Walk(m.Nodes)) yield return c;
        }
    }

    // ------------------------------------------------------------------ shapes
    static Geometry Poly(params (double x, double y)[] pts)
    {
        var g = new StreamGeometry();
        using var c = g.Open();
        c.BeginFigure(new Point(pts[0].x, pts[0].y), true);
        foreach (var (x, y) in pts.Skip(1)) c.LineTo(new Point(x, y));
        c.EndFigure(true);
        return g;
    }

    static Geometry ValueShape(string kind, Rect r)
    {
        double x = r.X, y = r.Y, X = r.Right, Y = r.Bottom, h = r.Height;
        switch (kind)
        {
            case "bool": { double c = Math.Min(h / 2, 11); return Poly((x + c, y), (X - c, y), (X, y + c), (X, Y - c), (X - c, Y), (x + c, Y), (x, Y - c), (x, y + c)); }
            case "speed": { double c = Math.Min(h / 2, 9); return Poly((x, y), (X - c, y), (X, y + h / 2), (X - c, Y), (x, Y), (x + c * 0.6, y + h / 2)); }
            case "pose": { const double c = 6; return Poly((x + c, y), (X, y), (X, Y - c), (X - c, Y), (x, Y), (x, y + c)); }
            case "joints": { const double c = 8; return Poly((x + c, y), (X, y), (X - c, Y), (x, Y)); }
            case "path": { const double c = 7; return Poly((x + c, y), (X - c, y), (X, Y), (x, Y)); }
            case "obj" or "cam" or "look" or "aimat": return new RectangleGeometry(r, Math.Min(h / 2, 8), Math.Min(h / 2, 8));
            case "num" or "var" or "none" or "onoff": return new RectangleGeometry(r, Math.Min(h / 2, 11), Math.Min(h / 2, 11));
            default: return new RectangleGeometry(r, 4, 4);
        }
    }

    static Geometry StackShape(Node n)
    {
        double x = n.X, y = n.Y, X = n.X + n.W, Y = n.Y + n.H; const double r = 4;
        var g = new StreamGeometry();
        using var c = g.Open();
        void L(double a, double b) => c.LineTo(new Point(a, b));
        void Tab(double ox, double oy, bool right)
        {
            var p = new[] { (ox + NotchX, oy), (ox + NotchX + 4, oy + 4), (ox + NotchX + 12, oy + 4), (ox + NotchX + 16, oy) };
            foreach (var (a, b) in right ? p : p.Reverse()) L(a, b);
        }
        if (n.Sp.Type == "ext") { c.BeginFigure(new Point(x, y), true); L(X, y); }
        else if (ProgBlocks.Ends(n.Sp.Type)) { c.BeginFigure(new Point(x, y), true); Tab(x, y, true); L(X, y); L(X, Y); L(x, Y); c.EndFigure(true); return g; }
        else if (n.Sp.Out == "hat")
        {
            c.BeginFigure(new Point(x, y + 10), true);
            c.CubicBezierTo(new Point(x + 14, y - 3), new Point(x + 52, y - 3), new Point(x + 68, y + 8));
            L(X - r, y + 8); L(X, y + 8 + r);
        }
        else { c.BeginFigure(new Point(x, y + r), true); L(x + r, y); Tab(x, y, true); L(X - r, y); L(X, y + r); }
        foreach (var m in n.Mouths)
        {
            L(X, m.Y - r); L(X - r, m.Y); Tab(m.X, m.Y, false); L(m.X, m.Y); L(m.X, m.Y + m.H); L(X - r, m.Y + m.H); L(X, m.Y + m.H + r);
        }
        L(X, Y - r); L(X - r, Y); Tab(x, Y, false); L(x + r, Y); L(x, Y - r);
        c.EndFigure(true);
        return g;
    }

    /// <summary>The arrow from a split block's side to its thread, or from an extend block's foot to the top of its column.</summary>
    static void DrawLink(DrawingContext g, Node a, Node b)
    {
        var c = Color.Parse(a.Sp.Color); byte Up(byte v) => (byte)(v + (255 - v) * 0.35);
        var br = new SolidColorBrush(Color.FromRgb(Up(c.R), Up(c.G), Up(c.B))); var pen = new Pen(br, 2.5, lineCap: PenLineCap.Round);
        Point s, e, s2, e2; Vector dir;
        if (a.Sp.Type == "extend")
        {
            s = new Point(a.X + a.W / 2, a.Y + a.H); e = new Point(b.X + b.W / 2, b.Y - 2); dir = new Vector(0, 1);
            double k = Math.Clamp(Math.Abs(e.Y - s.Y) / 2 + Math.Abs(e.X - s.X) / 5, 40, 160); s2 = s + dir * k; e2 = e - dir * k;
        }
        else
        {
            s = new Point(a.X + a.W, a.Y + a.H / 2); bool left = b.X > s.X + 20;
            e = left ? new Point(b.X - 2, b.Y + b.H / 2 + 2) : new Point(b.X + b.W / 2, b.Y - 2); dir = left ? new Vector(1, 0) : new Vector(0, 1);
            double k = Math.Clamp((Math.Abs(e.X - s.X) + Math.Abs(e.Y - s.Y)) / 2.5, 30, 160); s2 = s + new Vector(k, 0); e2 = e - dir * k;
        }
        var line = new StreamGeometry();
        using (var o = line.Open()) { o.BeginFigure(s, false); o.CubicBezierTo(s2, e2, e - dir * 7); o.EndFigure(false); }
        g.DrawGeometry(null, pen, line);
        var side = new Vector(-dir.Y, dir.X) * 5.5; var back = e - dir * 10;
        g.DrawGeometry(br, null, Poly((e.X, e.Y), (back.X + side.X, back.Y + side.Y), (back.X - side.X, back.Y - side.Y)));
    }

    static Geometry Shape(Node n) => n.IsStack ? StackShape(n) : ValueShape(n.Sp.Out, n.Rect);

    // ------------------------------------------------------------------ drawing
    static readonly IBrush Dark = B("#1e1e1e"), LitB = B("#e2e2e2"), HoleB = B("#50000000"), ResB = B("#66000000"), ResTxt = B("#e8f4ff"), WarnTxt = B("#dfbf55"), ErrB = B("#8e1f1f"), White60 = B("#a0ffffff");
    static SolidColorBrush B(string c) => new(Color.Parse(c));
    static readonly Dictionary<string, (IBrush fill, IPen edge)> _cols = new();
    static (IBrush fill, IPen edge) Col(string hex)
    {
        if (_cols.TryGetValue(hex, out var v)) return v;
        var c = Color.Parse(hex);
        return _cols[hex] = (new SolidColorBrush(c), new Pen(new SolidColorBrush(Color.FromRgb((byte)(c.R * 0.62), (byte)(c.G * 0.62), (byte)(c.B * 0.62))), 1));
    }
    static readonly IPen SelPen = new Pen(Brushes.White, 2), RunPen = new Pen(B("#dfbf55"), 3), ErrPen = new Pen(B("#ff4d4d"), 2.5), SnapPen = new Pen(B("#ffffff"), 2.5);

    static readonly IPen FolderPen = new Pen(Brushes.White, 1.2);
    static readonly IPen RefreshPen = new Pen(Brushes.White, 1.8);
    static readonly IBrush SimMark = Brush.Parse("#5791db"), RealMark = Brush.Parse("#d98a45");
    static readonly IPen MarkPen = new Pen(Brush.Parse("#a0ffffff"), 1);
    static readonly Geometry RefreshArc = Geometry.Parse("M 3.6,-3.1 A 4.8,4.8 0 1 0 4.8,0.8"), RefreshTip = Geometry.Parse("M 6,-6.2 L 6,-0.9 L 0.9,-2.6 Z");

    void DrawNode(DrawingContext g, Node n, bool palette = false)
    {
        var (fill, edge) = Col(n.Sp.Color);
        var shape = Shape(n);
        g.DrawGeometry(fill, edge, shape);
        foreach (var p in n.Pieces)
        {
            var r = new Rect(p.X, p.Y, p.W, p.H);
            void Center(FormattedText t, double left) => g.DrawText(t, new Point(left, p.Y + (p.H - t.Height) / 2));
            switch (p.It.Kind)
            {
                case "text": Center(Txt(p.Text, Brushes.White), p.X); break;
                case "menu":
                    g.DrawRectangle(HoleB, null, r, 4, 4); Center(Txt(p.Text, Brushes.White), p.X + 6);
                    g.DrawGeometry(Brushes.White, null, Poly((r.Right - 13, r.Center.Y - 2), (r.Right - 5, r.Center.Y - 2), (r.Right - 9, r.Center.Y + 3)));
                    break;
                case "name":
                    if (Named(n)) { Center(Txt(p.Text, Brushes.White), p.X); break; }
                    g.DrawRectangle(HoleB, null, r, 4, 4);
                    Center(p.Text == "" ? Txt(I18n.T(p.It.Text), White60) : Txt(p.Text, Brushes.White), p.X + 7);
                    if (p.It.Variable) g.DrawGeometry(Brushes.White, null, Poly((r.Right - 13, r.Center.Y - 2), (r.Right - 5, r.Center.Y - 2), (r.Right - 9, r.Center.Y + 3)));
                    break;
                case "file":
                    g.DrawRectangle(HoleB, null, r, 4, 4);
                    g.DrawGeometry(null, FolderPen, new PolylineGeometry(new[] { new Point(r.X + 6, r.Y + 14), new Point(r.X + 6, r.Y + 5), new Point(r.X + 10, r.Y + 5), new Point(r.X + 12, r.Y + 7), new Point(r.X + 18, r.Y + 7), new Point(r.X + 18, r.Y + 14), new Point(r.X + 6, r.Y + 14) }, false));
                    Center(p.Text == "" ? Txt(I18n.T(p.It.Text), White60) : Txt(p.Text, Brushes.White), p.X + 24);
                    break;
                case "here":
                    g.DrawRectangle(n.Sp.Type == "real_pose" ? RealMark : SimMark, MarkPen, r, 5, 5);   // the app's colours of the two arms
                    using (g.PushTransform(Matrix.CreateTranslation(r.Center.X, r.Center.Y))) { g.DrawGeometry(null, RefreshPen, RefreshArc); g.DrawGeometry(Brushes.White, null, RefreshTip); }
                    break;
                case "show": g.DrawRectangle(HoleB, null, r, 4, 4); Center(Txt(p.Text, Brushes.White), p.X + 6); break;
                case "units":
                {
                    bool deg = n.B["units"]?.ToString() != "rad";
                    var a = Txt("rad", deg ? White60 : Brushes.White, 10); var b = Txt("deg", deg ? Brushes.White : White60, 10);
                    g.DrawText(a, new Point(p.X, p.Y + (p.H - a.Height) / 2));
                    var sw = new Rect(p.X + 22, p.Y + 4, 24, 12);
                    g.DrawRectangle(HoleB, null, sw, 6, 6); g.DrawEllipse(Brushes.White, null, new Point(deg ? sw.Right - 6 : sw.X + 6, sw.Center.Y), 4.5, 4.5);
                    g.DrawText(b, new Point(sw.Right + 4, p.Y + (p.H - b.Height) / 2));
                    break;
                }
                case "slot":
                    if (p.Child != null) { DrawNode(g, p.Child, palette); break; }
                    g.DrawGeometry(p.It.Literal ? LitB : HoleB, null, ValueShape(p.It.Accepts, r));
                    if (p.It.Texty) Center(Txt(p.Text, Dark), p.X + 7);
                    else if (p.It.Literal) { var t = Txt(p.Text, Dark); Center(t, p.X + (p.W - t.Width) / 2); }
                    else if (Hint(p.It.Accepts) is string hint) Center(Txt(I18n.T(hint), White60, 11), p.X + 9);
                    break;
            }
        }
        if (n.ResH > 0)
        {
            double pad = PadX(n.Sp.Out);
            g.DrawRectangle(n.ResErr ? ErrB : ResB, null, new Rect(n.X + pad - 3, n.ResY, n.W - 2 * pad + 6, n.ResH), 3, 3);
            for (int i = 0; i < (n.Res?.Length ?? 0); i++)
                g.DrawText(Txt((i == 0 && !n.ResErr && n.Sp.Result && !n.Res[0].StartsWith('⚠') ? "= " : "") + n.Res[i], n.ResErr ? Brushes.White : n.Res[0].StartsWith('⚠') ? WarnTxt : ResTxt, 10.5, true), new Point(n.X + pad + 2, n.ResY + 2 + i * 13));
        }
        foreach (var m in n.Mouths) foreach (var c in m.Nodes) DrawNode(g, c, palette);
        if (palette) return;
        var pen = RunBlocks.Contains(n.Id) ? RunPen : n.Id == ErrBlock ? ErrPen : n.Id == Selected ? SelPen : null;
        if (pen != null) g.DrawGeometry(null, pen, shape);
    }
}
