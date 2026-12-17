using System.Runtime.CompilerServices;
using System.Text.Json.Nodes;
using System.Text.RegularExpressions;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.VisualTree;

namespace ArcsSim.Desktop;

/// <summary>
/// The menu bar's Language globe for the native window (the page's i18n_runtime.js): the app is written in English and this
/// swaps visible text for the chosen language from backend/wwwroot/i18n/&lt;code&gt;.json. Every TextBlock (labels, button
/// and menu captions, tool tips, combo items), text box hints and window titles go through it as they are set.
/// Lookup, in order: the whole string; the string with its numbers as {n}; templates with {s} (any text, translated
/// again); else its parts around " · ", line breaks and ": ". Not translated: names people give things (rows marked
/// with the "noi18n" class), text boxes' contents and the console.
/// </summary>
public static class I18n
{
    public static string Lang { get; private set; } = "en";
    static Dictionary<string, string> _exact = new();
    static Dictionary<string, (string v, char[] kinds)> _numeric = new();
    static List<(Regex re, char[] kinds, string v, int len)> _patterns = new();
    static HashSet<string> _skip = new();
    static readonly Regex Num = new(@"(?<![\d.])-?\d+(?:\.\d+)?");
    const string Slot = "\u0001";
    static readonly ConditionalWeakTable<AvaloniaObject, Rec> _recs = new();
    sealed class Rec { public string En, Shown; public double Font = double.NaN; public bool Hooked; }
    static bool _busy, _hooked;
    static readonly HashSet<string> BuiltInNames = new() { "Sim Arm Cursor", "Real Arm Cursor", "Robot Not Connected", "Sim Gimbal Cursor", "Real Gimbal Cursor", "Aubo Arm", "Primary target" };

    static string Norm(string s) => Regex.Replace(s ?? "", @"\s+", " ").Trim();

    public static IEnumerable<(string code, string name)> Languages()
    {
        yield return ("en", "English");
        if (!Directory.Exists(AppPaths.I18nDir)) yield break;
        foreach (var f in Directory.GetFiles(AppPaths.I18nDir, "*.json").OrderBy(x => x))
        {
            var code = System.IO.Path.GetFileNameWithoutExtension(f);
            yield return (code, code switch { "zh-CN" => "简体中文", "zh-TW" => "繁體中文", "ja" => "日本語", "ko" => "한국어", "de" => "Deutsch", "fr" => "Français", "es" => "Español", _ => code });
        }
    }

    /// <summary>Switch the whole app to `code` (English puts every text back).</summary>
    public static void Apply(string code)
    {
        Hook();
        JsonObject dict = null;
        if (code != "en")
        {
            var p = System.IO.Path.Combine(AppPaths.I18nDir, code + ".json");
            try { dict = File.Exists(p) ? JsonNode.Parse(File.ReadAllText(p)) as JsonObject : null; } catch (Exception e) { Log.Error("language " + code, e); }
            if (dict == null) code = "en";
        }
        Load(dict);
        Lang = code;
        foreach (var w in Windows()) Walk(w);
    }

    static IEnumerable<Window> Windows() =>
        (Application.Current?.ApplicationLifetime as Avalonia.Controls.ApplicationLifetimes.IClassicDesktopStyleApplicationLifetime)?.Windows ?? (IEnumerable<Window>)Array.Empty<Window>();

    static void Load(JsonObject dict)
    {
        _exact = new(); _numeric = new(); _patterns = new(); _skip = new();
        if (dict?["exact"] is not JsonObject ex) return;
        foreach (var (k0, v0) in ex)
        {
            var key = Norm(k0); var v = v0?.ToString() ?? "";
            if (key.Contains("{s}"))
            {
                var kinds = new List<char>();
                var re = Regex.Replace(Regex.Escape(key), @"\\\{([ns])}|\{([ns])}", m => { var k = m.Groups[1].Success ? m.Groups[1].Value[0] : m.Groups[2].Value[0]; kinds.Add(k); return k == 'n' ? @"(-?\d+(?:\.\d+)?)" : "(.+?)"; });
                _patterns.Add((new Regex("^" + re + "$"), kinds.ToArray(), v, key.Length));
            }
            else if (key.Contains("{n}"))
            {
                var kinds = new List<char>();
                var nk = Regex.Replace(key, @"\{n\}|" + Num, m => { kinds.Add(m.Value == "{n}" ? 'p' : 'l'); return Slot; });
                _numeric[nk] = (v, kinds.ToArray());
            }
            else _exact[key] = v;
        }
        _patterns.Sort((a, b) => b.len.CompareTo(a.len));
        if (dict["skip"] is JsonArray sk) foreach (var s in sk) _skip.Add(Norm(s?.ToString()));
    }

    static string Fill(string v, List<string> nums, List<string> texts)
    {
        int ni = 0, si = 0;
        return Regex.Replace(v, @"\{([ns])(\d*)\}", m =>
        {
            var list = m.Groups[1].Value == "n" ? nums : texts;
            int i = m.Groups[2].Value.Length > 0 ? int.Parse(m.Groups[2].Value) - 1 : (m.Groups[1].Value == "n" ? ni++ : si++);
            return i < list.Count ? list[i] : m.Value;
        });
    }

    /// <summary>The translation of one string, or null when there is none.</summary>
    public static string Tr(string raw, int depth = 0)
    {
        if (Lang == "en") return null;
        var t = Norm(raw);
        if (t.Length == 0 || !Regex.IsMatch(t, "[A-Za-z]{2}")) return null;
        if (t.StartsWith("↳ ")) { var rest = Tr(t[2..], depth + 1); return rest == null ? null : "↳ " + rest; }
        if (_skip.Contains(t)) return null;
        if (_exact.TryGetValue(t, out var v)) return v;
        var nums = Num.Matches(t).Select(m => m.Value).ToList();
        if (nums.Count > 0 && _numeric.TryGetValue(Num.Replace(t, Slot), out var hit))
            return Fill(hit.v, nums.Where((_, i) => i < hit.kinds.Length && hit.kinds[i] == 'p').ToList(), new());
        foreach (var p in _patterns)
        {
            var m = p.re.Match(t);
            if (!m.Success) continue;
            var ns = new List<string>(); var ss = new List<string>();
            for (int i = 0; i < p.kinds.Length; i++)
            {
                var g = m.Groups[i + 1].Value;
                if (p.kinds[i] == 'n') ns.Add(g); else ss.Add(depth < 3 ? Tr(g, depth + 1) ?? g : g);
            }
            return Fill(p.v, ns, ss);
        }
        if (depth < 3)
        {
            if (Regex.IsMatch(t, @"[.!?] [A-Z]"))
            {
                var parts = Regex.Split(t, @"(?<=[.!?]) (?=[A-Z])");
                var outp = parts.Select(x => Tr(x, depth + 1)).ToList();
                if (outp.Any(x => x != null)) return string.Join(outp.All(x => x != null) ? "" : " ", outp.Select((x, i) => x ?? parts[i]));
            }
            foreach (var sep in new[] { " · ", "\n", ": " })
            {
                if (!t.Contains(sep)) continue;
                var parts = t.Split(sep);
                var outp = parts.Select(x => Tr(x, depth + 1) ?? x).ToList();
                if (outp.Where((x, i) => x != parts[i]).Any()) return string.Join(sep == ": " ? "：" : sep, outp);
            }
        }
        return null;
    }

    /// <summary>The translated string, or the English one.</summary>
    public static string T(string s) => s == null ? null : Tr(s) ?? s;

    static void Hook()
    {
        if (_hooked) return;
        _hooked = true;
        TextBlock.TextProperty.Changed.AddClassHandler<TextBlock>((tb, _) => DoText(tb));
        TextBox.WatermarkProperty.Changed.AddClassHandler<TextBox>((tb, _) => DoProp(tb, TextBox.WatermarkProperty));
        Window.TitleProperty.Changed.AddClassHandler<Window>((w, _) => DoProp(w, Window.TitleProperty));
        Control.LoadedEvent.AddClassHandler<Control>((c, _) => { if (c is Window || c is Avalonia.Controls.Primitives.PopupRoot) Walk(c); else if (c is TextBlock tb) DoText(tb); });
    }

    static bool Skipped(Control c)
    {
        for (Visual v = c; v != null; v = v.GetVisualParent())
        {
            if (v is TextBox) return true;
            if (v is TextBlock { Name: "PART_InputGestureText" }) return true;
            if (v is StyledElement se && se.Classes.Contains("noi18n")) return !BuiltInNames.Contains(Norm((c as TextBlock)?.Text ?? "").Replace("↳ ", ""));
            if (v is Dialogs.ConsoleWindow) return true;
        }
        return false;
    }

    static void DoText(TextBlock tb) => DoProp(tb, TextBlock.TextProperty);

    static void DoProp(AvaloniaObject o, AvaloniaProperty<string> prop)
    {
        if (_busy) return;
        var cur = o.GetValue(prop) as string;
        _recs.TryGetValue(o, out var rec);
        if (rec != null && cur == rec.Shown && rec.Shown != null)
        {
            // ours: a language switch translates the English again
            var want = Lang == "en" ? rec.En : T(rec.En);
            if (want != cur) Set(o, prop, want, rec);
            else if (o is TextBlock t0) QueueFit(t0, rec);
            return;
        }
        if (string.IsNullOrEmpty(cur) || Lang == "en") { Drop(o, rec); return; }
        if (o is Control c && Skipped(c)) return;
        var outp = Tr(cur);
        if (outp == null) { Drop(o, rec); return; }
        rec ??= new Rec();
        if (!_recs.TryGetValue(o, out _)) _recs.Add(o, rec);
        rec.En = cur;
        Set(o, prop, outp, rec);
    }

    static void Drop(AvaloniaObject o, Rec rec)
    {
        if (rec == null) return;
        if (o is TextBlock tb && !double.IsNaN(rec.Font)) tb.FontSize = rec.Font;
        _recs.Remove(o);
    }

    static void Set(AvaloniaObject o, AvaloniaProperty<string> prop, string v, Rec rec)
    {
        rec.Shown = v;
        _busy = true;
        try { o.SetValue(prop, v); } finally { _busy = false; }
        if (o is TextBlock tb)
        {
            // a text that changes width after its row was laid out doesn't always widen the row: measure the
            // containers again
            for (Visual p = tb; p != null && p is not Window; p = p.GetVisualParent()) (p as Layoutable)?.InvalidateMeasure();
            QueueFit(tb, rec);
        }
    }

    // Shrink to fit: a translation wider than the room its English text had gets a smaller font (down to 60%), so
    // it isn't cut off. Wrapping text blocks are left alone (they grow downwards). English puts the font back.
    const double MinScale = 0.6;
    static readonly bool NoFit = Environment.GetEnvironmentVariable("ARCS_NOFIT") == "1";
    static void QueueFit(TextBlock tb, Rec rec)
    {
        if (double.IsNaN(rec.Font) && Lang == "en" || NoFit) return;
        Avalonia.Threading.Dispatcher.UIThread.Post(() => Fit(tb, rec), Avalonia.Threading.DispatcherPriority.Loaded);
        if (!rec.Hooked)
        {
            rec.Hooked = true;
            tb.SizeChanged += (_, _) => { if (_recs.TryGetValue(tb, out var r) && !_fitting) Fit(tb, r); };
        }
    }

    static bool _fitting;
    static void Fit(TextBlock tb, Rec rec)
    {
        if (_fitting) return;
        _fitting = true;
        try
        {
            if (Lang == "en" || tb.Text != rec.Shown)
            {
                if (!double.IsNaN(rec.Font)) { tb.FontSize = rec.Font; rec.Font = double.NaN; }
                return;
            }
            if (tb.TextWrapping != Avalonia.Media.TextWrapping.NoWrap || !tb.IsVisible) return;
            double baseSize = double.IsNaN(rec.Font) ? tb.FontSize : rec.Font;
            double room = Room(tb);
            if (room <= 4) return;
            var ft = new Avalonia.Media.FormattedText(tb.Text ?? "", System.Globalization.CultureInfo.CurrentUICulture, Avalonia.Media.FlowDirection.LeftToRight,
                new Avalonia.Media.Typeface(tb.FontFamily, tb.FontStyle, tb.FontWeight), baseSize, null);
            double need = ft.WidthIncludingTrailingWhitespace + tb.Padding.Left + tb.Padding.Right;
            double scale = need > room + 0.5 ? Math.Max(MinScale, room / need) : 1;
            double want = Math.Round(baseSize * scale * 2) / 2;
            if (scale < 1) { if (double.IsNaN(rec.Font)) rec.Font = baseSize; if (tb.FontSize != want) tb.FontSize = want; }
            else if (!double.IsNaN(rec.Font)) { tb.FontSize = rec.Font; rec.Font = double.NaN; }
        }
        catch { }
        finally { _fitting = false; }
    }

    /// <summary>Width the text block may use: the width its parent offered it when it was last measured, else (offered
    /// all it wants, as in a horizontal row) what the nearest containers that were offered a width have left from its
    /// left edge. Offered widths don't depend on the font size, so shrinking doesn't feed back into the room.</summary>
    static double Room(TextBlock tb)
    {
        double room = double.PositiveInfinity;
        var own = Avalonia.Layout.LayoutInformation.GetPreviousMeasureConstraint(tb);
        if (own is Size os && !double.IsInfinity(os.Width)) room = os.Width - tb.Margin.Left - tb.Margin.Right;
        if (!double.IsNaN(tb.Width)) room = Math.Min(room, tb.Width);
        if (!double.IsInfinity(tb.MaxWidth)) room = Math.Min(room, tb.MaxWidth);
        Visual v = tb.GetVisualParent();
        for (int i = 0; i < 8 && v != null; i++, v = v.GetVisualParent())
        {
            if (v is ScrollViewer || v is Avalonia.Controls.Presenters.ScrollContentPresenter || v is Window || v is Avalonia.Controls.Primitives.PopupRoot) break;
            if (v is not Avalonia.Layout.Layoutable l) continue;
            var c = Avalonia.Layout.LayoutInformation.GetPreviousMeasureConstraint(l);
            if (c is not Size cs || double.IsInfinity(cs.Width)) continue;
            var at = tb.TranslatePoint(new Point(0, 0), v);
            if (at == null) break;
            double pad = v is Avalonia.Controls.Primitives.TemplatedControl tc ? tc.Padding.Right + tc.BorderThickness.Right : v is Decorator d ? d.Padding.Right : 0;
            room = Math.Min(room, Math.Min(cs.Width, double.IsNaN(l.Width) ? cs.Width : l.Width) - l.Margin.Left - l.Margin.Right - at.Value.X - pad);
            break;
        }
        return double.IsInfinity(room) ? 0 : room;
    }

    static void Walk(Visual root)
    {
        if (root is Window w) DoProp(w, Window.TitleProperty);
        foreach (var v in root.GetSelfAndVisualDescendants())
        {
            if (v is TextBlock tb) DoText(tb);
            else if (v is TextBox tx) DoProp(tx, TextBox.WatermarkProperty);
        }
    }
}
