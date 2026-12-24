using System.Runtime.InteropServices;

namespace ArcsSim.Voice;

/// <summary>A saved point or path a command can name.</summary>
public sealed record VoiceItem(string Id, string Name, bool Numbered = true);

/// <summary>What a command needs to know to read its input.</summary>
public sealed class VoiceContext
{
    /// <summary>Metres in a distance said without a unit ("move forward 10").</summary>
    public double BareUnit = 0.01;
    public List<VoiceItem> Points = new(), Paths = new();
}

/// <summary>A command that was understood. Value: metres, degrees or percent; Item: the point or path.</summary>
public sealed record VoiceMatch(VoiceRow Row, VoiceAction Action, double? Value, VoiceItem Item, double Cost);

/// <summary>
/// The command table against what was heard. Strict on purpose: every word has to belong to the phrase, its input or the
/// polite words in <see cref="Fillers"/>, so "don't move forward" is not "move forward". Chinese is compared by sound
/// (pinyin in the Mandarin cells, jyutping in the Cantonese ones), because the recogniser mixes up characters that sound alike.
/// </summary>
public sealed class VoiceMatcher
{
    /// <summary>One way to say a row: words before the input, the input, words after it.</summary>
    sealed record Phrase(VoiceRow Row, VoiceAction Action, VoiceLang Lang, VoiceToken[] Before, bool Slot, VoiceToken[] After);

    public readonly List<VoiceRow> Rows;
    /// <summary>(row, what is wrong) of a table that can't be used.</summary>
    public readonly List<(int row, string what)> Problems = new();
    readonly List<Phrase> _phrases = new();

    const int MaxWays = 4000;
    static string SlotName(VoiceSlot s) => "{" + s.ToString().ToLowerInvariant() + "}";

    static readonly VoiceToken[][] Fillers = "please;the;a;by;uh;um;er;ok;okay;now;hey;robot;请;帮我;给我;一下;吧;啊;呀;呢;嗯;呃;了;麻烦;现在;往;向;朝;边;邊;唔該;唔该;幫我;同我;喇;啦;嘅;而家"
        .Split(';').Select(f => VoiceText.Tokens(f).ToArray()).ToArray();
    const double FillerCost = 0.01;

    public VoiceMatcher(List<VoiceRow> rows)
    {
        Rows = rows;
        for (int i = 0; i < rows.Count; i++)
        {
            var row = rows[i]; var act = VoiceTable.Get(row.Action);
            if (act == null) { Problems.Add((i, $"line {i + 1}: unknown action")); continue; }
            if (!row.On) continue;
            if (row.Value != "" && act.Slot is VoiceSlot.Distance or VoiceSlot.Angle or VoiceSlot.Percent && Fixed(row, act, new VoiceContext()) == null)
                Problems.Add((i, $"line {i + 1}: can't read the value \"{row.Value}\""));
            foreach (var (cell, lang) in new[] { (row.En, VoiceLang.En), (row.Zh, VoiceLang.Zh), (row.Yue, VoiceLang.Yue) })
                foreach (var phrase in cell.Split(';', '；', '\n').Select(p => p.Trim()).Where(p => p != ""))
                    try { Add(row, act, lang, phrase); }
                    catch (FormatException e) { Problems.Add((i, $"line {i + 1}, \"{phrase}\": {e.Message}")); }
        }
    }

    void Add(VoiceRow row, VoiceAction act, VoiceLang lang, string phrase)
    {
        int at = 0;
        var ways = Ways(phrase, ref at, 0);
        if (at < phrase.Length) throw new FormatException("a closing bracket too many");
        var slot = SlotName(act.Slot); var seen = new HashSet<string>();
        foreach (var way in ways)
        {
            if (!seen.Add(way)) continue;
            int open = way.IndexOf('{'), close = way.IndexOf('}');
            if (open < 0 && close < 0)
            {
                var t = VoiceText.Tokens(way).ToArray();
                if (t.Length == 0) { if (ways.Count == 1) throw new FormatException("no words"); throw new FormatException("needs a word that isn't optional"); }
                _phrases.Add(new(row, act, lang, t, false, Array.Empty<VoiceToken>()));
                continue;
            }
            if (open < 0 || close < open || way.IndexOf('{', open + 1) >= 0) throw new FormatException("one {…} at most");
            if (way[open..(close + 1)].Replace(" ", "").ToLowerInvariant() != slot)
                throw new FormatException(act.Slot == VoiceSlot.None ? "this action takes no {…}" : $"this action takes {slot}");
            var before = VoiceText.Tokens(way[..open]).ToArray(); var after = VoiceText.Tokens(way[(close + 1)..]).ToArray();
            if (before.Length + after.Length == 0) throw new FormatException("needs a word that isn't optional");
            _phrases.Add(new(row, act, lang, before, true, after));
            // the same words alone: the table's value, or "how far?"
            var alone = before.Concat(after).ToArray();
            if (seen.Add(way[..open] + " " + way[(close + 1)..])) _phrases.Add(new(row, act, lang, alone, false, Array.Empty<VoiceToken>()));
        }
    }

    /// <summary>Every way to read "[optional|or this] (one|of these) word".</summary>
    static List<string> Ways(string s, ref int i, int depth)
    {
        if (depth > 8) throw new FormatException("too many brackets inside each other");
        var all = new List<string>(); var cur = new List<string> { "" };
        while (i < s.Length)
        {
            char c = s[i];
            if (c is ']' or ')' or '）' or '】') break;
            i++;
            if (c == '|') { all.AddRange(cur); cur = new List<string> { "" }; continue; }
            if (c is '[' or '(' or '（' or '【')
            {
                bool optional = c is '[' or '【';
                var inner = Ways(s, ref i, depth + 1);
                if (i >= s.Length || (s[i] is ']' or '】') != optional) throw new FormatException("a bracket isn't closed");
                i++;
                if (optional) inner.Insert(0, "");
                if ((long)cur.Count * inner.Count > MaxWays) throw new FormatException("too many ways to say it: split it up");
                cur = cur.SelectMany(a => inner.Select(b => a + " " + b + " ")).ToList();
            }
            else for (int k = 0; k < cur.Count; k++) cur[k] += c;
        }
        all.AddRange(cur);
        return all;
    }

    // ------------------------------------------------------------------ matching
    /// <summary>The value typed in the table for a phrase without its input.</summary>
    static (double? v, VoiceItem item)? Fixed(VoiceRow row, VoiceAction act, VoiceContext cx)
    {
        if (act.Slot == VoiceSlot.None) return (null, null);
        if (row.Value == "") return null;
        return Read(act.Slot, CollectionsMarshal.AsSpan(VoiceText.Tokens(row.Value)), VoiceLang.En, cx, out _);
    }

    static (double? v, VoiceItem item)? Read(VoiceSlot slot, ReadOnlySpan<VoiceToken> t, VoiceLang lang, VoiceContext cx, out double cost)
    {
        cost = 0;
        double? v = null;
        switch (slot)
        {
            case VoiceSlot.Distance: v = VoiceNumbers.Length(t, cx.BareUnit, out cost); break;
            case VoiceSlot.Angle: v = VoiceNumbers.Angle(t, out cost); break;
            case VoiceSlot.Percent: v = VoiceNumbers.Percent(t); break;
            case VoiceSlot.Point: return Item(cx.Points, t, lang, out cost) is { } p ? (null, p) : null;
            case VoiceSlot.Path: return Item(cx.Paths, t, lang, out cost) is { } q ? (null, q) : null;
        }
        return v == null ? null : (v, null);
    }

    /// <summary>By name first; else by number: the one whose name is a word and that number ("Path 3"), else that place in the list.</summary>
    static VoiceItem Item(List<VoiceItem> items, ReadOnlySpan<VoiceToken> t, VoiceLang lang, out double cost)
    {
        cost = double.MaxValue; VoiceItem best = null; bool clash = false;
        var said = Simple(t.ToArray());
        foreach (var it in items)
        {
            var name = Simple(VoiceText.Tokens(it.Name));
            if (name.Count == 0 || Align(CollectionsMarshal.AsSpan(name), CollectionsMarshal.AsSpan(said), lang, 0) is not double c || c > Allowed(name.Count)) continue;
            if (c < cost - 0.02) { best = it; cost = c; clash = false; }
            else if (Math.Abs(c - cost) <= 0.02) clash = true;
        }
        if (best != null) return clash ? null : best;
        if (VoiceNumbers.Ordinal(t) is not int n) return null;
        cost = 0.15;
        var numbered = items.Where(i => i.Numbered).ToList();
        var named = numbered.Where(i => VoiceText.Tokens(i.Name) is { Count: >= 2 and <= 4 } x && x[^1].Num == n && x.Take(x.Count - 1).All(y => y.Num == null)).ToList();
        return named.Count == 1 ? named[0] : named.Count == 0 && n <= numbered.Count ? numbered[n - 1] : null;
    }

    /// <summary>For names: number words become numbers ("path one" = "Path 1"), signs don't count.</summary>
    static List<VoiceToken> Simple(IEnumerable<VoiceToken> t)
    {
        var a = t.Where(x => x.Text is not ("-" or "#" or "°" or "%")).ToArray(); var o = new List<VoiceToken>();
        for (int i = 0; i < a.Length;)
        {
            int j = a.Length;
            while (j > i && (a[i].Text is "a" || VoiceNumbers.Number(a.AsSpan(i, j - i)) == null)) j--;
            if (j == i) { o.Add(a[i++]); continue; }
            var v = VoiceNumbers.Number(a.AsSpan(i, j - i)).Value;
            o.Add(new(v.ToString(System.Globalization.CultureInfo.InvariantCulture), false, v)); i = j;
        }
        return o;
    }

    /// <summary>How much may be misheard: one near sound in a short phrase, more in a longer one.</summary>
    static double Allowed(int words) => 0.35 + 0.08 * Math.Max(0, words - 2);

    /// <summary>What it costs for `said` to be exactly these words, polite words aside; null = it isn't.</summary>
    static double? Align(ReadOnlySpan<VoiceToken> want, ReadOnlySpan<VoiceToken> said, VoiceLang lang, double filler = FillerCost)
    {
        const double No = double.MaxValue;
        if (want.Length > said.Length) return null;
        var d = new double[want.Length + 1, said.Length + 1];
        for (int i = 0; i <= want.Length; i++)
            for (int j = 0; j <= said.Length; j++)
            {
                double b = i == 0 && j == 0 ? 0 : No;
                if (i > 0 && j > 0 && d[i - 1, j - 1] < No && VoiceText.Distance(want[i - 1], said[j - 1], lang) is double x) b = Math.Min(b, d[i - 1, j - 1] + x);
                if (filler > 0)
                    foreach (var f in Fillers)
                        if (f.Length <= j && d[i, j - f.Length] < No && Same(f, said.Slice(j - f.Length, f.Length))) b = Math.Min(b, d[i, j - f.Length] + filler);
                d[i, j] = b;
            }
        return d[want.Length, said.Length] is var r && r < No ? r : null;
    }

    static bool Same(VoiceToken[] a, ReadOnlySpan<VoiceToken> b)
    {
        for (int i = 0; i < a.Length; i++) if (a[i].Text != b[i].Text) return false;
        return true;
    }

    /// <summary>The command in `text`, or why there is none.</summary>
    public (VoiceMatch match, string error) Match(string text, VoiceContext cx)
    {
        var said = VoiceText.Tokens(text).ToArray();
        if (said.Length == 0) return (null, "nothing was heard");
        var found = new List<VoiceMatch>(); VoiceSlot missing = VoiceSlot.None; bool unknown = false; VoiceSlot which = VoiceSlot.None;
        foreach (var p in _phrases)
        {
            int words = p.Before.Length + p.After.Length;
            if (!p.Slot)
            {
                if (Align(p.Before, said, p.Lang) is not double c || c > Allowed(words)) continue;
                if (Fixed(p.Row, p.Action, cx) is var (v, item)) found.Add(new(p.Row, p.Action, v, item, c));
                else if (p.Row.Value != "") { unknown = true; which = p.Action.Slot; }
                else missing = p.Action.Slot;
                continue;
            }
            for (int i = 0; i < said.Length; i++)
            {
                if (Align(p.Before, said.AsSpan(0, i), p.Lang) is not double a) continue;
                for (int j = i + 1; j <= said.Length; j++)
                {
                    if (Align(p.After, said.AsSpan(j), p.Lang) is not double b || a + b > Allowed(words)) continue;
                    if (Read(p.Action.Slot, said.AsSpan(i, j - i), p.Lang, cx, out var c) is not var (v, item)) { if (p.Action.Slot is VoiceSlot.Point or VoiceSlot.Path) { unknown = true; which = p.Action.Slot; } continue; }
                    if (a + b + c <= Allowed(words) + 0.2) found.Add(new(p.Row, p.Action, v, item, a + b + c));
                }
            }
        }
        var best = found.MinBy(f => f.Cost);

        // a stop word anywhere stops, whatever is said around it; only "pause" said clearly (暂停 has 停 in it) comes before it
        if (best is not { Action.Id: "stop" } && !(best is { Action.Id: "pause" } && best.Cost <= 2 * VoiceText.SameSound + 0.001))
            foreach (var p in _phrases.Where(p => p.Action.Id == "stop"))
                for (int i = 0; i + p.Before.Length <= said.Length; i++)
                    if (Align(p.Before, said.AsSpan(i, p.Before.Length), p.Lang, 0) is double c && c <= (p.Before.Length > 1 ? p.Before.Length * VoiceText.SameSound : 0) + 1e-9)
                        return (new(p.Row, p.Action, null, null, c), null);

        if (best == null)
            return (null, missing switch
            {
                VoiceSlot.Distance => "how far? Say a distance too", VoiceSlot.Angle => "how far? Say an angle too", VoiceSlot.Percent => "how fast? Say a percentage too",
                VoiceSlot.Point => "which point?", VoiceSlot.Path => "which path?",
                _ => unknown ? which == VoiceSlot.Point ? "no saved point with that name or number" : "no saved path with that name or number" : "no command like that",
            });
        // two readings that sound as close to what was said: neither
        var other = found.Where(f => f.Action != best.Action || f.Item?.Id != best.Item?.Id || Math.Abs((f.Value ?? 0) - (best.Value ?? 0)) > 1e-9).MinBy(f => f.Cost);
        if (other != null && other.Cost - best.Cost < 0.04) return (null, "that could mean two things: say it another way");
        // these act at once: no guessing
        if (best.Action.Id == "confirm" && best.Cost > 0.12) return (null, "no command like that");
        return (best, null);
    }
}
