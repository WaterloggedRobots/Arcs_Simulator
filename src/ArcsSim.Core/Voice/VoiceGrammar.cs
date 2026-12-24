using System.Text.RegularExpressions;

namespace ArcsSim.Voice;

/// <summary>The command that fits a recording best. Loss: how much less likely it is than whatever the model would have written
/// freely, per piece of it (0 = the same).</summary>
public sealed record VoiceGuess(string Text, string Language, double Loss);

/// <summary>
/// The command table as a net of everything that can be said, held against the speech model's likelihoods. Free dictation has to
/// pick among all words and writes "control S" for "control sim"; here only what the table knows can come out, so the same
/// sound is taken for the command it is nearest to. How near it has to be is <see cref="MaxLoss"/>: speech that is no command
/// must stay none. What comes out is text again, read by <see cref="VoiceMatcher"/> like a typed one.
/// </summary>
public sealed class VoiceGrammar
{
    /// <summary>Above this it isn't taken for a command. Other: when the model was told a language instead of finding it itself, which
    /// makes it see that language in anything, noise too. Both set with recorded commands, sentences and noise.</summary>
    public const double MaxLoss = 3, MaxLossOther = 0.5;

    readonly struct Arc { public readonly int From, To, Piece, Word; public readonly float Cost; public Arc(int f, int t, int p, int w, float c) { From = f; To = t; Piece = p; Word = w; Cost = c; } }

    readonly SpeechModel _model;
    readonly List<Arc> _build = new(); readonly List<string> _words = new() { "" };
    readonly HashSet<int> _ends = new();
    readonly Arc[] _arcs; readonly int[] _final; int _nodes = 1;

    // ------------------------------------------------------------------ the net
    static readonly string[] One = "one two three four five six seven eight nine".Split(' '), Teen = "ten eleven twelve thirteen fourteen fifteen sixteen seventeen eighteen nineteen".Split(' '),
        Ten = "twenty thirty forty fifty sixty seventy eighty ninety".Split(' '), HanDigit = "一 二 三 四 五 六 七 八 九".Split(' ');
    static readonly string[] EnLength = { "centimeters", "centimeter", "centimetres", "centimetre", "millimeters", "millimeter", "millimetres", "millimetre", "c m", "m m", "cm", "mm", "inch", "inches" }, EnMetre = { "meter", "meters", "metre", "metres" };
    static readonly string[] HanLength = { "厘米", "毫米", "公分", "釐米", "c m", "m m", "cm", "mm", "centimeter", "millimeter" }, HanMetre = { "米" };
    /// <summary>厘米 is easily heard as 米, and nobody moves an arm by seven metres.</summary>
    const float MetreCost = 6;
    /// <summary>The model writes some numbers as digits, though it is asked not to.</summary>
    static readonly string[] Figures = Enumerable.Range(1, 100).Concat(new[] { 120, 150, 180, 200, 250, 300 }).Select(v => v.ToString(System.Globalization.CultureInfo.InvariantCulture)).ToArray();

    public VoiceGrammar(SpeechModel model, List<VoiceRow> rows, VoiceContext cx)
    {
        _model = model;
        // polite words in front
        var start = new List<int> { 0 };
        start.AddRange(Say(start, new[] { "please", "请", "帮我", "唔該", "幫我" }));
        foreach (var row in rows.Where(r => r.On))
        {
            if (VoiceTable.Get(row.Action) is not VoiceAction act) continue;
            foreach (var (cell, lang) in new[] { (row.En, VoiceLang.En), (row.Zh, VoiceLang.Zh), (row.Yue, VoiceLang.Yue) })
                foreach (var phrase in cell.Split(';', '；', '\n'))
                {
                    var t = Regex.Matches(phrase.ToLowerInvariant().Normalize(System.Text.NormalizationForm.FormKC), @"\{\w+\}|[\p{L}\p{Nd}'-[㐀-鿿]]+|[㐀-鿿]+|[()\[\]【】|%#]").Select(m => m.Value).ToList();
                    int at = 0;
                    foreach (var n in Phrase(t, ref at, start, lang, cx)) if (!start.Contains(n)) _ends.Add(n);
                }
        }
        foreach (var n in Say(_ends.ToList(), new[] { "please", "一下", "吧", "唔該" })) _ends.Add(n);
        _arcs = _build.OrderBy(a => a.To).ToArray(); _build = null;
        _final = _ends.ToArray();
    }

    /// <summary>The table's own notation: [optional|or this] (one|of these) word {input}.</summary>
    List<int> Phrase(List<string> t, ref int i, List<int> from, VoiceLang lang, VoiceContext cx)
    {
        var cur = from; var ends = new List<int>();
        while (i < t.Count && t[i] is not (")" or "]" or "】"))
        {
            var c = t[i++];
            if (c == "|") { ends.AddRange(cur); cur = from; }
            else if (c is "(" or "[" or "【")
            {
                var inner = Phrase(t, ref i, cur, lang, cx); i++;
                cur = (c == "(" ? inner : inner.Concat(cur)).Distinct().ToList();
            }
            else if (c[0] == '{') cur = Input(c[1..^1], cur, lang, cx);
            else cur = Say(cur, Spoken(c, lang));
        }
        ends.AddRange(cur);
        return ends.Distinct().ToList();
    }

    /// <summary>A word of a phrase or a name as it is said: digits by their words.</summary>
    static string[] Spoken(string word, VoiceLang lang)
    {
        if (!word.Any(char.IsAsciiDigit)) return new[] { word };
        IEnumerable<string> ways = new[] { "" };
        foreach (Match m in Regex.Matches(word, @"\d+|\D+"))
        {
            var part = !char.IsAsciiDigit(m.Value[0]) ? new[] { m.Value } : Numbers(m.Value, lang);
            ways = ways.SelectMany(a => part.Select(b => (a + " " + b).Trim())).ToArray();
        }
        return ways.Take(16).ToArray();
    }

    static string[] Numbers(string digits, VoiceLang lang)
    {
        bool en = lang == VoiceLang.En;
        var single = string.Join(en ? " " : "", digits.Select(c => c == '0' ? en ? "zero" : "零" : en ? One[c - '1'] : HanDigit[c - '1']));
        if (digits.Length > 2 || digits[0] == '0' || digits.Length == 1) return new[] { single };
        int v = int.Parse(digits), a = v / 10, b = v % 10;
        return new[] { en ? a == 1 ? Teen[b] : b == 0 ? Ten[a - 2] : Ten[a - 2] + " " + One[b - 1] : (a == 1 ? "" : HanDigit[a - 1]) + "十" + (b == 0 ? "" : HanDigit[b - 1]), single };
    }

    List<int> Input(string slot, List<int> from, VoiceLang lang, VoiceContext cx)
    {
        bool en = lang == VoiceLang.En;
        switch (slot)
        {
            case "distance":
            {
                var n = Number(from, lang); var end = Say(n, en ? EnLength : HanLength);
                Say(n, en ? EnMetre : HanMetre, end, MetreCost);
                if (!en) return end;
                // "ten厘米": the unit of the other language
                Say(n, new[] { "厘米", "毫米" }, end);
                return end;
            }
            case "angle": return Say(Number(from, lang), en ? new[] { "degrees", "degree", "度" } : new[] { "度", "degrees", "degree" });
            case "percent":
                if (en) return Say(Number(from, lang), new[] { "percent", "%" });
                var m = Say(from, new[] { "百分之" });
                return Number(m, lang).Concat(Say(m, new[] { "一百", "百" })).Concat(Say(Number(from, VoiceLang.En), new[] { "percent", "%" })).ToList();
            case "point" or "path":
            {
                var items = slot == "point" ? cx.Points : cx.Paths; var ends = new List<int>();
                foreach (var it in items.Take(500))
                    foreach (var l in new[] { VoiceLang.En, VoiceLang.Zh })
                    {
                        var parts = VoiceText.Tokens(it.Name).Where(x => x.Num != null || char.IsLetter(x.Text[0])).Select(x => x.Num != null ? Spoken(x.Text.Replace(".", ""), l) : new[] { x.Text }).ToList();
                        if (parts.Count is 0 or > 12) continue;
                        var cur = from;
                        foreach (var p in parts) if ((cur = Say(cur, p)).Count == 0) break;
                        ends.AddRange(cur);
                    }
                // by its number
                int most = items.Count(i => i.Numbered);
                if (most > 0)
                {
                    var before = en ? from.Concat(Say(from, new[] { "number" })).ToList() : from.Concat(Say(from, new[] { "第" })).ToList();
                    var n = Say(before, Enumerable.Range(1, Math.Min(most, 99)).SelectMany(k => Numbers(k.ToString(), lang).Take(1)).ToArray());
                    ends.AddRange(n); if (!en) ends.AddRange(Say(n, new[] { "号", "號", "个", "個" }));
                }
                return ends.Distinct().ToList();
            }
        }
        return new();
    }

    List<int> Number(List<int> from, VoiceLang lang)
    {
        var figures = Say(from, Figures);
        static List<int> Any(params List<int>[] l) => l.SelectMany(x => x).ToList();
        if (lang == VoiceLang.En)
        {
            var tens = Say(from, Ten); var e = Any(tens, Say(Any(from, tens), One), Say(from, Teen));
            var hundred = Say(Say(from, One.Append("a").ToArray()), new[] { "hundred" });
            return Any(figures, e, hundred, Say(from, new[] { "half a" }), Say(Say(Any(e, Say(from, new[] { "zero" })), new[] { "point" }), One));
        }
        var d = Say(from, HanDigit); var two = Say(from, new[] { "两", "兩" }); var ten = Say(Any(from, d), new[] { "十" });
        if (lang == VoiceLang.Yue) ten.AddRange(Say(from, new[] { "廿" }));
        var all = Any(d, two, ten, Say(ten, HanDigit), Say(Any(d, two), new[] { "百" }));
        return Any(figures, all, Say(from, new[] { "半" }), Say(Say(Any(all, Say(from, new[] { "零" })), new[] { "点", "點" }), HanDigit));
    }

    /// <summary>Any of these (each a word or a few) after any of `from`; returns where they end (one shared node, or none if the model can't write them).</summary>
    List<int> Say(List<int> from, string[] any, List<int> into = null, float cost = 0)
    {
        if (from.Count == 0) return new();
        int end = into is { Count: > 0 } ? into[0] : _nodes++; bool ok = false;
        foreach (var way in any)
        {
            var words = way.Split(' ', StringSplitOptions.RemoveEmptyEntries); var split = words.Select(Split).ToArray();
            if (words.Length == 0 || split.Any(s => s.pieces.Count == 0)) continue;
            var cur = from; ok = true;
            for (int w = 0; w < words.Length; w++)
            {
                int n = w == words.Length - 1 ? end : _nodes++, inside = _nodes - 1, name = _words.Count;
                _words.Add(words[w]); int length = split[w].length; _nodes += length - 1;
                foreach (var (a, b, piece) in split[w].pieces)
                {
                    int to = b == length ? n : inside + b;
                    if (a == 0) foreach (var f in cur) _build.Add(new(f, to, piece, name, w == 0 ? cost : 0));
                    else _build.Add(new(inside + a, to, piece, 0, 0));
                }
                cur = new List<int> { n };
            }
        }
        return ok ? new List<int> { end } : new();
    }

    readonly Dictionary<string, (List<(int, int, int)> pieces, int length)> _split = new();
    /// <summary>Every way the model's pieces make up a word: (from letter, to letter, piece), and its length. Empty if they can't.
    /// Chinese with a character the model doesn't have (烘) comes out in pinyin.</summary>
    (List<(int, int, int)> pieces, int length) Split(string word)
    {
        if (_split.TryGetValue(word, out var o)) return o;
        var all = new HashSet<(int, int, int)>(); var key = word;
        if (VoiceText.IsHan(word[0]) && !word.All(c => _model.PieceId.ContainsKey(c.ToString()))) word = string.Concat(word.Select(VoiceText.Pinyin));
        if (word == "") return _split[key] = (new(), 0);
        if (VoiceText.IsHan(word[0]))
        {
            for (int i = 0; i < word.Length; i++) for (int j = i + 1; j <= word.Length; j++) if (_model.PieceId.TryGetValue(word[i..j], out var p)) all.Add((i, j, p));
        }
        else
            foreach (var w in new[] { word, char.ToUpperInvariant(word[0]) + word[1..], word.ToUpperInvariant() })
                for (int i = 0; i < w.Length; i++) for (int j = i + 1; j <= w.Length; j++)
                {
                    if (_model.PieceId.TryGetValue(w[i..j], out var p)) all.Add((i, j, p));
                    if (i == 0 && _model.PieceId.TryGetValue("▁" + w[..j], out p)) all.Add((0, j, p));   // the model leaves the ▁ out at times
                }
        // only what leads from the first letter to the last
        var fwd = new HashSet<int> { 0 }; for (int i = 0; i < word.Length; i++) if (fwd.Contains(i)) foreach (var (a, b, _) in all) if (a == i) fwd.Add(b);
        var back = new HashSet<int> { word.Length }; for (int i = word.Length; i > 0; i--) if (back.Contains(i)) foreach (var (a, b, _) in all) if (b == i) back.Add(a);
        return _split[key] = (all.Where(x => fwd.Contains(x.Item1) && back.Contains(x.Item2)).ToList(), word.Length);
    }

    // ------------------------------------------------------------------ the search
    /// <summary>The likeliest way through the net for this recording (Viterbi over CTC: each piece may last, with silence between), or null.</summary>
    public VoiceGuess Best(SpeechScores s)
    {
        const float No = -1e9f;
        int T = s.Frames, A = _arcs.Length, N = _nodes;
        if (T == 0 || A == 0 || _final.Length == 0) return null;
        // where each state came from: an arc, or -1-node for the silence after a node
        var fromArc = new int[T * A]; var fromGap = new int[T * N];
        float[] arc = new float[A], arc2 = new float[A], gap = new float[N], gap2 = new float[N];
        Array.Fill(arc, No); Array.Fill(gap, No); gap[0] = 0;
        // the best arc into each node, and the best with another piece: the same piece twice needs a silence between
        int[] in1 = new int[N], in2 = new int[N];
        void Enter()
        {
            Array.Fill(in1, -1); Array.Fill(in2, -1);
            for (int i = 0; i < A; i++)
            {
                float v = arc[i]; if (v <= No / 2) continue;
                int n = _arcs[i].To, b = in1[n];
                if (b < 0) in1[n] = i;
                else if (v > arc[b]) { if (_arcs[b].Piece != _arcs[i].Piece) in2[n] = b; in1[n] = i; }
                else if (_arcs[b].Piece != _arcs[i].Piece && (in2[n] < 0 || v > arc[in2[n]])) in2[n] = i;
            }
        }
        double free = 0; int pieces = 0, last = 0;
        for (int t = 0; t < T; t++)
        {
            var p = s.At(t); Enter();
            int top = 0; for (int i = 1; i < p.Length; i++) if (p[i] > p[top]) top = i;
            free += p[top]; if (top != 0 && top != last) pieces++; last = top;
            for (int i = 0; i < A; i++)
            {
                ref readonly var a = ref _arcs[i];
                float v = arc[i]; int w = i;
                if (gap[a.From] - a.Cost > v) { v = gap[a.From] - a.Cost; w = -1 - a.From; }
                int e = in1[a.From]; if (e >= 0 && _arcs[e].Piece == a.Piece) e = in2[a.From];
                if (e >= 0 && arc[e] - a.Cost > v) { v = arc[e] - a.Cost; w = e; }
                arc2[i] = v <= No / 2 ? No : v + p[a.Piece]; fromArc[t * A + i] = w;
            }
            for (int n = 0; n < N; n++)
            {
                float v = gap[n]; int w = -1 - n;
                if (in1[n] is var e && e >= 0 && arc[e] > v) { v = arc[e]; w = e; }
                gap2[n] = v <= No / 2 ? No : v + p[0]; fromGap[t * N + n] = w;
            }
            (arc, arc2) = (arc2, arc); (gap, gap2) = (gap2, gap);
        }
        Enter();
        float best = No; int at = 0;
        foreach (var n in _final)
        {
            if (gap[n] > best) { best = gap[n]; at = -1 - n; }
            if (in1[n] is var e && e >= 0 && arc[e] > best) { best = arc[e]; at = e; }
        }
        if (best <= No / 2) return null;
        var said = new List<string>(); int used = 0;
        for (int t = T - 1; t >= 0; t--)
        {
            int prev = at >= 0 ? fromArc[t * A + at] : fromGap[t * N + (-1 - at)];
            if (at >= 0 && prev != at) { used++; if (_arcs[at].Word > 0) said.Add(_words[_arcs[at].Word]); }
            at = prev;
        }
        said.Reverse();
        var text = said.Aggregate("", (a, w) => a == "" ? w : VoiceText.IsHan(a[^1]) && VoiceText.IsHan(w[0]) ? a + w : a + " " + w);
        text = Regex.Replace(text, @"\b([cm]) m\b", "$1m");   // spelled out as letters
        return new(text, s.Language, (free - best) / Math.Max(1, used));
    }
}
