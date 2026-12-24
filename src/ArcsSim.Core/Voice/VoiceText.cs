using System.Globalization;
using System.Text;

namespace ArcsSim.Voice;

/// <summary>How a phrase is compared: by letters, by pinyin or by jyutping.</summary>
public enum VoiceLang { En, Zh, Yue }

/// <summary>One piece of what was said or of a phrase: a word, a Chinese character, a number or a sign (% ° # -).</summary>
public readonly record struct VoiceToken(string Text, bool Han, double? Num)
{
    public override string ToString() => Text;
}

/// <summary>Cuts text into tokens and says how far apart two of them sound.</summary>
public static class VoiceText
{
    static readonly Dictionary<char, (string[] py, string[] jy)> _read = LoadReadings();

    static Dictionary<char, (string[], string[])> LoadReadings()
    {
        var d = new Dictionary<char, (string[], string[])>();
        using var r = new StreamReader(typeof(VoiceText).Assembly.GetManifestResourceStream("voice.readings.txt"), Encoding.UTF8);
        while (r.ReadLine() is string l)
        {
            int bar = l.IndexOf('|'), sp = l.IndexOf(' ');
            if (l.StartsWith('#') || bar < 0 || sp < bar) continue;
            var v = (l[..bar].Split(',', StringSplitOptions.RemoveEmptyEntries), l[(bar + 1)..sp].Split(',', StringSplitOptions.RemoveEmptyEntries));
            foreach (var c in l[(sp + 1)..]) d[c] = v;
        }
        return d;
    }

    /// <summary>How a character is read in Mandarin, without the tone ("烘" -> "hong"), or null.</summary>
    public static string Pinyin(char c) => _read.TryGetValue(c, out var r) && r.py.Length > 0 ? r.py[0] : null;

    public static bool IsHan(char c) => c is >= '\u3400' and <= '\u9fff' || c == '〇';

    public static List<VoiceToken> Tokens(string text)
    {
        var s = (text ?? "").Normalize(NormalizationForm.FormKC).ToLowerInvariant().Replace('’', '\'');
        var o = new List<VoiceToken>();
        for (int i = 0; i < s.Length;)
        {
            char c = s[i]; int j = i + 1;
            if (IsHan(c)) o.Add(new(c.ToString(), true, null));
            else if (char.IsAsciiDigit(c))
            {
                // 1,000 is one number; a full stop only belongs to it before another digit
                while (j < s.Length && (char.IsAsciiDigit(s[j]) || j + 1 < s.Length && char.IsAsciiDigit(s[j + 1]) && (s[j] == '.' || s[j] == ',' && Thousands(s, j)))) j++;
                var t = s[i..j].Replace(",", "");
                // "1.2.3" isn't a number: kept as a word, so no command takes it
                o.Add(new(t, false, double.TryParse(t, NumberStyles.AllowDecimalPoint, CultureInfo.InvariantCulture, out var v) ? v : null));
            }
            else if (char.IsLetter(c))
            {
                while (j < s.Length && (char.IsLetter(s[j]) && !IsHan(s[j]) || s[j] == '\'' && j + 1 < s.Length && char.IsLetter(s[j + 1]))) j++;
                o.Add(new(s[i..j], false, null));
            }
            else if (c is '%' or '°' or '#' or '-' or '−') o.Add(new(c == '−' ? "-" : c.ToString(), false, null));
            i = j;
        }
        return o;
    }

    static bool Thousands(string s, int comma) =>
        comma + 3 < s.Length && char.IsAsciiDigit(s[comma + 2]) && char.IsAsciiDigit(s[comma + 3]) && (comma + 4 >= s.Length || !char.IsAsciiDigit(s[comma + 4]));

    /// <summary>What a different sound of the same word costs; null = not the same word.</summary>
    public const double SameSound = 0.05, NearSound = 0.3;

    /// <summary>0 = the same, up to NearSound = could be the same word misheard, null = another word.</summary>
    public static double? Distance(VoiceToken want, VoiceToken said, VoiceLang lang)
    {
        if (want.Text == said.Text) return 0;
        if (want.Num != null || said.Num != null) return want.Num != null && want.Num == said.Num ? 0 : null;
        if (want.Han != said.Han) return null;
        if (!want.Han) return Letters(want.Text, said.Text);
        if (!_read.TryGetValue(want.Text[0], out var a) || !_read.TryGetValue(said.Text[0], out var b)) return null;
        double? best = null;
        foreach (var x in lang == VoiceLang.Yue ? a.jy : a.py)
            foreach (var y in lang == VoiceLang.Yue ? b.jy : b.py)
                if (Syllables(x, y, lang) is double d && (best == null || d < best)) best = d;
        return best;
    }

    /// <summary>Words of five letters or more may be one letter off, eight or more two. Shorter ones are too easily another
    /// word ("left" / "lift", "undo" / "redo"): only a plural s is let through.</summary>
    static double? Letters(string a, string b)
    {
        int n = Math.Min(a.Length, b.Length), allow = n >= 8 ? 2 : n >= 5 ? 1 : 0;
        if (n >= 3 && (a == b + "s" || b == a + "s")) return SameSound;
        if (allow == 0 || Math.Abs(a.Length - b.Length) > allow) return null;
        var row = Enumerable.Range(0, b.Length + 1).ToArray();
        for (int i = 1; i <= a.Length; i++)
        {
            int diag = row[0]; row[0] = i;
            for (int j = 1; j <= b.Length; j++) { int up = row[j]; row[j] = Math.Min(Math.Min(row[j], row[j - 1]) + 1, diag + (a[i - 1] == b[j - 1] ? 0 : 1)); diag = up; }
        }
        return row[^1] <= allow ? NearSound * row[^1] / allow : null;
    }

    static readonly string[] PyInitials = { "zh", "ch", "sh", "b", "p", "m", "f", "d", "t", "n", "l", "g", "k", "h", "j", "q", "x", "r", "z", "c", "s", "y", "w" };
    static readonly string[] JyInitials = { "ng", "gw", "kw", "b", "p", "m", "f", "d", "t", "n", "l", "g", "k", "h", "z", "c", "s", "j", "w" };
    static readonly HashSet<string> PyNearI = Pairs("zh z|ch c|sh s|n l"), PyNearF = Pairs("in ing|en eng|an ang|uan uang|iao iang");
    static readonly HashSet<string> JyNearI = Pairs("n l|ng |gw g|kw k"), JyNearF = Pairs("an ang|aan aang|on ong|at ak|aat aak|ot ok");
    static HashSet<string> Pairs(string s) => s.Split('|').SelectMany(p => { var x = p.Split(' '); return new[] { x[0] + " " + x[1], x[1] + " " + x[0] }; }).ToHashSet();

    /// <summary>Tones are ignored; one of the usual accent mix-ups (zh / z, n / l, -n / -ng ...) counts as near.</summary>
    static double? Syllables(string a, string b, VoiceLang lang)
    {
        if (a == b) return SameSound;
        bool yue = lang == VoiceLang.Yue;
        (string i, string f) Cut(string s)
        {
            var i = (yue ? JyInitials : PyInitials).FirstOrDefault(x => s.StartsWith(x, StringComparison.Ordinal) && s.Length > x.Length) ?? "";
            return (i, s[i.Length..]);
        }
        var (ia, fa) = Cut(a); var (ib, fb) = Cut(b);
        bool ni = (yue ? JyNearI : PyNearI).Contains(ia + " " + ib), nf = (yue ? JyNearF : PyNearF).Contains(fa + " " + fb);
        return ia == ib && nf || fa == fb && ni ? NearSound : null;
    }
}
