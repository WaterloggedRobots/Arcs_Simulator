namespace ArcsSim.Voice;

/// <summary>Numbers and units as they are said in English, Mandarin and Cantonese, or as the recogniser writes them
/// ("10厘米", "二十五公分", "廿五毫米", "two point five centimetres", "30%"). Anything unclear is no number: a wrong
/// length is worse than none.</summary>
public static class VoiceNumbers
{
    // ------------------------------------------------------------------ plain numbers
    const string Digits = "〇一二三四五六七八九";
    static int Digit(char c) => c switch
    {
        '零' => 0, '两' or '兩' or '貳' or '贰' => 2, '壹' => 1, '叁' or '叄' or '參' => 3, '肆' => 4, '伍' => 5, '陆' or '陸' => 6, '柒' => 7, '捌' => 8, '玖' => 9,
        _ => Digits.IndexOf(c),
    };
    static int Tens(char c) => c switch { '廿' or '卄' => 20, '卅' => 30, '卌' => 40, _ => 0 };
    static int Scale(char c) => c switch { '十' or '拾' => 10, '百' or '佰' => 100, '千' or '仟' => 1000, _ => 0 };

    /// <summary>A whole Chinese number ("二十五", "一百零五", "两百五", "廿五", "三点五", "半"), or null.</summary>
    static double? Chinese(string s)
    {
        if (s == "半") return 0.5;
        int dot = s.IndexOfAny(new[] { '点', '點' });
        if (dot >= 0)
        {
            if (dot == 0 || dot == s.Length - 1) return null;
            if (Chinese(s[..dot]) is not double whole || whole != Math.Floor(whole)) return null;
            double frac = 0, k = 0.1;
            foreach (var c in s[(dot + 1)..]) { int d = Digit(c); if (d < 0) return null; frac += d * k; k /= 10; }
            return whole + frac;
        }
        if (s.Length == 1 && Digit(s[0]) is int one && one >= 0) return one;
        int total = 0, last = 10000, pend = -1; bool zero = false;
        for (int i = 0; i < s.Length; i++)
        {
            char c = s[i]; int d = Digit(c), sc = Scale(c), tn = Tens(c);
            if (tn > 0) { if (pend >= 0 || last <= 10) return null; total += tn; last = 10; }
            else if (sc > 0)
            {
                if (sc >= last || pend < 0 && sc != 10 || pend == 0) return null;   // 百 needs its digit, 十 alone is ten
                total += (pend < 0 ? 1 : pend) * sc; last = sc; pend = -1; zero = false;
            }
            else if (d == 0) { if (pend >= 0 || last == 10000) return null; zero = true; }
            else if (d > 0) { if (pend >= 0) return null; pend = d; }   // two digits in a row ("三五"): 3 to 5, or 35?
            else return null;
        }
        if (pend >= 0)
        {
            if (last == 10000) return null;
            total += last > 10 && !zero ? pend * last / 10 : pend;   // 两百五 = 250, 两百零五 = 205
        }
        else if (zero) return null;
        return total;
    }

    static readonly Dictionary<string, int> Words = new()
    {
        ["zero"] = 0, ["oh"] = 0, ["one"] = 1, ["two"] = 2, ["three"] = 3, ["four"] = 4, ["five"] = 5, ["six"] = 6, ["seven"] = 7, ["eight"] = 8, ["nine"] = 9,
        ["ten"] = 10, ["eleven"] = 11, ["twelve"] = 12, ["thirteen"] = 13, ["fourteen"] = 14, ["fifteen"] = 15, ["sixteen"] = 16, ["seventeen"] = 17, ["eighteen"] = 18, ["nineteen"] = 19,
        ["twenty"] = 20, ["thirty"] = 30, ["forty"] = 40, ["fifty"] = 50, ["sixty"] = 60, ["seventy"] = 70, ["eighty"] = 80, ["ninety"] = 90,
    };

    static double? English(ReadOnlySpan<VoiceToken> t)
    {
        if (t.Length == 1 && t[0].Text == "half" || t.Length == 2 && t[0].Text is "a" or "one" && t[1].Text == "half") return 0.5;
        if (t.Length > 3 && t[^3].Text == "and" && t[^2].Text is "a" or "one" && t[^1].Text == "half") return Whole(t[..^3]) + 0.5;
        int dot = -1;
        for (int i = 0; i < t.Length; i++) if (t[i].Text == "point") { dot = i; break; }
        if (dot < 0) return Whole(t);
        if (dot == t.Length - 1) return null;
        double? a = dot == 0 ? 0 : Whole(t[..dot]);
        if (a == null) return null;
        var frac = "";
        foreach (var x in t[(dot + 1)..])
        {
            if (x.Num is double n && n == Math.Floor(n) && !x.Text.Contains('.')) frac += x.Text;   // "2 point5": the recogniser writes some digits
            else if (Words.TryGetValue(x.Text, out var w) && (w < 10 || t.Length == dot + 2)) frac += w;
            else return null;
        }
        return a + double.Parse("0." + frac, System.Globalization.CultureInfo.InvariantCulture);
    }

    /// <summary>"twenty five", "a hundred and five", "two hundred", "20 5" is none.</summary>
    static double? Whole(ReadOnlySpan<VoiceToken> t)
    {
        if (t.Length == 0) return null;
        if (t.Length == 1 && t[0].Num is double n) return n;
        int total = 0, cur = -1; bool and = false, unit = false;
        for (int i = 0; i < t.Length; i++)
        {
            var w = t[i].Text;
            if (w is "a" && i + 1 < t.Length && t[i + 1].Text is "hundred" or "thousand" && cur < 0) { cur = 1; unit = true; continue; }
            if (w == "hundred") { if (cur is < 1 or > 99) return null; cur *= 100; unit = false; and = false; continue; }
            if (w == "thousand") { if (cur < 1 || total > 0) return null; total = cur * 1000; cur = -1; unit = false; continue; }
            if (w == "and") { if (cur < 100 && total == 0 || and || i == t.Length - 1) return null; and = true; unit = false; continue; }
            int v;
            if (Words.TryGetValue(w, out var x)) v = x;
            else if (t[i].Num is double y && t.Length > 1 && y is > 0 and < 100 && y == Math.Floor(y)) v = (int)y;   // "2 hundred"
            else return null;
            if (cur < 0) cur = v;
            else if (cur >= 100 && cur % 100 == 0) cur += v;
            else if (!unit && cur % 10 == 0 && cur % 100 >= 20 && v is > 0 and < 10 && t[i].Num == null) cur += v;
            else return null;
            unit = v < 20;
        }
        return total + Math.Max(cur, 0);
    }

    /// <summary>All of these tokens are one number (0 or more), or null.</summary>
    public static double? Number(ReadOnlySpan<VoiceToken> t)
    {
        if (t.Length == 0) return null;
        bool han = false, other = false;
        foreach (var x in t) if (x.Han) han = true; else other = true;
        if (!han) return English(t);
        if (!other) { var s = ""; foreach (var x in t) s += x.Text; return Chinese(s); }
        // mixed: "10点5"
        if (t.Length == 3 && t[0].Num is double a && a == Math.Floor(a) && t[1].Text is "点" or "點" && t[2].Num is double b && b == Math.Floor(b))
            return double.Parse(t[0].Text + "." + t[2].Text, System.Globalization.CultureInfo.InvariantCulture);
        return null;
    }

    // ------------------------------------------------------------------ with a unit
    static (List<VoiceToken> say, VoiceLang lang, double k)[] Units(string s) => s.Split(';').SelectMany(u =>
    {
        var p = u.Split('='); double k = double.Parse(p[1], System.Globalization.CultureInfo.InvariantCulture);
        return p[0].Split(',').SelectMany(w =>
        {
            var t = VoiceText.Tokens(w);
            return t[0].Han ? new[] { (t, VoiceLang.Zh, k), (t, VoiceLang.Yue, k) } : new[] { (t, VoiceLang.En, k) };
        });
    }).ToArray();
    // "cm" and "mm" said as letters come back as "c m", "MMs" or "MN" too, mostly inside a Chinese sentence
    static readonly (List<VoiceToken> say, VoiceLang lang, double k)[] Lengths = Units(
        "毫米,公厘,mm,m m,mms,m ms,mn,m n,millimetre,millimeter,millimetres,millimeters=0.001;厘米,公分,cm,c m,cms,c ms,centimetre,centimeter,centimetres,centimeters=0.01;米,公尺,m,metre,meter,metres,meters=1;英寸,吋,inch,inches=0.0254");
    static readonly (List<VoiceToken> say, VoiceLang lang, double k)[] Angles = Units("度,°,degree,degrees=1");

    static double? Unit(ReadOnlySpan<VoiceToken> t, (List<VoiceToken> say, VoiceLang lang, double k)[] units, out double cost)
    {
        double? best = null; cost = double.MaxValue; bool clash = false;
        foreach (var (say, lang, k) in units)
        {
            if (say.Count != t.Length) continue;
            double c = 0; bool ok = true;
            for (int i = 0; i < t.Length && ok; i++)
            {
                // letters exactly: "millimetre" and "centimetre" are two apart
                double? d = say[i].Han ? VoiceText.Distance(say[i], t[i], lang) : say[i].Text == t[i].Text ? 0 : null;
                if (d == null) ok = false; else c += d.Value;
            }
            if (!ok) continue;
            if (c < cost - 1e-9) { best = k; cost = c; clash = false; }
            else if (Math.Abs(c - cost) < 1e-9 && best != k) clash = true;
        }
        return clash ? null : best;
    }

    /// <summary>A number with its unit, all of `t`: metres. A number alone takes `bare` (what a missing unit means).</summary>
    public static double? Length(ReadOnlySpan<VoiceToken> t, double bare, out double cost) => Measure(t, Lengths, bare, out cost);
    /// <summary>Degrees; the unit may be left out.</summary>
    public static double? Angle(ReadOnlySpan<VoiceToken> t, out double cost) => Measure(t, Angles, 1, out cost);

    /// <summary>向前移动时cm: right before a unit, a character that sounds just like a number is that number. None when it
    /// sounds like one number in Mandarin and another in Cantonese (以), or is the 移 of "move".</summary>
    static double? Heard(ReadOnlySpan<VoiceToken> t, out double cost)
    {
        cost = 0;
        var s = "";
        foreach (var x in t)
        {
            if (!x.Han) return null;
            char c = x.Text[0], n = c;
            if (Digit(c) < 0 && Scale(c) == 0 && Tens(c) == 0 && c is not ('点' or '點' or '半'))
            {
                n = '\0';
                if (c == '移') return null;
                foreach (var d in "一二三四五六七八九十两")
                {
                    var want = new VoiceToken(d.ToString(), true, null);
                    if (VoiceText.Distance(want, x, VoiceLang.Zh) is not <= VoiceText.SameSound && VoiceText.Distance(want, x, VoiceLang.Yue) is not <= VoiceText.SameSound) continue;
                    if (n != '\0') return null;
                    n = d;
                }
                if (n == '\0') return null;
                cost += VoiceText.SameSound;
            }
            s += n;
        }
        return Chinese(s);
    }

    static double? Measure(ReadOnlySpan<VoiceToken> t, (List<VoiceToken> say, VoiceLang lang, double k)[] units, double bare, out double cost)
    {
        cost = 0.1;
        if (Number(t) is double plain) return plain * bare;
        double? best = null; cost = double.MaxValue;
        for (int n = 1; n < t.Length; n++)
            for (int u = 1; u <= 2 && n + u <= t.Length; u++)
            {
                var num = t[..n];
                if (num.Length > 1 && num[^1].Text is "个" or "個") num = num[..^1];   // 十个厘米
                if (num.Length > 1 && num[^1].Text == "a" && num[^2].Text == "half") num = num[..^1];   // half a metre
                // "move up to centimetres": right before a unit these can only be the numbers
                double? said = num.Length == 1 ? num[0].Text switch { "to" or "too" => 2, "for" => 4, _ => Number(num) } : Number(num);
                double off = 0;
                if ((said ?? Heard(num, out off)) is not double v || Unit(t.Slice(n, u), units, out var c) is not double k || (c += off) >= cost) continue;
                var rest = t[(n + u)..];
                if (rest.Length == 0) { best = v * k; cost = c; }
                else if (rest.Length == 1 && v == Math.Floor(v))
                {
                    // 五厘米半 = 5.5 cm, 一米五 = 1.5 m
                    double? more = rest[0].Text == "半" ? 0.5 : k == 1 && ReferenceEquals(units, Lengths) && Number(rest) is double d && d is >= 1 and <= 9 && d == Math.Floor(d) ? d / 10 : null;
                    if (more != null) { best = (v + more.Value) * k; cost = c; }
                }
            }
        return best;
    }

    /// <summary>30%, 百分之三十, thirty per cent, 30: percent.</summary>
    public static double? Percent(ReadOnlySpan<VoiceToken> t)
    {
        if (t.Length > 3 && t[0].Text == "百" && t[1].Text == "分" && t[2].Text == "之") return t[3..].ToArray() is [{ Text: "百" }] ? 100 : Number(t[3..]);
        if (t.Length > 1 && t[^1].Text is "%" or "percent") return Number(t[..^1]);
        if (t.Length > 2 && t[^2].Text == "per" && t[^1].Text == "cent") return Number(t[..^2]);
        return Number(t);
    }

    /// <summary>#1, number one, 一号, 第一个, 1: which one of a list.</summary>
    public static int? Ordinal(ReadOnlySpan<VoiceToken> t)
    {
        if (t.Length > 1 && t[0].Text is "#" or "number" or "no" or "第") t = t[1..];
        if (t.Length > 1 && t[^1].Text is "号" or "號" or "个" or "個" or "条" or "條") t = t[..^1];
        return Number(t) is double v && v is >= 1 and < 10000 && v == Math.Floor(v) ? (int)v : null;
    }
}
