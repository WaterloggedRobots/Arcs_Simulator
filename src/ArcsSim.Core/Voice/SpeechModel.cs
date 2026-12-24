using System.Globalization;
using Microsoft.ML.OnnxRuntime;
using Microsoft.ML.OnnxRuntime.Tensors;

namespace ArcsSim.Voice;

/// <summary>What the model made of a recording in one language: per 60 ms the log likelihood of every piece of text (piece 0 = none).</summary>
public sealed class SpeechScores
{
    public string Language; public int Frames, Pieces; public float[] LogP;
    public ReadOnlySpan<float> At(int frame) => LogP.AsSpan(frame * Pieces, Pieces);
}

/// <summary>
/// Speech to text on this PC, no internet: SenseVoice (Chinese, English, Japanese, Korean, Cantonese), the ONNX file that
/// sherpa-onnx publishes. It takes a whole utterance (push to talk), not a stream. <see cref="Listen"/> gives the likelihoods,
/// which <see cref="VoiceGrammar"/> holds against the command table; <see cref="Text"/> is free dictation.
/// The model files are downloaded by build.bat into <see cref="AppPaths.VoiceModelDir"/>.
/// </summary>
public sealed class SpeechModel : IDisposable
{
    public const int SampleRate = 16000;
    /// <summary>"auto" lets the model tell the language per utterance.</summary>
    public static readonly string[] Languages = { "auto", "zh", "en", "ja", "ko", "yue" };
    /// <summary>The model answers with these first: language, mood, kind of sound, style.</summary>
    const int Head = 4;

    static string ModelFile => System.IO.Path.Combine(AppPaths.VoiceModelDir, "model.int8.onnx");
    static string TokensFile => System.IO.Path.Combine(AppPaths.VoiceModelDir, "tokens.txt");
    public static bool Installed => File.Exists(ModelFile) && File.Exists(TokensFile);

    readonly InferenceSession _net;
    readonly float[] _shift, _scale;
    readonly Dictionary<string, int> _info = new();
    /// <summary>The pieces text is made of ("▁move", "向"; ▁ starts a word), and the number of each.</summary>
    public readonly string[] Pieces;
    public readonly Dictionary<string, int> PieceId = new();

    /// <summary>Loads the model (about a second or two, 230 MB): not on the UI thread.</summary>
    public SpeechModel()
    {
        if (!Installed) throw new FileNotFoundException("The speech model is not in " + AppPaths.VoiceModelDir + ": run build.bat while online");
        using var o = new SessionOptions { IntraOpNumThreads = Math.Clamp(Environment.ProcessorCount / 2, 1, 4), LogSeverityLevel = OrtLoggingLevel.ORT_LOGGING_LEVEL_ERROR };
        _net = new InferenceSession(ModelFile, o);
        var meta = _net.ModelMetadata.CustomMetadataMap;
        float[] Numbers(string k) => meta[k].Split(',').Select(v => float.Parse(v, CultureInfo.InvariantCulture)).ToArray();
        _shift = Numbers("neg_mean"); _scale = Numbers("inv_stddev");
        foreach (var k in new[] { "with_itn", "without_itn" }.Concat(Languages.Select(l => "lang_" + l))) _info[k] = int.Parse(meta[k], CultureInfo.InvariantCulture);
        var lines = File.ReadAllLines(TokensFile);
        Pieces = new string[lines.Length];
        foreach (var l in lines) if (l.LastIndexOf(' ') is var i && i > 0) { int id = int.Parse(l[(i + 1)..], CultureInfo.InvariantCulture); Pieces[id] = l[..i]; PieceId[l[..i]] = id; }
    }

    /// <summary>Mono samples (-1..1) at any rate, ready for <see cref="Listen"/>: at 16 kHz, as loud as the model is used to, with a
    /// little silence round it (a word right at the edge is easily lost).</summary>
    public static float[] Prepare(float[] x, int rate)
    {
        x = SpeechFeatures.Resample(x, rate);
        float peak = 0; foreach (var v in x) peak = Math.Max(peak, Math.Abs(v));
        float k = peak > 1e-4f ? Math.Clamp(0.5f / peak, 0.5f, 30) : 1;
        const int Pad = SampleRate / 4;
        var o = new float[x.Length + 2 * Pad];
        for (int i = 0; i < x.Length; i++) o[Pad + i] = x[i] * k;
        return o;
    }

    /// <summary>`digits`: writes numbers as digits and adds punctuation; else as they are said, which the command table needs. One call at a time.</summary>
    public SpeechScores Listen(float[] prepared, string language, bool digits)
    {
        var f = SpeechFeatures.Make(prepared, _shift, _scale);
        int n = f.Length / SpeechFeatures.Width;
        if (n == 0) return new SpeechScores { Language = language, Pieces = Pieces.Length, LogP = Array.Empty<float>() };
        DenseTensor<int> One(int v) => new(new[] { v }, new[] { 1 });
        using var r = _net.Run(new[]
        {
            NamedOnnxValue.CreateFromTensor("x", new DenseTensor<float>(f, new[] { 1, n, SpeechFeatures.Width })), NamedOnnxValue.CreateFromTensor("x_length", One(n)),
            NamedOnnxValue.CreateFromTensor("language", One(_info["lang_" + language])), NamedOnnxValue.CreateFromTensor("text_norm", One(_info[digits ? "with_itn" : "without_itn"])),
        });
        var y = (DenseTensor<float>)r[0].AsTensor<float>(); int all = y.Dimensions[1], w = y.Dimensions[2];
        var p = y.Buffer.Span[(Math.Min(Head, all) * w)..].ToArray();
        for (int t = 0; t < p.Length / w; t++)
        {
            var row = p.AsSpan(t * w, w); float max = float.MinValue; double sum = 0;
            foreach (var v in row) max = Math.Max(max, v);
            foreach (var v in row) if (v > max - 30) sum += Math.Exp(v - max);
            float off = max + (float)Math.Log(sum);
            for (int i = 0; i < w; i++) row[i] -= off;
        }
        return new SpeechScores { Language = language, Frames = p.Length / w, Pieces = w, LogP = p };
    }

    /// <summary>The likeliest text, word for word.</summary>
    public string Text(SpeechScores s)
    {
        var o = new System.Text.StringBuilder(); int last = 0;
        for (int t = 0; t < s.Frames; t++)
        {
            var row = s.At(t); int k = 0;
            for (int i = 1; i < row.Length; i++) if (row[i] > row[k]) k = i;
            if (k != 0 && k != last && Pieces[k] is string p && !(p.StartsWith("<|") && p.EndsWith("|>"))) o.Append(p);
            last = k;
        }
        return o.ToString().Replace('▁', ' ').Trim();
    }

    /// <summary>Without the sentence punctuation at the ends; "2.5" and "30%" stay whole.</summary>
    public static string Clean(string s) => (s ?? "").Trim().Trim('.', '。', ',', '，', '?', '？', '!', '！', '、', ' ');

    public void Dispose() => _net.Dispose();
}
