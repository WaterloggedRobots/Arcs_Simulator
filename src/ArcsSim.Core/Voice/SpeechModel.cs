using SherpaOnnx;

namespace ArcsSim.Voice;

/// <summary>What was heard: `Text` without the end punctuation the model adds, `Raw` as it came.</summary>
public sealed record SpeechResult(string Text, string Raw, double AudioS, double TookS);

/// <summary>
/// Speech to text on this PC, no internet: SenseVoice (Chinese, English, Japanese, Korean, Cantonese) run by
/// sherpa-onnx. It takes a whole utterance (push to talk), not a stream, and writes numbers as digits
/// ("向前十厘米" -> "向前10厘米", "thirty percent" -> "30%"), which is what a command table needs.
/// The model files are downloaded by build.bat into <see cref="AppPaths.VoiceModelDir"/>.
/// </summary>
public sealed class SpeechModel : IDisposable
{
    public const int SampleRate = 16000;
    /// <summary>"auto" lets the model tell the language per utterance.</summary>
    public static readonly string[] Languages = { "auto", "zh", "en", "ja", "ko", "yue" };

    static string ModelFile => System.IO.Path.Combine(AppPaths.VoiceModelDir, "model.int8.onnx");
    static string TokensFile => System.IO.Path.Combine(AppPaths.VoiceModelDir, "tokens.txt");
    public static bool Installed => File.Exists(ModelFile) && File.Exists(TokensFile);

    readonly OfflineRecognizer _rec;
    public readonly string Language;

    /// <summary>Loads the model (about a second or two, 230 MB): not on the UI thread.</summary>
    public SpeechModel(string language)
    {
        // sherpa-onnx ends the whole process on a missing file, so check first
        if (!Installed) throw new FileNotFoundException("The speech model is not in " + AppPaths.VoiceModelDir + ": run build.bat while online");
        Language = Array.IndexOf(Languages, language) >= 0 ? language : "auto";
        var c = new OfflineRecognizerConfig();
        c.FeatConfig.SampleRate = SampleRate;
        c.FeatConfig.FeatureDim = 80;
        c.ModelConfig.SenseVoice.Model = ModelFile;
        c.ModelConfig.SenseVoice.Language = Language;
        c.ModelConfig.SenseVoice.UseInverseTextNormalization = 1;
        c.ModelConfig.Tokens = TokensFile;
        c.ModelConfig.NumThreads = Math.Clamp(Environment.ProcessorCount / 2, 1, 4);
        c.DecodingMethod = "greedy_search";
        _rec = new OfflineRecognizer(c);
    }

    /// <summary>Mono samples (-1..1) at any rate to text. One call at a time.</summary>
    public SpeechResult Transcribe(float[] samples, int sampleRate)
    {
        var sw = System.Diagnostics.Stopwatch.StartNew();
        using var s = _rec.CreateStream();
        s.AcceptWaveform(sampleRate, samples);
        _rec.Decode(s);
        var raw = (s.Result.Text ?? "").Trim();
        return new SpeechResult(Clean(raw), raw, samples.Length / (double)sampleRate, sw.Elapsed.TotalSeconds);
    }

    /// <summary>Without the sentence punctuation at the ends; "2.5" and "30%" stay whole.</summary>
    public static string Clean(string s) => (s ?? "").Trim().Trim('.', '。', ',', '，', '?', '？', '!', '！', '、', ' ');

    public void Dispose() => _rec.Dispose();
}
