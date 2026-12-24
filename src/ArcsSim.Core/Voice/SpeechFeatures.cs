using System.Numerics;

namespace ArcsSim.Voice;

/// <summary>Sound to what SenseVoice takes: 80 log mel bands per 10 ms (Kaldi's fbank: 25 ms Hamming window, pre-emphasis 0.97),
/// seven frames side by side every 60 ms, shifted and scaled by the numbers in the model file.</summary>
static class SpeechFeatures
{
    const int Win = 400, Hop = 160, Fft = 512, Mels = 80, Stack = 7, Step = 6;
    public const int Width = Mels * Stack;

    static readonly float[] _window = Enumerable.Range(0, Win).Select(i => (float)(0.54 - 0.46 * Math.Cos(2 * Math.PI * i / (Win - 1)))).ToArray();
    static readonly (int from, float[] w)[] _bands = Bands();
    static readonly Complex[] _turn = Enumerable.Range(0, Fft / 2).Select(i => Complex.FromPolarCoordinates(1, -2 * Math.PI * i / Fft)).ToArray();

    static double Mel(double hz) => 1127 * Math.Log(1 + hz / 700);
    static (int, float[])[] Bands()
    {
        double lo = Mel(20), d = (Mel(SpeechModel.SampleRate / 2.0) - lo) / (Mels + 1);
        return Enumerable.Range(0, Mels).Select(b =>
        {
            double l = lo + b * d, c = l + d, r = c + d;
            var w = Enumerable.Range(0, Fft / 2).Select(i => { double m = Mel((double)i * SpeechModel.SampleRate / Fft); return m <= l || m >= r ? 0f : (float)(m <= c ? (m - l) / d : (r - m) / d); }).ToArray();
            int from = Array.FindIndex(w, x => x > 0), to = Array.FindLastIndex(w, x => x > 0);
            return from < 0 ? (0, Array.Empty<float>()) : (from, w[from..(to + 1)]);
        }).ToArray();
    }

    /// <summary>16 kHz mono (-1..1) to [frames × <see cref="Width"/>]; empty when it is too short.</summary>
    public static float[] Make(float[] x, float[] shift, float[] scale)
    {
        int n = x.Length < Win ? 0 : 1 + (x.Length - Win) / Hop;
        if (n < Stack) return Array.Empty<float>();
        var mel = new float[n * Mels]; var f = new double[Win]; var z = new Complex[Fft];
        for (int t = 0; t < n; t++)
        {
            double mean = 0;
            for (int i = 0; i < Win; i++) mean += f[i] = x[t * Hop + i] * 32768.0;
            mean /= Win;
            for (int i = 0; i < Win; i++) f[i] -= mean;
            for (int i = Win - 1; i > 0; i--) f[i] -= 0.97 * f[i - 1];
            f[0] -= 0.97 * f[0];
            for (int i = 0; i < Fft; i++) z[i] = i < Win ? f[i] * _window[i] : 0;
            Transform(z);
            for (int b = 0; b < Mels; b++)
            {
                var (from, w) = _bands[b]; double e = 0;
                for (int i = 0; i < w.Length; i++) { var c = z[from + i]; e += w[i] * (c.Real * c.Real + c.Imaginary * c.Imaginary); }
                mel[t * Mels + b] = (float)Math.Log(Math.Max(e, 1.1920929e-7));
            }
        }
        // the first frame three times over in front, so the first group is centred on it
        int groups = (n + Stack / 2 - Stack) / Step + 1;
        var o = new float[groups * Width];
        for (int g = 0; g < groups; g++)
            for (int k = 0; k < Stack; k++)
            {
                int src = Math.Max(0, g * Step + k - Stack / 2) * Mels, dst = g * Width + k * Mels;
                for (int b = 0; b < Mels; b++) o[dst + b] = (mel[src + b] + shift[k * Mels + b]) * scale[k * Mels + b];
            }
        return o;
    }

    static void Transform(Complex[] a)
    {
        for (int i = 1, j = 0; i < Fft; i++)
        {
            int bit = Fft >> 1;
            for (; (j & bit) != 0; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) (a[i], a[j]) = (a[j], a[i]);
        }
        for (int len = 2; len <= Fft; len <<= 1)
            for (int i = 0; i < Fft; i += len)
                for (int k = 0; k < len / 2; k++)
                {
                    var u = a[i + k]; var v = a[i + k + len / 2] * _turn[k * (Fft / len)];
                    a[i + k] = u + v; a[i + k + len / 2] = u - v;
                }
    }

    /// <summary>To 16 kHz (a phone records at 44.1 or 48): a windowed sinc, which also takes out what 16 kHz can't hold.</summary>
    public static float[] Resample(float[] x, int rate)
    {
        const int To = SpeechModel.SampleRate, Side = 16;
        if (rate == To || x.Length == 0) return x;
        double step = (double)rate / To, cut = Math.Min(1, 0.95 / step), half = Side / cut;
        var o = new float[(int)(x.Length / step)];
        for (int i = 0; i < o.Length; i++)
        {
            double at = i * step, sum = 0, all = 0;
            for (int j = Math.Max(0, (int)Math.Ceiling(at - half)); j <= Math.Min(x.Length - 1, (int)(at + half)); j++)
            {
                double d = j - at, p = Math.PI * d * cut, w = (Math.Abs(p) < 1e-9 ? 1 : Math.Sin(p) / p) * (0.5 + 0.5 * Math.Cos(Math.PI * d / half));
                sum += w * x[j]; all += w;
            }
            o[i] = (float)(sum * cut / Math.Max(all * cut, 0.5));
        }
        return o;
    }
}
