using System.Buffers.Binary;

namespace ArcsSim.Voice;

/// <summary>Reads a WAV (16-bit PCM or 32-bit float, any rate, any channel count) as mono samples.</summary>
public static class Wav
{
    public static (float[] samples, int rate) Read(ReadOnlySpan<byte> b)
    {
        if (b.Length < 12 || !b[..4].SequenceEqual("RIFF"u8) || !b.Slice(8, 4).SequenceEqual("WAVE"u8)) throw new InvalidDataException("not a WAV file");
        int fmt = 0, ch = 0, rate = 0, bits = 0;
        for (int i = 12; i + 8 <= b.Length;)
        {
            var id = b.Slice(i, 4);
            long size = BinaryPrimitives.ReadUInt32LittleEndian(b[(i + 4)..]);
            i += 8;
            int n = (int)Math.Min(size, b.Length - i);   // a recorder that streams leaves the size at 0xFFFFFFFF
            var d = b.Slice(i, n);
            if (id.SequenceEqual("fmt "u8) && n >= 16)
            {
                fmt = BinaryPrimitives.ReadUInt16LittleEndian(d); ch = BinaryPrimitives.ReadUInt16LittleEndian(d[2..]);
                rate = (int)Math.Min(BinaryPrimitives.ReadUInt32LittleEndian(d[4..]), int.MaxValue); bits = BinaryPrimitives.ReadUInt16LittleEndian(d[14..]);
                if (fmt == 0xFFFE && n >= 26) fmt = BinaryPrimitives.ReadUInt16LittleEndian(d[24..]);   // WAVE_FORMAT_EXTENSIBLE
            }
            else if (id.SequenceEqual("data"u8))
            {
                bool pcm = fmt == 1 && bits == 16, flt = fmt == 3 && bits == 32;
                if (!(pcm || flt) || ch < 1 || rate < 8000 || rate > 192000) throw new InvalidDataException("WAV must be 16-bit PCM or 32-bit float, 8 to 192 kHz");
                int sz = bits / 8, frames = n / (sz * ch);
                var x = new float[frames];
                for (int f = 0; f < frames; f++)
                {
                    float sum = 0;
                    for (int c = 0; c < ch; c++)
                    {
                        var p = d[((f * ch + c) * sz)..];
                        sum += pcm ? BinaryPrimitives.ReadInt16LittleEndian(p) / 32768f : BinaryPrimitives.ReadSingleLittleEndian(p);
                    }
                    x[f] = float.IsFinite(sum) ? sum / ch : 0;
                }
                return (x, rate);
            }
            i = (int)Math.Min((long)i + n + (n & 1), b.Length);
        }
        throw new InvalidDataException("the WAV has no sound in it");
    }
}
