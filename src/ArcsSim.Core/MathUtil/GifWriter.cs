namespace ArcsSim.MathUtil;

/// <summary>
/// A small animated GIF encoder: one global palette for every frame (picked from a few of the frames by
/// median cut, no dithering, as path_preview.py does with PIL), LZW per frame, looping forever.
/// </summary>
public static class GifWriter
{
    /// <summary>frames: RGB (3 bytes a pixel, top row first), all w x h.</summary>
    public static byte[] Encode(IReadOnlyList<byte[]> frames, int w, int h, int frameMs)
    {
        var pal = Palette(frames, w, h);
        var lookup = new Dictionary<int, byte>();
        byte Index(int rgb)
        {
            if (lookup.TryGetValue(rgb, out var k)) return k;
            int r = rgb >> 16, g = (rgb >> 8) & 255, b = rgb & 255, best = 0, bd = int.MaxValue;
            for (int i = 0; i < pal.Count; i++)
            {
                int dr = r - (pal[i] >> 16), dg = g - ((pal[i] >> 8) & 255), db = b - (pal[i] & 255), d = dr * dr * 3 + dg * dg * 4 + db * db * 2;
                if (d < bd) { bd = d; best = i; }
            }
            return lookup[rgb] = (byte)best;
        }
        using var ms = new MemoryStream();
        void U16(int v) { ms.WriteByte((byte)(v & 255)); ms.WriteByte((byte)(v >> 8)); }
        ms.Write("GIF89a"u8);
        U16(w); U16(h);
        ms.WriteByte(0xF7);            // global table, 8 bits colour, 256 entries
        ms.WriteByte(0); ms.WriteByte(0);
        for (int i = 0; i < 256; i++)
        {
            int c = i < pal.Count ? pal[i] : 0;
            ms.WriteByte((byte)(c >> 16)); ms.WriteByte((byte)(c >> 8)); ms.WriteByte((byte)c);
        }
        // loop forever (NETSCAPE2.0)
        ms.Write(new byte[] { 0x21, 0xFF, 0x0B }); ms.Write("NETSCAPE2.0"u8); ms.Write(new byte[] { 3, 1, 0, 0, 0 });
        int delay = Math.Max(2, (frameMs + 5) / 10);
        var idx = new byte[w * h];
        foreach (var f in frames)
        {
            for (int p = 0; p < w * h; p++) idx[p] = Index((f[p * 3] << 16) | (f[p * 3 + 1] << 8) | f[p * 3 + 2]);
            ms.Write(new byte[] { 0x21, 0xF9, 4, 0x04 }); U16(delay); ms.WriteByte(0); ms.WriteByte(0);   // keep the frame
            ms.WriteByte(0x2C); U16(0); U16(0); U16(w); U16(h); ms.WriteByte(0);
            ms.WriteByte(8);
            var data = Lzw(idx, 8);
            for (int o = 0; o < data.Count; o += 255)
            {
                int n = Math.Min(255, data.Count - o);
                ms.WriteByte((byte)n);
                for (int k = 0; k < n; k++) ms.WriteByte(data[o + k]);
            }
            ms.WriteByte(0);
        }
        ms.WriteByte(0x3B);
        return ms.ToArray();
    }

    /// <summary>Up to 256 colours: median cut over the pixels of up to 8 frames spread through the clip.</summary>
    static List<int> Palette(IReadOnlyList<byte[]> frames, int w, int h)
    {
        var counts = new Dictionary<int, int>();
        int step = Math.Max(1, frames.Count / 8);
        for (int fi = 0; fi < frames.Count; fi += step)
        {
            var f = frames[fi];
            for (int p = 0; p < w * h; p++)
            {
                int c = (f[p * 3] << 16) | (f[p * 3 + 1] << 8) | f[p * 3 + 2];
                counts[c] = counts.GetValueOrDefault(c) + 1;
            }
        }
        var colours = counts.ToList();
        if (colours.Count <= 256) return colours.Select(kv => kv.Key).ToList();
        var boxes = new List<List<KeyValuePair<int, int>>> { colours };
        while (boxes.Count < 256)
        {
            // split the box with the widest channel range (weighted by pixel count)
            int bi = -1, bestCh = 0; long bestScore = -1;
            for (int i = 0; i < boxes.Count; i++)
            {
                var b = boxes[i]; if (b.Count < 2) continue;
                for (int ch = 0; ch < 3; ch++)
                {
                    int sh = 16 - ch * 8, lo = 255, hi = 0; long px = 0;
                    foreach (var kv in b) { int v = (kv.Key >> sh) & 255; lo = Math.Min(lo, v); hi = Math.Max(hi, v); px += kv.Value; }
                    long score = (long)(hi - lo) * (long)Math.Sqrt(px);
                    if (score > bestScore) { bestScore = score; bi = i; bestCh = ch; }
                }
            }
            if (bi < 0 || bestScore <= 0) break;
            int shift = 16 - bestCh * 8;
            var box = boxes[bi].OrderBy(kv => (kv.Key >> shift) & 255).ToList();
            long total = box.Sum(kv => (long)kv.Value), acc = 0; int cut = 1;
            for (int k = 0; k < box.Count - 1; k++) { acc += box[k].Value; if (acc * 2 >= total) { cut = k + 1; break; } }
            boxes[bi] = box.Take(cut).ToList(); boxes.Add(box.Skip(cut).ToList());
        }
        return boxes.Select(b =>
        {
            double r = 0, g = 0, bl = 0, n = 0;
            foreach (var kv in b) { r += (kv.Key >> 16) * kv.Value; g += ((kv.Key >> 8) & 255) * kv.Value; bl += (kv.Key & 255) * kv.Value; n += kv.Value; }
            return ((int)Math.Round(r / n) << 16) | ((int)Math.Round(g / n) << 8) | (int)Math.Round(bl / n);
        }).ToList();
    }

    /// <summary>GIF LZW (variable code size, clear when the table is full).</summary>
    static List<byte> Lzw(byte[] px, int minCode)
    {
        var outp = new List<byte>();
        int clear = 1 << minCode, eoi = clear + 1, size = minCode + 1, next = eoi + 1;
        int bitBuf = 0, bitCnt = 0;
        void Put(int code)
        {
            bitBuf |= code << bitCnt; bitCnt += size;
            while (bitCnt >= 8) { outp.Add((byte)(bitBuf & 255)); bitBuf >>= 8; bitCnt -= 8; }
        }
        var dict = new Dictionary<int, int>();
        Put(clear);
        int cur = px[0];
        for (int i = 1; i < px.Length; i++)
        {
            int k = px[i], key = (cur << 8) | k;
            if (dict.TryGetValue(key, out var code)) { cur = code; continue; }
            Put(cur);
            if (next < 4096)
            {
                dict[key] = next++;
                if (next > (1 << size) && size < 12) size++;
            }
            else { Put(clear); dict.Clear(); size = minCode + 1; next = eoi + 1; }
            cur = k;
        }
        Put(cur); Put(eoi);
        if (bitCnt > 0) outp.Add((byte)(bitBuf & 255));
        return outp;
    }
}
