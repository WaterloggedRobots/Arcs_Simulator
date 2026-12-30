using ArcsSim.Desktop.Viewer;
using Avalonia.Controls;
using Avalonia.Threading;
using SkiaSharp;

namespace ArcsSim.Desktop;

/// <summary>What a phone needs from the window: the pictures of a Sim camera or of the 3D view it looks at (Server/PhoneView.cs), and the answer when one that found
/// this PC by itself wants in (Server/PhoneLink.cs).</summary>
public sealed partial class MainWindow
{
    const int PhoneW = 640, PhoneH = 360;
    bool _phoneDrawing; long _phoneDrawn; string _phoneAsk;

    /// <summary>From the scene pump: at most 15 pictures a second, one at a time.</summary>
    void PumpPhoneView()
    {
        if (this != Main || _phoneDrawing || Server.PhoneView.Wanted is not string id || Environment.TickCount64 - _phoneDrawn < 66) return;
        var view = _sets.Select(s => s._view).FirstOrDefault(v => v.Live);
        if (view?.Scene == null) return;
        (System.Numerics.Vector3, System.Numerics.Vector3, System.Numerics.Vector3, float)? pov = null;   // the 3D view: as it stands in the window
        if (id != Server.PhoneView.Scene) { if (!_camPoses.TryGetValue(id, out var p)) return; pov = (p.eye, p.fwd, p.up, _camFov.TryGetValue(id, out var f) ? f : 60f); }
        _phoneDrawing = true; _phoneDrawn = Environment.TickCount64;
        view.Capture(new Viewport3D.CaptureJob
        {
            Scenes = new() { view.Scene }, W = PhoneW, H = PhoneH, HidePick = "obj:" + id, Pov = pov,
            Done = (job, err) =>
            {
                if (err != null || job.Frames.Count == 0) { _phoneDrawing = false; return; }
                Task.Run(() => { try { Server.PhoneView.Put(id, Jpeg(job.Frames[0], job.W, job.H)); } catch (Exception e) { Log.Error("phone picture", e); } finally { _phoneDrawing = false; } });
            },
        });
    }

    static byte[] Jpeg(byte[] rgb, int w, int h)
    {
        using var bmp = new SKBitmap(new SKImageInfo(w, h, SKColorType.Rgba8888, SKAlphaType.Opaque));
        var px = new byte[w * h * 4];
        for (int i = 0, j = 0; i < rgb.Length; i += 3, j += 4) { px[j] = rgb[i]; px[j + 1] = rgb[i + 1]; px[j + 2] = rgb[i + 2]; px[j + 3] = 255; }
        System.Runtime.InteropServices.Marshal.Copy(px, 0, bmp.GetPixels(), px.Length);
        using var img = SKImage.FromBitmap(bmp); using var data = img.Encode(SKEncodedImageFormat.Jpeg, 80);
        return data.ToArray();
    }

    /// <summary>Status poll: "Allow this phone?", with the code the phone shows as well. It closes when the phone has given up.</summary>
    void AskAboutPhone()
    {
        if (this != Main || _phoneAsk != null) return;
        var (token, name, code) = Server.PhoneLink.Asking();
        if (token == null) return;
        _phoneAsk = token;
        var body = new StackPanel { Spacing = 8, Children = { new TextBlock { Text = name, Classes = { "noi18n" }, FontSize = 15 }, new TextBlock { Text = code, Classes = { "noi18n" }, FontSize = 34, FontWeight = Avalonia.Media.FontWeight.Bold, LetterSpacing = 6 }, Dialogs.Dialogs.Note("The phone shows the same number.") } };
        var card = Dialogs.Dialogs.Card("Let this phone connect?", body, ("No", "stop", false), ("Allow", "play", true));
        var gone = new DispatcherTimer(TimeSpan.FromMilliseconds(500), DispatcherPriority.Background, (_, _) => { if (Server.PhoneLink.Asking().token != token) card.Close(null); });
        gone.Start();
        _ = Show();
        async Task Show()
        {
            try { var r = await card.ShowDialog<object>(Dialogs.Dialogs.Front(this)); if (r is bool yes) Server.PhoneLink.Decide(token, yes); else Server.PhoneLink.Decide(token, false); }
            catch (Exception e) { Log.Error("phone question", e); }
            finally { gone.Stop(); _phoneAsk = null; }
        }
    }
}
