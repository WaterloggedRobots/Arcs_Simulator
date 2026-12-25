using Avalonia;
using Avalonia.Controls;
using Avalonia.Media;
using Avalonia.Media.Imaging;
using Avalonia.Threading;
using ArcsSim.Desktop.Viewer;
using ArcsSim.MathUtil;
using ArcsSim.Runtime;
using SkiaSharp;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop;

/// <summary>Saved path previews (path_preview.py): recording a stored path's replay from a Main View's
/// camera into a GIF, and showing it while the pointer is over the path in the Bookmarks list.</summary>
public sealed partial class MainWindow
{
    bool _previewBusy;

    /// <summary>From the scene pump: take a queued recording, build its frames and render them offscreen.</summary>
    void PumpPreviews()
    {
        var view = _sets.Select(s => s._view).FirstOrDefault(v => v.Live);
        if (view == null || _previewBusy || _robot == null || Volatile.Read(ref _robot.Loading) > 0) return;   // wait for the arm's meshes
        Sim.PreviewJob job = null; var frames = new List<System.Text.Json.Nodes.JsonObject>();
        TryLocked(s =>
        {
            job = s.TakePreviewJob();
            if (job != null) foreach (var t in job.Times) frames.Add(s.SceneFrameAt(Sim.PreviewQAt(job.Samples, t)));
        });
        if (job == null) return;
        _previewBusy = true;
        try
        {
            var scenes = frames.Select(f => SceneBuilder.Build(f, _robot, path => UserMesh(path), RobotFor)).ToList();
            foreach (var sc in scenes) sc.Gizmo = null;
            view.Capture(new Viewport3D.CaptureJob
            {
                Scenes = scenes, W = Sim.PreviewW, H = Sim.PreviewH,
                Done = (cj, err) =>
                {
                    if (err != null || cj.Frames.Count < 2) { Finish(job.Pid, err ?? "no frames"); return; }
                    Task.Run(() =>
                    {
                        try
                        {
                            var small = cj.Frames.Select(f => Half(f, cj.W, cj.H)).ToList();
                            var gif = GifWriter.Encode(small, cj.W / 2, cj.H / 2, job.FrameMs);
                            Directory.CreateDirectory(Sim.PreviewsDir);
                            File.WriteAllBytes(Sim.PreviewFile(job.Pid), gif);
                            Dispatcher.UIThread.Post(() => Finish(job.Pid, null));
                        }
                        catch (Exception e) { Dispatcher.UIThread.Post(() => Finish(job.Pid, "save failed: " + e.Message)); }
                    });
                },
            });
        }
        catch (Exception e) { Finish(job.Pid, "render failed: " + e.Message); }

        void Finish(string pid, string err)
        {
            _previewBusy = false;
            _ = Locked(s => s.PreviewDone(pid, err));
        }
    }

    /// <summary>RGB w x h to w/2 x h/2 (2 x 2 average).</summary>
    static byte[] Half(byte[] src, int w, int h)
    {
        int w2 = w / 2, h2 = h / 2;
        var o = new byte[w2 * h2 * 3];
        for (int y = 0; y < h2; y++)
            for (int x = 0; x < w2; x++)
                for (int c = 0; c < 3; c++)
                {
                    int a = ((2 * y) * w + 2 * x) * 3 + c, b = a + w * 3;
                    o[(y * w2 + x) * 3 + c] = (byte)((src[a] + src[a + 3] + src[b] + src[b + 3] + 2) / 4);
                }
        return o;
    }

    /// <summary>The hover hint for a saved path row (240 x 150, the page's size).</summary>
    static void AttachPathPreview(Control row, string pid, string name)
    {
        ToolTip.SetShowDelay(row, 150);
        ToolTip.SetPlacement(row, PlacementMode.Right);
        row.PointerEntered += (_, _) => ToolTip.SetTip(row, new PathPreviewView(pid, name));
    }

    sealed class PathPreviewView : StackPanel
    {
        readonly string _pid;
        readonly Image _img = new() { Width = 320, Height = 200, Stretch = Stretch.Uniform, IsVisible = false };
        readonly TextBlock _msg = new() { Text = "Loading preview…", Foreground = new SolidColorBrush(Color.Parse("#b0b0b8")), FontSize = 12, Width = 320, Height = 200, TextAlignment = TextAlignment.Center, Padding = new Thickness(0, 90, 0, 0) };
        DispatcherTimer _timer;
        List<Bitmap> _frames;
        int _k;

        public PathPreviewView(string pid, string name)
        {
            _pid = pid; Spacing = 4;
            Children.Add(new TextBlock { Text = name, FontWeight = FontWeight.SemiBold, FontSize = 12 });
            Children.Add(_img); Children.Add(_msg);
        }

        protected override void OnAttachedToVisualTree(VisualTreeAttachmentEventArgs e)
        {
            base.OnAttachedToVisualTree(e);
            _ = Load();
        }

        protected override void OnDetachedFromVisualTree(VisualTreeAttachmentEventArgs e)
        {
            base.OnDetachedFromVisualTree(e);
            _timer?.Stop(); _timer = null;
        }

        async Task Load()
        {
            var st = await Locked(s => s.PreviewStatus(_pid));
            if (!B(st["has"]) && Str(st["state"]) == "none") { await Locked(s => s.MakePreview(_pid)); st = await Locked(s => s.PreviewStatus(_pid)); }   // came with a file
            while (Str(st["state"]) == "recording")
            {
                _msg.Text = "Recording the preview…"; await Task.Delay(300);
                if (Avalonia.VisualTree.VisualExtensions.GetVisualParent(this) == null) return;
                st = await Locked(s => s.PreviewStatus(_pid));
            }
            if (!B(st["has"])) { _msg.Text = "No preview available"; return; }
            var (frames, ms) = await Task.Run(() => Decode(Sim.PreviewFile(_pid)));
            if (frames == null || frames.Count == 0) { _msg.Text = "No preview available"; return; }
            _frames = frames; _k = 0;
            _img.Source = frames[0]; _img.IsVisible = true; _msg.IsVisible = false;
            if (frames.Count > 1)
            {
                _timer = new DispatcherTimer(TimeSpan.FromMilliseconds(Math.Max(20, ms)), DispatcherPriority.Background, (_, _) =>
                {
                    _k = (_k + 1) % _frames.Count; _img.Source = _frames[_k];
                });
                _timer.Start();
            }
        }

        /// <summary>A GIF's frames (each composed over the one before) and its frame time.</summary>
        static (List<Bitmap>, int) Decode(string path)
        {
            try
            {
                using var codec = SKCodec.Create(path);
                if (codec == null) return (null, 0);
                var info = new SKImageInfo(codec.Info.Width, codec.Info.Height, SKColorType.Bgra8888, SKAlphaType.Premul);
                int n = Math.Max(1, codec.FrameCount);
                var outp = new List<Bitmap>();
                using var bmp = new SKBitmap(info);
                int ms = 100;
                for (int i = 0; i < n; i++)
                {
                    var opts = new SKCodecOptions(i, i == 0 ? -1 : i - 1);
                    codec.GetPixels(info, bmp.GetPixels(), opts);
                    if (i == 0 && codec.FrameInfo.Length > 0) ms = codec.FrameInfo[0].Duration;
                    using var data = bmp.Encode(SKEncodedImageFormat.Png, 100);
                    using var st = new MemoryStream(data.ToArray());
                    outp.Add(new Bitmap(st));
                }
                return (outp, ms <= 0 ? 100 : ms);
            }
            catch { return (null, 0); }
        }
    }
}
