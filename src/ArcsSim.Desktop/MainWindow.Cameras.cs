using System.Numerics;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Media.Imaging;
using Avalonia.Threading;
using ArcsSim.Desktop.Viewer;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop;

/// <summary>Camera view pane left of the world view (index.html #camPane): shown while any camera component is
/// enabled, with tabs All + one per camera. Sim cameras render the scene from the camera; webcam / OpenCV / Sony
/// cameras show their latest frame.</summary>
public sealed partial class MainWindow
{
    Grid _viewSplit; Border _camSplit; StackPanel _camTabs; Grid _camBody; Control _camCol;
    string _camTab = "all", _camSig = "";
    double _camW = -1;   // pane width in px once dragged (-1: 42 % of the view)
    readonly Dictionary<string, CamView> _camViews = new();
    volatile Dictionary<string, (Vector3 eye, Vector3 fwd, Vector3 up, float vfov)> _camPoses = new();

    sealed class CamView
    {
        public string Id, Type, Name;
        public Viewport3D View; public Image Img; public TextBlock Msg; public Panel Root;
        public Controls.CameraMarkers Marks;
        public byte[] LastFrame;
    }

    static bool IsLive(string type) => type is "webcam" or "opencv" or "sony";

    /// <summary>Wraps the world view: [camera pane | splitter | world view].</summary>
    Control WrapWithCameraPane(Control world)
    {
        _camW = Settings.Num(Settings.Load(), "cam_pane_w", -1);
        _viewSplit = new Grid { ColumnDefinitions = new ColumnDefinitions("0,0,*") };
        _camTabs = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 2, VerticalAlignment = VerticalAlignment.Bottom };
        var bar = new Border
        {
            Background = Br("#121316"), BorderBrush = PanelB, BorderThickness = new Thickness(0, 0, 0, 1), Padding = new Thickness(6, 0), ClipToBounds = true,
            Child = new ScrollViewer { Content = _camTabs, HorizontalScrollBarVisibility = Avalonia.Controls.Primitives.ScrollBarVisibility.Hidden, VerticalScrollBarVisibility = Avalonia.Controls.Primitives.ScrollBarVisibility.Disabled },
        };
        _camBody = new Grid { Background = Br("#2a2a2a") };
        var col = new Grid { RowDefinitions = new RowDefinitions("28,*"), IsVisible = false };
        col.Children.Add(bar);
        Grid.SetRow(_camBody, 1); col.Children.Add(_camBody);
        _camCol = col;
        _viewSplit.Children.Add(col);

        _camSplit = new Border { Background = Br("#16171b"), Cursor = new Cursor(StandardCursorType.SizeWestEast), IsVisible = false };
        ToolTip.SetTip(_camSplit, "Drag to resize camera / world views");
        double startX = 0, startW = 0; bool drag = false;
        _camSplit.PointerPressed += (_, e) => { drag = true; startX = e.GetPosition(_viewSplit).X; startW = _viewSplit.ColumnDefinitions[0].ActualWidth; e.Pointer.Capture(_camSplit); e.Handled = true; };
        _camSplit.PointerMoved += (_, e) =>
        {
            if (!drag) return;
            _camW = Math.Clamp(startW + e.GetPosition(_viewSplit).X - startX, 160, Math.Max(160, _viewSplit.Bounds.Width - 240));
            _viewSplit.ColumnDefinitions[0].Width = new GridLength(_camW);
        };
        _camSplit.PointerReleased += (_, e) => { if (drag) Settings.Save(new JsonObject { ["cam_pane_w"] = Math.Round(_camW) }); drag = false; e.Pointer.Capture(null); };
        Grid.SetColumn(_camSplit, 1); _viewSplit.Children.Add(_camSplit);
        Grid.SetColumn(world, 2); _viewSplit.Children.Add(world);

        new DispatcherTimer(TimeSpan.FromMilliseconds(80), DispatcherPriority.Background, (_, _) => PumpLiveFrames()).Start();
        return _viewSplit;
    }

    /// <summary>Enabled cameras, Sim Arm Cursor first: (id, type, name, record).</summary>
    static List<(string id, string type, string name, JsonObject cam)> EnabledCameras(JsonObject st)
    {
        var o = new List<(string, string, string, JsonObject)>();
        static string Cam(string n) => n.EndsWith("camera", StringComparison.OrdinalIgnoreCase) ? n : n + " camera";
        if (st?["sim_camera"] is JsonObject sc && !(sc["enabled"] is JsonNode e0 && e0.GetValueKind() == System.Text.Json.JsonValueKind.False))
            o.Add(("sim", Str(sc["type"]) ?? "sim", "Sim Arm Cursor camera", sc));
        foreach (var obj in (st?["scene_objects"] as JsonArray ?? new()).OfType<JsonObject>())
        {
            if (obj["camera"] is not JsonObject c) continue;
            if (c["enabled"] is JsonNode e && e.GetValueKind() == System.Text.Json.JsonValueKind.False) continue;
            o.Add((Str(obj["id"]), Str(obj["cam_type"]) ?? Str(c["type"]) ?? "sim", Cam(Str(obj["name"]) ?? Str(obj["id"])), c));
        }
        return o;
    }

    /// <summary>Status poll: show / hide the pane, tabs, which views.</summary>
    void SyncCameraPane(JsonObject st)
    {
        var cams = EnabledCameras(st);
        bool show = cams.Count > 0;
        if (_camCol.IsVisible != show)
        {
            _camCol.IsVisible = show; _camSplit.IsVisible = show;
            _viewSplit.ColumnDefinitions[0].Width = !show ? new GridLength(0) : _camW > 0 ? new GridLength(_camW) : new GridLength(42, GridUnitType.Star);
            _viewSplit.ColumnDefinitions[1].Width = new GridLength(show ? 5 : 0);
            _viewSplit.ColumnDefinitions[2].Width = new GridLength(show && _camW <= 0 ? 58 : 1, GridUnitType.Star);
        }
        if (!show) { if (_camViews.Count > 0) { _camBody.Children.Clear(); _camViews.Clear(); _camSig = ""; } return; }
        if (_camTab != "all" && !cams.Any(c => c.id == _camTab)) _camTab = "all";
        var shown = _camTab == "all" ? cams : cams.Where(c => c.id == _camTab).ToList();

        // fov for the render views
        var fov = cams.ToDictionary(c => c.id, c => (float)(Sim_Num(c.cam["vfov"]) ?? Sim_Num(c.cam["fov"]) ?? 60));
        _camFov = fov;

        string sig = _camTab + "|" + string.Join(",", cams.Select(c => $"{c.id}:{c.type}:{c.name}")) + "|" + string.Join(",", shown.Select(c => c.id));
        if (sig != _camSig)
        {
            _camSig = sig;
            _camTabs.Children.Clear();
            void Tab(string id, string label)
            {
                var b = Btn(label, "htab"); b.Classes.Set("on", id == _camTab); b.Height = 24; b.Padding = new Thickness(10, 0); b.FontSize = 11;
                b.Click += (_, _) => { _camTab = id; _ = Call("/api/camera", new JsonObject { ["preview_id"] = id }); SyncCameraPane(_status); };
                _camTabs.Children.Add(b);
            }
            Tab("all", "All");
            foreach (var c in cams) Tab(c.id, c.name);

            _camBody.Children.Clear(); _camBody.RowDefinitions.Clear();
            var keep = new HashSet<string>(shown.Select(c => c.id + ":" + c.type));
            foreach (var k in _camViews.Keys.ToList()) if (!keep.Contains(k)) _camViews.Remove(k);
            for (int i = 0; i < shown.Count; i++)
            {
                var c = shown[i];
                _camBody.RowDefinitions.Add(new RowDefinition(GridLength.Star));
                var key = c.id + ":" + c.type;
                if (!_camViews.TryGetValue(key, out var v)) _camViews[key] = v = MakeCamView(c.id, c.type);
                v.Name = c.name;
                var label = new Border
                {
                    Background = Br("#b0141518"), CornerRadius = new CornerRadius(3), Padding = new Thickness(6, 2), Margin = new Thickness(6),
                    HorizontalAlignment = HorizontalAlignment.Left, VerticalAlignment = VerticalAlignment.Top, IsHitTestVisible = false,
                    Child = T(c.name, 11, TextB), IsVisible = shown.Count > 1,
                };
                (v.Root.Parent as Panel)?.Children.Remove(v.Root);
                var cell = new Panel { Margin = new Thickness(0, i > 0 ? 2 : 0, 0, 0), Children = { v.Root, label } };
                Grid.SetRow(cell, i);
                _camBody.Children.Add(cell);
            }
            foreach (var v in _camViews.Values) if (v.View != null) v.View.Scene = _view.Scene;
            // views moved to a new cell get a new GL context: draw them again once it is up
            DispatcherTimer.RunOnce(() => { foreach (var v in _camViews.Values) v.View?.RequestNextFrameRendering(); }, TimeSpan.FromMilliseconds(150));
        }
        foreach (var c in shown)
            if (_camViews.TryGetValue(c.id + ":" + c.type, out var mv) && mv.Marks != null) mv.Marks.Type = Str(c.cam["marker"]) ?? "none";
        foreach (var c in shown)
        {
            if (!_camViews.TryGetValue(c.id + ":" + c.type, out var v) || v.Msg == null) continue;
            var obj = (st["scene_objects"] as JsonArray ?? new()).OfType<JsonObject>().FirstOrDefault(o => Str(o["id"]) == c.id);
            bool has = S.CamFrames.ContainsKey(c.id);
            v.Msg.Text = Str(obj?["cam_error"]) is { Length: > 0 } err ? err : "Camera not connected";
            v.Msg.IsVisible = !has;
        }
    }

    volatile Dictionary<string, float> _camFov = new();
    static double? Sim_Num(JsonNode n) => ArcsSim.Runtime.Sim.Num(n);

    CamView MakeCamView(string id, string type)
    {
        var v = new CamView { Id = id, Type = type, Root = new Panel { ClipToBounds = true } };
        if (IsLive(type))
        {
            v.Img = new Image { Stretch = Stretch.Uniform };
            v.Msg = new TextBlock { Text = "Camera not connected", Foreground = MutedB, FontSize = 13, HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center, TextWrapping = TextWrapping.Wrap, Margin = new Thickness(12) };
            v.Root.Children.Add(v.Img); v.Root.Children.Add(v.Msg);
        }
        else
        {
            v.View = new Viewport3D { IsHitTestVisible = false, Focusable = false, HidePick = id == "sim" ? "sim" : "obj:" + id };
            v.View.Pov = () => _camPoses.TryGetValue(id, out var p) ? p : null;
            v.View.Scene = _view.Scene;
            v.Root.Children.Add(v.View);
        }
        // framing marks on top of the picture (the Camera component's Marker)
        v.Marks = new Controls.CameraMarkers();
        if (v.Img != null) { var img = v.Img; v.Marks.Content = () => img.Source?.Size; }
        v.Root.Children.Add(v.Marks);
        if (type is "opencv" or "cv") v.Root.Children.Add(ClickLayer(v));
        return v;
    }

    /// <summary>Over a script camera's picture: a click, or a box dragged, goes to the script in the picture's pixels.</summary>
    Control ClickLayer(CamView v)
    {
        var box = new Avalonia.Controls.Shapes.Rectangle { Stroke = Br("#e05555"), StrokeThickness = 2, IsVisible = false, IsHitTestVisible = false };
        var layer = new Canvas { Background = Brushes.Transparent, Cursor = new Cursor(StandardCursorType.Cross), Children = { box } };
        Point? from = null;
        // where the picture sits in the layer (Stretch.Uniform)
        (Rect at, PixelSize px)? Picture()
        {
            if (v.Img.Source is not Bitmap b || b.PixelSize.Width < 1 || b.PixelSize.Height < 1) return null;
            double s = Math.Min(layer.Bounds.Width / b.PixelSize.Width, layer.Bounds.Height / b.PixelSize.Height);
            if (s <= 0) return null;
            var size = new Size(b.PixelSize.Width * s, b.PixelSize.Height * s);
            return (new Rect(new Point((layer.Bounds.Width - size.Width) / 2, (layer.Bounds.Height - size.Height) / 2), size), b.PixelSize);
        }
        Point In(Rect r, Point p) => new(Math.Clamp(p.X, r.X, r.Right), Math.Clamp(p.Y, r.Y, r.Bottom));
        static bool Drag(Point a, Point b) => Math.Abs(a.X - b.X) > 5 && Math.Abs(a.Y - b.Y) > 5;
        layer.PointerPressed += (_, e) =>
        {
            if (!e.GetCurrentPoint(layer).Properties.IsLeftButtonPressed || Picture() is not var (at, _) || !at.Contains(e.GetPosition(layer))) return;
            from = e.GetPosition(layer); e.Pointer.Capture(layer); e.Handled = true;
        };
        layer.PointerMoved += (_, e) =>
        {
            if (from is not Point a || Picture() is not var (at, _)) return;
            var b = In(at, e.GetPosition(layer)); var r = new Rect(a, b).Normalize();
            box.IsVisible = Drag(a, b);
            Canvas.SetLeft(box, r.X); Canvas.SetTop(box, r.Y); box.Width = r.Width; box.Height = r.Height;
        };
        layer.PointerCaptureLost += (_, _) => { from = null; box.IsVisible = false; };
        layer.PointerReleased += (_, e) =>
        {
            var start = from; from = null; box.IsVisible = false; e.Pointer.Capture(null);
            if (start is not Point a || Picture() is not var (at, px)) return;
            var b = In(at, e.GetPosition(layer));
            double U(Point p) => (p.X - at.X) / at.Width * px.Width;
            double V(Point p) => (p.Y - at.Y) / at.Height * px.Height;
            var msg = new JsonObject { ["id"] = v.Id };
            if (Drag(a, b)) msg["box"] = new JsonArray(U(a), V(a), U(b), V(b));
            else { msg["u"] = U(a); msg["v"] = V(a); }
            _ = Call("/api/cam_click", msg);
        };
        return layer;
    }

    /// <summary>Scene frame: where each sim camera is (y up; camera objects look along their -z like the frustum and the Python preview).</summary>
    void UpdateCameraPoses(JsonObject frame)
    {
        if (frame == null || _camViews.Count == 0) return;
        var fov = _camFov;
        var d = new Dictionary<string, (Vector3, Vector3, Vector3, float)>();
        void Put(string id, JsonNode p, bool tool = false)
        {
            if (p is not JsonArray) return;
            var m = SceneBuilder.PoseM(p);
            var eye = m.Translation;
            // the Sim Arm Cursor's camera looks out of the tool (+z); a camera object along its -z
            var fwd = (tool ? 1 : -1) * Vector3.Normalize(Vector3.TransformNormal(Vector3.UnitZ, m));
            var up = Vector3.Normalize(Vector3.TransformNormal(Vector3.UnitY, m));
            d[id] = (eye, fwd, up, fov.TryGetValue(id, out var f) ? f : 60f);
        }
        Put("sim", frame["sim_cursor"], true);
        foreach (var o in (frame["objects"] as JsonArray ?? new()).OfType<JsonObject>()) Put(Str(o["id"]), o["p"]);
        _camPoses = d;
        foreach (var v in _camViews.Values) if (v.View != null) v.View.Scene = _view.Scene;
    }

    void PumpLiveFrames()
    {
        if (!Shown("view")) return;
        foreach (var v in _camViews.Values)
        {
            if (v.Img == null) continue;
            if (!S.CamFrames.TryGetValue(v.Id, out var bytes) || bytes == null) continue;
            if (ReferenceEquals(bytes, v.LastFrame)) continue;
            v.LastFrame = bytes;
            try
            {
                var old = v.Img.Source as IDisposable;
                v.Img.Source = new Bitmap(new MemoryStream(bytes));
                old?.Dispose();
                if (v.Msg != null) v.Msg.IsVisible = false;
                v.Marks?.InvalidateVisual();
            }
            catch (Exception e) { Log.Error("camera frame", e); }
        }
    }
}
