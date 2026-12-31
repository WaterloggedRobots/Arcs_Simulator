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

/// <summary>The Camera View panel (index.html #camPane): tabs All + one per camera. Sim cameras render the scene from the
/// camera; webcam / OpenCV / Sony cameras show their latest frame; one that is switched off says so, with a button that turns it on. Without a camera the dock shows it only as thick as a bar.</summary>
public sealed partial class MainWindow
{
    StackPanel _camTabs; Grid _camBody; Border _camBar; TextBlock _noCams; bool _camShow, _camOpen; CheckBox _camKeep;
    string _camTab = "all", _camSig = "";
    readonly Dictionary<string, CamView> _camViews = new();
    volatile Dictionary<string, (Vector3 eye, Vector3 fwd, Vector3 up)> _camPoses = new();

    sealed class CamView
    {
        public string Id, Type, Name;
        public Viewport3D View; public Image Img; public TextBlock Msg; public Panel Root;
        public Controls.CameraMarkers Marks; public Button TurnOn;
        public byte[] LastFrame;
    }

    static bool IsLive(string type) => type is "webcam" or "opencv" or "sony";

    Control BuildCameraView()
    {
        _camTabs = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 2, VerticalAlignment = VerticalAlignment.Bottom };
        _camBar = new Border
        {
            Background = Br("#191919"), BorderBrush = PanelB, BorderThickness = new Thickness(0, 0, 0, 1), Padding = new Thickness(6, 0), ClipToBounds = true, IsVisible = false,
            Child = new ScrollViewer { Content = _camTabs, HorizontalScrollBarVisibility = Avalonia.Controls.Primitives.ScrollBarVisibility.Hidden, VerticalScrollBarVisibility = Avalonia.Controls.Primitives.ScrollBarVisibility.Disabled },
        };
        _camBody = new Grid();
        _noCams = new TextBlock { Text = "No cameras", Foreground = MutedB, FontSize = 13, HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center };   // in a window of its own
        var body = new Panel { Background = Br("#242424"), Children = { _noCams, _camBody } };
        var col = new Grid { RowDefinitions = new RowDefinitions("Auto,*") };
        _camBar.Height = 28; col.Children.Add(_camBar);
        Grid.SetRow(body, 1); col.Children.Add(body);
        new DispatcherTimer(TimeSpan.FromMilliseconds(80), DispatcherPriority.Background, (_, _) => PumpLiveFrames()).Start();
        // without a camera: open all the same, to give it its size
        _camKeep = ExpandBox(); _camKeep.VerticalAlignment = VerticalAlignment.Center; _camKeep.Margin = new Thickness(12, 0, 0, 0); _camKeep.HorizontalAlignment = HorizontalAlignment.Left; _camKeep.IsVisible = false;
        return Headed(PanelBar("cams", "Camera View", _camKeep), col);
    }

    CheckBox ExpandBox()
    {
        var c = new CheckBox { Content = "Expand", FontSize = 12, MinHeight = 0, IsChecked = _camOpen };
        c.IsCheckedChanged += (_, _) => { if (_syncing || c.IsChecked == _camOpen) return; _camOpen = c.IsChecked == true; SyncCamThin(); Main.SaveDock(); };
        return c;
    }

    /// <summary>Camera View is open while there is a camera, or its Expand is ticked.</summary>
    void SyncCamThin()
    {
        _camBar.IsVisible = _camShow; _noCams.IsVisible = !_camShow; _camKeep.IsChecked = _camOpen;
        _camKeep.IsVisible = !_camShow && Main._dock?.Docked(IdOf("cams")) == true;
        Main._dock?.SetThin(IdOf("cams"), !_camShow && !_camOpen);
    }

    /// <summary>The empty Camera View was clicked: it lights up, with the checkbox that opens it beside it.</summary>
    void PickThin(string id, Border strip)
    {
        var box = SetOf(id).ExpandBox(); var fly = new Flyout { Content = new StackPanel { Spacing = 4, Children = { T("Camera View", 12, MutedB), box } }, Placement = PlacementMode.Pointer };
        box.IsCheckedChanged += (_, _) => fly.Hide();
        fly.Closed += (_, _) => strip.Classes.Remove("on");
        strip.Classes.Add("on"); fly.ShowAt(strip);
    }

    static bool CamOn(JsonObject cam) => !(cam["enabled"] is JsonNode e && e.GetValueKind() == System.Text.Json.JsonValueKind.False);
    /// <summary>A camera's master switch: off, neither a block nor the timeline runs it (Sim.CamMaster).</summary>
    async Task TurnCamera(string id, bool on)
    {
        var c = new JsonObject { ["enabled"] = on }; if (!on) c["recording"] = false;
        await Call("/api/object_props", new JsonObject { ["id"] = id, ["camera"] = c });
        _propKey = null; await PollStatus();
    }

    int _camRefusedNo;
    void TellCamRefused(JsonObject r)
    {
        int no = r == null ? 0 : (int)D(r["no"]); if (no == _camRefusedNo) return;
        _camRefusedNo = no; if (r != null) CamOffBubble(Str(r["name"]));
    }
    int _filmNo;
    /// <summary>Where a recording was saved, or why it wasn't (Sim.TickFilms).</summary>
    void TellFilms(JsonArray news)
    {
        foreach (var f in (news ?? new()).OfType<JsonObject>().Where(f => (int)D(f["no"]) > _filmNo)) { _filmNo = (int)D(f["no"]); Toast(I18n.T(Str(f["text"])), B(f["warn"])); }
    }
    void CamOffBubble(string name) => Toast(I18n.T("Warning:") + " " + I18n.T($"{name} is switched off in Object Properties: it doesn't run"), true);

    /// <summary>The scene's cameras, Sim Arm Cursor first: (id, type, name, record). The type of one that is switched off is "off".</summary>
    static List<(string id, string type, string name, JsonObject cam)> Cameras(JsonObject st)
    {
        var o = new List<(string, string, string, JsonObject)>();
        static string Cam(string n) => n.EndsWith("camera", StringComparison.OrdinalIgnoreCase) ? n : n + " camera";
        if (st?["sim_camera"] is JsonObject sc)
            o.Add(("sim", CamOn(sc) ? Str(sc["type"]) ?? "sim" : "off", "Sim Arm Cursor camera", sc));
        foreach (var obj in (st?["scene_objects"] as JsonArray ?? new()).OfType<JsonObject>())
        {
            if (obj["camera"] is not JsonObject c) continue;
            o.Add((Str(obj["id"]), CamOn(c) ? Str(obj["cam_type"]) ?? Str(c["type"]) ?? "sim" : "off", Cam(Str(obj["name"]) ?? Str(obj["id"])), c));
        }
        return o;
    }

    /// <summary>Status poll: open the panel or make it thin, tabs, which views.</summary>
    void SyncCameraPane(JsonObject st)
    {
        var cams = Cameras(st);
        bool show = cams.Count > 0;
        if (_camShow != show)
        {
            _camShow = show; SyncCamThin();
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
                    Background = Br("#b01a1a1a"), CornerRadius = new CornerRadius(3), Padding = new Thickness(6, 2), Margin = new Thickness(6),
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
        // the button is for the master switch; one that a program has off waits for the program
        foreach (var v in _camViews.Values)
            if (v.TurnOn != null) v.TurnOn.IsVisible = (st["scene_objects"] as JsonArray ?? new()).OfType<JsonObject>().FirstOrDefault(o => Str(o["id"]) == v.Id) is not { } so || !B(so["cam_master"]);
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
        if (type == "off")
        {
            v.TurnOn = Btn("Turn on", "act outline"); v.TurnOn.Height = 30; v.TurnOn.Padding = new Thickness(16, 0); v.TurnOn.HorizontalAlignment = HorizontalAlignment.Center;
            v.TurnOn.Click += async (_, _) => { await TurnCamera(id, true); };
            var off = T("Camera is off", 13, MutedB); off.HorizontalAlignment = HorizontalAlignment.Center;
            v.Root.Children.Add(new StackPanel { Spacing = 10, HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center, Children = { off, v.TurnOn } });
            return v;
        }
        if (IsLive(type))
        {
            v.Img = new Image { Stretch = Stretch.Uniform };
            v.Msg = new TextBlock { Text = "Camera not connected", Foreground = MutedB, FontSize = 13, HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center, TextWrapping = TextWrapping.Wrap, Margin = new Thickness(12) };
            v.Root.Children.Add(v.Img); v.Root.Children.Add(v.Msg);
        }
        else
        {
            v.View = new Viewport3D { IsHitTestVisible = false, Focusable = false, HidePick = id == "sim" ? "sim" : "obj:" + id };
            v.View.Pov = () => _camPoses.TryGetValue(id, out var p) ? (p.eye, p.fwd, p.up, _camFov.TryGetValue(id, out var f) ? f : 60f) : null;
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
        var box = new Avalonia.Controls.Shapes.Rectangle { Stroke = Br("#de8078"), StrokeThickness = 2, IsVisible = false, IsHitTestVisible = false };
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
        if (frame == null) return;   // also before there is a view: the next frame only comes when something moves
        var d = new Dictionary<string, (Vector3, Vector3, Vector3)>();
        void Put(string id, JsonNode p, bool tool = false)
        {
            if (p is not JsonArray) return;
            var m = SceneBuilder.PoseM(p);
            var eye = m.Translation;
            // the Sim Arm Cursor's camera looks out of the tool (+z); a camera object along its -z
            var fwd = (tool ? 1 : -1) * Vector3.Normalize(Vector3.TransformNormal(Vector3.UnitZ, m));
            var up = Vector3.Normalize(Vector3.TransformNormal(Vector3.UnitY, m));
            d[id] = (eye, fwd, up);
        }
        Put("sim", frame["sim_cursor"], true);
        foreach (var o in (frame["objects"] as JsonArray ?? new()).OfType<JsonObject>()) Put(Str(o["id"]), o["p"]);
        _camPoses = d;
        foreach (var v in _camViews.Values) if (v.View != null) v.View.Scene = _view.Scene;
    }

    void PumpLiveFrames()
    {
        if (!Shown("cams")) return;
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
