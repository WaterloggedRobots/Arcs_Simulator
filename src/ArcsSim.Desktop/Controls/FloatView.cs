using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Threading;
using ArcsSim.Desktop.Viewer;

namespace ArcsSim.Desktop.Controls;

/// <summary>
/// The small sim view over the workspace of the popped-out program window. It shows the main 3D view from the same side.
/// In the picture, left drag turns, right drag pans and the wheel zooms, for both views at once. Drag it by its title anywhere
/// inside <see cref="Area"/>, stretch it by its edges and corners; near the area's edges it is pulled to them. It keeps its distance to the nearest edges when the area changes. Double-click asks for the main window.
/// </summary>
public sealed class FloatView : Border
{
    const double Edge = 7, Bar = 24, Gap = 10, Pull = 36, ChipW = 132, RoomMin = 90;
    static readonly Size Min = new(200, 150);

    readonly Viewport3D _view, _main; readonly Border _pic; readonly Button _minBtn;
    Rect _area; Size _size = new(340, 236);
    // where it is: distances to the nearest side edge and the nearest of top and bottom
    double _dx = Gap, _dy = Gap; bool _right = true, _bottom = true;
    bool _on; public bool Mini { get; private set; }

    /// <summary>Moved, stretched or minimised by the user.</summary>
    public event Action Edited;
    public event Action MainAsked;

    static IBrush B(string c) => new SolidColorBrush(Color.Parse(c));

    public FloatView(Viewport3D main)
    {
        _main = main; _view = new Viewport3D { Follow = main, IsHitTestVisible = false, Focusable = false };
        main.CameraMoved += Redraw;
        Background = B("#26272e"); BorderBrush = B("#4a4c58"); BorderThickness = new Thickness(1); CornerRadius = new CornerRadius(6);
        BoxShadow = BoxShadows.Parse("0 4 14 0 #80000000"); ClipToBounds = false; IsVisible = false;
        HorizontalAlignment = HorizontalAlignment.Left; VerticalAlignment = VerticalAlignment.Top;
        _minBtn = new Button { Classes = { "tiny" }, Height = 18, Focusable = false, VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(0, 0, 4, 0), Cursor = new Cursor(StandardCursorType.Arrow) };
        _minBtn.Click += (_, _) => { SetMini(!Mini); Edited?.Invoke(); };
        DockPanel.SetDock(_minBtn, Dock.Right);
        var bar = new DockPanel { Height = Bar, Children = { _minBtn, new TextBlock { Text = "Robot Arm", FontSize = 11.5, Foreground = B("#c8c9d2"), Margin = new Thickness(9, 0, 4, 0), VerticalAlignment = VerticalAlignment.Center } } };
        DockPanel.SetDock(bar, Dock.Top);
        _pic = new Border { Child = _view, Margin = new Thickness(3, 0, 3, 3), ClipToBounds = true };
        Child = new DockPanel { Children = { bar, _pic } };
        SetMini(false);
    }

    /// <summary>The part of the panel it may cover.</summary>
    public Rect Area { get => _area; set { if (_area == value) return; _area = value; Place(); } }

    public bool On { get => _on; set { _on = value; Place(); Redraw(); } }

    /// <summary>Takes over the main view's newest scene.</summary>
    public void SyncScene() { if (Drawing && _view.Scene != _main.Scene) _view.Scene = _main.Scene; }
    public bool Drawing => IsVisible && !Mini;
    void Redraw() { if (Drawing) { SyncScene(); _view.RequestNextFrameRendering(); } }

    void SetMini(bool mini)
    {
        Mini = mini; _pic.IsVisible = !mini;
        _minBtn.Content = new Avalonia.Controls.Shapes.Path
        {
            Data = Geometry.Parse(mini ? "M1.5,2.5 L10.5,2.5 L10.5,9.5 L1.5,9.5 Z" : "M2,6 L10,6"), Stroke = B("#e8e8ea"), StrokeThickness = 1.4,
            Width = 12, Height = 12, Stretch = Stretch.None, HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center,
        };
        ToolTip.SetTip(_minBtn, mini ? "Restore" : "Minimise");
        Place();
        if (!mini) DispatcherTimer.RunOnce(Redraw, TimeSpan.FromMilliseconds(150));   // its GL context is new once it shows again
    }

    // ------------------------------------------------------------------ place
    Size Shown => Mini ? new(Math.Min(ChipW, _area.Width), Bar + 2) : new(Math.Min(_size.Width, _area.Width), Math.Min(_size.Height, _area.Height));

    Rect Box
    {
        get
        {
            var s = Shown;
            double x = _right ? _area.Right - _dx - s.Width : _area.X + _dx, y = _bottom ? _area.Bottom - _dy - s.Height : _area.Y + _dy;
            return new(Fit(x, _area.X, _area.Right - s.Width), Fit(y, _area.Y, _area.Bottom - s.Height), s.Width, s.Height);
        }
    }
    static double Fit(double v, double lo, double hi) => Math.Max(lo, Math.Min(v, hi));

    void Place()
    {
        IsVisible = _on && _area.Width >= RoomMin && _area.Height >= Bar + 2;
        if (!IsVisible) return;
        var b = Box; Width = b.Width; Height = b.Height; Margin = new Thickness(b.X, b.Y, 0, 0);
    }

    /// <summary>Remember a place by its nearest edges.</summary>
    void MoveTo(Rect r)
    {
        _right = _area.Right - r.Right < r.X - _area.X; _bottom = _area.Bottom - r.Bottom < r.Y - _area.Y;
        _dx = Math.Max(0, _right ? _area.Right - r.Right : r.X - _area.X); _dy = Math.Max(0, _bottom ? _area.Bottom - r.Bottom : r.Y - _area.Y);
        Place();
    }

    /// <summary>A soft pull towards `to`: stronger the nearer it is, none beyond <see cref="Pull"/>.</summary>
    static double Pulled(double v, double to) { double d = v - to; return Math.Abs(d) < Pull ? to + d * Math.Abs(d) / Pull : v; }
    static double Pulled(double v, double lo, double hi) => Math.Abs(v - lo) <= Math.Abs(v - hi) ? Pulled(v, lo) : Pulled(v, hi);

    // ------------------------------------------------------------------ pointer
    (Point at, Rect box, int sx, int sy, bool moved)? _grab; DispatcherTimer _settle;
    (Point at, bool pan)? _look;   // turning or panning the picture

    (int sx, int sy) EdgeAt(Point p)
    {
        if (Mini) return (0, 0);
        double c = Edge * 2;   // corners reach a little further
        int sx = p.X < Edge ? -1 : p.X > Bounds.Width - Edge ? 1 : 0, sy = p.Y < Edge ? -1 : p.Y > Bounds.Height - Edge ? 1 : 0;
        if (sy != 0 && sx == 0) sx = p.X < c ? -1 : p.X > Bounds.Width - c ? 1 : 0;
        if (sx != 0 && sy == 0) sy = p.Y < c ? -1 : p.Y > Bounds.Height - c ? 1 : 0;
        return (sx, sy);
    }

    static StandardCursorType CursorFor(int sx, int sy) => (sx, sy) switch
    {
        (0, 0) => StandardCursorType.SizeAll, (0, _) => StandardCursorType.SizeNorthSouth, (_, 0) => StandardCursorType.SizeWestEast,
        (-1, -1) => StandardCursorType.TopLeftCorner, (1, 1) => StandardCursorType.BottomRightCorner, (1, -1) => StandardCursorType.TopRightCorner, _ => StandardCursorType.BottomLeftCorner,
    };

    protected override void OnPointerPressed(PointerPressedEventArgs e)
    {
        base.OnPointerPressed(e);
        e.Handled = true;   // nothing goes through to the blocks
        if (_grab != null || _look != null) return;
        var pt = e.GetCurrentPoint(this);
        var (sx, sy) = EdgeAt(pt.Position);
        bool left = pt.Properties.IsLeftButtonPressed, picture = !Mini && pt.Position.Y > Bar;
        if (picture && (!left || sx == 0 && sy == 0))
        {
            if (left && e.ClickCount == 2) { MainAsked?.Invoke(); return; }
            _look = (pt.Position, !left); e.Pointer.Capture(this);
            return;
        }
        if (!left) return;
        _settle?.Stop();
        _grab = (e.GetPosition(Parent as Visual), Box, sx, sy, false);
        e.Pointer.Capture(this);
    }

    protected override void OnPointerMoved(PointerEventArgs e)
    {
        base.OnPointerMoved(e); e.Handled = true;
        if (_look is var (from, pan))
        {
            var p = e.GetPosition(this); var by = p - from; _look = (p, pan);
            double k = _view.Camera.Distance / _main.Camera.Distance;   // a narrow picture stands further back
            _main.Steer(c => { if (pan) c.Pan((float)(by.X * k), (float)(by.Y * k), (float)_view.Bounds.Height); else c.Orbit((float)by.X, (float)by.Y); });
            return;
        }
        if (_grab is not var (at, b, sx, sy, moved))
        {
            var p = e.GetPosition(this); var (ex, ey) = EdgeAt(p);
            SetCursor(!Mini && ex == 0 && ey == 0 && p.Y > Bar ? StandardCursorType.Arrow : CursorFor(ex, ey));
            return;
        }
        var d = e.GetPosition(Parent as Visual) - at;
        if (!moved && Math.Abs(d.X) + Math.Abs(d.Y) < 4) return;
        _grab = (at, b, sx, sy, true);
        var a = _area;
        if (sx == 0 && sy == 0)
        {
            double x = Fit(b.X + d.X, a.X, a.Right - b.Width), y = Fit(b.Y + d.Y, a.Y, a.Bottom - b.Height);
            MoveTo(new(Fit(Pulled(x, a.X + Gap, a.Right - b.Width - Gap), a.X, a.Right - b.Width), Fit(Pulled(y, a.Y + Gap, a.Bottom - b.Height - Gap), a.Y, a.Bottom - b.Height), b.Width, b.Height));
            return;
        }
        double l = b.X, t = b.Y, r = b.Right, m = b.Bottom, mw = Math.Min(Min.Width, a.Width), mh = Math.Min(Min.Height, a.Height);
        if (sx < 0) l = Fit(Pulled(l + d.X, a.X + Gap), a.X, r - mw); else if (sx > 0) r = Math.Max(l + mw, Math.Min(Pulled(r + d.X, a.Right - Gap), a.Right));
        if (sy < 0) t = Fit(Pulled(t + d.Y, a.Y + Gap), a.Y, m - mh); else if (sy > 0) m = Math.Max(t + mh, Math.Min(Pulled(m + d.Y, a.Bottom - Gap), a.Bottom));
        _size = new(r - l, m - t);
        MoveTo(new(l, t, r - l, m - t));
    }

    StandardCursorType? _cursor;
    void SetCursor(StandardCursorType c) { if (_cursor == c) return; _cursor = c; Cursor = new Cursor(c); }

    protected override void OnPointerReleased(PointerReleasedEventArgs e)
    {
        base.OnPointerReleased(e); e.Handled = true;
        End(); e.Pointer.Capture(null);
    }
    protected override void OnPointerCaptureLost(PointerCaptureLostEventArgs e) { base.OnPointerCaptureLost(e); End(); }
    protected override void OnPointerWheelChanged(PointerWheelEventArgs e) { base.OnPointerWheelChanged(e); e.Handled = true; if (!Mini && e.GetPosition(this).Y > Bar) _main.Steer(c => c.Zoom((float)e.Delta.Y)); }

    void End()
    {
        _look = null;
        if (_grab is not var (_, _, sx, sy, moved)) return;
        _grab = null;
        if (!moved) return;
        if (sx == 0 && sy == 0) Settle(); else Edited?.Invoke();
    }

    /// <summary>Let go within the pull of an edge: it slides the rest of the way.</summary>
    void Settle()
    {
        bool px = _dx < Pull / 2, py = _dy < Pull / 2;
        _settle?.Stop();
        _settle = new DispatcherTimer { Interval = TimeSpan.FromMilliseconds(16) };
        _settle.Tick += (_, _) =>
        {
            if (px) _dx += (Gap - _dx) * 0.35;
            if (py) _dy += (Gap - _dy) * 0.35;
            bool there = (!px || Math.Abs(_dx - Gap) < 0.5) && (!py || Math.Abs(_dy - Gap) < 0.5);
            if (there) { if (px) _dx = Gap; if (py) _dy = Gap; _settle.Stop(); }
            Place();
            if (there) Edited?.Invoke();
        };
        _settle.Start();
    }

    // ------------------------------------------------------------------ kept in the settings
    public double[] State
    {
        get => new[] { _size.Width, _size.Height, _dx, _dy, _right ? 1 : 0, _bottom ? 1 : 0, Mini ? 1 : 0 };
        set
        {
            if (value is not { Length: 7 }) return;
            _size = new(Math.Clamp(value[0], Min.Width, 4000), Math.Clamp(value[1], Min.Height, 4000));
            _dx = Math.Max(0, value[2]); _dy = Math.Max(0, value[3]); _right = value[4] > 0; _bottom = value[5] > 0;
            SetMini(value[6] > 0);
        }
    }
}
