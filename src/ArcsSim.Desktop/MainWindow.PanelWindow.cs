using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Interactivity;
using Avalonia.Media;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop;

/// <summary>The timeline / program panel in a window of its own: the header's "Pop out" button moves the panel there and
/// leaves a note in its place (dragged out, it leaves no note: MainWindow.Dock), "Put back" or closing that window returns it. The same controls move, so nothing is lost;
/// keys, messages and questions follow whichever of the two windows is in front.</summary>
public sealed partial class MainWindow
{
    Window _panelWin; Control _tlPanel; Button _popBtn; Panel _overlayHost;
    Control _popNote; TextBlock _popText; PixelPoint? _panelPos; Size _panelSize = new(1200, 760); WindowState _panelState = WindowState.Normal;

    /// <summary>The window of its own this set's timeline / program panel is in, or null.</summary>
    Window OwnTimeline => Copy ? _main._ownWins.GetValueOrDefault(IdOf("timeline")) : _panelWin;

    /// <summary>The app window being worked in: questions open over it.</summary>
    public Window FrontWindow => Copy ? _main.FrontWindow : _panelWin?.IsActive == true ? _panelWin : _ownWins.Values.FirstOrDefault(w => w.IsActive) ?? this;

    /// <summary>A window with an arrow out of it (pop out) or into it (put back).</summary>
    static Control PopIcon(bool back) => new Avalonia.Controls.Shapes.Path
    {
        Data = Geometry.Parse("M6,2.5 L1.5,2.5 L1.5,12.5 L11.5,12.5 L11.5,8 " + (back ? "M12.5,1.5 L6.5,7.5 M6.5,3.5 L6.5,7.5 L10.5,7.5" : "M6.5,7.5 L12.5,1.5 M8.5,1.5 L12.5,1.5 L12.5,5.5")),
        Stroke = Br("#e8e8ea"), StrokeThickness = 1.3, StrokeLineCap = PenLineCap.Round, StrokeJoin = PenLineJoin.Round,
        Width = 14, Height = 14, Stretch = Stretch.None, HorizontalAlignment = Avalonia.Layout.HorizontalAlignment.Center, VerticalAlignment = Avalonia.Layout.VerticalAlignment.Center,
    };

    Button BuildPopButton()
    {
        _popBtn = Btn("", "tiny"); _popBtn.Width = 32;
        _popBtn.Click += (_, _) =>
        {
            if (OwnTimeline is { } w) w.Close();
            else if (Copy) _main.PanelToWindow(IdOf("timeline"), new PixelPoint(_main.Position.X + 140, _main.Position.Y + 90), new Size(1000, 640));
            else PopOutPanel(true);
        };
        SyncPopButton();
        return _popBtn;
    }

    void SyncPopButton()
    {
        bool own = OwnTimeline != null;
        _popBtn.Content = PopIcon(own);
        ToolTip.SetTip(_popBtn, own ? "Put this panel back in the main window" : "Open this panel in its own window");
    }

    /// <summary>A panel of this set went into a window of its own, or back.</summary>
    void SyncOwn() { SyncPopButton(); SyncPopNote(); SyncFloat(); SyncCamThin(); }

    string PanelTitle => _progMode ? "Program" : "Timeline";

    void PopOutPanel(bool note)
    {
        _prog.Commit();
        _popNote ??= BuildPopNote();
        if (note) _dock.SetBody("timeline", _popNote); else _dock.Take("timeline");
        UpdateLayout();   // see PanelToWindow

        var host = new Panel { Children = { _tlPanel } };
        var w = _panelWin = new Window
        {
            Title = PanelTitle, Icon = App.Icon, Background = Background, Content = host,
            Width = _panelSize.Width, Height = _panelSize.Height, MinWidth = 640, MinHeight = 300,
            WindowStartupLocation = _panelPos == null ? WindowStartupLocation.CenterScreen : WindowStartupLocation.Manual,
        };
        if (_panelPos is PixelPoint at) w.Position = at;
        w.WindowState = _panelState;
        WirePanelKeys(w); WatchWindow(w);
        w.Activated += (_, _) => { MoveToasts(host); if (_panelBelow && WindowState != WindowState.Minimized) OwnPanel(true); };
        w.Closing += (_, _) =>
        {
            _prog.Commit();
            if (w.WindowState == WindowState.Normal) { _panelSize = w.ClientSize; _panelPos = w.Position; }
            _panelState = w.WindowState == WindowState.Maximized ? WindowState.Maximized : WindowState.Normal;
        };
        w.Closed += (_, _) => PutPanelBack(host);
        _panelBelow = false;
        SyncPopButton(); SyncPopNote(); SyncFloat();
        w.Show(this); SaveSoon();   // stays above the main window, so saved points can be dragged over from Bookmarks
    }

    /// <summary>What stands in the panel's place while it has its own window.</summary>
    Control BuildPopNote()
    {
        _popText = new TextBlock { FontSize = 14, Foreground = Br("#9a9ba6"), TextAlignment = TextAlignment.Center, TextWrapping = TextWrapping.Wrap };
        var back = Btn("Put back", "tiny"); back.Width = double.NaN; back.Padding = new Thickness(12, 0);
        back.Click += (_, _) => _panelWin?.Close();
        var show = Btn("Show window", "tiny"); show.Width = double.NaN; show.Padding = new Thickness(12, 0);
        show.Click += (_, _) => { if (_panelWin is not Window w) return; if (w.WindowState == WindowState.Minimized) w.WindowState = WindowState.Normal; OwnPanel(true); w.Activate(); };
        var row = new StackPanel { Orientation = Avalonia.Layout.Orientation.Horizontal, Spacing = 8, HorizontalAlignment = Avalonia.Layout.HorizontalAlignment.Center, Children = { show, back } };
        var note = new Border { Background = Br("#1b1c21"), ClipToBounds = true, Child = new StackPanel { Spacing = 10, Margin = new Thickness(16, 6), VerticalAlignment = Avalonia.Layout.VerticalAlignment.Center, Children = { _popText, row } } };
        return note;
    }

    void SyncPopNote()
    {
        if (OwnTimeline is not { } w) return;
        w.Title = PanelTitle; if (Copy) return;
        _popText.Text = _progMode ? "Workspace popped out in a separate window" : "Timeline popped out in a separate window";
    }

    void PutPanelBack(Panel host)
    {
        if (_shutting) return;
        ReleaseAllKeys();
        MoveToasts(_overlayHost);
        host.Children.Remove(_tlPanel); host.UpdateLayout();
        _panelWin = null;
        _dock.SetBody("timeline", _tlPanel);
        if (_dockTo != null) _dock.Layout = _dockTo; else if (!_dock.Docked("timeline")) _dock.PutBack("timeline");
        SyncPopButton(); SyncFloat(); SaveDock();
    }

    // ------------------------------------------------------------------ floating sim view (popped-out program window only)
    Button _floatBtn; bool _floatOn, _panelBelow;

    Button BuildFloatButton()
    {
        _floatOn = Settings.Bool(Settings.Load(), "prog_float_on", true);
        _floatBtn = Btn("", "tiny"); _floatBtn.Width = 32; _floatBtn.IsVisible = false; ToolTip.SetTip(_floatBtn, "Floating sim view");
        _floatBtn.Content = new Avalonia.Controls.Shapes.Path
        {
            Data = Geometry.Parse("M6,11.5 L1.5,11.5 L1.5,2.5 L13.5,2.5 L13.5,6 M8,8 L14,8 L14,12.5 L8,12.5 Z"), Stroke = Br("#e8e8ea"), StrokeThickness = 1.3, StrokeJoin = PenLineJoin.Round,
            Width = 15, Height = 14, Stretch = Stretch.None, HorizontalAlignment = Avalonia.Layout.HorizontalAlignment.Center, VerticalAlignment = Avalonia.Layout.VerticalAlignment.Center,
        };
        _floatBtn.Click += (_, _) => { _floatOn = !_floatOn; SyncFloat(); Settings.Save(new JsonObject { ["prog_float_on"] = _floatOn }); };
        return _floatBtn;
    }

    /// <summary>What only the popped-out program window has: the run buttons in its header and the floating sim view.</summary>
    void SyncFloat()
    {
        bool can = _progMode && OwnTimeline != null;
        FitLog();
        _runBtns.IsVisible = can;   // in the main window Play Control has these buttons
        _floatBtn.IsVisible = can; _floatBtn.Classes.Set("on", _floatOn);
        if (can && _floatOn && _prog.Float == null)
        {
            var f = new Controls.FloatView(Main._view);
            if (Settings.Load()["prog_float"] is JsonArray a) f.State = a.Select(x => D(x)).ToArray();
            f.Edited += () => Settings.Save(new JsonObject { ["prog_float"] = new JsonArray(f.State.Select(v => (JsonNode)Math.Round(v, 1)).ToArray()) });
            f.MainAsked += MainToFront;
            _prog.AddFloat(f);
        }
        if (_prog.Float != null) _prog.Float.On = can && _floatOn;
    }

    /// <summary>The popped-out window normally stays above this one: let go of it, so that this one can come in front.
    /// Going back to it ties them together again.</summary>
    void MainToFront()
    {
        if (Copy) { _main.MainToFront(); return; }
        if (WindowState == WindowState.Minimized) WindowState = WindowState.Normal;
        OwnPanel(false);
        Activate();
    }

    void OwnPanel(bool own)
    {
        if (_panelWin?.PlatformImpl is not { } impl) return;
        // Avalonia only takes an owner when a window is first shown; the call under it can change it later
        try
        {
            typeof(Window).Assembly.GetType("Avalonia.Platform.IWindowImpl")?.GetMethod("SetParent")?.Invoke(impl, new object[] { own ? PlatformImpl : null });
            _panelBelow = !own;
        }
        catch (Exception e) { Console.Error.WriteLine("Panel window: " + e.Message); }
    }

    /// <summary>Message bubbles show in the window in front.</summary>
    void MoveToasts(Panel host)
    {
        if (_toasts.Parent == host) return;
        (_toasts.Parent as Panel)?.Children.Remove(_toasts);
        host.Children.Add(_toasts);
    }
}
