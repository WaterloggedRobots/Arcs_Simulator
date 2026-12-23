using Avalonia;
using Avalonia.Controls;
using Avalonia.Interactivity;
using Avalonia.Media;

namespace ArcsSim.Desktop;

/// <summary>The timeline / program panel in a window of its own: the header's "Pop out" button moves the panel there (the 3D
/// view takes its room), "Put back" or closing that window returns it. The same controls move, so nothing is lost;
/// keys, messages and questions follow whichever of the two windows is in front.</summary>
public sealed partial class MainWindow
{
    Window _panelWin; Control _tlPanel; Button _popBtn; Panel _overlayHost;
    double _panelRowH; PixelPoint? _panelPos; Size _panelSize = new(1200, 760); WindowState _panelState = WindowState.Normal;

    /// <summary>The app window being worked in: questions open over it.</summary>
    public Window FrontWindow => _panelWin?.IsActive == true ? _panelWin : this;

    /// <summary>A header button that says what it does: a drawn icon and a word.</summary>
    static void SetIconText(Button b, Control icon, string text) =>
        b.Content = new StackPanel { Orientation = Avalonia.Layout.Orientation.Horizontal, Spacing = 6, Children = { icon, T(text, 12) } };

    /// <summary>A window with an arrow out of it (pop out) or into it (put back).</summary>
    static Control PopIcon(bool back) => new Avalonia.Controls.Shapes.Path
    {
        Data = Geometry.Parse("M6,2.5 L1.5,2.5 L1.5,12.5 L11.5,12.5 L11.5,8 " + (back ? "M12.5,1.5 L6.5,7.5 M6.5,3.5 L6.5,7.5 L10.5,7.5" : "M6.5,7.5 L12.5,1.5 M8.5,1.5 L12.5,1.5 L12.5,5.5")),
        Stroke = Br("#e8e8ea"), StrokeThickness = 1.3, StrokeLineCap = PenLineCap.Round, StrokeJoin = PenLineJoin.Round,
        Width = 14, Height = 14, Stretch = Stretch.None, VerticalAlignment = Avalonia.Layout.VerticalAlignment.Center,
    };

    Button BuildPopButton()
    {
        _popBtn = Btn("", "tiny"); _popBtn.Width = double.NaN; _popBtn.Padding = new Thickness(8, 0);
        _popBtn.Click += (_, _) => { if (_panelWin == null) PopOutPanel(); else _panelWin.Close(); };
        SyncPopButton();
        return _popBtn;
    }

    void SyncPopButton()
    {
        bool own = _panelWin != null;
        SetIconText(_popBtn, PopIcon(own), own ? "Put back" : "Pop out");
        ToolTip.SetTip(_popBtn, own ? "Put this panel back in the main window" : "Open this panel in its own window");
    }

    string PanelTitle => _progMode ? "Program" : "Timeline";

    void PopOutPanel()
    {
        _prog.Commit();
        var rows = _rootGrid.RowDefinitions;
        _panelRowH = rows[3].ActualHeight;
        _rootGrid.Children.Remove(_tlPanel);
        _tlSplit.IsVisible = false; rows[2].Height = new GridLength(0); rows[3].Height = new GridLength(0);

        var host = new Panel { Children = { _tlPanel } };
        var w = _panelWin = new Window
        {
            Title = PanelTitle, Icon = App.Icon, Background = Background, Content = host,
            Width = _panelSize.Width, Height = _panelSize.Height, MinWidth = 640, MinHeight = 300,
            WindowStartupLocation = _panelPos == null ? WindowStartupLocation.CenterScreen : WindowStartupLocation.Manual,
        };
        if (_panelPos is PixelPoint at) w.Position = at;
        w.WindowState = _panelState;
        w.AddHandler(KeyDownEvent, OnKeymapDown, RoutingStrategies.Tunnel);
        w.AddHandler(KeyUpEvent, OnKeymapUp, RoutingStrategies.Tunnel, handledEventsToo: true);
        w.KeyDown += OnKey;
        w.Deactivated += (_, _) => ReleaseAllKeys();
        w.Activated += (_, _) => MoveToasts(host);
        w.Closing += (_, _) =>
        {
            _prog.Commit();
            if (w.WindowState == WindowState.Normal) { _panelSize = w.ClientSize; _panelPos = w.Position; }
            _panelState = w.WindowState == WindowState.Maximized ? WindowState.Maximized : WindowState.Normal;
        };
        w.Closed += (_, _) => PutPanelBack(host);
        SyncPopButton();
        w.Show(this);   // stays above the main window, so saved points can be dragged over from Bookmarks
    }

    void PutPanelBack(Panel host)
    {
        ReleaseAllKeys();
        MoveToasts(_overlayHost);
        host.Children.Remove(_tlPanel);
        _panelWin = null;
        var rows = _rootGrid.RowDefinitions;
        rows[2].Height = new GridLength(6); rows[3].Height = new GridLength(_panelRowH); _tlSplit.IsVisible = true;
        _rootGrid.Children.Add(_tlPanel);
        SyncPopButton();
        AlignTimeline();
    }

    /// <summary>Message bubbles show in the window in front.</summary>
    void MoveToasts(Panel host)
    {
        if (_toasts.Parent == host) return;
        (_toasts.Parent as Panel)?.Children.Remove(_toasts);
        host.Children.Add(_toasts);
    }
}
