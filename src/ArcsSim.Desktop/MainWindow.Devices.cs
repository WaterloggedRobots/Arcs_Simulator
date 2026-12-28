using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop;

/// <summary>What is connected and what is jogging: the panel at the top left of the 3D view, and the jogging device's icon on
/// the Move button.</summary>
public sealed partial class MainWindow
{
    // line drawings on a 24 x 24 grid
    static readonly Dictionary<string, string> DeviceIcons = new()
    {
        ["arm"] = "M3,21.5 H12 M5,21.5 V18.5 H10 V21.5 M7.3,18.5 L6.3,12.7 M7.4,10 L13.1,6.4 M15.6,6.8 L18.5,10 M18.5,10 L16.7,11.6 M18.5,10 L20.2,11.8 M4.3,11 A1.7,1.7 0 1 1 7.7,11 A1.7,1.7 0 1 1 4.3,11 Z M12.8,5.5 A1.7,1.7 0 1 1 16.2,5.5 A1.7,1.7 0 1 1 12.8,5.5 Z",
        ["controller"] = "M7,7 H17 A5,5 0 0 1 21.9,11.1 L22.8,15.7 A2.6,2.6 0 0 1 18.2,17.7 L16,15 H8 L5.8,17.7 A2.6,2.6 0 0 1 1.2,15.7 L2.1,11.1 A5,5 0 0 1 7,7 Z M7.5,9.5 V13.1 M5.7,11.3 H9.3 M15.2,12.4 H15.4 M17.5,10.4 H17.7",
        ["keyboard"] = "M3.5,6 H20.5 A2,2 0 0 1 22.5,8 V16.5 A2,2 0 0 1 20.5,18.5 H3.5 A2,2 0 0 1 1.5,16.5 V8 A2,2 0 0 1 3.5,6 Z M5,9.8 H5.1 M8.5,9.8 H8.6 M12,9.8 H12.1 M15.5,9.8 H15.6 M19,9.8 H19.1 M5,12.9 H5.1 M8.5,12.9 H8.6 M12,12.9 H12.1 M15.5,12.9 H15.6 M19,12.9 H19.1 M8,15.8 H16",
        ["phone"] = "M9,1.5 H15 A2.4,2.4 0 0 1 17.5,3.9 V20.1 A2.4,2.4 0 0 1 15,22.5 H9 A2.4,2.4 0 0 1 6.5,20.1 V3.9 A2.4,2.4 0 0 1 9,1.5 Z M10.5,19.6 H13.5",
    };
    const string DevOn = "#4cc27a", DevOff = "#6d6e77", JogSim = "#5b8def", JogReal = "#e39a3c";

    static Avalonia.Controls.Shapes.Path DeviceIcon(string kind, string colour) => new()
    {
        Data = Geometry.Parse(DeviceIcons[kind]), Stroke = Br(colour), StrokeThickness = 1.7, StrokeLineCap = PenLineCap.Round, StrokeJoin = PenLineJoin.Round, Width = 24, Height = 24, Stretch = Stretch.None,
    };
    static Viewbox Sized(Control c, double size) => new() { Width = size, Height = size, Child = c };

    /// <summary>The device that has the arm now, or null. The keyboard has it from the moment the safety key is held.</summary>
    string JogDevice() => _keyJog.Any(x => x != 0) ? "keyboard" : _padJogging ? "controller" : KeyControlArmed ? "keyboard" : null;
    bool JogsReal => Main._padSwitch?.IsChecked == true;

    // ------------------------------------------------------------------ the panel in the 3D view
    sealed class DeviceRow { public Border Box; public Avalonia.Controls.Shapes.Path Icon; public TextBlock Name, State; public string Last; }
    readonly Dictionary<string, DeviceRow> _devices = new();
    Border _deviceBox; bool _deviceRoom = true;
    (string text, string colour) _armLink = ("Not connected", DevOff);

    Control BuildDevicePanel(Panel stage)
    {
        var col = new StackPanel();
        foreach (var kind in new[] { "arm", "controller", "keyboard", "phone" })
        {
            var r = _devices[kind] = new DeviceRow
            {
                Icon = DeviceIcon(kind, DevOff),
                Name = new TextBlock { FontSize = 12, VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(9, 0, 14, 0) },
                State = new TextBlock { FontSize = 11, VerticalAlignment = VerticalAlignment.Center, TextTrimming = TextTrimming.CharacterEllipsis, MaxWidth = 110 },
            };
            DockPanel.SetDock(r.State, Dock.Right);
            var icon = Sized(r.Icon, 18); DockPanel.SetDock(icon, Dock.Left);
            r.Box = new Border { Height = 28, Padding = new Thickness(8, 0), CornerRadius = new CornerRadius(4), BorderThickness = new Thickness(1.5), BorderBrush = Brushes.Transparent, Background = Brushes.Transparent, Child = new DockPanel { Children = { icon, r.State, r.Name } } };
            col.Children.Add(r.Box);
        }
        var box = _deviceBox = new Border
        {
            Background = Br("#e8202021"), CornerRadius = new CornerRadius(6), Padding = new Thickness(4), Margin = new Thickness(10, 8, 0, 0),
            HorizontalAlignment = HorizontalAlignment.Left, VerticalAlignment = VerticalAlignment.Top, Child = col,
        };
        // beside the switches at the right there is only room for the icons in a narrow view, and in a very narrow one for nothing
        stage.SizeChanged += (_, e) => { _deviceRoom = e.NewSize.Width > 300; ShowDevices(); bool names = e.NewSize.Width > 500; foreach (var r in _devices.Values) r.Name.IsVisible = r.State.IsVisible = names; };
        ShowDevices();
        return box;
    }

    void ShowDevices()
    {
        if (_devices.Count == 0) return;
        var pad = Main._padDevice; bool padOn = B(pad?["connected"]);
        var padName = padOn ? Str(pad["family"]) switch { "xbox" => "Xbox controller", "playstation" => "PlayStation controller", "nintendo" => "Nintendo controller", _ => "Controller" } : "Controller";
        string key = Keymap.Display(Bind("jog_safety")); bool held = Main.KeyControlArmed; int phones = Server.PhoneHost.Phones;
        var jog = Main.JogDevice();
        // one that isn't connected has no row
        void Row(string kind, string name, string state, string colour, bool there)
        {
            bool on = kind == jog; if (on) state = "Jogging";
            var r = _devices[kind]; r.Box.IsVisible = there || on; string lit = JogsReal ? JogReal : JogSim, now = string.Join("|", name, state, colour, on ? lit : "", I18n.Lang);
            if (r.Last == now) return;
            r.Last = now;
            r.Icon.Stroke = Br(on ? DevOn : colour); r.Name.Text = name; r.State.Text = state;
            r.Name.Foreground = Br(colour == DevOff && !on ? "#85868f" : "#e6e7ec"); r.State.Foreground = Br(on ? lit : colour is DevOff or DevOn ? "#8f9099" : colour);
            r.Box.BorderBrush = on ? Br(lit) : Brushes.Transparent; r.Box.Background = on ? Br("#2e" + lit[1..]) : Brushes.Transparent;
            ToolTip.SetTip(r.Box, name);
        }
        Row("arm", "Aubo Arm", _armLink.text, _armLink.colour, _armLink.text != "Not connected");
        Row("controller", padName, "Connected", DevOn, padOn);
        Row("keyboard", key == "" ? "Keyboard" : I18n.T("Safety key") + $" ({key})", held ? "Held" : "Not held", held ? DevOn : DevOff, key != "");
        Row("phone", "Phone", "Connected", DevOn, phones > 0);
        _deviceBox.IsVisible = _deviceRoom && _devices.Values.Any(r => r.Box.IsVisible);
    }

    // ------------------------------------------------------------------ Move Robot to Pose
    /// <summary>Move to Pose is off while a device is jogging, and shows which one: orange on the real arm, blue on the sim arm.</summary>
    void SyncMoveBtn()
    {
        foreach (var s in Sets) { s.ShowMoveBtn(Main.JogDevice()); s.ShowDevices(); }
    }

    string _moveShows = "";
    void ShowMoveBtn(string device)
    {
        if (_moveBtn == null) return;
        _moveBtn.IsEnabled = _moveConnected && device == null;
        var shows = device == null ? "" : device + JogsReal;
        if (_moveShows == shows && _moveBtn.Content != null) return;
        _moveShows = shows;
        _moveBtn.Classes.Set("jogsim", device != null && !JogsReal); _moveBtn.Classes.Set("jogreal", device != null && JogsReal);
        _moveBtn.Content = device == null ? "Move" : new StackPanel
        {
            Orientation = Orientation.Horizontal, Spacing = 9,
            Children = { Sized(DeviceIcon(device, JogsReal ? JogReal : JogSim), 22), new TextBlock { Text = device == "keyboard" ? "Keyboard" : "Controller", FontSize = 14, Foreground = Br("#d8d9e0"), VerticalAlignment = VerticalAlignment.Center } },
        };
    }
}
