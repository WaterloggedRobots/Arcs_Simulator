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
    const string DevOn = "#2fa564", DevOff = "#6d6e77", JogSim = "#5b8def", JogReal = "#e39a3c";

    static Avalonia.Controls.Shapes.Path DeviceIcon(string kind, string colour) => new()
    {
        Data = Geometry.Parse(DeviceIcons[kind]), Stroke = Br(colour), StrokeThickness = 1.7, StrokeLineCap = PenLineCap.Round, StrokeJoin = PenLineJoin.Round, Width = 24, Height = 24, Stretch = Stretch.None,
    };
    static Viewbox Sized(Control c, double size) => new() { Width = size, Height = size, Child = c };

    /// <summary>The device that has the arm now, or null: the one that moves it, else one whose safety button is held.</summary>
    string JogDevice() => _keyJog.Any(x => x != 0) ? "keyboard" : _padJogging ? "controller" : KeyControlArmed ? "keyboard" : _padArmed ? "controller" : null;
    bool JogsReal => Main._padSwitch?.IsChecked == true;

    // ------------------------------------------------------------------ the panel in the 3D view
    // a row: lit icon tile (on) or dark one (off), name, state, and the device's own jog safety button (filled while held)
    sealed class DeviceRow { public Border Box, Tile, Safety; public Avalonia.Controls.Shapes.Path Icon; public TextBlock Name, State, SafetyText; public string Last; }
    readonly Dictionary<string, DeviceRow> _devices = new();
    Border _deviceBox; bool _deviceRoom = true, _deviceNames = true;
    (string text, string colour) _armLink = ("Not connected", DevOff);

    Control BuildDevicePanel(Panel stage)
    {
        var grid = new Grid { ColumnDefinitions = new ColumnDefinitions("Auto,Auto,Auto,Auto") };
        foreach (var kind in new[] { "arm", "controller", "keyboard", "phone" })
        {
            var r = _devices[kind] = new DeviceRow
            {
                Icon = DeviceIcon(kind, "#ffffff"),
                Name = new TextBlock { FontSize = 12, VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(9, 0, 0, 0) },
                State = new TextBlock { FontSize = 11.5, VerticalAlignment = VerticalAlignment.Center, TextTrimming = TextTrimming.CharacterEllipsis, MaxWidth = 130, Margin = new Thickness(14, 0, 0, 0) },
                SafetyText = new TextBlock { FontSize = 11, FontWeight = FontWeight.SemiBold, VerticalAlignment = VerticalAlignment.Center, HorizontalAlignment = HorizontalAlignment.Center },
            };
            r.Tile = new Border { Width = 26, Height = 24, CornerRadius = new CornerRadius(5), Margin = new Thickness(5, 5, 0, 5), Child = Sized(r.Icon, 18) };
            r.Safety = new Border { Height = 20, CornerRadius = new CornerRadius(10), BorderThickness = new Thickness(1.5), Padding = new Thickness(8, 0), Margin = new Thickness(12, 0, 0, 0), VerticalAlignment = VerticalAlignment.Center, Child = r.SafetyText };
            r.Box = new Border { CornerRadius = new CornerRadius(5), BorderThickness = new Thickness(2) };
            int row = grid.RowDefinitions.Count; grid.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
            Control[] cells = { r.Tile, r.Name, r.State, new Border { Padding = new Thickness(0, 0, 8, 0), Child = r.Safety } };
            Grid.SetRow(r.Box, row); Grid.SetColumnSpan(r.Box, 4); grid.Children.Add(r.Box);
            for (int i = 0; i < 4; i++) { Grid.SetRow(cells[i], row); Grid.SetColumn(cells[i], i); grid.Children.Add(cells[i]); }
        }
        var box = _deviceBox = new Border
        {
            Background = Br("#f0202126"), CornerRadius = new CornerRadius(6), Padding = new Thickness(4), Margin = new Thickness(10, 8, 0, 0),
            HorizontalAlignment = HorizontalAlignment.Left, VerticalAlignment = VerticalAlignment.Top, Child = grid,
        };
        // beside the switches at the right there is only room for icons and buttons in a narrow view, and in a very narrow one for nothing
        stage.SizeChanged += (_, e) => { _deviceRoom = e.NewSize.Width > 340; _deviceNames = e.NewSize.Width > 600; ShowDevices(); };
        ShowDevices();
        return box;
    }

    void ShowDevices()
    {
        if (_devices.Count == 0) return;
        var pad = Main._padDevice; bool padOn = B(pad?["connected"]); var family = Str(pad?["family"]);
        var padName = padOn ? family switch { "xbox" => "Xbox controller", "playstation" => "PlayStation controller", "nintendo" => "Nintendo controller", _ => "Controller" } : "Controller";
        int phones = Server.PhoneHost.Phones;
        var jog = Main.JogDevice(); bool moves = Main._padJogging || Main._keyJog.Any(x => x != 0);
        // one that isn't connected has no row. safety: the button's name, "" = none set (it can't jog), null = no jog control
        void Row(string kind, string name, string state, string colour, bool there, string safety = null, bool held = false)
        {
            bool on = kind == jog; if (on && moves) state = "Jogging";
            var r = _devices[kind]; string lit = JogsReal ? JogReal : JogSim, now = string.Join("|", there, name, state, colour, safety, held, on ? lit : "", _deviceNames, I18n.Lang);
            if (r.Last == now) return;
            r.Last = now;
            foreach (var c in new Control[] { r.Box, r.Tile }) c.IsVisible = there;
            r.Name.IsVisible = r.State.IsVisible = there && _deviceNames; r.Safety.IsVisible = there && safety != null;
            bool off = colour == DevOff;
            r.Tile.Background = Br(off ? "#2b2c33" : colour); r.Icon.Stroke = Br(off ? "#6d6e77" : "#ffffff");
            r.Name.Text = name; r.State.Text = state;
            r.Name.Foreground = Br(off ? "#7d7e88" : "#ffffff"); r.State.Foreground = Br(on && moves ? lit : off ? "#7d7e88" : colour == DevOn ? "#6fdc97" : colour);
            r.Box.BorderBrush = on ? Br(lit) : Brushes.Transparent; r.Box.Background = on ? Br("#40" + lit[1..]) : Brushes.Transparent;
            if (safety != null)
            {
                r.SafetyText.Text = safety == "" ? I18n.T("No safety button") : _deviceNames ? safety + " " + I18n.T(held ? "held" : "not held") : safety;
                r.Safety.Background = held ? Br("#4cd483") : Brushes.Transparent; r.Safety.BorderBrush = Br(held ? "#4cd483" : safety == "" ? "#e39a3c" : "#5a5b65");
                r.SafetyText.Foreground = Br(held ? "#10301d" : safety == "" ? "#e39a3c" : "#9a9ba5");
                ToolTip.SetTip(r.Safety, "Jog safety button");
            }
            ToolTip.SetTip(r.Tile, name);
        }
        Row("arm", "Aubo Arm", _armLink.text, _armLink.colour, _armLink.text != "Not connected");
        Row("controller", padName, "Connected", DevOn, padOn, Keymap.PadShort(Keymap.PadBinds.GetValueOrDefault("jog_safety"), family), Main._padArmed);
        Row("keyboard", "Keyboard", "Connected", DevOn, true, Keymap.Display(Bind("jog_safety")), Main.KeyControlArmed);
        Row("phone", "Phone", "Connected", DevOn, phones > 0);
        _deviceBox.IsVisible = _deviceRoom;
    }

    // ------------------------------------------------------------------ Move Robot to Pose
    /// <summary>Move to Pose is off while a device is jogging, and shows which one, all in grey: it can't be pressed.</summary>
    void SyncMoveBtn()
    {
        foreach (var s in Sets) { s.ShowMoveBtn(Main.JogDevice()); s.ShowDevices(); }
    }

    string _moveShows = "";
    void ShowMoveBtn(string device)
    {
        if (_moveBtn == null) return;
        _moveBtn.IsEnabled = _moveConnected && device == null;
        if (_moveShows == (device ?? "") && _moveBtn.Content != null) return;
        _moveShows = device ?? "";
        _moveBtn.Content = device == null ? "Move" : new StackPanel
        {
            Orientation = Orientation.Horizontal, Spacing = 9,
            Children = { Sized(DeviceIcon(device, "#7d7e88"), 22), new TextBlock { Text = device == "keyboard" ? "Keyboard" : "Controller", FontSize = 14, Foreground = Br("#7d7e88"), VerticalAlignment = VerticalAlignment.Center } },
        };
    }
}
