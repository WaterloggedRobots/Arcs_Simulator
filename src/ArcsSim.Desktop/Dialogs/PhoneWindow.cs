using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input.Platform;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Media.Imaging;
using Avalonia.Threading;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop.Dialogs;

/// <summary>The phone microphone (Server/PhoneHost.cs). From Preferences › Voice Control › Phone: its switch, and the QR code that pairs a phone.
/// From the QR button in the voice row (<see cref="Pair"/>): only the code; it switches the phone microphone on, closes once a phone
/// has connected, and switches it off again when it is closed before that.</summary>
public sealed class PhoneWindow : Window
{
    static IBrush Br(string c) => new SolidColorBrush(Color.Parse(c));
    readonly ToggleSwitch _on; readonly StackPanel _pair; readonly Image _qr; readonly ComboBox _ip; readonly TextBlock _address, _state;
    readonly DispatcherTimer _timer; bool _filling, _busy; string _shown; List<JsonObject> _list = new();
    readonly Button _out; readonly bool _pairing; bool _madeOn; double _joined = -1; Action _done;
    static PhoneWindow _open;

    /// <summary>Beside the main window, never in its way: the stop buttons stay usable.</summary>
    public static void Pair(Window owner, Action connected)
    {
        if (_open != null) { _open.Activate(); return; }
        _open = new PhoneWindow(true) { _done = connected };
        _open.Closed += (_, _) => _open = null;
        _open.Show(owner);
    }

    public PhoneWindow(bool pairing = false)
    {
        _pairing = pairing;
        Title = pairing ? "Connect a phone" : "Phone"; Icon = App.Icon; Width = 460; SizeToContent = SizeToContent.Height; CanResize = false;
        WindowStartupLocation = WindowStartupLocation.CenterOwner; Background = Br("#242424");
        _on = new ToggleSwitch { Margin = new Thickness(0) };
        _on.IsCheckedChanged += async (_, _) => { if (!_filling) await Do("phone_set", new JsonObject { ["on"] = _on.IsChecked == true }); };
        _qr = new Image { Width = 260, Height = 260 }; RenderOptions.SetBitmapInterpolationMode(_qr, BitmapInterpolationMode.None);
        _ip = new ComboBox { HorizontalAlignment = HorizontalAlignment.Stretch }; _ip.Classes.Add("noi18n");
        ToolTip.SetTip(_ip, "PC address");
        _ip.SelectionChanged += (_, _) => { if (!_filling) ShowCode(); };
        _address = new TextBlock { FontSize = 13, HorizontalAlignment = HorizontalAlignment.Center, Foreground = Br("#c0c0c0") }; _address.Classes.Add("noi18n");
        _state = new TextBlock { FontSize = 13, TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0, 10, 0, 0) };
        var copy = new Button { Content = "Copy link" }; var renew = new Button { Content = "New code" }; _out = new Button { Content = "Disconnect", IsVisible = false, HorizontalAlignment = HorizontalAlignment.Left, Margin = new Thickness(0, 8, 0, 0) };
        foreach (var b in new[] { copy, renew, _out }) { b.Classes.Add("act"); b.Classes.Add("outline"); b.Height = 32; b.FontSize = 13; }
        ToolTip.SetTip(copy, "Pairing link");
        ToolTip.SetTip(renew, "Unpair all phones");
        copy.Click += async (_, _) => { if (Picked()?["url"] is JsonNode u && Clipboard is IClipboard cb) await cb.SetTextAsync(u.ToString()); };
        renew.Click += async (_, _) => await Do("phone_new_key");
        _out.Click += async (_, _) => await Do("phone_remove");
        Grid.SetColumn(renew, 2);
        _pair = new StackPanel
        {
            Spacing = 10, Margin = new Thickness(0, 12, 0, 0), Children =
            {
                Note("1. Put the phone on the same network as this PC, then scan this with its camera.\n2. The browser warns that the connection isn't private, because the app made its own certificate. Choose Advanced (Android) or Show Details (iPhone), then go on to the page. It asks once.\n3. Tap the button on the phone and allow the microphone."),
                new Border { Background = Brushes.White, CornerRadius = new CornerRadius(8), Padding = new Thickness(6), HorizontalAlignment = HorizontalAlignment.Center, Child = _qr },
                _address, _ip, new Grid { ColumnDefinitions = new ColumnDefinitions("*,8,*"), IsVisible = !pairing, Children = { copy, renew } },
                Note("If the phone stays black or empty, open the link in Chrome or Safari instead of in the scanner app. If that doesn't load either, the phone can't reach this PC. Use the same Wi-Fi (no guest Wi-Fi, no VPN), pick another PC address if a list is shown above, and allow ArcsSimulator in Windows' firewall for private and public networks."),
            },
        };
        var head = new Grid { ColumnDefinitions = new ColumnDefinitions("*,Auto"), Children = { new TextBlock { Text = "Use a phone", FontSize = 15, FontWeight = FontWeight.SemiBold, VerticalAlignment = VerticalAlignment.Center }, _on } };
        Grid.SetColumn(_on, 1);
        var about = Note("While this is on, a paired phone on your network can jog the arm, run and edit the path, set up the camera and give voice commands. One phone at a time.");
        head.IsVisible = about.IsVisible = !pairing;
        if (pairing) { _state.Margin = _pair.Margin = new Thickness(0); }
        var root = new StackPanel { Margin = new Thickness(18, 14, 18, 16), Children = { head, about, _state, _out, _pair } };
        Content = root;
        _timer = new DispatcherTimer(TimeSpan.FromSeconds(1), DispatcherPriority.Background, async (_, _) => await Do("phone"));
        Opened += async (_, _) =>
        {
            await Do("phone");
            if (_pairing && _on.IsChecked != true) { _madeOn = true; await Do("phone_set", new JsonObject { ["on"] = true }); }
            _timer.Start();
        };
        Closed += async (_, _) =>
        {
            _timer.Stop();
            if (_madeOn && _done != null) await Call("/api/voice", new JsonObject { ["act"] = "phone_set", ["on"] = false });
        };
    }

    static TextBlock Note(string t) => new() { Text = t, FontSize = 12, Foreground = Br("#a8a8a8"), TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0, 6, 0, 0) };
    JsonObject Picked() => _ip.SelectedIndex >= 0 && _ip.SelectedIndex < _list.Count ? _list[_ip.SelectedIndex] : null;

    async Task Do(string act, JsonObject b = null)
    {
        if (_busy && act == "phone") return;
        _busy = true;
        try
        {
            b ??= new JsonObject(); b["act"] = act;
            var r = await Call("/api/voice", b);
            bool on = B(r["on"]); var err = Str(r["error"]) ?? ""; int n = (int)D(r["phones"]);
            var list = (r["addresses"] as JsonArray ?? new()).OfType<JsonObject>().ToList();
            _filling = true;
            _on.IsChecked = on;
            var keep = Str(Picked()?["ip"]);
            if (!list.Select(x => Str(x["ip"])).SequenceEqual(_list.Select(x => Str(x["ip"])))) { _ip.ItemsSource = list.Select(x => Str(x["ip"])).ToList(); _list = list; _ip.SelectedIndex = Math.Max(0, list.FindIndex(x => Str(x["ip"]) == keep)); }
            else _list = list;
            _filling = false;
            _ip.IsVisible = list.Count > 1; _pair.IsVisible = on && list.Count > 0;
            _state.IsVisible = on || err != "";
            _state.Text = err != "" ? err : list.Count == 0 ? "This PC isn't on a network" : n == 0 ? "Waiting for a phone…" : I18n.T("1 phone connected") + ": " + Str(r["phone"]);
            _out.IsVisible = n > 0;
            _state.Foreground = Br(err != "" || list.Count == 0 ? "#ff8f80" : n > 0 ? "#6fd3a5" : "#c0c0c0");
            ShowCode();
            double joined = D(r["joined"]);
            if (_joined < 0) _joined = joined;
            else if (_pairing && joined > _joined && _done is Action done) { _done = null; Close(); done(); }
        }
        finally { _filling = false; _busy = false; }
    }

    void ShowCode()
    {
        var url = Str(Picked()?["url"]);
        _address.Text = Str(Picked()?["address"]) ?? "";
        if (url == _shown) return;
        _shown = url;
        if (url == null) { _qr.Source = null; return; }
        using var data = QRCoder.QRCodeGenerator.GenerateQrCode(url, QRCoder.QRCodeGenerator.ECCLevel.M);
        _qr.Source = new Bitmap(new MemoryStream(new QRCoder.PngByteQRCode(data).GetGraphic(8)));
    }
}
