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

/// <summary>Voice control › Phone: switch the phone microphone on (Server/PhoneHost.cs) and pair a phone with the QR code.</summary>
public sealed class PhoneWindow : Window
{
    static IBrush Br(string c) => new SolidColorBrush(Color.Parse(c));
    readonly ToggleSwitch _on; readonly StackPanel _pair; readonly Image _qr; readonly ComboBox _ip; readonly TextBlock _address, _state;
    readonly DispatcherTimer _timer; bool _filling, _busy; string _shown; List<JsonObject> _list = new();

    public PhoneWindow()
    {
        Title = "Phone microphone"; Icon = App.Icon; Width = 460; SizeToContent = SizeToContent.Height; CanResize = false;
        WindowStartupLocation = WindowStartupLocation.CenterOwner; Background = Br("#2a2b31");
        _on = new ToggleSwitch { Margin = new Thickness(0) };
        _on.IsCheckedChanged += async (_, _) => { if (!_filling) await Do("phone_set", new JsonObject { ["on"] = _on.IsChecked == true }); };
        _qr = new Image { Width = 260, Height = 260 }; RenderOptions.SetBitmapInterpolationMode(_qr, BitmapInterpolationMode.None);
        _ip = new ComboBox { HorizontalAlignment = HorizontalAlignment.Stretch }; _ip.Classes.Add("noi18n");
        ToolTip.SetTip(_ip, "This PC's addresses: pick the one on the phone's network");
        _ip.SelectionChanged += (_, _) => { if (!_filling) ShowCode(); };
        _address = new TextBlock { FontSize = 13, HorizontalAlignment = HorizontalAlignment.Center, Foreground = Br("#c8c8cf") }; _address.Classes.Add("noi18n");
        _state = new TextBlock { FontSize = 13, TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0, 10, 0, 0) };
        var copy = new Button { Content = "Copy link" }; var renew = new Button { Content = "New code" };
        foreach (var b in new[] { copy, renew }) { b.Classes.Add("act"); b.Classes.Add("outline"); b.Height = 32; b.FontSize = 13; }
        ToolTip.SetTip(copy, "The link has the pairing key in it: whoever has it can use voice control while this is on");
        ToolTip.SetTip(renew, "Unpairs every phone: they scan the new code");
        copy.Click += async (_, _) => { if (Picked()?["url"] is JsonNode u && Clipboard is IClipboard cb) await cb.SetTextAsync(u.ToString()); };
        renew.Click += async (_, _) => await Do("phone_new_key");
        Grid.SetColumn(renew, 2);
        _pair = new StackPanel
        {
            Spacing = 10, Margin = new Thickness(0, 12, 0, 0), Children =
            {
                Note("1. Put the phone on the same network as this PC, then scan this with its camera.\n2. The browser warns that the connection isn't private, because the app made its own certificate. Choose Advanced (Android) or Show Details (iPhone), then go on to the page. It asks once.\n3. Tap the button on the phone and allow the microphone."),
                new Border { Background = Brushes.White, CornerRadius = new CornerRadius(8), Padding = new Thickness(6), HorizontalAlignment = HorizontalAlignment.Center, Child = _qr },
                _address, _ip, new Grid { ColumnDefinitions = new ColumnDefinitions("*,8,*"), Children = { copy, renew } },
                Note("If the page doesn't open, Windows' firewall may be blocking it: allow ArcsSimulator on private networks."),
            },
        };
        var head = new Grid { ColumnDefinitions = new ColumnDefinitions("*,Auto"), Children = { new TextBlock { Text = "Use a phone as the microphone", FontSize = 15, FontWeight = FontWeight.SemiBold, VerticalAlignment = VerticalAlignment.Center }, _on } };
        Grid.SetColumn(_on, 1);
        var root = new StackPanel { Margin = new Thickness(18, 14, 18, 16), Children = { head, Note("While this is on, paired phones on your network can give voice commands. They see nothing else of the app."), _state, _pair } };
        Content = root;
        _timer = new DispatcherTimer(TimeSpan.FromSeconds(1), DispatcherPriority.Background, async (_, _) => await Do("phone"));
        Opened += async (_, _) => { await Do("phone"); _timer.Start(); };
        Closed += (_, _) => _timer.Stop();
    }

    static TextBlock Note(string t) => new() { Text = t, FontSize = 12, Foreground = Br("#9a9aa3"), TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0, 6, 0, 0) };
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
            _state.Text = err != "" ? err : list.Count == 0 ? "This PC isn't on a network" : n == 0 ? "Waiting for a phone…" : n == 1 ? "1 phone connected" : $"{n} phones connected";
            _state.Foreground = Br(err != "" || list.Count == 0 ? "#ff8f80" : n > 0 ? "#6fd3a5" : "#c8c8cf");
            ShowCode();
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
