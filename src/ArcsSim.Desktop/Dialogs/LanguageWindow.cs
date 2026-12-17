using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop.Dialogs;

/// <summary>The globe at the right end of the menu bar: pick the app's language (settings.json "language"). One pane,
/// no tab list, under a bold "Language" header.</summary>
public sealed class LanguageWindow : Window
{
    static IBrush Br(string c) => new SolidColorBrush(Color.Parse(c));
    JsonObject _st = new();

    public LanguageWindow()
    {
        Title = "Language"; Icon = App.Icon;
        Width = 440; SizeToContent = SizeToContent.Height; CanResize = false;
        WindowStartupLocation = WindowStartupLocation.CenterOwner;
        Background = Br("#2a2b31");
        Opened += async (_, _) => { _st = (await Get("/api/settings"))["settings"] as JsonObject ?? new(); Build(); };
    }

    /// <summary>The page's wireframe globe (circle, meridian ellipse, three parallels).</summary>
    public static Control Globe(double size = 14, string colour = "#c8c8cf") => new Avalonia.Controls.Shapes.Path
    {
        Data = Geometry.Parse("M3,12 A9,9 0 1 1 21,12 A9,9 0 1 1 3,12 Z M8,12 A4,9 0 1 1 16,12 A4,9 0 1 1 8,12 Z M3,12 L21,12 M4.6,7.5 L19.4,7.5 M4.6,16.5 L19.4,16.5"),
        Stroke = Br(colour), StrokeThickness = 1.6, Width = size, Height = size, Stretch = Stretch.Uniform,
        VerticalAlignment = VerticalAlignment.Center,
    };

    void Build()
    {
        var langs = I18n.Languages().ToList();
        var combo = new ComboBox { ItemsSource = langs.Select(l => l.name).ToList(), HorizontalAlignment = HorizontalAlignment.Stretch };
        combo.Classes.Add("noi18n");
        combo.SelectedIndex = Math.Max(0, langs.FindIndex(l => l.code == Settings.Str(_st, "language", "en")));
        var apply = new Button { Content = "Apply", Padding = new Thickness(14, 5) };
        apply.Classes.Add("act");
        var msg = Note("");
        apply.Click += async (_, _) =>
        {
            var code = langs[Math.Max(0, combo.SelectedIndex)].code;
            var r = await Call("/api/settings", new JsonObject { ["language"] = code });
            if (r["settings"] is JsonObject s) _st = s;
            I18n.Apply(code);
            msg.Text = I18n.T(code == "en" ? "English is on." : "Language applied.");
        };
        var row = new Grid { ColumnDefinitions = new ColumnDefinitions("*,8,Auto") };
        Grid.SetColumn(apply, 2); row.Children.Add(combo); row.Children.Add(apply);
        var ok = new Button { Content = "OK", Width = 90, Height = 32, HorizontalAlignment = HorizontalAlignment.Right, Margin = new Thickness(0, 16, 0, 0) };
        ok.Classes.Add("act"); ok.Classes.Add("play");
        ok.Click += (_, _) => Close();
        Content = new StackPanel
        {
            Margin = new Thickness(18, 14, 18, 16),
            Children =
            {
                new TextBlock { Text = "Language", FontSize = 20, FontWeight = FontWeight.Bold, Foreground = Br("#e8e8ea"), Margin = new Thickness(0, 0, 0, 12) },
                row,
                Note("Choose a language for the whole app (menus, buttons, hints and messages; the console's log lines stay as written). Apply switches it at once and keeps it for the next start."),
                msg,
                ok,
            },
        };
    }

    static TextBlock Note(string t) => new() { Text = t, FontSize = 11, Foreground = Br("#8a8a92"), TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0, 6, 0, 0) };
}
