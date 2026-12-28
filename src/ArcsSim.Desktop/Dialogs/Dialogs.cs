using Avalonia;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;

namespace ArcsSim.Desktop.Dialogs;

/// <summary>The page's small modal cards (.tr-card): a title, a line of text, buttons.</summary>
public static class Dialogs
{
    internal static Window Card(string title, Control body, params (string text, string cls, object result)[] buttons)
    {
        var w = new Window
        {
            Title = title, Icon = App.Icon, SizeToContent = SizeToContent.WidthAndHeight, CanResize = false, WindowStartupLocation = WindowStartupLocation.CenterOwner,
            ShowInTaskbar = false, Background = new SolidColorBrush(Color.Parse("#2a2b31")), MinWidth = 320,
        };
        var row = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 8, HorizontalAlignment = HorizontalAlignment.Right, Margin = new Thickness(0, 14, 0, 0) };
        foreach (var (text, cls, result) in buttons)
        {
            var b = new Button { Content = text, MinWidth = 84, Height = 32 };
            b.Classes.Add("act"); if (cls != null) b.Classes.Add(cls);
            b.Click += (_, _) => w.Close(result);
            row.Children.Add(b);
        }
        w.Content = new StackPanel
        {
            Margin = new Thickness(18, 16), Spacing = 6,
            Children = { new TextBlock { Text = title, FontSize = 15, FontWeight = FontWeight.SemiBold }, body, row },
        };
        return w;
    }

    internal static TextBlock Note(string text) => new() { Text = text, TextWrapping = TextWrapping.Wrap, MaxWidth = 300, FontSize = 12, Foreground = new SolidColorBrush(Color.Parse("#bbbbbb")) };

    /// <summary>The popped-out panel when it is the window in front.</summary>
    internal static Window Front(Window owner) => owner is MainWindow m ? m.FrontWindow : owner;

    public static async Task<bool> Confirm(Window owner, string title, string text, string ok = "OK", string cancel = "Cancel")
    {
        var r = await Card(title, Note(text), (cancel, "stop", false), (ok, "play", true)).ShowDialog<object>(Front(owner));
        return r is true;
    }

    /// <summary>A question whose yes takes a protection away: written in red, and the yes button is the red one.</summary>
    public static async Task<bool> Warn(Window owner, string title, string text, string ok)
    {
        var note = new TextBlock { Text = text, FontSize = 13, FontWeight = FontWeight.SemiBold, Foreground = new SolidColorBrush(Color.Parse("#ff6b60")), TextWrapping = TextWrapping.Wrap, MaxWidth = 380 };
        return await Card(title, note, ("Cancel", "outline", false), (ok, "stop", true)).ShowDialog<object>(Front(owner)) is true;
    }

    public static async Task Info(Window owner, string title, string text) =>
        await Card(title, Note(text), ("OK", "play", true)).ShowDialog<object>(Front(owner));

    /// <summary>Three-way choice: returns the chosen button's key or null.</summary>
    public static async Task<string> Choose(Window owner, string title, string text, params (string text, string key)[] options)
    {
        var r = await Card(title, Note(text), options.Select((o, i) => (o.text, i == options.Length - 1 ? "play" : "outline", (object)o.key)).ToArray()).ShowDialog<object>(Front(owner));
        return r as string;
    }

    public static async Task<string> Prompt(Window owner, string title, string text, string value)
    {
        var box = new TextBox { Text = value ?? "", MinWidth = 280 };
        var body = new StackPanel { Spacing = 8, Children = { Note(text), box } };
        var w = Card(title, body, ("Cancel", "stop", null), ("OK", "play", "ok"));
        w.Opened += (_, _) => { box.Focus(); box.SelectAll(); };
        box.KeyDown += (_, e) => { if (e.Key == Avalonia.Input.Key.Enter) w.Close("ok"); else if (e.Key == Avalonia.Input.Key.Escape) w.Close(); };
        var r = await w.ShowDialog<object>(Front(owner));
        return r as string == "ok" ? box.Text : null;
    }
}
