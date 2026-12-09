using Avalonia;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Threading;

namespace ArcsSim.Desktop;

/// <summary>
/// Messages (errors, "jog moves the …", controller connected, saved, …) as small bubbles that drop down at the top
/// middle of the window and fade out, like a phone notification. They don't take clicks and don't stay.
/// </summary>
public partial class MainWindow
{
    const double ToastShowS = 3.5, ToastInS = 0.18, ToastOutS = 0.45;
    const int ToastMax = 3;
    StackPanel _toasts;

    sealed class ToastItem { public Border Box; public string Text; public double Age; public TranslateTransform Shift; }
    readonly List<ToastItem> _toastItems = new();
    DispatcherTimer _toastTimer;

    Control ToastLayer()
    {
        _toasts = new StackPanel { Spacing = 6, HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Top, Margin = new Thickness(0, 6, 0, 0), IsHitTestVisible = false, ZIndex = 900 };
        return _toasts;
    }

    /// <summary>Show a message bubble (the same text again while shown restarts its time).</summary>
    public void Toast(string text, bool warn = false)
    {
        if (string.IsNullOrWhiteSpace(text) || _toasts == null) return;
        text = text.Trim();
        var same = _toastItems.FirstOrDefault(t => t.Text == text);
        if (same != null) { same.Age = Math.Min(same.Age, ToastInS); return; }
        var tb = new TextBlock { Text = text, Foreground = Brushes.White, FontSize = 12, TextWrapping = TextWrapping.Wrap, MaxWidth = 520, TextAlignment = TextAlignment.Center };
        var shift = new TranslateTransform(0, -24);
        var box = new Border
        {
            Child = tb, Background = new SolidColorBrush(Color.Parse("#ee2b2c33")), CornerRadius = new CornerRadius(14), Padding = new Thickness(14, 6),
            BorderBrush = new SolidColorBrush(Color.Parse(warn ? "#e39a3c" : "#4a4b55")), BorderThickness = new Thickness(1),
            HorizontalAlignment = HorizontalAlignment.Center, Opacity = 0, RenderTransform = shift,
            BoxShadow = BoxShadows.Parse("0 3 10 0 #66000000"),
        };
        _toasts.Children.Add(box);
        _toastItems.Add(new ToastItem { Box = box, Text = text, Shift = shift });
        while (_toastItems.Count > ToastMax) { var old = _toastItems[0]; _toastItems.RemoveAt(0); _toasts.Children.Remove(old.Box); }
        if (_toastTimer == null)
        {
            _toastTimer = new DispatcherTimer(TimeSpan.FromMilliseconds(16), DispatcherPriority.Render, (_, _) => StepToasts());
            _toastTimer.Start();
        }
        else if (!_toastTimer.IsEnabled) _toastTimer.Start();
    }

    void StepToasts()
    {
        foreach (var t in _toastItems.ToList())
        {
            t.Age += 0.016;
            double inK = Math.Clamp(t.Age / ToastInS, 0, 1), ease = 1 - Math.Pow(1 - inK, 3);
            double outK = Math.Clamp((t.Age - ToastShowS) / ToastOutS, 0, 1);
            t.Shift.Y = -24 * (1 - ease);
            t.Box.Opacity = ease * (1 - outK);
            if (outK >= 1) { _toastItems.Remove(t); _toasts.Children.Remove(t.Box); }
        }
        if (_toastItems.Count == 0) _toastTimer.Stop();
    }

    /// <summary>Stands in for the old orange status line: every new text shows as a bubble.</summary>
    sealed class StatusSink
    {
        readonly MainWindow _w; string _last = "";
        public StatusSink(MainWindow w) => _w = w;
        public string Text
        {
            get => _last;
            set
            {
                value ??= "";
                if (value == _last) return;
                _last = value;
                if (value != "") _w.Toast(I18n.T(value));
            }
        }
    }
}
