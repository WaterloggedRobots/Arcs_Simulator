using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Threading;

namespace ArcsSim.Desktop;

/// <summary>
/// Messages (errors, "jog moves the …", controller connected, saved, …) as small bubbles that drop down at the top
/// middle of the window and fade out, like phone notifications. The newest drops in at the top and pushes the
/// others down (they slide to their new places); clicking a bubble fades it away at once.
/// </summary>
public partial class MainWindow
{
    const double ToastShowS = 4.0, ToastInS = 0.22, ToastOutS = 0.45, ToastClickOutS = 0.15, ToastGap = 6, ToastTop = 6;
    const int ToastMax = 5;
    Panel _toasts;

    sealed class ToastItem
    {
        public Border Box; public string Text; public double Age, Y = double.NaN, OutAt = double.NaN, OutS = ToastOutS;
        public TranslateTransform Shift;
        public bool Leaving => !double.IsNaN(OutAt);
    }
    readonly List<ToastItem> _toastItems = new();   // newest first
    DispatcherTimer _toastTimer;

    Control ToastLayer()
    {
        _toasts = new Panel { HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Top, ZIndex = 900 };
        return _toasts;
    }

    static readonly IBrush WarnText = new SolidColorBrush(Color.Parse("#ffd84a")), ErrText = new SolidColorBrush(Color.Parse("#ff6b6b"));

    /// <summary>Show a message bubble (each call its own bubble, even when the same text is still shown). Every bubble is grey;
    /// a warning's text is yellow. An error (<see cref="ToastError"/>) is red.</summary>
    public void Toast(string text, bool warn = false) => Bubble(text, warn ? WarnText : Brushes.White);
    public void ToastError(string text) => Bubble(text, ErrText);

    void Bubble(string text, IBrush colour, bool translated = false)
    {
        if (Copy) { _main.Bubble(text, colour, translated); return; }
        if (string.IsNullOrWhiteSpace(text) || _toasts == null) return;
        text = text.Trim();
        var tb = new TextBlock { Foreground = colour, FontSize = 12, TextWrapping = TextWrapping.Wrap, MaxWidth = 520, TextAlignment = TextAlignment.Center };
        if (translated) tb.Classes.Add("noi18n");   // before the text: it is translated as soon as it is set
        tb.Text = text;
        var shift = new TranslateTransform(0, -40);
        var box = new Border
        {
            Child = tb, Background = new SolidColorBrush(Color.Parse("#ee2b2c33")), CornerRadius = new CornerRadius(14), Padding = new Thickness(14, 6),
            BorderBrush = new SolidColorBrush(Color.Parse("#4a4b55")), BorderThickness = new Thickness(1),
            HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Top, Opacity = 0, RenderTransform = shift,
            BoxShadow = BoxShadows.Parse("0 3 10 0 #66000000"), Cursor = new Cursor(StandardCursorType.Hand),
        };
        var item = new ToastItem { Box = box, Text = text, Shift = shift };
        box.PointerPressed += (_, e) => { e.Handled = true; if (!item.Leaving) { item.OutAt = item.Age; item.OutS = ToastClickOutS; } };
        _toasts.Children.Add(box);
        _toastItems.Insert(0, item);
        foreach (var old in _toastItems.Skip(ToastMax).Where(t => !t.Leaving)) { old.OutAt = old.Age; old.OutS = ToastClickOutS; }
        _toastTimer ??= new DispatcherTimer(TimeSpan.FromMilliseconds(16), DispatcherPriority.Render, (_, _) => StepToasts());
        if (!_toastTimer.IsEnabled) _toastTimer.Start();
    }

    void StepToasts()
    {
        const double dt = 0.016;
        double y = ToastTop;
        foreach (var t in _toastItems.ToList())
        {
            t.Age += dt;
            if (!t.Leaving && t.Age >= ToastShowS) t.OutAt = t.Age;
            double h = t.Box.Bounds.Height > 0 ? t.Box.Bounds.Height : 30;
            // slide toward its place in the stack (a new bubble drops in from above the window's top)
            if (double.IsNaN(t.Y)) t.Y = -h;
            t.Y += (y - t.Y) * Math.Min(1, dt * 14);
            t.Shift.Y = t.Y;
            double inK = Math.Clamp(t.Age / ToastInS, 0, 1);
            double outK = t.Leaving ? Math.Clamp((t.Age - t.OutAt) / t.OutS, 0, 1) : 0;
            t.Box.Opacity = (1 - Math.Pow(1 - inK, 3)) * (1 - outK);
            t.Box.IsHitTestVisible = !t.Leaving;
            if (outK >= 1) { _toastItems.Remove(t); _toasts.Children.Remove(t.Box); continue; }
            y += (h + ToastGap) * (1 - outK);   // a fading bubble gives up its room as it goes, so the ones below rise
        }
        if (_toastItems.Count == 0) _toastTimer.Stop();
    }

    /// <summary>Stands in for the old orange status line: every text set shows as a bubble, repeats too.</summary>
    sealed class StatusSink
    {
        readonly MainWindow _w; string _last = "", _polled = "";
        public StatusSink(MainWindow w) => _w = w;
        public string Text
        {
            get => _last;
            set { _last = value ?? ""; if (_last != "") _w.Toast(I18n.T(_last)); }
        }
        /// <summary>A state read on every status poll (upload phase, out-of-span note): a bubble only when it changes.</summary>
        public void Polled(string value)
        {
            value ??= "";
            if (value == _polled) return;
            _polled = value;
            if (value != "" && !_w.Copy) _w.Toast(I18n.T(value));
        }
    }
}
