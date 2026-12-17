using System.Globalization;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Controls.Shapes;
using Avalonia.Input;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.VisualTree;

namespace ArcsSim.Desktop.Dialogs;

/// <summary>Preferences > End Effector Level: the tool's pitch for Auto level (settings "ee_level_deg",
/// Sim.LevelDirection). A side view of the last three joints (J4 block, J5 housing, the tool's line) turns
/// with the value: drag anywhere on the drawing (or its ring) to turn it, or type the value in the box at
/// the end of the line. 0 = straight down, + up (away from the base), - the other way. Nothing is stored
/// until Confirm; Cancel goes back to the saved value.</summary>
public sealed partial class PreferencesWindow
{
    const double LvW = 480, LvH = 440, LvR = 160, LvRing = 205;
    readonly StackPanel _levelRow = new() { Orientation = Orientation.Horizontal, Spacing = 8, IsVisible = false };
    double _lvSaved, _lvPending;
    Action _lvRender;
    Button _lvConfirm;

    static double WrapDeg(double v) { v %= 360; if (v > 180) v -= 360; if (v <= -180) v += 360; return Math.Round(v, 2); }
    static string LvText(double v) => v.ToString("0.##", CultureInfo.InvariantCulture);

    Control LevelPane()
    {
        _lvSaved = _lvPending = Math.Clamp(Settings.Num(_st, "ee_level_deg", 0), -180, 180);
        var ink = Br("#e8e8ea"); var paper = Br("#3a3b42"); var faint = Br("#5a5b64"); var accent = Br("#4a8fe7");
        var sp = new StackPanel();
        sp.Children.Add(new TextBlock { Text = "The way the end effector points when Auto level runs. 0 is straight down; + turns it up, away from the base (90 = level, pointing out); - turns it the other way, towards the base.", FontSize = 11, Foreground = Br("#8a8a92"), TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0, 0, 0, 8) });

        var cx = LvW / 2; var cy = LvH / 2;
        var canvas = new Canvas { Width = LvW, Height = LvH, Background = paper, ClipToBounds = true, Cursor = new Cursor(StandardCursorType.Hand) };
        var frame = new Border { Child = canvas, CornerRadius = new CornerRadius(6), ClipToBounds = true, HorizontalAlignment = HorizontalAlignment.Left };

        // reference lines and where each way is
        canvas.Children.Add(new Line { StartPoint = new Point(0, cy), EndPoint = new Point(LvW, cy), Stroke = faint, StrokeThickness = 1, StrokeDashArray = new Avalonia.Collections.AvaloniaList<double> { 3, 4 } });
        canvas.Children.Add(new Line { StartPoint = new Point(cx, 0), EndPoint = new Point(cx, LvH), Stroke = faint, StrokeThickness = 1, StrokeDashArray = new Avalonia.Collections.AvaloniaList<double> { 3, 4 } });
        canvas.Children.Add(new Ellipse { Width = LvRing * 2, Height = LvRing * 2, Stroke = faint, StrokeThickness = 1, [Canvas.LeftProperty] = cx - LvRing, [Canvas.TopProperty] = cy - LvRing });
        TextBlock Tag(string t, double x, double y, HorizontalAlignment ha)
        {
            var tb = new TextBlock { Text = t, FontSize = 10.5, Foreground = Br("#9a9aa3") };
            tb.Measure(Size.Infinity);
            double w = tb.DesiredSize.Width;
            Canvas.SetLeft(tb, ha == HorizontalAlignment.Left ? x : ha == HorizontalAlignment.Right ? x - w : x - w / 2);
            Canvas.SetTop(tb, y);
            canvas.Children.Add(tb);
            return tb;
        }
        Tag("Down (0°)", cx + 14, LvH - 18, HorizontalAlignment.Left);
        Tag("Up (180°)", cx + 14, 4, HorizontalAlignment.Left);
        Tag("Away from base (+90°)", LvW - 6, cy + 20, HorizontalAlignment.Right);
        Tag("Towards base (-90°)", 6, cy + 20, HorizontalAlignment.Left);

        // angle from straight down
        var arc = new Avalonia.Controls.Shapes.Path { Stroke = accent, StrokeThickness = 2.5 };
        canvas.Children.Add(arc);

        // the last three joints, drawn pointing right about J5 (as in the owner's draft), turned as a whole
        const double s = 0.85;
        var wrist = new Canvas { Width = 0, Height = 0, [Canvas.LeftProperty] = cx, [Canvas.TopProperty] = cy };
        Rectangle Box(double x, double y, double w, double h, bool fill, double r = 3)
        {
            var b = new Rectangle { Width = w * s, Height = h * s, RadiusX = r, RadiusY = r };
            if (fill) b.Fill = ink; else { b.Stroke = ink; b.StrokeThickness = 4; }
            Canvas.SetLeft(b, x * s); Canvas.SetTop(b, y * s);
            wrist.Children.Add(b);
            return b;
        }
        Box(-143, -34, 46, 64, true);                         // J4 end
        Box(-99, -33, 58, 60, false, 0);                      // link to J5
        wrist.Children.Add(new Line { StartPoint = new Point(-92 * s, 0), EndPoint = new Point(LvR - 34, 0), Stroke = ink, StrokeThickness = 5, StrokeDashArray = new Avalonia.Collections.AvaloniaList<double> { 3, 2.4 } });
        Box(-40, -69, 80, 138, true);                         // J5 housing
        wrist.Children.Add(new Polygon { Points = new Avalonia.Collections.AvaloniaList<Point> { new(-35 * s, -39 * s), new(35 * s, -25 * s), new(35 * s, 35 * s), new(-35 * s, 35 * s) }, Fill = paper });
        wrist.Children.Add(new Line { StartPoint = new Point(-35 * s, 0), EndPoint = new Point(35 * s, 0), Stroke = ink, StrokeThickness = 5, StrokeDashArray = new Avalonia.Collections.AvaloniaList<double> { 3, 2.4 } });
        var turn = new RotateTransform();
        wrist.RenderTransform = turn; wrist.RenderTransformOrigin = new RelativePoint(0, 0, RelativeUnit.Absolute);
        canvas.Children.Add(wrist);

        // drag handle on the ring and the value box at the end of the tool's line (both stay upright)
        var handle = new Ellipse { Width = 18, Height = 18, Stroke = ink, StrokeThickness = 3, Fill = paper };
        ToolTip.SetTip(handle, "Drag to turn the end effector (Shift: 0.1° steps)");
        canvas.Children.Add(handle);
        var box = new TextBox { Width = 74, Height = 30, MinHeight = 30, FontSize = 13, TextAlignment = TextAlignment.Center, Padding = new Thickness(4, 4), VerticalContentAlignment = VerticalAlignment.Center, Cursor = new Cursor(StandardCursorType.Ibeam) };
        box.Classes.Add("noi18n");
        ToolTip.SetTip(box, "End effector level in degrees from straight down: + up, away from the base; - the other way, towards the base. Enter to apply");
        canvas.Children.Add(box);

        var readout = new TextBlock { FontSize = 11, Foreground = Br("#8a8a92"), Margin = new Thickness(0, 6, 0, 0), TextWrapping = TextWrapping.Wrap };

        void Render()
        {
            double off = _lvPending, th = (90 - off) * Math.PI / 180;   // screen angle of the tool's line (y down)
            turn.Angle = 90 - off;
            double ux = Math.Cos(th), uy = Math.Sin(th);
            Canvas.SetLeft(box, cx + ux * (LvR + 6) - box.Width / 2); Canvas.SetTop(box, cy + uy * (LvR + 6) - box.Height / 2);
            Canvas.SetLeft(handle, cx + ux * LvRing - 9); Canvas.SetTop(handle, cy + uy * LvRing - 9);
            if (!box.IsFocused) box.Text = LvText(off);
            const double ar = 92;
            if (Math.Abs(off) < 0.05) arc.Data = null;
            else
            {
                var start = new Point(cx, cy + ar); var end = new Point(cx + ux * ar, cy + uy * ar);
                var fig = new PathFigure { StartPoint = start, IsClosed = false, IsFilled = false };
                fig.Segments.Add(new ArcSegment { Point = end, Size = new Size(ar, ar), IsLargeArc = Math.Abs(off) > 180, SweepDirection = off > 0 ? SweepDirection.CounterClockwise : SweepDirection.Clockwise });
                arc.Data = new PathGeometry { Figures = new PathFigures { fig } };
            }
            double fromLevel = Math.Abs(off) - 90;   // + above the horizontal, - below it (either side)
            string lvl = Math.Abs(fromLevel) < 0.005 ? I18n.T("level") : fromLevel < 0 ? I18n.T($"{LvText(-fromLevel)}° below level") : I18n.T($"{LvText(fromLevel)}° above level");
            readout.Text = (Math.Abs(off) < 0.005 ? I18n.T("Straight down.") : off > 0 ? I18n.T($"{LvText(off)}° up from straight down, away from the base") + $" ({lvl})." : I18n.T($"{LvText(-off)}° from straight down, towards the base") + $" ({lvl}).")
                + (Math.Abs(_lvPending - _lvSaved) > 1e-9 ? "  " + I18n.T($"Saved: {LvText(_lvSaved)}°. Confirm to keep the new value.") : "");
            if (_lvConfirm != null) _lvConfirm.IsEnabled = Math.Abs(_lvPending - _lvSaved) > 1e-9;
        }
        _lvRender = Render;

        void Set(double v) { _lvPending = WrapDeg(v); Render(); }
        void Typed()
        {
            if (double.TryParse((box.Text ?? "").Replace("°", "").Replace("+", "").Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out var v)) Set(Math.Clamp(v, -180, 180));
            box.Text = LvText(_lvPending);
        }
        box.KeyDown += (_, e) => { if (e.Key == Key.Enter) { Typed(); e.Handled = true; } };
        box.LostFocus += (_, _) => Typed();

        bool dragging = false;
        void FromPointer(PointerEventArgs e)
        {
            var p = e.GetPosition(canvas);
            double dx = p.X - cx, dy = p.Y - cy;
            if (dx * dx + dy * dy < 16) return;
            double off = Math.Atan2(dx, dy) * 180 / Math.PI;               // tool line = (sin off, cos off) on screen
            Set((e.KeyModifiers & KeyModifiers.Shift) != 0 ? Math.Round(off, 1) : Math.Round(off));
        }
        canvas.PointerPressed += (_, e) =>
        {
            if (e.Source is Visual v && (v == box || v.GetVisualAncestors().Contains(box))) return;
            if (!e.GetCurrentPoint(canvas).Properties.IsLeftButtonPressed) return;
            dragging = true; e.Pointer.Capture(canvas); FromPointer(e); e.Handled = true;
            Focus();   // a drag ends any typing in the box
        };
        canvas.PointerMoved += (_, e) => { if (dragging) FromPointer(e); };
        canvas.PointerReleased += (_, e) => { if (!dragging) return; dragging = false; e.Pointer.Capture(null); };
        canvas.PointerCaptureLost += (_, _) => dragging = false;

        // Cancel / Confirm (bottom right, beside OK, only on this tab)
        var cancel = new Button { Content = "Cancel", Width = 90, Height = 32, HorizontalContentAlignment = HorizontalAlignment.Center, VerticalContentAlignment = VerticalAlignment.Center };
        ToolTip.SetTip(cancel, "Back to the saved value");
        cancel.Click += (_, _) => Set(_lvSaved);
        _lvConfirm = new Button { Content = "Confirm", Width = 90, Height = 32, IsEnabled = false, HorizontalContentAlignment = HorizontalAlignment.Center, VerticalContentAlignment = VerticalAlignment.Center };
        _lvConfirm.Classes.Add("act");
        ToolTip.SetTip(_lvConfirm, "Save this level for Auto level");
        _lvConfirm.Click += async (_, _) =>
        {
            Typed();
            await Save(new JsonObject { ["ee_level_deg"] = _lvPending });
            _lvSaved = Math.Clamp(Settings.Num(_st, "ee_level_deg", _lvPending), -180, 180);
            Render();
        };
        _levelRow.Children.Add(cancel); _levelRow.Children.Add(_lvConfirm);

        sp.Children.Add(frame);
        sp.Children.Add(readout);
        sp.Children.Add(Note("Auto level (hold the button beside Move) turns the real arm's J4 and J5 until the end effector points this way, in the arm's own upright plane; J1-J3 and J6 stay as they are. The value is the end effector's angle, not a joint angle: the app works out J4 and J5 from it."));
        Render();
        return sp;
    }
}
