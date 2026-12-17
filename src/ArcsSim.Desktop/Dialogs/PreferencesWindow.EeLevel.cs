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

/// <summary>Preferences > End Effector Level: the end effector's angle for Auto level (settings "ee_level_deg"),
/// as the angle of the tool's line on the page: 0 = straight down, + the way J4 turns positive, - the other way.
/// The backend turns it into J4 / J5 (Sim.LevelWrist: J4 = line + 90 at the home elbow). A side view of the last
/// three joints turns with the value: drag anywhere on the drawing, or type in the box at the end of the tool's
/// line. Nothing is stored until Confirm; Cancel goes back to the saved value.</summary>
public sealed partial class PreferencesWindow
{
    const double LvW = 480, LvH = 420, LvR = 150;
    readonly StackPanel _levelRow = new() { Orientation = Orientation.Horizontal, Spacing = 8, IsVisible = false };
    double _lvSaved, _lvPending;
    Button _lvConfirm;

    static double WrapDeg(double v) { v %= 360; if (v > 180) v -= 360; if (v <= -180) v += 360; return Math.Round(v, 2); }
    static string LvText(double v) => v.ToString("0.##", CultureInfo.InvariantCulture);

    Control LevelPane()
    {
        _lvSaved = _lvPending = Math.Clamp(Settings.Num(_st, "ee_level_deg", 0), -180, 180);
        // the settings' own tones: dark fields, grey outlines, the blue accent
        var bg = Br("#202126"); var edge = Br("#3a3b42"); var guide = Br("#303138");
        var body = Br("#3a3c44"); var outline = Br("#8a8c96"); var hollow = Br("#26272c"); var accent = Br("#4a8fe7");
        var sp = new StackPanel();
        sp.Children.Add(Note("The end effector's angle from straight down (0°): + turns it up the way J4 turns positive, - the other way. Auto level turns the end effector to this angle."));
        sp.Children[^1].Margin = new Thickness(0, 0, 0, 10);

        var cx = LvW / 2; var cy = LvH / 2;
        var canvas = new Canvas { Width = LvW, Height = LvH, Background = bg, ClipToBounds = true, Cursor = new Cursor(StandardCursorType.Hand) };
        ToolTip.SetTip(canvas, "Drag to turn the end effector (Shift: 0.1° steps)");
        var frame = new Border { Child = canvas, CornerRadius = new CornerRadius(6), BorderBrush = edge, BorderThickness = new Thickness(1), ClipToBounds = true, HorizontalAlignment = HorizontalAlignment.Left };

        canvas.Children.Add(new Line { StartPoint = new Point(0, cy), EndPoint = new Point(LvW, cy), Stroke = guide, StrokeThickness = 1 });
        canvas.Children.Add(new Line { StartPoint = new Point(cx, 0), EndPoint = new Point(cx, LvH), Stroke = guide, StrokeThickness = 1 });
        void Tag(string t, double x, double y, HorizontalAlignment ha)
        {
            var tb = new TextBlock { Text = t, FontSize = 10.5, Foreground = Br("#6e6f78") };
            tb.Classes.Add("noi18n");
            tb.Measure(Size.Infinity);
            double w = tb.DesiredSize.Width;
            Canvas.SetLeft(tb, ha == HorizontalAlignment.Left ? x : ha == HorizontalAlignment.Right ? x - w : x - w / 2);
            Canvas.SetTop(tb, y);
            canvas.Children.Add(tb);
        }
        Tag("0°", cx + 6, LvH - 18, HorizontalAlignment.Left);
        Tag("180°", cx + 6, 4, HorizontalAlignment.Left);
        Tag("+90°", LvW - 6, cy + 4, HorizontalAlignment.Right);
        Tag("-90°", 6, cy + 4, HorizontalAlignment.Left);

        var arc = new Avalonia.Controls.Shapes.Path { Stroke = accent, StrokeThickness = 1.5, Opacity = 0.7 };
        canvas.Children.Add(arc);

        // the last three joints, drawn pointing right about J5 (as in the owner's draft), turned as a whole
        var wrist = new Canvas { Width = 0, Height = 0, [Canvas.LeftProperty] = cx, [Canvas.TopProperty] = cy };
        void Box(double x, double y, double w, double h, IBrush fill, IBrush stroke, double r)
        {
            var b = new Rectangle { Width = w, Height = h, RadiusX = r, RadiusY = r, Fill = fill, Stroke = stroke, StrokeThickness = 1.5 };
            Canvas.SetLeft(b, x); Canvas.SetTop(b, y);
            wrist.Children.Add(b);
        }
        Box(-118, -27, 38, 54, body, outline, 4);                 // J4 end
        Box(-80, -24, 46, 48, hollow, outline, 2);                // link to J5
        Box(-34, -56, 68, 112, body, outline, 6);                 // J5 housing
        wrist.Children.Add(new Polygon { Points = new Avalonia.Collections.AvaloniaList<Point> { new(-27, -31), new(27, -20), new(27, 28), new(-27, 28) }, Fill = hollow, Stroke = outline, StrokeThickness = 1 });
        wrist.Children.Add(new Line { StartPoint = new Point(-76, 0), EndPoint = new Point(LvR - 30, 0), Stroke = accent, StrokeThickness = 2.5, StrokeDashArray = new Avalonia.Collections.AvaloniaList<double> { 3, 2.5 } });
        wrist.Children.Add(new Ellipse { Width = 8, Height = 8, Fill = accent, [Canvas.LeftProperty] = -4.0, [Canvas.TopProperty] = -4.0 });
        var turn = new RotateTransform();
        wrist.RenderTransform = turn; wrist.RenderTransformOrigin = new RelativePoint(0, 0, RelativeUnit.Absolute);
        canvas.Children.Add(wrist);

        // the value box at the end of the tool's line, with its degree sign (stays upright)
        var box = new TextBox { Width = 66, Height = 30, MinHeight = 30, FontSize = 13, Padding = new Thickness(4, 0), Background = Br("#16171b"), BorderBrush = edge, BorderThickness = new Thickness(1), CornerRadius = new CornerRadius(4), TextAlignment = TextAlignment.Center, HorizontalContentAlignment = HorizontalAlignment.Center, VerticalContentAlignment = VerticalAlignment.Center, Cursor = new Cursor(StandardCursorType.Ibeam) };
        box.Classes.Add("noi18n");
        ToolTip.SetTip(box, "End effector angle from straight down: + the way J4 turns positive, - the other way. Enter to apply");
        var deg = new TextBlock { Text = "°", FontSize = 20, Foreground = Br("#c8c8cf"), Margin = new Thickness(2, -5, 0, 0), VerticalAlignment = VerticalAlignment.Top };
        var field = new StackPanel { Orientation = Orientation.Horizontal, Children = { box, deg } };
        canvas.Children.Add(field);

        void Render()
        {
            double off = _lvPending, th = (90 - off) * Math.PI / 180;   // screen angle of the tool's line (y down)
            turn.Angle = 90 - off;
            double ux = Math.Cos(th), uy = Math.Sin(th);
            field.Measure(Size.Infinity);
            var fs = field.DesiredSize;
            // centre the box itself (not the degree sign) on the end of the line
            Canvas.SetLeft(field, cx + ux * LvR - box.Width / 2); Canvas.SetTop(field, cy + uy * LvR - fs.Height / 2);
            if (!box.IsFocused) box.Text = LvText(off);
            const double ar = 80;
            if (Math.Abs(off) < 0.05) arc.Data = null;
            else
            {
                var fig = new PathFigure { StartPoint = new Point(cx, cy + ar), IsClosed = false, IsFilled = false };
                fig.Segments.Add(new ArcSegment { Point = new Point(cx + ux * ar, cy + uy * ar), Size = new Size(ar, ar), IsLargeArc = Math.Abs(off) > 180, SweepDirection = off > 0 ? SweepDirection.CounterClockwise : SweepDirection.Clockwise });
                arc.Data = new PathGeometry { Figures = new PathFigures { fig } };
            }
            if (_lvConfirm != null) _lvConfirm.IsEnabled = Math.Abs(_lvPending - _lvSaved) > 1e-9;
        }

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
        Render();
        return sp;
    }
}
