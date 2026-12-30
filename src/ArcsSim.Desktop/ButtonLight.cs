using Avalonia;
using Avalonia.Controls;
using Avalonia.Media;

namespace ArcsSim.Desktop;

/// <summary>The soft light on buttons, from the top left. Its edge runs along the button's own diagonal, so it falls at an
/// angle on wide buttons too (a plain corner-to-corner gradient turns into left-to-right on those).</summary>
static class ButtonLight
{
    static readonly (string Key, (double At, string Colour)[] Stops)[] Looks =
    {
        ("LightButton", new[] { (0.0, "#363636"), (0.5, "#2c2c2c"), (1.0, "#282828") }),
        ("LightOff", new[] { (0.0, "#2d2d2d"), (1.0, "#282828") }),
        ("LightResume", new[] { (0.0, "#616161"), (1.0, "#494949") }),
        ("LightStop", new[] { (0.0, "#c93236"), (0.5, "#c1292d"), (1.0, "#b72428") }),
    };

    public static void Start() => Visual.BoundsProperty.Changed.AddClassHandler<Button>((b, _) => Light(b));

    static void Light(Button b)
    {
        double w = b.Bounds.Width, h = b.Bounds.Height; if (w < 1 || h < 1) return;
        double k = 2 * w * h / (w * w + h * h);
        var end = new RelativePoint(k * h, k * w, RelativeUnit.Absolute);
        foreach (var (key, stops) in Looks)
        {
            var g = new LinearGradientBrush { StartPoint = new RelativePoint(0, 0, RelativeUnit.Absolute), EndPoint = end };
            foreach (var (at, c) in stops) g.GradientStops.Add(new GradientStop(Color.Parse(c), at));
            b.Resources[key] = g;
        }
    }
}
