using Avalonia;
using Avalonia.Controls.ApplicationLifetimes;
using Avalonia.Markup.Xaml;

namespace ArcsSim.Desktop;

public partial class App : Application
{
    public override void Initialize() => AvaloniaXamlLoader.Load(this);

    static Avalonia.Controls.WindowIcon _icon;
    /// <summary>The app icon (Assets/arc_sim_icon.png) for every window's title bar / taskbar; the exe's own icon is Assets/app.ico.</summary>
    public static Avalonia.Controls.WindowIcon Icon =>
        _icon ??= new Avalonia.Controls.WindowIcon(Avalonia.Platform.AssetLoader.Open(new Uri("avares://ArcsSimulator/Assets/arc_sim_icon.png")));

    public override void OnFrameworkInitializationCompleted()
    {
        if (ApplicationLifetime is IClassicDesktopStyleApplicationLifetime desktop)
        {
            ButtonLight.Start();
            desktop.MainWindow = new MainWindow();
            desktop.ShutdownMode = Avalonia.Controls.ShutdownMode.OnMainWindowClose;
        }
        base.OnFrameworkInitializationCompleted();
    }
}
