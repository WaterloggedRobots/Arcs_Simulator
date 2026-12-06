using System.Diagnostics;
using System.Net;
using System.Net.Sockets;
using ArcsSim.Runtime;
using ArcsSim.Server;
using Microsoft.Web.WebView2.WinForms;

namespace ArcsSim.App;

/// <summary>
/// The desktop app: the same server as ArcsSim.Server, hosted in-process, and
/// the page shown in a WebView2 (Edge) window, like the Deck edition's
/// pywebview window. File > Open / Save use native dialogs here.
/// </summary>
static class Program
{
    [STAThread]
    static void Main(string[] args)
    {
        ApplicationConfiguration.Initialize();
        int port = FreePort(ServerHost.DefaultPort);
        var web = ServerHost.Build(args, port);
        ServerHost.StartThreads();
        web.StartAsync().GetAwaiter().GetResult();
        var url = $"http://127.0.0.1:{port}/";
        Log.Info("AUBO ARCS Simulator (C#) on " + url);

        var form = new MainForm(url);
        Sim.PickOpenPath = () => OnUi(form, () =>
        {
            using var d = new OpenFileDialog { Filter = "Arcs path (*.arcspath;*.json)|*.arcspath;*.json|All files|*.*", InitialDirectory = AppPaths.EnsureDir(AppPaths.PathsDir) };
            return d.ShowDialog(form) == DialogResult.OK ? d.FileName : null;
        });
        Sim.PickSavePath = suggest => OnUi(form, () =>
        {
            using var d = new SaveFileDialog { Filter = "Arcs path (*.arcspath)|*.arcspath|All files|*.*", FileName = suggest, InitialDirectory = AppPaths.EnsureDir(AppPaths.PathsDir) };
            return d.ShowDialog(form) == DialogResult.OK ? d.FileName : null;
        });
        Application.Run(form);
        ServerHost.Shutdown();
        try { web.StopAsync().Wait(2000); } catch { }
        Environment.Exit(0);
    }

    static T OnUi<T>(Control c, Func<T> f) => c.InvokeRequired ? (T)c.Invoke(f) : f();

    static int FreePort(int preferred)
    {
        for (int p = preferred; p < preferred + 20; p++)
        {
            try { var l = new TcpListener(IPAddress.Loopback, p); l.Start(); l.Stop(); return p; } catch { }
        }
        var any = new TcpListener(IPAddress.Loopback, 0); any.Start(); int port = ((IPEndPoint)any.LocalEndpoint).Port; any.Stop();
        return port;
    }
}

sealed class MainForm : Form
{
    readonly WebView2 _view = new() { Dock = DockStyle.Fill, DefaultBackgroundColor = System.Drawing.Color.FromArgb(24, 25, 27) };
    readonly string _url;

    public MainForm(string url)
    {
        _url = url;
        Text = "AUBO ARCS Simulator";
        BackColor = System.Drawing.Color.FromArgb(24, 25, 27);
        WindowState = FormWindowState.Maximized;
        MinimumSize = new System.Drawing.Size(1100, 700);
        try { Icon = System.Drawing.Icon.ExtractAssociatedIcon(Application.ExecutablePath); } catch { }
        Controls.Add(_view);
        Load += async (_, _) =>
        {
            try
            {
                var dataDir = System.IO.Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "ArcsSimulator", "WebView2");
                var env = await Microsoft.Web.WebView2.Core.CoreWebView2Environment.CreateAsync(null, dataDir);
                await _view.EnsureCoreWebView2Async(env);
                _view.CoreWebView2.Settings.AreDevToolsEnabled = true;
                _view.CoreWebView2.Settings.IsStatusBarEnabled = false;
                _view.CoreWebView2.DocumentTitleChanged += (_, _) => Text = "AUBO ARCS Simulator · " + _view.CoreWebView2.DocumentTitle;
                // Downloads (Export, speed export) go to the user's Downloads folder as in a browser.
                _view.Source = new Uri(_url);
            }
            catch (Exception e)
            {
                // No WebView2 runtime: use the default browser instead (the app keeps serving until closed).
                Log.Info("WebView2 unavailable (" + e.Message + "): opening the browser");
                Process.Start(new ProcessStartInfo(_url) { UseShellExecute = true });
                var l = new Label { Text = "The simulator is running in your browser:\n" + _url + "\n\nClose this window to quit.", Dock = DockStyle.Fill,
                    ForeColor = System.Drawing.Color.Gainsboro, TextAlign = System.Drawing.ContentAlignment.MiddleCenter, Font = new System.Drawing.Font("Segoe UI", 12) };
                Controls.Remove(_view); Controls.Add(l);
            }
        };
    }
}
