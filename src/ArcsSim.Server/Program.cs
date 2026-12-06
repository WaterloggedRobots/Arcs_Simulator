using ArcsSim.Server;

// Headless: the server alone (open http://127.0.0.1:5000 in a browser).
// The desktop app (ArcsSim.App) hosts the same server in its window.
int port = ServerHost.DefaultPort;
foreach (var a in args) if (a.StartsWith("--port=") && int.TryParse(a[7..], out var p)) port = p;
var app = ServerHost.Build(args, port);
ServerHost.StartThreads();
ArcsSim.Log.Info($"AUBO ARCS Simulator (C#) on http://127.0.0.1:{port}");
app.Run();
