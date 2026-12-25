using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Controls.Primitives;
using Avalonia.Input;
using Avalonia.Platform.Storage;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop;

/// <summary>
/// Duplicated panels. The main window's panels are set 1; a second Timeline is the timeline of set 2, a third one that of set 3.
/// A further set is another MainWindow that never opens: it only builds its own controls for every panel, and the main window's dock
/// takes from it what the user added. All sets show the same: the main window polls the state and hands it to each, what
/// the state doesn't have (typed text, switches, a recording under way) is in <see cref="Shared"/> or copied over at once.
/// Which tab, zoom or scroll position a panel is at stays its own.
/// </summary>
public sealed partial class MainWindow
{
    sealed class Shared
    {
        public bool SceneDirty = true, Deg = true, RotEuler = true, RotDeg = true, PlayReal, BakeWaiting, Override, Installing, Exporting, ProgKeys, AltWheel;
        public string InstallText = ""; public DateTime SpeedEdited;
        public Func<string, Task<bool>> ToolPick;
        public (string track, List<JsonObject> keys) RecClip; public List<JsonObject> GimClip;
        public readonly Dictionary<string, bool> ListVis = new();
        public MainWindow ProgAt;   // whose program panel was clicked last
        // voice
        public bool VoiceOn, VoiceDropped; public DateTime VoiceSince; public long? VoiceAuto; public Task VoiceLast = Task.CompletedTask; public readonly HashSet<long> VoiceTold = new();
    }

    readonly MainWindow _main; readonly int _no = 1; readonly List<MainWindow> _sets = new(); readonly Shared _sh;
    MainWindow Main => _main ?? this;
    bool Copy => _main != null;
    IEnumerable<MainWindow> Sets => Main._sets;

    bool _sceneDirty { get => _sh.SceneDirty; set => _sh.SceneDirty = value; }
    bool _deg { get => _sh.Deg; set => _sh.Deg = value; }
    /// <summary>Object rotation fields: Euler (rx, ry, rz) or quaternion (w, x, y, z), and Euler in degrees or radians.</summary>
    bool _rotEuler { get => _sh.RotEuler; set => _sh.RotEuler = value; }
    bool _rotDeg { get => _sh.RotDeg; set => _sh.RotDeg = value; }
    bool _playReal { get => _sh.PlayReal; set => _sh.PlayReal = value; }
    bool _bakeWaiting { get => _sh.BakeWaiting; set => _sh.BakeWaiting = value; }
    bool _override { get => _sh.Override; set => _sh.Override = value; }
    bool _installing { get => _sh.Installing; set => _sh.Installing = value; }
    bool _exporting { get => _sh.Exporting; set => _sh.Exporting = value; }
    bool _progKeys { get => _sh.ProgKeys; set => _sh.ProgKeys = value; }
    bool _altWheel { get => _sh.AltWheel; set => _sh.AltWheel = value; }
    string _installText { get => _sh.InstallText; set => _sh.InstallText = value; }
    DateTime _speedEdited { get => _sh.SpeedEdited; set => _sh.SpeedEdited = value; }
    /// <summary>Look At's ○ tool pick in progress: the next object clicked (3D view or list) becomes the tool.</summary>
    Func<string, Task<bool>> _toolPick { get => _sh.ToolPick; set => _sh.ToolPick = value; }
    (string track, List<JsonObject> keys) _recClip { get => _sh.RecClip; set => _sh.RecClip = value; }
    List<JsonObject> _gimClip { get => _sh.GimClip; set => _sh.GimClip = value; }
    Dictionary<string, bool> _listVis => _sh.ListVis;
    bool _voiceOn { get => _sh.VoiceOn; set => _sh.VoiceOn = value; }
    bool _voiceDropped { get => _sh.VoiceDropped; set => _sh.VoiceDropped = value; }
    DateTime _voiceSince { get => _sh.VoiceSince; set => _sh.VoiceSince = value; }
    long? _voiceAuto { get => _sh.VoiceAuto; set => _sh.VoiceAuto = value; }
    Task _voiceLast { get => _sh.VoiceLast; set => _sh.VoiceLast = value; }
    HashSet<long> _voiceTold => _sh.VoiceTold;

    /// <summary>What Object Properties is built for. Set to null, every Object Properties panel is built again.</summary>
    string _propKey { get => _propKeyMine; set { if (value != null) _propKeyMine = value; else foreach (var s in Sets) s._propKeyMine = null; } }
    string _propKeyMine;

    new IStorageProvider StorageProvider => Copy ? _main.StorageProvider : base.StorageProvider;

    /// <summary>Another set of panels, for duplicates.</summary>
    MainWindow(MainWindow main, int no)
    {
        _main = main; _no = no; _sh = main._sh;
        _view = new(main._view.Camera);
        BuildMenu(); BuildBodies();
        WireViewport(); WireTimeline(); ApplyPrefs();
        _tl.AltWheel += () => _altWheel = true;
        _spd.CopyFrom(main._spd); _view.Scene = main._view.Scene;
        _mirroring = true;
        try
        {
            _repeat.Text = main._repeat.Text; _delay.Text = main._delay.Text; _voiceBox.Text = main._voiceBox.Text; _previewChk.IsChecked = main._previewChk.IsChecked;
            _tl.Snap = main._tl.Snap; _snapBtn.Classes.Set("on", _tl.Snap); _tl.Playhead = main._tl.Playhead; _pathWin.IsChecked = main._pathWin.IsChecked;
        }
        finally { _mirroring = false; }
        ShowPlayArmHere(); SyncEyes();
    }

    /// <summary>Set n (2, 3 …), made when the first duplicate that needs it is added.</summary>
    MainWindow SetNo(int no)
    {
        while (_sets.Count < no)
        {
            var s = new MainWindow(this, _sets.Count + 1); _sets.Add(s);
            if (_status.Count > 0) s.TakeStatus(_status);
        }
        return _sets[no - 1];
    }

    string IdOf(string kind) => _no == 1 ? kind : kind + "#" + _no;
    /// <summary>Is this set's panel anywhere on screen?</summary>
    bool Shown(string kind) => Main._dock?.Docked(IdOf(kind)) == true || Main.WindowOf(IdOf(kind)) != null;
    bool AnyShown => !Copy || DockPanels.Any(p => p.id != "estop" && Shown(p.id));

    // ------------------------------------------------------------------ typed into one, shown in all
    static bool _mirroring;
    void Mirror(AvaloniaProperty prop, Func<MainWindow, Control> of) => of(this).PropertyChanged += (_, e) =>
    {
        if (e.Property != prop || _mirroring) return;
        _mirroring = true;
        try { foreach (var s in Sets) if (s != this && of(s) is { } o && !Equals(o.GetValue(prop), e.NewValue)) o.SetCurrentValue(prop, e.NewValue); }
        finally { _mirroring = false; }
    };

    /// <summary>What is still being typed into a block counts, whichever program panel it is in.</summary>
    async Task CommitPrograms()
    {
        foreach (var s in Sets.ToList()) s._prog.Commit();
        foreach (var s in Sets.ToList()) await s._progSending;
    }

    void DragCursor(Cursor c) { Main.Cursor = c; foreach (var w in Main._ownWins.Values) w.Cursor = c; }
}
