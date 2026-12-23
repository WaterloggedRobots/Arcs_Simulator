using ArcsSim.Voice;
using Silk.NET.SDL;

namespace ArcsSim.Desktop;

/// <summary>The PC's microphone through SDL2 (already here for the game controller): 16 kHz mono floats, SDL converts.</summary>
public sealed unsafe class Microphone : IMicrophone
{
    const int PollMs = 20;
    Sdl _sdl;
    uint _dev;
    System.Threading.Thread _thread;
    volatile bool _run;

    readonly object _initLock = new();

    void Init()
    {
        lock (_initLock)
        {
            if (_sdl != null) return;
            var sdl = Sdl.GetApi();
            if (sdl.InitSubSystem(Sdl.InitAudio) != 0) throw new Exception("no audio system: " + sdl.GetErrorS());
            _sdl = sdl;
        }
    }

    public List<string> Devices()
    {
        Init();
        var l = new List<string>();
        int n = _sdl.GetNumAudioDevices(1);
        for (int i = 0; i < n; i++) l.Add(_sdl.GetAudioDeviceNameS(i, 1));
        return l;
    }

    public void Start(string device, Action<float[]> onSamples)
    {
        Init();
        var want = new AudioSpec { Freq = SpeechModel.SampleRate, Format = Sdl.AudioF32Sys, Channels = 1, Samples = 512 };
        AudioSpec got;
        _dev = string.IsNullOrEmpty(device) ? _sdl.OpenAudioDevice((byte*)null, 1, &want, &got, 0) : _sdl.OpenAudioDevice(device, 1, &want, &got, 0);
        if (_dev == 0) throw new Exception((string.IsNullOrEmpty(device) ? "no microphone: " : $"microphone \"{device}\": ") + _sdl.GetErrorS());
        _run = true;
        _thread = new System.Threading.Thread(() => { while (_run) { Drain(onSamples); System.Threading.Thread.Sleep(PollMs); } Drain(onSamples); }) { IsBackground = true, Name = "microphone" };
        _sdl.PauseAudioDevice(_dev, 0);
        _thread.Start();
    }

    void Drain(Action<float[]> onSamples)
    {
        uint n = _sdl.GetQueuedAudioSize(_dev) / sizeof(float);
        if (n == 0) return;
        var x = new float[n];
        fixed (float* p = x) n = _sdl.DequeueAudio(_dev, p, n * sizeof(float)) / sizeof(float);
        if (n > 0) onSamples(n == x.Length ? x : x[..(int)n]);
    }

    public void Stop()
    {
        if (_dev == 0) return;
        _sdl.PauseAudioDevice(_dev, 1);
        _run = false;
        _thread?.Join();
        _sdl.CloseAudioDevice(_dev);
        _dev = 0;
    }
}
