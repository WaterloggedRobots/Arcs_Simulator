using System.Numerics;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Input;
using Avalonia.OpenGL;
using Avalonia.OpenGL.Controls;
using Avalonia.Threading;
using Silk.NET.OpenGL;

namespace ArcsSim.Desktop.Viewer;

/// <summary>
/// The native 3D view (replaces Viser / the three.js page): an OpenGL viewport in the
/// Avalonia window, drawn with Silk.NET. Scene content comes from <see cref="RenderScene"/>
/// (built from Sim.SceneFrame on the UI thread); picks and gizmo drags go back through the events.
/// Mouse: left drag orbits, right / middle drag pans, wheel zooms, click picks; W / E switch the
/// gizmo between move and rotate.
/// </summary>
public sealed class Viewport3D : OpenGlControlBase, Avalonia.Rendering.ICustomHitTest
{
    /// <summary>The GL surface draws nothing Avalonia can hit-test, so take every point inside the bounds (drags never arrived otherwise).</summary>
    public bool HitTest(Point p) => new Rect(Bounds.Size).Contains(p);
    public readonly OrbitCamera Camera;
    volatile RenderScene _scene;
    public RenderScene Scene { get => _scene; set { _scene = value; if (Pov == null && Follow == null) SyncGizmo(); RequestNextFrameRendering(); } }

    /// <summary>Camera view mode: render from this (eye, forward, up, vertical fov in degrees) instead of the orbit
    /// camera, with no gizmo, and leave out the things picked as <see cref="HidePick"/> (the camera's own body).</summary>
    public Func<(Vector3 eye, Vector3 fwd, Vector3 up, float vfov)?> Pov;
    public string HidePick;

    /// <summary>A second picture of this view: the same side of the scene, no transform handles.</summary>
    public Viewport3D Follow;

    /// <summary>Move this view's camera from elsewhere.</summary>
    public void Steer(Action<OrbitCamera> move) { move(Camera); RequestNextFrameRendering(); CameraMoved?.Invoke(); }

    /// <summary>Camera view mode leaves out the camera's own body and the path editing marks (waypoints, path
    /// curves, sample dots, Bezier handles): a sim camera sees only the scene.</summary>
    bool Hidden(string pick) => (Pov != null || _jobPov) && pick != null &&
        (pick == (_jobPov ? _jobHide : HidePick) || pick == "path" || pick.StartsWith("wp:") || pick.StartsWith("sample:") || pick.StartsWith("ctrl:"));

    public event Action<string, string> Picked;                       // target ("" = empty space), mode (replace / add / range)
    public event Action<string, Vector3, Quaternion, bool> GizmoDragged; // target, pos, wxyz, start of drag
    public event Action<string> GizmoReleased;                            // target: the drag is over (one undo step)
    public event Action<string, Point?> Hovered;                       // label (null = none), position
    public event Action CameraMoved;

    GL _gl;
    uint _prog; int _uModel, _uVp, _uColor, _uLit;
    readonly Dictionary<MeshData, (uint vao, uint vbo, int n)> _gpu = new();
    uint _lineVao, _lineVbo;
    MeshData _floor, _torus;
    float[] _gridPts;

    /// <summary>With a camera given, it is that of another view, which also moves it on.</summary>
    public Viewport3D(OrbitCamera shared = null)
    {
        Camera = shared ?? new();
        Focusable = true;
        ClipToBounds = true;
        _floor = Shapes.Box();
        _torus = Shapes.Torus(0.02f);
        var g = new List<float>();
        for (int i = -20; i <= 20; i++)
        {
            float v = i * 0.1f;
            g.AddRange(new[] { v, -2f, 0.001f, v, 2f, 0.001f, -2f, v, 0.001f, 2f, v, 0.001f });
        }
        _gridPts = g.ToArray();
        var tick = new DispatcherTimer(TimeSpan.FromMilliseconds(16), DispatcherPriority.Render, (_, _) =>
        {
            if (shared == null && Camera.Step(0.016f)) { RequestNextFrameRendering(); CameraMoved?.Invoke(); }
        });
        tick.Start();
    }

    // ================================================================== GL
    protected override void OnOpenGlInit(GlInterface gi)
    {
        _gl = GL.GetApi(gi.GetProcAddress);
        Log.Info($"3D view: {GlVersion.Type} {GlVersion.Major}.{GlVersion.Minor}, {_gl.GetStringS(StringName.Renderer)}");
        bool es = GlVersion.Type == GlProfileType.OpenGLES;
        string head = es ? "#version 300 es\nprecision highp float;\n" : "#version 330 core\n";
        const string vs = @"
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNrm;
uniform mat4 uModel;
uniform mat4 uVp;
out vec3 vN;
void main() {
  vN = mat3(uModel) * aNrm;
  gl_Position = uVp * uModel * vec4(aPos, 1.0);
}";
        const string fs = @"
in vec3 vN;
uniform vec4 uColor;
uniform float uLit;
out vec4 fragColor;
void main() {
  vec3 n = length(vN) > 1e-6 ? normalize(vN) : vec3(0.0, 0.0, 1.0);
  if (!gl_FrontFacing) n = -n;
  float hemi = mix(0.42, 1.0, n.z * 0.5 + 0.5);
  float sun = max(dot(n, normalize(vec3(2.0, -1.5, 3.0))), 0.0);
  vec3 lit = uColor.rgb * (0.62 * hemi + 0.55 * sun);
  fragColor = vec4(mix(uColor.rgb, lit, uLit), uColor.a);
}";
        _prog = Link(head + vs, head + fs);
        _uModel = _gl.GetUniformLocation(_prog, "uModel"); _uVp = _gl.GetUniformLocation(_prog, "uVp");
        _uColor = _gl.GetUniformLocation(_prog, "uColor"); _uLit = _gl.GetUniformLocation(_prog, "uLit");
        _lineVao = _gl.GenVertexArray(); _lineVbo = _gl.GenBuffer();
        _gl.BindVertexArray(_lineVao);
        _gl.BindBuffer(BufferTargetARB.ArrayBuffer, _lineVbo);
        Attribs(3);
        _gl.BindVertexArray(0);
    }

    uint Link(string vsrc, string fsrc)
    {
        uint Comp(ShaderType t, string src)
        {
            var s = _gl.CreateShader(t); _gl.ShaderSource(s, src); _gl.CompileShader(s);
            _gl.GetShader(s, ShaderParameterName.CompileStatus, out int ok);
            if (ok == 0) Log.Info("viewport shader: " + _gl.GetShaderInfoLog(s));
            return s;
        }
        var v = Comp(ShaderType.VertexShader, vsrc); var f = Comp(ShaderType.FragmentShader, fsrc);
        var p = _gl.CreateProgram(); _gl.AttachShader(p, v); _gl.AttachShader(p, f); _gl.LinkProgram(p);
        _gl.GetProgram(p, ProgramPropertyARB.LinkStatus, out int lk);
        if (lk == 0) Log.Info("viewport program: " + _gl.GetProgramInfoLog(p));
        _gl.DeleteShader(v); _gl.DeleteShader(f);
        return p;
    }

    unsafe void Attribs(int floats)
    {
        // floats = 6: position + normal; 3: position only (normal attribute constant)
        _gl.EnableVertexAttribArray(0);
        _gl.VertexAttribPointer(0, 3, VertexAttribPointerType.Float, false, (uint)(floats * 4), (void*)0);
        if (floats == 6)
        {
            _gl.EnableVertexAttribArray(1);
            _gl.VertexAttribPointer(1, 3, VertexAttribPointerType.Float, false, 24, (void*)12);
        }
        else { _gl.DisableVertexAttribArray(1); _gl.VertexAttrib3(1, 0f, 0f, 0f); }
    }

    unsafe (uint vao, uint vbo, int n) Gpu(MeshData m)
    {
        if (_gpu.TryGetValue(m, out var g)) return g;
        var vao = _gl.GenVertexArray(); var vbo = _gl.GenBuffer();
        _gl.BindVertexArray(vao);
        _gl.BindBuffer(BufferTargetARB.ArrayBuffer, vbo);
        fixed (float* p = m.Verts) _gl.BufferData(BufferTargetARB.ArrayBuffer, (nuint)(m.Verts.Length * 4), p, BufferUsageARB.StaticDraw);
        Attribs(6);
        _gl.BindVertexArray(0);
        g = (vao, vbo, m.VertexCount);
        _gpu[m] = g;
        return g;
    }

    protected override void OnOpenGlDeinit(GlInterface gi)
    {
        if (_gl == null) return;
        foreach (var g in _gpu.Values) { _gl.DeleteBuffer(g.vbo); _gl.DeleteVertexArray(g.vao); }
        _gpu.Clear();
        _gl.DeleteBuffer(_lineVbo); _gl.DeleteVertexArray(_lineVao); _gl.DeleteProgram(_prog);
        _gl = null;
    }

    unsafe void SetMat(int loc, Matrix4x4 m) => _gl.UniformMatrix4(loc, 1, false, (float*)&m);

    void Draw(DrawItem it)
    {
        var g = Gpu(it.Mesh);
        SetMat(_uModel, it.Model);
        _gl.Uniform4(_uColor, it.Color.X, it.Color.Y, it.Color.Z, it.Color.W);
        _gl.Uniform1(_uLit, it.Lit ? 1f : 0f);
        _gl.BindVertexArray(g.vao);
        _gl.DrawArrays(PrimitiveType.Triangles, 0, (uint)g.n);
    }

    float _scale = 1;   // display scaling of the last frame

    /// <summary>Lines `px` pixels wide: a camera-facing quad per segment with a round join at each end.
    /// (glLineWidth above 1 is not supported by core profile contexts or ANGLE.)</summary>
    void DrawThick(float[] pts, Vector4 col, float px, Matrix4x4 vp, Vector3 eye, int h)
    {
        const int Sides = 8;
        float yScale = new Vector3(vp.M12, vp.M22, vp.M32).Length();
        var tri = new List<float>();
        void V(Vector3 v) { tri.Add(v.X); tri.Add(v.Y); tri.Add(v.Z); }
        // half the width in metres at p, so the line keeps its pixel width at any distance
        float Half(Vector3 p) => px * MathF.Max(1e-4f, Vector4.Transform(new Vector4(p, 1), vp).W) / (h * yScale);
        void Disc(Vector3 p, float r)
        {
            var n = Vector3.Normalize(eye - p);
            var u = Vector3.Normalize(Vector3.Cross(n, MathF.Abs(n.Z) < 0.9f ? Vector3.UnitZ : Vector3.UnitX));
            var v = Vector3.Cross(n, u);
            Vector3 At(int i) { var (sn, cs) = MathF.SinCos(i * MathF.Tau / Sides); return p + (u * cs + v * sn) * r; }
            for (int i = 0; i < Sides; i++) { V(p); V(At(i)); V(At(i + 1)); }
        }
        for (int i = 0; i + 5 < pts.Length; i += 6)
        {
            var a = new Vector3(pts[i], pts[i + 1], pts[i + 2]); var b = new Vector3(pts[i + 3], pts[i + 4], pts[i + 5]);
            if (Vector3.DistanceSquared(a, b) < 1e-12f) continue;   // the tool stood still
            float ra = Half(a), rb = Half(b);
            Disc(a, ra); Disc(b, rb);
            var side = Vector3.Cross(b - a, eye - a);
            if (side.LengthSquared() < 1e-16f) continue;            // seen end-on: the discs cover it
            side = Vector3.Normalize(side);
            V(a - side * ra); V(a + side * ra); V(b + side * rb);
            V(a - side * ra); V(b + side * rb); V(b - side * rb);
        }
        DrawLines(tri.ToArray(), col, PrimitiveType.Triangles);
    }

    unsafe void DrawLines(float[] pts, Vector4 col, PrimitiveType type = PrimitiveType.Lines)
    {
        if (pts == null || pts.Length < 6) return;
        SetMat(_uModel, Matrix4x4.Identity);
        _gl.Uniform4(_uColor, col.X, col.Y, col.Z, col.W);
        _gl.Uniform1(_uLit, 0f);
        _gl.BindVertexArray(_lineVao);
        _gl.BindBuffer(BufferTargetARB.ArrayBuffer, _lineVbo);
        fixed (float* p = pts) _gl.BufferData(BufferTargetARB.ArrayBuffer, (nuint)(pts.Length * 4), p, BufferUsageARB.StreamDraw);
        _gl.DrawArrays(type, 0, (uint)(pts.Length / 3));
    }

    // ================================================================== offscreen captures (saved path previews)
    /// <summary>Scenes rendered offscreen from the world view's camera, read back as RGB (top row first).</summary>
    public sealed class CaptureJob
    {
        public List<RenderScene> Scenes; public int W, H;
        public (Vector3 eye, Vector3 fwd, Vector3 up, float vfov)? Pov;   // from a camera of the scene, else from this view's own
        public string HidePick;                                       // that camera's own body
        public List<byte[]> Frames = new();
        public Action<CaptureJob, string> Done;   // error or null, on the UI thread
    }
    readonly Queue<CaptureJob> _captures = new();
    bool _jobPov; string _jobHide;   // while a camera's picture is drawn off screen
    uint _capFbo, _capColor, _capDepth; int _capW, _capH;

    /// <summary>It draws: it is in a window.</summary>
    public bool Live => _gl != null && IsEffectivelyVisible;
    public void Capture(CaptureJob job) { _captures.Enqueue(job); RequestNextFrameRendering(); }

    unsafe void RunCaptures(int fb)
    {
        var job = _captures.Peek();
        string err = null;
        try
        {
            if (_capFbo == 0 || _capW != job.W || _capH != job.H)
            {
                if (_capFbo != 0) { _gl.DeleteFramebuffer(_capFbo); _gl.DeleteRenderbuffer(_capColor); _gl.DeleteRenderbuffer(_capDepth); }
                _capFbo = _gl.GenFramebuffer(); _capColor = _gl.GenRenderbuffer(); _capDepth = _gl.GenRenderbuffer();
                _gl.BindRenderbuffer(RenderbufferTarget.Renderbuffer, _capColor);
                _gl.RenderbufferStorage(RenderbufferTarget.Renderbuffer, InternalFormat.Rgba8, (uint)job.W, (uint)job.H);
                _gl.BindRenderbuffer(RenderbufferTarget.Renderbuffer, _capDepth);
                _gl.RenderbufferStorage(RenderbufferTarget.Renderbuffer, InternalFormat.DepthComponent24, (uint)job.W, (uint)job.H);
                _gl.BindFramebuffer(FramebufferTarget.Framebuffer, _capFbo);
                _gl.FramebufferRenderbuffer(FramebufferTarget.Framebuffer, FramebufferAttachment.ColorAttachment0, RenderbufferTarget.Renderbuffer, _capColor);
                _gl.FramebufferRenderbuffer(FramebufferTarget.Framebuffer, FramebufferAttachment.DepthAttachment, RenderbufferTarget.Renderbuffer, _capDepth);
                _capW = job.W; _capH = job.H;
            }
            _gl.BindFramebuffer(FramebufferTarget.Framebuffer, _capFbo);
            if (_gl.CheckFramebufferStatus(FramebufferTarget.Framebuffer) != GLEnum.FramebufferComplete) throw new InvalidOperationException("no offscreen buffer");
            var px = new byte[job.W * job.H * 4];
            // a few frames per paint, so the window stays responsive
            for (int n = 0; n < 6 && job.Frames.Count < job.Scenes.Count; n++)
            {
                float aspect = Camera.Aspect;
                Camera.Aspect = (float)job.W / job.H;
                var vp = Camera.View() * Camera.Proj();
                Camera.Aspect = aspect;
                if (job.Pov is { } c)
                {
                    vp = Matrix4x4.CreateLookAt(c.eye, c.eye + c.fwd, c.up) * Matrix4x4.CreatePerspectiveFieldOfView(Math.Clamp(c.vfov, 5f, 170f) * MathF.PI / 180, (float)job.W / job.H, 0.01f, 100f);
                    _jobPov = true; _jobHide = job.HidePick;
                    try { RenderAll(job.Scenes[job.Frames.Count], job.W, job.H, vp, c.eye, true, false, c.eye.Z >= 0); }
                    finally { _jobPov = false; }
                }
                else RenderAll(job.Scenes[job.Frames.Count], job.W, job.H, vp, Camera.Eye, false, false, !Camera.BelowFloor);
                _gl.Finish();
                fixed (byte* p = px) _gl.ReadPixels(0, 0, (uint)job.W, (uint)job.H, PixelFormat.Rgba, PixelType.UnsignedByte, p);
                var rgb = new byte[job.W * job.H * 3];
                for (int y = 0; y < job.H; y++)
                    for (int x = 0; x < job.W; x++)
                    {
                        int si = ((job.H - 1 - y) * job.W + x) * 4, di = (y * job.W + x) * 3;
                        rgb[di] = px[si]; rgb[di + 1] = px[si + 1]; rgb[di + 2] = px[si + 2];
                    }
                job.Frames.Add(rgb);
            }
        }
        catch (Exception e) { err = "render failed: " + e.Message; }
        _gl.BindFramebuffer(FramebufferTarget.Framebuffer, (uint)fb);
        if (err != null || job.Frames.Count >= job.Scenes.Count)
        {
            _captures.Dequeue();
            var done = job.Done;
            Avalonia.Threading.Dispatcher.UIThread.Post(() => done?.Invoke(job, err));
        }
        RequestNextFrameRendering();
    }

    protected override void OnOpenGlRender(GlInterface gi, int fb)
    {
        if (_gl == null) return;
        if (_captures.Count > 0) RunCaptures(fb);
        double scale = VisualRoot?.RenderScaling ?? 1;
        _scale = (float)scale;
        int w = Math.Max(1, (int)(Bounds.Width * scale)), h = Math.Max(1, (int)(Bounds.Height * scale));
        Camera.Aspect = (float)w / h;
        if (Follow != null) Camera.Copy(Follow.Camera);
        var vp = Camera.View() * Camera.Proj();
        var pov = Pov?.Invoke();
        if (pov is { } pv)
            vp = Matrix4x4.CreateLookAt(pv.eye, pv.eye + pv.fwd, pv.up) * Matrix4x4.CreatePerspectiveFieldOfView(Math.Clamp(pv.vfov, 5f, 170f) * MathF.PI / 180, (float)w / h, 0.01f, 100f);
        bool under = Camera.BelowFloor;
        if (pov is { } pv3)
        {
            // looking through a camera: re-check only when that camera has moved
            if (pv3.eye != _povEye) { _povEye = pv3.eye; _povUnder = pv3.eye.Z < 0; }
            under = _povUnder;
        }
        RenderAll(_scene, w, h, vp, pov is { } pv2 ? pv2.eye : Camera.Eye, Pov != null, Pov == null && Follow == null, !under);
    }

    Vector3 _povEye = new(float.NaN); bool _povUnder;
    static readonly float[] FloorOutline = { -2, -2, 0, 2, -2, 0, 2, -2, 0, 2, 2, 0, 2, 2, 0, -2, 2, 0, -2, 2, 0, -2, -2, 0 };

    void RenderAll(RenderScene s, int w, int h, Matrix4x4 vp, Vector3 eye, bool povMode, bool gizmo, bool floor = true)
    {
        _gl.Viewport(0, 0, (uint)w, (uint)h);
        _gl.ClearColor(0x21 / 255f, 0x22 / 255f, 0x24 / 255f, 1);
        _gl.ClearDepth(1);
        _gl.Clear((uint)(ClearBufferMask.ColorBufferBit | ClearBufferMask.DepthBufferBit));
        _gl.Enable(EnableCap.DepthTest);
        _gl.DepthFunc(DepthFunction.Lequal);
        _gl.Disable(EnableCap.CullFace);
        _gl.Enable(EnableCap.Blend);
        _gl.BlendFunc(BlendingFactor.SrcAlpha, BlendingFactor.OneMinusSrcAlpha);
        _gl.UseProgram(_prog);
        SetMat(_uVp, vp);

        // floor, grid, world axes
        if (floor)   // left out while the camera is under it
        {
            Draw(new DrawItem { Mesh = _floor, Model = Matrix4x4.CreateScale(4, 4, 0.004f) * Matrix4x4.CreateTranslation(0, 0, -0.002f), Color = SceneBuilder.Hex(0x5a5a5a) });
            DrawLines(_gridPts, SceneBuilder.Hex(0x484848));
        }
        else DrawLines(FloorOutline, SceneBuilder.Hex(0xffffff));   // hidden floor: its white outline shows where it is
        if (!povMode)   // world axes are a helper: camera views leave them out
        {
            DrawLines(SceneBuilder.Seg(new(0, 0, 0.002f), new(0.15f, 0, 0.002f)), SceneBuilder.Hex(0xff3030));
            DrawLines(SceneBuilder.Seg(new(0, 0, 0.002f), new(0, 0.15f, 0.002f)), SceneBuilder.Hex(0x30e030));
            DrawLines(SceneBuilder.Seg(new(0, 0, 0.002f), new(0, 0, 0.15f)), SceneBuilder.Hex(0x3070ff));
        }

        if (s != null)
        {
            foreach (var it in s.Opaque) if (!Hidden(it.Pick) && !(povMode && it.NoPov)) Draw(it);
            foreach (var l in s.Lines) if (!Hidden(l.Owner) && !(povMode && l.NoPov)) { if (l.Width > 1) DrawThick(l.Pts, l.Color, l.Width * _scale, vp, eye, h); else DrawLines(l.Pts, l.Color); }
            // see-through things last, back to front
            foreach (var it in s.Transparent.OrderByDescending(i => Vector3.DistanceSquared(i.Model.Translation, eye)))
            {
                if (Hidden(it.Pick) || (povMode && it.NoPov)) continue;
                if (it.NoDepthWrite) _gl.DepthMask(false);
                Draw(it);
                _gl.DepthMask(true);
            }
        }
        // gizmo on top
        var gz = gizmo ? GizmoItems() : new List<DrawItem>();
        if (gz.Count > 0)
        {
            _gl.Clear((uint)ClearBufferMask.DepthBufferBit);
            foreach (var it in gz) Draw(it);
        }
        _gl.BindVertexArray(0);
    }

    // ================================================================== gizmo
    string _gTarget; Vector3 _gPos; Quaternion _gRot = Quaternion.Identity; bool _gWorld, _gTranslateOnly, _gRotateOnly;
    public string GizmoMode = "translate";       // translate | rotate (Keymap gizmo_move / gizmo_rotate)
    string _gHot;                                // hovered / dragged handle: "tx" "ty" "tz" "rx" "ry" "rz", planes "pxy" "pyz" "pzx"
    bool _gDragging;
    Vector3 _dStartPos, _dAxis, _dPlaneHit; Quaternion _dStartRot; float _dStartAxisT, _dStartAngle;
    bool _dSentStart;

    void SyncGizmo()
    {
        var g = _scene?.Gizmo;
        if (g == null) { if (!_gDragging) _gTarget = null; return; }
        var t = g["target"]?.ToString();
        if (_gDragging && t == _gTarget) return;   // the drag owns the pose
        _gTarget = t;
        var m = SceneBuilder.PoseM(g["p"]);
        Matrix4x4.Decompose(m, out _, out _gRot, out _gPos);
        _gWorld = g["space"]?.ToString() == "world";
        _gTranslateOnly = g["translate_only"] is JsonNode tn && (bool)tn;
        _gRotateOnly = g["rotate_only"] is JsonNode rn && (bool)rn;
    }

    // Arrows and rings together, like the viser gizmo (W / E only pick which wins where they overlap)
    bool Rotating => !_gTranslateOnly;
    const float RingR = 0.62f;
    float GizmoScale => Vector3.Distance(Camera.Eye, _gPos) * 0.12f;
    Quaternion GizmoFrame => _gWorld ? Quaternion.Identity : _gRot;
    Vector3 GAxis(char c) => Vector3.Transform(c == 'x' ? Vector3.UnitX : c == 'y' ? Vector3.UnitY : Vector3.UnitZ, GizmoFrame);

    List<DrawItem> GizmoItems()
    {
        var l = new List<DrawItem>();
        if (_gTarget == null) return l;
        float sz = GizmoScale;
        var at = Matrix4x4.CreateTranslation(_gPos);
        foreach (var c in "xyz")
        {
            uint baseCol = c == 'x' ? 0xff3352u : c == 'y' ? 0x8bdc00u : 0x2c8fffu;
            if (Rotating)
            {
                bool hotR = _gHot == "r" + c;
                var m = Matrix4x4.CreateScale(sz * RingR) * SceneBuilder.AlignZ(GAxis(c)) * at;
                l.Add(new DrawItem { Mesh = _torus, Model = m, Color = SceneBuilder.Hex(hotR ? 0xffe040 : baseCol), Lit = false });
            }
            bool hot = _gHot == "t" + c;
            if (!_gRotateOnly) l.AddRange(SceneBuilder.ArrowItems(at, GAxis(c), sz, SceneBuilder.Hex(hot ? 0xffe040 : baseCol), null, false, sz * 0.02f));
        }
        // plane handles: a small square between each pair of arrows drags on that plane (coloured like the axis it holds still)
        foreach (var pl in _gRotateOnly ? Array.Empty<string>() : Planes)
        {
            bool hot = _gHot == pl;
            l.Add(new DrawItem { Mesh = SceneBuilder.Box, Model = PlaneSquare(pl, sz), Color = SceneBuilder.Hex(hot ? 0xffe040 : PlaneColour(pl), hot ? 0.9f : 0.55f), Lit = false });
        }
        l.Add(new DrawItem { Mesh = SceneBuilder.SmallSphere, Model = Matrix4x4.CreateScale(sz * 0.06f) * at, Color = SceneBuilder.Hex(0xffffff), Lit = false });
        return l;
    }

    static readonly string[] Planes = { "pxy", "pyz", "pzx" };
    const float PlaneOff = 0.32f, PlaneHalf = 0.09f;
    static uint PlaneColour(string pl) => pl == "pyz" ? 0xff3352u : pl == "pzx" ? 0x8bdc00u : 0x2c8fffu;
    Vector3 PlaneCentre(string pl, float sz) => _gPos + (GAxis(pl[1]) + GAxis(pl[2])) * sz * PlaneOff;
    Matrix4x4 PlaneSquare(string pl, float sz)
    {
        Vector3 a = GAxis(pl[1]) * (sz * PlaneHalf * 2), b = GAxis(pl[2]) * (sz * PlaneHalf * 2), n = Vector3.Cross(GAxis(pl[1]), GAxis(pl[2])) * (sz * 0.004f), c = PlaneCentre(pl, sz);
        return new Matrix4x4(a.X, a.Y, a.Z, 0, b.X, b.Y, b.Z, 0, n.X, n.Y, n.Z, 0, c.X, c.Y, c.Z, 1);
    }

    /// <summary>The gizmo handle under a pixel (screen-space distance), or null.</summary>
    string GizmoHit(Point p)
    {
        if (_gTarget == null) return null;
        double w = Bounds.Width, h = Bounds.Height;
        float sz = GizmoScale;
        string best = null; double bestD = 9;
        var mouse = new Vector2((float)p.X, (float)p.Y);
        foreach (var c in "xyz")
        {
            var ax = GAxis(c);
            if (Rotating)
            {
                // sample the ring
                var u = Vector3.Normalize(Math.Abs(ax.Z) < 0.9f ? Vector3.Cross(ax, Vector3.UnitZ) : Vector3.Cross(ax, Vector3.UnitX));
                var v = Vector3.Cross(ax, u);
                Vector2? prev = null;
                for (int i = 0; i <= 48; i++)
                {
                    float a = i * MathF.PI * 2 / 48;
                    var sp = Camera.Project(_gPos + (u * MathF.Cos(a) + v * MathF.Sin(a)) * sz * RingR, w, h);
                    // W / E give their handles a slight edge where arrows and rings cross
                    if (sp is Vector2 s && prev is Vector2 pr) { var d = SegDist(mouse, pr, s) - (GizmoMode == "rotate" ? 2 : 0); if (d < bestD) { bestD = d; best = "r" + c; } }
                    prev = sp;
                }
            }
            if (!_gRotateOnly)
            {
                var a = Camera.Project(_gPos + ax * sz * 0.15f, w, h); var b = Camera.Project(_gPos + ax * sz, w, h);
                if (a is Vector2 sa && b is Vector2 sb) { var d = SegDist(mouse, sa, sb) - (GizmoMode == "translate" ? 2 : 0); if (d < bestD) { bestD = d; best = "t" + c; } }
            }
        }
        // a plane square under the pointer wins
        foreach (var pl in _gRotateOnly ? Array.Empty<string>() : Planes)
        {
            var c = PlaneCentre(pl, sz); Vector3 a = GAxis(pl[1]) * sz * PlaneHalf, b = GAxis(pl[2]) * sz * PlaneHalf;
            var q = new[] { c - a - b, c + a - b, c + a + b, c - a + b }.Select(x => Camera.Project(x, w, h)).ToArray();
            if (q.All(x => x != null) && InQuad(mouse, q.Select(x => x.Value).ToArray())) return pl;
        }
        return best;
    }

    static bool InQuad(Vector2 p, Vector2[] q)
    {
        int sign = 0;
        for (int i = 0; i < 4; i++)
        {
            var a = q[i]; var b = q[(i + 1) % 4];
            float cr = (b.X - a.X) * (p.Y - a.Y) - (b.Y - a.Y) * (p.X - a.X);
            int sg = Math.Sign(cr);
            if (sg == 0) continue;
            if (sign == 0) sign = sg; else if (sg != sign) return false;
        }
        return true;
    }

    static double SegDist(Vector2 p, Vector2 a, Vector2 b)
    {
        var ab = b - a; float t = ab.LengthSquared() < 1e-6f ? 0 : Math.Clamp(Vector2.Dot(p - a, ab) / ab.LengthSquared(), 0, 1);
        return Vector2.Distance(p, a + ab * t);
    }

    /// <summary>Parameter along the line (o0 + t d0) closest to the ray.</summary>
    static float ClosestOnLine(Vector3 o0, Vector3 d0, Vector3 ro, Vector3 rd)
    {
        var w = o0 - ro; float a = Vector3.Dot(d0, d0), b = Vector3.Dot(d0, rd), c = Vector3.Dot(rd, rd), d = Vector3.Dot(d0, w), e = Vector3.Dot(rd, w);
        float den = a * c - b * b;
        return Math.Abs(den) < 1e-9f ? 0 : (b * e - c * d) / den;
    }

    static Vector3? RayPlane(Vector3 ro, Vector3 rd, Vector3 p0, Vector3 n)
    {
        float den = Vector3.Dot(rd, n);
        if (Math.Abs(den) < 1e-6f) return null;
        float t = Vector3.Dot(p0 - ro, n) / den;
        return t < 0 ? null : ro + rd * t;
    }

    float RingAngle(Vector3 hit)
    {
        var u = Vector3.Normalize(Math.Abs(_dAxis.Z) < 0.9f ? Vector3.Cross(_dAxis, Vector3.UnitZ) : Vector3.Cross(_dAxis, Vector3.UnitX));
        var v = Vector3.Cross(_dAxis, u);
        var r = hit - _dStartPos;
        return MathF.Atan2(Vector3.Dot(r, v), Vector3.Dot(r, u));
    }

    // ================================================================== input
    Point _down; Point _last; bool _orbiting, _panning, _moved;
    PointerUpdateKind _button;

    protected override void OnPointerPressed(PointerPressedEventArgs e)
    {
        Focus();
        var pt = e.GetCurrentPoint(this);
        _down = _last = pt.Position; _moved = false;
        _button = pt.Properties.PointerUpdateKind;
        if (_button == PointerUpdateKind.LeftButtonPressed)
        {
            var hit = GizmoHit(pt.Position);
            if (hit != null)
            {
                _gHot = hit; _gDragging = true; _dSentStart = false;
                _dStartPos = _gPos; _dStartRot = _gRot;
                _dAxis = hit[0] == 'p' ? Vector3.Normalize(Vector3.Cross(GAxis(hit[1]), GAxis(hit[2]))) : GAxis(hit[1]);
                var (ro, rd) = Camera.Ray(pt.Position.X, pt.Position.Y, Bounds.Width, Bounds.Height);
                if (hit[0] == 't') _dStartAxisT = ClosestOnLine(_dStartPos, _dAxis, ro, rd);
                else if (hit[0] == 'p') _dPlaneHit = RayPlane(ro, rd, _dStartPos, _dAxis) ?? _dStartPos;
                else { _dPlaneHit = RayPlane(ro, rd, _dStartPos, _dAxis) ?? _dStartPos; _dStartAngle = RingAngle(_dPlaneHit); }
            }
            else _orbiting = true;
        }
        else if (_button is PointerUpdateKind.RightButtonPressed or PointerUpdateKind.MiddleButtonPressed) _panning = true;
        e.Pointer.Capture(this);
        e.Handled = true;
    }

    /// <summary>Drop any drag whose button is no longer down: a release that went elsewhere (a menu or dialog took the
    /// pointer, the window lost focus) used to leave the view orbiting on plain mouse moves.</summary>
    void EndStaleDrag(PointerPointProperties pp)
    {
        bool left = pp.IsLeftButtonPressed, other = pp.IsRightButtonPressed || pp.IsMiddleButtonPressed;
        if ((_orbiting && !left) || (_panning && !other)) { _orbiting = _panning = false; }
        if (_gDragging && !left)
        {
            _gDragging = false;
            if (_dSentStart) { GizmoDragged?.Invoke(_gTarget, _gPos, _gRot, false); GizmoReleased?.Invoke(_gTarget); }
        }
    }

    protected override void OnPointerCaptureLost(PointerCaptureLostEventArgs e)
    {
        base.OnPointerCaptureLost(e);
        _orbiting = _panning = false;
        if (_gDragging) { _gDragging = false; if (_dSentStart) { GizmoDragged?.Invoke(_gTarget, _gPos, _gRot, false); GizmoReleased?.Invoke(_gTarget); } }
    }

    protected override void OnPointerMoved(PointerEventArgs e)
    {
        EndStaleDrag(e.GetCurrentPoint(this).Properties);
        var p = e.GetPosition(this);
        var d = p - _last; _last = p;
        if (Math.Abs(p.X - _down.X) + Math.Abs(p.Y - _down.Y) > 4) _moved = true;
        if (_gDragging)
        {
            var (ro, rd) = Camera.Ray(p.X, p.Y, Bounds.Width, Bounds.Height);
            if (_gHot[0] == 't')
            {
                float t = ClosestOnLine(_dStartPos, _dAxis, ro, rd);
                _gPos = _dStartPos + _dAxis * (t - _dStartAxisT);
            }
            else if (_gHot[0] == 'p')
            {
                if (RayPlane(ro, rd, _dStartPos, _dAxis) is Vector3 ph) _gPos = _dStartPos + (ph - _dPlaneHit);
            }
            else if (RayPlane(ro, rd, _dStartPos, _dAxis) is Vector3 hit)
            {
                float ang = RingAngle(hit) - _dStartAngle;
                _gRot = Quaternion.Normalize(Quaternion.CreateFromAxisAngle(_dAxis, ang) * _dStartRot);
            }
            GizmoDragged?.Invoke(_gTarget, _gPos, _gRot, !_dSentStart);
            _dSentStart = true;
            RequestNextFrameRendering();
        }
        else if (_orbiting) { Camera.Orbit((float)d.X, (float)d.Y); RequestNextFrameRendering(); CameraMoved?.Invoke(); }
        else if (_panning) { Camera.Pan((float)d.X, (float)d.Y, (float)Bounds.Height); RequestNextFrameRendering(); CameraMoved?.Invoke(); }
        else
        {
            var hot = GizmoHit(p);
            if (hot != _gHot) { _gHot = hot; RequestNextFrameRendering(); }
            var target = hot == null ? PickAt(p) : null;
            Hovered?.Invoke(target != null && _scene != null && _scene.Names.TryGetValue(target, out var nm) ? nm : null, p);
        }
    }

    protected override void OnPointerReleased(PointerReleasedEventArgs e)
    {
        var p = e.GetPosition(this);
        bool wasGizmo = _gDragging;
        if (_gDragging)
        {
            _gDragging = false;
            if (_dSentStart) { GizmoDragged?.Invoke(_gTarget, _gPos, _gRot, false); GizmoReleased?.Invoke(_gTarget); }
        }
        bool click = !_moved && !wasGizmo && _button == PointerUpdateKind.LeftButtonPressed;
        _orbiting = _panning = false;
        e.Pointer.Capture(null);
        if (click)
        {
            var mods = e.KeyModifiers;
            string mode = mods.HasFlag(KeyModifiers.Control) || mods.HasFlag(KeyModifiers.Meta) ? "add" : mods.HasFlag(KeyModifiers.Shift) ? "range" : "replace";
            Picked?.Invoke(PickAt(p) ?? "", mode);
        }
        RequestNextFrameRendering();
    }

    protected override void OnPointerExited(PointerEventArgs e) => Hovered?.Invoke(null, null);

    protected override void OnPointerWheelChanged(PointerWheelEventArgs e)
    {
        Camera.Zoom((float)e.Delta.Y);
        RequestNextFrameRendering(); CameraMoved?.Invoke();
        e.Handled = true;
    }

    /// <summary>The nearest pickable thing under a pixel.</summary>
    public string PickAt(Point p)
    {
        var s = _scene; if (s == null) return null;
        var (ro, rd) = Camera.Ray(p.X, p.Y, Bounds.Width, Bounds.Height);
        string best = null; float bestD = float.MaxValue;
        foreach (var it in s.Opaque.Concat(s.Transparent))
        {
            if (it.Pick == null) continue;
            if (!Matrix4x4.Invert(it.Model, out var inv)) continue;
            var lo = Vector3.Transform(ro, inv); var ld = Vector3.TransformNormal(rd, inv);
            if (it.Mesh.Raycast(lo, ld) is float t)
            {
                var hit = Vector3.Transform(lo + ld * t, it.Model);
                float dist = Vector3.Distance(hit, ro);
                // small handles win over the robot body behind them
                if (it.Pick is "bot" or "real") dist += 0.02f;
                if (dist < bestD) { bestD = dist; best = it.Pick; }
            }
        }
        return best;
    }
}
