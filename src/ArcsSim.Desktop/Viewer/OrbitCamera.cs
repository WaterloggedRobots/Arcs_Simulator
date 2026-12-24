using System.Numerics;

namespace ArcsSim.Desktop.Viewer;

/// <summary>Z-up orbit camera (OrbitControls in the web view): yaw / pitch about a look-at point.</summary>
public sealed class OrbitCamera
{
    public static readonly Vector3 DefaultLook = new(0.35f, 0, 0.30f);
    public const float DefaultDist = 1.85f;
    public Vector3 Target = DefaultLook;
    public float Distance = DefaultDist;
    public float Yaw, Pitch;            // degrees: yaw = atan2(dy, dx) of eye - target, pitch above the xy plane
    public float FovDeg = 50;
    public float Aspect = 1.6f;

    // goal for the eased preset moves
    Vector3 _gTarget; float _gDist, _gYaw, _gPitch; bool _easing;

    public static readonly Dictionary<string, Vector3> Views = new()
    {
        ["front"] = new(1, 0, 0.12f), ["back"] = new(-1, 0, 0.12f), ["right"] = new(0, 1, 0.12f), ["left"] = new(0, -1, 0.12f),
        ["top"] = new(0.08f, 0, 1), ["bottom"] = new(0.08f, 0, -1), ["iso"] = new(0.85f, -0.75f, 0.55f),
    };

    public OrbitCamera() { SetView("front", false); }

    /// <summary>The eye is under the floor plane: the viewport then leaves the floor and grid out. Only updated when
    /// the camera moves (orbit / pan / zoom / view cube), not every frame.</summary>
    public bool BelowFloor { get; private set; }
    void Moved() => BelowFloor = Eye.Z < 0;

    /// <summary>Stand where another camera stands, further back in a picture too narrow for what it sees.</summary>
    public void Copy(OrbitCamera o)
    {
        _easing = false;
        (Target, Distance, Yaw, Pitch, FovDeg) = (o.Target, o.Distance * Math.Max(1, 1.25f / Math.Max(0.2f, Aspect)), o.Yaw, o.Pitch, o.FovDeg);
        Moved();
    }

    public Vector3 Eye
    {
        get
        {
            float y = Yaw * MathF.PI / 180, p = Pitch * MathF.PI / 180;
            return Target + Distance * new Vector3(MathF.Cos(p) * MathF.Cos(y), MathF.Cos(p) * MathF.Sin(y), MathF.Sin(p));
        }
    }

    public void SetView(string name, bool ease = true) => SetDirection(Views.TryGetValue(name ?? "", out var v) ? v : Views["front"], ease, name == "bottom");

    /// <summary>Look at the default point from a direction (view cube faces and corners).</summary>
    public void SetDirection(Vector3 dir, bool ease = true, bool bottom = false)
    {
        dir = Vector3.Normalize(dir);
        float yaw = MathF.Atan2(dir.Y, dir.X) * 180 / MathF.PI;
        float pitch = MathF.Asin(Math.Clamp(dir.Z, -1, 1)) * 180 / MathF.PI;
        if (bottom) pitch = Math.Max(pitch, -89);
        _gTarget = DefaultLook; _gDist = DefaultDist; _gYaw = yaw; _gPitch = Math.Clamp(pitch, -89.5f, 89.5f);
        if (!ease) { Target = _gTarget; Distance = _gDist; Yaw = _gYaw; Pitch = _gPitch; _easing = false; Moved(); }
        else
        {
            // turn the short way round
            while (_gYaw - Yaw > 180) _gYaw -= 360;
            while (_gYaw - Yaw < -180) _gYaw += 360;
            _easing = true;
        }
    }

    /// <summary>Advance an eased preset move; true while it still moves.</summary>
    public bool Step(float dt)
    {
        if (!_easing) return false;
        float k = 1 - MathF.Exp(-dt * 12);
        Target = Vector3.Lerp(Target, _gTarget, k); Distance += (_gDist - Distance) * k;
        Yaw += (_gYaw - Yaw) * k; Pitch += (_gPitch - Pitch) * k;
        if (Math.Abs(_gYaw - Yaw) < 0.05f && Math.Abs(_gPitch - Pitch) < 0.05f && Vector3.Distance(Target, _gTarget) < 1e-4f && Math.Abs(Distance - _gDist) < 1e-4f)
        { Target = _gTarget; Distance = _gDist; Yaw = _gYaw; Pitch = _gPitch; _easing = false; }
        Moved();
        return true;
    }

    public void StopEasing() => _easing = false;

    public void Orbit(float dxPx, float dyPx)
    {
        _easing = false;
        Yaw -= dxPx * 0.35f;
        Pitch = Math.Clamp(Pitch + dyPx * 0.35f, -89.5f, 89.5f);
        Yaw = (Yaw + 540) % 360 - 180;
        Moved();
    }

    public void Pan(float dxPx, float dyPx, float viewHeightPx)
    {
        _easing = false;
        Basis(out var right, out var up, out _);
        float scale = 2 * Distance * MathF.Tan(FovDeg * MathF.PI / 360) / Math.Max(1, viewHeightPx);
        Target += (-right * dxPx + up * dyPx) * scale;
        Moved();
    }

    public void Zoom(float wheel)
    {
        _easing = false;
        Distance = Math.Clamp(Distance * MathF.Pow(0.9f, wheel), 0.05f, 30f);
        Moved();
    }

    public void Basis(out Vector3 right, out Vector3 up, out Vector3 fwd)
    {
        fwd = Vector3.Normalize(Target - Eye);
        right = Vector3.Cross(fwd, Vector3.UnitZ);
        if (right.LengthSquared() < 1e-8f) right = Vector3.UnitY; else right = Vector3.Normalize(right);
        up = Vector3.Cross(right, fwd);
    }

    public Matrix4x4 View()
    {
        Basis(out _, out var up, out _);
        return Matrix4x4.CreateLookAt(Eye, Target, up);
    }

    public Matrix4x4 Proj() => Matrix4x4.CreatePerspectiveFieldOfView(FovDeg * MathF.PI / 180, Math.Max(0.1f, Aspect), 0.01f, 100f);

    /// <summary>World ray through a pixel (x, y from the top-left, size w x h).</summary>
    public (Vector3 o, Vector3 d) Ray(double x, double y, double w, double h)
    {
        var vp = View() * Proj();
        Matrix4x4.Invert(vp, out var inv);
        float nx = (float)(x / w * 2 - 1), ny = (float)(1 - y / h * 2);
        var a = Vector4.Transform(new Vector4(nx, ny, 0, 1), inv); var b = Vector4.Transform(new Vector4(nx, ny, 1, 1), inv);
        var pa = new Vector3(a.X, a.Y, a.Z) / a.W; var pb = new Vector3(b.X, b.Y, b.Z) / b.W;
        return (pa, Vector3.Normalize(pb - pa));
    }

    /// <summary>Screen pixel of a world point (null behind the camera).</summary>
    public Vector2? Project(Vector3 p, double w, double h)
    {
        var c = Vector4.Transform(new Vector4(p, 1), View() * Proj());
        if (c.W <= 1e-6f) return null;
        return new Vector2((float)((c.X / c.W + 1) / 2 * w), (float)((1 - c.Y / c.W) / 2 * h));
    }
}
