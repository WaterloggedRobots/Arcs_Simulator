using System.Text.Json.Nodes;
using ArcsSim.MathUtil;

namespace ArcsSim.Runtime;

/// <summary>Animate component (port of animate.py): keyframed transforms of scene objects along Bézier spans with
/// handles, sample frames timed at constant speed at Bake (speed / acceleration checked against the object's limits),
/// one timeline row per animated object. Data stays on the object as obj["anim"]:
/// {added, max_speed, max_acc, keys: [{id, t, pos, wxyz, scale, out, in}] (parent frame), spans: [{a, b, curve, samples: [{u, t}], baked}]}.</summary>
public sealed partial class Sim
{
    public const string AnimTrackPrefix = "anim_";
    const double AnimSpacing = 0.02, AnimMinDt = 0.04, AnimRotDt = 0.1, AnimKeyGap = 0.02;
    const int AnimMaxSamples = 200, AnimLutN = 64;
    public const double AnimDefSpeed = 1.0, AnimDefAcc = 2.0;
    /// <summary>The Animate key or handle picked in the 3D view / timeline: (object id, key id, "key" | "ctrl", "out" | "in").</summary>
    public (string oid, string kid, string kind, string which)? AnimSel;
    readonly HashSet<string> _animDirty = new();

    static JsonObject AnimOf(JsonObject o) => o?["anim"] is JsonObject a && Truthy(a["added"]) ? a : null;
    public IEnumerable<JsonObject> AnimatedObjects() => Objects.Where(o => AnimOf(o) != null);
    static List<JsonObject> AKeys(JsonObject anim) => (anim["keys"] as JsonArray ?? new JsonArray()).OfType<JsonObject>().ToList();
    static List<JsonObject> ASpans(JsonObject anim) => (anim["spans"] as JsonArray ?? new JsonArray()).OfType<JsonObject>().ToList();
    static void SetKeys(JsonObject anim, IEnumerable<JsonObject> keys) => anim["keys"] = new JsonArray(keys.OrderBy(k => KT(k)).Select(k => (JsonNode)(k.Parent == null ? k : (JsonObject)k.DeepClone())).ToArray());
    static double KT(JsonNode k) => Num(k?["t"]) ?? 0;
    static string KId(JsonNode k) => k?["id"]?.ToString();
    static string NewKeyId() => "k" + Guid.NewGuid().ToString("N")[..8];

    static (Vec3 p0, Vec3 p1, Vec3 p2, Vec3 p3) CtrlPts(JsonObject a, JsonObject b)
    {
        Vec3 p0 = V(a["pos"]), p3 = V(b["pos"]);
        var p1 = a["out"] is JsonArray ? V(a["out"]) : p0 + (p3 - p0) / 3.0;
        var p2 = b["in"] is JsonArray ? V(b["in"]) : p3 - (p3 - p0) / 3.0;
        return (p0, p1, p2, p3);
    }

    static string CurveSig(JsonObject a, JsonObject b)
    {
        var (p0, p1, p2, p3) = CtrlPts(a, b);
        return string.Join(",", new[] { p0, p1, p2, p3 }.SelectMany(p => new[] { p.X, p.Y, p.Z }).Select(v => Math.Round(v, 6).ToString("R")));
    }

    static (double[] s, double[] cum) Lut(JsonObject a, JsonObject b)
    {
        var (p0, p1, p2, p3) = CtrlPts(a, b);
        var s = new double[AnimLutN + 1]; var cum = new double[AnimLutN + 1]; Vec3 prev = p0;
        for (int i = 0; i <= AnimLutN; i++)
        {
            s[i] = i / (double)AnimLutN; var p = Bez(p0, p1, p2, p3, s[i]);
            if (i > 0) cum[i] = cum[i - 1] + (p - prev).Length;
            prev = p;
        }
        return (s, cum);
    }

    static Vec3 ArcPoint(JsonObject a, JsonObject b, double u)
    {
        var (s, cum) = Lut(a, b); double L = cum[^1];
        if (L < 1e-9) return V(a["pos"]);
        var (p0, p1, p2, p3) = CtrlPts(a, b);
        return Bez(p0, p1, p2, p3, Interp(Math.Clamp(u, 0, 1) * L, cum, s));
    }

    static double SpanLen(JsonObject a, JsonObject b) => Lut(a, b).cum[^1];

    static JsonArray NewAnimSamples(JsonObject a, JsonObject b)
    {
        double t0 = KT(a), t1 = KT(b), dt = Math.Max(0, t1 - t0), L = SpanLen(a, b);
        int n = L > 1e-4 ? (int)Math.Round(L / AnimSpacing) - 1 : (int)(dt / AnimRotDt) - 1;
        n = Math.Max(0, Math.Min(n, Math.Min(AnimMaxSamples, (int)(dt / AnimMinDt) - 1)));
        return new JsonArray(Enumerable.Range(0, n).Select(k => (JsonNode)new JsonObject { ["u"] = (k + 1.0) / (n + 1), ["t"] = t0 + (k + 1.0) / (n + 1) * dt }).ToArray());
    }

    /// <summary>One span per neighbouring key pair; a span with the same keys and curve keeps its frames (stretched to new key times).</summary>
    void ResyncSpans(JsonObject anim, Dictionary<string, double> oldTimes = null)
    {
        var keys = AKeys(anim).OrderBy(KT).ToList();
        SetKeys(anim, keys); keys = AKeys(anim);
        var byPair = ASpans(anim).GroupBy(s => (s["a"]?.ToString(), s["b"]?.ToString())).ToDictionary(g => g.Key, g => g.First());
        var spans = new JsonArray();
        for (int i = 0; i + 1 < keys.Count; i++)
        {
            var a = keys[i]; var b = keys[i + 1]; var sig = CurveSig(a, b);
            if (byPair.TryGetValue((KId(a), KId(b)), out var old) && old["curve"]?.ToString() == sig)
            {
                double t0o = oldTimes?.GetValueOrDefault(KId(a), KT(a)) ?? KT(a), t1o = oldTimes?.GetValueOrDefault(KId(b), KT(b)) ?? KT(b);
                var sm = (old["samples"] as JsonArray ?? new JsonArray()).OfType<JsonObject>().Select(m => (JsonObject)m.DeepClone()).ToList();
                if ((Math.Abs(t0o - KT(a)) > 1e-9 || Math.Abs(t1o - KT(b)) > 1e-9) && old["profile"]?.ToString() != "manual")   // Manual frames keep their times
                    foreach (var m in sm)
                    {
                        double t = Num(m["t"]) ?? 0;
                        m["t"] = Math.Abs(t1o - t0o) < 1e-9 ? KT(a) : KT(a) + Math.Clamp((t - t0o) / (t1o - t0o), 0, 1) * (KT(b) - KT(a));
                    }
                var ns = (JsonObject)old.DeepClone();
                ns["samples"] = new JsonArray(sm.OrderBy(m => Num(m["u"]) ?? 0).Select(m => (JsonNode)m).ToArray());
                spans.Add(ns);
            }
            else
            {
                // a new span takes the profile of the one it replaces from the same first key
                var prev = byPair.FirstOrDefault(kv => kv.Key.Item1 == KId(a)).Value;
                spans.Add(new JsonObject
                {
                    ["a"] = KId(a), ["b"] = KId(b), ["curve"] = sig, ["samples"] = new JsonArray(), ["baked"] = false,
                    ["profile"] = prev?["profile"]?.DeepClone(), ["accel"] = prev?["accel"]?.DeepClone(),
                });
            }
        }
        anim["spans"] = spans;
        AnimRetime(anim);
    }

    static void PlaceCtrls(JsonObject anim, int i)
    {
        var keys = AKeys(anim);
        if (i < 0 || i >= keys.Count - 1) return;
        var a = keys[i]; var b = keys[i + 1]; Vec3 p0 = V(a["pos"]), p3 = V(b["pos"]);
        if (a["out"] is not JsonArray) a["out"] = (p0 + (p3 - p0) / 3.0).ToJson();
        if (b["in"] is not JsonArray) b["in"] = (p3 - (p3 - p0) / 3.0).ToJson();
    }

    static void UnfoldCtrls(JsonObject anim, int i)
    {
        var keys = AKeys(anim);
        foreach (var j in new[] { i - 1, i })
        {
            if (j < 0 || j >= keys.Count - 1) continue;
            var a = keys[j]; var b = keys[j + 1]; Vec3 pa = V(a["pos"]), pb = V(b["pos"]);
            if ((pb - pa).Length < 1e-6) continue;
            bool on = a["out"] is not JsonArray || (V(a["out"]) - pa).Length < 1e-6, inn = b["in"] is not JsonArray || (V(b["in"]) - pb).Length < 1e-6;
            if (on && inn) { a["out"] = null; b["in"] = null; PlaceCtrls(anim, j); }
        }
    }

    /// <summary>Bake: every unbaked span of every animated object gets its sample frames (animate.bake_all).</summary>
    public int BakeAnims()
    {
        int n = 0;
        foreach (var o in AnimatedObjects().ToList())
        {
            var anim = AnimOf(o); var keys = AKeys(anim); var spans = ASpans(anim);
            for (int i = 0; i < spans.Count && i + 1 < keys.Count; i++)
            {
                if (Truthy(spans[i]["baked"])) continue;
                spans[i]["samples"] = NewAnimSamples(keys[i], keys[i + 1]); spans[i]["baked"] = true; n++;
            }
            AnimRetime(anim);
            _animDirty.Add(o["id"]?.ToString());
        }
        return n;
    }

    /// <summary>The last key of the animations with 2 keys or more (Simulate plays to it), or null.</summary>
    public double? AnimTEnd()
    {
        var ends = AnimatedObjects().Select(o => AKeys(AnimOf(o))).Where(k => k.Count >= 2).Select(k => KT(k[^1])).ToList();
        return ends.Count > 0 ? ends.Max() : null;
    }

    public bool AnimTracksBaked => AnimatedObjects().All(o => ASpans(AnimOf(o)).All(s => Truthy(s["baked"])));

    /// <summary>(pos, wxyz, scale) in the parent frame at timeline time t (animate.local_pose_at).</summary>
    (Vec3 p, Quat q, Vec3 sc)? AnimLocalPoseAt(JsonObject o, double t)
    {
        var anim = AnimOf(o); if (anim == null) return null;
        var keys = AKeys(anim); if (keys.Count == 0) return null;
        (Vec3, Quat, Vec3) At(JsonObject k) => (V(k["pos"]), Q(k["wxyz"]), V(k["scale"], new Vec3(1, 1, 1)));
        if (t <= KT(keys[0]) || keys.Count == 1) return At(keys[0]);
        if (t >= KT(keys[^1])) return At(keys[^1]);
        int i = Enumerable.Range(0, keys.Count - 1).FirstOrDefault(j => KT(keys[j]) - 1e-9 <= t && t <= KT(keys[j + 1]) + 1e-9, -1);
        if (i < 0) return At(keys[^1]);
        var a = keys[i]; var b = keys[i + 1];
        var spans = ASpans(anim);
        var sm = i < spans.Count ? (spans[i]["samples"] as JsonArray ?? new JsonArray()).OfType<JsonObject>().ToList() : new List<JsonObject>();
        var ts = new List<double> { KT(a) }; ts.AddRange(sm.Select(m => Num(m["t"]) ?? 0)); ts.Add(KT(b));
        var us = new List<double> { 0 }; us.AddRange(sm.Select(m => Num(m["u"]) ?? 0)); us.Add(1);
        double u = ts[^1] - ts[0] < 1e-9 ? 1 : Interp(t, ts, us);
        return (ArcPoint(a, b, u), Quat.Slerp(Q(a["wxyz"]), Q(b["wxyz"]), u), Vec3.Lerp(V(a["scale"], new Vec3(1, 1, 1)), V(b["scale"], new Vec3(1, 1, 1)), u));
    }

    Pose AnimParent(JsonObject o) => ParentWorld(o["parent_id"]?.ToString()) ?? Pose.Identity;

    /// <summary>World position of the animated object called name at timeline time t (Look At at bake: animate.pos_at_name).</summary>
    public Vec3? AnimPosAtName(string name, double t)
    {
        if (_animAsIs) return null;
        var key = (name ?? "").Trim();
        foreach (var o in AnimatedObjects())
        {
            if (!(o["id"]?.ToString() == key || string.Equals((o["name"]?.ToString() ?? "").Trim(), key, StringComparison.OrdinalIgnoreCase))) continue;
            if (AnimLocalPoseAt(o, t) is not (Vec3 p, _, _)) return null;
            var par = AnimParent(o);
            return par.P + par.Q.Rotate(p);
        }
        return null;
    }

    void ApplyAnimPose(JsonObject o, double t)
    {
        if (AnimLocalPoseAt(o, t) is not (Vec3 p, Quat q, Vec3 sc)) return;
        o["local_pos"] = p.ToJson(); o["local_wxyz"] = q.ToJson();
        SetWorldFromLocal(o);
        if ((V(o["scale"], new Vec3(1, 1, 1)) - sc).Length > 1e-6) o["scale"] = sc.ToJson();
        Propagate(o["id"].ToString());
    }

    double _animT = double.NaN;
    /// <summary>Viewer loop: animated objects take their pose at timeline time t when it changed, or after an edit.</summary>
    void TickAnims()
    {
        double t = _run.Active ? Playhead : PlayheadNow() ?? Playhead;   // a block program doesn't play the timeline
        bool moved = double.IsNaN(_animT) || Math.Abs(t - _animT) > 1e-6;
        _animT = t;
        if (!moved && _animDirty.Count == 0) return;
        bool any = false;
        foreach (var o in AnimatedObjects().ToList())
        {
            if (AnimOf(o)["spans"] is not JsonArray) ResyncSpans(AnimOf(o));   // a record from before spans
            if (moved || _animDirty.Contains(o["id"]?.ToString())) { ApplyAnimPose(o, t); any = true; }
        }
        _animDirty.Clear();
        if (any) Version++;
    }

    /// <summary>Timeline data of one animated object (animate.track_rows): keys, frames (speed, acceleration) and hops.</summary>
    public JsonObject AnimRows(JsonObject o)
    {
        var anim = AnimOf(o); if (anim == null) return null;
        var keys = AKeys(anim); var spans = ASpans(anim);
        double vmax = Num(anim["max_speed"]) ?? AnimDefSpeed, amax = Num(anim["max_acc"]) ?? AnimDefAcc;
        var nodes = new List<(double t, double s, Quat q, string kind, int a, int b)>();
        double sAcc = 0;
        for (int i = 0; i < keys.Count; i++)
        {
            if (i == 0) nodes.Add((KT(keys[0]), 0, Q(keys[0]["wxyz"]), "key", 0, 0));
            if (i + 1 >= keys.Count) break;
            var k = keys[i]; var b = keys[i + 1]; double L = SpanLen(k, b);
            var sm = i < spans.Count ? (spans[i]["samples"] as JsonArray ?? new JsonArray()).OfType<JsonObject>().ToList() : new();
            for (int j = 0; j < sm.Count; j++)
            {
                double u = Num(sm[j]["u"]) ?? 0;
                nodes.Add((Num(sm[j]["t"]) ?? 0, sAcc + u * L, Quat.Slerp(Q(k["wxyz"]), Q(b["wxyz"]), u), "sample", i, j));
            }
            sAcc += L;
            nodes.Add((KT(b), sAcc, Q(b["wxyz"]), "key", i + 1, 0));
        }
        var spanT = Enumerable.Range(0, Math.Min(spans.Count, Math.Max(0, keys.Count - 1))).Select(i => (a: KT(keys[i]), b: KT(keys[i + 1]), bk: Truthy(spans[i]["baked"]))).ToList();
        var hops = new JsonArray(); var hv = new List<double>();
        for (int j = 1; j < nodes.Count; j++)
        {
            var (ta, sa, qa, _, _, _) = nodes[j - 1]; var (tb, sb, qb, _, _, _) = nodes[j];
            double dt = tb - ta, v = dt > 1e-9 ? (sb - sa) / dt : 0, w = dt > 1e-9 ? qa.AngleTo(qb) / MathX.Deg / dt : 0;
            double mid = 0.5 * (ta + tb);
            string st = spanT.Any(x => x.a - 1e-9 <= mid && mid <= x.b + 1e-9 && !x.bk) ? "unbaked" : v > vmax * 1.0001 ? "too_fast" : "ok";
            hops.Add(new JsonObject { ["t0"] = ta, ["t1"] = tb, ["v"] = v, ["w"] = w, ["status"] = st });
            hv.Add(v);
        }
        var acc = new double[nodes.Count];
        for (int j = 1; j < nodes.Count - 1; j++)
        {
            double dt = 0.5 * ((nodes[j].t - nodes[j - 1].t) + (nodes[j + 1].t - nodes[j].t));
            acc[j] = dt > 1e-9 ? (hv[j] - hv[j - 1]) / dt : 0;
        }
        var ko = new JsonArray(); var so = new JsonArray();
        for (int j = 0; j < nodes.Count; j++)
        {
            double vin = j > 0 ? hv[j - 1] : 0, vout = j < hv.Count ? hv[j] : 0;
            bool over = Math.Max(vin, vout) > vmax * 1.0001 || Math.Abs(acc[j]) > amax * 1.0001;
            var rec = new JsonObject
            {
                ["t"] = nodes[j].t, ["v"] = 0 < j && j < nodes.Count - 1 ? 0.5 * (vin + vout) : j == 0 ? vout : vin, ["a"] = acc[j], ["status"] = over ? "too_fast" : "ok",
            };
            if (nodes[j].kind == "key")
            {
                rec["index"] = nodes[j].a;
                if (spanT.Any(x => !x.bk && (Math.Abs(x.a - nodes[j].t) < 1e-9 || Math.Abs(x.b - nodes[j].t) < 1e-9))) rec["status"] = "unbaked";
                ko.Add(rec);
            }
            else { rec["seg"] = nodes[j].a; rec["k"] = nodes[j].b; so.Add(rec); }
        }
        if (keys.Count == 1) ko = new JsonArray(new JsonObject { ["t"] = KT(keys[0]), ["index"] = 0, ["v"] = 0.0, ["a"] = 0.0, ["status"] = "ok" });
        int? sel = AnimSel is var (soid, skid, _, _) && soid == o["id"]?.ToString() ? keys.FindIndex(k => KId(k) == skid) is int si && si >= 0 ? si : null : null;
        return new JsonObject
        {
            ["keys"] = ko, ["samples"] = so, ["hops"] = hops, ["sel"] = sel, ["spans"] = AnimSpanShapes(anim), ["baked"] = spans.All(s => Truthy(s["baked"])),
            ["max_speed"] = vmax, ["max_acc"] = amax,
        };
    }

    /// <summary>Timeline rows of every animated object (animate.sync_tracks / display_track): {id: anim_oid, name, oid, anim: rows}.</summary>
    public JsonArray AnimTracks() => new(AnimatedObjects().Select(o => (JsonNode)new JsonObject
    {
        ["id"] = AnimTrackPrefix + o["id"], ["oid"] = o["id"]?.ToString(), ["name"] = o["name"]?.ToString() ?? o["id"]?.ToString(), ["kind"] = "anim", ["anim"] = AnimRows(o),
    }).ToArray());

    public JsonObject AnimStatus(JsonObject o)
    {
        var anim = AnimOf(o);
        if (anim == null) return new JsonObject { ["added"] = false };
        var keys = AKeys(anim);
        JsonObject sel = null;
        if (AnimSel is var (soid, skid, kind, which) && soid == o["id"]?.ToString() && keys.FindIndex(k => KId(k) == skid) is int i && i >= 0)
            sel = new JsonObject { ["index"] = i, ["kind"] = kind, ["which"] = which, ["t"] = KT(keys[i]), ["pos"] = keys[i]["pos"]?.DeepClone(), ["wxyz"] = keys[i]["wxyz"]?.DeepClone(), ["scale"] = keys[i]["scale"]?.DeepClone() };
        return new JsonObject
        {
            ["added"] = true, ["count"] = keys.Count, ["t0"] = keys.Count > 0 ? KT(keys[0]) : null, ["t1"] = keys.Count > 0 ? KT(keys[^1]) : null,
            ["max_speed"] = Num(anim["max_speed"]) ?? AnimDefSpeed, ["max_acc"] = Num(anim["max_acc"]) ?? AnimDefAcc, ["sel"] = sel,
            ["parented"] = o["parent_id"] != null, ["keys"] = anim["keys"]?.DeepClone(),
        };
    }

    // ------------------------------------------------------------ edits (/api/anim)
    static JsonObject AErr(string e) => new() { ["ok"] = false, ["error"] = e };

    /// <summary>/api/anim: add / remove, insert / delete / move / edit keys, move_sample, select, limits, copy / cut / paste, move_ctrl.</summary>
    public JsonObject AnimAct(string oid, JsonObject b)
    {
        var o = FindObject(oid?.Split('#')[0]);
        var act = b["action"]?.ToString() ?? "";
        if (EditsLocked && act != "select") return AErr("edits are locked while the robot runs");
        if (act == "paste") return Done(AnimPaste(o, Num(b["t"]) ?? PlayheadNow() ?? Playhead), o);
        if (o == null) return AErr("no object");
        var anim = AnimOf(o);
        if (act == "add")
        {
            if (!AnimKinds.Contains(o["kind"]?.ToString())) return AErr("Animate is for 3D objects");
            if (anim != null) return Done(null, o);
            PushHistory();
            o["anim"] = new JsonObject { ["added"] = true, ["max_speed"] = AnimDefSpeed, ["max_acc"] = AnimDefAcc, ["keys"] = new JsonArray(), ["spans"] = new JsonArray() };
            return Done(null, o);
        }
        if (anim == null) return AErr("no Animate component");
        string err = null;
        switch (act)
        {
            case "remove": PushHistory(); o["anim"] = null; if (AnimSel?.oid == oid) AnimSel = null; break;
            case "insert_key": err = AnimInsertKey(o, anim, Num(b["t"]) ?? PlayheadNow() ?? Playhead); break;
            case "delete_keys":
                err = AnimDeleteKeys(o, anim, (b["indices"] as JsonArray)?.Select(n => (int)(Num(n) ?? -1)), (b["ts"] as JsonArray)?.Select(n => Num(n) ?? -1)); break;
            case "move_keys":
                err = AnimMoveKeys(o, anim, (b["moves"] as JsonArray ?? new()).OfType<JsonObject>().Select(m => ((int?)Num(m["index"]), Num(m["t0"]), Num(m["t"]))).ToList(), true); break;
            case "span_profile": err = AnimSetProfile(anim, (int)(Num(b["seg"]) ?? -1), b["profile"]?.ToString(), null, null); break;
            case "span_speed": err = AnimSetProfile(anim, (int)(Num(b["seg"]) ?? -1), "speed", Num(b["a"]), Num(b["d"])); break;
            case "move_sample": err = AnimMoveSample(o, anim, (int)(Num(b["seg"]) ?? -1), (int)(Num(b["k"]) ?? -1), Num(b["t"]) ?? 0); break;
            case "edit_key": err = AnimEditKey(o, anim, (int)(Num(b["index"]) ?? -1), Num(b["t"]), b["pos"] as JsonArray, b["wxyz"] as JsonArray, b["scale"] as JsonArray); break;
            case "select":
            {
                var keys = AKeys(anim); int i = (int)(Num(b["index"]) ?? -1);
                AnimSel = i >= 0 && i < keys.Count ? (o["id"].ToString(), KId(keys[i]), b["which"] != null ? "ctrl" : "key", b["which"]?.ToString()) : null;
                Version++; break;
            }
            case "limits":
                PushHistory();
                if (Num(b["max_speed"]) is double ms) anim["max_speed"] = Math.Max(1e-3, ms);
                if (Num(b["max_acc"]) is double ma) anim["max_acc"] = Math.Max(1e-3, ma);
                break;
            case "copy": case "cut": err = AnimCopy(o, anim, (b["indices"] as JsonArray ?? new()).Select(n => (int)(Num(n) ?? -1)).ToList(), act == "cut"); break;
            case "move_ctrl": err = AnimMoveCtrl(o, anim, (int)(Num(b["index"]) ?? -1), b["which"]?.ToString(), Arr(b["pos"]), b["world"] != null && Truthy(b["world"])); break;
            default: return AErr("unknown action");
        }
        return Done(err, o);
    }

    JsonObject Done(string err, JsonObject o)
    {
        if (o != null) _animDirty.Add(o["id"]?.ToString());
        Version++;
        return new JsonObject { ["ok"] = err == null, ["error"] = err ?? "", ["anim"] = o == null ? null : AnimStatus(o), ["tracks"] = AnimTracks() };
    }

    string AnimInsertKey(JsonObject o, JsonObject anim, double t)
    {
        t = Math.Round(Math.Max(0, SnapT(t)), 4);
        PushHistory();
        var lp = V(o["local_pos"] ?? o["pos"]); var lq = Q(o["local_wxyz"] ?? o["wxyz"]); var sc = V(o["scale"], new Vec3(1, 1, 1));
        var keys = AKeys(anim);
        var hit = keys.FirstOrDefault(k => Math.Abs(KT(k) - t) < 0.005);
        string kid;
        if (hit != null)
        {
            var delta = lp - V(hit["pos"]);
            hit["pos"] = lp.ToJson(); hit["wxyz"] = lq.ToJson(); hit["scale"] = sc.ToJson();
            foreach (var w in new[] { "out", "in" }) if (hit[w] is JsonArray) hit[w] = (V(hit[w]) + delta).ToJson();
            kid = KId(hit);
        }
        else
        {
            kid = NewKeyId();
            keys.Add(new JsonObject { ["id"] = kid, ["t"] = t, ["pos"] = lp.ToJson(), ["wxyz"] = lq.ToJson(), ["scale"] = sc.ToJson(), ["out"] = null, ["in"] = null });
            SetKeys(anim, keys.Select(k => (JsonObject)k.DeepClone()));
            keys = AKeys(anim);
            int i = keys.FindIndex(k => KId(k) == kid);
            if (i > 0) keys[i - 1]["out"] = null;
            if (i + 1 < keys.Count) keys[i + 1]["in"] = null;
            PlaceCtrls(anim, i - 1); PlaceCtrls(anim, i);
        }
        UnfoldCtrls(anim, AKeys(anim).FindIndex(k => KId(k) == kid));
        ResyncSpans(anim);
        if (AnimSel?.oid == o["id"]?.ToString()) AnimSel = null;
        return null;
    }

    string AnimDeleteKeys(JsonObject o, JsonObject anim, IEnumerable<int> idx, IEnumerable<double> ts)
    {
        var keys = AKeys(anim); var drop = new HashSet<string>();
        foreach (var i in idx ?? Array.Empty<int>()) if (i >= 0 && i < keys.Count) drop.Add(KId(keys[i]));
        foreach (var t in ts ?? Array.Empty<double>()) foreach (var k in keys) if (Math.Abs(KT(k) - t) < 1e-4) drop.Add(KId(k));
        if (drop.Count == 0) return "no such key";
        PushHistory();
        SetKeys(anim, keys.Where(k => !drop.Contains(KId(k))).Select(k => (JsonObject)k.DeepClone()));
        keys = AKeys(anim); var spans = ASpans(anim);
        for (int i = 0; i + 1 < keys.Count; i++)
            if (!spans.Any(s => s["a"]?.ToString() == KId(keys[i]) && s["b"]?.ToString() == KId(keys[i + 1]))) { keys[i]["out"] = null; keys[i + 1]["in"] = null; PlaceCtrls(anim, i); }
        if (keys.Count > 0) { keys[0]["in"] = null; keys[^1]["out"] = null; }
        ResyncSpans(anim);
        if (AnimSel is var (_, kid, _, _) && drop.Contains(kid)) AnimSel = null;
        return null;
    }

    string AnimMoveKeys(JsonObject o, JsonObject anim, List<(int? index, double? t0, double? t)> moves, bool history)
    {
        var keys = AKeys(anim); var todo = new List<(JsonObject k, double t)>();
        foreach (var (index, t0, t) in moves)
        {
            JsonObject k = index is int i && i >= 0 && i < keys.Count ? keys[i] : t0 is double tt ? keys.FirstOrDefault(x => Math.Abs(KT(x) - tt) < 1e-4) : null;
            if (k != null && t is double nt) todo.Add((k, Math.Round(Math.Max(0, nt), 4)));
        }
        if (todo.Count == 0) return "no such key";
        var moving = todo.Select(x => x.k).ToHashSet();
        foreach (var (_, t) in todo) foreach (var other in keys) if (!moving.Contains(other) && Math.Abs(KT(other) - t) < AnimKeyGap - 1e-6) return $"keys must be {AnimKeyGap:F2} s apart";
        if (history) PushHistory();
        var old = keys.ToDictionary(KId, KT); var order = keys.Select(KId).ToList();
        foreach (var (k, t) in todo) k["t"] = t;
        SetKeys(anim, keys.Select(k => (JsonObject)k.DeepClone()));
        keys = AKeys(anim);
        if (!keys.Select(KId).SequenceEqual(order))
        {
            foreach (var k in keys) { k["out"] = null; k["in"] = null; }
            for (int i = 0; i + 1 < keys.Count; i++) PlaceCtrls(anim, i);
        }
        ResyncSpans(anim, old);
        return null;
    }

    string AnimMoveSample(JsonObject o, JsonObject anim, int seg, int k, double t)
    {
        var spans = ASpans(anim); var keys = AKeys(anim);
        if (seg < 0 || seg >= spans.Count || seg + 1 >= keys.Count || spans[seg]["samples"] is not JsonArray sm || k < 0 || k >= sm.Count) return "no such frame";
        if (AnimProfile(spans[seg]) != "manual") return "frames move by hand only in a Manual span";
        double lo = k > 0 ? Num(sm[k - 1]["t"]) ?? 0 : KT(keys[seg]), hi = k + 1 < sm.Count ? Num(sm[k + 1]["t"]) ?? 0 : KT(keys[seg + 1]);
        const double eps = 0.002;
        PushHistory();
        sm[k]["t"] = hi - lo > 2 * eps ? Math.Clamp(t, lo + eps, hi - eps) : 0.5 * (lo + hi);
        return null;
    }

    string AnimEditKey(JsonObject o, JsonObject anim, int index, double? t, JsonArray pos, JsonArray wxyz, JsonArray scale)
    {
        var keys = AKeys(anim);
        if (index < 0 || index >= keys.Count) return "no such key";
        var kid = KId(keys[index]);
        if (t is double nt) { var e = AnimMoveKeys(o, anim, new() { (index, null, nt) }, true); if (e != null) return e; }
        if (pos == null && wxyz == null && scale == null) return null;
        if (t == null) PushHistory();
        keys = AKeys(anim); var k = keys.First(x => KId(x) == kid);
        if (Arr(pos) is double[] p && p.Length >= 3) MoveKeyPos(anim, k, new Vec3(p[0], p[1], p[2]));
        if (Arr(wxyz) is double[] q && q.Length >= 4) k["wxyz"] = Quat.From(q).Normalized().ToJson();
        if (Arr(scale) is double[] s && s.Length >= 3) k["scale"] = new Vec3(s[0], s[1], s[2]).ToJson();
        ResyncSpans(anim);
        return null;
    }

    static void MoveKeyPos(JsonObject anim, JsonObject k, Vec3 p)
    {
        var delta = p - V(k["pos"]);
        k["pos"] = p.ToJson();
        foreach (var w in new[] { "out", "in" }) if (k[w] is JsonArray) k[w] = (V(k[w]) + delta).ToJson();
        UnfoldCtrls(anim, AKeys(anim).FindIndex(x => KId(x) == KId(k)));
    }

    /// <summary>A key's Bézier handle moved (3D view drag): pos in the parent frame, or world with world true.</summary>
    string AnimMoveCtrl(JsonObject o, JsonObject anim, int index, string which, double[] pos, bool world)
    {
        var keys = AKeys(anim);
        if (index < 0 || index >= keys.Count || pos == null || pos.Length < 3 || which is not ("out" or "in")) return "no such handle";
        var p = new Vec3(pos[0], pos[1], pos[2]);
        if (world) { var par = AnimParent(o); p = par.Q.Inverse().Rotate(p - par.P); }
        keys[index][which] = p.ToJson();
        ResyncSpans(anim);
        return null;
    }

    /// <summary>A key moved in the 3D view (its gizmo): world pose, handles follow.</summary>
    public void AnimDragKey(string oid, int index, Vec3 worldPos, Quat? worldQ)
    {
        var o = FindObject(oid); var anim = AnimOf(o); if (anim == null) return;
        var keys = AKeys(anim); if (index < 0 || index >= keys.Count) return;
        var par = AnimParent(o); var inv = par.Q.Inverse();
        MoveKeyPos(anim, keys[index], inv.Rotate(worldPos - par.P));
        if (worldQ is Quat wq) keys[index]["wxyz"] = (inv * wq).Normalized().ToJson();
        ResyncSpans(anim);
        _animDirty.Add(oid); Version++;
    }

    List<JsonObject> _animClip; string _animClipOid;

    string AnimCopy(JsonObject o, JsonObject anim, List<int> idx, bool cut)
    {
        var keys = AKeys(anim); var sel = idx.Where(i => i >= 0 && i < keys.Count).Distinct().OrderBy(i => i).ToList();
        if (sel.Count == 0) return "no keys selected";
        double t0 = KT(keys[sel[0]]);
        _animClip = sel.Select(i => { var c = (JsonObject)keys[i].DeepClone(); c["dt"] = KT(keys[i]) - t0; return c; }).ToList();
        _animClipOid = o["id"]?.ToString();
        return cut ? AnimDeleteKeys(o, anim, sel, null) : null;
    }

    string AnimPaste(JsonObject o, double t)
    {
        if (AnimOf(o) == null) o = FindObject(_animClipOid);
        var anim = AnimOf(o);
        if (anim == null) return "no Animate component";
        if (_animClip == null || _animClip.Count == 0) return "nothing copied";
        t = Math.Round(Math.Max(0, t), 4);
        PushHistory();
        var keys = AKeys(anim).Select(k => (JsonObject)k.DeepClone()).ToList(); var newIds = new HashSet<string>();
        foreach (var k in _animClip)
        {
            double tk = Math.Round(t + (Num(k["dt"]) ?? 0), 4);
            keys.RemoveAll(x => Math.Abs(KT(x) - tk) < 0.005);
            var nk = (JsonObject)k.DeepClone(); nk.Remove("dt"); nk["id"] = NewKeyId(); nk["t"] = tk;
            keys.Add(nk); newIds.Add(KId(nk));
        }
        SetKeys(anim, keys); keys = AKeys(anim);
        for (int i = 0; i + 1 < keys.Count; i++)
            if (newIds.Contains(KId(keys[i])) != newIds.Contains(KId(keys[i + 1]))) { keys[i]["out"] = null; keys[i + 1]["in"] = null; PlaceCtrls(anim, i); }
        if (keys.Count > 0) { keys[0]["in"] = null; keys[^1]["out"] = null; }
        ResyncSpans(anim);
        return null;
    }

    /// <summary>The animation path, keys and handles of the selected animated object, for the 3D view (world frame).</summary>
    public JsonObject AnimFrame()
    {
        var o = SelKind == "object" && SelectedObjId != null ? FindObject(SelectedObjId) : AnimSel is var (soid, _, _, _) ? FindObject(soid) : null;
        var anim = AnimOf(o); if (anim == null) return null;
        var keys = AKeys(anim); if (keys.Count == 0) return null;
        var par = AnimParent(o);
        Vec3 W(Vec3 p) => par.P + par.Q.Rotate(p);
        var path = new JsonArray();
        for (int i = 0; i + 1 < keys.Count; i++)
        {
            var (p0, p1, p2, p3) = CtrlPts(keys[i], keys[i + 1]);
            for (int k = 0; k <= 24; k++) path.Add(W(Bez(p0, p1, p2, p3, k / 24.0)).ToJson());
        }
        var ko = new JsonArray();
        for (int i = 0; i < keys.Count; i++)
        {
            var k = keys[i];
            ko.Add(new JsonObject
            {
                ["index"] = i, ["pos"] = W(V(k["pos"])).ToJson(), ["wxyz"] = (par.Q * Q(k["wxyz"])).ToJson(), ["p"] = P(new Pose(W(V(k["pos"])), par.Q * Q(k["wxyz"]))),
                ["out"] = i < keys.Count - 1 && k["out"] is JsonArray ? W(V(k["out"])).ToJson() : null,
                ["in"] = i > 0 && k["in"] is JsonArray ? W(V(k["in"])).ToJson() : null,
                ["sel"] = AnimSel is var (_, kid, _, _) && kid == KId(k),
            });
        }
        return new JsonObject { ["oid"] = o["id"]?.ToString(), ["path"] = path, ["keys"] = ko, ["sel_which"] = AnimSel?.which };
    }

    // ---------------------------------------------------------------- span profiles (speed track)
    public static readonly string[] AnimProfiles = { "auto", "linear", "manual", "speed", "ease_in", "ease_out", "ease_in_out", "sine_in", "sine_out", "sine_in_out", "cubic_in", "cubic_out", "cubic_in_out" };
    static string AnimProfile(JsonObject span) => span?["profile"]?.ToString() is string p && AnimProfiles.Contains(p) ? p : "linear";

    /// <summary>Span i's speed shape (as the arm's ShapeOf): rest at the first / last key and next to a span that doesn't move.</summary>
    SpanShape AnimShape(List<JsonObject> keys, List<JsonObject> spans, int i)
    {
        string mode = AnimProfile(spans[i]);
        double T = KT(keys[i + 1]) - KT(keys[i]), L = SpanLen(keys[i], keys[i + 1]), mean = T > 1e-9 ? L / T : 0;
        if (mode == "manual") return new SpanShape(mode, 0, 1, 1, 1, 1, mean, T, false);
        if (mode is "auto" or "speed")
        {
            if (T <= 1e-9 || mean <= 1e-9) return new SpanShape(mode, 0, 1, 1, 1, 1, mean, T, true);
            int n = spans.Count;
            double MeanOf(int j) { double tj = KT(keys[j + 1]) - KT(keys[j]); return tj > 1e-9 ? SpanLen(keys[j], keys[j + 1]) / tj : 0; }
            bool restIn = i == 0 || MeanOf(i - 1) < 1e-6, restOut = i == n - 1 || MeanOf(i + 1) < 1e-6;
            double cin = restIn ? 0 : 0.5 * (MeanOf(i - 1) + mean), cout = restOut ? 0 : 0.5 * (MeanOf(i + 1) + mean);
            var acc = Arr(spans[i]["accel"]);
            var (a, d, v0, v1) = ShapeFor(mode, T, mean, restIn, restOut, cin, cout, EndDecelS, FlowTiming, acc?.ElementAtOrDefault(0), acc?.Length >= 2 ? acc[1] : null);
            return new SpanShape(mode, a, d, v0, v1, TrapezoidV(a, d, v0, v1), mean, T, true);
        }
        var (pa, pd) = mode == "linear" ? (0.0, 1.0) : ApproxPoints(mode);
        return new SpanShape(mode, pa, pd, 1, 1, 1, mean, T, false);
    }

    JsonArray AnimSpanShapes(JsonObject anim)
    {
        var keys = AKeys(anim); var spans = ASpans(anim); var o = new JsonArray();
        for (int i = 0; i < spans.Count && i + 1 < keys.Count; i++)
        {
            var j = ShapeJson(AnimShape(keys, spans, i));
            j["seg"] = i; j["t0"] = KT(keys[i]); j["t1"] = KT(keys[i + 1]);
            o.Add(j);
        }
        return o;
    }

    /// <summary>Frame times of every span but Manual ones from its profile (Linear: constant speed).</summary>
    void AnimRetime(JsonObject anim)
    {
        var keys = AKeys(anim); var spans = ASpans(anim);
        for (int i = 0; i < spans.Count && i + 1 < keys.Count; i++)
        {
            if (spans[i]["samples"] is not JsonArray sm || sm.Count == 0) continue;
            string mode = AnimProfile(spans[i]);
            if (mode == "manual") continue;
            double t0 = KT(keys[i]), t1 = KT(keys[i + 1]);
            Func<double, double> f = u => u;
            if (mode is "auto" or "speed" && AnimShape(keys, spans, i) is SpanShape sh && sh.Exact) f = TrapezoidInverse(sh.A, sh.D, sh.V0, sh.V1);
            else if (mode != "linear") f = u => EaseFrac(mode, u);
            foreach (var m in sm.OfType<JsonObject>()) m["t"] = Math.Round(t0 + (t1 - t0) * f(Num(m["u"]) ?? 0), 5);
        }
    }

    string AnimSetProfile(JsonObject anim, int seg, string profile, double? a, double? d)
    {
        var spans = ASpans(anim); var keys = AKeys(anim);
        if (seg < 0 || seg >= spans.Count || seg + 1 >= keys.Count) return "no such span";
        if (!AnimProfiles.Contains(profile ?? "")) return "unknown profile " + profile;
        var sp = spans[seg];
        if (profile == "speed")
        {
            if (AnimProfile(sp) == "manual" && a != null) return "a Manual span: its frames are placed by hand";
            var cur = AnimShape(keys, spans, seg);
            double na = Math.Clamp(a ?? cur.A, 0, 1), nd = Math.Clamp(d ?? cur.D, 0, 1);
            if (na > nd) na = nd = 0.5 * (na + nd);
            PushHistory();
            sp["accel"] = new JsonArray(Math.Round(na, 4), Math.Round(nd, 4));
        }
        else PushHistory();
        sp["profile"] = profile;
        AnimRetime(anim);
        return null;
    }
}
