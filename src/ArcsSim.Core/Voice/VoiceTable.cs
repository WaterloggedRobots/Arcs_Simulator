using System.Text.Encodings.Web;
using System.Text.Json;
using System.Text.Json.Nodes;

namespace ArcsSim.Voice;

/// <summary>What a command needs besides its words.</summary>
public enum VoiceSlot { None, Distance, Angle, Percent, Point, Path }

/// <summary>Something a voice command can do. `Real`: it can move the real arm, so it always asks first.</summary>
public sealed record VoiceAction(string Id, string Title, VoiceSlot Slot, bool Real = false);

/// <summary>One line of the command table. The phrase cells hold several phrases separated by ; or a new line.</summary>
public sealed record VoiceRow(string Action, string Value, string En, string Zh, string Yue, bool Ask, bool On = true)
{
    public JsonObject ToJson() => new() { ["on"] = On, ["action"] = Action, ["value"] = Value, ["en"] = En, ["zh"] = Zh, ["yue"] = Yue, ["ask"] = Ask };
    public static VoiceRow FromJson(JsonObject o)
    {
        string T(string k) { var t = o[k]?.ToString().Trim() ?? ""; return t.Length > 2000 ? t[..2000] : t; }
        bool F(string k, bool def) => o[k] is JsonValue v && v.TryGetValue<bool>(out var b) ? b : def;
        return new(T("action"), T("value"), T("en"), T("zh"), T("yue"), F("ask", true), F("on", true));
    }
}

/// <summary>The command table: user_files/voice_commands.json once it was edited, the defaults here until then.</summary>
public static class VoiceTable
{
    public static readonly VoiceAction[] Actions =
    {
        new("forward", "Move forward (+X)", VoiceSlot.Distance, true), new("back", "Move back (−X)", VoiceSlot.Distance, true),
        new("left", "Move left (+Y)", VoiceSlot.Distance, true), new("right", "Move right (−Y)", VoiceSlot.Distance, true),
        new("up", "Move up (+Z)", VoiceSlot.Distance, true), new("down", "Move down (−Z)", VoiceSlot.Distance, true),
        new("yaw_left", "Turn left (yaw +)", VoiceSlot.Angle, true), new("yaw_right", "Turn right (yaw −)", VoiceSlot.Angle, true),
        new("pitch_down", "Pitch down (pitch +)", VoiceSlot.Angle, true), new("pitch_up", "Pitch up (pitch −)", VoiceSlot.Angle, true),
        new("roll_right", "Roll right (roll +)", VoiceSlot.Angle, true), new("roll_left", "Roll left (roll −)", VoiceSlot.Angle, true),
        new("goto", "Go to saved point", VoiceSlot.Point, true), new("level", "Level the end effector", VoiceSlot.None, true), new("path_start", "Go to the path's start", VoiceSlot.None, true),
        new("load_path", "Load saved path", VoiceSlot.Path), new("add_path", "Add saved path at the playhead", VoiceSlot.Path),
        new("bake", "Bake path", VoiceSlot.None), new("simulate", "Simulate", VoiceSlot.None),
        new("upload", "Upload to the real robot", VoiceSlot.None), new("run", "Run on the real robot", VoiceSlot.None, true),
        new("pause", "Pause / resume", VoiceSlot.None), new("stop", "Stop everything", VoiceSlot.None),
        new("speed", "Set speed", VoiceSlot.Percent),
        new("waypoint", "Add waypoint", VoiceSlot.None), new("save_point", "Save this point", VoiceSlot.None),
        new("undo", "Undo", VoiceSlot.None), new("redo", "Redo", VoiceSlot.None),
        new("use_sim", "Control the sim arm", VoiceSlot.None), new("use_real", "Control the real arm", VoiceSlot.None),
        new("confirm", "Confirm", VoiceSlot.None), new("cancel", "Cancel", VoiceSlot.None),
    };
    public static VoiceAction Get(string id) => Array.Find(Actions, a => a.Id == id);

    static VoiceRow Go(string id, string en, string zh, string yue, string zhMore, string yueMore) => new(id, "",
        $"[move|go] {en} {{distance}}", $"[向|往]{zh}[移动|移|走|挪]{{distance}}; {zhMore}{{distance}}", $"[向|行|郁|去]{yue}[移動|移|行|郁|去]{{distance}}; {yueMore}{{distance}}", false);
    static VoiceRow Turn(string id, string en, string zh, string yue) => new(id, "", en + " {angle}", zh + "{angle}", yue + "{angle}", false);

    public static List<VoiceRow> Defaults() => new()
    {
        new("stop", "", "stop; halt; freeze", "停; 停止; 停下; 别动; 不要动; 急停", "停; 停低; 停止; 咪郁; 唔好郁; 唔好動; 急停", false),
        new("confirm", "", "confirm; yes confirm; go ahead; do it", "确认; 确定; 执行", "確認; 確定; 執行", false),
        new("cancel", "", "cancel; never mind", "取消; 算了; 不要; 不用", "取消; 算啦; 唔要; 唔使", false),
        Go("forward", "forward", "前", "前", "前进", "前進"),
        Go("back", "(back|backward)", "后", "後", "(后退|退后)", "(後退|退後|褪後)"),
        Go("left", "[to the] left", "左", "左", "左平移", "左平移"),
        Go("right", "[to the] right", "右", "右", "右平移", "右平移"),
        Go("up", "(up|upward)", "上", "上", "(上升|升高|抬高)", "(上升|升高|升上)"),
        Go("down", "(down|downward)", "下", "(下|落)", "(下降|降低|降下)", "(下降|降低|降落|落低)"),
        Turn("yaw_left", "(turn|rotate|yaw) [to the] left", "(左转|左旋转)", "(左轉|轉左)"),
        Turn("yaw_right", "(turn|rotate|yaw) [to the] right", "(右转|右旋转)", "(右轉|轉右)"),
        Turn("pitch_up", "(pitch|tilt) up", "(上仰|仰起)", "(上仰|仰高)"),
        Turn("pitch_down", "(pitch|tilt) down", "(下俯|俯下)", "(下俯|俯低)"),
        Turn("roll_left", "(roll|tilt) [to the] left", "(左倾|左倾斜|左滚)", "(左側|側左)"),
        Turn("roll_right", "(roll|tilt) [to the] right", "(右倾|右倾斜|右滚)", "(右側|側右)"),
        new("goto", "home", "[go|return|move] [to] home [position]", "[回到|回|去|返回](原点|零位|初始位置)", "[返去|行去|返|去](原點|零位|初始位置)", false),
        new("goto", "", "(go|move) to [saved] [point] {point}", "(去|到|去到|移动到|走到|回到)[保存的|已保存的][点位|点|位置]{point}[点位|点]", "(去|到|去到|行去|行到|移去|移動到|返去)[儲存嘅|已儲存嘅][點位|點|位置]{point}[點位|點]", false),
        new("level", "", "level [end effector|tool|wrist]; auto level", "[末端|工具](调平|放平); 自动调平", "[末端|工具](調平|放平); 自動調平", false),
        new("path_start", "", "[go|move] to (start|beginning) [of] [path]", "(去|到|回到|移动到)[路径](起点|开头|起始点)", "(去|到|行去|返去|移去)[路徑](起點|開頭|起始點)", false),
        new("load_path", "", "(load|open) [saved] [path] {path}", "(加载|载入|打开|读取)[保存的|已保存的|已存]([第]{path}[路径]|路径{path})", "(載入|打開|開|讀取)[儲存嘅|已儲存嘅|已存]([第]{path}[路徑]|路徑{path})", false),
        new("add_path", "", "(add|insert) [saved] path {path}", "(添加|插入|加入)[保存的|已保存的|已存]路径{path}", "(加入|插入|加)[儲存嘅|已儲存嘅|已存]路徑{path}", false),
        new("bake", "", "bake [path]", "[开始]烘焙[运动][路径]; 计算路径", "[開始]烘焙[運動][路徑]; 計算路徑", false),
        new("simulate", "", "simulate; [start|run] simulation; play", "[开始](仿真|模拟|播放)", "[開始](模擬|仿真|播放)", false),
        new("pause", "", "pause; resume; continue", "暂停; 继续", "暫停; 繼續", false),
        new("upload", "", "upload [path] [to the robot]", "上传[路径]", "上傳[路徑]", false),
        new("run", "", "run [path] [on the] [real] (robot|arm|path)", "[开始]运行[路径|真机|机器人]; 真机运行", "[開始]運行[路徑|真機|機械人]; 真機運行", false),
        new("speed", "", "[set] speed [to] {percent}", "[设置|设定|把]速度[设为|设到|设置为|调到|调为|改为|改成|到]{percent}", "[設定|將]速度[設為|設定為|較到|校到|調到|改做|到]{percent}", false),
        new("waypoint", "", "[add|new] [a|new] waypoint", "[添加|新增|加]路径点", "[加|新增|加入]路徑點", false),
        new("save_point", "", "save [this|the] (point|position|pose)", "保存[这个|当前](点位|点|位置)", "(儲存|記低)[呢個|而家嘅](點位|點|位置|位)", false),
        new("undo", "", "undo", "撤销; 撤回", "撤銷; 還原", false),
        new("redo", "", "redo", "重做", "重做", false),
        new("use_sim", "", "(use|control|switch to) (sim|simulated|simulation) [arm|robot]", "(控制|使用|切换到)(仿真|模拟)[机械臂|机器人]", "(控制|用|轉用)(模擬|仿真)[機械臂|機械人]", false),
        new("use_real", "", "(use|control|switch to) real [arm|robot]", "(控制|使用|切换到)(真机|真实|真实机器人|真实机械臂)", "(控制|用|轉用)(真機|真實機械人|真實機械臂)", false),
    };

    static readonly object _lock = new();
    static VoiceMatcher _matcher;
    static string FilePath => System.IO.Path.Combine(AppPaths.UserDir, "voice_commands.json");
    public static bool Edited => File.Exists(FilePath);

    /// <summary>The table as phrases ready to match, read once.</summary>
    public static VoiceMatcher Matcher { get { lock (_lock) return _matcher ??= new VoiceMatcher(Read()); } }

    static List<VoiceRow> Read()
    {
        try
        {
            if (File.Exists(FilePath) && JsonNode.Parse(File.ReadAllText(FilePath))?["commands"] is JsonArray a)
                return a.OfType<JsonObject>().Select(VoiceRow.FromJson).Where(r => Get(r.Action) != null).ToList();
        }
        catch (Exception e) { Log.Error("voice_commands.json: using the default commands", e); }
        return Defaults();
    }

    /// <summary>Keep an edited table, or go back to the defaults (null). Returns what is wrong with it, having kept nothing.</summary>
    public static string Save(List<VoiceRow> rows)
    {
        if (rows != null && rows.Count > 500) return "too many commands";
        var m = new VoiceMatcher(rows ?? Defaults());
        if (m.Problems.Count > 0) return m.Problems[0].what;
        lock (_lock)
        {
            if (rows == null) File.Delete(FilePath);
            else
            {
                Directory.CreateDirectory(AppPaths.UserDir);
                var doc = new JsonObject { ["version"] = 1, ["commands"] = new JsonArray(rows.Select(r => (JsonNode)r.ToJson()).ToArray()) };
                var tmp = FilePath + ".tmp";
                File.WriteAllText(tmp, doc.ToJsonString(new JsonSerializerOptions { WriteIndented = true, Encoder = JavaScriptEncoder.UnsafeRelaxedJsonEscaping }));
                File.Move(tmp, FilePath, true);
            }
            _matcher = m;
        }
        return null;
    }
}
