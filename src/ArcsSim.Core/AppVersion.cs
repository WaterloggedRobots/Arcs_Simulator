using System.Reflection;

namespace ArcsSim;

/// <summary>The version of the PC program, the same number as the phone app's: from the file VERSION when it is built (Directory.Build.props).</summary>
public static class AppVersion
{
    public static readonly string Number = typeof(AppVersion).Assembly.GetCustomAttribute<AssemblyInformationalVersionAttribute>()?.InformationalVersion ?? "";
}
