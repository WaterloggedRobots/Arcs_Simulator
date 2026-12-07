using Silk.NET.Assimp;
using AiMesh = Silk.NET.Assimp.Mesh;

namespace ArcsSim.MathUtil;

/// <summary>Imported mesh files other than STL (FBX, OBJ, glTF, PLY, DAE, 3DS...) read through Assimp, which ships its
/// native library inside the build. Node transforms are baked in, so the parts sit where the file puts them.</summary>
public static class MeshFile
{
    public static readonly string[] Extensions = { ".stl", ".fbx", ".obj", ".glb", ".gltf", ".ply", ".dae", ".3ds", ".off" };
    static readonly object _lock = new();
    static Assimp _ai;

    /// <summary>Triangle corners (three per triangle), in the file's units.</summary>
    public static unsafe List<Vec3> Triangles(string path)
    {
        lock (_lock)
        {
            _ai ??= Assimp.GetApi();
            var flags = PostProcessSteps.Triangulate | PostProcessSteps.PreTransformVertices | PostProcessSteps.SortByPrimitiveType;
            Scene* scene = _ai.ImportFile(path, (uint)flags);
            if (scene == null || scene->MRootNode == null) throw new InvalidDataException(_ai.GetErrorStringS());
            var o = new List<Vec3>();
            try
            {
                for (uint m = 0; m < scene->MNumMeshes; m++)
                {
                    AiMesh* mesh = scene->MMeshes[m];
                    for (uint f = 0; f < mesh->MNumFaces; f++)
                    {
                        var face = mesh->MFaces[f];
                        if (face.MNumIndices != 3) continue;
                        for (int k = 0; k < 3; k++)
                        {
                            var v = mesh->MVertices[face.MIndices[k]];
                            o.Add(new Vec3(v.X, v.Y, v.Z));
                        }
                    }
                }
            }
            finally { _ai.ReleaseImport(scene); }
            return o;
        }
    }

    /// <summary>Vertices of a mesh file (any format above).</summary>
    public static List<Vec3> Points(string path) =>
        path.EndsWith(".stl", StringComparison.OrdinalIgnoreCase) ? Stl.Load(path) : Triangles(path);
}
