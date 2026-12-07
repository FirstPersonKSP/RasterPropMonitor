using System;
using System.IO;
using System.Linq;
using UnityEditor;
using UnityEditor.Build;
using UnityEngine;
using UnityEngine.Rendering;

public static class BuildBundles
{
    public static void Run()
    {
        const BuildTarget target = BuildTarget.StandaloneWindows64;
        PlayerSettings.SetUseDefaultGraphicsAPIs(target, false);
        PlayerSettings.SetGraphicsAPIs(target, new[]
        {
            GraphicsDeviceType.Vulkan,
            GraphicsDeviceType.Direct3D11,
            GraphicsDeviceType.OpenGLCore
        });
        PlayerSettings.SetScriptingBackend(NamedBuildTarget.Standalone, ScriptingImplementation.CoreCLR);
        PlayerSettings.colorSpace = ColorSpace.Gamma;
        AssetDatabase.SaveAssets();

        string[] shaders = Directory.GetFiles("Assets/Shaders", "*.shader")
            .Select(path => path.Replace('\\', '/')).OrderBy(path => path, StringComparer.Ordinal).ToArray();
        if (shaders.Length == 0)
            throw new InvalidOperationException("No RasterPropMonitor shaders were found.");

        var bundles = new[]
        {
            new AssetBundleBuild
            {
                assetBundleName = "rasterpropmonitor-shaders.assetbundle",
                assetNames = shaders
            }
        };

        string output = Path.GetFullPath("../Bundles");
        Directory.CreateDirectory(output);
        var options = BuildAssetBundleOptions.StrictMode | BuildAssetBundleOptions.ChunkBasedCompression
            | BuildAssetBundleOptions.ForceRebuildAssetBundle;
        var manifest = BuildPipeline.BuildAssetBundles(output, bundles, options, target);
        if (manifest == null || manifest.GetAllAssetBundles().Length != bundles.Length)
            throw new InvalidOperationException("The Retooled shader bundle build did not complete.");

        Debug.Log($"RETOOLED_BUNDLES_BUILT {output}");
    }
}
