# Shader bundles for KSP Retooled

This optional build rebuilds `rasterpropmonitor-shaders.assetbundle` with Vulkan, Direct3D 11 and OpenGL Core. It uses the shader sources in the existing Unity project and leaves the separately shipped font bundle in use.

In Retooled, the loader found all eight shaders and nine fonts. The Vulkan unsupported-shader errors from the released bundle were absent. Display interactions in an RPM-equipped IVA require a separate check.

## Build on Windows

Run this script with the Unity 6000.7.0b11 editor used by KSP Retooled.

```powershell
.\Tools\RetooledShaders\Build-RetooledShaders.ps1 -UnityEditor 'C:\Unity\6000.7.0b11\Editor\Unity.exe' -OutputDirectory 'C:\Temp\RetooledShaders'
```

The script uses a separate Unity project and writes the installation layout under the output directory's `GameData`. With KSP Retooled closed, back up the corresponding existing bundles and copy this layout over its `GameData`.

These bundles target the Unity 6.7 Retooled Player. The stock KSP release continues to use the original Unity project and release bundles.
