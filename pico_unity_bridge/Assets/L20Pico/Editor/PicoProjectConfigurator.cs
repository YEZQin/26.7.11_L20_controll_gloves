using System;
using System.IO;
using System.Reflection;
using System.Xml;
using Unity.XR.PXR;
using Unity.XR.OpenXR.Features.PICOSupport;
using UnityEditor;
using UnityEditor.Build;
using UnityEditor.Build.Reporting;
using UnityEditor.SceneManagement;
using UnityEditor.XR.Management;
using UnityEditor.XR.Management.Metadata;
using UnityEditor.XR.OpenXR.Features;
using UnityEngine;
using UnityEngine.SceneManagement;
using UnityEngine.XR.Hands.OpenXR;
using UnityEngine.XR.Management;
using UnityEngine.XR.OpenXR;
using UnityEngine.XR.OpenXR.Features.Interactions;

namespace L20Pico.Editor
{
    public static class PicoProjectConfigurator
    {
        const string PackageId = "com.yezqin.l20picobridge";
        const string ScenePath = "Assets/L20Pico/L20PicoBridge.unity";
        const string XrSettingsAssetPath = "Assets/XR/Settings/XRGeneralSettingsPerBuildTarget.asset";
        const string BuildPath = "Builds/L20PicoBridge-development.apk";

        [MenuItem("L20 PICO/Configure Android Project")]
        public static void ConfigureAndroidProject()
        {
            if (EditorUserBuildSettings.activeBuildTarget != BuildTarget.Android
                && !EditorUserBuildSettings.SwitchActiveBuildTarget(BuildTargetGroup.Android, BuildTarget.Android))
            {
                throw new BuildFailedException("Unable to switch the Unity project to Android.");
            }

            PlayerSettings.SetApplicationIdentifier(BuildTargetGroup.Android, PackageId);
            PlayerSettings.Android.forceInternetPermission = true;
            PlayerSettings.Android.targetArchitectures = AndroidArchitecture.ARM64;
            PlayerSettings.SetScriptingBackend(BuildTargetGroup.Android, ScriptingImplementation.IL2CPP);
            PlayerSettings.Android.minSdkVersion = AndroidSdkVersions.AndroidApiLevel29;
            PlayerSettings.colorSpace = ColorSpace.Linear;
            ConfigureSerializedPlayerSettings();

            var manager = GetOrCreateAndroidManager();
            if (!XRPackageMetadataStore.AssignLoader(
                    manager,
                    typeof(OpenXRLoader).FullName,
                    BuildTargetGroup.Android)
                && !XRPackageMetadataStore.IsLoaderAssigned(
                    typeof(OpenXRLoader).FullName,
                    BuildTargetGroup.Android))
            {
                throw new BuildFailedException("Unable to assign the OpenXR loader for Android.");
            }

            FeatureHelpers.RefreshFeatures(BuildTargetGroup.Android);
            var openXrSettings = OpenXRSettings.GetSettingsForBuildTargetGroup(BuildTargetGroup.Android);
            if (openXrSettings == null)
                throw new BuildFailedException("OpenXR Android settings were not created.");

            EnableFeature<PICOFeature>(openXrSettings, "PICO Support");
            EnableFeature<OpenXRExtensions>(openXrSettings, "PICO OpenXR extensions");
            EnableFeature<HandTracking>(openXrSettings, "XR Hands tracking");
            EnableFeature<PICO4UltraControllerProfile>(openXrSettings, "PICO4 Ultra Touch interaction profile");

            var picoSettings = PICOProjectSetting.GetProjectConfig();
            if (picoSettings == null)
                throw new BuildFailedException("PICO project settings were not created.");
            picoSettings.isHandTracking = true;
            picoSettings.handTrackingSupportType = HandTrackingSupport.HandsOnly;
            picoSettings.highFrequencyHand = true;
            EditorUtility.SetDirty(picoSettings);

            // The upstream platform preprocessor unconditionally calls Trim() on this optional value.
            // A whitespace placeholder preserves its "not configured" meaning while preventing a null dereference.
            var platformSettings = PXR_PlatformSetting.Instance;
            if (platformSettings != null && string.IsNullOrEmpty(platformSettings.appID))
            {
                platformSettings.appID = " ";
                EditorUtility.SetDirty(platformSettings);
            }

            EnsureBuildScene();
            AssetDatabase.SaveAssets();
            Debug.Log("L20 PICO Android project configured: OpenXR/PICO, XR Hands, HandsOnly, 60 Hz, INTERNET.");
        }

        [MenuItem("L20 PICO/Validate Android Project")]
        public static void ValidateProject()
        {
            ConfigureAndroidProject();

            var manager = XRGeneralSettingsPerBuildTarget
                .XRGeneralSettingsForBuildTarget(BuildTargetGroup.Android)?.Manager;
            var openXrSettings = OpenXRSettings.GetSettingsForBuildTargetGroup(BuildTargetGroup.Android);
            var picoSettings = PICOProjectSetting.GetProjectConfig();

            Require(EditorUserBuildSettings.activeBuildTarget == BuildTarget.Android, "Android target is not active.");
            Require(PlayerSettings.GetApplicationIdentifier(BuildTargetGroup.Android) == PackageId, "Android package id is wrong.");
            Require(PlayerSettings.Android.forceInternetPermission, "Android INTERNET permission is not forced.");
            Require(manager != null, "Android XR manager is missing.");
            Require(
                XRPackageMetadataStore.IsLoaderAssigned(
                    typeof(OpenXRLoader).FullName,
                    BuildTargetGroup.Android),
                "OpenXR loader is missing.");
            Require(openXrSettings?.GetFeature<PICOFeature>()?.enabled == true, "PICO OpenXR feature is disabled.");
            Require(openXrSettings?.GetFeature<HandTracking>()?.enabled == true, "XR Hands feature is disabled.");
            Require(picoSettings != null && picoSettings.isHandTracking, "PICO hand tracking is disabled.");
            Require(picoSettings.handTrackingSupportType == HandTrackingSupport.HandsOnly, "PICO HandsOnly is disabled.");
            Require(picoSettings.highFrequencyHand, "PICO high-frequency hand tracking is disabled.");
            Require(EditorBuildSettings.scenes.Length == 1 && EditorBuildSettings.scenes[0].path == ScenePath, "Build scene is missing.");

            Debug.Log("L20_PICO_VALIDATION_OK");
        }

        [MenuItem("L20 PICO/Build Android Development")]
        public static void BuildAndroidDevelopment()
        {
            ValidateProject();
            Directory.CreateDirectory(Path.GetDirectoryName(BuildPath) ?? "Builds");
            var buildOptions = new BuildPlayerOptions
            {
                scenes = new[] { ScenePath },
                locationPathName = BuildPath,
                target = BuildTarget.Android,
                targetGroup = BuildTargetGroup.Android,
                options = BuildOptions.Development,
            };

            var report = BuildPipeline.BuildPlayer(buildOptions);
            if (report.summary.result != BuildResult.Succeeded)
                throw new BuildFailedException($"Android development build failed: {report.summary.result}");
            Debug.Log($"L20_PICO_ANDROID_BUILD_OK path={BuildPath} bytes={report.summary.totalSize}");
        }

        static XRManagerSettings GetOrCreateAndroidManager()
        {
            if (!EditorBuildSettings.TryGetConfigObject<XRGeneralSettingsPerBuildTarget>(
                    XRGeneralSettings.k_SettingsKey,
                    out var perBuildTarget))
            {
                EnsureAssetFolder("Assets/XR/Settings");
                perBuildTarget = ScriptableObject.CreateInstance<XRGeneralSettingsPerBuildTarget>();
                AssetDatabase.CreateAsset(perBuildTarget, XrSettingsAssetPath);
                EditorBuildSettings.AddConfigObject(XRGeneralSettings.k_SettingsKey, perBuildTarget, true);
            }

            if (!perBuildTarget.HasManagerSettingsForBuildTarget(BuildTargetGroup.Android))
                perBuildTarget.CreateDefaultManagerSettingsForBuildTarget(BuildTargetGroup.Android);
            var generalSettings = perBuildTarget.SettingsForBuildTarget(BuildTargetGroup.Android);
            generalSettings.InitManagerOnStart = true;
            EditorUtility.SetDirty(generalSettings);
            return generalSettings.Manager;
        }

        static void ConfigureSerializedPlayerSettings()
        {
            var getSerializedObject = typeof(PlayerSettings).GetMethod(
                "GetSerializedObject",
                BindingFlags.NonPublic | BindingFlags.Static);
            var serializedPlayerSettings = getSerializedObject?.Invoke(null, null) as SerializedObject;
            if (serializedPlayerSettings == null)
                throw new BuildFailedException("Unable to configure Active Input Handling for OpenXR.");

            serializedPlayerSettings.Update();
            var activeInputHandler = serializedPlayerSettings.FindProperty("activeInputHandler");
            if (activeInputHandler == null)
                throw new BuildFailedException("Active Input Handling setting is unavailable.");
            activeInputHandler.intValue = 1;

            var useCustomMainManifest = serializedPlayerSettings.FindProperty("useCustomMainManifest");
            if (useCustomMainManifest == null)
                throw new BuildFailedException("Custom Android main manifest setting is unavailable.");
            useCustomMainManifest.boolValue = true;
            serializedPlayerSettings.ApplyModifiedPropertiesWithoutUndo();
        }

        static void EnableFeature<TFeature>(OpenXRSettings settings, string description)
            where TFeature : UnityEngine.XR.OpenXR.Features.OpenXRFeature
        {
            var feature = settings.GetFeature<TFeature>();
            if (feature == null)
                throw new BuildFailedException($"{description} feature was not discovered.");
            feature.enabled = true;
            EditorUtility.SetDirty(feature);
        }

        static void EnsureBuildScene()
        {
            if (AssetDatabase.LoadAssetAtPath<SceneAsset>(ScenePath) == null)
            {
                var activeScene = SceneManager.GetActiveScene();
                Scene sceneToSave;
                var closeAfterSave = false;
                if (activeScene.IsValid()
                    && string.IsNullOrEmpty(activeScene.path)
                    && activeScene.rootCount == 0)
                {
                    sceneToSave = activeScene;
                }
                else
                {
                    if (activeScene.IsValid() && string.IsNullOrEmpty(activeScene.path))
                    {
                        throw new BuildFailedException(
                            "Save the current nonempty untitled scene before configuring the L20 PICO project.");
                    }
                    sceneToSave = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Additive);
                    closeAfterSave = true;
                }

                sceneToSave.name = "L20PicoBridge";
                if (!EditorSceneManager.SaveScene(sceneToSave, ScenePath))
                    throw new BuildFailedException($"Unable to save build scene at {ScenePath}.");
                if (closeAfterSave)
                    EditorSceneManager.CloseScene(sceneToSave, true);
            }

            EditorBuildSettings.scenes = new[] { new EditorBuildSettingsScene(ScenePath, true) };
        }

        static void EnsureAssetFolder(string assetPath)
        {
            var parts = assetPath.Split('/');
            var current = parts[0];
            for (var index = 1; index < parts.Length; index++)
            {
                var next = $"{current}/{parts[index]}";
                if (!AssetDatabase.IsValidFolder(next))
                    AssetDatabase.CreateFolder(current, parts[index]);
                current = next;
            }
        }

        static void Require(bool condition, string message)
        {
            if (!condition)
                throw new BuildFailedException(message);
        }
    }

    internal sealed class L20InternetPermissionBuildHook : OpenXRFeatureBuildHooks
    {
        const string AndroidXmlNamespace = "http://schemas.android.com/apk/res/android";
        const string InternetPermission = "android.permission.INTERNET";

        public override int callbackOrder => 1000;
        public override Type featureType => typeof(PICOFeature);

        protected override void OnPreprocessBuildExt(BuildReport report) { }

        protected override void OnPostGenerateGradleAndroidProjectExt(string path)
        {
            var manifestPath = Path.Combine(path, "src", "main", "AndroidManifest.xml");
            var document = new XmlDocument();
            document.Load(manifestPath);
            var manifest = document.DocumentElement;
            if (manifest == null)
                throw new BuildFailedException($"Android manifest is invalid: {manifestPath}");

            foreach (XmlNode permission in manifest.SelectNodes("uses-permission"))
            {
                if (permission is XmlElement element
                    && element.GetAttribute("name", AndroidXmlNamespace) == InternetPermission)
                {
                    return;
                }
            }

            var internet = document.CreateElement("uses-permission");
            internet.SetAttribute("name", AndroidXmlNamespace, InternetPermission);
            manifest.AppendChild(internet);
            document.Save(manifestPath);
        }

        protected override void OnPostprocessBuildExt(BuildReport report) { }
    }
}
