// SoilParticleSettings の土の硬さプリセットとインスペクタ欄（digThresholdN / digVolumeRate）の連動を検証する Editor テスト。
//
// 目的: GUI を開かずに、SimpleScene の初期保存値が従来どおりであることと、SerializedObject 経由で
//       プリセットを切り替えた時に下の欄へ値が入り、欄を手で書き換えた時に Custom へ切り替わることを確かめる。
// 使い方:
//   Unity -batchmode -nographics -projectPath <OperaSim-PhysX> \
//     -executeMethod Tb20eHardnessInspectorTest.Run -logFile /tmp/boomswing/hardness_inspector_test.log
// 出力: /tmp/tb20e_unity_bridge/hardness_inspector_test.txt に各チェックの結果を書き出し、全 PASS で exit 0。
// 副作用: SimpleScene.unity は開いて読むだけで保存しない（シーンやアセットを変更しない）。
using System.IO;
using System.Text;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

public static class Tb20eHardnessInspectorTest
{
    static readonly string OutputPath = Path.Combine(Path.GetTempPath(), "tb20e_unity_bridge", "hardness_inspector_test.txt");
    static int failures = 0;
    static StringBuilder log;

    /// <summary>バッチモードから呼ばれるテスト入口。</summary>
    public static void Run()
    {
        log = new StringBuilder();
        failures = 0;

        EditorSceneManager.OpenScene("Assets/Scenes/SimpleScene.unity", OpenSceneMode.Single);
        var soil = Object.FindObjectOfType<SoilParticleSettings>();
        if (soil == null)
        {
            Fail("find_soil", "SimpleScene に SoilParticleSettings が見つかりません");
            Finish();
            return;
        }

        // 1. 既存シーンの保存値（Default, 0, 0）で従来挙動が保たれること。
        Check("scene_initial_default",
            soil.hardnessPreset == SoilHardnessPreset.Default &&
            Mathf.Approximately(soil.digThresholdN, 0f) &&
            Mathf.Approximately(soil.digVolumeRate, 0f) &&
            !soil.HardnessActive,
            $"preset={soil.hardnessPreset} thr={soil.digThresholdN} rate={soil.digVolumeRate} active={soil.HardnessActive}");

        // SerializedObject の変更前に初回 OnValidate を済ませる（通常エディタでシーンを開いた時と同じ状態）。

        var so = new SerializedObject(soil);
        var pPreset = so.FindProperty("hardnessPreset");
        var pThr = so.FindProperty("digThresholdN");
        var pRate = so.FindProperty("digVolumeRate");

        // 2. Default -> Soft / Medium / Hard で表の値が欄へ入ること。
        SetPreset(so, soil, pPreset, SoilHardnessPreset.Soft);
        Check("preset_soft_fills_fields",
            soil.hardnessPreset == SoilHardnessPreset.Soft &&
            Mathf.Approximately(soil.digThresholdN, 2000f) &&
            Mathf.Approximately(soil.digVolumeRate, 4e-5f) &&
            Mathf.Approximately(soil.EffectiveDigThresholdN, soil.digThresholdN) &&
            Mathf.Approximately(soil.EffectiveDigVolumeRate, soil.digVolumeRate),
            $"preset={soil.hardnessPreset} thr={soil.digThresholdN} rate={soil.digVolumeRate}");

        SetPreset(so, soil, pPreset, SoilHardnessPreset.Medium);
        Check("preset_medium_fills_fields",
            soil.hardnessPreset == SoilHardnessPreset.Medium &&
            Mathf.Approximately(soil.digThresholdN, 3200f) &&
            Mathf.Approximately(soil.digVolumeRate, 2.5e-5f),
            $"preset={soil.hardnessPreset} thr={soil.digThresholdN} rate={soil.digVolumeRate}");

        SetPreset(so, soil, pPreset, SoilHardnessPreset.Hard);
        Check("preset_hard_fills_fields",
            soil.hardnessPreset == SoilHardnessPreset.Hard &&
            Mathf.Approximately(soil.digThresholdN, 4000f) &&
            Mathf.Approximately(soil.digVolumeRate, 1e-5f),
            $"preset={soil.hardnessPreset} thr={soil.digThresholdN} rate={soil.digVolumeRate}");

        // 3. Hard の状態で欄を手で書き換えると Custom に変わり、他方の欄は保持されること。
        so.Update();
        pThr.floatValue = 1234f;
        so.ApplyModifiedProperties();
        Check("manual_edit_switches_to_custom",
            soil.hardnessPreset == SoilHardnessPreset.Custom &&
            Mathf.Approximately(soil.digThresholdN, 1234f) &&
            Mathf.Approximately(soil.digVolumeRate, 1e-5f),
            $"preset={soil.hardnessPreset} thr={soil.digThresholdN} rate={soil.digVolumeRate}");

        // 4. Custom -> Default で 0/0 に戻り HardnessActive が false になること。
        SetPreset(so, soil, pPreset, SoilHardnessPreset.Default);
        Check("preset_default_clears_to_zero",
            soil.hardnessPreset == SoilHardnessPreset.Default &&
            Mathf.Approximately(soil.digThresholdN, 0f) &&
            Mathf.Approximately(soil.digVolumeRate, 0f) &&
            !soil.HardnessActive,
            $"preset={soil.hardnessPreset} thr={soil.digThresholdN} rate={soil.digVolumeRate} active={soil.HardnessActive}");

        // 5. Default の状態で欄を直接変更すると Custom になり値が有効になること。
        so.Update();
        pThr.floatValue = 500f;
        so.ApplyModifiedProperties();
        Check("default_manual_edit_switches_to_custom",
            soil.hardnessPreset == SoilHardnessPreset.Custom &&
            Mathf.Approximately(soil.digThresholdN, 500f) &&
            soil.HardnessActive,
            $"preset={soil.hardnessPreset} thr={soil.digThresholdN} rate={soil.digVolumeRate} active={soil.HardnessActive}");

        // 6. Soft -> Custom に切り替えた時は直前の Soft の値が欄に残ること。
        SetPreset(so, soil, pPreset, SoilHardnessPreset.Soft);
        SetPreset(so, soil, pPreset, SoilHardnessPreset.Custom);
        Check("soft_to_custom_keeps_values",
            soil.hardnessPreset == SoilHardnessPreset.Custom &&
            Mathf.Approximately(soil.digThresholdN, 2000f) &&
            Mathf.Approximately(soil.digVolumeRate, 4e-5f),
            $"preset={soil.hardnessPreset} thr={soil.digThresholdN} rate={soil.digVolumeRate}");

        // 7. 実行時 API TrySetHardnessPreset / SetHardnessCustom も欄と一致すること。
        bool ok = soil.TrySetHardnessPreset("medium");
        Check("runtime_try_set_medium",
            ok && soil.hardnessPreset == SoilHardnessPreset.Medium &&
            Mathf.Approximately(soil.digThresholdN, 3200f) &&
            Mathf.Approximately(soil.digVolumeRate, 2.5e-5f),
            $"ok={ok} preset={soil.hardnessPreset} thr={soil.digThresholdN} rate={soil.digVolumeRate}");

        soil.SetHardnessCustom(777f, 1.5e-4f);
        Check("runtime_set_custom",
            soil.hardnessPreset == SoilHardnessPreset.Custom &&
            Mathf.Approximately(soil.digThresholdN, 777f) &&
            Mathf.Approximately(soil.digVolumeRate, 1.5e-4f),
            $"preset={soil.hardnessPreset} thr={soil.digThresholdN} rate={soil.digVolumeRate}");

        Finish();
    }

    static void SetPreset(SerializedObject so, SoilParticleSettings soil, SerializedProperty prop, SoilHardnessPreset preset)
    {
        so.Update();
        prop.enumValueIndex = (int)preset;
        so.ApplyModifiedProperties();
    }

    static void Check(string name, bool cond, string detail)
    {
        if (cond) log.AppendLine($"PASS {name}: {detail}");
        else Fail(name, detail);
    }

    static void Fail(string name, string detail)
    {
        failures++;
        log.AppendLine($"FAIL {name}: {detail}");
    }

    static void Finish()
    {
        log.AppendLine($"TOTAL failures={failures}");
        Directory.CreateDirectory(Path.GetDirectoryName(OutputPath));
        File.WriteAllText(OutputPath, log.ToString());
        Debug.Log("[Tb20eHardnessInspectorTest]\n" + log);
        if (Application.isBatchMode) EditorApplication.Exit(failures == 0 ? 0 : 1);
    }
}
