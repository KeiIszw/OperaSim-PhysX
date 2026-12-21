// TB20e のブームスイング関節（swing_link）を、油圧シリンダで止まっている時のように強く保持させるエディタ用ツール。
//
// 目的: 2026-12-18（f25dca4）に swing_link の ArticulationBody を有効にしたことで、ブームスイングが
//       物理的に動くようになった。ところが xDrive は仮置きの「ばね 10,000 N·m/rad・減衰 500」のままで、
//       旋回の加減速で 3.7 Hz 前後で揺れ（10°/s 旋回で振れ幅 1.8°）、掘削→旋回では 3.7° ずれていた
//       （2026-12-21、Tb20eMotionTest "_swing"・Tb20eDigSwingTest "_digswing_cycles2_legacy" で測定）。
//       実機はスイングシリンダの油が閉じ込められて止まるので、ほかの関節の中立保持（Tb20eLeverController の
//       neutralHoldStiffness 200,000）と同じ剛性で目標角 0° に保持し、揺れが残らないよう減衰も強める。
//       ブームスイングの操作はまだ実装しないので、保持の目標角は 0°（ブーム正面）に固定する。
// 結果（2026-12-21、適用前→後）: 旋回 10°/s の最大の振れ 0.97°→0.06°。掘削あり（描画ありのバッチ実行）の
//       _digswing_cycles2_legacy の最大のずれ 3.7°→0.45〜0.61°。車体ヨーの衝撃（掘削中・停止後の土の戻し）は前後とも出る。
//       （上の 8.4° と、最初に書いた「衝撃 1/5→0/5」は -nographics で掘削が動いていない時の値だったので訂正した。）
// 使い方（Editor を閉じた状態で）:
//   Unity -batchmode -nographics -quit -projectPath <OperaSim-PhysX> \
//         -executeMethod Tb20eBoomSwingHoldSetup.ApplyToScenes -logFile <log>
// 副作用: SimpleScene と HttpScene の swing_link の xDrive（stiffness・damping・target・targetVelocity・driveType）を
//         書き換えて保存する。forceLimit（16,000 N·m）と可動範囲（−49〜78°）は変えない。何度実行しても同じ値になる。
//         変更前後の値を <一時フォルダ>/tb20e_unity_bridge/boom_swing_hold_setup.txt に書く。
using System.IO;
using System.Text;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

public static class Tb20eBoomSwingHoldSetup
{
    static readonly string[] Scenes = {"Assets/Scenes/SimpleScene.unity", "Assets/Scenes/HttpScene.unity"};

    // 保持の位置ゲイン [N·m/rad]。Unity の ArticulationDrive は角度を度で受けるが、PhysX へはラジアンで渡るので
    // ばね・減衰はラジアン単位になる（12-14 の押し付け試験で減衰について確認済み）。ほかの関節の中立保持と同じ値。
    // 掘削の横荷重（修正前のずれ 8.4° × 10,000 ≒ 1.5 kN·m）でも 0.5° 以内に収まる。
    const float HoldStiffness = 200000f;

    // 減衰 [N·m·s/rad]。ブームスイング軸まわりの慣性は、作業機をたたんだ姿勢で約 18 kg·m²（修正前の固有振動
    // 3.7 Hz とばね 10,000 から逆算）、伸ばした姿勢では数倍になる。臨界減衰 2√(k·I) は I=18 で約 3,800、
    // I=100 で約 8,900 なので、伸ばした姿勢でも振動しない（減衰比 1 以上）よう 20,000 にする。
    // 外力で押された時に元へ戻る時定数は 減衰/ばね = 0.1 s。
    const float HoldDamping = 20000f;

    /// <summary>バッチモード用。SimpleScene と HttpScene の両方に適用して保存する。</summary>
    public static void ApplyToScenes()
    {
        var report = new StringBuilder();
        try
        {
            foreach (var scene in Scenes)
            {
                EditorSceneManager.OpenScene(scene, OpenSceneMode.Single);
                report.AppendLine("== " + scene);
                Apply(report);
                EditorSceneManager.SaveScene(EditorSceneManager.GetActiveScene());
            }
        }
        finally
        {
            var dir = Path.Combine(Path.GetTempPath(), "tb20e_unity_bridge");
            Directory.CreateDirectory(dir);
            File.WriteAllText(Path.Combine(dir, "boom_swing_hold_setup.txt"), report.ToString());
            Debug.Log("Tb20eBoomSwingHoldSetup:\n" + report);
        }
    }

    /// <summary>
    /// 開いているシーンの swing_link の xDrive を保持用の値にする。
    /// バッチモードで PhysX のリンクが未生成の時はプロパティの setter が落ちることがある（Tb20ePhysicsCalibration の注記）
    /// ため、SerializedObject 経由で書く。HttpScene ではプレハブの上書きとして保存される。
    /// </summary>
    static void Apply(StringBuilder report)
    {
        var lever = Object.FindObjectOfType<Tb20eLeverController>();
        Transform link = null;
        if (lever != null)
            foreach (var t in lever.GetComponentsInChildren<Transform>(true))
                if (t.name == "swing_link") { link = t; break; }
        var body = link != null ? link.GetComponent<ArticulationBody>() : null;
        if (body == null)
        {
            report.AppendLine("swing_link の ArticulationBody が見つからない（スキップ）");
            return;
        }
        var so = new SerializedObject(body);
        var drive = so.FindProperty("m_XDrive");
        report.AppendLine($"before: stiffness={drive.FindPropertyRelative("stiffness").floatValue} " +
                          $"damping={drive.FindPropertyRelative("damping").floatValue} " +
                          $"forceLimit={drive.FindPropertyRelative("forceLimit").floatValue} " +
                          $"target={drive.FindPropertyRelative("target").floatValue} enabled={so.FindProperty("m_Enabled").boolValue}");
        drive.FindPropertyRelative("stiffness").floatValue = HoldStiffness;
        drive.FindPropertyRelative("damping").floatValue = HoldDamping;
        drive.FindPropertyRelative("target").floatValue = 0f;
        drive.FindPropertyRelative("targetVelocity").floatValue = 0f;
        drive.FindPropertyRelative("driveType").intValue = (int)ArticulationDriveType.Force;
        so.ApplyModifiedPropertiesWithoutUndo();
        EditorUtility.SetDirty(body);
        report.AppendLine($"after:  stiffness={HoldStiffness} damping={HoldDamping} target=0 driveType=Force");
    }
}
