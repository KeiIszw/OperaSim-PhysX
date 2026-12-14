// SimpleScene と HttpScene の body_imu に、車体ロール角・ピッチ角の Float64 配信を追加するエディタ用ツール。
//
// 目的: 上部旋回体の傾き緊急停止（scratch_hci_bridge の tilt_stop）で、実機（imu_to_angle_publisher.py）と
//       同じトピック名（/TB20e_0/current_body_roll_angle, /TB20e_0/current_body_pitch_angle）・
//       同じ単位（degree）で車体姿勢を配信できるようにする。
// 使い方（Unity Editor を閉じた状態で）:
//   Unity -batchmode -nographics -quit -projectPath <OperaSim-PhysX> \
//         -executeMethod Tb20eBodyTiltPublishers.ApplyToScenes -logFile <log>
//   メニュー「Tools/TB20e/車体ロール・ピッチ配信を追加」からも実行できる（今開いているシーンが対象）。
// 副作用: SimpleScene と HttpScene の body_imu に ConfigurableIMUPublisher を2つ追加（既存があれば更新）して保存する。
//         既存の旋回角用 ConfigurableIMUPublisher や質量・駆動設定は変更しない。何度実行しても同じ結果になる。
//         出力ログを <一時フォルダ>/tb20e_unity_bridge/body_tilt_publishers.txt に書く。

using System.IO;
using System.Linq;
using System.Text;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;

public static class Tb20eBodyTiltPublishers
{
    static readonly string[] Scenes =
    {
        "Assets/Scenes/SimpleScene.unity",
        "Assets/Scenes/HttpScene.unity",
    };

    const string RollTopicName = "/TB20e_0/current_body_roll_angle";
    const string PitchTopicName = "/TB20e_0/current_body_pitch_angle";
    const float SensorFrequencyHz = 200.0f;

    /// <summary>バッチモード用。SimpleScene と HttpScene に適用して保存する。</summary>
    public static void ApplyToScenes()
    {
        var report = new StringBuilder();
        try
        {
            foreach (var scene in Scenes)
            {
                EditorSceneManager.OpenScene(scene, OpenSceneMode.Single);
                report.AppendLine("== " + scene);
                ApplyToOpenScene(report);
                EditorSceneManager.SaveOpenScenes();
                report.AppendLine("saved " + scene);
            }
            WriteReport(report);
        }
        catch (System.Exception ex)
        {
            report.AppendLine("ERROR: " + ex);
            WriteReport(report);
            if (Application.isBatchMode) EditorApplication.Exit(1);
            throw;
        }
    }

    /// <summary>メニュー実行用。現在開いているシーンの body_imu にロール・ピッチ配信を追加する。</summary>
    [MenuItem("Tools/TB20e/車体ロール・ピッチ配信を追加")]
    public static void ApplyToCurrentScene()
    {
        var report = new StringBuilder();
        report.AppendLine("== current scene: " + EditorSceneManager.GetActiveScene().path);
        ApplyToOpenScene(report);
        WriteReport(report);
    }

    static void ApplyToOpenScene(StringBuilder report)
    {
        var controller = Object.FindObjectOfType<Tb20eLeverController>(true);
        if (controller == null)
            throw new System.InvalidOperationException("Tb20eLeverController が見つからない");

        var root = controller.transform.root;
        var bodyImu = FindDeep(root, "body_imu");
        if (bodyImu == null)
            throw new System.InvalidOperationException("body_imu が見つからない");

        var existing = bodyImu.GetComponents<ConfigurableIMUPublisher>();
        report.AppendLine($"body_imu worldRot={bodyImu.rotation.eulerAngles}, forward={bodyImu.forward}, up={bodyImu.up}, existingCount={existing.Length}");

        EnsureAnglePublisher(
            bodyImu, existing,
            topicName: RollTopicName,
            axis: ConfigurableIMUPublisher.EulerAngleAxis.Roll,
            invertRoll: false,
            invertPitch: false,
            report: report);

        // ピッチ符号は実機（imu_to_angle_publisher.py の boom_b = boom_v - body_pitch）および
        // ROS FLU 規約（前傾が正、前側が浮く後傾が負）に合わせるため反転しない。
        EnsureAnglePublisher(
            bodyImu, bodyImu.GetComponents<ConfigurableIMUPublisher>(),
            topicName: PitchTopicName,
            axis: ConfigurableIMUPublisher.EulerAngleAxis.Pitch,
            invertRoll: false,
            invertPitch: false,
            report: report);

        // Unity Editor 上で mountRotationOffsetEuler=(0, -90, 0) を掛けた初期 ROS FLU クォータニオンを出力する。
        var mountedRot = bodyImu.rotation * Quaternion.Euler(0.0f, -90.0f, 0.0f);
        var flu = mountedRot.To<FLU>();
        report.AppendLine($"initial mounted FLU quat=({flu.x:0.####}, {flu.y:0.####}, {flu.z:0.####}, {flu.w:0.####})");
    }

    /// <summary>指定トピック/軸用の ConfigurableIMUPublisher を1つ確保し、設定を揃える（べき等）。</summary>
    static void EnsureAnglePublisher(
        Transform bodyImu,
        ConfigurableIMUPublisher[] existing,
        string topicName,
        ConfigurableIMUPublisher.EulerAngleAxis axis,
        bool invertRoll,
        bool invertPitch,
        StringBuilder report)
    {
        var comp = existing.FirstOrDefault(p =>
            p != null && (p.selectedEulerAngleTopicName == topicName
                          || (!p.publishImuMessage && p.publishSelectedEulerAngle && p.selectedEulerAngleAxis == axis)));

        bool created = comp == null;
        if (created)
            comp = Undo.AddComponent<ConfigurableIMUPublisher>(bodyImu.gameObject);
        else
            Undo.RecordObject(comp, "Configure TB20e body tilt publisher");

        comp.topicName = "/TB20e/body/imu";
        comp.frameID = "";
        comp.sensorFrequency = SensorFrequencyHz;
        comp.publishImuMessage = false;
        comp.publishSelectedEulerAngle = true;
        comp.selectedEulerAngleTopicName = topicName;
        comp.selectedEulerAngleAxis = axis;
        comp.publishSelectedEulerAngleInDegrees = true;
        comp.wrapSelectedEulerAngleToSignedRange = true;
        comp.invertEulerRollSign = invertRoll;
        comp.invertEulerPitchSign = invertPitch;
        comp.invertEulerYawSign = false;
        comp.mountedObject = bodyImu;
        // 重力基準の車体傾きを測るため、body_imu_criteria（Parent）ではなく World 基準にする。
        // body_link/body_imu は車体前方（+Z）に対して Y=+90° 回転して取り付けられているため、
        // -90° 補正して ROS FLU の +X（ロール軸）を機体前方、+Y（ピッチ軸）を機体左向きに揃える。
        comp.referenceParent = null;
        comp.mountPositionOffset = Vector3.zero;
        comp.mountRotationOffsetEuler = new Vector3(0.0f, -90.0f, 0.0f);
        comp.vectorOutputFrame = ConfigurableIMUPublisher.VectorFrame.ImuLocal;
        comp.orientationOutputFrame = ConfigurableIMUPublisher.OrientationFrame.World;
        comp.removeGravityFromAcceleration = false;

        EditorUtility.SetDirty(comp);
        report.AppendLine($"{(created ? "added" : "updated")} {topicName} (axis={axis}, deg=true, frame=World, invertRoll={invertRoll}, invertPitch={invertPitch})");
    }

    static Transform FindDeep(Transform root, string name)
    {
        foreach (var t in root.GetComponentsInChildren<Transform>(true))
            if (t.name == name) return t;
        return null;
    }

    static void WriteReport(StringBuilder report)
    {
        var dir = Path.Combine(Path.GetTempPath(), "tb20e_unity_bridge");
        Directory.CreateDirectory(dir);
        File.WriteAllText(Path.Combine(dir, "body_tilt_publishers.txt"), report.ToString());
        Debug.Log("Tb20eBodyTiltPublishers:\n" + report);
    }
}
