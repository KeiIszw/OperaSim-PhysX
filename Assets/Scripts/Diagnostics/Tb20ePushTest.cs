// TB20e のブームを硬い面へ押し付けたときの、車体の傾きとブーム駆動力を記録する診断用の試験。
//
// 目的: 「土が硬いのにバケットを下へ押すと車体が持ち上がるはず」という実機の挙動が、
//       シミュレータで再現されるかを確かめる。質量・駆動力の見直し前後を同じ手順で比べる。
// 起動: エディタの Tb20ePushTestRunner が <一時フォルダ>/tb20e_unity_bridge/push_test_request に
//       ラベルを書いてから Play を始めると、シーン読込後にこの部品が自動で作られる。
//       要求ファイルがない通常の Play では何もしない。
// 手順: 2 s 待つ → アームを最大4 s 動かして刃先を前へ出す（初期姿勢ではバケットが車体側へ折れていて、
//       ブームを下げると地面より先に自分の車体へ当たるため）→ バケット刃先の 0.35 m 下に動かない箱（硬い面）を置く
//       → ブーム下げレバー 100% を 8 s（刃先が箱に届いた後は押し付けになる）→ レバー 0 で 2 s → 終了。
//       ブームは初期姿勢で上限（関節角0°）にあるため、上げ段は設けない。
// ラベルの指定: "_ground" で終わる → 箱を地表のすぐ上（3 m 四方）に置く。
//       "_folded" を含む → アームを伸ばさず、折りたたんだ姿勢のままブームを下げる。
//       "_nobox" を含む → 箱を置かない。刃先の下に置く箱は、折りたたみ姿勢では機体と重なって出現し、
//       めり込みの押し戻しで機体が跳ねる（2026-12-14 に確認）ので、その姿勢では "_nobox" と組み合わせる。
//       "_armonly"・"_drive"・"_swing"・"_passive" を含む → この試験ではなく Tb20eMotionTest（アームだけ・走行・
//       旋回の試験、記録だけ）を作る。"_digswing" を含む → Tb20eDigSwingTest（掘削してから旋回）を作る。
//       "_edgedig" を含む → Tb20eEdgeDigTest（背面・刃先を押し付けて掘れ方を比べる）を作る。
// 出力: <一時フォルダ>/tb20e_unity_bridge/push_test_<ラベル>.csv（物理更新ごと）と
//       push_test_<ラベル>.summary.txt。終了時に push_test_done を書き、バッチモードならエディタを終了する。
// 注意: ROS からのレバー指令の代わりに、Tb20eLeverController の内部フィールドへ直接レバー量を入れる。
//       ROS の通信は試験に使わない（つながらない旨のエラーはログに出るが無視してよい）。
using System.Globalization;
using System.IO;
using System.Text;
using UnityEngine;

public class Tb20ePushTest : MonoBehaviour
{
    static readonly string BridgeDir = Path.Combine(Path.GetTempPath(), "tb20e_unity_bridge");
    static string RequestPath => Path.Combine(BridgeDir, "push_test_request");
    static string DonePath => Path.Combine(BridgeDir, "push_test_done");

    // 各段の長さ [s]。下げ8 s は、全速下げで刃先が約0.1 m/s 下がる（変更前の初回試験の実測）ので
    // 箱まで約3.5 s、その後4 s 以上押し付けが続くように取った。
    const float SettleSeconds = 2.0f;
    const float ReachSeconds = 4.0f;
    const float PushSeconds = 8.0f;
    // 刃先を前へ出す目標の水平距離 [m]（車体の中心から）。ブームを下げても車体に当たらない距離。
    const float TargetReachMeters = 2.2f;
    // アームの向きの見極めに使う時間 [s]。この間に刃先が車体へ近づいたら、逆向きに切り替える。
    const float ArmProbeSeconds = 0.3f;
    const float ReleaseSeconds = 2.0f;
    // 刃先から箱の上面までの距離 [m]。
    const float BoxGapMeters = 0.35f;
    // 地形にめり込まないよう、箱の上面を地表より最低これだけ上に置く [m]。
    const float AboveTerrainMeters = 0.05f;
    // Unity の Tb20eLeverController へ直接入れる場合、負のレバーがブーム下げ（関節角が増え刃先が下がる）。
    // ROS 側の記録（dig_02）では正がブーム下げだったので、ROS→Unity の間で符号が反転している。
    const float BoomDownLever = -100.0f;

    string label;
    Tb20eLeverController controller;
    Rigidbody chassis;
    Transform tip, frontWheel, rearWheel;
    ArticulationBody boom;
    Quaternion chassisStartRotation;
    float frontWheelStartY, rearWheelStartY, chassisStartY;
    float startTime;
    GameObject box;
    StringBuilder csv;
    float maxTiltDeg, maxFrontLift, maxBoomDrive;
    float boomDownLever = BoomDownLever;
    bool reachDone, armSignChecked, foldedStart;
    float reachEndTime, reachAtStart = -1, armSign = 1;

    /// <summary>要求ファイルがある時だけ、シーン読込後に試験用の部品を作る。</summary>
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void CreateIfRequested()
    {
        if (!File.Exists(RequestPath)) return;
        var requestedLabel = File.ReadAllText(RequestPath).Trim();
        File.Delete(RequestPath);
        if (string.IsNullOrEmpty(requestedLabel)) requestedLabel = "run";
        // 土の粒が接地後にどれだけ転がるか・バケットから落ちるかの試験（Tb20eSoilRollTest）。
        if (requestedLabel.Contains("_soilroll"))
        {
            new GameObject("Tb20eSoilRollTest").AddComponent<Tb20eSoilRollTest>().label = requestedLabel;
            return;
        }
        // 刃先から入らないと掘れないことの試験（Tb20eEdgeDigTest）も同じ起動役から流す。
        if (requestedLabel.Contains("_edgedig"))
        {
            new GameObject("Tb20eEdgeDigTest").AddComponent<Tb20eEdgeDigTest>().label = requestedLabel;
            return;
        }
        // 掘削後の旋回の試験（Tb20eDigSwingTest）も同じ起動役から流す。"_swing" を含むので先に振り分ける。
        if (requestedLabel.Contains("_digswing"))
        {
            new GameObject("Tb20eDigSwingTest").AddComponent<Tb20eDigSwingTest>().label = requestedLabel;
            return;
        }
        // アームだけ・走行の試験は同じ起動役（Tb20ePushTestRunner）から流すので、ラベルで振り分ける。
        if (requestedLabel.Contains("_armonly") || requestedLabel.Contains("_drive") || requestedLabel.Contains("_swing")
            || requestedLabel.Contains("_passive") || requestedLabel.Contains("_idle"))
        {
            Tb20eMotionTest.RevertToWheelsIfRequested(requestedLabel);
            new GameObject("Tb20eMotionTest").AddComponent<Tb20eMotionTest>().label = requestedLabel;
            return;
        }
        var go = new GameObject("Tb20ePushTest");
        go.AddComponent<Tb20ePushTest>().label = requestedLabel;
    }

    void Start()
    {
        // 1. 対象の部品を名前で探す（シーンの階層は Tb20ePhysicsAudit の書き出しで確認したもの）
        controller = FindObjectOfType<Tb20eLeverController>();
        chassis = controller.GetComponent<Rigidbody>();
        boom = controller.boom.targetArticulationBody;
        tip = FindDeep(controller.transform, "Tip");
        frontWheel = FindDeep(controller.transform, "left_fornt_wheel_link");
        rearWheel = FindDeep(controller.transform, "left_rear_wheel_link");
        // ラベルに "_folded" を含む時は、アームを伸ばさず折りたたんだままブームを下げる。
        if (label.Contains("_folded")) foldedStart = true;
        // ラベルに "_lever<%>" がある時は、そのレバー量でブームを押し付ける（既定は全開 -100）。
        var lm = System.Text.RegularExpressions.Regex.Match(label, @"_lever(-?\d+(?:\.\d+)?)");
        if (lm.Success && float.TryParse(lm.Groups[1].Value, NumberStyles.Float, CultureInfo.InvariantCulture, out float lv))
            boomDownLever = -Mathf.Abs(lv);
        chassisStartRotation = chassis.rotation;
        frontWheelStartY = frontWheel.position.y;
        rearWheelStartY = rearWheel.position.y;
        startTime = Time.time;
        csv = new StringBuilder("t,phase,lever,boom_deg,boom_vel_degps,boom_drive,boom_joint_force,tilt_deg,pitch_deg,roll_deg,front_wheel_dy,rear_wheel_dy,tip_y,box_top_y,chassis_dy,reach_m,arm_deg,arm_vel_degps,arm_drive,arm_lever,bucket_deg\n");
        chassisStartY = chassis.position.y;
        Debug.Log($"Tb20ePushTest[{label}]: start, chassis mass={chassis.mass}");
    }

    void FixedUpdate()
    {
        float t = Time.time - startTime;
        // 2. 時間で段を切り替え、その段のレバー量をブームへ入れる
        string phase; float lever;
        if (t < SettleSeconds) { phase = "settle"; lever = 0; }
        else if (foldedStart && !reachDone) { reachDone = true; reachEndTime = t; phase = "push"; lever = 0; }
        else if (!reachDone && t < SettleSeconds + ReachSeconds) { phase = "reach"; lever = 0; StepReach(t - SettleSeconds); }
        else
        {
            if (!reachDone) { reachDone = true; reachEndTime = t; SetLever(controller.arm, 0); }
            float tp = t - reachEndTime;
            if (tp < PushSeconds) { phase = "push"; lever = boomDownLever; PlaceBoxOnce(); }
            else if (tp < PushSeconds + ReleaseSeconds) { phase = "release"; lever = 0; }
            else { Finish(); return; }
        }
        SetLever(controller.boom, lever);
        if (phase != "reach") SetLever(controller.arm, 0);

        // 3. 車体の傾きは開始時の姿勢に対する回転で測る（ピッチは車体の左右軸まわり）
        var relative = Quaternion.Inverse(chassisStartRotation) * chassis.rotation;
        var euler = relative.eulerAngles;
        float tilt = Vector3.Angle(chassis.transform.up, chassisStartRotation * Vector3.up);
        float frontDy = frontWheel.position.y - frontWheelStartY;
        float rearDy = rearWheel.position.y - rearWheelStartY;
        float drive = boom.driveForce.dofCount > 0 ? boom.driveForce[0] : float.NaN;
        float jointForce = boom.jointForce.dofCount > 0 ? boom.jointForce[0] : float.NaN;
        if (phase == "push")
        {
            maxTiltDeg = Mathf.Max(maxTiltDeg, tilt);
            maxFrontLift = Mathf.Max(maxFrontLift, Mathf.Max(frontDy, rearDy));
            maxBoomDrive = Mathf.Max(maxBoomDrive, Mathf.Abs(drive));
        }
        csv.AppendLine(string.Join(",", F(t), phase, F(lever), F(boom.jointPosition[0] * Mathf.Rad2Deg),
            F(boom.jointVelocity[0] * Mathf.Rad2Deg), F(drive), F(jointForce), F(tilt), F(Signed(euler.z)),
            F(Signed(euler.x)), F(frontDy), F(rearDy), F(tip.position.y),
            box ? F(box.transform.position.y + box.transform.localScale.y / 2) : "", F(chassis.position.y - chassisStartY), F(HorizontalReach()),
            F(controller.arm.targetArticulationBody.jointPosition[0] * Mathf.Rad2Deg),
            F(controller.arm.targetArticulationBody.jointVelocity[0] * Mathf.Rad2Deg),
            F(controller.arm.targetArticulationBody.driveForce[0]), F(controller.arm.latestLeverInput),
            F(controller.bucket.targetArticulationBody.jointPosition[0] * Mathf.Rad2Deg)));
    }

    /// <summary>アームで刃先を前へ出す。最初の短い時間で向きを確かめ、近づくなら逆向きにする。</summary>
    void StepReach(float elapsed)
    {
        float reach = HorizontalReach();
        if (elapsed < ArmProbeSeconds) { if (elapsed == 0 || reachAtStart < 0) reachAtStart = reach; SetLever(controller.arm, armSign * 100); return; }
        // 1 cm 以上遠ざからなければ逆向きにする（可動域の端に当たっていると、近づきも遠ざかりもしない）。
        if (!armSignChecked) { armSignChecked = true; if (reach < reachAtStart + 0.01f) armSign = -armSign; }
        if (reach >= TargetReachMeters) { reachDone = true; reachEndTime = Time.time - startTime; SetLever(controller.arm, 0); return; }
        SetLever(controller.arm, armSign * 100);
    }

    /// <summary>車体の中心から刃先までの水平距離 [m]。</summary>
    float HorizontalReach()
    {
        var d = tip.position - chassis.position; d.y = 0; return d.magnitude;
    }

    /// <summary>ROS の指令を受けた時と同じ内部状態にして、レバー量を入れる（タイムアウトさせない）。</summary>
    static void SetLever(Tb20eLeverController.LeverAxis axis, float lever)
    {
        axis.latestLeverInput = lever;
        axis.lastMessageTime = Time.timeAsDouble;
        axis.hasReceivedMessage = true;
    }

    /// <summary>押し付け段の最初に1回だけ、刃先の下へ動かない箱を置く（Rigidbody なし＝静的な硬い面）。</summary>
    void PlaceBoxOnce()
    {
        // "_nobox" を含む時は箱を置かない（箱が機体と重なって出現する影響を切り分けるため）。
        if (box || label.Contains("_nobox")) return;
        // ラベルが "_ground" で終わる時は、地表のすぐ上に広い箱を置いて「硬い地面」を再現する。
        // それ以外は刃先の BoxGapMeters 下に置く（刃先がすぐ当たるので、押し付けの時間を長く取れる）。
        bool atGround = label.EndsWith("_ground");
        var terrain = Terrain.activeTerrain;
        float ground = terrain ? terrain.SampleHeight(tip.position) + terrain.transform.position.y : tip.position.y - BoxGapMeters;
        float top = atGround ? ground + AboveTerrainMeters : Mathf.Max(tip.position.y - BoxGapMeters, ground + AboveTerrainMeters);
        float width = atGround ? 3.0f : 1.5f;
        box = GameObject.CreatePrimitive(PrimitiveType.Cube);
        box.name = "PushTestHardFloor";
        box.transform.localScale = new Vector3(width, 0.3f, width);
        box.transform.position = new Vector3(tip.position.x, top - 0.15f, tip.position.z);
    }

    void Finish()
    {
        if (csv == null) return;
        Directory.CreateDirectory(BridgeDir);
        File.WriteAllText(Path.Combine(BridgeDir, $"push_test_{label}.csv"), csv.ToString());
        var summary = $"label={label} chassis_mass={chassis.mass} max_tilt_deg={F(maxTiltDeg)} " +
                      $"max_wheel_lift_m={F(maxFrontLift)} max_boom_drive={F(maxBoomDrive)}";
        File.WriteAllText(Path.Combine(BridgeDir, $"push_test_{label}.summary.txt"), summary + "\n");
        File.WriteAllText(DonePath, label);
        Debug.Log("Tb20ePushTest: " + summary);
        csv = null;
        enabled = false;
#if UNITY_EDITOR
        // バッチモードでは Play 終了後のエディタ側の待ちが動かないことがあったので、ここで直接終了する。
        if (Application.isBatchMode) UnityEditor.EditorApplication.Exit(0);
#endif
    }

    static Transform FindDeep(Transform root, string name)
    {
        foreach (var t in root.GetComponentsInChildren<Transform>(true))
            if (t.name == name) return t;
        return null;
    }

    static float Signed(float degrees) => degrees > 180 ? degrees - 360 : degrees;
    static string F(float v) => v.ToString("0.#####", CultureInfo.InvariantCulture);
}
