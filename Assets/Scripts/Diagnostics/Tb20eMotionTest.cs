// TB20e の「アームだけを動かした時の車体の傾き」と「走行（前進・その場旋回）の速さ」を測る診断用の試験。
//
// 目的: 実機ではアームを伸ばし引きしただけでは車体は傾かない（履帯が地面に接したまま）。シミュレータで
//       前へ傾く原因（サスペンションの沈み、接地の前後範囲、重心）を数値で示し、履帯の当たり判定を
//       足す前後で同じ手順を比べる。走行は、履帯の当たり判定に替えても ROS の走行指令で前進・旋回できるかを見る。
// 起動: 押し付け試験と同じく、Tb20ePushTestRunner が要求ファイルにラベルを書いて Play を始める。
//       Tb20ePushTest.CreateIfRequested がラベルを見て、"_armonly" か "_drive" を含む時はこの部品を作る。
//       例: Unity -batchmode -nographics -projectPath <OperaSim-PhysX> -executeMethod Tb20ePushTestRunner.Run \
//             -pushTestLabel before_armonly -logFile <log>
// 手順:
//   "_armonly": 2 s 待つ →（"_mid" を含む時だけ、ブーム下げ全開 1.5 s で作業機を低くしてから 1 s 待つ）
//               → アームを伸ばす（レバー −100%）6 s → 引く（+100%）6 s → レバー 0 で 2 s。ブームは動かさない。
//               伸び縮みは記録の reach_m（車体中心から刃先までの水平距離）でも確かめられる。
//   "_drive":   2 s 待つ → 前進 0.5 m/s を 6 s → 停止 2 s → その場旋回 0.5 rad/s（左回り）を 6 s → 停止 2 s。
//               指令は DiffDriveController が ROS の /<ns>/tracks/cmd_vel を受けた時と同じ処理（ExecuteTwist）へ渡す。
//   "_swing":   2 s 待つ → 旋回レバー 50%（10°/s。回帰試験の guard と同じ速さ）で 40° 回したらレバー 0 → 4 s 保つ。
//               レバーを戻した後の行き過ぎと、下部走行体（車体）のヨーの回り方を見る。
//   "_passive": レバー・走行指令に一切触れず、PassiveSeconds の間、傾きと旋回角だけを記録する
//               （ROS の bringup から操作している最中の比較用。画面ありの Unity で使う）。
//   "_wheels" を併せて付けると、Play 開始時に履帯の当たり判定を外して車輪（WheelCollider）に戻し、
//               車体の重心も自動計算に戻す（Tb20eCrawlerSetup を当てる前と同じ接地で比べるため）。
// 出力: <一時フォルダ>/tb20e_unity_bridge/motion_test_<ラベル>.csv（物理更新ごと）と
//       motion_test_<ラベル>.summary.txt。どの試験でも、ブームスイング関節（swing_link。操作は未実装で
//       中立保持のみ）の角度を記録し、待機終了後の最大の振れ・振れ幅・最後 1 s の振れ幅を要約に書く。終了時に push_test_done を書き、バッチモードならエディタを終了する。
// 注意: ROS の通信は使わない（つながらない旨のエラーはログに出るが無視してよい）。
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Reflection;
using System.Text;
using RosMessageTypes.Geometry;
using UnityEngine;

public class Tb20eMotionTest : MonoBehaviour
{
    static readonly string BridgeDir = Path.Combine(Path.GetTempPath(), "tb20e_unity_bridge");

    // 各段の長さ [s]。アームは全速（約 30〜50°/s）で可動域 123° を端から端まで動かせる長さにした。
    const float SettleSeconds = 2.0f;
    const float BoomLowerSeconds = 1.5f;
    const float BoomRestSeconds = 1.0f;
    const float ArmStrokeSeconds = 6.0f;
    const float HoldSeconds = 2.0f;
    // 走行の指令。0.5 m/s は実機の 1 速（2.1 km/h ＝ 0.58 m/s、出典は Tb20eCrawlerTracks.cs の冒頭）より少し遅い値、
    // 旋回 0.5 rad/s は Scratch の左右クローラ ±0.5 を入れた時の指令（scratch_hci_bridge の command_state.py の換算）。
    const float DriveSpeed = 0.5f;
    const float TurnRate = 0.5f;
    const float DriveSeconds = 6.0f;
    const float StopSeconds = 2.0f;
    // 速さは各段の後半この秒数の平均を取る（走り出しの加速を除くため）。
    const float SteadyWindowSeconds = 3.0f;
    // ブーム下げは Tb20eLeverController へ直接入れると負のレバー（Tb20ePushTest と同じ約束）。
    const float BoomDownLever = -100.0f;
    // 旋回試験: 回帰試験の guard が 10°/s で 40° 回した時に行き過ぎが出たので、同じ条件にする。
    const float SwingTargetDeg = 40.0f;
    const float SwingSpeedDegPerSecond = 10.0f;
    const float SwingTimeoutSeconds = 8.0f;
    // 記録だけのモードの長さ [s]。ROS 側の操作を1回流すのに足りる長さ。
    const float PassiveSeconds = 300.0f;
    // 無操作静止試験の長さ [s]。車体のドリフト・揺れとブレード下がりを確認する。
    const float IdleSeconds = 10.0f;
    // アームを伸ばすレバー（ArmOnlyPhase の説明を参照）。
    const float ArmExtendLever = -100.0f;

    public string label = "run";

    Tb20eLeverController controller;
    DiffDriveController drive;
    MethodInfo executeTwist;
    FieldInfo odomField;
    Rigidbody chassis;
    Tb20eBalanceProbe probe;
    Transform tip, frontWheel, rearWheel;
    float startTime, frontWheelStartY, rearWheelStartY, chassisStartY, groundY;
    bool armOnly, lowerBoomFirst, swingTest, passive, idleTest;
    ArticulationBody bladeBody;
    Vector3 chassisStartPos;
    float idleMaxDriftM, idleMaxTiltDeg, idleMaxYawDeg, bladeMinDeg = float.MaxValue, bladeMaxDeg = float.MinValue, bladeFinalDeg;
    // 旋回試験の状態: 開始時の旋回角・車体ヨー [deg]、レバーを戻した時刻と角度、戻した後の最大の行き過ぎ
    float swingStartDeg, chassisYawStartDeg, swingReleaseTime = -1, swingAtRelease, swingMaxAfterRelease;
    // ブームスイング（swing_link）の保持の確かめ用: 待機終了時の角度を基準にした最大の振れ・最小最大と、
    // 最後 1 s の最小最大（揺れが収まらずに残っているかを見る）[deg]
    ArticulationBody boomSwingBody;
    float boomSwingRefDeg = float.NaN, boomSwingMaxDevDeg, boomSwingMinDeg = float.MaxValue, boomSwingMaxDeg = float.MinValue;
    readonly Queue<(float t, float deg)> boomSwingRecent = new Queue<(float, float)>();
    StringBuilder csv;
    // 要約用: 待機終了時の値と、動作中の最大・最小
    bool settleCaptured;
    float pitchAtSettle, comAtSettle, minPitch = float.MaxValue, maxPitch = float.MinValue, minCom = float.MaxValue, maxCom = float.MinValue;
    string settleSnapshot = "";
    // 走行の速さを段ごとに積算する（段名 → 合計と数）
    readonly Dictionary<string, (double speed, double yaw, double odomV, double odomW, double lateral, int n)> steady =
        new Dictionary<string, (double, double, double, double, double, int)>();

    /// <summary>
    /// ラベルに "_wheels" を含む時だけ、接地を履帯から車輪へ戻す（比較用）。各部品の Start より前に呼ぶこと
    /// （DiffDriveController.Start が crawlerTracks を見て車輪の準備を省くため）。Tb20ePushTest.CreateIfRequested
    /// （AfterSceneLoad＝Start より前）から、この部品を作る前に呼ばれる。AddComponent すると Awake が
    /// label の代入より先に走るので、Awake では判定できない。
    /// </summary>
    public static void RevertToWheelsIfRequested(string requestedLabel)
    {
        if (!requestedLabel.Contains("_wheels")) return;
        var lever = FindObjectOfType<Tb20eLeverController>();
        var crawler = lever.GetComponent<Tb20eCrawlerTracks>();
        if (crawler != null)
        {
            foreach (var c in crawler.leftTrack) c.enabled = false;
            foreach (var c in crawler.rightTrack) c.enabled = false;
            crawler.enabled = false;
        }
        var diffDrive = lever.GetComponent<DiffDriveController>();
        if (diffDrive != null) diffDrive.crawlerTracks = null;
        foreach (var wheel in lever.GetComponentsInChildren<WheelCollider>(true)) wheel.enabled = true;
        lever.GetComponent<Rigidbody>().automaticCenterOfMass = true;
        Debug.Log("Tb20eMotionTest: 履帯を外して車輪の接地に戻した（比較用）");
    }

    void Start()
    {
        // 1. 対象の部品を探す（Tb20ePushTest と同じ名前）
        controller = FindObjectOfType<Tb20eLeverController>();
        chassis = controller.GetComponent<Rigidbody>();
        drive = controller.GetComponent<DiffDriveController>();
        // ExecuteTwist と odomMessage は外から呼べない（ROS の購読用）ので、試験だけリフレクションで使う。
        executeTwist = typeof(DiffDriveController).GetMethod("ExecuteTwist", BindingFlags.NonPublic | BindingFlags.Instance);
        odomField = typeof(DiffDriveController).GetField("odomMessage", BindingFlags.NonPublic | BindingFlags.Instance);
        probe = new Tb20eBalanceProbe(controller);
        tip = FindDeep(controller.transform, "Tip");
        frontWheel = FindDeep(controller.transform, "left_fornt_wheel_link");
        rearWheel = FindDeep(controller.transform, "left_rear_wheel_link");
        armOnly = label.Contains("_armonly");
        swingTest = label.Contains("_swing");
        passive = label.Contains("_passive");
        idleTest = label.Contains("_idle");
        var bladeTf = FindDeep(controller.transform, "blade_link");
        bladeBody = bladeTf != null ? bladeTf.GetComponent<ArticulationBody>() : null;
        var boomSwingTf = FindDeep(controller.transform, "swing_link");
        boomSwingBody = boomSwingTf != null ? boomSwingTf.GetComponent<ArticulationBody>() : null;
        chassisStartPos = chassis.position;
        swingStartDeg = controller.swing.targetArticulationBody.jointPosition[0] * Mathf.Rad2Deg;
        chassisYawStartDeg = chassis.rotation.eulerAngles.y;
        lowerBoomFirst = label.Contains("_mid");
        frontWheelStartY = frontWheel.position.y;
        rearWheelStartY = rearWheel.position.y;
        chassisStartY = chassis.position.y;
        var terrain = Terrain.activeTerrain;
        groundY = terrain ? terrain.SampleHeight(chassis.position) + terrain.transform.position.y : float.NaN;
        startTime = Time.time;
        csv = new StringBuilder("t,phase,arm_lever,boom_lever,cmd_v,cmd_w,pitch_front_down_deg,tilt_deg,com_fwd_m,com_above_ground_m," +
                                "boom_deg,arm_deg,reach_m,chassis_dy,front_wheel_dy,rear_wheel_dy,fwd_speed_mps,lateral_speed_mps,yaw_rate_ccw_degps,odom_v,odom_w," +
                                "swing_from_start_deg,chassis_yaw_from_start_deg,boom_swing_deg");
        foreach (var w in probe.WheelStates()) csv.Append(",comp_" + w.name);
        csv.AppendLine();
        Debug.Log($"Tb20eMotionTest[{label}]: start, machine mass={probe.MachineMass()}");
    }

    void FixedUpdate()
    {
        if (csv == null) return;
        float t = Time.time - startTime;
        // 2. 時間で段を決め、レバー・走行指令を入れる
        string phase; float armLever = 0, boomLever = 0, cmdV = 0, cmdW = 0;
        float swingLever = 0;
        if (passive || idleTest)
        {
            // ROS の操作や無操作状態を再現するため、レバー・走行指令には何も入れない
            if (t >= (idleTest ? IdleSeconds : PassiveSeconds)) { Finish(); return; }
            phase = idleTest ? "idle" : "passive";
        }
        else
        {
            bool finished = swingTest ? SwingPhase(t, out phase, out swingLever)
                          : armOnly ? ArmOnlyPhase(t, out phase, out armLever, out boomLever)
                          : DrivePhase(t, out phase, out cmdV, out cmdW);
            if (finished) { Finish(); return; }
            SetLever(controller.arm, armLever);
            SetLever(controller.boom, boomLever);
            SetLever(controller.bucket, 0);
            SetLever(controller.swing, swingLever);
            if (!armOnly && !swingTest) SendTwist(cmdV, cmdW);
        }

        // 3. 傾き・重心・速さを記録する
        float pitch = probe.PitchFrontDownDeg();
        float com = probe.ComForwardOfSwingAxis();
        if (phase == "settle")
        {
            // 待機の最後の値を基準にする（置いた直後の沈み込みを除くため）
            pitchAtSettle = pitch; comAtSettle = com;
        }
        else
        {
            if (!settleCaptured) { settleCaptured = true; settleSnapshot = Snapshot(); }
            minPitch = Mathf.Min(minPitch, pitch); maxPitch = Mathf.Max(maxPitch, pitch);
            minCom = Mathf.Min(minCom, com); maxCom = Mathf.Max(maxCom, com);
        }
        Vector3 forward = probe.ForwardWorld();
        Vector3 lateralAxis = Vector3.Cross(Vector3.up, forward).normalized;
        float fwdSpeed = Vector3.Dot(chassis.velocity, forward);
        float lateralSpeed = Vector3.Dot(chassis.velocity, lateralAxis);
        // Unity の y 軸まわりは上から見て時計回りが正なので、ROS の angular.z（左回りが正）に合わせて符号を反転する。
        float yawRate = -chassis.angularVelocity.y * Mathf.Rad2Deg;
        var odom = odomField?.GetValue(drive) as RosMessageTypes.Nav.OdometryMsg;
        double odomV = odom != null ? odom.twist.twist.linear.x : double.NaN;
        double odomW = odom != null ? odom.twist.twist.angular.z : double.NaN;
        AccumulateSteady(phase, t, fwdSpeed, yawRate, odomV, odomW, lateralSpeed);
        if (idleTest)
        {
            Vector3 dp = chassis.position - chassisStartPos;
            dp.y = 0f;
            idleMaxDriftM = Mathf.Max(idleMaxDriftM, dp.magnitude);
            idleMaxTiltDeg = Mathf.Max(idleMaxTiltDeg, probe.TiltFromStartDeg());
            idleMaxYawDeg = Mathf.Max(idleMaxYawDeg, Mathf.Abs(Mathf.DeltaAngle(chassisYawStartDeg, chassis.rotation.eulerAngles.y)));
            if (bladeBody != null && bladeBody.jointPosition.dofCount > 0)
            {
                bladeFinalDeg = bladeBody.jointPosition[0] * Mathf.Rad2Deg;
                bladeMinDeg = Mathf.Min(bladeMinDeg, bladeFinalDeg);
                bladeMaxDeg = Mathf.Max(bladeMaxDeg, bladeFinalDeg);
            }
        }
        float boomSwingDeg = BoomSwingDeg();
        TrackBoomSwing(t, phase, boomSwingDeg);
        var arm = controller.arm.targetArticulationBody;
        var boom = controller.boom.targetArticulationBody;
        csv.Append(string.Join(",", F(t), phase, F(armLever), F(boomLever), F(cmdV), F(cmdW), F(pitch), F(probe.TiltFromStartDeg()), F(com),
            F(probe.MachineCenterOfMass().y - groundY), F(boom.jointPosition[0] * Mathf.Rad2Deg), F(arm.jointPosition[0] * Mathf.Rad2Deg),
            F(HorizontalReach()), F(chassis.position.y - chassisStartY), F(frontWheel.position.y - frontWheelStartY),
            F(rearWheel.position.y - rearWheelStartY), F(fwdSpeed), F(lateralSpeed), F(yawRate), F((float)odomV), F((float)odomW),
            F(SwingFromStartDeg()), F(Mathf.DeltaAngle(chassisYawStartDeg, chassis.rotation.eulerAngles.y)), F(boomSwingDeg)));
        foreach (var w in probe.WheelStates()) csv.Append("," + F(w.compression));
        csv.AppendLine();
    }

    /// <summary>アームだけの試験の段を返す。全段が終わったら true。</summary>
    bool ArmOnlyPhase(float t, out string phase, out float armLever, out float boomLever)
    {
        armLever = 0; boomLever = 0;
        float boomTime = lowerBoomFirst ? BoomLowerSeconds + BoomRestSeconds : 0;
        float armStart = SettleSeconds + boomTime;
        if (t < SettleSeconds) { phase = "settle"; return false; }
        if (t < SettleSeconds + (lowerBoomFirst ? BoomLowerSeconds : 0)) { phase = "boom_lower"; boomLever = BoomDownLever; return false; }
        if (t < armStart) { phase = "boom_rest"; return false; }
        // 初期姿勢のアームは関節角 0°（たたんだ側の限界、可動域 −123〜0°）にあり、Tb20eLeverController へ
        // 直接入れる −100% で伸び、+100% で引く（2026-12-15 の before_armonly で reach_m の増減から確認）。
        if (t < armStart + ArmStrokeSeconds) { phase = "arm_extend"; armLever = ArmExtendLever; return false; }
        if (t < armStart + 2 * ArmStrokeSeconds) { phase = "arm_retract"; armLever = -ArmExtendLever; return false; }
        if (t < armStart + 2 * ArmStrokeSeconds + HoldSeconds) { phase = "hold"; return false; }
        phase = "done"; return true;
    }

    /// <summary>ブームスイング関節の角度 [deg]。関節が無効（リンク未生成）の時は NaN。</summary>
    float BoomSwingDeg() =>
        boomSwingBody != null && boomSwingBody.enabled && boomSwingBody.jointPosition.dofCount > 0
            ? boomSwingBody.jointPosition[0] * Mathf.Rad2Deg : float.NaN;

    /// <summary>
    /// 待機（settle）の最後の角度を基準に、その後の最大の振れと最小最大を更新し、最後 1 s の角度を残す。
    /// 置いた直後の沈み込みで振れた分は保持の良し悪しと別なので、待機中は数えない。
    /// </summary>
    void TrackBoomSwing(float t, string phase, float deg)
    {
        if (float.IsNaN(deg)) return;
        if (phase == "settle") { boomSwingRefDeg = deg; return; }
        if (float.IsNaN(boomSwingRefDeg)) boomSwingRefDeg = deg;
        boomSwingMaxDevDeg = Mathf.Max(boomSwingMaxDevDeg, Mathf.Abs(deg - boomSwingRefDeg));
        boomSwingMinDeg = Mathf.Min(boomSwingMinDeg, deg);
        boomSwingMaxDeg = Mathf.Max(boomSwingMaxDeg, deg);
        boomSwingRecent.Enqueue((t, deg));
        while (boomSwingRecent.Count > 0 && boomSwingRecent.Peek().t < t - 1.0f) boomSwingRecent.Dequeue();
    }

    /// <summary>開始時からの旋回角の変化の大きさ [deg]（回した向きを正）。</summary>
    float SwingFromStartDeg() => Mathf.Abs(controller.swing.targetArticulationBody.jointPosition[0] * Mathf.Rad2Deg - swingStartDeg);

    /// <summary>旋回試験の段を返す。40° 回したらレバーを戻し、戻した後の最大角を記録する。全段が終わったら true。</summary>
    bool SwingPhase(float t, out string phase, out float swingLever)
    {
        swingLever = 0;
        float swing = SwingFromStartDeg();
        if (t < SettleSeconds) { phase = "settle"; return false; }
        if (swingReleaseTime < 0)
        {
            if (swing < SwingTargetDeg && t < SettleSeconds + SwingTimeoutSeconds)
            {
                phase = "swing";
                swingLever = 100f * SwingSpeedDegPerSecond / controller.swing.fullLeverTargetSpeedDegPerSecond;
                return false;
            }
            swingReleaseTime = t; swingAtRelease = swing; swingMaxAfterRelease = swing;
        }
        swingMaxAfterRelease = Mathf.Max(swingMaxAfterRelease, swing);
        phase = "hold";
        return t >= swingReleaseTime + HoldSeconds * 2;
    }

    /// <summary>走行試験の段を返す。全段が終わったら true。</summary>
    bool DrivePhase(float t, out string phase, out float cmdV, out float cmdW)
    {
        cmdV = 0; cmdW = 0;
        float s = SettleSeconds;
        if (t < s) { phase = "settle"; return false; }
        if (t < s + DriveSeconds) { phase = "forward"; cmdV = DriveSpeed; return false; }
        s += DriveSeconds;
        if (t < s + StopSeconds) { phase = "stop1"; return false; }
        s += StopSeconds;
        if (t < s + DriveSeconds) { phase = "pivot"; cmdW = TurnRate; return false; }
        s += DriveSeconds;
        if (t < s + StopSeconds) { phase = "stop2"; return false; }
        phase = "done"; return true;
    }

    /// <summary>前進・旋回の段の後半（SteadyWindowSeconds）だけ、速さを積算する。</summary>
    void AccumulateSteady(string phase, float t, float fwdSpeed, float yawRate, double odomV, double odomW, float lateral)
    {
        float phaseEnd = SettleSeconds + DriveSeconds + (phase == "pivot" ? DriveSeconds + StopSeconds : 0);
        if (armOnly || (phase != "forward" && phase != "pivot") || t < phaseEnd - SteadyWindowSeconds) return;
        steady.TryGetValue(phase, out var acc);
        steady[phase] = (acc.speed + fwdSpeed, acc.yaw + yawRate, acc.odomV + odomV, acc.odomW + odomW, acc.lateral + lateral, acc.n + 1);
    }

    /// <summary>ROS の cmd_vel を受けた時と同じ処理へ、前進速度 [m/s] と旋回角速度 [rad/s] を渡す。</summary>
    void SendTwist(float linear, float angular)
    {
        var twist = new TwistMsg();
        twist.linear.x = linear;
        twist.angular.z = angular;
        executeTwist.Invoke(drive, new object[] {twist});
    }

    /// <summary>待機終了時点の接地・重心・車輪の状態（要約に1回だけ書く）。</summary>
    string Snapshot()
    {
        var text = new StringBuilder();
        Vector3 com = probe.MachineCenterOfMass();
        text.AppendLine($"machine_mass_kg={F(probe.MachineMass())} com_world={com.ToString("F3")} com_fwd_of_swing_axis_m={F(probe.ComForwardOfSwingAxis())} " +
                        $"com_above_ground_m={F(com.y - groundY)} pitch_front_down_deg={F(probe.PitchFrontDownDeg())}");
        text.Append(probe.WheelSettings());
        foreach (var w in probe.WheelStates())
            text.AppendLine($"wheel_state {w.name} compression_m={F(w.compression)} contact_fwd_of_swing_axis_m={F(w.contactForward)}");
        var crawler = controller.GetComponent<Tb20eCrawlerTracks>();
        if (crawler != null) text.AppendLine(crawler.Describe());
        return text.ToString();
    }

    float HorizontalReach()
    {
        var d = tip.position - chassis.position; d.y = 0; return d.magnitude;
    }

    static void SetLever(Tb20eLeverController.LeverAxis axis, float lever)
    {
        axis.latestLeverInput = lever;
        axis.lastMessageTime = Time.timeAsDouble;
        axis.hasReceivedMessage = true;
    }

    void Finish()
    {
        if (csv == null) return;
        Directory.CreateDirectory(BridgeDir);
        File.WriteAllText(Path.Combine(BridgeDir, $"motion_test_{label}.csv"), csv.ToString());
        var summary = new StringBuilder($"label={label}\n");
        summary.Append(settleSnapshot);
        if (swingTest)
        {
            float finalSwing = SwingFromStartDeg();
            summary.AppendLine($"swing_at_release_deg={F(swingAtRelease)} swing_max_after_release_deg={F(swingMaxAfterRelease)} " +
                               $"swing_final_deg={F(finalSwing)} overshoot_max_deg={F(swingMaxAfterRelease - swingAtRelease)} " +
                               $"overshoot_final_deg={F(finalSwing - swingAtRelease)} release_time_s={F(swingReleaseTime)} " +
                               $"chassis_yaw_change_deg={F(Mathf.DeltaAngle(chassisYawStartDeg, chassis.rotation.eulerAngles.y))}");
        }
        if (boomSwingBody != null)
        {
            float lastMin = float.MaxValue, lastMax = float.MinValue;
            foreach (var s in boomSwingRecent) { lastMin = Mathf.Min(lastMin, s.deg); lastMax = Mathf.Max(lastMax, s.deg); }
            var d = boomSwingBody.xDrive;
            summary.AppendLine($"boom_swing enabled={boomSwingBody.enabled} stiffness={F(d.stiffness)} damping={F(d.damping)} forceLimit={F(d.forceLimit)} " +
                               $"ref_deg={F(boomSwingRefDeg)} max_dev_deg={F(boomSwingMaxDevDeg)} range_deg={F(boomSwingMaxDeg - boomSwingMinDeg)} " +
                               $"last1s_range_deg={F(boomSwingRecent.Count > 0 ? lastMax - lastMin : float.NaN)} final_deg={F(BoomSwingDeg())}");
        }
        if (idleTest)
        {
            Vector3 dpFinal = chassis.position - chassisStartPos;
            dpFinal.y = 0f;
            summary.AppendLine($"idle_drift_max_m={F(idleMaxDriftM)} idle_drift_final_m={F(dpFinal.magnitude)} " +
                               $"idle_tilt_max_deg={F(idleMaxTiltDeg)} idle_yaw_max_deg={F(idleMaxYawDeg)} " +
                               $"blade_min_deg={F(bladeMinDeg)} blade_max_deg={F(bladeMaxDeg)} blade_final_deg={F(bladeFinalDeg)}");
        }
        if (armOnly)
        {
            summary.AppendLine($"pitch_at_settle_deg={F(pitchAtSettle)} pitch_min_deg={F(minPitch)} pitch_max_deg={F(maxPitch)} " +
                               $"pitch_change_max_deg={F(Mathf.Max(maxPitch - pitchAtSettle, pitchAtSettle - minPitch))}");
            summary.AppendLine($"com_fwd_at_settle_m={F(comAtSettle)} com_fwd_min_m={F(minCom)} com_fwd_max_m={F(maxCom)}");
        }
        foreach (var kv in steady)
        {
            var a = kv.Value;
            summary.AppendLine($"{kv.Key}: mean_fwd_speed_mps={F((float)(a.speed / a.n))} mean_lateral_speed_mps={F((float)(a.lateral / a.n))} " +
                               $"mean_yaw_rate_ccw_degps={F((float)(a.yaw / a.n))} mean_odom_v={F((float)(a.odomV / a.n))} " +
                               $"mean_odom_w_degps={F((float)(a.odomW / a.n * Mathf.Rad2Deg))} samples={a.n}");
        }
        File.WriteAllText(Path.Combine(BridgeDir, $"motion_test_{label}.summary.txt"), summary.ToString());
        File.WriteAllText(Path.Combine(BridgeDir, "push_test_done"), label);
        Debug.Log("Tb20eMotionTest:\n" + summary);
        csv = null;
        enabled = false;
#if UNITY_EDITOR
        // Tb20ePushTest と同じ理由（Play 終了後の待ちが動かないことがある）で、バッチモードではここで終了する。
        if (Application.isBatchMode) UnityEditor.EditorApplication.Exit(0);
#endif
    }

    static Transform FindDeep(Transform root, string name)
    {
        foreach (var t in root.GetComponentsInChildren<Transform>(true))
            if (t.name == name) return t;
        return null;
    }

    static string F(float v) => v.ToString("0.#####", CultureInfo.InvariantCulture);
}
