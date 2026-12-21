// TB20e で「刃先から入らないと掘れない」ことを確かめる診断用の試験。
//
// 目的: 以前はバケットの背面を地面に押し付けただけで掘れてしまっていた。SoilParticleSettings の
//       requireEdgeEntry（刃先の当たり判定・向き・圧力で掘るかを決める）を入れた前後で、
//       背面を押し付けた時と刃先を押し込んだ時の掘れ方を同じ手順で比べる。
// 起動: 押し付け試験と同じく、Tb20ePushTestRunner が要求ファイルにラベルを書いて Play を始める。
//       Tb20ePushTest.CreateIfRequested がラベルに "_edgedig" を含む時にこの部品を作る。
//       例: Unity -batchmode -projectPath <OperaSim-PhysX> -executeMethod Tb20ePushTestRunner.Run \
//             -pushTestLabel e_edgedig_back -logFile <log>
//       地形の掘削にはコンピュートシェーダを使うので、-nographics を付けると掘削が動かない（Awake で例外）。
// 手順: 2 s 待つ → アームを伸ばす（刃先の水平距離 ReachMeters まで、最大 3 s）
//       → バケットの向きを合わせる（最大 3 s）
//           "_back": 巻き込んで刃先を上へ向け、背面を下にする（刃先の向きの上下成分 ≥ BackCutUp）
//           "_tip" : 開いて刃先を下へ向ける（刃先の向きの上下成分 ≤ −TipCutDown）
//       → ブーム下げ（既定 −100%）を PressSeconds 続ける（地面に届いた後は押し付け）→ レバー 0 で 2 s → 終了。
//       ブームを下げるとバケットの向きも変わるので、押し付けの間もバケットのレバーで刃先の向きを目標に保つ。
//       硬い地面に押し付け続けると機体の前が持ち上がるので、傾きが MaxPressTiltDeg を超えたら押し付けをやめる。
// ラベルで足せる指定:
//   "_legacy"     requireEdgeEntry を false にする（従来の掘削。比較用）。
//   "_p<kPa>"     edgePenetrationPressureKPa をこの値にする。例: "_p300"。
//   "_spawnold"   粒の生成の工夫（重ならない位置・初速・押し出し速さの抑制）をすべて切る。"_nofree" "_noinherit" "_depen<m/s>" は個別（飛び散りの切り分け用）。
//   "_lever<%>"   ブーム下げのレバー量 [%]（絶対値、0 も可）。既定 100。
//   "_contact"    押し付け前に地面近く（ApproachAboveGroundM 以下）までブーム下げ -100% で接近してから、
//                 指定レバー（_lever）で PressSeconds だけ押し付ける（低レバーでも接地後を比較するため）。
//   "_touch"      "_contact" の接近段を、地面に最初に接触するまで（soil.diagContactCalls > 0）続ける（lever0 の接地確認用）。
// 出力: <一時フォルダ>/tb20e_unity_bridge/edge_dig_<ラベル>.csv（物理更新ごと）と edge_dig_<ラベル>.summary.txt。
//       終了時に push_test_done を書き、バッチモードならエディタを終了する。
// 注意: ROS の通信は使わない。Tb20eLeverController の内部フィールドへ直接レバー量を入れる。
using System.Globalization;
using System.IO;
using System.Text;
using System.Text.RegularExpressions;
using UnityEngine;

public class Tb20eEdgeDigTest : MonoBehaviour
{
    static readonly string BridgeDir = Path.Combine(Path.GetTempPath(), "tb20e_unity_bridge");

    const float SettleSeconds = 2.0f;
    // 刃先の水平距離 [m]。ブームを下げても車体やブレードに当たらない距離（Tb20eDigSwingTest の 2.4 m より少し手前）。
    const float ReachMeters = 2.2f;
    const float ReachMaxSeconds = 3.0f;
    const float OrientMaxSeconds = 3.0f;
    // 刃先の向き（Tip の −Y）の上下成分の目標。背面を下にするには刃先が上を向けばよく、刃先から入るには下を向ける。
    const float BackCutUp = 0.3f;
    const float TipCutDown = 0.7f;
    const float ApproachMaxSeconds = 6.0f;
    // "_contact" で接近段を終える地面からの高さ [m]。低速レバーでも数秒以内に接触させるための距離。
    const float ApproachAboveGroundM = 0.12f;
    const float PressSeconds = 5.0f;
    const float MaxPressTiltDeg = 6.0f;
    // 刃先の向きを保つバケットのレバーのゲイン [%/(上下成分 1)]。上下成分が 0.1 ずれると 30%。
    const float OrientGain = 300f;
    const float ReleaseSeconds = 2.0f;
    // Unity の Tb20eLeverController へ直接入れる時の向き（Tb20eDigSwingTest と同じ）。
    const float BoomDownLever = -100f;
    const float ArmExtendLever = -100f;
    const float BucketCurlLever = 100f;

    public string label = "run";

    Tb20eLeverController controller;
    Rigidbody chassis;
    Transform tip;
    SoilParticleSettings soil;
    Tb20eBalanceProbe probe;
    bool backMode;
    bool contactMode;
    float boomDownLever = BoomDownLever;
    string phase = "settle";
    float phaseStart, startTime;
    StringBuilder csv;
    // 押し付け段の開始時の値（掘削の回数・体積は、押し付け段の間の増分を数える）
    int digAtPress = -1;
    // 押し付け段だけの値（傾き上限で早く終わることがあるので、掘れる速さは実際に押した時間で割る。release 段の掘削は含めない）
    float pressStartT = -1f, pressEndT = -1f, removedAtPressEnd;
    int digAtPressEnd = -1;
    float removedAtPress, cutYAtPress, tipMinAboveGround = float.MaxValue, maxTilt;
    float maxFilteredForceN, maxContactForceRawN;

    void Start()
    {
        controller = FindObjectOfType<Tb20eLeverController>();
        chassis = controller.GetComponent<Rigidbody>();
        tip = FindDeep(controller.transform, "Tip");
        soil = FindObjectOfType<SoilParticleSettings>();
        probe = new Tb20eBalanceProbe(controller);
        // 掘って生まれた粒の生成位置・重なり・生成直後の速さとバケットからの飛び出しを測る（物理は変えない）
        soil.diagTrackSpawn = true;
        backMode = label.Contains("_back");
        contactMode = label.Contains("_contact");
        if (label.Contains("_legacy")) soil.requireEdgeEntry = false;
        // 生成の工夫を個別に切って、飛び散りの原因を切り分ける（診断用）
        if (label.Contains("_spawnold")) { soil.spawnAvoidOverlap = false; soil.spawnInheritBucketVelocity = false; soil.rockMaxDepenetrationVelocity = 0f; }
        if (label.Contains("_nofree")) soil.spawnAvoidOverlap = false;
        if (label.Contains("_noinherit")) soil.spawnInheritBucketVelocity = false;
        var dm = Regex.Match(label, @"_depen(\d+(?:\.\d+)?)");
        if (dm.Success) soil.rockMaxDepenetrationVelocity = float.Parse(dm.Groups[1].Value, CultureInfo.InvariantCulture);
        var pm = Regex.Match(label, @"_p(\d+(?:\.\d+)?)");
        if (pm.Success) soil.edgePenetrationPressureKPa = float.Parse(pm.Groups[1].Value, CultureInfo.InvariantCulture);
        var lm = Regex.Match(label, @"_lever(\d+(?:\.\d+)?)");
        if (lm.Success) boomDownLever = -Mathf.Abs(float.Parse(lm.Groups[1].Value, CultureInfo.InvariantCulture));
        startTime = Time.time;
        csv = new StringBuilder("t,phase,boom_lever,arm_lever,bucket_lever,cut_y,tip_above_ground_m,reach_m,tilt_deg," +
                                "dig_events,removed_m3,edge_max_kpa,rej_not_edge,rej_angle,rej_pressure,accepted,filtered_force_N\n");
        Debug.Log($"Tb20eEdgeDigTest[{label}]: start requireEdgeEntry={soil.requireEdgeEntry} p={soil.edgePenetrationPressureKPa} kPa");
    }

    // フレーム処理時間（描画ありのバッチで、掘削・粒の数が重さに響かないかを見る）。Play 開始直後の初期化の長いフレームは除く。
    readonly System.Collections.Generic.List<float> frameMs = new System.Collections.Generic.List<float>();

    void Update()
    {
        if (csv != null && Time.time - startTime >= 2.0f)
        {
            float ms = Time.unscaledDeltaTime * 1000f;
            frameMs.Add(ms);
            // 50 ms を超えたフレームは、その時の段階・粒の生成数・掘削回数を残す（重くなった原因の手がかり）
            if (ms > 50f) slowFrames.Add($"t={F(Time.time - startTime)}s {ms:0}ms phase={phase} rocks_spawned={soil.diagRocksSpawned} dig_events={soil.diagDigEvents}");
        }
    }

    readonly System.Collections.Generic.List<string> slowFrames = new System.Collections.Generic.List<string>();

    string FrameTimeReport()
    {
        if (frameMs.Count == 0) return "frame_time frames=0";
        var sorted = new System.Collections.Generic.List<float>(frameMs);
        sorted.Sort();
        float sum = 0f; int over33 = 0, over50 = 0;
        foreach (float m in sorted) { sum += m; if (m > 33.4f) over33++; if (m > 50f) over50++; }
        string slow = slowFrames.Count > 0 ? "\nslow_frames " + string.Join(" | ", slowFrames) : "";
        return slow == "" ? FrameTimeLine(sorted, sum, over33, over50) : FrameTimeLine(sorted, sum, over33, over50) + slow;
    }

    string FrameTimeLine(System.Collections.Generic.List<float> sorted, float sum, int over33, int over50)
    {
        return $"frame_time frames={sorted.Count} mean_ms={F(sum / sorted.Count)} p99_ms={F(sorted[Mathf.Min(sorted.Count - 1, (int)(sorted.Count * 0.99f))])} max_ms={F(sorted[sorted.Count - 1])} over33ms={over33} over50ms={over50}";
    }

    void FixedUpdate()
    {
        if (csv == null) return;
        float t = Time.time - startTime;
        float inPhase = t - phaseStart;
        float cutY = -tip.up.y;
        float boomLever = 0, armLever = 0, bucketLever = 0;
        switch (phase)
        {
            case "settle":
                if (t >= SettleSeconds) Next("reach", t);
                break;
            case "reach":
                armLever = ArmExtendLever;
                if (HorizontalReach() >= ReachMeters || inPhase >= ReachMaxSeconds) Next("orient", t);
                break;
            case "orient":
                bucketLever = backMode ? BucketCurlLever : -BucketCurlLever;
                if ((backMode ? cutY >= BackCutUp : cutY <= -TipCutDown) || inPhase >= OrientMaxSeconds)
                {
                    if (contactMode)
                    {
                        Next("approach", t);
                    }
                    else
                    {
                        Next("press", t);
                        digAtPress = soil.diagDigEvents;
                        removedAtPress = soil.diagRemovedVolume;
                        cutYAtPress = cutY;
                    }
                }
                break;
            case "approach":
                // 地面のすぐ上まで -100% で下ろしてから、指定レバー（_lever）で press 段へ入る。
                boomLever = BoomDownLever;
                bucketLever = Mathf.Clamp(OrientGain * ((backMode ? BackCutUp : -TipCutDown) - cutY), -100f, 100f);
                if ((label.Contains("_touch") ? soil.diagContactCalls > 0 : tip.position.y - GroundY(tip.position) <= ApproachAboveGroundM) || inPhase >= ApproachMaxSeconds)
                {
                    Next("press", t);
                    digAtPress = soil.diagDigEvents;
                    removedAtPress = soil.diagRemovedVolume;
                    cutYAtPress = cutY;
                }
                break;
            case "press":
                boomLever = boomDownLever;
                // 巻き込む（＋）と刃先の向きの上下成分が増える（2026-12-21 の "_back" の orient 段で確認）。
                bucketLever = Mathf.Clamp(OrientGain * ((backMode ? BackCutUp : -TipCutDown) - cutY), -100f, 100f);
                if (inPhase >= PressSeconds || probe.TiltFromStartDeg() > MaxPressTiltDeg) Next("release", t);
                break;
            case "release":
                if (inPhase >= ReleaseSeconds) { Finish(); return; }
                break;
        }
        SetLever(controller.boom, boomLever);
        SetLever(controller.arm, armLever);
        SetLever(controller.bucket, bucketLever);
        SetLever(controller.swing, 0);

        float tipAbove = tip.position.y - GroundY(tip.position);
        float filteredForceN = soil.DiagFilteredForceNow();
        if (phase == "press" || phase == "release")
        {
            tipMinAboveGround = Mathf.Min(tipMinAboveGround, tipAbove);
            maxTilt = Mathf.Max(maxTilt, probe.TiltFromStartDeg());
            maxFilteredForceN = Mathf.Max(maxFilteredForceN, filteredForceN);
            maxContactForceRawN = Mathf.Max(maxContactForceRawN, soil.diagMaxContactForceN);
        }
        csv.Append(string.Join(",", F(t), phase, F(boomLever), F(armLever), F(bucketLever), F(cutY), F(tipAbove), F(HorizontalReach()),
            F(probe.TiltFromStartDeg()), I(soil.diagDigEvents), F(soil.diagRemovedVolume), F(soil.diagMaxEdgePressureKPa),
            I(soil.diagEdgeRejectNotEdge), I(soil.diagEdgeRejectAngle), I(soil.diagEdgeRejectPressure), I(soil.diagEdgeAccepted), F(filteredForceN)));
        csv.AppendLine();
    }

    void Next(string name, float t)
    {
        if (name == "press") pressStartT = t;
        if (phase == "press" && name == "release") { pressEndT = t; digAtPressEnd = soil.diagDigEvents; removedAtPressEnd = soil.diagRemovedVolume; }
        phase = name; phaseStart = t;
    }

    float HorizontalReach()
    {
        var d = tip.position - chassis.position; d.y = 0; return d.magnitude;
    }

    static float GroundY(Vector3 p)
    {
        var terrain = Terrain.activeTerrain;
        return terrain ? terrain.SampleHeight(p) + terrain.transform.position.y : float.NaN;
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
        File.WriteAllText(Path.Combine(BridgeDir, $"edge_dig_{label}.csv"), csv.ToString());
        var summary = new StringBuilder($"label={label}\n");
        summary.AppendLine($"require_edge_entry={soil.requireEdgeEntry} pressure_kpa={F(soil.edgePenetrationPressureKPa)} " +
                           $"max_attack_deg={F(soil.edgeMaxAttackAngleDeg)} boom_lever={F(boomDownLever)} mode={(backMode ? "back" : "tip")}");
        summary.AppendLine($"cut_y_at_press={F(cutYAtPress)} press_dig_events={I(digAtPress >= 0 ? soil.diagDigEvents - digAtPress : -1)} " +
                           $"press_removed_m3={F(soil.diagRemovedVolume - removedAtPress)} tip_min_above_ground_m={F(tipMinAboveGround)} tilt_max_deg={F(maxTilt)}");
        summary.AppendLine($"edge_max_kpa={F(soil.diagMaxEdgePressureKPa)} rej_not_edge={I(soil.diagEdgeRejectNotEdge)} rej_angle={I(soil.diagEdgeRejectAngle)} " +
                           $"rej_pressure={I(soil.diagEdgeRejectPressure)} accepted={I(soil.diagEdgeAccepted)}");
        summary.AppendLine($"soil_preset={soil.hardnessPreset} dig_threshold_N={F(soil.EffectiveDigThresholdN)} dig_volume_rate={soil.EffectiveDigVolumeRate.ToString("G4", CultureInfo.InvariantCulture)} " +
                           $"filtered_force_max_N={F(maxFilteredForceN)} raw_force_max_N={F(maxContactForceRawN)} contact_mode={contactMode}");
        float pressActual = pressEndT >= 0f && pressStartT >= 0f ? pressEndT - pressStartT : float.NaN;
        float pressRemoved = digAtPressEnd >= 0 ? removedAtPressEnd - removedAtPress : float.NaN;
        summary.AppendLine($"press_only actual_s={F(pressActual)} dig_events={I(digAtPressEnd >= 0 ? digAtPressEnd - digAtPress : -1)} removed_m3={F(pressRemoved)} rate_m3ps={F(pressRemoved / pressActual)}");
        summary.AppendLine($"spawned rocks_spawned={I(soil.diagRocksSpawned)} dig_events_total={I(soil.diagDigEvents)} removed_total_m3={F(soil.diagRemovedVolume)}");
        summary.AppendLine(soil.DiagSpawnSummary());
        summary.AppendLine(FrameTimeReport());
        File.WriteAllText(Path.Combine(BridgeDir, $"edge_dig_{label}.summary.txt"), summary.ToString());
        File.WriteAllText(Path.Combine(BridgeDir, "push_test_done"), label);
        Debug.Log("Tb20eEdgeDigTest:\n" + summary);
        csv = null;
        enabled = false;
        // 掘った地形を Play 開始時の高さへ戻す（Tb20eDigSwingTest と同じ理由: バッチモードで Play 中に Exit すると
        // OnApplicationQuit が呼ばれず、掘った地形が TerrainData のアセットに保存されてしまう）。
        foreach (var s in FindObjectsOfType<SoilParticleSettings>())
            s.SendMessage("OnApplicationQuit", SendMessageOptions.DontRequireReceiver);
#if UNITY_EDITOR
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
    static string I(int v) => v.ToString(CultureInfo.InvariantCulture);
}
