// TB20e で「土を掘ってから上部旋回体を旋回させた時の車体のロール（左右の傾き）」を測る診断用の試験。
//
// 目的: 掘削後に旋回すると車体がロール方向に揺れる、という報告（2026-12-16）を自動で再現し、
//       原因の候補（旋回の加減速、旋回軸の駆動、バケット内の土の粒、履帯の接地など）を
//       1 つずつ変えた比較で切り分ける。修正前後の比較にも同じ手順を使う。
// 起動: 押し付け試験と同じく、Tb20ePushTestRunner が要求ファイルにラベルを書いて Play を始める。
//       Tb20ePushTest.CreateIfRequested がラベルに "_digswing" を含む時にこの部品を作る。
//       例: Unity -batchmode -nographics -projectPath <OperaSim-PhysX> -executeMethod Tb20ePushTestRunner.Run \
//             -pushTestLabel before_digswing -logFile <log>
//       土なし（掘削オフ）で比べる時は、起動前に <一時フォルダ>/tb20e_unity_bridge/soil_mode に "rigid" と書く
//       （Tb20eSoilModeSwitch）。
// 手順: 2 s 待つ → アームを伸ばす（刃先の水平距離 DigReachMeters まで、最大 3 s）
//       → ブームを下げる（刃先が地表から DigDepthMeters 下に届くまで、最大 4 s）
//       → アームを引きながらバケットを巻き込む 3 s（ここで土の粒がバケットに入る）
//       → ブームを上げる 2.5 s → 1 s 待つ
//       → 旋回レバー SwingLeverPercent で SwingTargetDeg 回したらレバー 0 → HoldAfterReleaseSeconds 保つ。
//       旋回レバーは 0 → 100% → 0 の階段で入れる（けいさんがキーボードの A/D で操作した時と同じ入れ方）。
// ラベルで足せる比較用の指定（1 つずつ変えて原因を切り分けるため）:
//   "_dropsoil"     旋回を始める直前に土の粒をすべて消す（姿勢と地形はそのまま、バケットの荷だけをなくす）。
//   "_resp<秒>"     旋回軸の responseTimeSeconds（流量の一次遅れ）をこの値にする。例: "_resp0.5"。
//   "_swk<値>"      旋回軸の neutralHoldStiffness（中立保持の位置ゲイン）をこの値にする。例: "_swk200000"。
//   "_swc<値>"      旋回軸の velocityResistance（速度駆動の係数＝xDrive.damping）をこの値にする。例: "_swc50000"。
//   "_swf<N·m>"     旋回軸の xDrive.forceLimit（駆動・中立保持・逆流防止の力の上限）をこの値にする。例: "_swf2600"。
//   "_lever<%>"     旋回レバーの量 [%]。既定 100。
//   "_olddefer"     粒を地形へ戻す保留を以前の設定（機体全体が 3 s 静止するまで）に戻す。
//   "_legacy"       刃先からの掘削（SoilParticleSettings.requireEdgeEntry）を切り、従来の掘削（バケットのどこが触れても掘る）で比べる。
//   "_boomup<秒>"   掘削後にブームを上げる時間 [s]。既定 2.5。0 にするとバケットを土に入れたまま旋回する
//                   （掘ってすぐ旋回した時、刃先が地面に掛かったまま横へ引きずる状況）。
//   "_curl<秒>"     アームを引きながらバケットを巻き込む時間 [s]。既定 3。"_curl0_boomup0" で、刃先を土に
//                   入れた直後のまま旋回する（土に刺さったバケットを横へ振る状況）。
//   "_cycles<回>"   掘削→旋回→放土（バケットを開く）→旋回で戻す、を（回−1）回くり返してから、最後の掘削→旋回を測る。
//                   画面で何度も掘った時のように、こぼれた土の粒が地形へ戻って機体の周りの地面が変わった状態で比べる。
//   "_nodeposit"    バケットから 1.9 m より離れた土の粒を、地形へ戻る前に消す。SoilParticleSettings は粒が
//                   バケットから 2 m 以上離れて止まると地形へ戻す（ModifyTerrain で高さを足す）ので、こぼれた土で
//                   機体の周りの地面が盛り上がる影響だけを外して比べられる。
//   "_depositall"   SoilParticleSettings.excludeDepositUnderBodies を false にする（機体の下にもこぼれた土を盛る、
//                   対策前の動作）。対策の有無を同じコードで比べるため。
//   "_freezeterrain" 旋回系の段（swing/hold/swing_back）の間だけ、SoilParticleSettings の地形の当たり判定への書き込みを止める
//                   （粒の回収・掘削・機体周りの 1 s 同期。衝撃が地形の更新で起きるかの切り分け用）。
//   "_freezelast"  "_freezeterrain" を最後の周回だけにする。"_freezesync" は最後の周回で機体周りの 1 s 同期だけ止める。
//   "_blockdig" / "_blockdep"  最後の周回の旋回系の段だけ、掘削側／粒の回収側の ModifyTerrain の書き込みを止める。
//   "_defer" / "_nodefer"  SoilParticleSettings.deferDepositWhileMachineMoves を true / false にする（機体が動いている間は粒を地形へ戻さない、の有無。
//                   SimpleScene の既定は true）。
//   "_dsettle<s>"  上の保留で、機体の静止から粒を戻し始めるまでの時間 deferredDepositSettleSeconds を s にする。
//   "_collidecrawler" SoilParticleSettings.ignoreCrawlerParticleCollisions を false にする（粒と履帯を衝突させる、
//                   対策前の動作）。
//   "_coff<m>"      Physics.defaultContactOffset と履帯 Collider.contactOffset をこの値にする [m]。
//   "_depen<m/s>"   Physics.defaultMaxDepenetrationVelocity と車体・関節の maxDepenetrationVelocity をこの値にする [m/s]。
//   "_iter<回>"     Physics と車体・関節の solverIterations / solverVelocityIterations をこの値にする。
//   "_soilrest"     掘削の段（アーム伸ばし→ブーム下げ）のあと、巻き込みへは進まず、レバーを 0 にして 3 s 静止して終わる。
//                   バケットを地面に載せたまま静止した時の沈み込み（土の硬さの比較）を測る。刃先の深さは "_restdepth<m>"
//                   （地表から下向きを正、既定は DigDepthMeters＝0.25）。接触力と掘削の記録（soil_contacts.csv）も書く。
//   "_restcontact"  "_soilrest" の刃先を下げる段を、バケットが地形に最初に触れた物理更新で終える（実機の「接地で止める」と同じ。
//                   深さ指定ではなく接触で止めた後の沈み込みを測る）。"_restlever<%>" で下げるレバーの量（既定 100）を変える。
//   "_restpress<s>" "_restcontact" で接触した後も、ブームを下げるレバーを s 秒続けてから止める（通過点実行の「接地中に動かす」を
//                   まねる。接触で即止めると載せているだけで力がほぼ 0 になる）。止めた後の 3 s の沈み込みを測る。
//   "_bucketrev"    巻き込みのバケットレバーの向きを逆にする（向きの確認用）。
//   "_notrackterrain" 履帯専用 TerrainCollider（separateTrackTerrain）を切り、単一地形で比べる。
//   "_ttquiet"      履帯用地形の同期を、走行開始時のみではなく静止後の自動コピーも有効にして比べる。
//   "_digdrive"     掘削・ブーム上げ後に旋回せず前進して掘った穴へ乗り入れ、走行開始時の同期と段差通過を測る。
//   "_spawnold"     粒の生成の工夫（重ならない位置・初速・押し出し速さの抑制）を切り、変更前の生成に戻す（比較用）。
//   "_nofree" "_noinherit" "_depen<m/s>"  上の生成の工夫を個別に切る（飛び散りの切り分け用）。
//   "_var<n>"       最初の待ち時間を n × 0.1 s 延ばす。物理は同じ入力なら毎回同じ結果になる
//                   （2026-12-16 に同じラベル 2 回で全く同じ値を確認）ので、同じ条件の独立な試行の代わりに
//                   操作の始まりをずらし、土の地形同期（1 s 周期）や粒の生成との位相を変えて、粒の落ち方の
//                   違いによるばらつきを見る。掘削位置をずらす案は、伸ばし・下げの段が目標に届く前に最大時間で
//                   進む（同日の CSV で確認）ため効かなかった。
// 出力: <一時フォルダ>/tb20e_unity_bridge/motion_test_<ラベル>.csv（物理更新ごと）と
//       motion_test_<ラベル>.summary.txt、motion_test_<ラベル>.contacts.csv（機体の接触の記録。Tb20eContactLogger）。
//       CSV の swing_drive_force_Nm は旋回軸の駆動トルク、swing_holding・swing_block は中立保持・逆流防止が
//       効いているか（1/0）、soil_sync は SoilParticleSettings が地形の高さを当たり判定へ写した物理更新（1）、
//       soil_rocks は SoilParticleSettings が管理している土の粒の数（減った時に地形へ戻したか消した）。終了時に push_test_done を書き、バッチモードならエディタを終了する。
// 注意: シーンは書き換えない（上の指定はこの Play の間だけ効く）。ROS の通信は使わない。
using System.Globalization;
using System.IO;
using System.Reflection;
using System.Text;
using System.Text.RegularExpressions;
using RosMessageTypes.Geometry;
using UnityEngine;

public class Tb20eDigSwingTest : MonoBehaviour
{
    static readonly string BridgeDir = Path.Combine(Path.GetTempPath(), "tb20e_unity_bridge");

    // ---- 掘削の段 ----
    const float SettleSeconds = 2.0f;
    // 刃先の水平距離 [m]（車体中心から）。最大掘削半径 4.035 m（仕様）より手前で、ブームを下げると
    // 地面に届き、自分の車体（ブレード）に当たらない距離（押し付け試験の 2.2 m と同程度）。
    const float DigReachMeters = 2.4f;
    // "_var<n>" で最初の待ち時間を延ばす刻み [s]。物理更新（0.005 s）の整数倍で、地形同期の周期 1 s より短い。
    const float VariationStepSeconds = 0.1f;
    float settleSeconds = SettleSeconds;
    const float ReachMaxSeconds = 3.0f;
    // 刃先を地表からこれだけ下へ入れる [m]。バケット（約 0.04 m³）が半分ほど埋まる深さ。
    const float DigDepthMeters = 0.25f;
    const float BoomDownMaxSeconds = 4.0f;
    // ブーム下げ段で車体の前上がりを止める傾き [deg]（PitchFrontDownDeg が -この値以下で終了）。
    // 地形の体積換算修正（96f794f）後は 1 粒の掘削深さが約 1/3 になり、全開下げで 0.25 m を追い続けると
    // 4 s で掘削が追いつかず車体前方が -25〜-33° まで浮き上がる。そのまま curl するとアーム引きでバケットが
    // 排土板（blade_link）に引っかかり旋回不能（var2〜4）となり、着地の衝撃力も約 2.5 倍に増える。
    // p3 実測で刃先深さと掘削数が伸びてまだ浮かない -10° で止め、実機同様に無理に車体を持ち上げないようにする。
    const float BoomDownMaxPitchDeg = 10.0f;
    const float CurlSeconds = 3.0f;
    const float BoomUpSeconds = 2.5f;
    const float PreSwingRestSeconds = 1.0f;
    // 放土でバケットを開く時間 [s]。全速で可動域の端まで届く長さ。
    const float DumpSeconds = 2.5f;
    // レバーの向き（Tb20eLeverController へ直接入れる値）。ブーム下げ・アーム伸ばしが負なのは
    // Tb20ePushTest・Tb20eMotionTest で確かめた約束。バケットの巻き込みの向きは 2026-12-16 の試行で決めた。
    const float BoomDownLever = -100f;
    const float ArmExtendLever = -100f;
    const float BucketCurlLever = 100f;

    // ---- 旋回の段 ----
    // 90° は掘削位置から横の放土位置へ回す典型的な角度。上部旋回体と作業機が車体の横を向き、
    // 履帯幅方向（ロール）の安定がいちばん効く向きになる。
    const float SwingTargetDeg = 90.0f;
    const float SwingTimeoutSeconds = 12.0f;
    const float HoldAfterReleaseSeconds = 6.0f;
    // 揺れが収まったとみなすロールの幅 [deg]（終値からの差）。計測の分解能より十分大きく、目で見える揺れより小さい値。
    const float RollSettleBandDeg = 0.1f;
    // バケット内の土の粒とみなす距離 [m]（バケットの重心から）。バケットの開口幅（約 0.5 m）の半分強。
    const float BucketPayloadRadius = 0.45f;
    // 土の粒の数え直しの間隔 [物理更新の回数]。毎回 FindObjectsOfType すると重いので 0.05 s ごと（dt=0.005 s）。
    const int PayloadCountInterval = 10;

    public string label = "run";

    Tb20eLeverController controller;
    Rigidbody chassis;
    Tb20eBalanceProbe probe;
    Transform tip;
    Terrain terrain;
    // 左右の履帯の当たり判定（地形の高さを履帯の下で測るため）。履帯がないシーンでは空。
    Collider[] leftTrack = new Collider[0], rightTrack = new Collider[0];
    ArticulationBody swingBody, bucketBody, boomBody;
    // ブームスイング（swing_link。操作は未実装で中立保持のみ）の振れ [deg]。待機（settle）の最後の角度を基準に、
    // 掘削〜旋回の全体と、旋回系の段（swing/hold）での最大の振れを残す。
    ArticulationBody boomSwingBody;
    float boomSwingRefDeg = float.NaN, boomSwingMaxDevDeg, boomSwingMaxDevSwingDeg;
    float startTime, groundY, swingStartDeg, chassisYawStartDeg;
    float swingLeverPercent = 100f;
    int cyclesRemaining = 1;
    // "_soilrest": 静止して沈み込みを測るだけの試験（土の硬さの比較）。restDepthMeters は刃先を地表から下げる深さ [m]。
    bool soilRest;
    float restDepthMeters = DigDepthMeters;
    const float SoilRestSeconds = 3.0f;
    bool restContact;
    float restPressSeconds;
    float restLever = BoomDownLever;
    float maxBoomDriveRest, lastBoomDriveRest, maxTiltRest, maxPitchRest;
    float boomUpSeconds = BoomUpSeconds, bucketCurlLever = BucketCurlLever, curlSeconds = CurlSeconds;
    bool dropSoil, noDeposit, freezeTerrain, freezeLastOnly, freezePeriodicOnly, blockDig, blockDeposit;
    bool captureShots;
    Vector3 chassisStartPos, chassisStartForward, chassisStartRight;
    bool digDrive;
    Tb20eCrawlerTracks crawlerTracks;
    DiffDriveController diffDrive;
    MethodInfo executeTwist;
    Vector3 digDriveStartPos;
    float digDriveMaxTiltDeg, digDriveMaxYawRateDegps, digDriveMaxRollDeg, digDriveMaxPitchDeg, digDriveForwardM;
    const float DigDriveSpeedMps = 0.4f;
    const float DigDriveSeconds = 6.0f;
    const float DigDriveStopSeconds = 2.0f;
    int prevModifyCount, prevPeriodicSyncCount;
    // "_nodeposit" で粒を消す距離 [m]。SoilParticleSettings が地形へ戻す条件（2 m 以上）より少し手前。
    const float NoDepositDistance = 1.9f;
    string phase = "settle";
    float phaseStart;
    StringBuilder csv;
    // 機体の接触の記録（Tb20eContactLogger が書く）。一瞬の衝撃の時刻に何が当たっていたかを見るため。
    StringBuilder contacts;
    // SoilParticleSettings の非公開の状態（地形の写し替えの経過時間と、粒の一覧）。衝撃が地形の
    // 書き換えと同じ物理更新で起きるかを見るため、リフレクションで読む（本体のコードは変えない）。
    SoilParticleSettings soilSettings;
    FieldInfo soilTimeElapsed, soilRocks;
    float prevSoilElapsed;
    int stepCount, payloadCount, totalRocks;
    float payloadMassKg;
    // 要約用
    float rollAtSwingStart = float.NaN, swingStartTime = -1, releaseTime = -1, swingAtRelease;
    float maxRollDevSwing, maxRollDevHold, maxPitchDevSwing, maxPitchDevHold, pitchAtSwingStart;
    float maxSwingAccelDegps2, prevSwingVel, payloadAtSwingStartKg, payloadCountAtSwingStart;
    float maxChassisYawRateDegps;
    readonly System.Collections.Generic.List<(float t, float roll)> holdRoll = new System.Collections.Generic.List<(float, float)>();

    void Start()
    {
        // 1. 対象の部品を探す（Tb20eMotionTest と同じ名前）
        controller = FindObjectOfType<Tb20eLeverController>();
        chassis = controller.GetComponent<Rigidbody>();
        probe = new Tb20eBalanceProbe(controller);
        tip = FindDeep(controller.transform, "Tip");
        swingBody = controller.swing.targetArticulationBody;
        var boomSwingTf = FindDeep(controller.transform, "swing_link");
        boomSwingBody = boomSwingTf != null ? boomSwingTf.GetComponent<ArticulationBody>() : null;
        bucketBody = controller.bucket.targetArticulationBody;
        boomBody = controller.boom.targetArticulationBody;
        terrain = Terrain.activeTerrain;
        crawlerTracks = controller.GetComponent<Tb20eCrawlerTracks>();
        if (crawlerTracks != null) { leftTrack = crawlerTracks.leftTrack; rightTrack = crawlerTracks.rightTrack; }
        diffDrive = controller.GetComponent<DiffDriveController>();
        if (diffDrive != null)
            executeTwist = typeof(DiffDriveController).GetMethod("ExecuteTwist", BindingFlags.NonPublic | BindingFlags.Instance);
        groundY = terrain ? terrain.SampleHeight(chassis.position) + terrain.transform.position.y : chassis.position.y;
        swingStartDeg = swingBody.jointPosition[0] * Mathf.Rad2Deg;
        chassisStartPos = chassis.position;
        chassisStartForward = chassis.transform.forward;
        chassisStartRight = chassis.transform.right;
        chassisYawStartDeg = chassis.rotation.eulerAngles.y;

        // 2. ラベルの比較用指定をこの Play の間だけ当てる
        captureShots = label.Contains("_shot");
        dropSoil = label.Contains("_dropsoil");
        // "_digdrive": 掘削・ブーム上げ・待ちの後に旋回せず前進して掘った穴の近くへ乗り入れ、
        // 走行開始時の履帯用地形同期（travel_sync）と段差通過時の傾き・ヨーを確かめる。
        digDrive = label.Contains("_digdrive");
        noDeposit = label.Contains("_nodeposit");
        freezeTerrain = label.Contains("_freezeterrain") || label.Contains("_freezelast") || label.Contains("_freezesync");
        freezeLastOnly = label.Contains("_freezelast") || label.Contains("_freezesync");
        freezePeriodicOnly = label.Contains("_freezesync");
        blockDig = label.Contains("_blockdig");
        foreach (var soil in FindObjectsOfType<SoilParticleSettings>()) { soil.diagRecordModify = true; soil.diagRecordWait = true; soil.diagRecordRoll = true; }
        frameRecordStart = Time.realtimeSinceStartup + FrameRecordSkipSeconds;
        blockDeposit = label.Contains("_blockdep");
        if (label.Contains("_nodefer")) foreach (var soil in FindObjectsOfType<SoilParticleSettings>()) soil.deferDepositWhileMachineMoves = false;
        if (label.Contains("_defer")) foreach (var soil in FindObjectsOfType<SoilParticleSettings>()) soil.deferDepositWhileMachineMoves = true;
        { float ds; if (TryLabelNumber("_dsettle", out ds)) foreach (var soil in FindObjectsOfType<SoilParticleSettings>()) soil.deferredDepositSettleSeconds = ds; }
        if (label.Contains("_depositall"))
            foreach (var soil in FindObjectsOfType<SoilParticleSettings>()) soil.excludeDepositUnderBodies = false;
        if (label.Contains("_collidecrawler"))
            foreach (var soil in FindObjectsOfType<SoilParticleSettings>()) soil.ignoreCrawlerParticleCollisions = false;
        float v;
        if (TryLabelNumber("_resp", out v)) controller.swing.responseTimeSeconds = v;
        if (TryLabelNumber("_swk", out v)) controller.swing.neutralHoldStiffness = v;
        if (TryLabelNumber("_swc", out v)) controller.swing.velocityResistance = v;
        if (TryLabelNumber("_lever", out v)) swingLeverPercent = v;
        if (TryLabelNumber("_swf", out v)) { var d = swingBody.xDrive; d.forceLimit = v; swingBody.xDrive = d; }
        if (TryLabelNumber("_boomup", out v)) boomUpSeconds = v;
        if (TryLabelNumber("_curl", out v)) curlSeconds = v;
        soilRest = label.Contains("_soilrest");
        if (TryLabelNumber("_restdepth", out v)) restDepthMeters = v;
        restContact = label.Contains("_restcontact");
        if (TryLabelNumber("_restpress", out v)) restPressSeconds = v;
        if (TryLabelNumber("_restlever", out v)) restLever = -v;
        // 接触力と掘削の記録（診断。掘削の動作は変えない）は、この試験では常に取る
        foreach (var soil in FindObjectsOfType<SoilParticleSettings>()) soil.diagRecordContacts = true;
        if (TryLabelNumber("_cycles", out v)) cyclesRemaining = Mathf.Max(1, Mathf.RoundToInt(v));
        if (label.Contains("_bucketrev")) bucketCurlLever = -BucketCurlLever;
        // "_legacy": 刃先からの掘削（requireEdgeEntry）を切り、バケットのどこが触れても掘る従来の掘削で比べる。
        if (label.Contains("_legacy"))
            foreach (var soil in FindObjectsOfType<SoilParticleSettings>()) soil.requireEdgeEntry = false;
        // "_olddefer": 粒を地形へ戻す保留を 2026-12-21 より前の設定（機体全体が 3 s 静止するまで保留）に戻して比べる。
        if (label.Contains("_olddefer"))
            foreach (var soil in FindObjectsOfType<SoilParticleSettings>())
            {
                soil.settleCheckSwingAndTravelOnly = false;
                soil.deferredDepositSettleSeconds = 3.0f;
            }
        // "_notrackterrain": 履帯専用の地形（separateTrackTerrain）を切り、修正前と同じ単一地形で比べる。
        if (label.Contains("_notrackterrain"))
            foreach (var soil in FindObjectsOfType<SoilParticleSettings>())
                soil.SetSeparateTrackTerrain(false);
        // "_ttquiet": 履帯用地形の同期を、走行開始時のみではなく静止後の自動コピーも有効にして比べる。
        // "_nodugpaint": 掘削・堆積の alphamap 塗り（paintModifiedTerrain）を切ってフレーム時間等を比べる。
        if (label.Contains("_nodugpaint"))
            foreach (var soil in FindObjectsOfType<SoilParticleSettings>())
                soil.paintModifiedTerrain = false;
        if (label.Contains("_ttquiet"))
            foreach (var soil in FindObjectsOfType<SoilParticleSettings>())
                soil.syncTrackTerrainOnlyOnTravelStart = false;
        if (TryLabelNumber("_var", out v)) settleSeconds = SettleSeconds + v * VariationStepSeconds;
        if (TryLabelNumber("_coff", out v))
        {
            Physics.defaultContactOffset = v;
            foreach (var col in controller.GetComponentsInChildren<Collider>(true)) col.contactOffset = v;
        }
        if (TryLabelNumber("_depen", out v))
        {
            Physics.defaultMaxDepenetrationVelocity = v;
            chassis.maxDepenetrationVelocity = v;
            foreach (var body in controller.GetComponentsInChildren<ArticulationBody>(true)) body.maxDepenetrationVelocity = v;
        }
        if (TryLabelNumber("_iter", out v))
        {
            int it = Mathf.Max(1, Mathf.RoundToInt(v));
            Physics.defaultSolverIterations = it;
            Physics.defaultSolverVelocityIterations = it;
            chassis.solverIterations = it;
            chassis.solverVelocityIterations = it;
            foreach (var body in controller.GetComponentsInChildren<ArticulationBody>(true))
            {
                body.solverIterations = it;
                body.solverVelocityIterations = it;
            }
        }

        // 3. 機体の Rigidbody と各 ArticulationBody に接触の記録係を付ける
        contacts = new StringBuilder("t,self_body,self_collider,other,other_kind,event,impulse_Ns,min_separation_m,normal_y\n");
        // _digdrive（前進走行）では Tb20eContactLogger を付けない。Unity 2022.3 / PhysX で
        // OnCollision* を持つ部品を車体へ追加すると Physics.ContactModifyEvent が呼ばれなくなり、
        // 履帯のベルト速度が効かなくなったため（2026-12-21 実測: あり mod=0 回、なし mod=8514 回）。
        if (!digDrive && !label.Contains("_nologger"))
        {
            foreach (var body in controller.GetComponentsInChildren<ArticulationBody>(true)) AttachContactLogger(body.gameObject);
            AttachContactLogger(chassis.gameObject);
        }
        soilSettings = FindObjectOfType<SoilParticleSettings>();
        if (soilSettings != null) soilSettings.diagTrackSpawn = true; // 生成直後の粒の挙動を測る（物理は変えない）
        // "_spawnold": 粒の生成の工夫（重ならない位置・初速・押し出し速さの抑制）を切って、変更前の生成に戻す（比較用）
        if (soilSettings != null && label.Contains("_spawnold"))
        {
            soilSettings.spawnAvoidOverlap = false;
            soilSettings.spawnInheritBucketVelocity = false;
            soilSettings.rockMaxDepenetrationVelocity = 0f;
        }
        // 個別に切る（飛び散りの切り分け用）: "_nofree" 重ならない位置を探さない、"_noinherit" 初速をバケットに合わせない、"_depen<m/s>" 押し出しの最大の速さ
        if (soilSettings != null && label.Contains("_nofree")) soilSettings.spawnAvoidOverlap = false;
        if (soilSettings != null && label.Contains("_noinherit")) soilSettings.spawnInheritBucketVelocity = false;
        var depenMatch = Regex.Match(label, @"_depen(\d+(?:\.\d+)?)");
        if (soilSettings != null && depenMatch.Success) soilSettings.rockMaxDepenetrationVelocity = float.Parse(depenMatch.Groups[1].Value, CultureInfo.InvariantCulture);
        soilTimeElapsed = typeof(SoilParticleSettings).GetField("timeElapsed", BindingFlags.NonPublic | BindingFlags.Instance);
        soilRocks = typeof(SoilParticleSettings).GetField("rocks", BindingFlags.NonPublic | BindingFlags.Instance);

        startTime = Time.time;
        csv = new StringBuilder("t,phase,boom_lever,arm_lever,bucket_lever,swing_lever,roll_deg,pitch_front_down_deg,tilt_deg," +
                                "swing_deg,swing_vel_degps,chassis_yaw_deg,chassis_yaw_rate_degps,tip_below_ground_m,reach_m," +
                                "boom_deg,arm_deg,bucket_deg,payload_rocks,payload_mass_kg,total_rocks,com_fwd_m,com_lat_m," +
                                "terrain_left_front_m,terrain_left_rear_m,terrain_right_front_m,terrain_right_rear_m," +
                                "swing_drive_force_Nm,swing_holding,swing_block,soil_sync,soil_rocks,soil_modify,soil_psync,settled_s,mach_lin,mach_ang,boom_swing_deg\n");
        if (captureShots)
        {
            WriteTerrainInfo();
            CaptureTerrainShots("before");
        }
        Debug.Log($"Tb20eDigSwingTest[{label}]: start\n{DriveReport()}");
    }

    // フレーム処理時間の記録（2026-12-21 追加）。Play 開始直後はシェーダーや物理の初期化で長いフレームが出るので、
    // 開始から FrameRecordSkipSeconds 後（待機の最初の 2 s が終わってから）のフレームだけ数える。
    // 50 ms を超えるフレームの数は、2026-12-18 に粒数（particleVolumeMultiplier・maxActiveParticles）を決めた時の基準と同じ見方。
    const float FrameRecordSkipSeconds = 2.0f;
    float frameRecordStart = float.PositiveInfinity;
    readonly System.Collections.Generic.List<string> slowFrames = new System.Collections.Generic.List<string>();
    readonly System.Collections.Generic.List<float> frameMs = new System.Collections.Generic.List<float>();

    void Update()
    {
        if (Time.realtimeSinceStartup >= frameRecordStart)
        {
            float ms = Time.unscaledDeltaTime * 1000f;
            frameMs.Add(ms);
            // 50 ms を超えたフレームは、その時刻と段階を残す（何の処理で重くなったかの手がかり）
            if (ms > 50f) slowFrames.Add($"t={Time.time - startTime:0.00}s {ms:0}ms {phase}");
        }
    }

    /// <summary>フレーム時間の要約 1 行（平均・99 パーセンタイル・最大 [ms]、33 ms 超・50 ms 超の回数）。</summary>
    string FrameTimeReport()
    {
        if (frameMs.Count == 0) return "frame_time frames=0";
        var sorted = new System.Collections.Generic.List<float>(frameMs);
        sorted.Sort();
        float sum = 0f; int over33 = 0, over50 = 0;
        foreach (float m in sorted) { sum += m; if (m > 33.4f) over33++; if (m > 50f) over50++; }
        return $"frame_time frames={sorted.Count} mean_ms={F(sum / sorted.Count)} p99_ms={F(sorted[Mathf.Min(sorted.Count - 1, (int)(sorted.Count * 0.99f))])} max_ms={F(sorted[sorted.Count - 1])} over33ms={over33} over50ms={over50}"
               + (slowFrames.Count > 0 ? "\nslow_frames " + string.Join(" | ", slowFrames) : "");
    }

    /// <summary>粒が地形へ戻らず待っていた時間の内訳 1〜2 行（粒の存在時間の合計に対する % 付き）。</summary>
    string WaitBreakdownReport()
    {
        var s = soilSettings;
        string[] names = { "ready", "young_1.5s", "fast", "far_from_surface", "near_bucket_0.65m", "bucket_column", "machine_moving" };
        double total = s.diagWaitQueuedSeconds;
        foreach (double d in s.diagWaitFirstSeconds) total += d;
        var first = new StringBuilder(); var any = new StringBuilder();
        for (int i = 0; i < names.Length; i++)
        {
            first.Append($" {names[i]}={F((float)s.diagWaitFirstSeconds[i])}s({F((float)(total > 0 ? s.diagWaitFirstSeconds[i] / total * 100 : 0))}%)");
            if (i > 0) any.Append($" {names[i]}={F((float)s.diagWaitAnySeconds[i])}s");
        }
        return $"wait_breakdown_first rock_seconds_total={F((float)total)}{first} queued={F((float)s.diagWaitQueuedSeconds)}s evicted_count={s.diagEvictCount}\n" +
               $"wait_breakdown_any{any}";
    }

    void FixedUpdate()
    {
        if (csv == null) return;
        float t = Time.time - startTime;
        stepCount++;
        // "_freezeterrain": 旋回系の段の間だけ、地形の当たり判定への書き込みを止める（原因の切り分け用）
        if (freezeTerrain && soilSettings != null)
        {
            soilSettings.diagFreezePeriodicOnly = freezePeriodicOnly;
            // 旋回系の段のうち最後の周回（測定対象）だけ止める。途中の周回で止めると地形が食い違い車体が転倒した（2026-12-17）
            soilSettings.diagFreezeTerrainWrites = (!freezeLastOnly || cyclesRemaining <= 1) && (phase == "swing" || phase == "hold" || phase == "swing_back");
        }
        if ((blockDig || blockDeposit) && soilSettings != null)
        {
            bool lastSwing = cyclesRemaining <= 1 && (phase == "swing" || phase == "hold" || phase == "swing_back");
            soilSettings.diagBlockDig = blockDig && lastSwing;
            soilSettings.diagBlockDeposit = blockDeposit && lastSwing;
        }
        if (stepCount == 300 && soilSettings != null)
            Debug.Log($"Tb20eDigSwingTest[{label}]: machine max speeds at rest lin={soilSettings.diagMachineMaxLinear} ({soilSettings.diagMachineMaxLinearName}) ang={soilSettings.diagMachineMaxAngular} ({soilSettings.diagMachineMaxAngularName})");
        if (noDeposit) RemoveRocksAwayFromBucket();
        if (stepCount % PayloadCountInterval == 1) CountPayload();

        // 1. 段を進め、レバーを決める
        float boomLever = 0, armLever = 0, bucketLever = 0, swingLever = 0;
        if (!StepPhase(t, ref boomLever, ref armLever, ref bucketLever, ref swingLever)) { Finish(); return; }
        SetLever(controller.boom, boomLever);
        SetLever(controller.arm, armLever);
        SetLever(controller.bucket, bucketLever);
        SetLever(controller.swing, swingLever);

        // 2. 姿勢を測る
        float roll = RollDeg();
        float pitch = probe.PitchFrontDownDeg();
        float swingDeg = SwingFromStartDeg();
        float swingVel = swingBody.jointVelocity[0] * Mathf.Rad2Deg;
        float yawRate = -chassis.angularVelocity.y * Mathf.Rad2Deg;
        if (soilRest && phase == "press")
        {
            float bDrive = boomBody != null && boomBody.driveForce.dofCount > 0 ? Mathf.Abs(boomBody.driveForce[0]) : 0f;
            maxBoomDriveRest = Mathf.Max(maxBoomDriveRest, bDrive);
            lastBoomDriveRest = bDrive;
            maxTiltRest = Mathf.Max(maxTiltRest, probe.TiltFromStartDeg());
            maxPitchRest = Mathf.Max(maxPitchRest, Mathf.Abs(pitch));
        }
        if (phase == "swing" || phase == "hold")
        {
            float accel = Mathf.Abs(swingVel - prevSwingVel) / Time.fixedDeltaTime;
            maxSwingAccelDegps2 = Mathf.Max(maxSwingAccelDegps2, accel);
            maxChassisYawRateDegps = Mathf.Max(maxChassisYawRateDegps, Mathf.Abs(yawRate));
            float rollDev = Mathf.Abs(roll - rollAtSwingStart), pitchDev = Mathf.Abs(pitch - pitchAtSwingStart);
            if (phase == "swing") { maxRollDevSwing = Mathf.Max(maxRollDevSwing, rollDev); maxPitchDevSwing = Mathf.Max(maxPitchDevSwing, pitchDev); }
            else { maxRollDevHold = Mathf.Max(maxRollDevHold, rollDev); maxPitchDevHold = Mathf.Max(maxPitchDevHold, pitchDev); holdRoll.Add((t, roll)); }
        }
        prevSwingVel = swingVel;
        float boomSwingDeg = BoomSwingDeg();
        if (!float.IsNaN(boomSwingDeg))
        {
            if (phase == "settle") boomSwingRefDeg = boomSwingDeg;
            else
            {
                if (float.IsNaN(boomSwingRefDeg)) boomSwingRefDeg = boomSwingDeg;
                float dev = Mathf.Abs(boomSwingDeg - boomSwingRefDeg);
                boomSwingMaxDevDeg = Mathf.Max(boomSwingMaxDevDeg, dev);
                if (phase == "swing" || phase == "hold") boomSwingMaxDevSwingDeg = Mathf.Max(boomSwingMaxDevSwingDeg, dev);
            }
        }

        // 3. 1 行書く
        Vector3 com = chassis.transform.InverseTransformPoint(probe.MachineCenterOfMass());
        csv.Append(string.Join(",", F(t), phase, F(boomLever), F(armLever), F(bucketLever), F(swingLever), F(roll), F(pitch),
            F(probe.TiltFromStartDeg()), F(swingDeg), F(swingVel), F(Mathf.DeltaAngle(chassisYawStartDeg, chassis.rotation.eulerAngles.y)),
            F(yawRate), F(groundY - tip.position.y), F(HorizontalReach()), F(JointDeg(controller.boom)), F(JointDeg(controller.arm)),
            F(JointDeg(controller.bucket)), payloadCount.ToString(CultureInfo.InvariantCulture), F(payloadMassKg),
            totalRocks.ToString(CultureInfo.InvariantCulture), F(probe.ComForwardOfSwingAxis()), F(com.x),
            F(TerrainUnderTrack(leftTrack, 1)), F(TerrainUnderTrack(leftTrack, -1)),
            F(TerrainUnderTrack(rightTrack, 1)), F(TerrainUnderTrack(rightTrack, -1)),
            F(swingBody.driveForce[0]), controller.swing.isHolding ? "1" : "0", controller.swing.blockEngaged ? "1" : "0",
            SoilSynced() ? "1" : "0", SoilRockCount().ToString(CultureInfo.InvariantCulture),
            SoilWriteDelta(true).ToString(CultureInfo.InvariantCulture), SoilWriteDelta(false).ToString(CultureInfo.InvariantCulture),
            F(soilSettings != null ? soilSettings.DiagMachineSettledSeconds : -1f), F(soilSettings != null ? soilSettings.diagMachineMaxLinear : -1f), F(soilSettings != null ? soilSettings.diagMachineMaxAngular : -1f), F(boomSwingDeg)));
        csv.AppendLine();
    }

    /// <summary>
    /// 時刻と姿勢から段を進め、各軸のレバー量 [%] を返す。全段が終わったら false。
    /// 掘削の各段は「目標に届くか、最大時間が過ぎたら次へ」で進める（地形や土の粒で動きが毎回少し違うため）。
    /// </summary>
    bool StepPhase(float t, ref float boomLever, ref float armLever, ref float bucketLever, ref float swingLever)
    {
        float inPhase = t - phaseStart;
        switch (phase)
        {
            case "settle":
                if (t >= settleSeconds) Next("reach", t);
                return true;
            case "reach":
                armLever = ArmExtendLever;
                if (HorizontalReach() >= DigReachMeters || inPhase >= ReachMaxSeconds) Next("boom_down", t);
                return true;
            case "boom_down":
                boomLever = soilRest ? restLever : BoomDownLever;
                if ((soilRest && restContact && soilSettings != null && soilSettings.diagContactCalls > 0) ||
                    (!soilRest && probe.PitchFrontDownDeg() <= -BoomDownMaxPitchDeg) ||
                    groundY - tip.position.y >= (soilRest ? restDepthMeters : DigDepthMeters) || inPhase >= (soilRest ? 3f * BoomDownMaxSeconds : BoomDownMaxSeconds)) Next(soilRest ? (restPressSeconds > 0f ? "press" : "soilrest") : "curl", t);
                return true;
            case "press":
                boomLever = restLever;
                if (inPhase >= restPressSeconds) Next("soilrest", t);
                return true;
            case "soilrest":
                // レバーを 0 にして静止し、刃先の沈み込みを見る（CSV の tip_below_ground_m）
                return inPhase < SoilRestSeconds;
            case "curl":
                // アームを引いて刃先を手前へ引きずり、同時にバケットを巻き込んで土を抱える
                armLever = -ArmExtendLever;
                bucketLever = bucketCurlLever;
                if (inPhase >= (cyclesRemaining > 1 ? CurlSeconds : curlSeconds)) Next("boom_up", t);
                return true;
            case "boom_up":
                boomLever = -BoomDownLever;
                if (inPhase >= (cyclesRemaining > 1 ? BoomUpSeconds : boomUpSeconds)) Next("rest", t);
                return true;
            case "rest":
                if (inPhase >= PreSwingRestSeconds)
                {
                    if (dropSoil && cyclesRemaining == 1) DropAllRocks();
                    // 測る旋回ごとに最大値を数え直す（途中の周回の値を最後の旋回に混ぜない）
                    maxRollDevSwing = maxRollDevHold = maxPitchDevSwing = maxPitchDevHold = 0;
                    maxSwingAccelDegps2 = maxChassisYawRateDegps = 0;
                    holdRoll.Clear();
                    CountPayload();
                    swingStartTime = t;
                    rollAtSwingStart = RollDeg();
                    pitchAtSwingStart = probe.PitchFrontDownDeg();
                    payloadAtSwingStartKg = payloadMassKg;
                    payloadCountAtSwingStart = payloadCount;
                    if (digDrive && cyclesRemaining == 1 && crawlerTracks != null)
                    {
                        digDriveStartPos = chassis.position;
                        digDriveMaxTiltDeg = digDriveMaxYawRateDegps = digDriveMaxRollDeg = digDriveMaxPitchDeg = digDriveForwardM = 0;
                        Next("drive_into_trench", t);
                        return true;
                    }
                    swingStartDeg = swingBody.jointPosition[0] * Mathf.Rad2Deg;
                    Next("swing", t);
                }
                return true;
            case "drive_into_trench":
                SendDriveTwist(DigDriveSpeedMps, 0f);
                {
                    Vector3 d = chassis.position - digDriveStartPos;
                    digDriveForwardM = Mathf.Max(digDriveForwardM, Mathf.Sqrt(d.x * d.x + d.z * d.z));
                    digDriveMaxTiltDeg = Mathf.Max(digDriveMaxTiltDeg, probe.TiltFromStartDeg());
                    digDriveMaxRollDeg = Mathf.Max(digDriveMaxRollDeg, Mathf.Abs(RollDeg()));
                    digDriveMaxPitchDeg = Mathf.Max(digDriveMaxPitchDeg, Mathf.Abs(probe.PitchFrontDownDeg()));
                    digDriveMaxYawRateDegps = Mathf.Max(digDriveMaxYawRateDegps, Mathf.Abs(chassis.angularVelocity.y * Mathf.Rad2Deg));
                }
                if (inPhase >= DigDriveSeconds)
                {
                    SendDriveTwist(0f, 0f);
                    Next("drive_stop", t);
                }
                return true;
            case "drive_stop":
                SendDriveTwist(0f, 0f);
                digDriveMaxTiltDeg = Mathf.Max(digDriveMaxTiltDeg, probe.TiltFromStartDeg());
                digDriveMaxRollDeg = Mathf.Max(digDriveMaxRollDeg, Mathf.Abs(RollDeg()));
                digDriveMaxPitchDeg = Mathf.Max(digDriveMaxPitchDeg, Mathf.Abs(probe.PitchFrontDownDeg()));
                digDriveMaxYawRateDegps = Mathf.Max(digDriveMaxYawRateDegps, Mathf.Abs(chassis.angularVelocity.y * Mathf.Rad2Deg));
                return inPhase < DigDriveStopSeconds;
            case "swing":
                swingLever = swingLeverPercent;
                if (SwingFromStartDeg() >= SwingTargetDeg || inPhase >= SwingTimeoutSeconds)
                {
                    releaseTime = t; swingAtRelease = SwingFromStartDeg();
                    swingLever = 0;
                    Next("hold", t);
                }
                return true;
            case "hold":
                if (cyclesRemaining > 1)
                {
                    // 途中の周回: 1 s 止めてから放土へ
                    if (inPhase >= 1.0f) Next("dump", t);
                    return true;
                }
                return inPhase < HoldAfterReleaseSeconds;
            case "dump":
                // バケットを開いて土を落とす（巻き込みと逆向き、可動域の端まで届く長さ）
                bucketLever = -bucketCurlLever;
                if (inPhase >= DumpSeconds) Next("swing_back", t);
                return true;
            case "swing_back":
                swingLever = -swingLeverPercent;
                if (SwingFromStartDeg() <= 1.0f || inPhase >= SwingTimeoutSeconds)
                {
                    swingLever = 0;
                    cyclesRemaining--;
                    Next("reach", t);
                }
                return true;
        }
        return false;
    }

    void Next(string nextPhase, float t)
    {
        Debug.Log($"Tb20eDigSwingTest[{label}]: t={t:0.000} {phase} -> {nextPhase} payload={payloadCount} ({payloadMassKg:0.0} kg)");
        phase = nextPhase;
        phaseStart = t;
    }

    /// <summary>
    /// 車体（下部走行体の Rigidbody）のロール角 [deg]。車体の +x（右）がワールドで上を向く向き＝右側が上がる向きを正とする。
    /// 開始時からの変化ではなく水平面に対する角度。
    /// </summary>
    float RollDeg()
    {
        Vector3 right = chassis.transform.right;
        return Mathf.Asin(Mathf.Clamp(right.y, -1f, 1f)) * Mathf.Rad2Deg;
    }

    /// <summary>
    /// 履帯の前端（end=+1）か後端（end=-1）の真下の地形の高さ [m]（開始時の地面 groundY からの差）。
    /// 掘削で地形（TerrainCollider）が書き換わり、履帯の下が盛り上がったり削れたりしたかを見る。
    /// 履帯がない時は NaN。
    /// </summary>
    float TerrainUnderTrack(Collider[] track, int end)
    {
        if (terrain == null || track.Length == 0 || track[0] == null) return float.NaN;
        var b = track[0].bounds;
        foreach (var c in track) if (c != null) b.Encapsulate(c.bounds);
        // 履帯の前後端の少し内側（端から 0.1 m）で測る。端ちょうどだと隣のセルの高さを拾いやすいため。
        Vector3 fwd = chassis.transform.forward; fwd.y = 0; fwd.Normalize();
        float half = Mathf.Abs(Vector3.Dot(b.extents, new Vector3(Mathf.Abs(fwd.x), 0, Mathf.Abs(fwd.z)))) - 0.1f;
        Vector3 p = b.center + fwd * (end * half);
        return terrain.SampleHeight(p) + terrain.transform.position.y - groundY;
    }

    /// <summary>機体の部品に Tb20eContactLogger を付け、この試験の接触の記録へ書かせる。</summary>
    void AttachContactLogger(GameObject go)
    {
        // ?? は使わない（エディタの GetComponent は見つからない時に Unity 流の「null に等しい」物を返すため）
        var logger = go.GetComponent<Tb20eContactLogger>();
        if (logger == null) logger = go.AddComponent<Tb20eContactLogger>();
        logger.sink = contacts;
        logger.machineRoot = controller.transform;
    }

    /// <summary>
    /// 前回の呼び出しから SoilParticleSettings が地形の高さを当たり判定へ写したか（syncPeriod ごとに
    /// 経過時間を 0 に戻すので、値が減ったら写した）。読めない時は false。
    /// </summary>
    bool SoilSynced()
    {
        if (soilSettings == null || soilTimeElapsed == null) return false;
        float elapsed = (float)soilTimeElapsed.GetValue(soilSettings);
        bool synced = elapsed < prevSoilElapsed;
        prevSoilElapsed = elapsed;
        return synced;
    }

    /// <summary>前回の呼び出しから SoilParticleSettings が地形へ書いた回数（modify=true: 掘削・粒回収、false: syncPeriod ごとの機体周り）。</summary>
    int SoilWriteDelta(bool modify)
    {
        if (soilSettings == null) return 0;
        int now = modify ? soilSettings.diagModifyCount : soilSettings.diagPeriodicSyncCount;
        int d = now - (modify ? prevModifyCount : prevPeriodicSyncCount);
        if (modify) prevModifyCount = now; else prevPeriodicSyncCount = now;
        return d;
    }

    /// <summary>SoilParticleSettings が管理している土の粒の数。読めない時は -1。</summary>
    int SoilRockCount()
    {
        if (soilSettings == null || soilRocks == null) return -1;
        return soilRocks.GetValue(soilSettings) is System.Collections.ICollection list ? list.Count : -1;
    }

    /// <summary>旋回を始めた時からの旋回角の変化の大きさ [deg]。</summary>
    float SwingFromStartDeg() => Mathf.Abs(swingBody.jointPosition[0] * Mathf.Rad2Deg - swingStartDeg);

    static float JointDeg(Tb20eLeverController.LeverAxis axis) => axis.targetArticulationBody.jointPosition[0] * Mathf.Rad2Deg;

    float HorizontalReach()
    {
        var d = tip.position - chassis.position; d.y = 0; return d.magnitude;
    }

    /// <summary>
    /// バケットの重心から BucketPayloadRadius 以内にある土の粒の数と合計質量 [kg] を数え直す。
    /// 粒は SoilParticleSettings が RockObjectDetector を付けて作るので、それで見分ける。
    /// </summary>
    void CountPayload()
    {
        var rocks = FindObjectsOfType<RockObjectDetector>();
        totalRocks = rocks.Length;
        payloadCount = 0; payloadMassKg = 0;
        Vector3 center = bucketBody.worldCenterOfMass;
        foreach (var rock in rocks)
        {
            if ((rock.transform.position - center).sqrMagnitude > BucketPayloadRadius * BucketPayloadRadius) continue;
            payloadCount++;
            var rb = rock.GetComponent<Rigidbody>();
            if (rb != null) payloadMassKg += rb.mass;
        }
    }

    /// <summary>"_nodeposit" 用。バケットから NoDepositDistance より離れた粒を、地形へ戻る前に消す。</summary>
    void RemoveRocksAwayFromBucket()
    {
        Vector3 center = bucketBody.worldCenterOfMass;
        foreach (var rock in FindObjectsOfType<RockObjectDetector>())
            if ((rock.transform.position - center).sqrMagnitude > NoDepositDistance * NoDepositDistance) Destroy(rock.gameObject);
    }

    /// <summary>"_dropsoil" 用。土の粒をすべて消す（バケットの荷だけをなくし、姿勢・地形は変えない）。</summary>
    void DropAllRocks()
    {
        int n = 0;
        foreach (var rock in FindObjectsOfType<RockObjectDetector>()) { Destroy(rock.gameObject); n++; }
        Debug.Log($"Tb20eDigSwingTest[{label}]: dropped {n} rocks");
    }

    /// <summary>ラベル中の "<prefix><数値>" を読む。例: label="x_resp0.5" で prefix="_resp" なら 0.5。</summary>
    bool TryLabelNumber(string prefix, out float value)
    {
        // prefix の直後の数値（小数・指数を含まない単純な形）にマッチ。例: "_swk200000" → "200000"
        var m = Regex.Match(label, Regex.Escape(prefix) + @"([0-9]+(?:\.[0-9]+)?)");
        value = 0;
        return m.Success && float.TryParse(m.Groups[1].Value, NumberStyles.Float, CultureInfo.InvariantCulture, out value);
    }

    /// <summary>旋回軸の駆動・上部旋回体の質量と慣性・土の粒の質量を、要約に書くための文字列にする。</summary>
    string DriveReport()
    {
        var d = swingBody.xDrive;
        var s = controller.swing;
        var text = new StringBuilder();
        text.AppendLine($"swing_axis full_speed_degps={F(s.fullLeverTargetSpeedDegPerSecond)} response_s={F(s.responseTimeSeconds)} " +
                        $"velocityResistance={F(s.velocityResistance)} neutralHoldStiffness={F(s.neutralHoldStiffness)} " +
                        $"xDrive_forceLimit={F(d.forceLimit)} xDrive_damping={F(d.damping)} xDrive_stiffness={F(d.stiffness)} lever={F(swingLeverPercent)} curl_s={F(curlSeconds)} boomup_s={F(boomUpSeconds)} bucket_curl_lever={F(bucketCurlLever)}");
        text.AppendLine($"swing_body {swingBody.name} mass={F(swingBody.mass)} inertia={swingBody.inertiaTensor.ToString("F2")} " +
                        $"solverIterations={swingBody.solverIterations} solverVelocityIterations={swingBody.solverVelocityIterations}");
        text.AppendLine($"chassis mass={F(chassis.mass)} inertia={chassis.inertiaTensor.ToString("F2")} com_local={chassis.centerOfMass.ToString("F3")} " +
                        $"machine_mass={F(probe.MachineMass())} fixedDeltaTime={F(Time.fixedDeltaTime)}");
        var soil = FindObjectOfType<SoilParticleSettings>();
        if (soil != null && soil.rockPrefab != null)
        {
            var rb = soil.rockPrefab.GetComponent<Rigidbody>();
            text.AppendLine($"soil enable={soil.enable} rock_mass_kg={(rb != null ? F(rb.mass) : "none")} radius={F(soil.particleVisualRadius)} ignore_crawler={soil.ignoreCrawlerParticleCollisions}");
            // 粒 1 個を地形へ戻した時（ModifyTerrain）の高さの変化。ModifyTerrain は体積を 3×3 セルへ均等に
            // 足す値へ換算するので、中心 1 セルの高さの変化 ＝ 体積 / (9 × セル面積)（体積保存の高さ）になる。
            // 体積は粒 1 個分（基準体積 × particleVolumeMultiplier）。terrain_dv_per_particle_volume は
            // 地形の体積変化 / 粒の体積（1 なら一致。2026-12-21 の修正前は固定係数で約 3.05 だった）。
            var td = soil.GetComponent<Terrain>().terrainData;
            float baseVolume = 4f / 3f * Mathf.PI * Mathf.Pow(soil.particleVisualRadius, 3);
            float particleVolume = baseVolume * Mathf.Max(1f, soil.particleVolumeMultiplier);
            float cell = td.size.x / (td.heightmapResolution - 1);
            text.AppendLine($"terrain size={td.size.ToString("F2")} heightmap_res={td.heightmapResolution} cell_m={F(cell)} " +
                            $"base_volume_m3={F(baseVolume)} particle_volume_m3={F(particleVolume)} height_per_particle_deposit_m={F(particleVolume / 9f / (cell * cell))} " +
                            $"terrain_dv_per_particle_volume=1");
        }
        return text.ToString();
    }

    /// <summary>
    /// 体積の収支を 2 行で返す。1 行目は試験が終わった時点そのまま、2 行目は残っている粒をすべて地形へ戻した後。
    /// 地形の体積変化は、Play 開始時の高さとの差 × セル面積で数える（物理が見る TerrainData と GPU 側の 2 通り）。
    /// ModifyTerrain へ渡す量 1 に対し地形の体積は scale 倍変わる。換算は ModifyTerrain が体積に合わせるので scale は 1
    /// （2026-12-21 の修正前は固定係数で約 3.05 倍だった）。粒が全部戻れば
    /// 「地形の体積変化 ＝ −scale × (粒のまま残る体積＋機体の下で消した体積＋地形から削って粒にしていない端数)」となるはず。
    /// err_pct はその食い違いを、掘った量の地形換算（scale × dig_requested）に対する % で表す。
    /// 端数は力に応じた掘削（硬さの設定あり）でだけ、削った後に粒の分へ数える。従来の掘削では削る前に積むので数えない。
    /// </summary>
    string VolumeBalanceReport()
    {
        var text = new StringBuilder();
        const double scale = 1.0;
        for (int phase = 0; phase < 2; phase++)
        {
            if (captureShots && phase == 0) CaptureTerrainShots("end");
            if (phase == 1)
            {
                soilSettings.DiagDepositAllNow();
                if (captureShots) CaptureTerrainShots("after_return");
            }
            double dvPhys = soilSettings.DiagTerrainVolumeChange(out double dvGpu);
            double fraction = soilSettings.HardnessActive ? soilSettings.DiagPendingParticleVolume() : 0.0;
            double notReturned = soilSettings.DiagParticleHeldVolume() + soilSettings.diagDiscardedUnderBodyM3 + fraction;
            double expected = -scale * notReturned;
            double dug = scale * soilSettings.diagDigRequestedM3;
            text.AppendLine($"volume_balance {(phase == 0 ? "at_end" : "after_return_all")} scale={F((float)scale)} dig_requested_m3={F(soilSettings.diagDigRequestedM3)} deposit_requested_m3={F(soilSettings.diagDepositRequestedM3)} " +
                            $"held_particles_m3={F(soilSettings.DiagParticleHeldVolume())} discarded_under_body_m3={F(soilSettings.diagDiscardedUnderBodyM3)} pending_fraction_m3={F((float)fraction)} " +
                            $"dug_terrain_m3={F((float)dug)} terrain_dv_physics_m3={F((float)dvPhys)} terrain_dv_gpu_m3={F((float)dvGpu)} expected_dv_m3={F((float)expected)} " +
                            $"err_physics_pct={F(dug > 0 ? (float)((dvPhys - expected) / dug * 100) : float.NaN)} err_gpu_pct={F(dug > 0 ? (float)((dvGpu - expected) / dug * 100) : float.NaN)}");
        }
        text.AppendLine(soilSettings.DiagHeightStats());
        // 掘る側と戻す側の 1 回分の高さ変化を、機体から離れた点（機体の 8 m 前方）で比べる
        Vector3 probePoint = chassis.position + chassis.transform.forward * 8f;
        text.AppendLine(soilSettings.DiagProbeUnitResponse(probePoint, Mathf.Max(1f, soilSettings.particleVolumeMultiplier) * 4f / 3f * Mathf.PI * Mathf.Pow(soilSettings.particleVisualRadius, 3)));
        return text.ToString();
    }

    /// <summary>旋回停止後に、ロールが終値から RollSettleBandDeg 以内へ収まるまでの時間 [s]。収まらなければ NaN。</summary>
    float RollSettleTime(out float finalRoll)
    {
        finalRoll = holdRoll.Count > 0 ? holdRoll[holdRoll.Count - 1].roll : float.NaN;
        float lastOutside = releaseTime;
        foreach (var (t, roll) in holdRoll)
            if (Mathf.Abs(roll - finalRoll) > RollSettleBandDeg) lastOutside = t;
        // 記録の最後 0.5 s まで外れていたら、収まったとはいえない
        if (holdRoll.Count == 0 || lastOutside > holdRoll[holdRoll.Count - 1].t - 0.5f) return float.NaN;
        return lastOutside - releaseTime;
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
        File.WriteAllText(Path.Combine(BridgeDir, $"motion_test_{label}.contacts.csv"), contacts.ToString());
        if (soilSettings != null) soilSettings.DumpDiagContacts(Path.Combine(BridgeDir, $"motion_test_{label}.soil.csv"));
        if (soilSettings != null) File.WriteAllText(Path.Combine(BridgeDir, $"motion_test_{label}.modify.csv"), "t,caller,x,z,dist_m,under_body,track_dist_m\n" + soilSettings.diagModifyLog);
        if (soilSettings != null) File.WriteAllText(Path.Combine(BridgeDir, $"motion_test_{label}.roll.csv"), "t,reason,tag,touched,end_horiz_m,end_path_m,end_time_s,stopped,stop_horiz_m,stop_time_s,dy_m\n" + soilSettings.diagRollLog);
        // 終了後（Exit までの間）に届く接触の通知は書かない
        foreach (var logger in controller.GetComponentsInChildren<Tb20eContactLogger>(true)) logger.sink = null;
        float settle = RollSettleTime(out float finalRoll);
        var summary = new StringBuilder($"label={label}\n");
        summary.Append(DriveReport());
        summary.AppendLine($"payload_at_swing_start rocks={F(payloadCountAtSwingStart)} mass_kg={F(payloadAtSwingStartKg)} total_rocks={totalRocks}");
        summary.AppendLine($"swing_start_t={F(swingStartTime)} release_t={F(releaseTime)} swing_at_release_deg={F(swingAtRelease)} " +
                           $"swing_final_deg={F(SwingFromStartDeg())} max_swing_accel_degps2={F(maxSwingAccelDegps2)} max_chassis_yaw_rate_degps={F(maxChassisYawRateDegps)}");
        if (soilSettings != null)
            summary.AppendLine($"soil hardness={soilSettings.hardnessPreset} threshold_N={F(soilSettings.EffectiveDigThresholdN)} rate_m3_per_Ns={soilSettings.EffectiveDigVolumeRate.ToString("G4", CultureInfo.InvariantCulture)} " +
                               $"dig_events={soilSettings.diagDigEvents} rocks_spawned={soilSettings.diagRocksSpawned} removed_m3={F(soilSettings.diagRemovedVolume)} " +
                               $"contact_calls={soilSettings.diagContactCalls} max_contact_force_N={F(soilSettings.diagMaxContactForceN)} below_threshold_calls={soilSettings.diagBelowThresholdCalls}");
        if (soilSettings != null)
            summary.AppendLine(soilSettings.DiagSpawnSummary());
        if (soilSettings != null)
            summary.AppendLine(soilSettings.DiagTrackTerrainSummary());
        if (soilSettings != null)
            summary.AppendLine(soilSettings.DiagDugPaintSummary());
        if (digDrive)
            summary.AppendLine($"dig_drive forward_m={F(digDriveForwardM)} max_tilt_deg={F(digDriveMaxTiltDeg)} max_roll_deg={F(digDriveMaxRollDeg)} " +
                               $"max_pitch_deg={F(digDriveMaxPitchDeg)} max_yaw_rate_degps={F(digDriveMaxYawRateDegps)}");
        if (soilSettings != null)
            summary.AppendLine($"deposit swing_travel_only={soilSettings.settleCheckSwingAndTravelOnly} settle_s={F(soilSettings.deferredDepositSettleSeconds)} count={soilSettings.diagDepositCount} " +
                               $"age_mean_s={F(soilSettings.diagDepositCount > 0 ? (float)(soilSettings.diagDepositAgeSum / soilSettings.diagDepositCount) : float.NaN)} age_max_s={F(soilSettings.diagDepositAgeMax)} rocks_left={SoilRockCount()}");
        if (soilSettings != null)
            summary.AppendLine(WaitBreakdownReport());
        if (soilSettings != null)
            summary.AppendLine(soilSettings.DiagRollSummary());
        if (soilSettings != null)
            summary.AppendLine($"edge require={soilSettings.requireEdgeEntry} pressure_kpa={F(soilSettings.edgePenetrationPressureKPa)} max_kpa={F(soilSettings.diagMaxEdgePressureKPa)} " +
                               $"accepted={soilSettings.diagEdgeAccepted} rej_not_edge={soilSettings.diagEdgeRejectNotEdge} rej_angle={soilSettings.diagEdgeRejectAngle} rej_pressure={soilSettings.diagEdgeRejectPressure}");
        if (soilRest)
            summary.AppendLine($"rest_press_boom_drive_max_Nm={F(maxBoomDriveRest)} rest_press_boom_drive_last_Nm={F(lastBoomDriveRest)} rest_press_tilt_max_deg={F(maxTiltRest)} rest_press_pitch_max_deg={F(maxPitchRest)}");
        summary.AppendLine($"roll_at_swing_start_deg={F(rollAtSwingStart)} roll_max_dev_swing_deg={F(maxRollDevSwing)} " +
                           $"roll_max_dev_hold_deg={F(maxRollDevHold)} roll_final_deg={F(finalRoll)} roll_settle_s={F(settle)} " +
                           $"pitch_max_dev_swing_deg={F(maxPitchDevSwing)} pitch_max_dev_hold_deg={F(maxPitchDevHold)}");
        if (soilSettings != null) summary.Append(VolumeBalanceReport());
        summary.AppendLine(FrameTimeReport());
        if (boomSwingBody != null)
            summary.AppendLine($"boom_swing stiffness={F(boomSwingBody.xDrive.stiffness)} damping={F(boomSwingBody.xDrive.damping)} " +
                               $"ref_deg={F(boomSwingRefDeg)} max_dev_deg={F(boomSwingMaxDevDeg)} max_dev_swing_hold_deg={F(boomSwingMaxDevSwingDeg)} final_deg={F(BoomSwingDeg())}");
        File.WriteAllText(Path.Combine(BridgeDir, $"motion_test_{label}.summary.txt"), summary.ToString());
        File.WriteAllText(Path.Combine(BridgeDir, "push_test_done"), label);
        Debug.Log("Tb20eDigSwingTest:\n" + summary);
        csv = null;
        enabled = false;
        // 掘削で書き換えた地形を Play 開始時の高さへ戻す。SoilParticleSettings は Play 終了時（OnApplicationQuit）に
        // 戻すが、バッチモードで Play 中に Exit するとそれが呼ばれず、掘った地形が TerrainData のアセットに
        // 保存されて次の試験の初期条件が変わってしまう（2026-12-16 に New Terrain.asset の変更で確認）。
        foreach (var soil in FindObjectsOfType<SoilParticleSettings>())
            soil.SendMessage("OnApplicationQuit", SendMessageOptions.DontRequireReceiver);
#if UNITY_EDITOR
        // Tb20eMotionTest と同じ理由（Play 終了後の待ちが動かないことがある）で、バッチモードではここで終了する。
        if (Application.isBatchMode) UnityEditor.EditorApplication.Exit(0);
#endif
    }

    /// <summary>ブームスイング関節の角度 [deg]。関節が無効（リンク未生成）の時は NaN。</summary>
    float BoomSwingDeg() =>
        boomSwingBody != null && boomSwingBody.enabled && boomSwingBody.jointPosition.dofCount > 0
            ? boomSwingBody.jointPosition[0] * Mathf.Rad2Deg : float.NaN;

    /// <summary>DiffDriveController の ROS 指令受け口と同じ経路で走行速度を送る。</summary>
    void SendDriveTwist(float linear, float angular)
    {
        if (diffDrive == null || executeTwist == null) return;
        var twist = new TwistMsg();
        twist.linear.x = linear;
        twist.angular.z = angular;
        executeTwist.Invoke(diffDrive, new object[] { twist });
    }

    /// <summary>
    /// 現在の TerrainData のレイヤー・alphamap 構成をログとファイルへ書く（_shot 時のみ）。
    /// 実行時にどの層が使われているかを現物確認するための診断。
    /// </summary>
    void WriteTerrainInfo()
    {
        if (terrain == null || terrain.terrainData == null) return;
        var td = terrain.terrainData;
        var sb = new StringBuilder();
        sb.AppendLine($"terrain_name={terrain.name} data_name={td.name} size={td.size} heightmap_res={td.heightmapResolution} alphamap_res={td.alphamapResolution} alphamap_layers={td.alphamapLayers}");
        var layers = td.terrainLayers;
        sb.AppendLine($"layer_count={(layers != null ? layers.Length : 0)}");
        if (layers != null)
        {
            for (int i = 0; i < layers.Length; i++)
            {
                var l = layers[i];
                if (l == null) { sb.AppendLine($"layer[{i}]=null"); continue; }
                sb.AppendLine($"layer[{i}] name={l.name} diffuse={(l.diffuseTexture != null ? l.diffuseTexture.name : "null")} normal={(l.normalMapTexture != null ? l.normalMapTexture.name : "null")} mask={(l.maskMapTexture != null ? l.maskMapTexture.name : "null")} tile={l.tileSize} remapMin={l.diffuseRemapMin} remapMax={l.diffuseRemapMax} smooth={F(l.smoothness)} metallic={F(l.metallic)}");
            }
        }
        Directory.CreateDirectory(BridgeDir);
        File.WriteAllText(Path.Combine(BridgeDir, $"terrain_info_{label}.txt"), sb.ToString());
        Debug.Log($"Tb20eDigSwingTest[{label}] terrain info:\n{sb}");
    }

    /// <summary>
    /// 掘削・放土範囲を固定のワールド座標（Play 開始時の機体基準）から RenderTexture に描いて PNG 保存する。
    /// 変更前後で完全に同じ視点・画角を保つために開始時の姿勢でカメラ位置を決める。
    /// </summary>
    void CaptureTerrainShots(string tag)
    {
        if (terrain == null) return;
        Directory.CreateDirectory(BridgeDir);
        // 掘削点（前方 約 2.0 m）と機体を中央に収めるため、車体中心から前方 1.6 m を注視点にする。
        Vector3 focus = new Vector3(chassisStartPos.x, groundY, chassisStartPos.z) + chassisStartForward * 1.6f;

        // 真上（正射影）: 掘削セルと堆積セルの範囲・色味を歪みなく比較する。
        RenderCameraToPng(
            focus + Vector3.up * 8.0f,
            Quaternion.Euler(90f, chassisYawStartDeg, 0f),
            true, 3.2f, 50f, 1024, 1024,
            Path.Combine(BridgeDir, $"shot_{label}_{tag}_top.png"));

        // 斜め俯瞰（透視投影）: 穴の深さ・盛り上がり・バケット位置を合わせて確認する。
        Vector3 obliquePos = focus + chassisStartForward * 2.8f + chassisStartRight * 3.4f + Vector3.up * 3.2f;
        Quaternion obliqueRot = Quaternion.LookRotation((focus + Vector3.up * 0.2f) - obliquePos, Vector3.up);
        RenderCameraToPng(
            obliquePos, obliqueRot,
            false, 0f, 48f, 1024, 768,
            Path.Combine(BridgeDir, $"shot_{label}_{tag}_oblique.png"));
    }

    /// <summary>指定姿勢に一時カメラを置いて RenderTexture 経由で PNG を保存し、後片付けする。</summary>
    void RenderCameraToPng(Vector3 pos, Quaternion rot, bool ortho, float orthoSize, float fov, int width, int height, string outPath)
    {
        var camObj = new GameObject("Tb20eTempShotCam");
        camObj.transform.SetPositionAndRotation(pos, rot);
        var cam = camObj.AddComponent<Camera>();
        cam.enabled = false;
        cam.orthographic = ortho;
        cam.orthographicSize = orthoSize;
        cam.fieldOfView = fov;
        cam.nearClipPlane = 0.05f;
        cam.farClipPlane = 100f;
        cam.clearFlags = CameraClearFlags.SolidColor;
        cam.backgroundColor = new Color(0.55f, 0.65f, 0.78f, 1f);

        var rt = new RenderTexture(width, height, 24, RenderTextureFormat.ARGB32);
        var prevRT = RenderTexture.active;
        cam.targetTexture = rt;
        cam.Render();
        RenderTexture.active = rt;
        var tex = new Texture2D(width, height, TextureFormat.RGB24, false);
        tex.ReadPixels(new Rect(0, 0, width, height), 0, 0);
        tex.Apply();
        File.WriteAllBytes(outPath, tex.EncodeToPNG());

        cam.targetTexture = null;
        RenderTexture.active = prevRT;
        Destroy(tex);
        Destroy(rt);
        Destroy(camObj);
        Debug.Log($"Tb20eDigSwingTest[{label}] saved shot: {outPath}");
    }

    static Transform FindDeep(Transform root, string name)
    {
        foreach (var t in root.GetComponentsInChildren<Transform>(true))
            if (t.name == name) return t;
        return null;
    }

    static string F(float v) => v.ToString("0.#####", CultureInfo.InvariantCulture);
}
