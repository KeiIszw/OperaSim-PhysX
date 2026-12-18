// TB20e の質量・重心・関節の押す力を、竹内製作所の公開仕様にそろえてシーンへ書き込むエディタ用ツール。
//
// 目的: 以前は「車体 Rigidbody 1000 kg ＋ 関節系の根元 1000 kg ＋ 仮置きの重り 1000 kg、作業機は各1 kg」
//       という仮の設定で、上部旋回体のカウンタウエイトがなく、押す力は「10000 × 速度差[rad/s]」で
//       約3.5 kN·m に頭打ちしていた。硬い地面にブームを押し付けても車体が持ち上がらない原因になるため、
//       実機の運転質量と掘削力に合わせる。
// 使い方（Editor を閉じた状態で）:
//   Unity -batchmode -nographics -quit -projectPath <OperaSim-PhysX> \
//         -executeMethod Tb20ePhysicsCalibration.ApplyToScenes -logFile <log>
//   メニュー「Tools/TB20e/質量と押す力を仕様に合わせる」からも実行できる（今開いているシーンが対象）。
// 副作用: SimpleScene と HttpScene の TB20e を書き換えて保存し、仮の重り「weihgt」を削除する。
//         変更前後の値を <一時フォルダ>/tb20e_unity_bridge/physics_calibration.txt に書く。
//         何度実行しても同じ値になる（既に削除した重りは探さない）。
//
// 出典（2026-12-14 確認）: Takeuchi TB20e Brochure（takeuchi-mfg.co.uk, 2023年11月版・2024年4月版）
//   運転質量 1,930 kg（キャノピー）、システム圧 206 bar、バケット最大掘削力 13.7 kN、
//   アーム最大掘削力 8.1 kN、最大掘削半径 4,035 mm。部品ごとの質量・シリンダ径・旋回トルクは公開されていない。
using System.Collections.Generic;
using System.IO;
using System.Text;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

public static class Tb20ePhysicsCalibration
{
    static readonly string[] Scenes = {"Assets/Scenes/SimpleScene.unity", "Assets/Scenes/HttpScene.unity"};

    // ---- 1. 質量 [kg]。合計が運転質量 1,930 kg になるように配分する ----
    // 部品ごとの公開値がないため、2 t 級ミニショベルで一般的な配分（下部走行体 約3割、上部旋回体 約5割、
    // 作業機 約1.3割）を目安にした推定値。上部旋回体にはバッテリー（24.6 kWh）・カウンタウエイト・
    // キャノピー・運転員（ISO 6016 の運転質量に含まれる 75 kg）を含める。
    static readonly Dictionary<string, float> LinkMass = new Dictionary<string, float>
    {
        {"base_link", 40f},             // 旋回輪の下側と下部フレーム上面（下部走行体の大半は車体 Rigidbody 側に持たせる）
        {"blade_link", 70f},            // ドーザブレードとシリンダ
        {"body_link", 1010f},           // 上部旋回体（フレーム、バッテリー、ポンプ、作動油タンク、カウンタウエイト、キャノピー、運転員）
        {"swing_link", 35f},            // ブームスイングのブラケットとスイングシリンダ
        {"boom_link", 95f},             // ブームとブームシリンダ
        {"arm_link", 55f},              // アームとアームシリンダ
        {"bucket_link", 40f},           // バケット（標準 0.04 m³ 級）
        {"bucket_cylinder_link", 10f},  // バケットシリンダのチューブ側
        {"bucket_rod_link", 5f},        // バケットシリンダのロッド側
        {"bucket_closed_links", 10f},   // バケットリンク
    };
    // 車輪（WheelCollider）を持つ車体 Rigidbody。履帯・下部フレーム・走行モータを代表させる。
    // サスペンションの力はこの Rigidbody に掛かるので、下部走行体の重さはこちらに置く。
    const float ChassisMass = 560f;

    // ---- 2. 上部旋回体の重心 ----
    // 自動計算だとキャノピーの当たり判定だけから重心が決まり、高さ約1.7 m の屋根付近になる。
    // 実機はカウンタウエイトとバッテリーが後方の低い位置にあるので、旋回中心から後ろへ 0.20 m、
    // 地面から 0.75 m に置く（後端旋回半径 1,075 mm の内側に収まる推定値）。
    const float UpperComBehindSwingAxis = 0.20f;
    const float UpperComAboveGround = 0.75f;

    // 当たり判定のないリンクへ明示する慣性モーメントの最小主軸値 [kg·m²]。
    // 薄い部品で特定の軸の慣性が極端に小さくなると、ArticulationBody のソルバが不安定になるのを防ぐ。
    const float MinPrincipalInertia = 0.02f;

    // ---- 2c. 車体 BoxCollider の最低地上高 ----
    // 出典: Takeuchi TB20e Brochure（TMHA 2023 仕様書、記号 N）: 最低地上高 205 mm。
    // 履帯底面（車体ローカル y ≈ -0.436 m）から 0.205 m 上を BoxCollider 下端にし、
    // 左右履帯の内側隙間（x ∈ [-0.260, +0.260] m、幅 0.520 m）に収まる幅 0.50 m にして
    // 履帯・地面・上部旋回体（底面 y ≈ +0.003 m）と干渉しないようにする。
    const float TargetGroundClearanceMeters = 0.205f;
    const float ChassisBoxWidthMeters = 0.50f;
    const float ChassisBoxHeightMeters = 0.16f;
    const float ChassisBoxLengthMeters = 0.73f;
    const float ChassisBoxCenterZMeters = -0.09f;

    // ---- 3. 押す力 ----
    // Unity の速度駆動は「トルク = velocityResistance × (目標角速度 − 実角速度)[rad/s]」を forceLimit で切る。
    // 油圧は流量で速度が決まり、圧力がリリーフに達すると止まるので、全速の 10% 遅れたところで
    // 最大トルクに達する係数にする（0 に近いほど速度一定に近いが、係数が大きくなりすぎる）。
    const float SpeedDroopAtMaxTorque = 0.10f;
    const float BucketBreakoutForceN = 13700f;  // 仕様: バケット最大掘削力
    const float ArmDiggingForceN = 8100f;       // 仕様: アーム最大掘削力
    // ブームの力は公開されていない。ミニショベルではブームシリンダがアームシリンダより太く、
    // ブーム下げで機体前部を持ち上げられるのが普通なので、アーム関節トルクの 1.3 倍と推定する。
    const float BoomTorqueRatioToArm = 1.3f;
    // バケット関節から刃先までの距離 [m]。SimpleScene の Tip で 2026-12-14 に測った値。
    const float BucketTipRadiusMeasured = 0.496f;
    // ブレード（blade_link: 70 kg、重心腕長約 0.88 m → 自重トルク約 604 N·m）の保持設定。
    // 元の k=5000・c=50 のままだと自重で約 6.9° 下がって地面へ当たり、無操作でも車体が揺れて動いてしまう。
    // 臨界減衰付近（I≈54 kg·m² に対し 2*sqrt(k*I)≈6600）を上回る c=10000 と k=200000 で位置を保持する。
    const float BladeHoldStiffness = 200000f;
    const float BladeHoldDamping = 10000f;
    const float BladeHoldForceLimit = 100000f;
    // 旋回: 速度は仕様の旋回速度 7.6 rpm（TB20e Brochure 2024年4月版「Slew Speed」）。全レバーでこの速度にする。
    const float SwingSpeedRpm = 7.6f;
    // 旋回の最大トルク [N·m]。TB20e と同じ 2 t 級の公開仕様では旋回トルクが見つからなかった（2026-12-16 に
    // Takeuchi・Kubota・Volvo・Wacker Neuson の 1.8〜2 t 級を検索。載っているのは旋回速度だけ）。そこで
    // 旋回トルクを公開している Volvo EW65（6.5 t 級、12.3 kN·m）から、質量の 4/3 乗で換算した推定値
    // 12.3 kN·m × (2,011 kg / 6,500 kg)^(4/3) ≈ 2.6 kN·m を使う（推定。4/3 乗は、寸法が質量の 1/3 乗に比例し、
    // 旋回輪の径と油圧モータの押しのけ容積が寸法の 4 乗/3 乗程度で効くとみた目安）。以前の 68,000 N·m は
    // 実機の約 26 倍で、土に刺さったバケットを無理に横へ振れてしまい、車体が大きくロール・ヨーした。
    const float SwingMaxTorque = 2600f;

    /// <summary>バッチモード用。2つのシーンに適用して保存する。</summary>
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
            // 途中で失敗しても、どこまで変えたかを残す
            WriteReport(report);
        }
    }

    /// <summary>今開いているシーンに適用する（保存はしない）。</summary>
    [MenuItem("Tools/TB20e/質量と押す力を仕様に合わせる")]
    public static void ApplyToOpenScene()
    {
        var report = new StringBuilder();
        Apply(report);
        EditorSceneManager.MarkSceneDirty(EditorSceneManager.GetActiveScene());
        WriteReport(report);
    }

    static void Apply(StringBuilder report)
    {
        var controller = Object.FindObjectOfType<Tb20eLeverController>(true);
        if (controller == null) { report.AppendLine("Tb20eLeverController がない（スキップ）"); return; }
        var root = controller.transform;

        // 1. 仮置きの重りを消す（車体に FixedJoint で固定された 1000 kg の箱。当たり判定は無効だった）
        var weight = root.Find("weihgt");
        if (weight != null)
        {
            report.AppendLine($"remove {weight.name}: mass={weight.GetComponent<Rigidbody>()?.mass}");
            Undo.DestroyObjectImmediate(weight.gameObject);
        }

        // 2. 質量
        var chassis = root.GetComponent<Rigidbody>();
        Undo.RecordObject(chassis, "TB20e chassis mass");
        report.AppendLine($"chassis RB mass {chassis.mass} -> {ChassisMass}");
        chassis.mass = ChassisMass;
        float total = ChassisMass;
        foreach (var body in root.GetComponentsInChildren<ArticulationBody>(true))
        {
            if (!LinkMass.TryGetValue(body.name, out var mass)) continue;
            Undo.RecordObject(body, "TB20e link mass");
            report.AppendLine($"{body.name} mass {body.mass} -> {mass}");
            body.mass = mass;
            total += mass;
        }
        report.AppendLine($"total mass = {total} kg（運転質量 1930 kg）");

        // 2b. 当たり判定がないリンクの重心・慣性・重力（2026-12-18）
        // swing_link(35 kg) と bucket_closed_links(10 kg) は RevoluteJoint かつ Collider なしで
        // automaticCenterOfMass/Inertia=true のため、Play 中に inertia=(0,0,0), worldCenterOfMass=(0,0,0) となり
        // 45 kg 分の重力が接地反力から抜けていた。また bucket_cylinder_link(10 kg)・bucket_rod_link(5 kg) も
        // Collider なし・useGravity=false のため 15 kg 分が抜けていた（計 60 kg 欠落で静止反力が 1,870 kg 相当）。
        // 各リンク配下のアクティブな見た目メッシュの軸平行境界箱（AABB）を体積重みで合成し、
        // 形状中心の重心と直方体近似＋平行軸の定理による慣性テンソルを明示して useGravity=true にする。
        foreach (var linkName in new[] {"swing_link", "bucket_closed_links", "bucket_cylinder_link", "bucket_rod_link"})
        {
            var body = FindDeep(root, linkName)?.GetComponent<ArticulationBody>();
            if (body != null) ApplyMeshDerivedMassProperties(body, report);
        }

        // 2c. 車体 BoxCollider の最低地上高を実機仕様（205 mm）に合わせる（2026-12-18）
        // 元の center=(0, 0.15, -0.09), size=(0.80, 0.16, 0.73) は下端が地上 506 mm に浮き、
        // 幅 0.80 m は履帯高さへ下げると左右履帯と重なるため、履帯内側に収まる幅へ調整する。
        var chassisBox = root.GetComponent<BoxCollider>();
        if (chassisBox != null)
        {
            float trackBottomY = TrackBottomLocalY(root);
            float boxBottomY = trackBottomY + TargetGroundClearanceMeters;
            var newCenter = new Vector3(0f, boxBottomY + ChassisBoxHeightMeters * 0.5f, ChassisBoxCenterZMeters);
            var newSize = new Vector3(ChassisBoxWidthMeters, ChassisBoxHeightMeters, ChassisBoxLengthMeters);
            Undo.RecordObject(chassisBox, "TB20e chassis ground clearance");
            report.AppendLine($"chassis BoxCollider: center {chassisBox.center:F4}->{newCenter:F4}, size {chassisBox.size:F4}->{newSize:F4} (clearance={(boxBottomY - trackBottomY):F4} m)");
            chassisBox.center = newCenter;
            chassisBox.size = newSize;
            EditorUtility.SetDirty(chassisBox);
        }

        // 3. 上部旋回体の重心（ブームの向きを前として、旋回中心の後ろ・低い位置）
        var upper = controller.swing.targetArticulationBody;
        var boom = controller.boom.targetArticulationBody;
        Vector3 swingAxisPoint = Pivot(upper);
        Vector3 forward = Pivot(boom) - swingAxisPoint; forward.y = 0; forward.Normalize();
        float groundY = GroundHeight(root);
        var comWorld = swingAxisPoint - forward * UpperComBehindSwingAxis;
        comWorld.y = groundY + UpperComAboveGround;
        Undo.RecordObject(upper, "TB20e upper COM");
        report.AppendLine($"{upper.name} COM auto={upper.automaticCenterOfMass} {upper.centerOfMass} -> {upper.transform.InverseTransformPoint(comWorld)} (ground y={groundY:0.###})");
        upper.automaticCenterOfMass = false;
        upper.centerOfMass = upper.transform.InverseTransformPoint(comWorld);

        // 4. 押す力: 掘削力 × 関節から刃先までの距離 を最大トルクにし、速度駆動の係数をそこから決める
        // HttpScene のバケットには刃先の目印「Tip」がないので、その場合は SimpleScene の Tip で測った値を使う
        // （機体の形は同じ。当たり判定の最遠点で代用すると、バケット背面の角を拾って 0.77 m と大きく出た）。
        var bucketBody = controller.bucket.targetArticulationBody;
        var tip = FindDeep(root, "Tip");
        float bucketRadius = tip != null ? Vector3.Distance(Pivot(bucketBody), tip.position) : BucketTipRadiusMeasured;
        report.AppendLine($"bucket tip from {(tip != null ? "Tip" : "SimpleScene での実測値")}");
        float armRadius = Vector3.Distance(Pivot(controller.arm.targetArticulationBody), Pivot(controller.bucket.targetArticulationBody)) + bucketRadius;
        float bucketTorque = BucketBreakoutForceN * bucketRadius;
        float armTorque = ArmDiggingForceN * armRadius;
        float boomTorque = armTorque * BoomTorqueRatioToArm;
        report.AppendLine($"bucket radius {bucketRadius:0.###} m, arm radius {armRadius:0.###} m");
        Undo.RecordObject(controller, "TB20e drive limits");
        SetAxis(controller.boom, boomTorque, report, "boom");
        SetAxis(controller.arm, armTorque, report, "arm");
        SetAxis(controller.bucket, bucketTorque, report, "bucket");
        // 旋回: SimpleScene は 2026-12-16（ba5c406）に全開速度を手動で 20 deg/s に戻しているため、
        // 既存の速度・速度係数は上書きせず forceLimit（最大トルク 2,600 N·m）のみ仕様値へ揃える。
        var swingBody = controller.swing.targetArticulationBody;
        Undo.RecordObject(swingBody, "TB20e swing forceLimit");
        var swingDrive = swingBody.xDrive;
        report.AppendLine($"swing: keep fullSpeed={controller.swing.fullLeverTargetSpeedDegPerSecond} deg/s, forceLimit {swingDrive.forceLimit} -> {SwingMaxTorque:0} N·m");
        swingDrive.forceLimit = SwingMaxTorque;
        swingBody.xDrive = swingDrive;
        EditorUtility.SetDirty(controller);

        // 5. ブレードの保持剛性: 質量を 70 kg へ増やした分、自重で下がって地面に当たらないよう保持を強める
        var blade = FindDeep(root, "blade_link")?.GetComponent<ArticulationBody>();
        if (blade != null)
        {
            Undo.RecordObject(blade, "TB20e blade drive");
            var drive = blade.xDrive;
            report.AppendLine($"blade_link drive: k={drive.stiffness}->{BladeHoldStiffness}, c={drive.damping}->{BladeHoldDamping}, fmax={drive.forceLimit}->{BladeHoldForceLimit}");
            drive.stiffness = BladeHoldStiffness;
            drive.damping = BladeHoldDamping;
            drive.forceLimit = BladeHoldForceLimit;
            blade.xDrive = drive;
            EditorUtility.SetDirty(blade);
        }
    }

    /// <summary>
    /// 当たり判定のない ArticulationBody に、配下の見た目メッシュ（次の子 ArticulationBody より上）の
    /// 形状から求めた重心・慣性テンソルを明示し、重力（useGravity=true）を有効にする。
    /// bucket_rod_link の PrismaticJoint（剛性 0・減衰 0、見た目は PositionConstraint 駆動）は、
    /// 重力で物理ジョイント側だけが端まで滑り落ちないよう X 並進を固定（LockedMotion）する。
    /// </summary>
    static void ApplyMeshDerivedMassProperties(ArticulationBody body, StringBuilder report)
    {
        var boxes = new List<(Vector3 center, Vector3 size, float volume)>();
        foreach (var mf in body.GetComponentsInChildren<MeshFilter>(true))
        {
            if (mf.sharedMesh == null || !mf.gameObject.activeInHierarchy) continue;
            var owner = mf.GetComponentInParent<ArticulationBody>();
            if (owner != null && owner != body) continue;
            Vector3 mn = Vector3.one * float.PositiveInfinity;
            Vector3 mx = Vector3.one * float.NegativeInfinity;
            foreach (var v in mf.sharedMesh.vertices)
            {
                Vector3 p = body.transform.InverseTransformPoint(mf.transform.TransformPoint(v));
                mn = Vector3.Min(mn, p);
                mx = Vector3.Max(mx, p);
            }
            Vector3 size = mx - mn;
            float vol = Mathf.Max(size.x, 1e-4f) * Mathf.Max(size.y, 1e-4f) * Mathf.Max(size.z, 1e-4f);
            boxes.Add((0.5f * (mn + mx), size, vol));
        }
        if (boxes.Count == 0)
        {
            report.AppendLine($"{body.name}: アクティブメッシュなし（スキップ）");
            return;
        }
        float totalVol = 0f;
        Vector3 com = Vector3.zero;
        foreach (var b in boxes) { totalVol += b.volume; com += b.center * b.volume; }
        com /= totalVol;

        // 各直方体の重心周り慣性 (1/12 m_i (s_y^2+s_z^2), ...) に平行軸の定理 m_i (dy^2+dz^2) を加えて対角成分を求める
        Vector3 inertia = Vector3.zero;
        foreach (var b in boxes)
        {
            float mi = body.mass * (b.volume / totalVol);
            Vector3 d = b.center - com;
            inertia.x += mi * ((b.size.y * b.size.y + b.size.z * b.size.z) / 12f + d.y * d.y + d.z * d.z);
            inertia.y += mi * ((b.size.x * b.size.x + b.size.z * b.size.z) / 12f + d.x * d.x + d.z * d.z);
            inertia.z += mi * ((b.size.x * b.size.x + b.size.y * b.size.y) / 12f + d.x * d.x + d.y * d.y);
        }
        inertia.x = Mathf.Max(inertia.x, MinPrincipalInertia);
        inertia.y = Mathf.Max(inertia.y, MinPrincipalInertia);
        inertia.z = Mathf.Max(inertia.z, MinPrincipalInertia);

        // swing_link と bucket_closed_links は元シーンで ArticulationBody.enabled=false (m_Enabled=0) になっていたため、
        // PhysX のリンク（m_Link）が生成されず worldCenterOfMass=(0,0,0) かつ質量 45 kg が接地反力から欠落していた。
        // また Editor バッチモードで m_Link が未生成の状態ではプロパティ setter が UpdateMassDistribution() で
        // NULL 参照クラッシュするため、SerializedObject 経由で m_Enabled=true と質量特性を直接設定する。
        // bucket_closed_links（補助リンク）と bucket_rod_link（見た目は PositionConstraint 駆動）は
        // 物理ジョイントが自重で勝手に折れ・滑り落ちないよう FixedJoint（アンカー原点一致）として質量のみ載せる。
        var so = new SerializedObject(body);
        so.FindProperty("m_Enabled").boolValue = true;
        so.FindProperty("m_ImplicitCom").boolValue = false;
        so.FindProperty("m_CenterOfMass").vector3Value = com;
        so.FindProperty("m_ImplicitTensor").boolValue = false;
        so.FindProperty("m_InertiaTensor").vector3Value = inertia;
        so.FindProperty("m_InertiaRotation").quaternionValue = Quaternion.identity;
        so.FindProperty("m_UseGravity").boolValue = true;
        if (body.name == "bucket_closed_links" || body.name == "bucket_rod_link")
        {
            so.FindProperty("m_ArticulationJointType").intValue = (int)ArticulationJointType.FixedJoint;
            so.FindProperty("m_AnchorPosition").vector3Value = Vector3.zero;
            so.FindProperty("m_AnchorRotation").quaternionValue = Quaternion.identity;
            so.FindProperty("m_MatchAnchors").boolValue = true;
            so.FindProperty("m_ParentAnchorPosition").vector3Value = body.transform.localPosition;
            so.FindProperty("m_ParentAnchorRotation").quaternionValue = body.transform.localRotation;
        }
        so.ApplyModifiedPropertiesWithoutUndo();
        EditorUtility.SetDirty(body);
        report.AppendLine($"{body.name}: enabled=true mass={body.mass} com={com:F4} inertia={inertia:F4} useGravity=true (from {boxes.Count} meshes)");
    }

    /// <summary>1軸の最大トルク（forceLimit）と、そこへ全速の SpeedDroopAtMaxTorque 遅れで達する速度係数を設定する。</summary>
    static void SetAxis(Tb20eLeverController.LeverAxis axis, float maxTorque, StringBuilder report, string label)
    {
        var body = axis.targetArticulationBody;
        float fullSpeedRad = axis.fullLeverTargetSpeedDegPerSecond * Mathf.Deg2Rad;
        float resistance = maxTorque / (SpeedDroopAtMaxTorque * fullSpeedRad);
        Undo.RecordObject(body, "TB20e drive limit");
        var drive = body.xDrive;
        report.AppendLine($"{label}: forceLimit {drive.forceLimit} -> {maxTorque:0} N·m, velocityResistance {axis.velocityResistance} -> {resistance:0}");
        drive.forceLimit = maxTorque;
        drive.damping = resistance;
        body.xDrive = drive;
        axis.velocityResistance = resistance;
    }

    /// <summary>関節の回転中心（anchor）のワールド座標。</summary>
    static Vector3 Pivot(ArticulationBody body) => body.transform.TransformPoint(body.anchorPosition);

    /// <summary>履帯メッシュ（crawler_tracks/left_track）の最小ローカル Y を返す。無ければ -0.436 m。</summary>
    static float TrackBottomLocalY(Transform root)
    {
        float minY = float.PositiveInfinity;
        var leftTrack = root.Find("crawler_tracks/left_track");
        if (leftTrack != null)
        {
            foreach (var mc in leftTrack.GetComponentsInChildren<MeshCollider>(true))
            {
                if (!mc.enabled || mc.sharedMesh == null) continue;
                foreach (var v in mc.sharedMesh.vertices)
                    minY = Mathf.Min(minY, root.InverseTransformPoint(mc.transform.TransformPoint(v)).y);
            }
        }
        return float.IsPositiveInfinity(minY) ? -0.4360f : minY;
    }

    /// <summary>車輪の下端の平均高さを地面の高さとみなす。</summary>
    static float GroundHeight(Transform root)
    {
        float sum = 0; int n = 0;
        foreach (var wheel in root.GetComponentsInChildren<WheelCollider>(true))
        {
            sum += wheel.transform.TransformPoint(wheel.center).y - wheel.radius - wheel.suspensionDistance * wheel.suspensionSpring.targetPosition;
            n++;
        }
        return n > 0 ? sum / n : root.position.y;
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
        File.WriteAllText(Path.Combine(dir, "physics_calibration.txt"), report.ToString());
        Debug.Log("Tb20ePhysicsCalibration:\n" + report);
    }
}
