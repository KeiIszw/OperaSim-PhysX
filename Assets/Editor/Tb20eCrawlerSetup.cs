// TB20e の接地を、車輪（WheelCollider）から左右の履帯の当たり判定へ置き換えるエディタ用ツール。
//
// 目的: 変更前は左右3個ずつの WheelCollider で接地しており、静止時にサスペンションがほぼ底付き
//       （沈み 0.097〜0.100 m／ストローク 0.1 m、2026-12-15 の before_armonly で計測）していた。
//       実機は幅 230 mm のゴム履帯の底面で接地し、アームを動かしただけでは傾かない。
//       そこで履帯の形（底面が平らで前後端が丸い）の当たり判定とゴムの摩擦を付け、走行は
//       Tb20eCrawlerTracks（接点にベルトの速さを与える方式）で行う。
// 使い方（Editor を閉じた状態で）:
//   Unity -batchmode -nographics -quit -projectPath <OperaSim-PhysX> \
//         -executeMethod Tb20eCrawlerSetup.ApplyToScenes -logFile <log>
//   メニュー「Tools/TB20e/履帯の当たり判定を付ける」からも実行できる（今開いているシーンが対象、保存はしない）。
// 副作用: SimpleScene と HttpScene の TB20e を書き換えて保存する。
//   - 履帯を前後に分けた区画の形のメッシュ（Assets/Machines/tb20e/Physics/Tb20eTrackSegment<番号>.asset）と
//     ゴム履帯の摩擦材（同 Tb20eRubberTrack.physicMaterial）を作る（あれば同じ値で上書き）。
//   - 車体の子 crawler_tracks/left_track・right_track の下に、区画ごとの凸の MeshCollider（segment_<番号>）を置く。
//     crawler_tracks の下にある、この一覧にない子は消す（形や区画数を変えた時に古いものを残さないため）。
//   - 6個の WheelCollider を無効にする（GameObject は残す。走行の左右の間隔と試験の目印に使うため）。
//   - 車体 Rigidbody の重心を自動計算から固定値（下部走行体の推定重心）へ変える。
//   - 車体に Tb20eCrawlerTracks を付け、DiffDriveController.crawlerTracks に入れる。
//   変更前後の値を <一時フォルダ>/tb20e_unity_bridge/crawler_setup.txt に書く。何度実行しても同じ結果になる。
// 注意: 質量・押す力（Tb20ePhysicsCalibration）と傾き配信（Tb20eBodyTiltPublishers）の設定には触れない。
//
// 寸法の出典（2026-12-15 確認）: Takeuchi TB20e Brochure（takeuchi-mfg.co.uk, 2024年4月版）の寸法図と仕様表。
//   側面図: 履帯全長 1,520 mm、前後の転輪（遊動輪・起動輪）の中心間 1,155 mm。
//   正面図: 履帯幅 230 mm、車幅 980 mm（脚を縮めた時）〜1,300 mm（広げた時）。接地圧 32.1 kPa。
//   運転質量 1,930 kg（2023年11月版）・2,011 kg（2024年4月版）。
using System.Collections.Generic;
using System.IO;
using System.Text;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

public static class Tb20eCrawlerSetup
{
    static readonly string[] Scenes = {"Assets/Scenes/SimpleScene.unity", "Assets/Scenes/HttpScene.unity"};
    const string AssetFolder = "Assets/Machines/tb20e/Physics";
    const string MeshPathFormat = AssetFolder + "/Tb20eTrackSegment{0}.asset";
    const string MaterialPath = AssetFolder + "/Tb20eRubberTrack.physicMaterial";
    const string GroupName = "crawler_tracks";

    // ---- 1. 履帯の形 [m] ----
    // 平らな接地部の長さ ＝ 前後の転輪の中心間（図面の 1,155 mm）。硬い平面上ではここが接地する。
    // 仕様の接地圧 32.1 kPa から逆算した接地長は 1,930 kg×9.81/(2×0.23 m×32.1 kPa) ＝ 1.28 m で、
    // 1.155 m より長い（ゴムが少し沈み、前後の丸い部分も接地する分）。硬い地面の試験では平らな部分の
    // 1.155 m を使い、この場合の接地圧は 35.6 kPa になる。
    const float FlatContactLength = 1.155f;
    const float TrackOverallLength = 1.520f;
    // 前後端の丸みの半径。全長と転輪間の差の半分（(1.520−1.155)/2）。図面の履帯の高さ約 0.36 m とも合う。
    const float EndRadius = (TrackOverallLength - FlatContactLength) / 2f;
    const float TrackWidth = 0.230f;
    // 左右の履帯の中心間の半分。脚を縮めた車幅 980 mm から履帯幅を引いた 750 mm の半分。
    // シーンの車輪（x=±0.38 m）と 5 mm しか違わないので、モデルの見た目は縮めた状態と判断した。
    const float TrackGaugeHalf = (0.980f - TrackWidth) / 2f;
    // 旋回中心から前（ブレード側）の転輪中心まで 0.487 m、後ろ（起動輪）まで 0.668 m。
    // 側面図で 1,155 mm・1,520 mm の寸法線の長さ（約 4.2 mm/画素）から旋回中心線の位置を読んだ値で、
    // ±10 mm 程度の読み取り誤差がある。シーンの前輪 z=+0.48・後輪 z=−0.64 ともほぼ一致する。
    const float FrontTumblerAheadOfSwingAxis = 0.487f;
    const float RearTumblerBehindSwingAxis = 0.668f;
    // 半円を何本の線分で近似するか（凸の当たり判定は頂点 255 個まで。8 本で丸みの誤差は 2 mm 以下）。
    const int ArcSegments = 8;
    // 1本の履帯を前後に何区画へ分けるか。PhysX は当たり判定の組ごとに摩擦を両端の2点で効かせるので、
    // 1区画だと横すべりの抵抗が前後端に集中し、その場旋回がほとんど回らなかった（Tb20eCrawlerTracks.cs の冒頭）。
    // 6 区画（1区画 0.25 m）で作用点が接地長に沿っておおむね一様に並ぶ。
    const int SegmentsPerTrack = 6;

    // ---- 2. 摩擦（ゴム履帯と地面）----
    // ゴムとコンクリート: 乾燥 0.6〜0.85、湿潤 0.45〜0.75（Engineering ToolBox "Friction - Coefficients for
    // Common Materials and Surfaces", https://www.engineeringtoolbox.com/friction-coefficients-d_778.html）。
    // 履帯の横すべり抵抗係数: 硬い地面で 0.55〜0.58（Wong, Theory of Ground Vehicles に基づく講義資料
    // https://spacecraft.ssl.umd.edu/academics/788XF24/788XF24L10.tracks.pdf、鋼の履帯の値）。
    // 締まった土・砂利の上のゴム履帯として、静止 0.7・動 0.6 とした（範囲の中ほど。2026-12-15 確認）。
    // 仕様のけん引力 20.7 kN は運転質量の重さ（18.9 kN）の 1.09 倍で、駆動側の上限。地面との摩擦が先に効く。
    const float StaticFriction = 0.7f;
    const float DynamicFriction = 0.6f;
    // 地形（Terrain）の当たり判定は摩擦材なし（既定 0.6/0.6、Average）。Average だと履帯の値が薄まるので、
    // 履帯側を Maximum にして組み合わせの結果を履帯の値（0.7/0.6）にする。地形の摩擦材を変えると、
    // バケットや土の粒との摩擦も変わって掘削試験の条件が変わるため、地形側は変えない。
    const PhysicMaterialCombine FrictionCombine = PhysicMaterialCombine.Maximum;

    // ---- 3. 車体 Rigidbody（下部走行体）の重心 ----
    // 変更前は自動計算で、車体の箱（高さ 0.15 m）の中心＝履帯の底面から約 0.59 m だった。下部走行体
    // （履帯・転輪・トラックフレーム・走行モータ・センターフレーム）の重心は履帯の高さの範囲にあるので、
    // 履帯の底面から 0.25 m、前後は接地部の中心に置く（公開値がないための推定値）。
    // 自動計算のままにすると、履帯の当たり判定を足しただけで重心が動き、設定の意図が読めなくなる。
    const float ChassisComAboveTrackBottom = 0.25f;

    /// <summary>バッチモード用。2つのシーンに適用して保存する。</summary>
    public static void ApplyToScenes()
    {
        var report = new StringBuilder();
        try
        {
            var meshes = CreateOrUpdateSegmentMeshes(report);
            var material = CreateOrUpdateMaterial(report);
            foreach (var scene in Scenes)
            {
                EditorSceneManager.OpenScene(scene, OpenSceneMode.Single);
                report.AppendLine("== " + scene);
                Apply(meshes, material, report);
                EditorSceneManager.SaveScene(EditorSceneManager.GetActiveScene());
            }
        }
        finally
        {
            WriteReport(report);
        }
    }

    /// <summary>今開いているシーンに適用する（保存はしない）。</summary>
    [MenuItem("Tools/TB20e/履帯の当たり判定を付ける")]
    public static void ApplyToOpenScene()
    {
        var report = new StringBuilder();
        Apply(CreateOrUpdateSegmentMeshes(report), CreateOrUpdateMaterial(report), report);
        EditorSceneManager.MarkSceneDirty(EditorSceneManager.GetActiveScene());
        WriteReport(report);
    }

    static void Apply(Mesh[] meshes, PhysicMaterial material, StringBuilder report)
    {
        var controller = Object.FindObjectOfType<Tb20eLeverController>(true);
        if (controller == null) { report.AppendLine("Tb20eLeverController がない（スキップ）"); return; }
        var root = controller.transform;
        var chassis = root.GetComponent<Rigidbody>();

        // 1. 履帯の底面の高さと前後位置を、車体の座標系で決める
        //    静止時は全輪がほぼ底付きなので、車輪の下端（中心 − 半径）を履帯の底面にする。
        //    こうすると静止時の車体の高さは変更前と数 mm しか変わらない。
        var wheels = root.GetComponentsInChildren<WheelCollider>(true);
        float bottomY = 0;
        foreach (var wheel in wheels)
            bottomY += root.InverseTransformPoint(wheel.transform.TransformPoint(wheel.center)).y - wheel.radius;
        bottomY /= Mathf.Max(1, wheels.Length);
        var swing = controller.swing.targetArticulationBody;
        Vector3 swingAxisLocal = root.InverseTransformPoint(swing.transform.TransformPoint(swing.anchorPosition));
        // 前は車体の +z（base_link を y 軸まわり +90° 回した結果、ブームとブレードが +z 側。前輪も +z 側）。
        float centerZ = swingAxisLocal.z + (FrontTumblerAheadOfSwingAxis - RearTumblerBehindSwingAxis) / 2f;
        report.AppendLine($"swing axis (chassis local)={swingAxisLocal.ToString("F3")} track bottom y={bottomY:0.###} center z={centerZ:0.###}");

        // 2. 履帯の当たり判定を置く（既にあれば同じ値で上書き）
        var group = root.Find(GroupName);
        if (group == null)
        {
            group = new GameObject(GroupName).transform;
            Undo.RegisterCreatedObjectUndo(group.gameObject, "TB20e crawler tracks");
            group.SetParent(root, false);
        }
        group.localPosition = Vector3.zero; group.localRotation = Quaternion.identity; group.localScale = Vector3.one;
        var left = PlaceTrack(group, "left_track", -TrackGaugeHalf, bottomY, centerZ, meshes, material, report);
        var right = PlaceTrack(group, "right_track", TrackGaugeHalf, bottomY, centerZ, meshes, material, report);
        // 古い構成の子（以前の名前の当たり判定など）を消す
        for (int i = group.childCount - 1; i >= 0; i--)
        {
            var child = group.GetChild(i);
            if (child.name == "left_track" || child.name == "right_track") continue;
            report.AppendLine($"remove obsolete {child.name}");
            Undo.DestroyObjectImmediate(child.gameObject);
        }

        // 3. 車輪を無効にする（履帯と車輪の両方で接地すると、車輪のサスペンションと履帯の摩擦が競合する）
        foreach (var wheel in wheels)
        {
            if (!wheel.enabled) continue;
            Undo.RecordObject(wheel, "TB20e disable wheel");
            wheel.enabled = false;
            report.AppendLine($"disable WheelCollider {wheel.name}");
        }

        // 4. 下部走行体の重心を固定する
        Undo.RecordObject(chassis, "TB20e chassis COM");
        var com = new Vector3(0, bottomY + ChassisComAboveTrackBottom, centerZ);
        report.AppendLine($"chassis RB COM auto={chassis.automaticCenterOfMass} {chassis.centerOfMass.ToString("F3")} -> {com.ToString("F3")}");
        chassis.automaticCenterOfMass = false;
        chassis.centerOfMass = com;

        // 5. 走行を履帯へつなぐ
        var tracks = root.GetComponent<Tb20eCrawlerTracks>();
        if (tracks == null) tracks = Undo.AddComponent<Tb20eCrawlerTracks>(root.gameObject);
        Undo.RecordObject(tracks, "TB20e crawler drive");
        tracks.leftTrack = left; tracks.rightTrack = right;
        EditorUtility.SetDirty(tracks);
        var drive = root.GetComponent<DiffDriveController>();
        if (drive != null)
        {
            Undo.RecordObject(drive, "TB20e crawler drive");
            drive.crawlerTracks = tracks;
            EditorUtility.SetDirty(drive);
            report.AppendLine($"DiffDriveController.crawlerTracks = {tracks.name}");
        }

        // 6. 機体の他の当たり判定（ブレード・上部旋回体など）と重なっていないか確かめる。
        //    重なると Play 開始時の押し戻しで機体が跳ねる（2026-12-14 の押し付け試験の箱で確認した現象）。
        //    車体と FixedJoint（enableCollision=false）でつないだ base_link は、PhysX が衝突させないので除く。
        Physics.SyncTransforms();
        var jointedWithoutCollision = new HashSet<ArticulationBody>();
        foreach (var joint in root.GetComponents<Joint>())
            if (!joint.enableCollision && joint.connectedArticulationBody) jointedWithoutCollision.Add(joint.connectedArticulationBody);
        var segments = new List<Collider>(left); segments.AddRange(right);
        foreach (var track in segments)
            foreach (var other in root.GetComponentsInChildren<Collider>(false))
            {
                if (segments.Contains(other) || !other.enabled || other is WheelCollider) continue;
                if (other.attachedRigidbody == chassis) continue;  // 車体の箱は同じ剛体なので衝突しない
                if (other.attachedArticulationBody && jointedWithoutCollision.Contains(other.attachedArticulationBody)) continue;
                if (Physics.ComputePenetration(track, track.transform.position, track.transform.rotation,
                        other, other.transform.position, other.transform.rotation, out _, out float depth))
                    report.AppendLine($"WARNING overlap {track.name} x {other.name} depth={depth:0.###}");
            }
    }

    /// <summary>
    /// 1本の履帯の区画の当たり判定を置く。履帯の GameObject の原点は底面の中心（前後は接地部の中央）、+z が前。
    /// 区画のメッシュは履帯の座標で作ってあるので、区画の GameObject は原点に置く。
    /// </summary>
    static Collider[] PlaceTrack(Transform group, string name, float x, float bottomY, float centerZ,
                                 Mesh[] meshes, PhysicMaterial material, StringBuilder report)
    {
        var track = FindOrCreateChild(group, name);
        Undo.RecordObject(track, "TB20e crawler track");
        track.localPosition = new Vector3(x, bottomY, centerZ);
        track.localRotation = Quaternion.identity;
        track.localScale = Vector3.one;
        var colliders = new Collider[meshes.Length];
        for (int i = 0; i < meshes.Length; i++)
        {
            var segment = FindOrCreateChild(track, $"segment_{i}");
            Undo.RecordObject(segment, "TB20e crawler track");
            segment.localPosition = Vector3.zero; segment.localRotation = Quaternion.identity; segment.localScale = Vector3.one;
            var collider = segment.GetComponent<MeshCollider>();
            if (collider == null) collider = Undo.AddComponent<MeshCollider>(segment.gameObject);
            Undo.RecordObject(collider, "TB20e crawler track");
            collider.sharedMesh = meshes[i];
            collider.convex = true;
            collider.sharedMaterial = material;
            // hasModifiableContacts はシーンに保存されないので、ここでは設定せず、Play 中に
            // Tb20eCrawlerTracks.OnEnable が有効にする（2026-12-15、設定後の書き出しで False のままを確認）。
            colliders[i] = collider;
        }
        // 区画数を減らした時に残る古い区画を消す（残すと、ベルト速度の入らない当たり判定が接地してしまう）
        for (int i = track.childCount - 1; i >= 0; i--)
        {
            var child = track.GetChild(i);
            if (System.Array.Exists(colliders, c => c.transform == child)) continue;
            report.AppendLine($"remove obsolete {name}/{child.name}");
            Undo.DestroyObjectImmediate(child.gameObject);
        }
        report.AppendLine($"{name}: localPos={track.localPosition.ToString("F3")} segments={meshes.Length} length={TrackOverallLength} flat={FlatContactLength} width={TrackWidth} r={EndRadius:0.####}");
        return colliders;
    }

    static Transform FindOrCreateChild(Transform parent, string name)
    {
        var child = parent.Find(name);
        if (child != null) return child;
        child = new GameObject(name).transform;
        Undo.RegisterCreatedObjectUndo(child.gameObject, "TB20e crawler track");
        child.SetParent(parent, false);
        return child;
    }

    /// <summary>
    /// 履帯の形（横から見て、平らな底・上面と半円の前後端を持つ形）を前後に SegmentsPerTrack 等分し、
    /// 区画ごとに幅方向へ押し出したメッシュを作る。座標は履帯の底面中心が原点、+z が前。
    /// 既にあれば頂点を同じ値で上書きする（参照している当たり判定はそのまま使える）。
    /// </summary>
    static Mesh[] CreateOrUpdateSegmentMeshes(StringBuilder report)
    {
        // 1. 輪郭（y-z 平面）: 前の半円（下→前→上）と後ろの半円（上→後ろ→下）を順に並べた凸多角形
        var outline = new List<Vector2>();  // (z, y)
        float half = FlatContactLength / 2f;
        for (int i = 0; i <= ArcSegments; i++)
        {
            float a = -Mathf.PI / 2 + Mathf.PI * i / ArcSegments;  // −90°（真下）→ +90°（真上）
            outline.Add(new Vector2(half + EndRadius * Mathf.Cos(a), EndRadius + EndRadius * Mathf.Sin(a)));
        }
        for (int i = 0; i <= ArcSegments; i++)
        {
            float a = Mathf.PI / 2 + Mathf.PI * i / ArcSegments;  // +90°（真上）→ +270°（真下）
            outline.Add(new Vector2(-half + EndRadius * Mathf.Cos(a), EndRadius + EndRadius * Mathf.Sin(a)));
        }
        // 2. 区画ごとに、輪郭を z の範囲で切り取って押し出す（前から順に segment_0, 1, …）
        Directory.CreateDirectory(AssetFolder);
        var meshes = new Mesh[SegmentsPerTrack];
        float length = TrackOverallLength / SegmentsPerTrack;
        for (int k = 0; k < SegmentsPerTrack; k++)
        {
            float zMax = TrackOverallLength / 2 - k * length;
            var piece = ClipZ(ClipZ(outline, zMax, keepBelow: true), zMax - length, keepBelow: false);
            meshes[k] = SaveExtrudedMesh(piece, string.Format(MeshPathFormat, k), $"Tb20eTrackSegment{k}");
            report.AppendLine($"mesh segment {k}: z=[{zMax - length:0.###}, {zMax:0.###}] vertices={piece.Count * 2} bounds={meshes[k].bounds}");
        }
        AssetDatabase.SaveAssets();
        return meshes;
    }

    /// <summary>
    /// 凸多角形を z = limit の直線で切り、片側だけ残す（Sutherland–Hodgman 法の1辺分）。
    /// keepBelow が true なら z ≤ limit 側、false なら z ≥ limit 側を残す。点は (z, y)。
    /// </summary>
    static List<Vector2> ClipZ(List<Vector2> polygon, float limit, bool keepBelow)
    {
        bool Inside(Vector2 p) => keepBelow ? p.x <= limit + 1e-6f : p.x >= limit - 1e-6f;
        var result = new List<Vector2>();
        for (int i = 0; i < polygon.Count; i++)
        {
            Vector2 a = polygon[i], b = polygon[(i + 1) % polygon.Count];
            if (Inside(a)) result.Add(a);
            if (Inside(a) != Inside(b))
            {
                float t = (limit - a.x) / (b.x - a.x);
                result.Add(Vector2.Lerp(a, b, t));
            }
        }
        return result;
    }

    /// <summary>
    /// 凸多角形（(z, y) の点列）を幅 TrackWidth で x 方向に押し出したメッシュを、アセットとして保存する。
    /// 側面は扇形、周囲は四角形の帯で三角形を張る（凸の当たり判定は頂点から凸包を作るので向きは問わない）。
    /// </summary>
    static Mesh SaveExtrudedMesh(List<Vector2> outline, string path, string name)
    {
        int n = outline.Count;
        var vertices = new List<Vector3>();
        foreach (float x in new[] {-TrackWidth / 2, TrackWidth / 2})
            foreach (var p in outline) vertices.Add(new Vector3(x, p.y, p.x));
        var triangles = new List<int>();
        for (int i = 1; i < n - 1; i++)
        {
            triangles.AddRange(new[] {0, i + 1, i});          // 左面（−x）
            triangles.AddRange(new[] {n, n + i, n + i + 1});  // 右面（+x）
        }
        for (int i = 0; i < n; i++)
        {
            int j = (i + 1) % n;
            triangles.AddRange(new[] {i, j, n + j, i, n + j, n + i});
        }
        var mesh = AssetDatabase.LoadAssetAtPath<Mesh>(path);
        bool created = mesh == null;
        if (created) mesh = new Mesh();
        mesh.Clear();
        mesh.name = name;
        mesh.SetVertices(vertices);
        mesh.SetTriangles(triangles, 0);
        mesh.RecalculateNormals();
        mesh.RecalculateBounds();
        if (created) AssetDatabase.CreateAsset(mesh, path);
        else EditorUtility.SetDirty(mesh);
        return mesh;
    }

    /// <summary>ゴム履帯の摩擦材を作る（あれば同じ値で上書き）。</summary>
    static PhysicMaterial CreateOrUpdateMaterial(StringBuilder report)
    {
        Directory.CreateDirectory(AssetFolder);
        var material = AssetDatabase.LoadAssetAtPath<PhysicMaterial>(MaterialPath);
        bool created = material == null;
        if (created) material = new PhysicMaterial("Tb20eRubberTrack");
        material.staticFriction = StaticFriction;
        material.dynamicFriction = DynamicFriction;
        material.frictionCombine = FrictionCombine;
        material.bounciness = 0;
        material.bounceCombine = PhysicMaterialCombine.Minimum;  // 履帯は跳ねない
        if (created) AssetDatabase.CreateAsset(material, MaterialPath);
        else EditorUtility.SetDirty(material);
        AssetDatabase.SaveAssets();
        report.AppendLine($"material {MaterialPath}: us={StaticFriction} ud={DynamicFriction} combine={FrictionCombine}");
        return material;
    }

    static void WriteReport(StringBuilder report)
    {
        var dir = Path.Combine(Path.GetTempPath(), "tb20e_unity_bridge");
        Directory.CreateDirectory(dir);
        File.WriteAllText(Path.Combine(dir, "crawler_setup.txt"), report.ToString());
        Debug.Log("Tb20eCrawlerSetup:\n" + report);
    }
}
