// TB20e のブームの物理コライダーを、くの字の形状に沿う複数の凸メッシュへ置き換えるエディタ用ツール。
// あわせて TB20e 全体の合成重心（各剛体の寄与・履帯接地面に対する前後/左右/高さ）を計測して出力する。
//
// 目的: 変更前は boom_link/04parts/パーツ に単一の MeshCollider(convex=True) が 1 個だけ付いていた。
//       ArticulationBody 上では convex=True が必須のため、くの字に曲がったブームの内側の凹みが
//       凸包で直線的に埋められ（水かき状になり）、見た目より大きく突き出た当たり判定になっていた。
//       そこでブーム本体メッシュを長手方向（boom_link の Y 軸）に複数区間へ三角形クリップ分割し、
//       区間ごとに独立した凸 MeshCollider を置くことで、くの字の形状に沿わせる。
// 使い方（Editor を閉じた状態で）:
//   Unity -batchmode -nographics -quit -projectPath <OperaSim-PhysX> \
//         -executeMethod Tb20eBoomColliderSetup.ApplyToScenes -logFile <log>
//   メニュー「Tools/TB20e/ブームの当たり判定を形状に沿わせる」からも実行できる（開いているシーンのみ、保存はしない）。
// 副作用: SimpleScene と HttpScene の TB20e を書き換えて保存する。
//   - 分割メッシュ（Assets/Machines/tb20e/Physics/Tb20eBoomSegment<番号>.asset）を作成・上書きする。
//   - boom_link/04parts/パーツ の元 MeshCollider を無効にし、boom_link/boom_colliders/segment_<番号> に
//     区間ごとの凸 MeshCollider を配置する（古い子は消すため、何度実行しても同じ結果になる）。
//   - レポートを <一時フォルダ>/tb20e_unity_bridge/boom_collider_setup.txt、
//     合成重心の詳細を tb20e_com_report.txt、側面輪郭データを boom_collider_profile.json へ出力する。
// 注意: 質量・駆動力（Tb20ePhysicsCalibration）、履帯（Tb20eCrawlerSetup）、傾き配信には触れない。
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

public static class Tb20eBoomColliderSetup
{
    static readonly string[] Scenes = {"Assets/Scenes/SimpleScene.unity", "Assets/Scenes/HttpScene.unity"};
    const string AssetFolder = "Assets/Machines/tb20e/Physics";
    const string MeshPathFormat = AssetFolder + "/Tb20eBoomSegment{0}.asset";
    const string GroupName = "boom_colliders";
    // 長手方向の分割数。6 分割なら 1 区間あたり約 0.35 m になり、くの字の屈曲部でも凹みの水かきがほぼ消える。
    const int SegmentCount = 6;
    // 履帯の寸法参照値（Tb20eCrawlerSetup と同一: 旋回中心から前転輪 +0.487 m、後転輪 -0.668 m、接地中心 -0.09 m）。
    const float FrontTumblerZ = 0.487f;
    const float RearTumblerZ = -0.668f;
    const float TrackCenterZ = (FrontTumblerZ + RearTumblerZ) * 0.5f;

    /// <summary>バッチモード用。SimpleScene と HttpScene の両方に適用して保存する。</summary>
    public static void ApplyToScenes()
    {
        var report = new StringBuilder();
        var comReport = new StringBuilder();
        try
        {
            foreach (var scene in Scenes)
            {
                EditorSceneManager.OpenScene(scene, OpenSceneMode.Single);
                report.AppendLine("== " + scene);
                comReport.AppendLine("== " + scene);
                bool writeProfile = scene.EndsWith("SimpleScene.unity", StringComparison.Ordinal);
                Apply(report, comReport, writeProfile);
                EditorSceneManager.SaveScene(EditorSceneManager.GetActiveScene());
            }
        }
        finally
        {
            WriteOutputs(report, comReport);
        }
    }

    /// <summary>今開いているシーンに適用する（保存はしない）。</summary>
    [MenuItem("Tools/TB20e/ブームの当たり判定を形状に沿わせる")]
    public static void ApplyToOpenScene()
    {
        var report = new StringBuilder();
        var comReport = new StringBuilder();
        Apply(report, comReport, writeProfile: true);
        EditorSceneManager.MarkSceneDirty(EditorSceneManager.GetActiveScene());
        WriteOutputs(report, comReport);
    }

    static void Apply(StringBuilder report, StringBuilder comReport, bool writeProfile)
    {
        var controller = UnityEngine.Object.FindObjectOfType<Tb20eLeverController>(true);
        if (controller == null)
        {
            report.AppendLine("Tb20eLeverController がない（スキップ）");
            return;
        }
        var root = controller.transform;
        var boomAb = controller.boom.targetArticulationBody;
        if (boomAb == null)
        {
            report.AppendLine("boom の ArticulationBody がない（スキップ）");
            return;
        }
        var boom = boomAb.transform;

        // 適用前の重心・慣性テンソルを記録する
        Vector3 origInertia = boomAb.inertiaTensor;
        Quaternion origInertiaRot = boomAb.inertiaTensorRotation;
        report.AppendLine($"boom BEFORE: autoCom={boomAb.automaticCenterOfMass} com={boomAb.centerOfMass:F3} autoInertia={boomAb.automaticInertiaTensor} inertia={origInertia:F3}");
        // 適用前の重心構成を記録する（コライダー変更による boom_link の自動重心変化も比べるため）
        comReport.AppendLine("--- BEFORE boom collider split ---");
        AppendComReport(root, comReport);

        // 元のブーム本体（04parts/パーツ）を直接探す（子リンク arm_link/bucket_link のコライダーを誤って拾わないため）
        var sourceTransform = boom.Find("04parts/パーツ");
        if (sourceTransform == null)
        {
            report.AppendLine("04parts/パーツ が見つからない（スキップ）");
            return;
        }
        var sourceFilter = sourceTransform.GetComponent<MeshFilter>();
        var origCollider = sourceTransform.GetComponent<MeshCollider>();
        var sourceMesh = (origCollider != null && origCollider.sharedMesh != null)
            ? origCollider.sharedMesh
            : (sourceFilter != null ? sourceFilter.sharedMesh : null);
        if (sourceMesh == null)
        {
            report.AppendLine("04parts/パーツ にメッシュがない（スキップ）");
            return;
        }

        // 元メッシュの頂点を boom_link ローカル座標へ変換する
        var srcVerts = sourceMesh.vertices;
        var srcTris = sourceMesh.triangles;
        var boomVerts = new Vector3[srcVerts.Length];
        float yMin = float.PositiveInfinity, yMax = float.NegativeInfinity;
        for (int i = 0; i < srcVerts.Length; i++)
        {
            Vector3 world = sourceTransform.TransformPoint(srcVerts[i]);
            Vector3 local = boom.InverseTransformPoint(world);
            boomVerts[i] = local;
            if (local.y < yMin) yMin = local.y;
            if (local.y > yMax) yMax = local.y;
        }
        int ignoreLayer = LayerMask.NameToLayer("Ignore Collision");
        // SimpleScene の元コライダーは Layer 3 (Ignore Collision) で機体内の自己干渉を回避している。
        // HttpScene でも同じ挙動にするため、Ignore Collision レイヤーが存在すれば優先して割り当てる。
        int sourceLayer = ignoreLayer >= 0 ? ignoreLayer : sourceTransform.gameObject.layer;
        report.AppendLine($"source mesh={sourceMesh.name} layer={sourceLayer}({LayerMask.LayerToName(sourceLayer)}) boomLayer={boom.gameObject.layer} verts={srcVerts.Length} tris={srcTris.Length / 3} boomLocalY=[{yMin:F3}, {yMax:F3}]");

        // 区間ごとに三角形を平面クリップして凸メッシュアセットを生成・配置する
        Directory.CreateDirectory(AssetFolder);
        var group = boom.Find(GroupName);
        if (group == null)
        {
            var go = new GameObject(GroupName);
            Undo.RegisterCreatedObjectUndo(go, "TB20e boom_colliders");
            go.transform.SetParent(boom, false);
            group = go.transform;
        }
        group.localPosition = Vector3.zero;
        group.localRotation = Quaternion.identity;
        group.localScale = Vector3.one;
        group.gameObject.layer = sourceLayer;

        var keep = new HashSet<string>();
        var segmentMeshes = new List<Mesh>();
        float step = (yMax - yMin) / SegmentCount;
        // 区間境目で隙間が空かないよう、隣接区間と 2 mm だけ重ねる
        const float Overlap = 0.002f;

        for (int i = 0; i < SegmentCount; i++)
        {
            float lo = yMin + step * i - (i > 0 ? Overlap : 0f);
            float hi = yMin + step * (i + 1) + (i < SegmentCount - 1 ? Overlap : 0f);
            var segVerts = new List<Vector3>();
            var segTris = new List<int>();
            ClipMeshToYBand(boomVerts, srcTris, lo, hi, segVerts, segTris);

            string segName = $"segment_{i}";
            string assetPath = string.Format(MeshPathFormat, i);
            var mesh = SaveMeshAsset(assetPath, $"Tb20eBoomSegment{i}", segVerts, segTris);
            segmentMeshes.Add(mesh);
            keep.Add(segName);

            var child = group.Find(segName);
            if (child == null)
            {
                var go = new GameObject(segName);
                Undo.RegisterCreatedObjectUndo(go, "TB20e boom segment");
                go.transform.SetParent(group, false);
                child = go.transform;
            }
            child.localPosition = Vector3.zero;
            child.localRotation = Quaternion.identity;
            child.localScale = Vector3.one;
            child.gameObject.layer = sourceLayer;

            var mc = child.GetComponent<MeshCollider>();
            if (mc == null) mc = Undo.AddComponent<MeshCollider>(child.gameObject);
            Undo.RecordObject(mc, "TB20e boom segment collider");
            mc.sharedMesh = mesh;
            mc.convex = true;
            mc.enabled = true;
            mc.sharedMaterial = origCollider != null ? origCollider.sharedMaterial : null;
            EditorUtility.SetDirty(mc);

            var b = mesh.bounds;
            report.AppendLine($"  {segName}: Y=[{lo:F3}, {hi:F3}] verts={segVerts.Count} tris={segTris.Count / 3} boundsCenter={b.center:F3} size={b.size:F3}");
        }

        // 古い分割子オブジェクトが残っていれば消す
        for (int i = group.childCount - 1; i >= 0; i--)
        {
            var c = group.GetChild(i);
            if (!keep.Contains(c.name)) Undo.DestroyObjectImmediate(c.gameObject);
        }

        // 元の単一 MeshCollider を無効にする（見た目 MeshRenderer は残す）
        if (origCollider != null && origCollider.enabled)
        {
            Undo.RecordObject(origCollider, "TB20e disable original boom collider");
            origCollider.enabled = false;
            EditorUtility.SetDirty(origCollider);
            report.AppendLine($"disabled original MeshCollider on {origCollider.name}");
        }

        AssetDatabase.SaveAssets();
        Physics.SyncTransforms();

        // 適用後の重心・慣性テンソルをログに残す（automaticCenterOfMass / automaticInertiaTensor は元のまま維持）
        report.AppendLine($"boom AFTER(auto): com={boomAb.centerOfMass:F3} inertia={boomAb.inertiaTensor:F3}");
                // 適用後の重心構成を記録する
        comReport.AppendLine("--- AFTER boom collider split ---");
        AppendComReport(root, comReport);

        if (writeProfile)
        {
            WriteBoomProfileJson(boomVerts, segmentMeshes);
        }
    }

    /// <summary>
    /// 元メッシュの各三角形を Y 座標の帯 [yMin, yMax] で Sutherland-Hodgman クリップし、
    /// 区間内のメッシュ頂点と三角形配列を組み立てる。
    /// </summary>
    static void ClipMeshToYBand(
        Vector3[] verts, int[] tris, float yMin, float yMax,
        List<Vector3> outVerts, List<int> outTris)
    {
        var poly = new List<Vector3>(8);
        var tmp = new List<Vector3>(8);
        for (int t = 0; t < tris.Length; t += 3)
        {
            Vector3 a = verts[tris[t]], b = verts[tris[t + 1]], c = verts[tris[t + 2]];
            // 明らかに範囲外の三角形は早く飛ばす
            if (Mathf.Max(a.y, Mathf.Max(b.y, c.y)) < yMin) continue;
            if (Mathf.Min(a.y, Mathf.Min(b.y, c.y)) > yMax) continue;

            poly.Clear();
            poly.Add(a); poly.Add(b); poly.Add(c);
            ClipPolygonHalfSpaceY(poly, tmp, yMin, keepAbove: true);
            if (poly.Count < 3) continue;
            ClipPolygonHalfSpaceY(poly, tmp, yMax, keepAbove: false);
            if (poly.Count < 3) continue;

            int baseIdx = outVerts.Count;
            for (int k = 0; k < poly.Count; k++) outVerts.Add(poly[k]);
            for (int k = 1; k < poly.Count - 1; k++)
            {
                outTris.Add(baseIdx);
                outTris.Add(baseIdx + k);
                outTris.Add(baseIdx + k + 1);
            }
        }
    }

    /// <summary>凸多角形を平面 y >= bound（keepAbove=true）または y <= bound（false）でクリップする。</summary>
    static void ClipPolygonHalfSpaceY(List<Vector3> poly, List<Vector3> buf, float bound, bool keepAbove)
    {
        buf.Clear();
        int n = poly.Count;
        for (int i = 0; i < n; i++)
        {
            Vector3 cur = poly[i];
            Vector3 next = poly[(i + 1) % n];
            bool curIn = keepAbove ? (cur.y >= bound) : (cur.y <= bound);
            bool nextIn = keepAbove ? (next.y >= bound) : (next.y <= bound);
            if (curIn) buf.Add(cur);
            if (curIn != nextIn)
            {
                float denom = next.y - cur.y;
                float t = Mathf.Abs(denom) > 1e-7f ? (bound - cur.y) / denom : 0f;
                buf.Add(Vector3.Lerp(cur, next, Mathf.Clamp01(t)));
            }
        }
        poly.Clear();
        poly.AddRange(buf);
    }

    static Mesh SaveMeshAsset(string path, string name, List<Vector3> vertices, List<int> triangles)
    {
        var mesh = AssetDatabase.LoadAssetAtPath<Mesh>(path);
        bool created = mesh == null;
        if (created) mesh = new Mesh();
        mesh.Clear();
        mesh.name = name;
        if (vertices.Count > 65535) mesh.indexFormat = UnityEngine.Rendering.IndexFormat.UInt32;
        mesh.SetVertices(vertices);
        mesh.SetTriangles(triangles, 0);
        mesh.RecalculateNormals();
        mesh.RecalculateBounds();
        if (created) AssetDatabase.CreateAsset(mesh, path);
        else EditorUtility.SetDirty(mesh);
        return mesh;
    }

    /// <summary>
    /// TB20e 全体（車体 Rigidbody + 配下の全アクティブ ArticulationBody）の質量と重心を
    /// 車体座標系（+x=右, +y=上, +z=前）および履帯接地面基準で集計する。
    /// </summary>
    static void AppendComReport(Transform root, StringBuilder sb)
    {
        // 履帯底面の Y（車体座標系）。crawler_tracks/left_track の bounds 最小値から取得する。
        float trackBottomLocalY = -0.44f;
        var leftTrack = root.Find("crawler_tracks/left_track");
        if (leftTrack != null)
        {
            float minY = float.PositiveInfinity;
            foreach (var mc in leftTrack.GetComponentsInChildren<MeshCollider>(true))
            {
                if (!mc.enabled || mc.sharedMesh == null) continue;
                foreach (var v in mc.sharedMesh.vertices)
                {
                    float y = root.InverseTransformPoint(mc.transform.TransformPoint(v)).y;
                    if (y < minY) minY = y;
                }
            }
            if (!float.IsPositiveInfinity(minY)) trackBottomLocalY = minY;
        }

        var items = new List<(string name, string group, float mass, bool autoCom, Vector3 localInRoot, Vector3 world)>();
        var rb = root.GetComponent<Rigidbody>();
        if (rb != null)
        {
            Vector3 worldCom = rb.transform.TransformPoint(rb.centerOfMass);
            items.Add((rb.name + " (RB)", "lower", rb.mass, rb.automaticCenterOfMass, root.InverseTransformPoint(worldCom), worldCom));
        }
        foreach (var ab in root.GetComponentsInChildren<ArticulationBody>(true))
        {
            if (!ab.gameObject.activeInHierarchy) continue;
            // Editor の静止状態でも最新コライダーから自動重心を反映させた値を読む
            Vector3 worldCom = ab.transform.TransformPoint(ab.centerOfMass);
            string grp = (ab.name == "base_link" || ab.name == "blade_link") ? "lower"
                       : (ab.name == "body_link") ? "upper"
                       : "attachment";
            items.Add((ab.name + " (AB)", grp, ab.mass, ab.automaticCenterOfMass, root.InverseTransformPoint(worldCom), worldCom));
        }

        sb.AppendLine($"trackBottomLocalY={trackBottomLocalY:F3} m, trackCenterZ={TrackCenterZ:F3} m, frontTumblerZ={FrontTumblerZ:F3} m, rearTumblerZ={RearTumblerZ:F3} m");
        sb.AppendLine("part | group | mass_kg | autoCom | rootLocal(x=R,y=U,z=F) | aboveTrack_m");
        float totalMass = 0f;
        Vector3 totalWeighted = Vector3.zero;
        var grpMass = new Dictionary<string, float> {{"lower", 0f}, {"upper", 0f}, {"attachment", 0f}};
        var grpWeighted = new Dictionary<string, Vector3> {{"lower", Vector3.zero}, {"upper", Vector3.zero}, {"attachment", Vector3.zero}};

        foreach (var it in items)
        {
            totalMass += it.mass;
            totalWeighted += it.localInRoot * it.mass;
            grpMass[it.group] += it.mass;
            grpWeighted[it.group] += it.localInRoot * it.mass;
            sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                "  {0,-24} | {1,-10} | {2,6:F1} | {3,-5} | ({4,6:F3}, {5,6:F3}, {6,6:F3}) | {7,6:F3}",
                it.name, it.group, it.mass, it.autoCom,
                it.localInRoot.x, it.localInRoot.y, it.localInRoot.z, it.localInRoot.y - trackBottomLocalY));
        }

        Vector3 totalCom = totalMass > 0 ? totalWeighted / totalMass : Vector3.zero;
        float aboveGround = totalCom.y - trackBottomLocalY;
        float zFromTrackCenter = totalCom.z - TrackCenterZ;
        float frontMargin = FrontTumblerZ - totalCom.z;
        float rearMargin = totalCom.z - RearTumblerZ;
        float frontPct = (FrontTumblerZ - RearTumblerZ) > 0 ? (rearMargin / (FrontTumblerZ - RearTumblerZ)) * 100f : 0f;

        sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
            "TOTAL: mass={0:F1} kg | rootLocal=({1:F3}, {2:F3}, {3:F3}) | aboveTrack={4:F3} m | zFromTrackCenter={5:+0.000;-0.000;0.000} m | frontMargin={6:F3} m rearMargin={7:F3} m (rear->front={8:F1}%)",
            totalMass, totalCom.x, totalCom.y, totalCom.z, aboveGround, zFromTrackCenter, frontMargin, rearMargin, frontPct));
        foreach (var g in new[] {"lower", "upper", "attachment"})
        {
            if (grpMass[g] <= 0) continue;
            Vector3 c = grpWeighted[g] / grpMass[g];
            sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                "GROUP {0,-10}: mass={1,6:F1} kg ({2,4:F1}%) | rootLocal=({3:F3}, {4:F3}, {5:F3}) | aboveTrack={6:F3} m",
                g, grpMass[g], grpMass[g] / totalMass * 100f, c.x, c.y, c.z, c.y - trackBottomLocalY));
        }
    }

    /// <summary>
    /// 側面比較図（ブームの X-Y 断面）を描くため、元メッシュと各分割メッシュの 2D 凸包（X-Y 投影）を JSON で保存する。
    /// </summary>
    static void WriteBoomProfileJson(Vector3[] origVerts, List<Mesh> segments)
    {
        var dir = Path.Combine(Path.GetTempPath(), "tb20e_unity_bridge");
        Directory.CreateDirectory(dir);
        var sb = new StringBuilder();
        sb.AppendLine("{");
        // 元メッシュ全体の 2D 凸包（単一 convex MeshCollider の側面輪郭に一致する）
        var origHull = ConvexHull2D(origVerts.Select(v => new Vector2(v.x, v.y)).ToList());
        sb.Append("  \"original_convex_xy\": ").Append(FormatPoints(origHull)).AppendLine(",");
        // 元の頂点の代表点（側面輪郭確認用に間引いた点群）
        var samplePts = new List<Vector2>();
        int stride = Math.Max(1, origVerts.Length / 1500);
        for (int i = 0; i < origVerts.Length; i += stride) samplePts.Add(new Vector2(origVerts[i].x, origVerts[i].y));
        sb.Append("  \"mesh_sample_xy\": ").Append(FormatPoints(samplePts)).AppendLine(",");
        sb.AppendLine("  \"segments_convex_xy\": [");
        for (int i = 0; i < segments.Count; i++)
        {
            var hull = ConvexHull2D(segments[i].vertices.Select(v => new Vector2(v.x, v.y)).ToList());
            sb.Append("    ").Append(FormatPoints(hull)).AppendLine(i < segments.Count - 1 ? "," : "");
        }
        sb.AppendLine("  ]");
        sb.AppendLine("}");
        File.WriteAllText(Path.Combine(dir, "boom_collider_profile.json"), sb.ToString());
    }

    static List<Vector2> ConvexHull2D(List<Vector2> pts)
    {
        if (pts.Count <= 3) return pts;
        pts.Sort((a, b) => a.x != b.x ? a.x.CompareTo(b.x) : a.y.CompareTo(b.y));
        var lower = new List<Vector2>();
        foreach (var p in pts)
        {
            while (lower.Count >= 2 && Cross(lower[lower.Count - 2], lower[lower.Count - 1], p) <= 0f)
                lower.RemoveAt(lower.Count - 1);
            lower.Add(p);
        }
        var upper = new List<Vector2>();
        for (int i = pts.Count - 1; i >= 0; i--)
        {
            var p = pts[i];
            while (upper.Count >= 2 && Cross(upper[upper.Count - 2], upper[upper.Count - 1], p) <= 0f)
                upper.RemoveAt(upper.Count - 1);
            upper.Add(p);
        }
        lower.RemoveAt(lower.Count - 1);
        upper.RemoveAt(upper.Count - 1);
        lower.AddRange(upper);
        return lower;
    }

    static float Cross(Vector2 o, Vector2 a, Vector2 b) => (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);

    static string FormatPoints(List<Vector2> pts)
    {
        var sb = new StringBuilder("[");
        for (int i = 0; i < pts.Count; i++)
        {
            if (i > 0) sb.Append(",");
            sb.AppendFormat(CultureInfo.InvariantCulture, "[{0:F4},{1:F4}]", pts[i].x, pts[i].y);
        }
        sb.Append("]");
        return sb.ToString();
    }

    static void WriteOutputs(StringBuilder report, StringBuilder comReport)
    {
        var dir = Path.Combine(Path.GetTempPath(), "tb20e_unity_bridge");
        Directory.CreateDirectory(dir);
        File.WriteAllText(Path.Combine(dir, "boom_collider_setup.txt"), report.ToString());
        File.WriteAllText(Path.Combine(dir, "tb20e_com_report.txt"), comReport.ToString());
        Debug.Log("Tb20eBoomColliderSetup:\n" + report + "\n" + comReport);
    }
}
