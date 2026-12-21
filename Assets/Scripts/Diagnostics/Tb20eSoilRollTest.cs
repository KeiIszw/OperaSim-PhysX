// 土の粒が地面（Terrain）に落ちた後にどれだけ転がるか、およびバケットを開いた時に落ちるかを測る診断用の試験。
//
// 目的: 掘削→旋回試験（Tb20eDigSwingTest）では粒が掘った穴やバケットの陰へ落ちやすく、
//       斜面や横速度つきの落下での転がり方を切り分けにくい。同じ粒生成経路（SoilParticleSettings.DiagSpawnRock）で
//       次の 4 条件を 1 回の Play で並べて測る。
//         1) flat_drop : 平坦な地面の 0.6 m 上から静止状態で落下（10 粒）
//         2) flat_v05  : 平坦な地面の 0.6 m 上から水平速さ 0.5 m/s で落下（10 粒。バケット縁からこぼれる想定）
//         3) slope     : 機体から 5〜25 m の範囲で見つかった傾斜地（12〜25°）の 0.4 m 上から静止状態で落下（10 粒）
//         4) bucket    : バケット内に 5 粒を置いて 1.0 s 保持し、その後 2.5 s 開いて落ちた数・残った数を数える
// 起動: Tb20ePushTestRunner が要求ファイルに "_soilroll" を含むラベルを書いて Play を始める。
//       例: Unity -batchmode -projectPath <OperaSim-PhysX> -executeMethod Tb20ePushTestRunner.Run \
//             -pushTestLabel sr0_soilroll -logFile <log>
//       Terrain のコンピュートシェーダが Awake で走るので、-nographics は付けずに実行する。
// 出力: <一時フォルダ>/tb20e_unity_bridge/soil_roll_<ラベル>.summary.txt と soil_roll_<ラベル>.roll.csv。
//       終了時に push_test_done を書き、バッチモードならエディタを終了する。
// 副作用: 地形アセットを変えないよう終了時に OnApplicationQuit を呼んで高さを戻す。シーンは保存しない。
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using UnityEngine;

public class Tb20eSoilRollTest : MonoBehaviour
{
    static readonly string BridgeDir = Path.Combine(Path.GetTempPath(), "tb20e_unity_bridge");

    const int DropCount = 10;
    const int BucketRockCount = 5;
    // 粒どうしの衝突や粒子間力が転がり計測に混ざらないよう、落下点をこの間隔 [m] だけ離す。
    const float DropSpacingM = 0.8f;
    const float FlatDropHeightM = 0.6f;
    const float FlatLaunchSpeedMps = 0.5f;
    const float SlopeDropHeightM = 0.4f;
    const float SettleSeconds = 1.0f;
    const float ObserveDropSeconds = 4.0f;
    const float BucketRaiseSeconds = 1.2f;
    const float BucketHoldSeconds = 1.0f;
    const float BucketDumpSeconds = 2.5f;
    // バケットの当たり判定の箱に少し余白を足して「バケット内に残っている」とみなす距離 [m]。
    const float BucketContainMarginM = 0.08f;

    public string label = "soilroll";

    Tb20eLeverController controller;
    SoilParticleSettings soil;
    Terrain terrain;
    Transform bucketInner;
    string phase = "settle";
    float phaseStart;
    bool slopeFound;
    float slopeDeg;
    int bucketHeldCount, bucketRemainingAfterDump;
    readonly List<GameObject> bucketRocks = new List<GameObject>();
    readonly List<GameObject> dropRocks = new List<GameObject>();

    void Start()
    {
        controller = FindObjectOfType<Tb20eLeverController>();
        soil = FindObjectOfType<SoilParticleSettings>();
        terrain = soil != null ? soil.GetComponent<Terrain>() : FindObjectOfType<Terrain>();
        if (controller != null)
            bucketInner = FindDeep(controller.transform, "bucket_inner");
        if (soil != null)
        {
            soil.diagRecordRoll = true;
            soil.diagRecordWait = true;
        }
        phaseStart = Time.time;
        Debug.Log($"Tb20eSoilRollTest[{label}]: start soil={(soil != null)} terrain={(terrain != null)} bucketInner={(bucketInner != null)}");
    }

    void FixedUpdate()
    {
        if (controller == null || soil == null || terrain == null)
        {
            Finish();
            return;
        }
        float t = Time.time;
        float inPhase = t - phaseStart;
        float boomLever = 0f, bucketLever = 0f;

        switch (phase)
        {
            case "settle":
                if (inPhase >= SettleSeconds)
                {
                    SpawnDropScenarios();
                    phase = "raise_boom";
                    phaseStart = t;
                }
                break;
            case "raise_boom":
                // バケットを開いた時に地面へ擦らず粒が自由落下できるよう、先に少し持ち上げる。
                boomLever = 100f;
                if (inPhase >= BucketRaiseSeconds)
                {
                    SpawnBucketRocks();
                    phase = "bucket_hold";
                    phaseStart = t;
                }
                break;
            case "bucket_hold":
                if (inPhase >= BucketHoldSeconds)
                {
                    bucketHeldCount = CountRocksInBucket();
                    phase = "bucket_dump";
                    phaseStart = t;
                }
                break;
            case "bucket_dump":
                bucketLever = -100f;
                if (inPhase >= BucketDumpSeconds)
                {
                    bucketRemainingAfterDump = CountRocksInBucket();
                    phase = "observe";
                    phaseStart = t;
                }
                break;
            case "observe":
                // 最後の落下・放土から十分待ち、止まった粒も転がり続けた粒も集計する。
                if (inPhase >= ObserveDropSeconds)
                {
                    Finish();
                    return;
                }
                break;
        }

        SetLever(controller.boom, boomLever);
        SetLever(controller.bucket, bucketLever);
        SetLever(controller.arm, 0f);
        SetLever(controller.swing, 0f);
    }

    /// <summary>平坦落下・横速度付き落下・斜面落下の粒を機体から離れた地表の上へ生成する。</summary>
    void SpawnDropScenarios()
    {
        Vector3 basePos = controller.transform.position;
        Vector3 flatCenter = FindFlatPatch(basePos, 10f, 30f, 4f);
        for (int i = 0; i < DropCount; i++)
        {
            float ox = (i - (DropCount - 1) * 0.5f) * DropSpacingM;
            Vector3 p0 = new Vector3(flatCenter.x + ox, 0f, flatCenter.z);
            p0.y = SurfaceY(p0) + FlatDropHeightM;
            SpawnTagged(p0, "flat_drop", Vector3.zero);

            Vector3 p1 = new Vector3(flatCenter.x + ox, 0f, flatCenter.z + 2.5f);
            p1.y = SurfaceY(p1) + FlatDropHeightM;
            SpawnTagged(p1, "flat_v05", new Vector3(0f, 0f, FlatLaunchSpeedMps));
        }

        if (TryFindSlopePatch(basePos, 6f, 35f, 12f, 25f, out Vector3 slopeCenter, out slopeDeg))
        {
            slopeFound = true;
            Vector3 n = TerrainNormal(slopeCenter);
            Vector3 alongSlope = Vector3.Cross(Vector3.up, new Vector3(n.x, 0f, n.z)).normalized;
            if (alongSlope.sqrMagnitude < 0.01f) alongSlope = Vector3.right;
            for (int i = 0; i < DropCount; i++)
            {
                float off = (i - (DropCount - 1) * 0.5f) * DropSpacingM;
                Vector3 ps = slopeCenter + alongSlope * off;
                ps.y = SurfaceY(ps) + SlopeDropHeightM;
                SpawnTagged(ps, "slope", Vector3.zero);
            }
        }
        Debug.Log($"Tb20eSoilRollTest[{label}]: flatCenter={flatCenter} slopeFound={slopeFound} slopeDeg={slopeDeg:0.0}");
    }

    void SpawnTagged(Vector3 pos, string tag, Vector3 initialVelocity)
    {
        var rock = soil.DiagSpawnRock(pos);
        if (rock == null) return;
        var det = rock.GetComponent<RockObjectDetector>();
        if (det != null) det.rollTag = tag;
        var rb = rock.GetComponent<Rigidbody>();
        if (rb != null && initialVelocity.sqrMagnitude > 0f)
            rb.velocity = initialVelocity;
        dropRocks.Add(rock);
    }

    /// <summary>バケット内側（bucket_inner の当たり判定箱の中央付近）に粒を生成して保持・放土を確かめる。</summary>
    void SpawnBucketRocks()
    {
        if (bucketInner == null) return;
        Bounds b = BucketInnerBounds();
        for (int i = 0; i < BucketRockCount; i++)
        {
            float t = BucketRockCount > 1 ? (float)i / (BucketRockCount - 1) - 0.5f : 0f;
            Vector3 p = b.center + new Vector3(t * b.size.x * 0.4f, b.size.y * 0.1f, 0f);
            var rock = soil.DiagSpawnRock(p);
            if (rock == null) continue;
            var det = rock.GetComponent<RockObjectDetector>();
            if (det != null) det.rollTag = "bucket";
            bucketRocks.Add(rock);
        }
    }

    int CountRocksInBucket()
    {
        if (bucketInner == null) return 0;
        Bounds b = BucketInnerBounds();
        b.Expand(BucketContainMarginM * 2f);
        int n = 0;
        foreach (var rock in bucketRocks)
            if (rock != null && b.Contains(rock.transform.position)) n++;
        return n;
    }

    Bounds BucketInnerBounds()
    {
        bool any = false;
        Bounds b = default;
        foreach (var c in bucketInner.GetComponentsInChildren<Collider>(true))
        {
            if (!c.enabled || c.isTrigger) continue;
            if (!any) { b = c.bounds; any = true; }
            else b.Encapsulate(c.bounds);
        }
        return any ? b : new Bounds(bucketInner.position, Vector3.one * 0.4f);
    }

    float SurfaceY(Vector3 pos) => terrain.SampleHeight(pos) + terrain.transform.position.y;

    Vector3 TerrainNormal(Vector3 pos)
    {
        var td = terrain.terrainData;
        float u = Mathf.Clamp01((pos.x - terrain.transform.position.x) / td.size.x);
        float v = Mathf.Clamp01((pos.z - terrain.transform.position.z) / td.size.z);
        return td.GetInterpolatedNormal(u, v);
    }

    /// <summary>機体から指定距離の範囲で最も平らな位置を探す。見つからなければ機体の横を返す。</summary>
    Vector3 FindFlatPatch(Vector3 origin, float minR, float maxR, float sampleSpan)
    {
        Vector3 best = origin + new Vector3(12f, 0f, 0f);
        float bestSlope = float.MaxValue;
        for (float r = minR; r <= maxR; r += 3f)
        {
            for (int a = 0; a < 16; a++)
            {
                float rad = a * Mathf.PI * 2f / 16f;
                Vector3 c = origin + new Vector3(Mathf.Cos(rad) * r, 0f, Mathf.Sin(rad) * r);
                if (!InsideTerrain(c, sampleSpan)) continue;
                float s = MaxPatchSlopeDeg(c, sampleSpan);
                if (s < bestSlope)
                {
                    bestSlope = s;
                    best = c;
                    if (s < 1.0f) return best;
                }
            }
        }
        return best;
    }

    bool TryFindSlopePatch(Vector3 origin, float minR, float maxR, float minDeg, float maxDeg, out Vector3 found, out float foundDeg)
    {
        found = origin;
        foundDeg = 0f;
        float bestDiff = float.MaxValue;
        float target = 0.5f * (minDeg + maxDeg);
        for (float r = minR; r <= maxR; r += 2f)
        {
            for (int a = 0; a < 24; a++)
            {
                float rad = a * Mathf.PI * 2f / 24f;
                Vector3 c = origin + new Vector3(Mathf.Cos(rad) * r, 0f, Mathf.Sin(rad) * r);
                if (!InsideTerrain(c, 3f)) continue;
                float deg = Vector3.Angle(Vector3.up, TerrainNormal(c));
                if (deg >= minDeg && deg <= maxDeg)
                {
                    float diff = Mathf.Abs(deg - target);
                    if (diff < bestDiff)
                    {
                        bestDiff = diff;
                        found = c;
                        foundDeg = deg;
                    }
                }
            }
        }
        return bestDiff < float.MaxValue;
    }

    bool InsideTerrain(Vector3 p, float margin)
    {
        Vector3 o = terrain.transform.position;
        Vector3 sz = terrain.terrainData.size;
        return p.x >= o.x + margin && p.x <= o.x + sz.x - margin && p.z >= o.z + margin && p.z <= o.z + sz.z - margin;
    }

    float MaxPatchSlopeDeg(Vector3 c, float half)
    {
        float maxDeg = 0f;
        for (int ix = -1; ix <= 1; ix++)
            for (int iz = -1; iz <= 1; iz++)
                maxDeg = Mathf.Max(maxDeg, Vector3.Angle(Vector3.up, TerrainNormal(c + new Vector3(ix * half, 0f, iz * half))));
        return maxDeg;
    }

    void Finish()
    {
        // まだ残っている粒も回収・記録して、全粒の結果が roll.csv にそろうようにする。
        if (soil != null) soil.DiagDepositAllNow();

        Directory.CreateDirectory(BridgeDir);
        string rollCsv = "t,reason,tag,touched,end_horiz_m,end_path_m,end_time_s,stopped,stop_horiz_m,stop_time_s,dy_m\n" +
                         (soil != null ? soil.diagRollLog.ToString() : "");
        File.WriteAllText(Path.Combine(BridgeDir, $"soil_roll_{label}.roll.csv"), rollCsv);

        var summary = new StringBuilder($"label={label}\n");
        summary.AppendLine($"slope_found={slopeFound} slope_deg={F(slopeDeg)}");
        summary.AppendLine($"bucket spawned={BucketRockCount} held_after_1s={bucketHeldCount} left_after_dump={bucketRemainingAfterDump}");
        if (soil != null)
        {
            summary.AppendLine(soil.DiagRollSummary());
            summary.Append(TagSummaries(soil.diagRollLog.ToString()));
            summary.AppendLine($"deposit count={soil.diagDepositCount} age_mean_s={F(soil.diagDepositCount > 0 ? (float)(soil.diagDepositAgeSum / soil.diagDepositCount) : float.NaN)} age_max_s={F(soil.diagDepositAgeMax)}");
        }
        File.WriteAllText(Path.Combine(BridgeDir, $"soil_roll_{label}.summary.txt"), summary.ToString());
        File.WriteAllText(Path.Combine(BridgeDir, "push_test_done"), label);
        Debug.Log("Tb20eSoilRollTest:\n" + summary);

        if (soil != null)
            soil.SendMessage("OnApplicationQuit", SendMessageOptions.DontRequireReceiver);
        enabled = false;
#if UNITY_EDITOR
        if (Application.isBatchMode) UnityEditor.EditorApplication.Exit(0);
#endif
    }

    static string TagSummaries(string log)
    {
        var sb = new StringBuilder();
        var byTag = new Dictionary<string, (int n, int touched, int stopped, double hSum, float hMax, double pSum, float pMax, double tSum, float tMax, double shSum, float shMax, double stSum, float stMax)>();
        foreach (var line in log.Split('\n'))
        {
            if (string.IsNullOrWhiteSpace(line)) continue;
            var c = line.Trim().Split(',');
            if (c.Length < 11) continue;
            string tag = string.IsNullOrEmpty(c[2]) ? "untagged" : c[2];
            int touched = int.Parse(c[3], CultureInfo.InvariantCulture);
            float h = float.Parse(c[4], CultureInfo.InvariantCulture);
            float p = float.Parse(c[5], CultureInfo.InvariantCulture);
            float t = float.Parse(c[6], CultureInfo.InvariantCulture);
            int stopped = int.Parse(c[7], CultureInfo.InvariantCulture);
            float sh = float.Parse(c[8], CultureInfo.InvariantCulture);
            float st = float.Parse(c[9], CultureInfo.InvariantCulture);
            byTag.TryGetValue(tag, out var a);
            a.n++;
            if (touched > 0)
            {
                a.touched++;
                a.hSum += h; a.hMax = Mathf.Max(a.hMax, h);
                a.pSum += p; a.pMax = Mathf.Max(a.pMax, p);
                a.tSum += t; a.tMax = Mathf.Max(a.tMax, t);
                if (stopped > 0)
                {
                    a.stopped++;
                    a.shSum += sh; a.shMax = Mathf.Max(a.shMax, sh);
                    a.stSum += st; a.stMax = Mathf.Max(a.stMax, st);
                }
            }
            byTag[tag] = a;
        }
        foreach (var kv in byTag)
        {
            var a = kv.Value;
            sb.AppendLine($"tag={kv.Key} n={a.n} touched={a.touched} stopped={a.stopped} " +
                          $"end_h_mean_m={F(a.touched > 0 ? (float)(a.hSum / a.touched) : float.NaN)} end_h_max_m={F(a.touched > 0 ? a.hMax : float.NaN)} " +
                          $"end_path_mean_m={F(a.touched > 0 ? (float)(a.pSum / a.touched) : float.NaN)} end_path_max_m={F(a.touched > 0 ? a.pMax : float.NaN)} " +
                          $"end_t_mean_s={F(a.touched > 0 ? (float)(a.tSum / a.touched) : float.NaN)} end_t_max_s={F(a.touched > 0 ? a.tMax : float.NaN)} " +
                          $"stop_h_mean_m={F(a.stopped > 0 ? (float)(a.shSum / a.stopped) : float.NaN)} stop_h_max_m={F(a.stopped > 0 ? a.shMax : float.NaN)} " +
                          $"stop_t_mean_s={F(a.stopped > 0 ? (float)(a.stSum / a.stopped) : float.NaN)} stop_t_max_s={F(a.stopped > 0 ? a.stMax : float.NaN)}");
        }
        return sb.ToString();
    }

    static void SetLever(Tb20eLeverController.LeverAxis axis, float lever)
    {
        if (axis == null) return;
        axis.latestLeverInput = lever;
        axis.lastMessageTime = Time.timeAsDouble;
        axis.hasReceivedMessage = true;
    }

    static Transform FindDeep(Transform root, string name)
    {
        foreach (var t in root.GetComponentsInChildren<Transform>(true))
            if (t.name == name) return t;
        return null;
    }

    static string F(float v) => float.IsNaN(v) ? "nan" : v.ToString("0.#####", CultureInfo.InvariantCulture);
}
