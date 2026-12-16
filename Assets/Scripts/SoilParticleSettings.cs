using UnityEngine;
using UnityEditor;
using System.Collections.Generic;
using System;
using GK;
using Unity.Jobs;
using Unity.Collections;
using Unity.Mathematics;
using Unity.Burst;

/// <summary>
/// 各粒子にアタッチしてTerrainとの衝突イベントを通知するユーティリティスクリプト
/// </summary>
public class RockObjectDetector : MonoBehaviour
{

    [Tooltip("衝突イベントを通知する先のマネージャクラス")]
    public SoilParticleSettings manager;
    [Tooltip("Terrainとして扱うGameObject名")]
    public string terrainObjectName = "Terrain";

    public double timecreated { get; private set; } = 0.0;
    public Vector3 pos_last_terrain_collision { get; private set; } = Vector3.zero;  // 最後にTerrainと衝突した位置
    public double last_terrain_collision_time { get; private set; } = double.NegativeInfinity;  // 最後にTerrainと衝突した時刻


    private void Start()
    {
        timecreated = Time.timeAsDouble;

        pos_last_terrain_collision = transform.position;
        last_terrain_collision_time = timecreated;
    }

    private void OnCollisionEnter(Collision collision)
    {
        if (collision.gameObject.name == terrainObjectName)
        {
            pos_last_terrain_collision = transform.position;
            last_terrain_collision_time = Time.timeAsDouble;
        }
    }

    private void OnCollisionStay(Collision collision)
    {
        if (collision.gameObject.name == terrainObjectName)
        {
            pos_last_terrain_collision = transform.position;
            last_terrain_collision_time = Time.timeAsDouble;
        }
    }

    private void FixedUpdate()
    {
        var now = Time.timeAsDouble;
        if (now - timecreated > 1.5)
        {
            var rigidbody = GetComponent<Rigidbody>();

            var velocity = rigidbody.velocity.sqrMagnitude;
            if (velocity < 0.2 && Vector3.Distance(transform.position, pos_last_terrain_collision) < 0.1)
            {
                manager.OnRockTerrainCollision(this.gameObject);
            }
        }
        if (this.transform.position.y - pos_last_terrain_collision.y < -1.0)
        {
            manager.OnRockTerrainCollision(this.gameObject);
        }
    }
}

/// <summary>
/// 掘削時の地形変形パラメータの設定
/// </summary>
public class SoilParticleSettings : MonoBehaviour
{
    public static SoilParticleSettings instance = null;

    [Tooltip("Terrainとして扱うGameObject名")]
    public string terrainObjectName = "Terrain";

    [Tooltip("バケットとして扱うGameObject名")]
    public string bucketObjectName = "Bucket";

    [Tooltip("掘削時の地形変形を有効にする")]
    public bool enable = true;

    [Tooltip("粒子の見た目の大きさ(m)")]
    public float particleVisualRadius = 0.2f;

    [Tooltip("粒子間力を有効化する粒子間距離(m)")]
    public double partileStickDistance = 0.25;

    [Tooltip("粒子反発力を有効化する粒子間距離(m)")]
    public double partileRepulseDistance = 0.05;

    [Tooltip("粒子間力の強さ")]
    public float stickForce = 30.0f;

    [Tooltip("粒子反発力の強さ")]
    public float repulseForce = 0.0f;

    [Tooltip("バケット内側に粒子を出現させる際の接触点からのオフセット(m)")]
    public float bucketSpawnInset = 0.2f;

    [SerializeField]
    [Tooltip("地面の自然崩壊をシミュレートする際に用いる安息角の大きさ(x,y比)")]
    public Vector2 m_AngleOfRepose = new Vector2(30.0f, 45.0f);

    [SerializeField]
    [Tooltip("地面の自然崩壊をシミュレートする際に用いるノイズの大きさ")]
    public int m_ReposeJitter = 0;

    [Tooltip("機体（Rigidbody / ArticulationBody を持つ当たり判定）が地面近くにある場所へは、こぼれた粒を地形として戻さない")]
    public bool excludeDepositUnderBodies = true;

    [Tooltip("excludeDepositUnderBodies で機体とみなす高さの範囲(m、地表から)。地面から始まる履帯（TB20e は高さ約 0.36 m）の下部が入り、上部旋回体の底（地上約 0.4 m 以上）は入らない高さ")]
    public float depositBodyClearance = 0.3f;

    [Tooltip("TB20e の履帯（Tb20eCrawlerTracks が持つ Collider）と土の粒との衝突を無視する")]
    public bool ignoreCrawlerParticleCollisions = true;

    [Tooltip("heightmapを同期する間隔(秒)")]
    public float syncPeriod = 1.0f;

    // 診断用（Tb20eDigSwingTest が読む。2026-12-17、掘削→旋回中の衝撃と地形の当たり判定の更新時刻を突き合わせるため）。
    // ModifyTerrain が地形へ書いた回数と、syncPeriod ごとの機体周りの書き込みの回数。
    [System.NonSerialized] public int diagModifyCount;
    [System.NonSerialized] public int diagPeriodicSyncCount;
    // true の間は地形の当たり判定（TerrainData）への書き込みを止める切り分け用の指定（試験だけが使う）。
    [System.NonSerialized] public bool diagFreezeTerrainWrites;
    [Tooltip("機体（TB20e）が動いている間は、こぼれた粒を地形へ戻さず粒のまま地面に残し、機体が静止してから戻す。" +
             "地形の当たり判定を更新すると履帯との接触が作り直され、旋回中は車体が衝撃を受けるため")]
    public bool deferDepositWhileMachineMoves = false;

    [Tooltip("機体が静止してから、残していた粒を地形へ戻し始めるまでの時間(s)")]
    public float deferredDepositSettleSeconds = 3.0f;

    // ModifyTerrain の呼び出し元別の記録（診断用）。1 行 = 1 回: 時刻, 呼び出し元, 位置 x/z, 機体中心からの水平距離, 機体の下か
    [System.NonSerialized] public readonly System.Text.StringBuilder diagModifyLog = new System.Text.StringBuilder();
    [System.NonSerialized] public bool diagRecordModify;
    private string diagCaller = "other";
    private void DiagLogModify(string caller, Vector3 p)
    {
        diagCaller = caller;
        if (!diagRecordModify) return;
        Vector3 c = machineRigidbodies.Count > 0 && machineRigidbodies[0] != null ? machineRigidbodies[0].position : Vector3.zero;
        bool under = false;
        try { under = IsDepositUnderBody(p, null); } catch (System.Exception) { }
        // 履帯の当たり判定（Tb20eCrawlerTracks の左右の列）までの水平距離の最小値 [m]。0 は履帯の真下（上から見て重なる）
        float trackDist = float.PositiveInfinity;
        foreach (var tr in FindObjectsOfType<Tb20eCrawlerTracks>())
            foreach (var arr in new[] { tr.leftTrack, tr.rightTrack })
                foreach (var col in arr)
                {
                    if (col == null) continue;
                    var cp = col.ClosestPoint(new Vector3(p.x, col.bounds.center.y, p.z));
                    trackDist = Mathf.Min(trackDist, Mathf.Sqrt((cp.x - p.x) * (cp.x - p.x) + (cp.z - p.z) * (cp.z - p.z)));
                }
        diagModifyLog.AppendLine(string.Format(System.Globalization.CultureInfo.InvariantCulture, "{0:F3},{1},{2:F3},{3:F3},{4:F3},{5},{6:F3}",
            Time.time, caller, p.x, p.z, Mathf.Sqrt((p.x - c.x) * (p.x - c.x) + (p.z - c.z) * (p.z - c.z)), under ? 1 : 0, trackDist));
    }

    // 呼び出し元別に、地形の当たり判定への書き込みだけを止める切り分け用の指定（試験だけが使う）
    [System.NonSerialized] public bool diagBlockDig, diagBlockDeposit;
    [System.NonSerialized] public bool diagFreezePeriodicOnly; // true の時は diagFreezeTerrainWrites で機体周りの 1 s 同期だけ止める（ModifyTerrain は止めない）

    [Tooltip("生成する粒子のPefabを設定してください")]
    public GameObject rockPrefab;

    private List<GameObject> rocks;
    private readonly List<Collider> crawlerColliders = new List<Collider>();
    private bool crawlerCollidersInitialized = false;
    private ConvexHullCalculator calc;
    private List<GameObject> buckets;
    private float particle_volume;
    private List<Mesh> mesh_patterns;
    private double last_created_time = 0.0;

    private ParticleForceJob job;
    private JobHandle job_handle;
    private bool job_started = false;
    private NativeArray<float3> job_positions;
    private NativeArray<float3> job_stickForces;
    private NativeArray<float3> job_repulseForces;

    private float timeElapsed = 0.0f;

    ComputeShader cs = null;
    int thermalKernelIdx = -1;
    int xRes = -1;
    int yRes = -1;
    RenderTexture heightmapRT0 = null;
    RenderTexture heightmapRT1 = null;
    RenderTexture sedimentRT = null;

    ComputeShader cs2 = null;
    int digKernelIdx = -1;

    private float[,] originalHeights;

    private TerrainTiler tiler = null;

    private void Awake()
    {
        if (instance == null)
        {
            instance = this;
            DontDestroyOnLoad(gameObject);
        }
        else
        {
            Destroy(gameObject);
        }

        tiler = GetComponent<TerrainTiler>();

        cs = Instantiate(Resources.Load<ComputeShader>("Thermal"));
        if (cs == null)
        {
            throw new MissingReferenceException("Could not find compute shader for thermal erosion");
        }
        thermalKernelIdx = cs.FindKernel("ThermalErosion");

        cs2 = Instantiate(Resources.Load<ComputeShader>("Dig"));
        if (cs2 == null)
        {
            throw new MissingReferenceException("Could not find compute shader for digging");
        }
        digKernelIdx = cs2.FindKernel("Dig");

        // pregenerate particle meshes
        calc = new ConvexHullCalculator();
        rocks = new List<GameObject>();
        buckets = new List<GameObject>();
        particle_volume = (float)(4.0 / 3.0 * Math.PI * Math.Pow(particleVisualRadius, 3));
        mesh_patterns = new List<Mesh>();
        for (int i = 0; i < 10; i++)
        {
            var verts = new List<Vector3>();
            var tris = new List<int>();
            var normals = new List<Vector3>();
            var points = new List<Vector3>();

            points.Clear();

            for (int j = 0; j < 100; j++)
            {
                points.Add(UnityEngine.Random.insideUnitSphere * particleVisualRadius);
            }

            calc.GenerateHull(points, true, ref verts, ref tris, ref normals);

            var mesh = new Mesh();
            mesh.SetVertices(verts);
            mesh.SetTriangles(tris, 0);
            mesh.SetNormals(normals);

            mesh_patterns.Add(mesh);
        }

        last_created_time = Time.timeAsDouble;
    }

    public void RegisterBucket(GameObject bucket)
    {
        buckets.Add(bucket);
    }

    public void UnregisterBucket(GameObject bucket)
    {
        buckets.Remove(bucket);
    }

    /// <summary>
    /// シーン内の Tb20eCrawlerTracks が持つ左右の履帯区画 Collider を収集して保持する。
    /// </summary>
    private void RefreshCrawlerColliders()
    {
        crawlerColliders.Clear();
        var seen = new HashSet<Collider>();
        foreach (var tracks in FindObjectsOfType<Tb20eCrawlerTracks>(true))
        {
            if (tracks == null)
                continue;
            foreach (var col in tracks.leftTrack)
            {
                if (col != null && seen.Add(col))
                    crawlerColliders.Add(col);
            }
            foreach (var col in tracks.rightTrack)
            {
                if (col != null && seen.Add(col))
                    crawlerColliders.Add(col);
            }
        }
        crawlerCollidersInitialized = true;
    }

    /// <summary>
    /// 生成した土の粒と TB20e の履帯区画 Collider との衝突を無効化する。
    /// 実機では履帯の接地圧（TB20e 仕様 32.1 kPa）でほぐれた土はつぶれるため車体を傾ける段差にならないが、
    /// シミュレータ上の剛体粒子（半径 7 cm・0.1 kg）はつぶれず履帯が載ると旋回前から車体が傾く。
    /// バケット・ブレード・地形との衝突は残すため、履帯の Collider のみ Physics.IgnoreCollision を設定する。
    /// </summary>
    private void IgnoreCrawlerCollisions(GameObject rock)
    {
        if (!ignoreCrawlerParticleCollisions || rock == null)
            return;
        if (!crawlerCollidersInitialized)
            RefreshCrawlerColliders();
        if (crawlerColliders.Count == 0)
            return;
        foreach (var rockCol in rock.GetComponentsInChildren<Collider>(true))
        {
            if (rockCol == null)
                continue;
            foreach (var trackCol in crawlerColliders)
            {
                if (trackCol != null)
                    Physics.IgnoreCollision(rockCol, trackCol, true);
            }
        }
    }

    private void CreateRock(Vector3 point)
    {
        var rock = Instantiate(rockPrefab);
        IgnoreCrawlerCollisions(rock);

        rock.transform.parent = null;
        rock.transform.position = point;
        rock.AddComponent<RockObjectDetector>();
        var detector = rock.GetComponent<RockObjectDetector>();
        detector.manager = this;
        detector.terrainObjectName = terrainObjectName;
        rock.GetComponent<MeshFilter>().sharedMesh = mesh_patterns[UnityEngine.Random.Range(0, mesh_patterns.Count)];

        rocks.Add(rock);
    }

    public void OnBucketCollision(Collision other, Vector3 bucketPosition)
    {
        if (!enable)
            return;

        if (other.gameObject.name != terrainObjectName)
            return;

        var now = Time.timeAsDouble;
        if (now - last_created_time > 0.01)
        {
            if (other.contactCount == 0)
                return;
            var contact = other.GetContact(0);
            var terrainPoint = contact.point;
            var rockSpawnPoint = GetBucketInteriorSpawnPoint(terrainPoint, bucketPosition, contact.normal);
            DiagLogModify("dig", terrainPoint);
            ModifyTerrain(terrainPoint, -particle_volume);
            CreateRock(rockSpawnPoint);
            last_created_time = now;
        }
    }

    private Vector3 GetBucketInteriorSpawnPoint(Vector3 contactPoint, Vector3 bucketPosition, Vector3 contactNormal)
    {
        var direction = bucketPosition - contactPoint;
        if (direction.sqrMagnitude < 1e-5f)
        {
            direction = -contactNormal;
        }
        direction.Normalize();
        var inset = Mathf.Max(bucketSpawnInset, 0.0f);
        return contactPoint + direction * inset;
    }

    public void OnBucketTrigger(Collider other, Vector3 bucketPosition)
    {
        if (!enable)
            return;

        if (other.gameObject.name != terrainObjectName)
            return;

        var now = Time.timeAsDouble;
        if (now - last_created_time > 0.01)
        {
            var point = other.ClosestPointOnBounds(bucketPosition);
            DiagLogModify("dig_trigger", point);
            ModifyTerrain(point, -particle_volume);
            CreateRock(point);
            last_created_time = now;
        }
    }

    public void OnRockTerrainCollision(GameObject rock)
    {
        // bucketとの距離が2m以上離れている場合のみ地形に粒子を回収する
        foreach(var bucket in buckets)
        {
            var dist = Vector3.Distance(bucket.transform.position, rock.transform.position);
            if (dist < 2.0) {
                return;
            }
        }
        // 機体が動いている間は、粒を地形へ戻さず粒のまま地面に残す（RockObjectDetector が毎物理更新でここを呼ぶので、
        // 機体が静止して deferredDepositSettleSeconds 経てば自然に戻る）。
        // 理由: 地形の高さを書くと、書いた範囲の大小や高さの変化の有無にかかわらず、TerrainCollider との接触が
        // 作り直される。旋回中は車体が旋回の反力を履帯と地面の摩擦で受けているので、接触が作り直されて摩擦の
        // 蓄えが解放されると、車体ヨー角速度が 20〜37°/s 跳ねる衝撃になる。
        // （2026-12-17、Tb20eDigSwingTest "_cycles2" の _var1〜_var3 で、書き込み直後 30 ms 以内に履帯×地形の
        // 接触途切れが出た割合は 53〜82%（旋回中の無作為な時刻では 11〜21%）。高さの変化を 0 にしても 81〜94%。
        // 書き込みを保留すると旋回中の接触途切れは 0 回、ヨー角速度の最大は 1.3〜2.3°/s になった。）
        // 静止後に戻す待ち時間は、旋回の反力と車体の揺れが収まる分（Tb20eDigSwingTest の旋回終了後のロールの収束）を見込む。
        // 副作用: 作業中にこぼれた土は、作業の手が止まるまで粒のまま地面に残り、盛り上がりとして当たり判定に出ない。
        if (deferDepositWhileMachineMoves && !IsMachineSettled())
            return;
        // 機体（履帯など）が載っている場所へは地形として戻さず、粒を消すだけにする。
        // 地形の盛り上がりは 3×3 セル（約 0.6 m 四方）へ一度に足されるため、こぼれた粒が履帯の下や脇で
        // 地形へ戻ると、硬い履帯の当たり判定が数 mm〜数 cm の段差に載り、旋回で重心が横へ動くたびに
        // 車体がロール方向へ揺れる（2026-12-16、Tb20eDigSwingTest の "_cycles2" と "_nodeposit" の比較で確認）。
        // 実機では、履帯の下に落ちた少量のほぐれた土は接地圧（TB20e 仕様 32.1 kPa）で押しつぶされ、
        // 機体を傾けるほどの段差にはならない。硬い TerrainCollider ではこの締め固めを表せないので、
        // 機体の下に盛らないことで近似する。消える体積は粒 1 個分（数 L 未満）で、掘削量全体に比べて小さい。
        if (excludeDepositUnderBodies && IsDepositUnderBody(rock.transform.position, rock))
        {
            Destroy(rock);
            rocks.Remove(rock);
            return;
        }
        DiagLogModify("deposit", rock.transform.position);
        ModifyTerrain(rock.transform.position, particle_volume);
        Destroy(rock);
        rocks.Remove(rock);
    }

    private readonly List<ArticulationBody> machineBodies = new List<ArticulationBody>();
    private readonly List<Rigidbody> machineRigidbodies = new List<Rigidbody>();
    private float machineSettledSeconds = 0.0f;
    private float machineBodiesRetryTimer = 0.0f;
    // 診断用（試験が CSV へ書く）: 機体の静止の継続時間 [s] と、動いているかの判定に使った最大の速度（線 [m/s]・角 [rad/s]）
    public float DiagMachineSettledSeconds => machineSettledSeconds;
    [System.NonSerialized] public float diagMachineMaxLinear, diagMachineMaxAngular;
    [System.NonSerialized] public string diagMachineMaxLinearName = "", diagMachineMaxAngularName = "";
    // 静止とみなす速度。完全に静止している時にも排土板（blade_link）の ArticulationBody が 0.022 m/s・0.025 rad/s ほど
    // 揺らぐ（2026-12-17、Tb20eDigSwingTest の静止中の実測）ので、その約 1.7 倍に置く。
    // 旋回の全速（20°/s ＝ 0.35 rad/s）やブーム・アームの動作は十分上回る。
    private const float MachineSettledLinearSpeed = 0.04f;
    private const float MachineSettledAngularSpeed = 0.04f;
    // 機体が見つからない（まだ生成されていない）時に探し直す間隔 [s]
    private const float MachineBodiesRetrySeconds = 2.0f;

    /// <summary>機体が deferredDepositSettleSeconds 以上静止しているか。機体が無いシーンでは常に true。</summary>
    private bool IsMachineSettled() => machineSettledSeconds >= deferredDepositSettleSeconds;

    /// <summary>TB20e の履帯を持つ機体の ArticulationBody と Rigidbody を集める（旋回体・アームも含め、動いているかの判定に使う）。</summary>
    private void RefreshMachineBodies()
    {
        machineBodies.Clear();
        machineRigidbodies.Clear();
        foreach (var tracks in FindObjectsOfType<Tb20eCrawlerTracks>(true))
        {
            // 車体は Rigidbody（旋回体・アームは ArticulationBody）なので両方を集める。土の粒の Rigidbody は除く。
            var top = tracks.transform.root;
            foreach (var ab in top.GetComponentsInChildren<ArticulationBody>(true))
                if (!machineBodies.Contains(ab)) machineBodies.Add(ab);
            foreach (var rb in top.GetComponentsInChildren<Rigidbody>(true))
                if (rb.GetComponent<RockObjectDetector>() == null && !machineRigidbodies.Contains(rb)) machineRigidbodies.Add(rb);
        }
    }

    /// <summary>毎物理更新で呼ぶ。機体のどこかが動いている間は静止時間を 0 に戻し、止まっている間は加算する。</summary>
    private void UpdateMachineSettled()
    {
        if (machineBodies.Count == 0 && machineRigidbodies.Count == 0)
        {
            machineBodiesRetryTimer -= Time.fixedDeltaTime;
            if (machineBodiesRetryTimer <= 0.0f)
            {
                RefreshMachineBodies();
                machineBodiesRetryTimer = MachineBodiesRetrySeconds;
            }
        }
        bool moving = false;
        float maxLin = 0.0f, maxAng = 0.0f;
        foreach (var ab in machineBodies)
        {
            if (ab == null) continue;
            if (ab.velocity.magnitude > maxLin) { maxLin = ab.velocity.magnitude; diagMachineMaxLinearName = "AB:" + ab.name; }
            if (ab.angularVelocity.magnitude > maxAng) { maxAng = ab.angularVelocity.magnitude; diagMachineMaxAngularName = "AB:" + ab.name; }
        }
        foreach (var rb in machineRigidbodies)
        {
            if (rb == null) continue;
            if (rb.velocity.magnitude > maxLin) { maxLin = rb.velocity.magnitude; diagMachineMaxLinearName = "RB:" + rb.name; }
            if (rb.angularVelocity.magnitude > maxAng) { maxAng = rb.angularVelocity.magnitude; diagMachineMaxAngularName = "RB:" + rb.name; }
        }
        moving = maxLin > MachineSettledLinearSpeed || maxAng > MachineSettledAngularSpeed;
        diagMachineMaxLinear = maxLin;
        diagMachineMaxAngular = maxAng;
        machineSettledSeconds = moving ? 0.0f : machineSettledSeconds + Time.fixedDeltaTime;
    }

    /// <summary>
    /// 粒を地形へ戻す時に盛り上げる範囲（Dig.compute の 3×3 セル）に、粒以外の動く物体
    /// （Rigidbody か ArticulationBody を持つ当たり判定。TB20e では履帯・ブレード）が地面の近くで重なるかを返す。
    /// </summary>
    /// <param name="point">粒の位置（ワールド座標）。</param>
    /// <param name="rock">調べる粒自身（判定から除く）。</param>
    /// <returns>重なる物体があれば true（その場所へは盛らない）。</returns>
    private bool IsDepositUnderBody(Vector3 point, GameObject rock)
    {
        var terrain = GetComponent<Terrain>();
        var terrainData = terrain.terrainData;
        // 盛り上げる範囲の半分の幅 [m]。Dig.compute が中心セルの前後左右 1 セルまで高さを足すので 1.5 セル分。
        float cell = terrainData.size.x / (terrainData.heightmapResolution - 1);
        float halfWidth = 1.5f * cell;
        float groundY = terrain.SampleHeight(point) + terrain.transform.position.y;
        // 地表から depositBodyClearance の高さまでを調べる。上部旋回体の底やブームなど、地面から離れた部品は数えない。
        var center = new Vector3(point.x, groundY + depositBodyClearance * 0.5f, point.z);
        var halfExtents = new Vector3(halfWidth, depositBodyClearance * 0.5f, halfWidth);
        foreach (var col in Physics.OverlapBox(center, halfExtents, Quaternion.identity, ~0, QueryTriggerInteraction.Ignore))
        {
            if (col.gameObject == rock || col.GetComponent<RockObjectDetector>() != null) continue;
            if (col.attachedRigidbody != null || col.attachedArticulationBody != null) return true;
        }
        return false;
    }

    [BurstCompile]
    private struct ParticleForceJob : IJobParallelFor
    {
        [ReadOnly]
        public float particleStickDistance;
        [ReadOnly]
        public float particleRepulseDistance;
        [ReadOnly]
        public NativeArray<float3> positions;
        [WriteOnly]
        public NativeArray<float3> stickForces;
        [WriteOnly]
        public NativeArray<float3> repulseForces;

        public void Execute(int index)
        {
            var rock1 = positions[index];
            var stickvector = new float3(0, 0, 0);
            var repulvector = new float3(0, 0, 0);
            for (var j = 0; j < positions.Length; j++)
            {
                var rock2 = positions[j];
                float dist = math.distance(rock1, rock2);
                if (dist < particleRepulseDistance)
                {
                    repulvector += rock1 - rock2;
                }
                else if (dist < particleStickDistance)
                {
                    stickvector += rock1 - rock2;
                }
            }
            stickForces[index] = math.normalize(stickvector);
            repulseForces[index] = math.normalize(repulvector);
        }
    }

    private void Destroy()
    {
        if (job_started)
        {
            job_handle.Complete();
            job_positions.Dispose();
            job_stickForces.Dispose();
            job_repulseForces.Dispose();
        }
    }

    // Update is called once per frame
    void UpdateStickForce()
    {
        if (job_started)
        {
            job_handle.Complete();
            if (rocks.Count == job.stickForces.Length && rocks.Count == job.repulseForces.Length)
            {
                for (var i = 0; i < rocks.Count; i++)
                {
                    var rock1 = rocks[i];
                    var stick = job.stickForces[i];
                    var repulse = job.repulseForces[i];
                    if (!float.IsNaN(repulse.x))
                    {
                        rock1.GetComponent<Rigidbody>().AddForce(repulse * SoilParticleSettings.instance.repulseForce);
                    }
                    else if (!float.IsNaN(stick.x))
                    {
                        rock1.GetComponent<Rigidbody>().AddForce(-stick * SoilParticleSettings.instance.stickForce);
                    }
                }
            }
            job_positions.Dispose();
            job_stickForces.Dispose();
            job_repulseForces.Dispose();
        }

        job_positions = new NativeArray<float3>(rocks.Count, Allocator.Persistent);
        job_stickForces = new NativeArray<float3>(rocks.Count, Allocator.Persistent);
        job_repulseForces = new NativeArray<float3>(rocks.Count, Allocator.Persistent);

        for (var i = 0; i < rocks.Count; i++)
        {
            var rock1 = rocks[i];
            job_positions[i] = rock1.transform.position;
        }

        job = new ParticleForceJob();
        job.particleStickDistance = (float)SoilParticleSettings.instance.partileStickDistance;
        job.particleRepulseDistance = (float)SoilParticleSettings.instance.partileRepulseDistance;
        job.positions = job_positions;
        job.stickForces = job_stickForces;
        job.repulseForces = job_repulseForces;

        job_handle = job.Schedule(job_positions.Length, 1);
        job_started = true;
    }

    private void Start()
    {
        RefreshCrawlerColliders();
        var terrainData = gameObject.GetComponent<Terrain>().terrainData;

        originalHeights = terrainData.GetHeights(0, 0, terrainData.heightmapResolution, terrainData.heightmapResolution);

        var terrainTexture = terrainData.heightmapTexture;
        var terrainScale = terrainData.size;

        xRes = terrainTexture.width;
        yRes = terrainTexture.height;

        var texelSize = new Vector2(terrainScale.x / xRes,
                                    terrainScale.z / yRes);

        heightmapRT0 = new RenderTexture(xRes, yRes, 0, RenderTextureFormat.RFloat, RenderTextureReadWrite.Linear);
        heightmapRT0.enableRandomWrite = true;
        heightmapRT0.filterMode = FilterMode.Point;
        heightmapRT1 = new RenderTexture(xRes, yRes, 0, RenderTextureFormat.RFloat, RenderTextureReadWrite.Linear);
        heightmapRT1.enableRandomWrite = true;
        heightmapRT1.filterMode = FilterMode.Point;
        sedimentRT = new RenderTexture(xRes, yRes, 0, RenderTextureFormat.RFloat, RenderTextureReadWrite.Linear);
        sedimentRT.enableRandomWrite = true;
        sedimentRT.filterMode = FilterMode.Point;

        UnityEngine.Graphics.Blit(terrainTexture, heightmapRT0);
        UnityEngine.Graphics.Blit(terrainTexture, heightmapRT1);
        UnityEngine.Graphics.Blit(Texture2D.blackTexture, sedimentRT);

        float dx = (float)texelSize.x;
        float dy = (float)texelSize.y;
        float dxdy = Mathf.Sqrt(dx * dx + dy * dy);

        cs.SetFloat("dt", Time.fixedDeltaTime);
        cs.SetFloat("InvDiagMag", 1.0f / dxdy);
        cs.SetVector("dxdy", new Vector4(dx, dy, 1.0f / dx, 1.0f / dy));
        cs.SetVector("terrainDim", new Vector4(terrainScale.x, terrainScale.y, terrainScale.z));
        cs.SetVector("texDim", new Vector4((float)xRes, (float)yRes, 0.0f, 0.0f));
        cs.SetTexture(thermalKernelIdx, "Sediment", sedimentRT);

        timeElapsed = 0.0f;
    }

    void OnApplicationQuit()
    {
        if (heightmapRT0 != null) heightmapRT0.Release();
        if (heightmapRT1 != null) heightmapRT1.Release();
        if (sedimentRT != null) sedimentRT.Release();
        gameObject.GetComponent<Terrain>().terrainData.SetHeights(0, 0, originalHeights);
    }

    public void ModifyTerrain(Vector3 point, float diff)
    {
        if (!enable)
            return;

        RenderTexture prevRT = RenderTexture.active;

        var terrainData = GetComponent<Terrain>().terrainData;
        Vector3 relpos = (point - transform.position);
        var posXInTerrain = Mathf.Clamp(Mathf.RoundToInt(relpos.x / terrainData.size.x * (xRes - 1)), 0, xRes - 1);
        var posYInTerrain = Mathf.Clamp(Mathf.RoundToInt(relpos.z / terrainData.size.z * (yRes - 1)), 0, yRes - 1);

        cs2.SetTexture(digKernelIdx, "heightmap", heightmapRT0);
        cs2.SetFloat("diff", diff);
        cs2.SetVector("pos", new Vector2(posXInTerrain, posYInTerrain));

        cs2.Dispatch(digKernelIdx, 1, 1, 1);

        RenderTexture.active = heightmapRT0;

        diagModifyCount++;
        if ((diagFreezeTerrainWrites && !diagFreezePeriodicOnly) || (diagBlockDig && diagCaller.StartsWith("dig")) || (diagBlockDeposit && diagCaller.StartsWith("deposit")))
        {
            RenderTexture.active = prevRT;
            return;
        }

        RectInt rect = new RectInt(posXInTerrain - 10, posYInTerrain - 10, 20, 20);
        rect = ClampRectToBounds(rect, xRes, yRes);
        if (rect.width <= 0 || rect.height <= 0)
        {
            RenderTexture.active = prevRT;
            return;
        }
        if (!tiler) {
            terrainData.CopyActiveRenderTextureToHeightmap(rect, rect.min, TerrainHeightmapSyncControl.None);
        } else {
            CopyActiveRenderTextureToHeightmapTiled(rect, point);
        }

        RenderTexture.active = prevRT;
    }

    void DrawDebugRect(RectInt rect, Transform t, Vector3 terrainDatasize, Color color, float duration) {
        var x = rect.x * terrainDatasize.x / xRes + t.position.x;
        var y = rect.y * terrainDatasize.z / yRes + t.position.z;
        var width = rect.width * terrainDatasize.x / xRes;
        var height = rect.height * terrainDatasize.z / yRes;
        var pt1 = new Vector3(x, 0, y);
        var pt2 = new Vector3(x + width, 0, y);
        var pt3 = new Vector3(x + width, 0, y + height);
        var pt4 = new Vector3(x, 0, y + height);
        Debug.DrawLine(pt1, pt2, color, duration, false);
        Debug.DrawLine(pt2, pt3, color, duration, false);
        Debug.DrawLine(pt3, pt4, color, duration, false);
        Debug.DrawLine(pt4, pt1, color, duration, false);
    }

    void CopyActiveRenderTextureToHeightmapTiled(RectInt rect, Vector3 point) {
        var terrainData = gameObject.GetComponent<Terrain>().terrainData;
        foreach (var t in tiler.terrains) {
            var terrainData2 = t.GetComponent<Terrain>().terrainData;
            Vector3 tileRel = t.transform.position - transform.position;
            var tileStartX = Mathf.RoundToInt(tileRel.x / terrainData.size.x * (xRes - 1));
            var tileStartY = Mathf.RoundToInt(tileRel.z / terrainData.size.z * (yRes - 1));
            RectInt rect2 = new RectInt(rect.x - tileStartX, rect.y - tileStartY, rect.width, rect.height);
            //DrawDebugRect(rect2, t.transform, terrainData.size, UnityEngine.Color.green, syncPeriod);
            try {
                var tileBounds = new RectInt(0, 0, terrainData2.heightmapResolution, terrainData2.heightmapResolution);
                var rect2Clamped = IntersectRect(rect2, tileBounds);
                if (rect2Clamped.width <= 0 || rect2Clamped.height <= 0)
                    continue;
                int dx = rect2Clamped.x - rect2.x;
                int dy = rect2Clamped.y - rect2.y;
                var rect1 = new RectInt(rect.x + dx, rect.y + dy, rect2Clamped.width, rect2Clamped.height);
                terrainData2.CopyActiveRenderTextureToHeightmap(rect1, rect2Clamped.min, TerrainHeightmapSyncControl.None);
                //var rect3 = new RectInt();
                //rect3.x = rect2.x;
                //rect3.y = rect2.y;
                //rect3.width = rect1.width;
                //rect3.height = rect1.height;
                //DrawDebugRect(rect3, t.transform, terrainData.size, UnityEngine.Color.red, syncPeriod);
            } catch (Exception e) {
                //Debug.LogException(e);
                //Debug.Log(rect2 + " " + rect);
            }
        }
    }

    private static RectInt ClampRectToBounds(RectInt rect, int width, int height)
    {
        int xMin = Mathf.Max(rect.x, 0);
        int yMin = Mathf.Max(rect.y, 0);
        int xMax = Mathf.Min(rect.x + rect.width, width);
        int yMax = Mathf.Min(rect.y + rect.height, height);
        int w = xMax - xMin;
        int h = yMax - yMin;
        if (w <= 0 || h <= 0)
            return new RectInt(0, 0, 0, 0);
        return new RectInt(xMin, yMin, w, h);
    }

    private static RectInt IntersectRect(RectInt a, RectInt b)
    {
        int xMin = Mathf.Max(a.x, b.x);
        int yMin = Mathf.Max(a.y, b.y);
        int xMax = Mathf.Min(a.x + a.width, b.x + b.width);
        int yMax = Mathf.Min(a.y + a.height, b.y + b.height);
        int w = xMax - xMin;
        int h = yMax - yMin;
        if (w <= 0 || h <= 0)
            return new RectInt(0, 0, 0, 0);
        return new RectInt(xMin, yMin, w, h);
    }

    // Part of this code is from:
    //  com.unity.terrain-tools/Editor/TerrainTools/Erosion/ThermalEroder.cs
    void FixedUpdate()
    {
        timeElapsed += Time.fixedDeltaTime;

        if (!enable)
            return;

        UpdateStickForce();
        UpdateMachineSettled();

        var terrainData = gameObject.GetComponent<Terrain>().terrainData;

        RenderTexture prevRT = RenderTexture.active;

        cs.SetTexture(thermalKernelIdx, "TerrainHeightPrev", heightmapRT0);
        cs.SetTexture(thermalKernelIdx, "TerrainHeight", heightmapRT1);

        Vector2 jitteredTau = m_AngleOfRepose + new Vector2(0.9f * (float)m_ReposeJitter * (UnityEngine.Random.value - 0.5f), 0.9f * (float)m_ReposeJitter * (UnityEngine.Random.value - 0.5f));
        jitteredTau.x = Mathf.Clamp(jitteredTau.x, 0.0f, 89.9f);
        jitteredTau.y = Mathf.Clamp(jitteredTau.y, 0.0f, 89.9f);
        Vector2 m = new Vector2(Mathf.Tan(jitteredTau.x * Mathf.Deg2Rad), Mathf.Tan(jitteredTau.y * Mathf.Deg2Rad));
        cs.SetVector("angleOfRepose", new Vector4(m.x, m.y, 0.0f, 0.0f));

        cs.Dispatch(thermalKernelIdx, xRes / 32, yRes / 32, 1);

        if (timeElapsed >= syncPeriod)
        {
            //Debug.Log("SoilParticle sync.");

            RenderTexture.active = heightmapRT1;
            diagPeriodicSyncCount++;

            foreach (var robot in GameObject.FindGameObjectsWithTag("robot"))
            {
                if (robot.activeInHierarchy && !diagFreezeTerrainWrites)
                {
                    Component base_link = null;
                    try
                    {
                        var childs = new List<Component>(robot.GetComponentsInChildren(typeof(Component)));
                        base_link = childs.Find(c => c.name == "base_link");
                    }
                    catch (ArgumentNullException e)
                    {
                        base_link = robot.GetComponent(typeof(Component));
                    }

                    Vector3 relpos = base_link.transform.position - gameObject.transform.position;
                    var posXInTerrain = (int)(relpos.x / terrainData.size.x * xRes);
                    var posYInTerrain = (int)(relpos.z / terrainData.size.z * yRes);
                    RectInt rect = new RectInt(posXInTerrain - 30, posYInTerrain - 30, 60, 60);
                    if (!tiler) {
                        terrainData.CopyActiveRenderTextureToHeightmap(rect, rect.min, TerrainHeightmapSyncControl.None);
                    } else {
                        // in case if the terrain is tiled
                        CopyActiveRenderTextureToHeightmapTiled(rect, base_link.transform.position);
                    }
                }
            }

            timeElapsed = 0.0f;
        }

        if (!tiler) {
            terrainData.SyncHeightmap();
        } else {
            foreach (var t in tiler.terrains) {
                t.GetComponent<Terrain>().terrainData.SyncHeightmap();
            }
        }

        // swap
        var temp = heightmapRT0;
        heightmapRT0 = heightmapRT1;
        heightmapRT1 = temp;

        RenderTexture.active = prevRT;
    }
}
