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

    // 接地後の水平移動を測る診断用の状態（物理の挙動は変えない）。
    public bool hasTouchedTerrain { get; private set; } = false;
    public Vector3 firstTerrainContactPos { get; private set; } = Vector3.zero;
    public double firstTerrainContactTime { get; private set; } = double.NaN;
    public float horizPathAfterTerrain { get; private set; } = 0.0f;
    public bool hasStoppedAfterTerrain { get; private set; } = false;
    public Vector3 stopAfterTerrainPos { get; private set; } = Vector3.zero;
    public double stopAfterTerrainTime { get; private set; } = double.NaN;
    public string rollTag = "";
    public bool freezeRotationOnTerrain = false;
    private Rigidbody cachedRigidbody = null;
    private RigidbodyConstraints baseConstraints = RigidbodyConstraints.None;
    private bool isTouchingTerrain = false;
    private Vector3 prevFixedPos = Vector3.zero;
    // 接地後に止まったとみなす速さ [m/s]。回収閾値（√0.2 ≒ 0.447 m/s）より十分低い値で、
    // 転がり・すべりがほぼ収まった時点を測るための目安。
    private const float RollStopSpeedThreshold = 0.05f;

    private void Start()
    {
        timecreated = Time.timeAsDouble;

        pos_last_terrain_collision = transform.position;
        last_terrain_collision_time = timecreated;
        prevFixedPos = transform.position;
        cachedRigidbody = GetComponent<Rigidbody>();
        if (cachedRigidbody != null)
            baseConstraints = cachedRigidbody.constraints;
    }

    /// <summary>Terrain との接触位置・時刻を記録し、初回接触なら転がり計測の起点にする。</summary>
    private void RecordTerrainContact()
    {
        var now = Time.timeAsDouble;
        var pos = transform.position;
        if (!hasTouchedTerrain)
        {
            hasTouchedTerrain = true;
            firstTerrainContactPos = pos;
            firstTerrainContactTime = now;
            prevFixedPos = pos;
        }
        pos_last_terrain_collision = pos;
        last_terrain_collision_time = now;

        // 粒の当たり判定は SphereCollider（半径 0.05 m）であり、PhysX では球の転がり抵抗が 0 のため
        // 摩擦を上げても斜面や横速度で回転が生じて転がり続ける。接地中だけ回転を固定してすべり摩擦へ切り替える。
        if (freezeRotationOnTerrain && !isTouchingTerrain)
        {
            isTouchingTerrain = true;
            if (cachedRigidbody == null) cachedRigidbody = GetComponent<Rigidbody>();
            if (cachedRigidbody != null)
            {
                cachedRigidbody.angularVelocity = Vector3.zero;
                cachedRigidbody.constraints = baseConstraints | RigidbodyConstraints.FreezeRotation;
            }
        }
    }

    // 接触相手の物体名を、コライダーごとに覚えて terrainObjectName と比べる。
    // 粒 40 個超が毎物理更新 OnCollisionStay を呼ぶ時に、gameObject.name が毎回文字列を作ってしまい（1 更新に数百 KB）、
    // GC と接触処理の時間が増えたため。名前は実行中に変わらない前提（地形・バケット等は生成後に改名しない）。
    private static readonly Dictionary<int, string> colliderObjectNameCache = new Dictionary<int, string>();

    private bool IsTerrainContact(Collision collision)
    {
        int id = collision.collider.GetInstanceID();
        if (!colliderObjectNameCache.TryGetValue(id, out string objectName))
        {
            // 粒は作っては消えるので ID が溜まり続ける。数千で捨てて作り直す（再取得は 1 回文字列を作るだけ）。
            if (colliderObjectNameCache.Count > 4096) colliderObjectNameCache.Clear();
            objectName = collision.gameObject.name;
            colliderObjectNameCache[id] = objectName;
        }
        return objectName == terrainObjectName;
    }

    private void OnCollisionEnter(Collision collision)
    {
        if (IsTerrainContact(collision))
            RecordTerrainContact();
    }

    private void OnCollisionStay(Collision collision)
    {
        if (IsTerrainContact(collision))
            RecordTerrainContact();
    }

    private void OnCollisionExit(Collision collision)
    {
        // Terrain から離れた時（バケットですくい上げた時・段差から落ちた時）は回転固定を戻す。
        if (isTouchingTerrain && IsTerrainContact(collision))
        {
            isTouchingTerrain = false;
            if (cachedRigidbody != null)
                cachedRigidbody.constraints = baseConstraints;
        }
    }

    private void FixedUpdate()
    {
        if (manager == null)
            return;

        if (hasTouchedTerrain)
        {
            var cur = transform.position;
            float dx = cur.x - prevFixedPos.x;
            float dz = cur.z - prevFixedPos.z;
            horizPathAfterTerrain += Mathf.Sqrt(dx * dx + dz * dz);
            prevFixedPos = cur;
            if (!hasStoppedAfterTerrain)
            {
                var rb = GetComponent<Rigidbody>();
                if (rb != null && rb.velocity.sqrMagnitude < RollStopSpeedThreshold * RollStopSpeedThreshold)
                {
                    hasStoppedAfterTerrain = true;
                    stopAfterTerrainPos = cur;
                    stopAfterTerrainTime = Time.timeAsDouble;
                }
            }
        }

        // 地形の下へすり抜けた粒（盛り上げ更新や掘削穴ですり抜けた場合）は、落下し続ける前に即座に回収へ渡す。
        if (manager.IsRockUnderground(transform.position, pos_last_terrain_collision))
        {
            manager.OnRockTerrainCollision(this.gameObject);
            return;
        }

        var now = Time.timeAsDouble;
        if (now - timecreated > 1.5)
        {
            var rigidbody = GetComponent<Rigidbody>();
            var velocity = rigidbody != null ? rigidbody.velocity.sqrMagnitude : 0.0f;
            // Terrain に直接触れて静止した粒に加え、他の粒の山の上に積もって直接 Terrain に触れていない粒も
            // 地表付近で静止していれば回収対象にする（下層回収時のすり抜け・残留を防ぐ）。
            if (velocity < 0.2f &&
                (Vector3.Distance(transform.position, pos_last_terrain_collision) < 0.1f ||
                 manager.IsNearTerrainForDeposit(transform.position)))
            {
                manager.OnRockTerrainCollision(this.gameObject);
            }
        }
    }
}

/// <summary>
/// 掘削時の地形変形パラメータの設定
/// </summary>
/// <summary>土の硬さの段階。Default は硬さの設定を使わず、力に依存しない従来の掘削のまま。</summary>
public enum SoilHardnessPreset { Default, Soft, Medium, Hard, Custom }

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

    // ---- 掘った時に粒が飛び散らないための生成の工夫（2026-12-21 追加）----
    // 従来は、掘るたびに同じ点（接触点からバケットの中へ bucketSpawnInset 進んだ点）へ粒を出していたため、
    // 直前に出した粒と重なって生まれ、重なりを解く押し出しで粒が数 m/s〜20 m/s で弾け、バケットの外へ飛び出していた。
    [Header("掘った粒の生成（飛び散り防止）")]
    [Tooltip("true の時、生成位置が他の粒・バケット・地形と重なるなら、バケットの当たり判定の箱の内側で重ならない最寄りの点へずらして生む。" +
             "false は従来どおり重なりを気にせず同じ点に出す")]
    public bool spawnAvoidOverlap = true;

    [Tooltip("true の時、生成した粒の初速をバケットの生成位置での速度に合わせる。false は静止（0）で生む")]
    public bool spawnInheritBucketVelocity = true;

    [Tooltip("粒の Rigidbody.maxDepenetrationVelocity [m/s]。重なりを解く押し出しの最大の速さで、小さいほど重なっても弾けない。0 以下は prefab の既定のまま")]
    public float rockMaxDepenetrationVelocity = 1.0f;

    // ---- 土の硬さ（2026-12-17 追加）----
    // 従来の掘削は、バケットが地形に触れていれば押す力に関係なく 0.01 s ごとに粒 1 個分の体積を削り粒を出す。
    // そのため載せているだけでも掘れ続け、通過点実行の「接地中に動かす」が止まった後の待ち（0.35 s）の間に
    // 刃先が 3〜7 cm 沈んだ。土の強さ（掘れ始める力）と掘れる速さを設定できるようにする。
    // 既定（Default・閾値 0・係数 0）は従来の動作と完全に同じ。
    [Header("土の硬さ（Default は力に依存しない従来の掘削）")]
    [Tooltip("硬さの段階。Soft/Medium/Hard を選ぶと下の2つの欄に段階表の値が入る。欄を手で書き換えると Custom になる。Default は 0（力に依存しない従来の掘削）")]
    public SoilHardnessPreset hardnessPreset = SoilHardnessPreset.Default;

    [Tooltip("掘れ始める力 [N]。バケットと地形の接触力（Collision.impulse / fixedDeltaTime）がこれを超えた時だけ掘る。0 以下は力を問わない")]
    public float digThresholdN = 0.0f;

    [Tooltip("接触力をならす時間 [s]（一次遅れの時定数）。接触は数 ms の力積の連なりで、載せているだけでも接触が途切れては再び当たるため、" +
             "1 回ごとの力ではなく時間平均を掘れ始めの判定に使う。0 以下は平均しない（その物理更新の力そのまま）")]
    public float contactForceFilterSeconds = 0.1f;

    [Tooltip("掘れる速さの係数 [m³/(N·s)]。閾値を超えた力 1 N あたり毎秒削る体積。0 以下は掘る時に毎回粒 1 個分を削る（従来どおり）")]
    public float digVolumeRate = 0.0f;

    // ---- 刃先からの掘削（2026-12-21 追加）----
    // 従来はバケットの当たり判定（TB20e では底板・背面の凸包）のどこが地形に触れても掘れたため、
    // バケットの背面を押し付けただけで掘れてしまっていた。実機では刃先が先頭になって土に入り、
    // 刃先の小さな断面に力が集まって圧力が土の抵抗を超えた時に掘れる。requireEdgeEntry を true にすると、
    // 刃先の当たり判定（edgeColliderName）が地形に触れていて、刃先が先頭になる向きで、
    // 刃先の圧力（ならした接触力 ÷ 刃先の断面積）が edgePenetrationPressureKPa を超えた時だけ掘る。
    // 既定（false）は従来の動作と完全に同じ（ほかの機械のバケットを変えないため）。
    [Header("刃先からの掘削（false は従来どおりバケットのどこが触れても掘る）")]
    [Tooltip("true の時、刃先の当たり判定が地形に触れ、刃先が先頭になる向きで、刃先の圧力が閾値を超えた時だけ掘る")]
    public bool requireEdgeEntry = false;

    [Tooltip("刃先として扱う BoxCollider の GameObject 名（バケットの ArticulationBody 配下）。" +
             "箱の X を刃の幅、Z を刃の厚さ、−Y を刃先の向き（底板に沿って刃先へ向かう向き）とみなす")]
    public string edgeColliderName = "Tip";

    [Tooltip("刃先が土に入るのに必要な圧力 [kPa]。刃先の接触力（contactForceFilterSeconds でならした値）÷ 刃先の断面積（幅 × 厚さ）と比べる")]
    public float edgePenetrationPressureKPa = 200.0f;

    [Tooltip("刃先の向きと、土に入っていく向きのなす角の上限 [deg]。動いている時は刃先の動く向き、" +
             "止まって押し付けている時は地表の法線の逆向き（押し込む向き）と比べる")]
    public float edgeMaxAttackAngleDeg = 60.0f;

    [Tooltip("刃先が動いているとみなす最小の速さ [m/s]。これより遅い時は押し付けとして、地表の法線で向きを判定する")]
    public float edgeMinSpeed = 0.02f;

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

    // ---- 履帯専用の地形の当たり判定（2026-12-21 追加）----
    // 地形全体が 1 つの TerrainCollider（単一ハイトフィールド）のままだと、掘削・堆積で離れた場所を
    // 書き換えても、その形状に触れている履帯区画との接触が作り直されて車体に衝撃が入る。
    // Tb20eCrawlerTracks を持つ機体では、履帯区画だけを「描画しない複製 TerrainCollider」に当て、
    // 旋回・走行していない静止中（および走行指令が入った瞬間）にだけ変化範囲の高さを写すことで、
    // 掘削・粒回収による履帯接触の作り直しを避ける。TerrainTiler 使用時や履帯のないシーンでは無効。
    [Header("履帯専用の地形の当たり判定（Tb20eCrawlerTracks があるシーンで自動有効）")]
    [Tooltip("true の時、履帯区画だけを見た目の地形から分離し、遅延同期する非描画 TerrainCollider に当てる")]
    public bool separateTrackTerrain = true;

    [Tooltip("true の時、静止中の自動コピーをせず、走行指令が入った瞬間だけ履帯用地形へ高さを写す。" +
             "静止中の SetHeights でも PhysX の接触ウォームスタートが切れ、車体がわずかに揺れて次の旋回で跳ねたため（2026-12-21 実測）")]
    public bool syncTrackTerrainOnlyOnTravelStart = true;

    [Tooltip("syncTrackTerrainOnlyOnTravelStart が false の時、見た目の地形の書き込みが落ち着いてから履帯用地形へ写すまでの待ち時間 [s]")]
    public float trackTerrainSyncQuietSeconds = 0.5f;

    /// <summary>履帯専用 TerrainCollider の GameObject 名末尾（GroundTruthTipPublisher 等の除外判定に使う）。</summary>
    public const string TrackColliderSuffix = "_TrackCollider";

    private GameObject trackTerrainObject = null;
    private TerrainCollider trackTerrainCollider = null;
    private TerrainCollider visualTerrainCollider = null;
    private TerrainData trackTerrainData = null;
    private readonly List<Tb20eCrawlerTracks> cachedCrawlerTracks = new List<Tb20eCrawlerTracks>();
    private readonly HashSet<Collider> ignoredByTrackTerrain = new HashSet<Collider>();
    private bool hasPendingTrackDirty = false;
    private int trackDirtyMinX, trackDirtyMinY, trackDirtyMaxX, trackDirtyMaxY;
    private double lastVisualTerrainWriteTime = double.NegativeInfinity;
    private int diagTrackTerrainSyncCount = 0;
    private int diagTrackTerrainTravelSyncCount = 0;
    private int diagTrackTerrainSyncSkippedNoDiff = 0;
    private int diagTrackTerrainSyncCells = 0;

    /// <summary>履帯専用の非描画 TerrainCollider が現在有効か。</summary>
    public bool TrackTerrainActive => trackTerrainCollider != null && trackTerrainCollider.enabled;

    // ---- 掘削・堆積箇所の見た目変更（2026-12-21 追加）----
    // 掘った所と土を戻した所が元の地面と同化して見分けにくいため、ModifyTerrain で書き換えたセルの
    // alphamap（splatmap）に暗い土の TerrainLayer を塗る。alphamap は見た目だけで TerrainCollider を
    // 書き換えないため、履帯接触の再構築は起きない。Awake で複製した実行時 TerrainData に層を追加するので、
    // 元の地形アセット（Assets/Terrains/New Terrain.asset）には塗った結果も追加した層も残らない。
    [Header("掘削・堆積箇所のテクスチャ変更")]
    [Tooltip("true の時、掘削・粒の戻し（ModifyTerrain）で書き換えた場所の見た目を暗い土の TerrainLayer で塗る。" +
             "既定は false（HttpScene など既存シーンへの影響を避けるため）")]
    public bool paintModifiedTerrain = false;

    [Tooltip("掘削・堆積箇所に塗る TerrainLayer（任意）。未指定なら実行時に暗い土の層を自動生成する")]
    public TerrainLayer dugSoilLayer = null;

    [Tooltip("dugSoilLayer 未指定時に土台として使うテクスチャ（任意）。未指定なら地形の既存レイヤーを使う")]
    public Texture2D dugSoilBaseTexture = null;

    [Tooltip("自動生成する暗い土レイヤーへ乗算する色（Gamma 色空間の sRGB 乗算）")]
    public Color dugSoilTint = new Color(0.62f, 0.48f, 0.34f, 1.0f);

    [Tooltip("自動生成する暗い土レイヤーのタイルサイズ [m]")]
    public Vector2 dugSoilTileSize = new Vector2(2.0f, 2.0f);

    [Tooltip("中心で dugSoilMaxWeight として塗る半径 [alphamap セル]。Dig.compute の 3x3 掘削を覆う目安")]
    public float dugSoilBrushRadiusCells = 1.2f;

    [Tooltip("中心の外側で元の地面へ滑らかにぼかす幅 [alphamap セル]")]
    public float dugSoilFadeCells = 1.8f;

    [Tooltip("塗った範囲の暗い土レイヤーの重み上限（0〜1）")]
    [Range(0f, 1f)]
    public float dugSoilMaxWeight = 1.0f;

    // 実行時に生成する暗い土テクスチャの解像度。2048px の元テクスチャをそのまま読み戻すと起動が重くメモリも食うため縮小する。
    private const int DugSoilRuntimeTextureSize = 512;

    private TerrainData visualTerrainDataForPaint = null;
    private TerrainLayer runtimeDugLayer = null;
    private Texture2D runtimeDugTexture = null;
    private int dugSoilLayerIndex = -1;
    private int alphamapWidth = 0;
    private int alphamapHeight = 0;
    private int alphamapLayerCount = 0;
    private float[,,] cachedAlphamaps = null;
    private bool hasPendingAlphamapDirty = false;
    private int alphaDirtyMinX, alphaDirtyMinY, alphaDirtyMaxX, alphaDirtyMaxY;
    private bool suppressTerrainPaint = false;

    [System.NonSerialized] public int diagAlphamapFlushCount;
    [System.NonSerialized] public int diagAlphamapCellsMarked;
    [System.NonSerialized] public int diagAlphamapPixelsChanged;
    [System.NonSerialized] public int diagAlphamapDirtyRectCellsTotal;
    [System.NonSerialized] public double diagAlphamapFlushMsMax;

    [Tooltip("heightmapを同期する間隔(秒)")]
    public float syncPeriod = 1.0f;

    // 診断用（Tb20eDigSwingTest が読む。2026-12-17、掘削→旋回中の衝撃と地形の当たり判定の更新時刻を突き合わせるため）。
    // ModifyTerrain が地形へ書いた回数と、syncPeriod ごとの機体周りの書き込みの回数。
    [System.NonSerialized] public int diagModifyCount;
    [System.NonSerialized] public int diagPeriodicSyncCount;
    // true の間は地形の当たり判定（TerrainData）への書き込みを止める切り分け用の指定（試験だけが使う）。
    [System.NonSerialized] public bool diagFreezeTerrainWrites;
    [Tooltip("バケット中心からこの距離(m)以内の粒は、バケット内で扱われているものとして地形へ戻さない。" +
             "TB20e のバケット半径は約 0.50 m のため 0.65 m 前後が目安（従来の 2.0 m は大型機向け）")]
    public float bucketKeepDistance = 0.65f;

    // 2026-12-21 追加: settleCheckSwingAndTravelOnly の時にバケットの真上・真下の粒を保留する条件に、高さの上限を付ける。
    // 以前は高さを問わず、バケット（と腕）が粒の真上のどれだけ高くにあっても、バケットがその場所を離れる（旋回して
    // 止まる）まで戻さなかったため、掘った穴にこぼれた粒は掘削から 11〜15 s 後の旋回後にまとめて戻っていた。
    // 戻すと地形が粒の体積ぶん盛り上がる（粒 1 個あたり約 0.017 m、同じ場所に 40 個で約 0.7 m が上限）ので、
    // バケットの下端がその高さより上にある間は戻してよく、近い間（地形がバケットに食い込む恐れがある間）だけ待たせる。
    [Tooltip("バケット（と腕）の当たり判定の下端が粒より何 m 以上高ければ、真上の粒を地形へ戻してよいか。" +
             "戻した山が届く高さ（粒 1 個で約 0.017 m、同じ場所に 40 個で約 0.7 m）より少し低い値にして、近い間だけ待たせる。" +
             "settleCheckSwingAndTravelOnly の時だけ効く")]
    public float bucketColumnClearance = 0.6f;

    [Tooltip("他の粒の上に積もって Terrain に直接触れていない粒でも、地表からこの高さ(m)以内で静止していれば回収対象にする")]
    public float maxPileDepositHeight = 0.45f;

    [Header("発生量の調節（処理落ち対策。地形から削る総体積は保存）")]
    [Tooltip("粒 1 個が代表する土の体積の倍率（見た目の半径 particleVisualRadius の球体積に対する倍率）。" +
             "大きくすると同じ掘削量でも出る粒の数が減る。1 以下は従来どおり 1 倍")]
    public float particleVolumeMultiplier = 1.0f;

    [Tooltip("同時に存在できる土の粒の上限。0 以下は無制限（従来どおり）。" +
             "上限を超えた時はバケット外にある古い粒から地形へ戻す（移動中は保留キューへ移し静止後に戻す）")]
    public int maxActiveParticles = 0;

    [Tooltip("機体（TB20e）が動いている間は、こぼれた粒を地形へ戻さず粒のまま地面に残し、機体が静止してから戻す。" +
             "地形の当たり判定を更新すると履帯との接触が作り直され、旋回中は車体が衝撃を受けるため")]
    public bool deferDepositWhileMachineMoves = false;

    [Tooltip("機体が静止してから、残していた粒を地形へ戻し始めるまでの時間(s)")]
    public float deferredDepositSettleSeconds = 3.0f;

    // 2026-12-21 追加: 静止の判定に作業機（ブーム・アーム・バケット・ブレード）を含めると、掘っている間は
    // ずっと「動いている」ことになり、こぼれた土が操作を止めて deferredDepositSettleSeconds たつまで地形へ戻らなかった。
    // 粒を戻す時の衝撃は、地形の当たり判定が作り直されて履帯との接触が変わることで起きる（2026-12-17 の調査）ので、
    // 車体（下部走行体）と上部旋回体の動き（走行・旋回、押し付けで車体が浮く動き）だけで判定できるようにする。
    [Tooltip("true の時、静止の判定に車体（Rigidbody）と上部旋回体（旋回軸とその根元側の ArticulationBody）だけを使い、" +
             "ブーム・アーム・バケット・ブレードの動きでは粒を保留しない。false は従来どおり機体全体で判定する")]
    public bool settleCheckSwingAndTravelOnly = false;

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

    [Header("接地後の転がり抑制")]
    [Tooltip("地面（Terrain）に落ちた粒が球（SphereCollider）の当たり判定のまま転がり続けないよう、" +
             "摩擦・角速度減衰・接地中の回転固定を適用する")]
    public bool preventTerrainRolling = true;

    [Tooltip("粒の静止摩擦係数。相手（Terrain・bucket_inner）の既定 0.6 と Average 合成する。" +
             "1.0 なら実効 0.80（atan(0.80) ≒ 38.7° で安息角 30〜45° の中央付近）")]
    public float rockStaticFriction = 1.0f;

    [Tooltip("粒の動摩擦係数。相手（既定 0.6）と Average 合成する。0.9 なら実効 0.75")]
    public float rockDynamicFriction = 0.9f;

    [Tooltip("粒の角速度減衰（Rigidbody.angularDrag）。rockPrefab の既定は 0.1。" +
             "空中や他の粒の上での不要な回転も抑える")]
    public float rockAngularDrag = 8.0f;

    [Tooltip("true の時、Terrain に触れている間だけ粒の回転を固定して転がりをすべり摩擦へ切り替える。" +
             "バケット内・落下中は離れた時に解除されるため影響しない")]
    public bool freezeRotationOnTerrain = true;

    [Tooltip("生成する粒子のPefabを設定してください")]
    public GameObject rockPrefab;

    private List<GameObject> rocks;
    // シーン（SimpleScene.unity）や既存アセットを書き換えずに全粒へ共通の摩擦・反発 0 を当てるための実行時マテリアル。
    private PhysicMaterial runtimeRockMaterial = null;
    private readonly List<Collider> crawlerColliders = new List<Collider>();
    private bool crawlerCollidersInitialized = false;
    private ConvexHullCalculator calc;
    private List<GameObject> buckets;
    private float baseUnitVolume;
    private float particle_volume;
    private List<Mesh> mesh_patterns;
    private double last_created_time = 0.0;
    // 移動中に間引かれた／地形下へ抜けた粒の「後で地形へ戻すべき体積」を保持するキュー。
    private readonly List<(Vector3 pos, float volume, double created)> pendingDeposits = new List<(Vector3 pos, float volume, double created)>();
    // 粒を地形へ戻すまでにかかった時間（粒の生成から戻すまで）の診断。試験が要約に書く。
    [System.NonSerialized] public int diagDepositCount;
    [System.NonSerialized] public double diagDepositAgeSum;
    [System.NonSerialized] public float diagDepositAgeMax;

    /// <summary>粒が地形へ戻らず待っている理由（診断用）。ClassifyDepositWait が上から順に調べ、最初に当てはまったもの。</summary>
    public enum DepositWait { Ready, Young, Fast, FarFromSurface, NearBucket, BucketColumn, MachineMoving }
    // 2026-12-21 追加: 粒が地形へ戻るまでの待ち時間の内訳を測る。粒 1 個が 1 物理更新ぶん待つたびに、その理由の秒数へ足す。
    // First は上の順で最初に当てはまった理由だけ（合計 ＝ 粒の存在時間の合計）。Any は当てはまった理由すべて（重なりあり）。
    [System.NonSerialized] public bool diagRecordWait;
    [System.NonSerialized] public readonly double[] diagWaitFirstSeconds = new double[7];
    [System.NonSerialized] public readonly double[] diagWaitAnySeconds = new double[7];
    [System.NonSerialized] public double diagWaitQueuedSeconds;
    // maxActiveParticles を超えて、古い粒を押し出して戻した回数
    [System.NonSerialized] public int diagEvictCount;
    // 粒が最初に Terrain に触れてから止まる／回収されるまでの水平移動距離と時間の診断（試験が要約・CSV へ書く）。
    [System.NonSerialized] public bool diagRecordRoll;
    [System.NonSerialized] public int diagRollTotalRocks;
    [System.NonSerialized] public int diagRollTouchedRocks;
    [System.NonSerialized] public int diagRollStoppedRocks;
    [System.NonSerialized] public double diagRollEndHorizSum;
    [System.NonSerialized] public float diagRollEndHorizMax;
    [System.NonSerialized] public double diagRollEndPathSum;
    [System.NonSerialized] public float diagRollEndPathMax;
    [System.NonSerialized] public double diagRollEndTimeSum;
    [System.NonSerialized] public float diagRollEndTimeMax;
    [System.NonSerialized] public double diagRollStopHorizSum;
    [System.NonSerialized] public float diagRollStopHorizMax;
    [System.NonSerialized] public double diagRollStopTimeSum;
    [System.NonSerialized] public float diagRollStopTimeMax;
    [System.NonSerialized] public readonly System.Text.StringBuilder diagRollLog = new System.Text.StringBuilder();
    private bool terrainHeightmapDirty = false;
    private float depositGraceRemainingSeconds = 0.0f;
    private int consecutiveMovingSteps = 0;
    private bool deferReadbackInBatch = false;
    private readonly HashSet<Vector2Int> batchDirtyCells = new HashSet<Vector2Int>();
    private Terrain cachedTerrain = null;

    private ParticleForceJob job;
    private JobHandle job_handle;
    private bool job_started = false;
    private int jobCapacity = 0;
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

        // Play 中の掘削・粒の戻しで、地形のアセット（TerrainData）そのものを書き換えないよう複製に差し替える。
        // 終了時（OnApplicationQuit）に元の高さへ戻す処理はあるが、Play 中や終了時にエディタがアセットを保存すると
        // 掘った地形がアセットに残り、次の Play も掘った後の地面から始まっていた（2026-12-21 に GUI で確認）。
        // TerrainTiler がある場合はタイル側が地形を管理するので触らない。
        if (tiler == null)
        {
            var terrain = GetComponent<Terrain>();
            if (terrain != null && terrain.terrainData != null)
            {
                var runtimeData = Instantiate(terrain.terrainData);
                runtimeData.name = terrain.terrainData.name + " (runtime)";
                terrain.terrainData = runtimeData;
                var terrainCollider = GetComponent<TerrainCollider>();
                if (terrainCollider != null) terrainCollider.terrainData = runtimeData;
            }
        }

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
        baseUnitVolume = (float)(4.0 / 3.0 * Math.PI * Math.Pow(particleVisualRadius, 3));
        RefreshEffectiveParticleVolume();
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

    private void OnEnable()
    {
        Tb20eCrawlerTracks.OnTravelStarted += HandleTravelStarted;
    }

    private void OnDisable()
    {
        Tb20eCrawlerTracks.OnTravelStarted -= HandleTravelStarted;
    }

    public void RegisterBucket(GameObject bucket)
    {
        buckets.Add(bucket);
        // バケットが履帯機体のルート外に配置されていた場合でも、掘削・接触は見た目の地形だけに限定する。
        if (trackTerrainCollider != null)
            IgnoreTrackTerrainForHierarchy(bucket);
        // 刃先からの掘削なのに刃先の当たり判定がないバケットは、どこが触れても掘れない。設定漏れに気づけるよう 1 回だけ知らせる。
        if (requireEdgeEntry && !System.Array.Exists(bucket.GetComponentsInChildren<Collider>(true), c => c.name == edgeColliderName))
            Debug.LogWarning($"[SoilParticleSettings] requireEdgeEntry が有効ですが、バケット {bucket.name} の配下に刃先の当たり判定 '{edgeColliderName}' がありません。このバケットでは掘れません。");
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
        cachedCrawlerTracks.Clear();
        var seen = new HashSet<Collider>();
        foreach (var tracks in FindObjectsOfType<Tb20eCrawlerTracks>(true))
        {
            if (tracks == null)
                continue;
            cachedCrawlerTracks.Add(tracks);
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

    /// <summary>particleVisualRadius と particleVolumeMultiplier から粒 1 個の代表体積を更新する。</summary>
    public void RefreshEffectiveParticleVolume()
    {
        baseUnitVolume = (float)(4.0 / 3.0 * Math.PI * Math.Pow(particleVisualRadius, 3));
        particle_volume = baseUnitVolume * Mathf.Max(1.0f, particleVolumeMultiplier);
    }

    private void CreateRock(Vector3 point)
    {
        EnforceMaxActiveParticles();

        var rock = Instantiate(rockPrefab);
        if (spawnAvoidOverlap) point = FindFreeSpawnPoint(point, rock);
        IgnoreCrawlerCollisions(rock);
        IgnoreTrackTerrainForHierarchy(rock);

        rock.transform.parent = null;
        rock.transform.position = point;
        rock.AddComponent<RockObjectDetector>();
        var detector = rock.GetComponent<RockObjectDetector>();
        detector.manager = this;
        detector.terrainObjectName = terrainObjectName;
        if (preventTerrainRolling)
        {
            detector.freezeRotationOnTerrain = freezeRotationOnTerrain;
            var rb = rock.GetComponent<Rigidbody>();
            if (rb != null)
                rb.angularDrag = Mathf.Max(0.0f, rockAngularDrag);
            var mat = GetOrCreateRockMaterial();
            foreach (var col in rock.GetComponentsInChildren<Collider>(true))
                if (col != null) col.sharedMaterial = mat;
        }
        rock.GetComponent<MeshFilter>().sharedMesh = mesh_patterns[UnityEngine.Random.Range(0, mesh_patterns.Count)];

        var spawnBody = rock.GetComponent<Rigidbody>();
        if (spawnBody != null)
        {
            // 重なって生まれた時の押し出しの速さを抑える（0 以下は prefab の既定のまま）
            if (rockMaxDepenetrationVelocity > 0f) spawnBody.maxDepenetrationVelocity = rockMaxDepenetrationVelocity;
            // バケットが動いている最中に生んでも、粒がバケットの動きに置いていかれて壁へ叩きつけられないよう、初速を合わせる
            // （バケットから離れた位置では、回転する剛体の延長としての速度が大きくなりすぎるので、箱の中だけ合わせる）
            if (spawnInheritBucketVelocity && IsInsideAnyBucketBox(point)) spawnBody.velocity = GetBucketPointVelocity(point);
        }

        rocks.Add(rock);
        if (diagTrackSpawn) DiagBeginSpawnTrack(rock, point);
    }

    // 重ならない点を探す格子（粒の直径の 1.1 倍の間隔、原点から近い順）。生成のたびに作らないよう 1 回だけ作る。
    private static Vector3[] spawnSearchOffsets;
    // 探す範囲の上限（原点からの距離を粒の直径の何倍まで探すか）。これより外はバケットの外へ出やすいので探さない。
    private const float SpawnSearchMaxDiameters = 3.0f;

    /// <summary>
    /// 生成位置 desired に粒を置くと他の当たり判定と重なる時、重ならない最寄りの点を返す。
    /// 重ならない点が、バケットの当たり判定を囲む箱（広げずそのまま）の内側にあることも条件にする（壁の向こうへ出さないため）。
    /// 見つからなければ desired をそのまま返す（掘った体積と粒の数を合わせるため、粒を出さないことはしない）。
    /// </summary>
    private Vector3 FindFreeSpawnPoint(Vector3 desired, GameObject rock)
    {
        var sphere = rock.GetComponentInChildren<SphereCollider>();
        float radius = sphere != null ? sphere.radius * Mathf.Max(rock.transform.lossyScale.x, rock.transform.lossyScale.y, rock.transform.lossyScale.z) : 0.05f;
        // 判定は少し小さい球で行う（ちょうど接する配置を重なりとみなして探し続けないため）
        float checkRadius = radius * 0.95f;
        if (!IsSpawnBlocked(desired, checkRadius, rock)) return desired;

        float spacing = radius * 2.2f;
        if (spawnSearchOffsets == null || spawnSearchOffsets.Length == 0 || Mathf.Abs(spawnSearchOffsets[1].magnitude - spacing) > 1e-4f)
        {
            var list = new List<Vector3>();
            int n = Mathf.CeilToInt(SpawnSearchMaxDiameters / 1.1f);
            for (int x = -n; x <= n; x++)
                for (int y = -n; y <= n; y++)
                    for (int z = -n; z <= n; z++)
                    {
                        var o = new Vector3(x, y, z) * spacing;
                        if (o.magnitude <= SpawnSearchMaxDiameters * radius * 2f) list.Add(o);
                    }
            list.Sort((a, b) => a.sqrMagnitude.CompareTo(b.sqrMagnitude));
            spawnSearchOffsets = list.ToArray();
        }
        for (int i = 1; i < spawnSearchOffsets.Length; i++)
        {
            var candidate = desired + spawnSearchOffsets[i];
            if (!IsInsideAnyBucketBox(candidate)) continue;
            if (!IsSpawnBlocked(candidate, checkRadius, rock)) return candidate;
        }
        return desired;
    }

    private bool IsSpawnBlocked(Vector3 point, float radius, GameObject self)
    {
        foreach (var c in Physics.OverlapSphere(point, radius, ~0, QueryTriggerInteraction.Ignore))
            if (c != null && !c.transform.IsChildOf(self.transform)) return true;
        return false;
    }

    /// <summary>粒の位置が、いずれかのバケットの当たり判定を囲む箱の中にあるか。</summary>
    private bool IsInsideAnyBucketBox(Vector3 pos)
    {
        foreach (var bucket in buckets)
        {
            if (bucket == null) continue;
            var b = GetBucketLocalBounds(bucket);
            if (b.size != Vector3.zero && b.Contains(bucket.transform.InverseTransformPoint(pos))) return true;
        }
        return false;
    }

    /// <summary>登録したバケット（最初の有効なもの）の、ワールド座標 point での速度。ArticulationBody でなければゼロ。</summary>
    private Vector3 GetBucketPointVelocity(Vector3 point)
    {
        foreach (var bucket in buckets)
        {
            if (bucket == null) continue;
            var ab = bucket.GetComponentInParent<ArticulationBody>();
            return ab != null ? ab.GetPointVelocity(point) : Vector3.zero;
        }
        return Vector3.zero;
    }

    // ---- 掘削で生まれた粒の生成直後の挙動（診断用。2026-12-21 追加）----
    // 掘る時に粒が飛び散る原因を数値で特定するための記録。diagTrackSpawn が true の時だけ、粒の生成時に
    // 「どこで生まれたか・何と重なっていたか」を測り、生成から DiagSpawnTrackSeconds の間、速さと
    // バケットからの距離を毎物理更新たどる。物理の挙動は変えない。
    // （バケットの当たり判定を囲む箱 GetBucketLocalBounds は、生成位置の探索（IsInsideAnyBucketBox）にも使う。）
    [System.NonSerialized] public bool diagTrackSpawn;
    private const float DiagSpawnTrackSeconds = 1.0f;
    // バケットの当たり判定の箱（メッシュの箱）をこれだけ広げた外を「バケットの外へ出た」とみなす [m]。粒の半径 0.05 m と縁の丸みの余裕。
    private const float DiagBucketExitMargin = 0.15f;

    private class SpawnTrack
    {
        public GameObject rock; public Rigidbody rb; public double t0; public Vector3 spawnPos;
        public float maxSpeed, maxSpeedFirst, maxDisp, maxOutsideDist;
        public bool exited;
    }
    private string diagSpawnRockInfo;
    private readonly List<SpawnTrack> diagSpawnTracks = new List<SpawnTrack>();
    // 完了した粒の集計
    [System.NonSerialized] public int diagSpawnDone, diagSpawnExited, diagSpawnOutsideAtSpawn, diagSpawnOverlapAny, diagSpawnOverlapTerrain, diagSpawnOverlapMachine, diagSpawnOverlapRock, diagSpawnTouchedTerrain;
    [System.NonSerialized] public Vector3 diagSpawnLocalSum;
    [System.NonSerialized] public float diagSpawnMaxSpeed, diagSpawnMaxSpeedFirst, diagSpawnMaxDisp, diagSpawnMaxOutsideDist, diagSpawnMaxPenetration, diagSpawnBucketSpeedSum, diagSpawnSpeedSum, diagSpawnOverlapSphereDepthSum;

    // バケットの当たり判定すべてを囲む箱（バケットのローカル座標）。最初に必要になった時に 1 回だけ作る。
    private readonly Dictionary<GameObject, Bounds> bucketLocalBoundsCache = new Dictionary<GameObject, Bounds>();

    private Bounds GetBucketLocalBounds(GameObject bucket)
    {
        if (bucketLocalBoundsCache.TryGetValue(bucket, out var cached)) return cached;
        bool any = false;
        Bounds box = default;
        foreach (var c in bucket.GetComponentsInChildren<Collider>(true))
        {
            if (c == null || !c.enabled || c.isTrigger) continue;
            // 当たり判定の局所の箱の 8 角をバケットのローカル座標へ移して囲む（回転した箱の AABB より小さく取れる）
            Vector3 center, half;
            if (c is BoxCollider bc) { center = bc.center; half = bc.size * 0.5f; }
            else if (c is MeshCollider mc && mc.sharedMesh != null) { center = mc.sharedMesh.bounds.center; half = mc.sharedMesh.bounds.extents; }
            else continue;
            for (int i = 0; i < 8; i++)
            {
                var corner = center + new Vector3((i & 1) == 0 ? -half.x : half.x, (i & 2) == 0 ? -half.y : half.y, (i & 4) == 0 ? -half.z : half.z);
                var local = bucket.transform.InverseTransformPoint(c.transform.TransformPoint(corner));
                if (!any) { box = new Bounds(local, Vector3.zero); any = true; }
                else box.Encapsulate(local);
            }
        }
        if (any) bucketLocalBoundsCache[bucket] = box;
        return box;
    }

    /// <summary>粒の位置が、バケットの当たり判定すべてを囲む箱の外にある時、その箱までの距離 [m]。箱の中なら 0。</summary>
    private float DiagOutsideBucketDistance(Vector3 pos)
    {
        float nearest = float.MaxValue;
        foreach (var bucket in buckets)
        {
            if (bucket == null) continue;
            var b = GetBucketLocalBounds(bucket);
            if (b.size == Vector3.zero) continue;
            Vector3 l = bucket.transform.InverseTransformPoint(pos) - b.center;
            Vector3 sc = bucket.transform.lossyScale;
            Vector3 d = new Vector3((Mathf.Abs(l.x) - b.extents.x) * Mathf.Abs(sc.x), (Mathf.Abs(l.y) - b.extents.y) * Mathf.Abs(sc.y), (Mathf.Abs(l.z) - b.extents.z) * Mathf.Abs(sc.z));
            nearest = Mathf.Min(nearest, new Vector3(Mathf.Max(d.x, 0f), Mathf.Max(d.y, 0f), Mathf.Max(d.z, 0f)).magnitude);
        }
        return nearest == float.MaxValue ? 0f : nearest;
    }

    private void DiagBeginSpawnTrack(GameObject rock, Vector3 point)
    {
        var tr = new SpawnTrack { rock = rock, rb = rock.GetComponent<Rigidbody>(), t0 = Time.timeAsDouble, spawnPos = point };
        if (diagSpawnRockInfo == null && tr.rb != null)
            diagSpawnRockInfo = $"rock mass_kg={tr.rb.mass:0.###} drag={tr.rb.drag} ang_drag={tr.rb.angularDrag} max_depen_mps={tr.rb.maxDepenetrationVelocity:0.##} collision_mode={tr.rb.collisionDetectionMode} interp={tr.rb.interpolation} spawn_vel0_mps={tr.rb.velocity.magnitude:0.###}";
        // 生成位置の重なり: 粒の球と重なる当たり判定の種類と、いちばん深い食い込み量
        var sphere = rock.GetComponentInChildren<SphereCollider>();
        float radius = sphere != null ? sphere.radius * Mathf.Max(rock.transform.lossyScale.x, rock.transform.lossyScale.y, rock.transform.lossyScale.z) : 0.05f;
        bool terrain = false, machine = false, otherRock = false;
        float maxPen = 0f;
        foreach (var c in Physics.OverlapSphere(point, radius, ~0, QueryTriggerInteraction.Ignore))
        {
            if (c == null || c.transform.IsChildOf(rock.transform)) continue;
            if (c.GetComponentInParent<RockObjectDetector>() != null) { otherRock = true; continue; }
            if (c.gameObject.name == terrainObjectName) terrain = true;
            else if (c.attachedArticulationBody != null || c.attachedRigidbody != null) machine = true;
            if (sphere != null && Physics.ComputePenetration(sphere, point, Quaternion.identity, c, c.transform.position, c.transform.rotation, out _, out float dist))
                maxPen = Mathf.Max(maxPen, dist);
        }
        if (terrain || machine || otherRock) diagSpawnOverlapAny++;
        if (terrain) diagSpawnOverlapTerrain++;
        if (machine) diagSpawnOverlapMachine++;
        if (otherRock) diagSpawnOverlapRock++;
        diagSpawnMaxPenetration = Mathf.Max(diagSpawnMaxPenetration, maxPen);
        diagSpawnOverlapSphereDepthSum += maxPen;
        if (DiagOutsideBucketDistance(point) > 0f) diagSpawnOutsideAtSpawn++;
        foreach (var bucket in buckets) { if (bucket != null) { diagSpawnLocalSum += bucket.transform.InverseTransformPoint(point); break; } }
        // 生成した時のバケットの速さ（粒が静かに入るには、粒の初速がこれに近いほどよい）
        foreach (var bucket in buckets)
        {
            if (bucket == null) continue;
            var ab = bucket.GetComponentInParent<ArticulationBody>();
            diagSpawnBucketSpeedSum += ab != null ? ab.GetPointVelocity(point).magnitude : 0f;
            break;
        }
        diagSpawnTracks.Add(tr);
    }

    /// <summary>毎物理更新、追跡中の粒の速さ・生成位置からの距離・バケットの外へ出たかを更新し、時間が来たら集計へ移す。</summary>
    private void DiagUpdateSpawnTracks()
    {
        double now = Time.timeAsDouble;
        for (int i = diagSpawnTracks.Count - 1; i >= 0; i--)
        {
            var tr = diagSpawnTracks[i];
            double age = now - tr.t0;
            bool alive = tr.rock != null;
            if (alive && tr.rb != null)
            {
                float speed = tr.rb.velocity.magnitude;
                tr.maxSpeed = Mathf.Max(tr.maxSpeed, speed);
                if (age <= 0.1) tr.maxSpeedFirst = Mathf.Max(tr.maxSpeedFirst, speed);
                tr.maxDisp = Mathf.Max(tr.maxDisp, Vector3.Distance(tr.rock.transform.position, tr.spawnPos));
                float outside = DiagOutsideBucketDistance(tr.rock.transform.position);
                tr.maxOutsideDist = Mathf.Max(tr.maxOutsideDist, outside);
                if (outside > DiagBucketExitMargin) tr.exited = true;
            }
            if (!alive || age >= DiagSpawnTrackSeconds)
            {
                diagSpawnDone++;
                if (tr.exited) diagSpawnExited++;
                if (tr.rock != null) { var det = tr.rock.GetComponent<RockObjectDetector>(); if (det != null && det.hasTouchedTerrain) diagSpawnTouchedTerrain++; }
                diagSpawnMaxSpeed = Mathf.Max(diagSpawnMaxSpeed, tr.maxSpeed);
                diagSpawnMaxSpeedFirst = Mathf.Max(diagSpawnMaxSpeedFirst, tr.maxSpeedFirst);
                diagSpawnMaxDisp = Mathf.Max(diagSpawnMaxDisp, tr.maxDisp);
                diagSpawnMaxOutsideDist = Mathf.Max(diagSpawnMaxOutsideDist, tr.maxOutsideDist);
                diagSpawnSpeedSum += tr.maxSpeed;
                diagSpawnTracks.RemoveAt(i);
            }
        }
    }

    /// <summary>生成直後の粒の挙動の要約 1 行。診断用（diagTrackSpawn が true の時だけ中身がある）。</summary>
    public string DiagSpawnSummary()
    {
        var ci = System.Globalization.CultureInfo.InvariantCulture;
        int n = Mathf.Max(diagSpawnDone, 1);
        return (diagSpawnRockInfo ?? "rock -") + "\n" + string.Format(ci,
            "spawn_track tracked={0} exited_1s={1} exit_frac={2:0.###} outside_at_spawn={3} overlap_any={4} overlap_terrain={5} overlap_machine={6} overlap_rock={7} " +
            "penetration_max_m={8:0.####} penetration_mean_m={9:0.####} bucket_speed_mean_mps={10:0.###} max_speed_first0.1s_mps={11:0.###} max_speed_1s_mps={12:0.###} mean_max_speed_mps={13:0.###} " +
            "max_disp_from_spawn_m={14:0.###} max_outside_bucket_m={15:0.###} touched_terrain_1s={16} spawn_local_mean=({17:0.###},{18:0.###},{19:0.###})",
            diagSpawnDone, diagSpawnExited, diagSpawnExited / (float)n, diagSpawnOutsideAtSpawn, diagSpawnOverlapAny, diagSpawnOverlapTerrain, diagSpawnOverlapMachine, diagSpawnOverlapRock,
            diagSpawnMaxPenetration, diagSpawnOverlapSphereDepthSum / Mathf.Max(diagSpawnDone + diagSpawnTracks.Count, 1), diagSpawnBucketSpeedSum / Mathf.Max(diagSpawnDone + diagSpawnTracks.Count, 1),
            diagSpawnMaxSpeedFirst, diagSpawnMaxSpeed, diagSpawnSpeedSum / n, diagSpawnMaxDisp, diagSpawnMaxOutsideDist,
            diagSpawnTouchedTerrain, diagSpawnLocalSum.x / Mathf.Max(diagSpawnDone + diagSpawnTracks.Count, 1), diagSpawnLocalSum.y / Mathf.Max(diagSpawnDone + diagSpawnTracks.Count, 1), diagSpawnLocalSum.z / Mathf.Max(diagSpawnDone + diagSpawnTracks.Count, 1));
    }

    /// <summary>診断試験用。通常の CreateRock と全く同じ経路で粒を 1 個生成して返す。</summary>
    public GameObject DiagSpawnRock(Vector3 point)
    {
        CreateRock(point);
        return rocks.Count > 0 ? rocks[rocks.Count - 1] : null;
    }

    // 段階ごとの掘れ始める力 [N] と掘れる速さの係数 [m³/(N·s)]。
    // 根拠（2026-12-21。換算修正 96f794f・刃先判定 requireEdgeEntry=true 後の Tb20eEdgeDigTest "_contact" で調整）:
    //   - 載せただけ（_touch_lever0、接地直後にブームレバー 0）: ならした力 平均 8 N・最大 398 N、刃先圧力 ≤0.002 kPa（掘削 0 回）。
    //     掘れ始める力はこの最大より上にしないと、載せただけで掘れてしまう。
    //   - 刃先から押し込んだ時（レバー 20/50/100%）: ならした力は平均 2.2〜3.85 kN、最大 4.05〜5.3 kN。
    //   - 換算修正後の Default（力に依存しない従来掘削）の実効掘削速度は 0.064〜0.078 m³/s。
    //   - 旧 Soft（2.0 kN・4e-5）は押し付けの力が 2 kN を下回る間は掘れず、軽い押し（20%）で Default の約半分（0.036 m³/s）、
    //     けいさんが GUI で触ると「まだ硬い」と感じる硬さだった。
    //   - 新 Soft は閾値を載せただけの最大（398 N）の 1.5 倍の 600 N まで下げ、係数を 6e-5 にした。軽い押し（20%）でも
    //     Default 以上（~0.07〜0.08 m³/s）、強く押せば Default を超える（上限は MinDigWriteIntervalSeconds で決まる約 0.14 m³/s）。
    //   - 新 Soft で刃先圧力の閾値（edgePenetrationPressureKPa、既定 200 kPa ≒ 刃先力 1.86 kN）が先に効くと予想したが、
    //     30 kPa と 200 kPa でレバー 5/10/20% の掘れる速さに差がなかった（0.004 と 0.006、0.031 と 0.036、0.074 と 0.076 m³/s）。
    //     掘れる条件は掘れ始める力の方が先に決めるので、刃先圧力はプリセットごとに持たせず 1 つのままにする。
    //   - Medium・Hard は、Soft が柔らかくなっても Soft < Medium < Hard の順が保たれるので値を変えない。
    private static readonly (float thresholdN, float rate)[] HardnessPresets =
    {
        (0f, 0f),         // Default（力に依存しない従来の掘削。欄も 0）
        (600f, 6e-5f),    // Soft
        (3200f, 2.5e-5f), // Medium
        (4000f, 1e-5f),   // Hard
        (0f, 0f),         // Custom（欄の値をそのまま使う）
    };

    // インスペクタでのプリセット変更と欄の手編集を区別するための前回値。
    // シーン YAML（SimpleScene / HttpScene）へ不要なフィールドを増やさないため非シリアライズにする。
    private bool hardnessTrackerInitialized = false;
    private SoilHardnessPreset lastHardnessPreset = SoilHardnessPreset.Default;

    /// <summary>実際に使う掘れ始める力 [N]。プリセット選択時に欄へ値が入るため、欄の値に一本化する（Default は常に 0）。</summary>
    public float EffectiveDigThresholdN => hardnessPreset == SoilHardnessPreset.Default ? 0f : digThresholdN;
    /// <summary>実際に使う掘れる速さの係数 [m³/(N·s)]。プリセット選択時に欄へ値が入るため、欄の値に一本化する（Default は常に 0）。</summary>
    public float EffectiveDigVolumeRate => hardnessPreset == SoilHardnessPreset.Default ? 0f : digVolumeRate;
    private static bool UsesPresetTable(SoilHardnessPreset preset) =>
        preset == SoilHardnessPreset.Soft || preset == SoilHardnessPreset.Medium || preset == SoilHardnessPreset.Hard;
    /// <summary>true の時だけ、力に応じた掘削（閾値・速さ）を使う。false は従来の掘削そのまま。</summary>
    public bool HardnessActive => EffectiveDigThresholdN > 0f || EffectiveDigVolumeRate > 0f;

    /// <summary>指定したプリセットの表の値をインスペクタの欄（digThresholdN / digVolumeRate）へ書き込む。Custom の時は直前の値を残す。</summary>
    private void ApplyHardnessPresetValues(SoilHardnessPreset preset)
    {
        hardnessPreset = preset;
        if (preset == SoilHardnessPreset.Default)
        {
            digThresholdN = 0f;
            digVolumeRate = 0f;
        }
        else if (UsesPresetTable(preset))
        {
            var p = HardnessPresets[(int)preset];
            digThresholdN = p.thresholdN;
            digVolumeRate = p.rate;
        }
        lastHardnessPreset = preset;
        hardnessTrackerInitialized = true;
    }

    /// <summary>
    /// インスペクタでプリセットを変えた時に段階表の値を下の欄へ反映し、欄を手で書き換えた時は Custom へ切り替える。
    /// 初回（シーン読み込み・ドメインリロード直後）は保存済みの値を壊さないよう現在値を記憶するだけにする。
    /// </summary>
    private void OnValidate()
    {
        if (!hardnessTrackerInitialized)
        {
            // 旧版で Soft/Medium/Hard のまま欄が 0/0 で保存されていた場合だけ表の値を補う。
            if (UsesPresetTable(hardnessPreset) && digThresholdN == 0f && digVolumeRate == 0f)
                ApplyHardnessPresetValues(hardnessPreset);
            else
            {
                lastHardnessPreset = hardnessPreset;
                hardnessTrackerInitialized = true;
            }
            return;
        }

        if (hardnessPreset != lastHardnessPreset)
        {
            ApplyHardnessPresetValues(hardnessPreset);
            return;
        }

        if (hardnessPreset == SoilHardnessPreset.Default)
        {
            if (!Mathf.Approximately(digThresholdN, 0f) || !Mathf.Approximately(digVolumeRate, 0f))
            {
                hardnessPreset = SoilHardnessPreset.Custom;
                lastHardnessPreset = SoilHardnessPreset.Custom;
            }
        }
        else if (UsesPresetTable(hardnessPreset))
        {
            var p = HardnessPresets[(int)hardnessPreset];
            if (!Mathf.Approximately(digThresholdN, p.thresholdN) || !Mathf.Approximately(digVolumeRate, p.rate))
            {
                hardnessPreset = SoilHardnessPreset.Custom;
                lastHardnessPreset = SoilHardnessPreset.Custom;
            }
        }
    }

    /// <summary>"soft" / "medium" / "hard" / "default" を設定し、段階表の値を欄へ反映する。他の文字列は false（何も変えない）。</summary>
    public bool TrySetHardnessPreset(string name)
    {
        switch (name)
        {
            case "default": ApplyHardnessPresetValues(SoilHardnessPreset.Default); return true;
            case "soft": ApplyHardnessPresetValues(SoilHardnessPreset.Soft); return true;
            case "medium": ApplyHardnessPresetValues(SoilHardnessPreset.Medium); return true;
            case "hard": ApplyHardnessPresetValues(SoilHardnessPreset.Hard); return true;
            default: return false;
        }
    }

    /// <summary>数値で硬さを指定する（Custom）。thresholdN は掘れ始める力 [N]、rate は掘れる速さの係数 [m³/(N·s)]。</summary>
    public void SetHardnessCustom(float thresholdN, float rate)
    {
        hardnessPreset = SoilHardnessPreset.Custom;
        digThresholdN = thresholdN;
        digVolumeRate = rate;
        lastHardnessPreset = SoilHardnessPreset.Custom;
        hardnessTrackerInitialized = true;
    }

    // 力に応じた掘削の状態。削った体積のうち、まだ粒にしていない分（粒 1 個分たまったら粒を出す）。
    private float pendingParticleVolume = 0.0f;
    // 同じ物理更新の中で、バケットの複数の Collider から来る接触力を足し合わせる（OnCollisionStay は Collider ごとに呼ばれる）。
    private double contactForceStamp = double.NegativeInfinity;
    private float contactForceSum = 0.0f;
    // 閾値を超えた力 × 係数 × 時間 を物理更新ごとに足した、まだ地形から削っていない体積 [m³]
    private float pendingExcessVolume = 0.0f;
    // ならした接触力 [N] と、それを最後に更新した物理更新の時刻
    private float filteredForce = 0.0f;
    private double filterTime = double.NegativeInfinity;
    // 地形を 1 回書き換える最小の体積（粒 1 個分に対する割合）。小さな量を 0.01 s ごとに書くと、書き込みのたびに
    // 地形の当たり判定が更新されて接触が揺れるので、ある程度たまってからまとめて削る。
    private const float MinDigChunkRatio = 0.125f;
    // 力に応じた掘削で地形を書き換える最小の間隔 [s] と、削れずに溜めておく体積の上限（粒 1 個分に対する割合）。
    // 間隔 0.04 s・1 回最大 粒 1 個分なら、掘れる速さの上限は 粒 1 個分 ÷ 0.04 s ≒ 0.14 m³/s（Default の実効 0.064〜0.081 m³/s の 1.8〜2.2 倍）。
    // 書き込みは最大 25 回/s（Default は約 11 回/s）。間隔なしでは 45 回/s になり、50 ms を超えるフレームが出た。
    private const float MinDigWriteIntervalSeconds = 0.04f;
    private const float MaxPendingDigRatio = 2.0f;

    // 刃先の接触力のならし（requireEdgeEntry の時だけ使う）。バケット全体の接触力（contactForceSum）とは別に、
    // 刃先の当たり判定と地形の接触だけを同じ時定数でならす。
    private double edgeForceStamp = double.NegativeInfinity;
    private float edgeForceSum = 0.0f;
    private float filteredEdgeForce = 0.0f;
    private double edgeFilterTime = double.NegativeInfinity;

    // 刃先の判定の内訳（診断用）。掘れなかった理由ごとに、接触の通知（物理更新ごと・Collider ごと）の回数を数える。
    [System.NonSerialized] public int diagEdgeRejectNotEdge, diagEdgeRejectAngle, diagEdgeRejectPressure, diagEdgeAccepted;
    [System.NonSerialized] public float diagMaxEdgePressureKPa;

    // 診断用（試験・Editor 実行が読む）。diagRecordContacts が true の時だけ、接触ごとの記録を溜めて Play 終了時に書く。
    [System.NonSerialized] public bool diagRecordContacts;
    [System.NonSerialized] public int diagDigEvents, diagRocksSpawned, diagContactCalls, diagBelowThresholdCalls;
    [System.NonSerialized] public float diagMaxContactForceN, diagRemovedVolume;

    // 体積の収支（診断用）。ModifyTerrain へ渡した量の合計と、地形へ戻さず消した粒の体積 [m³]。
    // 「掘った分だけ戻る」ことを、地形の体積変化（DiagTerrainVolumeChange）と並べて確かめるために使う。
    [System.NonSerialized] public float diagDigRequestedM3, diagDepositRequestedM3, diagDiscardedUnderBodyM3;
    private readonly System.Text.StringBuilder diagContactLog = new System.Text.StringBuilder("t,kind,force_this_N,force_sum_N,contacts,removed_m3,pending_m3,x,y,z,force_filt_N\n");

    /// <summary>診断の接触記録を CSV へ書く。diagRecordContacts が false の時は何もしない。</summary>
    public void DumpDiagContacts(string path)
    {
        if (!diagRecordContacts) return;
        try { System.IO.File.WriteAllText(path, diagContactLog.ToString()); }
        catch (System.IO.IOException e) { Debug.LogWarning("[SoilParticleSettings] 接触記録を書けません: " + e.Message); }
    }

    /// <summary>
    /// 接触力 [N]（この物理更新の分の力積 / 刻み）を、同じ物理更新の Collider 分と足し合わせて返す。
    /// 硬さの判定と診断に使うだけで、従来の掘削の判断には使わない。
    /// </summary>
    private float AccumulateContactForce(Collision other, double now, out float forceThis)
    {
        forceThis = other.impulse.magnitude / Time.fixedDeltaTime;
        if (now != contactForceStamp)
        {
            // 前の物理更新の接触力が確定したので、ならした力を更新し、閾値を超えた分を「力 × 係数 × 刻み」として
            // 削る体積に足す。接触が途切れていた間（呼び出しがない物理更新）は力 0 としてならす。
            if (contactForceStamp > double.NegativeInfinity)
            {
                float dt = Time.fixedDeltaTime;
                float tau = contactForceFilterSeconds;
                if (tau > 0f)
                {
                    float decay = Mathf.Exp(-(float)(contactForceStamp - filterTime) / tau);
                    filteredForce = filteredForce * decay + (1f - Mathf.Exp(-dt / tau)) * contactForceSum;
                }
                else
                {
                    filteredForce = contactForceSum;
                }
                filterTime = contactForceStamp;
                float rate = EffectiveDigVolumeRate;
                if (rate > 0f)
                {
                    // 接触が 0.1 s 以上途切れていたら、古い分は捨てる（離れている間に溜まった分で触れ直した瞬間に削らない）。
                    if (now - contactForceStamp > 0.1) pendingExcessVolume = 0f;
                    else pendingExcessVolume = Mathf.Min(pendingExcessVolume + rate * Mathf.Max(filteredForce - EffectiveDigThresholdN, 0f) * dt,
                                                         particle_volume * MaxPendingDigRatio);
                }
            }
            contactForceStamp = now;
            contactForceSum = 0f;
        }
        contactForceSum += forceThis;
        diagContactCalls++;
        diagMaxContactForceN = Mathf.Max(diagMaxContactForceN, contactForceSum);
        // kind=c: 接触の通知 1 回（物理更新ごと・Collider ごと）。掘削した時は掘削側で kind=d の行を足す。
        if (diagRecordContacts)
            diagContactLog.AppendLine(string.Format(System.Globalization.CultureInfo.InvariantCulture, "{0:F4},c,{1:F2},{2:F2},{3},0,{4:F6},0,0,0,{5:F2}",
                now, forceThis, contactForceSum, other.contactCount, pendingParticleVolume, FilteredForceNow(now)));
        return contactForceSum;
    }

    /// <summary>掘れ始めの判定に使う、ならした接触力 [N]（最後に確定した物理更新の値を、今の時刻まで力 0 として減衰させたもの）。</summary>
    private float FilteredForceNow(double now)
    {
        if (contactForceFilterSeconds <= 0f) return contactForceSum;
        return filteredForce * Mathf.Exp(-(float)(now - filterTime) / contactForceFilterSeconds);
    }

    /// <summary>診断用: 現在のならしたバケット接触力 [N] を返す。HardnessActive または diagRecordContacts が true の時だけ更新される。</summary>
    public float DiagFilteredForceNow() => FilteredForceNow(Time.timeAsDouble);

    /// <summary>
    /// 刃先からの掘削の判定。この接触（Collider の組）が刃先の当たり判定と地形のもので、刃先が先頭になる向きで、
    /// ならした刃先の圧力が閾値を超えていれば true と、その接触点の番号を返す。
    /// 刃先の接触でない時も含め、呼ばれるたびに刃先の力のならしを進める（刃先が離れている間は力 0 として減衰させる）。
    /// </summary>
    private bool EdgeAllowsDig(Collision other, double now, out int contactIndex)
    {
        contactIndex = -1;
        for (int i = 0; i < other.contactCount; i++)
        {
            var c = other.GetContact(i).thisCollider;
            if (c != null && c.name == edgeColliderName) { contactIndex = i; break; }
        }
        float tau = contactForceFilterSeconds;
        if (now != edgeForceStamp)
        {
            // 前の物理更新の刃先の力が確定したので、ならした値へ入れる（AccumulateContactForce と同じ一次遅れ）。
            if (edgeForceStamp > double.NegativeInfinity)
            {
                if (tau > 0f)
                {
                    float decay = Mathf.Exp(-(float)(edgeForceStamp - edgeFilterTime) / tau);
                    filteredEdgeForce = filteredEdgeForce * decay + (1f - Mathf.Exp(-Time.fixedDeltaTime / tau)) * edgeForceSum;
                }
                else
                {
                    filteredEdgeForce = edgeForceSum;
                }
                edgeFilterTime = edgeForceStamp;
            }
            edgeForceStamp = now;
            edgeForceSum = 0f;
        }
        if (contactIndex < 0)
        {
            diagEdgeRejectNotEdge++;
            return false;
        }
        edgeForceSum += other.impulse.magnitude / Time.fixedDeltaTime;

        var contact = other.GetContact(contactIndex);
        var edge = contact.thisCollider;
        Vector3 cutDir = -edge.transform.up;

        // 向き: 動いている時は刃先が動く向きの先頭にあるか、止まって押し付けている時は刃先が地表へ向いているか。
        // 地形は掘られるまで変形しないので、刃先を押し付けても速さはほぼ 0 になる。そのため止まっている時は
        // 地表の法線（地形から外へ向く）の逆向きと比べる。背面から押した時や、刃先を後ろへ引きずった時は掘らない。
        float cosLimit = Mathf.Cos(Mathf.Clamp(edgeMaxAttackAngleDeg, 0f, 180f) * Mathf.Deg2Rad);
        var body = edge.attachedArticulationBody;
        Vector3 v = body != null ? body.GetPointVelocity(contact.point) : Vector3.zero;
        float attackCos = v.magnitude >= edgeMinSpeed
            ? Vector3.Dot(cutDir, v.normalized)
            : Vector3.Dot(cutDir, -contact.normal);
        if (attackCos < cosLimit)
        {
            diagEdgeRejectAngle++;
            return false;
        }

        // 圧力: ならした刃先の力（最後に確定した物理更新から今までは力 0 として減衰させる。FilteredForceNow と同じ扱い）を、
        // 刃先の断面積（BoxCollider の X × Z、拡大率込み）で割る。
        float edgeForce = tau > 0f ? filteredEdgeForce * Mathf.Exp(-(float)(now - edgeFilterTime) / tau) : edgeForceSum;
        float pressureKPa = edgeForce / EdgeAreaM2(edge) / 1000f;
        diagMaxEdgePressureKPa = Mathf.Max(diagMaxEdgePressureKPa, pressureKPa);
        if (pressureKPa <= edgePenetrationPressureKPa)
        {
            diagEdgeRejectPressure++;
            return false;
        }
        diagEdgeAccepted++;
        return true;
    }

    /// <summary>刃先の断面積 [m²]。BoxCollider の X（刃の幅）× Z（刃の厚さ）。BoxCollider でない時は境界箱の幅 × 最小辺で近似する。</summary>
    private static float EdgeAreaM2(Collider edge)
    {
        if (edge is BoxCollider box)
        {
            Vector3 s = Vector3.Scale(box.size, edge.transform.lossyScale);
            return Mathf.Max(Mathf.Abs(s.x * s.z), 1e-6f);
        }
        Vector3 e = edge.bounds.size;
        float min = Mathf.Min(e.x, Mathf.Min(e.y, e.z));
        float max = Mathf.Max(e.x, Mathf.Max(e.y, e.z));
        return Mathf.Max(min * max, 1e-6f);
    }

    public void OnBucketCollision(Collision other, Vector3 bucketPosition)
    {
        if (!enable)
        {
            // 掘削オフ（rigid）でも、診断の記録だけは接触力を取る（硬い地面に載せた時の力を測るため）。掘削はしない。
            if (diagRecordContacts && other.gameObject.name == terrainObjectName)
                AccumulateContactForce(other, Time.timeAsDouble, out _);
            return;
        }

        if (other.gameObject.name != terrainObjectName)
            return;

        var now = Time.timeAsDouble;

        float forceThis = 0f;
        if (diagRecordContacts || HardnessActive)
            AccumulateContactForce(other, now, out forceThis);

        // 刃先からの掘削: 刃先の当たり判定の接触で、向きと圧力の条件を満たす時だけ先へ進み、その接触点で掘る。
        int contactIndex = 0;
        if (requireEdgeEntry && !EdgeAllowsDig(other, now, out contactIndex))
            return;

        if (now - last_created_time > 0.01)
        {
            if (other.contactCount == 0)
                return;
            var contact = other.GetContact(contactIndex);
            var terrainPoint = contact.point;

            // 力に応じた掘削（硬い土）。閾値以下の接触では何も削らず、粒も出さない。
            if (HardnessActive)
            {
                float threshold = EffectiveDigThresholdN;
                float rate = EffectiveDigVolumeRate;
                float removed = 0f;
                if (rate > 0f)
                {
                    // 速さ係数あり: 閾値を超えた力で溜まった体積を、ある程度たまったら 1 回に最大で粒 1 個分まで削る。
                    // 地形を書き換えるたびに GPU からの読み戻しと当たり判定の更新が走り重いので、書き込みの間隔は MinDigWriteIntervalSeconds 以上あける
                    // （柔らかい土で閾値を大きく超えた時、毎物理更新に書き込むとフレームが 50 ms を超えた）。間隔の間に溜まった分は次の 1 回でまとめて削る。
                    if (pendingExcessVolume >= particle_volume * MinDigChunkRatio && now - last_created_time >= MinDigWriteIntervalSeconds)
                    {
                        removed = Mathf.Min(particle_volume, pendingExcessVolume);
                        pendingExcessVolume -= removed;
                    }
                }
                else if (FilteredForceNow(now) > threshold)
                {
                    // 係数 0: 閾値を超えている間は、従来と同じく毎回粒 1 個分を削る（閾値だけの指定）。
                    removed = particle_volume;
                }
                if (FilteredForceNow(now) <= threshold)
                    diagBelowThresholdCalls++;
                if (removed <= 0f)
                    return;
                DiagLogModify("dig", terrainPoint);
                ModifyTerrain(terrainPoint, -removed);
                diagDigEvents++;
                diagRemovedVolume += removed;
                // 削った体積は粒の数で辻褄を合わせる: 粒 1 個分たまるごとに粒を 1 個出す（体積の保存）。
                pendingParticleVolume += removed;
                if (diagRecordContacts)
                    diagContactLog.AppendLine(string.Format(System.Globalization.CultureInfo.InvariantCulture, "{0:F4},d,{1:F2},{2:F2},{3},{4:F6},{5:F6},{6:F3},{7:F3},{8:F3},{9:F2}",
                        now, forceThis, contactForceSum, other.contactCount, removed, pendingParticleVolume, terrainPoint.x, terrainPoint.y, terrainPoint.z, FilteredForceNow(now)));
                if (pendingParticleVolume >= particle_volume)
                {
                    pendingParticleVolume -= particle_volume;
                    CreateRock(GetBucketInteriorSpawnPoint(terrainPoint, bucketPosition, contact.normal));
                    diagRocksSpawned++;
                }
                last_created_time = now;
                return;
            }

            // 従来の掘削（硬さの設定なし）: 触れていれば最短 0.01 s ごとに基準体積（baseUnitVolume）分を積み上げ、
            // particle_volume（= baseUnitVolume * particleVolumeMultiplier）に達した時にまとめて削って粒を 1 個出す。
            // 削った体積と生成した粒の代表体積は一致させ、粒を減らしても総掘削量は変えない。
            pendingParticleVolume += baseUnitVolume;
            last_created_time = now;
            if (pendingParticleVolume >= particle_volume)
            {
                pendingParticleVolume -= particle_volume;
                var rockSpawnPoint = GetBucketInteriorSpawnPoint(terrainPoint, bucketPosition, contact.normal);
                DiagLogModify("dig", terrainPoint);
                ModifyTerrain(terrainPoint, -particle_volume);
                CreateRock(rockSpawnPoint);
                diagDigEvents++;
                diagRocksSpawned++;
                diagRemovedVolume += particle_volume;
                if (diagRecordContacts)
                    diagContactLog.AppendLine(string.Format(System.Globalization.CultureInfo.InvariantCulture, "{0:F4},d,{1:F2},{2:F2},{3},{4:F6},{5:F6},{6:F3},{7:F3},{8:F3},{9:F2}",
                        now, forceThis, contactForceSum, other.contactCount, particle_volume, pendingParticleVolume, terrainPoint.x, terrainPoint.y, terrainPoint.z, FilteredForceNow(now)));
            }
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

    /// <summary>
    /// 指定座標の粒がバケットの作業範囲内（まだ地形へ戻すべきでない位置）なら true。
    /// settleCheckSwingAndTravelOnly の時は、0.65 m 球の保留（bucketKeepDistance）でバケット横・斜めの粒まで
    /// 長く残さないよう、当たり判定の箱に基づく IsInsideBucketBounds（バケットの中・真上・すぐ下 bucketColumnClearance 未満）に絞る。
    /// 当たり判定が見つからないバケットだけ bucketKeepDistance の球判定を使う。
    /// </summary>
    private bool IsNearBucket(Vector3 pos)
    {
        float keepDist = Mathf.Max(0.0f, bucketKeepDistance);
        foreach (var bucket in buckets)
        {
            if (bucket == null) continue;
            if (settleCheckSwingAndTravelOnly)
            {
                if (IsInsideBucketBounds(bucket, pos, out bool hasBounds))
                    return true;
                if (!hasBounds && Vector3.Distance(bucket.transform.position, pos) < keepDist)
                    return true;
                continue;
            }
            if (Vector3.Distance(bucket.transform.position, pos) < keepDist)
                return true;
        }
        return false;
    }

    // バケットの当たり判定を囲む箱の、物理更新ごとの計算結果。粒 1 個ごと・物理更新ごとに
    // 「バケットの親の下の Collider 全部を集めて箱を作る」と、アーム全体の Collider（数百個）を毎回なめて重く、
    // バケットに粒が溜まる掘削の後半（粒 40 個超）で 1 回の物理更新が 5 ms を超え、描画が 50 ms を超えた（2026-12-21）。
    // 箱はその物理更新の中では変わらないので、物理更新の時刻（fixedTime）が同じ間は計算結果を使い回す。
    // 判定の余白は 0.3 m あり、物理計算の前後で箱が動く量（1 更新で数 mm）は結果に影響しない。
    private struct BucketBoundsCacheEntry
    {
        public double fixedTime;
        public bool hasBounds;
        public Bounds bounds;
    }
    private readonly Dictionary<GameObject, BucketBoundsCacheEntry> bucketBoundsCache = new Dictionary<GameObject, BucketBoundsCacheEntry>();

    /// <summary>バケットの当たり判定（バケット自身と、その親の配下の Collider）を囲む箱を返す。同じ物理更新の間は前回の結果を使う。</summary>
    private Bounds GetBucketCollisionBounds(GameObject bucket, out bool hasBounds)
    {
        double now = Time.fixedTimeAsDouble;
        if (bucketBoundsCache.TryGetValue(bucket, out var cached) && cached.fixedTime == now)
        {
            hasBounds = cached.hasBounds;
            return cached.bounds;
        }
        var root = bucket.transform.parent != null ? bucket.transform.parent : bucket.transform;
        bool any = false;
        Bounds b = default;
        foreach (var c in root.GetComponentsInChildren<Collider>())
        {
            if (!c.enabled || c.isTrigger) continue;
            if (!any) { b = c.bounds; any = true; }
            else b.Encapsulate(c.bounds);
        }
        bucketBoundsCache[bucket] = new BucketBoundsCacheEntry { fixedTime = now, hasBounds = any, bounds = b };
        hasBounds = any;
        return b;
    }

    // バケットの当たり判定を囲む箱を水平にこれだけ広げて、その真上・真下の粒を地形へ戻さない [m]。
    private const float BucketBoundsMargin = 0.3f;

    /// <summary>
    /// 粒が、バケットの当たり判定（バケット自身と、その親の ArticulationBody 配下の Collider）を囲む箱の
    /// 真上・真下（水平に BucketBoundsMargin 広げた範囲）にあり、かつ箱の下端が粒より bucketColumnClearance 未満の高さにあるか。
    /// settleCheckSwingAndTravelOnly の時は、ブームやアームを動かしている間も粒を地形へ戻す。掘った穴にこぼれた粒を
    /// バケットの真下でまとめて地形へ戻すと、穴の底が一度に盛り上がってバケットに食い込み、機体が跳ねた
    /// （2026-12-21 の _digswing_cycles2_var0、ブーム上げ中に 27 粒を一度に戻した時）。バケットが近くにある間は粒のまま残す。
    /// 箱の下端が十分高ければ（バケットが上がりきった後など）盛り上がっても届かないので戻す。
    /// </summary>
    private bool IsInsideBucketBounds(GameObject bucket, Vector3 pos, out bool hasBounds)
    {
        Bounds b = GetBucketCollisionBounds(bucket, out bool any);
        hasBounds = any;
        if (!any) return false;
        // 粒がバケットより高い位置にある時（箱の下端が粒より低い時）は、差が負になるので常に保留側になる。
        return pos.x >= b.min.x - BucketBoundsMargin && pos.x <= b.max.x + BucketBoundsMargin
            && pos.z >= b.min.z - BucketBoundsMargin && pos.z <= b.max.z + BucketBoundsMargin
            && b.min.y - pos.y < bucketColumnClearance;
    }

    /// <summary>指定座標の地表ワールド Y を取得する。</summary>
    private bool TryGetTerrainSurfaceY(Vector3 pos, out float surfaceY)
    {
        if (cachedTerrain == null) cachedTerrain = GetComponent<Terrain>();
        if (cachedTerrain == null) { surfaceY = 0f; return false; }
        surfaceY = cachedTerrain.SampleHeight(pos) + cachedTerrain.transform.position.y;
        return true;
    }

    /// <summary>粒が地形面より下へすり抜けたかを判定する。</summary>
    public bool IsRockUnderground(Vector3 pos, Vector3 posLastTerrainCollision)
    {
        if (pos.y - posLastTerrainCollision.y < -1.0f)
            return true;
        return TryGetTerrainSurfaceY(pos, out float surfaceY) && pos.y < surfaceY - 0.30f;
    }

    /// <summary>他の粒の上に積もって Terrain に直接触れていない粒が、地表付近で回収対象高さにあるかを判定する。</summary>
    public bool IsNearTerrainForDeposit(Vector3 pos)
    {
        if (!TryGetTerrainSurfaceY(pos, out float surfaceY))
            return false;
        float maxH = Mathf.Max(maxPileDepositHeight, particleVisualRadius * 4.0f);
        return pos.y - surfaceY <= maxH;
    }

    /// <summary>
    /// 同時存在粒数の上限（maxActiveParticles）を超えないよう、バケット内を除いた古い粒から回収・破棄する。
    /// 機体移動中（!IsMachineSettled()）は TerrainCollider への書き込みを保留キューへ逃がし、旋回中の衝撃を防ぐ。
    /// </summary>
    private void EnforceMaxActiveParticles()
    {
        if (maxActiveParticles <= 0)
            return;
        for (int i = 0; i < rocks.Count && rocks.Count >= maxActiveParticles; )
        {
            var oldRock = rocks[i];
            if (oldRock == null)
            {
                rocks.RemoveAt(i);
                continue;
            }
            if (IsNearBucket(oldRock.transform.position))
            {
                i++;
                continue;
            }
            diagEvictCount++;
            DepositOrQueueParticle(oldRock, "deposit_evict");
        }
    }

    /// <summary>
    /// 粒が今の物理更新で地形へ戻らない理由を、戻す条件を調べる順（RockObjectDetector.FixedUpdate → OnRockTerrainCollision）に返す。
    /// any が非 null の時は、各理由が当てはまるかを別々に any へ書く（重なりを数えるため）。診断用で、粒の状態は変えない。
    /// </summary>
    private DepositWait ClassifyDepositWait(GameObject rock, bool[] any)
    {
        var det = rock.GetComponent<RockObjectDetector>();
        Vector3 pos = rock.transform.position;
        if (det == null) return DepositWait.Ready;
        if (IsRockUnderground(pos, det.pos_last_terrain_collision)) return DepositWait.Ready;
        var rb = rock.GetComponent<Rigidbody>();
        float velSq = rb != null ? rb.velocity.sqrMagnitude : 0.0f;
        bool young = Time.timeAsDouble - det.timecreated <= 1.5;
        bool fast = velSq >= 0.2f;
        bool far = !(Vector3.Distance(pos, det.pos_last_terrain_collision) < 0.1f || IsNearTerrainForDeposit(pos));
        bool nearBucket = false, column = false;
        float keepDist = Mathf.Max(0.0f, bucketKeepDistance);
        foreach (var bucket in buckets)
        {
            if (bucket == null) continue;
            if (settleCheckSwingAndTravelOnly)
            {
                if (IsInsideBucketBounds(bucket, pos, out bool hasBounds)) column = true;
                else if (!hasBounds && Vector3.Distance(bucket.transform.position, pos) < keepDist) nearBucket = true;
                continue;
            }
            if (Vector3.Distance(bucket.transform.position, pos) < keepDist) nearBucket = true;
        }
        bool moving = deferDepositWhileMachineMoves && !IsMachineSettled();
        if (any != null)
        {
            any[(int)DepositWait.Young] = young; any[(int)DepositWait.Fast] = fast; any[(int)DepositWait.FarFromSurface] = far;
            any[(int)DepositWait.NearBucket] = nearBucket; any[(int)DepositWait.BucketColumn] = column; any[(int)DepositWait.MachineMoving] = moving;
        }
        if (young) return DepositWait.Young;
        if (fast) return DepositWait.Fast;
        if (far) return DepositWait.FarFromSurface;
        if (nearBucket) return DepositWait.NearBucket;
        if (column) return DepositWait.BucketColumn;
        if (moving) return DepositWait.MachineMoving;
        return DepositWait.Ready;
    }

    private readonly bool[] diagWaitAnyScratch = new bool[7];
    /// <summary>毎物理更新、残っている粒それぞれの待ち理由を diagWait*Seconds へ足す（diagRecordWait の時だけ）。</summary>
    private void DiagAccumulateWait()
    {
        double dt = Time.fixedDeltaTime;
        diagWaitQueuedSeconds += pendingDeposits.Count * dt;
        foreach (var rock in rocks)
        {
            if (rock == null) continue;
            System.Array.Clear(diagWaitAnyScratch, 0, diagWaitAnyScratch.Length);
            var first = ClassifyDepositWait(rock, diagWaitAnyScratch);
            diagWaitFirstSeconds[(int)first] += dt;
            for (int i = 1; i < diagWaitAnyScratch.Length; i++)
                if (diagWaitAnyScratch[i]) diagWaitAnySeconds[i] += dt;
        }
    }

    /// <summary>粒 1 個を地形へ戻す（移動中保留が有効なら pendingDeposits へ積むか、機体下なら破棄のみ）。</summary>
    private void DepositOrQueueParticle(GameObject rock, string caller)
    {
        Vector3 pos = rock.transform.position;
        if (excludeDepositUnderBodies && IsDepositUnderBody(pos, rock))
        {
            diagDiscardedUnderBodyM3 += particle_volume;
            RecordRockRoll(rock, caller + "_discard");
            Destroy(rock);
            rocks.Remove(rock);
            return;
        }
        if (deferDepositWhileMachineMoves && !IsMachineSettled())
        {
            pendingDeposits.Add((pos, particle_volume, RockCreatedTime(rock)));
            RecordRockRoll(rock, caller + "_queue");
            Destroy(rock);
            rocks.Remove(rock);
            return;
        }
        DiagLogModify(caller, pos);
        ModifyTerrain(pos, particle_volume);
        RecordDepositAge(RockCreatedTime(rock));
        RecordRockRoll(rock, caller);
        depositGraceRemainingSeconds = PostDepositGraceSeconds;
        Destroy(rock);
        rocks.Remove(rock);
    }

    /// <summary>
    /// 機体が静止した時に、保留キュー（pendingDeposits）と静止済みの粒を 1 回のステップでまとめて地形へ戻す。
    /// 連続した複数ステップで SyncHeightmap() を何度も呼ぶと履帯の接触再構築が共振することがあるため、
    /// Dig.compute を先にまとめて実行し、重複セルを除いた 5×5 読み戻しと 1 回の SyncHeightmap() で終える。
    /// </summary>
    private void FlushSettledDepositsBatch()
    {
        if (pendingDeposits.Count == 0 && rocks.Count == 0)
            return;

        deferReadbackInBatch = true;
        batchDirtyCells.Clear();
        try
        {
            for (int i = 0; i < pendingDeposits.Count; i++)
            {
                var item = pendingDeposits[i];
                if (excludeDepositUnderBodies && IsDepositUnderBody(item.pos, null))
                {
                    diagDiscardedUnderBodyM3 += item.volume;
                    continue;
                }
                DiagLogModify("deposit_pending", item.pos);
                ModifyTerrain(item.pos, item.volume);
                RecordDepositAge(item.created);
                depositGraceRemainingSeconds = PostDepositGraceSeconds;
            }
            pendingDeposits.Clear();

            double now = Time.timeAsDouble;
            for (int i = rocks.Count - 1; i >= 0; i--)
            {
                var rock = rocks[i];
                if (rock == null) { rocks.RemoveAt(i); continue; }
                var det = rock.GetComponent<RockObjectDetector>();
                bool underground = det != null && IsRockUnderground(rock.transform.position, det.pos_last_terrain_collision);
                if (!underground && IsNearBucket(rock.transform.position))
                    continue;
                bool ready = underground;
                if (!ready && det != null && now - det.timecreated > 1.5)
                {
                    var rb = rock.GetComponent<Rigidbody>();
                    float velSq = rb != null ? rb.velocity.sqrMagnitude : 0.0f;
                    if (velSq < 0.2f &&
                        (Vector3.Distance(rock.transform.position, det.pos_last_terrain_collision) < 0.1f ||
                         IsNearTerrainForDeposit(rock.transform.position)))
                    {
                        ready = true;
                    }
                }
                if (!ready)
                    continue;

                if (excludeDepositUnderBodies && IsDepositUnderBody(rock.transform.position, rock))
                {
                    diagDiscardedUnderBodyM3 += particle_volume;
                    RecordRockRoll(rock, "batch_discard");
                    Destroy(rock);
                    rocks.RemoveAt(i);
                    continue;
                }
                DiagLogModify("deposit", rock.transform.position);
                ModifyTerrain(rock.transform.position, particle_volume);
                RecordDepositAge(RockCreatedTime(rock));
                RecordRockRoll(rock, "batch_deposit");
                depositGraceRemainingSeconds = PostDepositGraceSeconds;
                Destroy(rock);
                rocks.RemoveAt(i);
            }
        }
        finally
        {
            deferReadbackInBatch = false;
            FlushBatchDirtyCells();
        }
    }

    /// <summary>一括堆積で変更した heightmap セル（重複排除済み）だけを GPU から読み戻す。</summary>
    private void FlushBatchDirtyCells()
    {
        if (batchDirtyCells.Count == 0 || !enable)
            return;
        if (diagFreezeTerrainWrites && !diagFreezePeriodicOnly)
        {
            batchDirtyCells.Clear();
            return;
        }
        var terrainData = GetComponent<Terrain>().terrainData;
        RenderTexture prevRT = RenderTexture.active;
        RenderTexture.active = heightmapRT0;
        foreach (var cell in batchDirtyCells)
        {
            RectInt rect = ClampRectToBounds(new RectInt(cell.x - 2, cell.y - 2, 5, 5), xRes, yRes);
            if (rect.width <= 0 || rect.height <= 0) continue;
            if (!tiler)
            {
                terrainData.CopyActiveRenderTextureToHeightmap(rect, rect.min, TerrainHeightmapSyncControl.None);
                MarkTrackTerrainDirty(rect);
            }
            else
            {
                Vector3 pt = transform.position + new Vector3((float)cell.x / (xRes - 1) * terrainData.size.x, 0f, (float)cell.y / (yRes - 1) * terrainData.size.z);
                CopyActiveRenderTextureToHeightmapTiled(rect, pt);
            }
            terrainHeightmapDirty = true;
        }
        RenderTexture.active = prevRT;
        batchDirtyCells.Clear();
    }

    public void OnRockTerrainCollision(GameObject rock)
    {
        if (rock == null)
            return;

        var det = rock.GetComponent<RockObjectDetector>();
        bool underground = det != null && IsRockUnderground(rock.transform.position, det.pos_last_terrain_collision);

        // バケット中心から bucketKeepDistance 以内の粒は作業中の土として保持する（地形下すり抜けは除く）。
        if (!underground && IsNearBucket(rock.transform.position))
            return;

        // 機体が動いている間は、粒を地形へ戻さず粒のまま地面に残す（旋回中に TerrainCollider の接触が
        // 作り直されて車体ヨー角速度が跳ねる衝撃を防ぐため）。
        // ただし地形の下へすり抜けた粒は、落下し続けて残留しないよう GameObject を破棄して
        // pendingDeposits キューへ退避し、機体静止後にまとめて地形へ戻す。
        if (deferDepositWhileMachineMoves && !IsMachineSettled())
        {
            if (underground)
                DepositOrQueueParticle(rock, "deposit");
            return;
        }

        // 機体（履帯・ブレード等）が載っている場所へは地形として戻さず、粒を消すだけにする。
        if (excludeDepositUnderBodies && IsDepositUnderBody(rock.transform.position, rock))
        {
            diagDiscardedUnderBodyM3 += particle_volume;
            RecordRockRoll(rock, "discard");
            Destroy(rock);
            rocks.Remove(rock);
            return;
        }
        DiagLogModify("deposit", rock.transform.position);
        ModifyTerrain(rock.transform.position, particle_volume);
        RecordDepositAge(RockCreatedTime(rock));
        RecordRockRoll(rock, "deposit");
        depositGraceRemainingSeconds = PostDepositGraceSeconds;
        Destroy(rock);
        rocks.Remove(rock);
    }

    /// <summary>粒の生成時刻 [s]。RockObjectDetector がない時は今の時刻（経過 0 として数える）。</summary>
    private static double RockCreatedTime(GameObject rock)
    {
        var det = rock != null ? rock.GetComponent<RockObjectDetector>() : null;
        return det != null ? det.timecreated : Time.timeAsDouble;
    }

    /// <summary>粒を地形へ戻した時に、生成からの経過時間を診断用に足す。</summary>
    private void RecordDepositAge(double created)
    {
        float age = (float)(Time.timeAsDouble - created);
        diagDepositCount++;
        diagDepositAgeSum += age;
        diagDepositAgeMax = Mathf.Max(diagDepositAgeMax, age);
    }

    /// <summary>粒を破棄する直前に、接地後の水平移動距離と時間を診断用に記録する。</summary>
    private void RecordRockRoll(GameObject rock, string reason)
    {
        if (rock == null) return;
        diagRollTotalRocks++;
        var det = rock.GetComponent<RockObjectDetector>();
        if (det == null || !det.hasTouchedTerrain)
        {
            if (diagRecordRoll)
                diagRollLog.AppendLine(string.Format(System.Globalization.CultureInfo.InvariantCulture,
                    "{0:F3},{1},{2},0,0,0,0,0,0,0,0", Time.time, reason, det != null ? det.rollTag : ""));
            return;
        }
        Vector3 p0 = det.firstTerrainContactPos;
        Vector3 p1 = rock.transform.position;
        float endHoriz = Mathf.Sqrt((p1.x - p0.x) * (p1.x - p0.x) + (p1.z - p0.z) * (p1.z - p0.z));
        float endPath = det.horizPathAfterTerrain;
        float endTime = (float)(Time.timeAsDouble - det.firstTerrainContactTime);
        diagRollTouchedRocks++;
        diagRollEndHorizSum += endHoriz;
        diagRollEndHorizMax = Mathf.Max(diagRollEndHorizMax, endHoriz);
        diagRollEndPathSum += endPath;
        diagRollEndPathMax = Mathf.Max(diagRollEndPathMax, endPath);
        diagRollEndTimeSum += endTime;
        diagRollEndTimeMax = Mathf.Max(diagRollEndTimeMax, endTime);

        float stopHoriz = float.NaN;
        float stopTime = float.NaN;
        if (det.hasStoppedAfterTerrain)
        {
            Vector3 ps = det.stopAfterTerrainPos;
            stopHoriz = Mathf.Sqrt((ps.x - p0.x) * (ps.x - p0.x) + (ps.z - p0.z) * (ps.z - p0.z));
            stopTime = (float)(det.stopAfterTerrainTime - det.firstTerrainContactTime);
            diagRollStoppedRocks++;
            diagRollStopHorizSum += stopHoriz;
            diagRollStopHorizMax = Mathf.Max(diagRollStopHorizMax, stopHoriz);
            diagRollStopTimeSum += stopTime;
            diagRollStopTimeMax = Mathf.Max(diagRollStopTimeMax, stopTime);
        }
        if (diagRecordRoll)
            diagRollLog.AppendLine(string.Format(System.Globalization.CultureInfo.InvariantCulture,
                "{0:F3},{1},{2},1,{3:F4},{4:F4},{5:F4},{6},{7:F4},{8:F4},{9:F4}",
                Time.time, reason, det.rollTag, endHoriz, endPath, endTime,
                det.hasStoppedAfterTerrain ? 1 : 0,
                det.hasStoppedAfterTerrain ? stopHoriz : endHoriz,
                det.hasStoppedAfterTerrain ? stopTime : endTime,
                p1.y - p0.y));
    }

    /// <summary>接地後の水平移動距離と時間の要約 1 行を返す。</summary>
    public string DiagRollSummary()
    {
        string F(double v) => double.IsNaN(v) ? "nan" : v.ToString("0.#####", System.Globalization.CultureInfo.InvariantCulture);
        double endHMean = diagRollTouchedRocks > 0 ? diagRollEndHorizSum / diagRollTouchedRocks : double.NaN;
        double endPMean = diagRollTouchedRocks > 0 ? diagRollEndPathSum / diagRollTouchedRocks : double.NaN;
        double endTMean = diagRollTouchedRocks > 0 ? diagRollEndTimeSum / diagRollTouchedRocks : double.NaN;
        double stopHMean = diagRollStoppedRocks > 0 ? diagRollStopHorizSum / diagRollStoppedRocks : double.NaN;
        double stopTMean = diagRollStoppedRocks > 0 ? diagRollStopTimeSum / diagRollStoppedRocks : double.NaN;
        return $"roll_travel total={diagRollTotalRocks} touched={diagRollTouchedRocks} stopped={diagRollStoppedRocks} " +
               $"end_horiz_mean_m={F(endHMean)} end_horiz_max_m={F(diagRollTouchedRocks > 0 ? diagRollEndHorizMax : double.NaN)} " +
               $"end_path_mean_m={F(endPMean)} end_path_max_m={F(diagRollTouchedRocks > 0 ? diagRollEndPathMax : double.NaN)} " +
               $"end_time_mean_s={F(endTMean)} end_time_max_s={F(diagRollTouchedRocks > 0 ? diagRollEndTimeMax : double.NaN)} " +
               $"stop_horiz_mean_m={F(stopHMean)} stop_horiz_max_m={F(diagRollStoppedRocks > 0 ? diagRollStopHorizMax : double.NaN)} " +
               $"stop_time_mean_s={F(stopTMean)} stop_time_max_s={F(diagRollStoppedRocks > 0 ? diagRollStopTimeMax : double.NaN)}";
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
    // 堆積による TerrainCollider 更新直後に履帯・リンクへ生じる微小な再接触振動で、
    // 静止タイマが 0 に戻って残りの粒が永久に保留されるのを防ぐための猶予時間と上限速度。
    private const float PostDepositGraceSeconds = 0.5f;
    private const float PostDepositRealMoveLinear = 0.35f;
    private const float PostDepositRealMoveAngular = 0.35f;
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
            if (settleCheckSwingAndTravelOnly)
            {
                // 車体の Rigidbody と、旋回軸（上部旋回体）からその根元までの ArticulationBody だけを集める。
                var rb = tracks.GetComponent<Rigidbody>();
                if (rb != null && !machineRigidbodies.Contains(rb)) machineRigidbodies.Add(rb);
                var lever = tracks.GetComponent<Tb20eLeverController>();
                var upper = lever != null && lever.swing != null ? lever.swing.targetArticulationBody : null;
                for (var t = upper != null ? upper.transform : null; t != null; t = t.parent)
                {
                    var ab = t.GetComponent<ArticulationBody>();
                    if (ab != null && !machineBodies.Contains(ab)) machineBodies.Add(ab);
                }
                continue;
            }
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
        consecutiveMovingSteps = moving ? consecutiveMovingSteps + 1 : 0;
        bool sustainedOrLargeMove = (maxLin > 0.12f || maxAng > 0.12f) || consecutiveMovingSteps >= 3;
        if (depositGraceRemainingSeconds > 0.0f)
        {
            depositGraceRemainingSeconds = Mathf.Max(0.0f, depositGraceRemainingSeconds - Time.fixedDeltaTime);
            // 堆積書き戻し直後の微小な接触更新揺らぎ（<= 0.35、排土板等のばね振動）では静止済みの状態を維持し、
            // 本格的な運転再開（> 0.35）でのみ静止タイマをリセットする。
            if (maxLin > PostDepositRealMoveLinear || maxAng > PostDepositRealMoveAngular)
                machineSettledSeconds = 0.0f;
        }
        else
        {
            machineSettledSeconds = sustainedOrLargeMove ? 0.0f : machineSettledSeconds + Time.fixedDeltaTime;
        }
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
        // 地表から depositBodyClearance（粒が機体上部に乗っている時は粒位置まで）を調べる。
        float topY = Mathf.Max(groundY + depositBodyClearance, point.y + particleVisualRadius);
        var center = new Vector3(point.x, 0.5f * (groundY + topY), point.z);
        var halfExtents = new Vector3(halfWidth, 0.5f * (topY - groundY), halfWidth);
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
        public int particleCount;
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
            for (var j = 0; j < particleCount; j++)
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

    private void DisposeParticleJobArrays()
    {
        if (job_started)
        {
            job_handle.Complete();
            job_started = false;
        }
        if (job_positions.IsCreated) job_positions.Dispose();
        if (job_stickForces.IsCreated) job_stickForces.Dispose();
        if (job_repulseForces.IsCreated) job_repulseForces.Dispose();
        jobCapacity = 0;
    }

    /// <summary>
    /// 全粒で共有する実行時 PhysicMaterial を返す（未作成なら生成）。
    /// bounciness=0 と Minimum 合成で着地時の跳ね上がりを消し、Average 合成にすることで
    /// Terrain（0.6）上では実効 0.80/0.75 の摩擦を得つつ、バケット（0.6）内で極端に張り付くのを避ける。
    /// </summary>
    private PhysicMaterial GetOrCreateRockMaterial()
    {
        if (runtimeRockMaterial == null)
        {
            runtimeRockMaterial = new PhysicMaterial("SoilParticleRuntime")
            {
                staticFriction = Mathf.Max(0.0f, rockStaticFriction),
                dynamicFriction = Mathf.Max(0.0f, rockDynamicFriction),
                bounciness = 0.0f,
                frictionCombine = PhysicMaterialCombine.Average,
                bounceCombine = PhysicMaterialCombine.Minimum
            };
        }
        return runtimeRockMaterial;
    }

    /// <summary>
    /// 実行時に履帯専用 TerrainCollider の有効・無効を切り替える（試験での A/B 比較用）。
    /// Start() の前後に呼ばれても順序に依存しないよう、必要に応じて生成または破棄を行う。
    /// </summary>
    public void SetSeparateTrackTerrain(bool value)
    {
        separateTrackTerrain = value;
        if (!value)
            TeardownTrackTerrain();
        else if (originalHeights != null && trackTerrainObject == null)
            SetupTrackTerrain();
    }

    /// <summary>
    /// 履帯区画だけを当てる非描画 TerrainCollider を生成し、衝突関係を分離する。
    /// 描画コンポーネント（Terrain）は付けないため描画・LOD・影のコストは増えない。
    /// </summary>
    private void SetupTrackTerrain()
    {
        if (!separateTrackTerrain || tiler != null || trackTerrainObject != null)
            return;
        if (crawlerColliders.Count == 0)
            return;

        var visualTerrain = GetComponent<Terrain>();
        visualTerrainCollider = GetComponent<TerrainCollider>();
        if (visualTerrain == null || visualTerrain.terrainData == null || visualTerrainCollider == null)
            return;

        trackTerrainData = Instantiate(visualTerrain.terrainData);
        trackTerrainData.name = visualTerrain.terrainData.name + " (track)";

        trackTerrainObject = new GameObject(gameObject.name + TrackColliderSuffix);
        trackTerrainObject.layer = gameObject.layer;
        trackTerrainObject.transform.SetPositionAndRotation(transform.position, transform.rotation);
        trackTerrainObject.transform.localScale = transform.localScale;
        DontDestroyOnLoad(trackTerrainObject);

        trackTerrainCollider = trackTerrainObject.AddComponent<TerrainCollider>();
        trackTerrainCollider.terrainData = trackTerrainData;
        trackTerrainCollider.sharedMaterial = visualTerrainCollider.sharedMaterial;
        // TerrainCollider の enableTreeColliders は Unity 2022.3 で非公開のため、複製側の木インスタンスを空にする。
        trackTerrainData.treeInstances = new TreeInstance[0];

        ignoredByTrackTerrain.Clear();
        hasPendingTrackDirty = false;
        lastVisualTerrainWriteTime = double.NegativeInfinity;

        // 1. 履帯区画は見た目の地形を無視し、履帯専用地形だけに当てる。
        foreach (var seg in crawlerColliders)
        {
            if (seg == null) continue;
            Physics.IgnoreCollision(seg, visualTerrainCollider, true);
            Physics.IgnoreCollision(seg, trackTerrainCollider, false);
        }

        // 2. 履帯以外の機体 Collider（車体・旋回体・アーム・バケット・Tip・ブレード）は履帯専用地形を無視する。
        var trackSet = new HashSet<Collider>(crawlerColliders);
        foreach (var tracks in cachedCrawlerTracks)
        {
            if (tracks == null) continue;
            var root = tracks.transform.root;
            foreach (var col in root.GetComponentsInChildren<Collider>(true))
            {
                if (col == null || trackSet.Contains(col)) continue;
                Physics.IgnoreCollision(col, trackTerrainCollider, true);
                ignoredByTrackTerrain.Add(col);
            }
        }

        // 3. 既に登録済みのバケット・土の粒も履帯専用地形を無視する。
        foreach (var bucket in buckets)
            IgnoreTrackTerrainForHierarchy(bucket);
        foreach (var rock in rocks)
            IgnoreTrackTerrainForHierarchy(rock);
    }

    /// <summary>履帯専用 TerrainCollider を破棄し、履帯区画と見た目の地形の衝突を元に戻す。</summary>
    private void TeardownTrackTerrain()
    {
        if (visualTerrainCollider != null)
        {
            foreach (var seg in crawlerColliders)
                if (seg != null) Physics.IgnoreCollision(seg, visualTerrainCollider, false);
        }
        if (trackTerrainCollider != null)
        {
            foreach (var col in ignoredByTrackTerrain)
                if (col != null) Physics.IgnoreCollision(col, trackTerrainCollider, false);
        }
        ignoredByTrackTerrain.Clear();
        hasPendingTrackDirty = false;
        if (trackTerrainObject != null)
        {
            Destroy(trackTerrainObject);
            trackTerrainObject = null;
        }
        trackTerrainCollider = null;
        if (trackTerrainData != null)
        {
            Destroy(trackTerrainData);
            trackTerrainData = null;
        }
    }

    /// <summary>指定オブジェクト配下の全 Collider を履帯専用地形との衝突対象から除外する。</summary>
    private void IgnoreTrackTerrainForHierarchy(GameObject obj)
    {
        if (trackTerrainCollider == null || obj == null)
            return;
        var trackSet = new HashSet<Collider>(crawlerColliders);
        foreach (var col in obj.GetComponentsInChildren<Collider>(true))
        {
            if (col == null || trackSet.Contains(col)) continue;
            if (ignoredByTrackTerrain.Add(col))
                Physics.IgnoreCollision(col, trackTerrainCollider, true);
        }
    }

    /// <summary>見た目の地形で書き換えた heightmap 矩形を、履帯用地形への未反映範囲として記録する。</summary>
    private void MarkTrackTerrainDirty(RectInt rect)
    {
        lastVisualTerrainWriteTime = Time.timeAsDouble;
        if (trackTerrainCollider == null || rect.width <= 0 || rect.height <= 0)
            return;
        int x0 = rect.x;
        int y0 = rect.y;
        int x1 = rect.x + rect.width;
        int y1 = rect.y + rect.height;
        if (!hasPendingTrackDirty)
        {
            trackDirtyMinX = x0;
            trackDirtyMinY = y0;
            trackDirtyMaxX = x1;
            trackDirtyMaxY = y1;
            hasPendingTrackDirty = true;
        }
        else
        {
            if (x0 < trackDirtyMinX) trackDirtyMinX = x0;
            if (y0 < trackDirtyMinY) trackDirtyMinY = y0;
            if (x1 > trackDirtyMaxX) trackDirtyMaxX = x1;
            if (y1 > trackDirtyMaxY) trackDirtyMaxY = y1;
        }
    }

    /// <summary>いずれかの TB20e に走行指令が入っているか。</summary>
    private bool IsAnyTrackCommandActive()
    {
        for (int i = 0; i < cachedCrawlerTracks.Count; i++)
        {
            var tracks = cachedCrawlerTracks[i];
            if (tracks != null && tracks.HasTravelCommand)
                return true;
        }
        return false;
    }

    /// <summary>
    /// 停止から走行指令が入った瞬間に、未反映の地形変化を履帯用地形へ 1 回写す。
    /// 動き始める前に段差を合わせ、走行中の接触作り直しを避けるため。
    /// </summary>
    private void HandleTravelStarted(Tb20eCrawlerTracks tracks)
    {
        SyncTrackTerrainIfDue(true);
    }

    /// <summary>
    /// 見た目の地形の未反映範囲を履帯用地形へ写す。
    /// forceFromTravelStart が false の時は、旋回・走行しておらず、かつ見た目の地形への書き込みが
    /// trackTerrainSyncQuietSeconds 以上止まっている時だけ写す。高さ差が 0 の時は SetHeights を呼ばない。
    /// </summary>
    private void SyncTrackTerrainIfDue(bool forceFromTravelStart)
    {
        if (trackTerrainCollider == null || trackTerrainData == null || !hasPendingTrackDirty)
            return;

        if (!forceFromTravelStart)
        {
            // 走行していない間は履帯下の地形が変わらない（excludeDepositUnderBodies）ので、
            // 既定では走行指令が入った瞬間だけ写し、掘削〜旋回〜保持中の接触作り直しを 0 回にする。
            if (syncTrackTerrainOnlyOnTravelStart)
                return;
            if (IsAnyTrackCommandActive() || !IsMachineSettled())
                return;
            if (Time.timeAsDouble - lastVisualTerrainWriteTime < trackTerrainSyncQuietSeconds)
                return;
        }

        var visualTerrain = GetComponent<Terrain>();
        if (visualTerrain == null || visualTerrain.terrainData == null)
            return;
        var visualData = visualTerrain.terrainData;

        // GPU からの読み戻しがまだ CPU/Physics 側へ同期されていない場合は先に同期して最新高さを取る。
        if (terrainHeightmapDirty)
        {
            visualData.SyncHeightmap();
            terrainHeightmapDirty = false;
        }

        int res = visualData.heightmapResolution;
        RectInt r = ClampRectToBounds(
            new RectInt(trackDirtyMinX, trackDirtyMinY, trackDirtyMaxX - trackDirtyMinX, trackDirtyMaxY - trackDirtyMinY),
            res, res);
        hasPendingTrackDirty = false;
        if (r.width <= 0 || r.height <= 0)
            return;

        float[,] src = visualData.GetHeights(r.x, r.y, r.width, r.height);
        float[,] dst = trackTerrainData.GetHeights(r.x, r.y, r.width, r.height);
        bool changed = false;
        for (int y = 0; y < r.height && !changed; y++)
            for (int x = 0; x < r.width; x++)
                if (src[y, x] != dst[y, x]) { changed = true; break; }

        if (!changed)
        {
            diagTrackTerrainSyncSkippedNoDiff++;
            return;
        }

        trackTerrainData.SetHeights(r.x, r.y, src);
        diagTrackTerrainSyncCount++;
        if (forceFromTravelStart) diagTrackTerrainTravelSyncCount++;
        diagTrackTerrainSyncCells += r.width * r.height;
        if (diagRecordModify)
        {
            float cx = transform.position.x + (r.x + 0.5f * r.width) / (res - 1) * visualData.size.x;
            float cz = transform.position.z + (r.y + 0.5f * r.height) / (res - 1) * visualData.size.z;
            DiagLogModify(forceFromTravelStart ? "track_sync_travel" : "track_sync", new Vector3(cx, 0f, cz));
        }
    }

    /// <summary>履帯専用地形の動作状態と同期統計を 1 行の要約文字列で返す。</summary>
    public string DiagTrackTerrainSummary()
    {
        return $"track_terrain enabled={separateTrackTerrain} active={TrackTerrainActive} travel_only={syncTrackTerrainOnlyOnTravelStart} " +
               $"syncs={diagTrackTerrainSyncCount} travel_syncs={diagTrackTerrainTravelSyncCount} " +
               $"skipped_no_diff={diagTrackTerrainSyncSkippedNoDiff} cells={diagTrackTerrainSyncCells} " +
               $"pending={(hasPendingTrackDirty ? 1 : 0)} quiet_s={trackTerrainSyncQuietSeconds.ToString("0.###", System.Globalization.CultureInfo.InvariantCulture)}";
    }

    private void OnDestroy()
    {
        TeardownTrackTerrain();
        DisposeParticleJobArrays();
        if (runtimeRockMaterial != null)
        {
            Destroy(runtimeRockMaterial);
            runtimeRockMaterial = null;
        }
        TeardownDugTerrainPaint();
    }

    void UpdateStickForce()
    {
        if (job_started)
        {
            job_handle.Complete();
            job_started = false;
            if (rocks.Count == job.particleCount)
            {
                for (var i = 0; i < rocks.Count; i++)
                {
                    var rock1 = rocks[i];
                    if (rock1 == null) continue;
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
        }

        // 粒が 1 個以下なら粒子間力は発生しないため Job 予約を省く。
        if (rocks.Count <= 1)
            return;

        if (rocks.Count > jobCapacity)
        {
            if (job_positions.IsCreated) job_positions.Dispose();
            if (job_stickForces.IsCreated) job_stickForces.Dispose();
            if (job_repulseForces.IsCreated) job_repulseForces.Dispose();
            jobCapacity = Mathf.Max(rocks.Count, 32);
            job_positions = new NativeArray<float3>(jobCapacity, Allocator.Persistent);
            job_stickForces = new NativeArray<float3>(jobCapacity, Allocator.Persistent);
            job_repulseForces = new NativeArray<float3>(jobCapacity, Allocator.Persistent);
        }

        for (var i = 0; i < rocks.Count; i++)
        {
            var rock1 = rocks[i];
            job_positions[i] = rock1 != null ? (float3)rock1.transform.position : float3.zero;
        }

        job = new ParticleForceJob();
        job.particleCount = rocks.Count;
        job.particleStickDistance = (float)SoilParticleSettings.instance.partileStickDistance;
        job.particleRepulseDistance = (float)SoilParticleSettings.instance.partileRepulseDistance;
        job.positions = job_positions;
        job.stickForces = job_stickForces;
        job.repulseForces = job_repulseForces;

        job_handle = job.Schedule(rocks.Count, 8);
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
        {
            // 体積の診断（DiagTerrainVolumeChange）の基準にする、Play 開始時の GPU 側の高さの合計
            var prevRT0 = RenderTexture.active;
            RenderTexture.active = heightmapRT0;
            var tex0 = new Texture2D(xRes, yRes, TextureFormat.RFloat, false, true);
            tex0.ReadPixels(new Rect(0, 0, xRes, yRes), 0, 0);
            RenderTexture.active = prevRT0;
            diagGpuSum0 = 0.0;
            foreach (float v in tex0.GetRawTextureData<float>()) diagGpuSum0 += v;
            Destroy(tex0);
        }

        float dx = (float)texelSize.x;
        float dy = (float)texelSize.y;
        float dxdy = Mathf.Sqrt(dx * dx + dy * dy);

        cs.SetFloat("dt", Time.fixedDeltaTime);
        cs.SetFloat("InvDiagMag", 1.0f / dxdy);
        cs.SetVector("dxdy", new Vector4(dx, dy, 1.0f / dx, 1.0f / dy));
        cs.SetVector("terrainDim", new Vector4(terrainScale.x, terrainScale.y, terrainScale.z));
        cs.SetVector("texDim", new Vector4((float)xRes, (float)yRes, 0.0f, 0.0f));
        cs.SetTexture(thermalKernelIdx, "Sediment", sedimentRT);

        SetupTrackTerrain();
        SetupDugTerrainPaint();
        timeElapsed = 0.0f;
    }

    void OnApplicationQuit()
    {
        DisposeParticleJobArrays();
        DumpDiagContacts(System.IO.Path.Combine(System.IO.Path.GetTempPath(), "tb20e_unity_bridge", "soil_contacts.csv"));
        if (heightmapRT0 != null) heightmapRT0.Release();
        if (heightmapRT1 != null) heightmapRT1.Release();
        if (sedimentRT != null) sedimentRT.Release();
        gameObject.GetComponent<Terrain>().terrainData.SetHeights(0, 0, originalHeights);
    }

    /// <summary>
    /// 地形全体の体積が Play 開始時（originalHeights）からどれだけ変わったか [m³]（診断用）。
    /// 物理が見ている TerrainData の高さの差 × セル面積で数える。gpuVolumeM3 には、掘削・熱侵食が書く GPU 側
    /// （heightmapRT0）を同じ方法で数えた値を返す（TerrainData へは 5×5 の読み戻しと機体周りの 1 s 同期しか
    /// 届かないので、熱侵食が遠くへ動かした分はここにだけ現れる）。
    /// </summary>
    public double DiagTerrainVolumeChange(out double gpuVolumeM3)
    {
        var terrainData = GetComponent<Terrain>().terrainData;
        int res = terrainData.heightmapResolution;
        double cellArea = (double)terrainData.size.x / (res - 1) * terrainData.size.z / (res - 1);
        terrainData.SyncHeightmap();
        var now = terrainData.GetHeights(0, 0, res, res);
        double sum = 0.0;
        for (int y = 0; y < res; y++)
            for (int x = 0; x < res; x++)
                sum += now[y, x] - originalHeights[y, x];

        // GPU 側: RFloat を読み、Start 時点の合計との差を取る。heightmapTexture の値は正規化した高さの半分
        // （0〜0.5 が 0〜size.y）なので 2 倍して高さに直す。
        var prevRT = RenderTexture.active;
        RenderTexture.active = heightmapRT0;
        var tex = new Texture2D(xRes, yRes, TextureFormat.RFloat, false, true);
        tex.ReadPixels(new Rect(0, 0, xRes, yRes), 0, 0);
        RenderTexture.active = prevRT;
        double gpuSum = 0.0;
        foreach (float v in tex.GetRawTextureData<float>()) gpuSum += v;
        Destroy(tex);
        gpuVolumeM3 = (gpuSum - diagGpuSum0) * 2.0 * terrainData.size.y * cellArea;
        return sum * terrainData.size.y * cellArea;
    }
    private double diagGpuSum0;

    /// <summary>
    /// 診断用。点 p で ModifyTerrain(−v) と ModifyTerrain(+v) を 1 回ずつ行い、周り 7×7 セルの TerrainData の高さ [m] が
    /// どう変わったかを返す（掘る側と戻す側の非対称・下限の切り捨てを見る）。最後に元の高さへ戻す。
    /// </summary>
    /// <summary>
    /// 掘削・堆積箇所を暗い土で塗るための TerrainLayer と alphamap キャッシュを初期化する。
    /// SetupTrackTerrain() の後に呼ぶことで、非描画の履帯専用地形には余分な層を複製しない。
    /// TerrainTiler 使用時はタイル単位の alphamap 管理と干渉するため無効にする。
    /// </summary>
    private void SetupDugTerrainPaint()
    {
        dugSoilLayerIndex = -1;
        cachedAlphamaps = null;
        hasPendingAlphamapDirty = false;
        visualTerrainDataForPaint = null;

        if (!paintModifiedTerrain || tiler != null)
            return;

        var terrain = GetComponent<Terrain>();
        if (terrain == null || terrain.terrainData == null)
            return;

        var terrainData = terrain.terrainData;
        var currentLayers = terrainData.terrainLayers ?? new TerrainLayer[0];

        // 1. 使用する TerrainLayer を確定する（既存レイヤーに同じものがあれば再利用する）。
        TerrainLayer targetLayer = dugSoilLayer;
        if (targetLayer == null)
        {
            targetLayer = BuildRuntimeDugSoilLayer(currentLayers);
            if (targetLayer == null)
            {
                Debug.LogWarning("[SoilParticleSettings] 暗い土の TerrainLayer を作成できなかったため地形の色変更を無効化します");
                return;
            }
        }

        int existingIndex = -1;
        for (int i = 0; i < currentLayers.Length; i++)
        {
            if (currentLayers[i] == targetLayer)
            {
                existingIndex = i;
                break;
            }
        }

        if (existingIndex >= 0)
        {
            dugSoilLayerIndex = existingIndex;
        }
        else
        {
            var newLayers = new TerrainLayer[currentLayers.Length + 1];
            Array.Copy(currentLayers, newLayers, currentLayers.Length);
            newLayers[currentLayers.Length] = targetLayer;
            terrainData.terrainLayers = newLayers;
            dugSoilLayerIndex = currentLayers.Length;
        }

        // 2. alphamap を起動時に 1 回だけキャッシュし、毎ステップの GetAlphamaps を避ける。
        alphamapWidth = terrainData.alphamapWidth;
        alphamapHeight = terrainData.alphamapHeight;
        alphamapLayerCount = terrainData.alphamapLayers;
        if (alphamapWidth <= 0 || alphamapHeight <= 0 || dugSoilLayerIndex < 0 || dugSoilLayerIndex >= alphamapLayerCount)
        {
            Debug.LogWarning($"[SoilParticleSettings] alphamap 構成が不正なため色変更を無効化します (w={alphamapWidth}, h={alphamapHeight}, layers={alphamapLayerCount}, idx={dugSoilLayerIndex})");
            dugSoilLayerIndex = -1;
            return;
        }

        cachedAlphamaps = terrainData.GetAlphamaps(0, 0, alphamapWidth, alphamapHeight);
        visualTerrainDataForPaint = terrainData;
        Debug.Log($"[SoilParticleSettings] 掘削・堆積テクスチャ変更を有効化: layer[{dugSoilLayerIndex}]={targetLayer.name}, alphamap={alphamapWidth}x{alphamapHeight}x{alphamapLayerCount}, tile={targetLayer.tileSize}");
    }

    /// <summary>
    /// 既存テクスチャを GPU 経由で縮小読み戻しし、sRGB 乗算で暗い土の実行時 TerrainLayer を生成する。
    /// プロジェクト内テクスチャは isReadable=0 のままなので、.meta を変更せずに扱うため RenderTexture 経由で読む。
    /// </summary>
    private TerrainLayer BuildRuntimeDugSoilLayer(TerrainLayer[] existingLayers)
    {
        Texture2D source = dugSoilBaseTexture;
        if (source == null && existingLayers != null)
        {
            for (int i = existingLayers.Length - 1; i >= 0; i--)
            {
                if (existingLayers[i] != null && existingLayers[i].diffuseTexture != null)
                {
                    source = existingLayers[i].diffuseTexture;
                    break;
                }
            }
        }
        if (source == null)
            source = Texture2D.whiteTexture;

        int size = DugSoilRuntimeTextureSize;
        var rt = new RenderTexture(size, size, 0, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB);
        RenderTexture prevRT = RenderTexture.active;
        Texture2D tex = null;
        try
        {
            Graphics.Blit(source, rt);
            RenderTexture.active = rt;
            // Built-in RP の Nature/Terrain/Standard は、diffuseTexture にアルファチャンネルがあると
            // TerrainLayer.smoothness を無視して diffuse.a をそのまま Smoothness に使う（以前は RGBA32 で a=255 のため
            // Smoothness=1.0 の強い光沢になっていた）。元の地面層（GrassRockyAlbedo / GrassHillAlbedo）と同様に
            // アルファなしの RGB24 を使うことで、TerrainLayer.smoothness=0 のマットな質感にする。
            tex = new Texture2D(size, size, TextureFormat.RGB24, true, false);
            tex.ReadPixels(new Rect(0, 0, size, size), 0, 0);

            // プロジェクトは Gamma 色空間（m_ActiveColorSpace=0）のため、そのままの sRGB 乗算で狙った暗さになる。
            var pixels = tex.GetPixels32();
            byte tr = (byte)Mathf.Clamp(Mathf.RoundToInt(dugSoilTint.r * 255f), 0, 255);
            byte tg = (byte)Mathf.Clamp(Mathf.RoundToInt(dugSoilTint.g * 255f), 0, 255);
            byte tb = (byte)Mathf.Clamp(Mathf.RoundToInt(dugSoilTint.b * 255f), 0, 255);
            for (int i = 0; i < pixels.Length; i++)
            {
                var p = pixels[i];
                pixels[i] = new Color32(
                    (byte)((p.r * tr) / 255),
                    (byte)((p.g * tg) / 255),
                    (byte)((p.b * tb) / 255),
                    0);
            }
            tex.SetPixels32(pixels);
            tex.wrapMode = TextureWrapMode.Repeat;
            tex.filterMode = FilterMode.Bilinear;
            tex.Apply(true, true);
        }
        finally
        {
            RenderTexture.active = prevRT;
            rt.Release();
            Destroy(rt);
        }

        if (runtimeDugTexture != null) Destroy(runtimeDugTexture);
        if (runtimeDugLayer != null) Destroy(runtimeDugLayer);
        runtimeDugTexture = tex;
        runtimeDugTexture.name = "DugSoilTex (runtime)";

        runtimeDugLayer = new TerrainLayer
        {
            name = "DugSoil (runtime)",
            diffuseTexture = runtimeDugTexture,
            tileSize = new Vector2(Mathf.Max(0.1f, dugSoilTileSize.x), Mathf.Max(0.1f, dugSoilTileSize.y)),
            specular = Color.black,
            metallic = 0f,
            smoothness = 0f
        };
        return runtimeDugLayer;
    }

    /// <summary>
    /// ModifyTerrain で書き換えたワールド座標の周囲を alphamap キャッシュ上で暗い土へ塗り、dirty 範囲だけ記録する。
    /// 実際の SetAlphamaps 呼び出しは物理更新 1 回あたり最大 1 回にまとめるため、ここでは GPU 転送を行わない。
    /// </summary>
    private void MarkDugTerrainAlphamap(Vector3 worldPoint)
    {
        if (!paintModifiedTerrain || suppressTerrainPaint || dugSoilLayerIndex < 0 || cachedAlphamaps == null || visualTerrainDataForPaint == null)
            return;
        if (dugSoilMaxWeight <= 0f)
            return;

        Vector3 size = visualTerrainDataForPaint.size;
        if (size.x <= 0f || size.z <= 0f)
            return;

        Vector3 rel = worldPoint - transform.position;
        float fx = Mathf.Clamp(rel.x / size.x * (alphamapWidth - 1), 0f, alphamapWidth - 1);
        float fy = Mathf.Clamp(rel.z / size.z * (alphamapHeight - 1), 0f, alphamapHeight - 1);

        float coreR = Mathf.Max(0f, dugSoilBrushRadiusCells);
        float fadeW = Mathf.Max(0f, dugSoilFadeCells);
        float totalR = coreR + fadeW;
        if (totalR <= 0f)
            return;

        int xMin = Mathf.Max(0, Mathf.FloorToInt(fx - totalR));
        int xMax = Mathf.Min(alphamapWidth - 1, Mathf.CeilToInt(fx + totalR));
        int yMin = Mathf.Max(0, Mathf.FloorToInt(fy - totalR));
        int yMax = Mathf.Min(alphamapHeight - 1, Mathf.CeilToInt(fy + totalR));

        diagAlphamapCellsMarked++;

        // Unity の alphamap 配列の添字順は [y(z), x, layer]。
        for (int y = yMin; y <= yMax; y++)
        {
            float dy = y - fy;
            for (int x = xMin; x <= xMax; x++)
            {
                float dx = x - fx;
                float dist = Mathf.Sqrt(dx * dx + dy * dy);
                if (dist > totalR)
                    continue;

                float weight;
                if (dist <= coreR || fadeW <= 1e-5f)
                {
                    weight = dugSoilMaxWeight;
                }
                else
                {
                    float t = Mathf.Clamp01((dist - coreR) / fadeW);
                    float smooth = t * t * (3f - 2f * t);
                    weight = dugSoilMaxWeight * (1f - smooth);
                }

                float cur = cachedAlphamaps[y, x, dugSoilLayerIndex];
                if (weight <= cur + 0.001f)
                    continue;

                // 他層の重み比率を保ったまま合計が 1 になるよう正規化する。
                float otherSum = 1f - cur;
                if (otherSum > 1e-5f)
                {
                    float scale = (1f - weight) / otherSum;
                    for (int l = 0; l < alphamapLayerCount; l++)
                    {
                        if (l == dugSoilLayerIndex) continue;
                        cachedAlphamaps[y, x, l] *= scale;
                    }
                }
                else
                {
                    for (int l = 0; l < alphamapLayerCount; l++)
                    {
                        if (l == dugSoilLayerIndex) continue;
                        cachedAlphamaps[y, x, l] = 0f;
                    }
                    if (weight < 1f && alphamapLayerCount > 1)
                    {
                        int fallback = dugSoilLayerIndex == 0 ? 1 : 0;
                        cachedAlphamaps[y, x, fallback] = 1f - weight;
                    }
                }
                cachedAlphamaps[y, x, dugSoilLayerIndex] = weight;
                diagAlphamapPixelsChanged++;

                if (!hasPendingAlphamapDirty)
                {
                    alphaDirtyMinX = alphaDirtyMaxX = x;
                    alphaDirtyMinY = alphaDirtyMaxY = y;
                    hasPendingAlphamapDirty = true;
                }
                else
                {
                    if (x < alphaDirtyMinX) alphaDirtyMinX = x;
                    if (x > alphaDirtyMaxX) alphaDirtyMaxX = x;
                    if (y < alphaDirtyMinY) alphaDirtyMinY = y;
                    if (y > alphaDirtyMaxY) alphaDirtyMaxY = y;
                }
            }
        }
    }

    /// <summary>貯めていた alphamap の dirty 矩形を 1 回の SetAlphamaps で反映する。</summary>
    private void FlushDugTerrainAlphamaps()
    {
        if (!paintModifiedTerrain || !hasPendingAlphamapDirty || cachedAlphamaps == null || visualTerrainDataForPaint == null)
            return;

        var sw = System.Diagnostics.Stopwatch.StartNew();
        int x0 = alphaDirtyMinX;
        int y0 = alphaDirtyMinY;
        int w = alphaDirtyMaxX - alphaDirtyMinX + 1;
        int h = alphaDirtyMaxY - alphaDirtyMinY + 1;

        var patch = new float[h, w, alphamapLayerCount];
        for (int y = 0; y < h; y++)
            for (int x = 0; x < w; x++)
                for (int l = 0; l < alphamapLayerCount; l++)
                    patch[y, x, l] = cachedAlphamaps[y0 + y, x0 + x, l];

        visualTerrainDataForPaint.SetAlphamaps(x0, y0, patch);
        hasPendingAlphamapDirty = false;
        sw.Stop();

        diagAlphamapFlushCount++;
        diagAlphamapDirtyRectCellsTotal += w * h;
        double ms = sw.Elapsed.TotalMilliseconds;
        if (ms > diagAlphamapFlushMsMax) diagAlphamapFlushMsMax = ms;
    }

    /// <summary>実行時に生成した暗い土の TerrainLayer と Texture2D を破棄する。</summary>
    private void TeardownDugTerrainPaint()
    {
        cachedAlphamaps = null;
        hasPendingAlphamapDirty = false;
        dugSoilLayerIndex = -1;
        visualTerrainDataForPaint = null;
        if (runtimeDugLayer != null)
        {
            Destroy(runtimeDugLayer);
            runtimeDugLayer = null;
        }
        if (runtimeDugTexture != null)
        {
            Destroy(runtimeDugTexture);
            runtimeDugTexture = null;
        }
    }

    /// <summary>診断用。掘削・堆積テクスチャ変更の状態と SetAlphamaps 統計を 1 行で返す。</summary>
    public string DiagDugPaintSummary()
    {
        return $"dug_paint enabled={paintModifiedTerrain} active={dugSoilLayerIndex >= 0} layer_idx={dugSoilLayerIndex} " +
               $"flushes={diagAlphamapFlushCount} marks={diagAlphamapCellsMarked} pixels={diagAlphamapPixelsChanged} " +
               $"rect_cells={diagAlphamapDirtyRectCellsTotal} max_ms={diagAlphamapFlushMsMax.ToString("0.###", System.Globalization.CultureInfo.InvariantCulture)}";
    }

    public string DiagProbeUnitResponse(Vector3 p, float v)
    {
        var terrainData = GetComponent<Terrain>().terrainData;
        Vector3 rel = p - transform.position;
        int cx = Mathf.Clamp(Mathf.RoundToInt(rel.x / terrainData.size.x * (xRes - 1)), 3, xRes - 4);
        int cy = Mathf.Clamp(Mathf.RoundToInt(rel.z / terrainData.size.z * (yRes - 1)), 3, yRes - 4);
        float sy = terrainData.size.y;
        double cellArea = (double)terrainData.size.x / (xRes - 1) * terrainData.size.z / (yRes - 1);
        float[,] h0 = terrainData.GetHeights(cx - 3, cy - 3, 7, 7);
        // TerrainData の高さは 16 ビット（size.y が 100 m なら 1 段 0.003 m）で、粒 1 個の高さ変化（約 0.017 m）の約 5 段分しかなく、
        // 丸めで体積が数 % ずれて見える。換算そのものを確かめるため、浮動小数（RFloat）の GPU 側も同じ範囲で測る。
        double gpu0 = ReadGpuRegionSum(cx - 3, cy - 3, 7, 7);
        // CopyActiveRenderTextureToHeightmap（SyncControl.None）だけでは CPU 側の高さが更新されないので、SyncHeightmap で反映してから読む
        bool prevSuppress = suppressTerrainPaint;
        suppressTerrainPaint = true;
        double gpu1;
        float[,] h1;
        try
        {
            ModifyTerrain(p, -v);
            gpu1 = ReadGpuRegionSum(cx - 3, cy - 3, 7, 7);
            terrainData.SyncHeightmap();
            h1 = terrainData.GetHeights(cx - 3, cy - 3, 7, 7);
            ModifyTerrain(p, v);
            terrainData.SyncHeightmap();
        }
        finally
        {
            suppressTerrainPaint = prevSuppress;
        }
        float[,] h2 = terrainData.GetHeights(cx - 3, cy - 3, 7, 7);
        double dvDig = 0, dvBack = 0;
        float centerDig = (h1[3, 3] - h0[3, 3]) * sy, centerBack = (h2[3, 3] - h1[3, 3]) * sy;
        float maxDig = 0, maxBack = 0;
        for (int y = 0; y < 7; y++)
            for (int x = 0; x < 7; x++)
            {
                dvDig += (h1[y, x] - h0[y, x]) * sy * cellArea;
                dvBack += (h2[y, x] - h1[y, x]) * sy * cellArea;
                maxDig = Mathf.Min(maxDig, (h1[y, x] - h0[y, x]) * sy);
                maxBack = Mathf.Max(maxBack, (h2[y, x] - h1[y, x]) * sy);
            }
        string F(double d) => d.ToString("0.#####", System.Globalization.CultureInfo.InvariantCulture);
        return $"probe v_m3={F(v)} base_height_m={F(h0[3, 3] * sy)} dig_dv_m3={F(dvDig)} return_dv_m3={F(dvBack)} dig_center_dh_m={F(centerDig)} return_center_dh_m={F(centerBack)} dig_min_dh_m={F(maxDig)} return_max_dh_m={F(maxBack)} " +
               $"back_to_original_max_abs_m={F(MaxAbsDiff(h0, h2) * sy)} unit_scale_dv_per_v={F(-dvDig / v)} " +
               $"gpu_dig_dv_m3={F((gpu1 - gpu0) * 2.0 * sy * cellArea)} gpu_unit_scale_dv_per_v={F(-(gpu1 - gpu0) * 2.0 * sy * cellArea / v)}";
    }
    /// <summary>診断用。GPU 側の高さ（RFloat、heightmapTexture の値）の矩形内の合計。</summary>
    private double ReadGpuRegionSum(int x, int y, int w, int h)
    {
        RenderTexture prev = RenderTexture.active;
        RenderTexture.active = heightmapRT0;
        var tex = new Texture2D(w, h, TextureFormat.RFloat, false, true);
        tex.ReadPixels(new Rect(x, y, w, h), 0, 0);
        RenderTexture.active = prev;
        double sum = 0.0;
        foreach (float v in tex.GetRawTextureData<float>()) sum += v;
        Destroy(tex);
        return sum;
    }
    private static float MaxAbsDiff(float[,] a, float[,] b)
    {
        float m = 0;
        for (int y = 0; y < a.GetLength(0); y++)
            for (int x = 0; x < a.GetLength(1); x++)
                m = Mathf.Max(m, Mathf.Abs(a[y, x] - b[y, x]));
        return m;
    }

    /// <summary>診断用。Play 開始時の高さと今の高さの範囲 [m]（下限・上限の切り捨てが起きる場所にあるかを見る）。</summary>
    public string DiagHeightStats()
    {
        var terrainData = GetComponent<Terrain>().terrainData;
        int res = terrainData.heightmapResolution;
        var now = terrainData.GetHeights(0, 0, res, res);
        float sy = terrainData.size.y;
        float o0 = float.MaxValue, o1 = float.MinValue, n0 = float.MaxValue, n1 = float.MinValue, d0 = 0, d1 = 0;
        for (int y = 0; y < res; y++)
            for (int x = 0; x < res; x++)
            {
                o0 = Mathf.Min(o0, originalHeights[y, x]); o1 = Mathf.Max(o1, originalHeights[y, x]);
                n0 = Mathf.Min(n0, now[y, x]); n1 = Mathf.Max(n1, now[y, x]);
                d0 = Mathf.Min(d0, now[y, x] - originalHeights[y, x]); d1 = Mathf.Max(d1, now[y, x] - originalHeights[y, x]);
            }
        string F(float d) => (d * sy).ToString("0.#####", System.Globalization.CultureInfo.InvariantCulture);
        return $"height_stats original_min_m={F(o0)} original_max_m={F(o1)} now_min_m={F(n0)} now_max_m={F(n1)} dh_min_m={F(d0)} dh_max_m={F(d1)}";
    }

    /// <summary>粒のまま残っている体積 [m³]（地形上・バケット内の粒と、機体が動いていて保留中の粒）。</summary>
    public float DiagParticleHeldVolume()
    {
        int n = 0;
        foreach (var r in rocks) if (r != null) n++;
        float v = n * particle_volume;
        foreach (var d in pendingDeposits) v += d.volume;
        return v;
    }

    /// <summary>削ったがまだ粒にしていない端数 [m³]（力に応じた掘削で、粒 1 個分に満たない分）。</summary>
    public float DiagPendingParticleVolume() => pendingParticleVolume;

    /// <summary>診断用。残っている粒（保留中を含む）をすべて今ここで地形へ戻す。試験の最後に収支を確かめるために使う。</summary>
    public void DiagDepositAllNow()
    {
        foreach (var d in pendingDeposits.ToArray())
        {
            if (excludeDepositUnderBodies && IsDepositUnderBody(d.pos, null)) { diagDiscardedUnderBodyM3 += d.volume; continue; }
            ModifyTerrain(d.pos, d.volume);
        }
        pendingDeposits.Clear();
        foreach (var rock in rocks.ToArray())
        {
            if (rock == null) continue;
            if (excludeDepositUnderBodies && IsDepositUnderBody(rock.transform.position, rock)) { diagDiscardedUnderBodyM3 += particle_volume; RecordRockRoll(rock, "final_discard"); Destroy(rock); continue; }
            ModifyTerrain(rock.transform.position, particle_volume);
            RecordRockRoll(rock, "final_deposit");
            Destroy(rock);
        }
        rocks.Clear();
        FlushDugTerrainAlphamaps();
    }

    public void ModifyTerrain(Vector3 point, float diff)
    {
        if (!enable)
            return;

        if (diff < 0f) diagDigRequestedM3 -= diff; else diagDepositRequestedM3 += diff;

        RenderTexture prevRT = RenderTexture.active;

        var terrainData = GetComponent<Terrain>().terrainData;
        Vector3 relpos = (point - transform.position);
        var posXInTerrain = Mathf.Clamp(Mathf.RoundToInt(relpos.x / terrainData.size.x * (xRes - 1)), 0, xRes - 1);
        var posYInTerrain = Mathf.Clamp(Mathf.RoundToInt(relpos.z / terrainData.size.z * (yRes - 1)), 0, yRes - 1);

        cs2.SetTexture(digKernelIdx, "heightmap", heightmapRT0);
        // 体積 [m³] を heightmapTexture の値の合計へ換算して渡す。Dig.compute はこの値を 9 で割って 3×3 セルへ均等に足すので、
        // 地形が動く体積 ＝ 渡す値 × セル面積 × 2 × size.y（テクスチャの値は 0〜0.5 が高さ 0〜size.y に当たるため 2 倍）。
        // これが diff と一致するように割る。以前は固定の 1/22.5 で、TB20e のシーン（セル 0.195 m、size.y 100 m）では
        // 地形が粒の体積の約 3.05 倍動いた（2026-12-21 の計測）。粒 1 個の穴・山の高さは体積保存の高さと一致する。
        float cellArea = terrainData.size.x / (xRes - 1) * terrainData.size.z / (yRes - 1);
        cs2.SetFloat("diff", diff / (cellArea * 2f * terrainData.size.y));
        cs2.SetVector("pos", new Vector2(posXInTerrain, posYInTerrain));

        cs2.Dispatch(digKernelIdx, 1, 1, 1);

        RenderTexture.active = heightmapRT0;

        diagModifyCount++;
        if ((diagFreezeTerrainWrites && !diagFreezePeriodicOnly) || (diagBlockDig && diagCaller.StartsWith("dig")) || (diagBlockDeposit && diagCaller.StartsWith("deposit")))
        {
            RenderTexture.active = prevRT;
            return;
        }

        if (deferReadbackInBatch)
        {
            batchDirtyCells.Add(new Vector2Int(posXInTerrain, posYInTerrain));
            MarkDugTerrainAlphamap(point);
            RenderTexture.active = prevRT;
            return;
        }

        // Dig.compute は中心 3×3 セルだけを書き換えるため、1 セル余白を含む 5×5 だけを GPU から読み戻す。
        // 従来の 20×20（±1.95 m）では堆積位置が履帯から 1 m 以上離れていても履帯直下まで上書きしていた。
        RectInt rect = new RectInt(posXInTerrain - 2, posYInTerrain - 2, 5, 5);
        rect = ClampRectToBounds(rect, xRes, yRes);
        if (rect.width <= 0 || rect.height <= 0)
        {
            RenderTexture.active = prevRT;
            return;
        }
        if (!tiler) {
            terrainData.CopyActiveRenderTextureToHeightmap(rect, rect.min, TerrainHeightmapSyncControl.None);
            MarkTrackTerrainDirty(rect);
            MarkDugTerrainAlphamap(point);
        } else {
            CopyActiveRenderTextureToHeightmapTiled(rect, point);
        }
        terrainHeightmapDirty = true;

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

        if (diagTrackSpawn) DiagUpdateSpawnTracks();
        UpdateStickForce();
        UpdateMachineSettled();
        if (diagRecordWait) DiagAccumulateWait();
        if (!deferDepositWhileMachineMoves || IsMachineSettled())
            FlushSettledDepositsBatch();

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
                        MarkTrackTerrainDirty(rect);
                    } else {
                        // in case if the terrain is tiled
                        CopyActiveRenderTextureToHeightmapTiled(rect, base_link.transform.position);
                    }
                    terrainHeightmapDirty = true;
                }
            }

            timeElapsed = 0.0f;
        }

        // heightmap を実際に書き換えた物理ステップだけ SyncHeightmap() を呼ぶ（無変更ステップの毎回同期を省く）。
        if (terrainHeightmapDirty)
        {
            if (!tiler) {
                terrainData.SyncHeightmap();
            } else {
                foreach (var t in tiler.terrains) {
                    t.GetComponent<Terrain>().terrainData.SyncHeightmap();
                }
            }
            terrainHeightmapDirty = false;
        }

        // 見た目の地形の SyncHeightmap() 完了後に履帯用地形へ変化範囲を写す（最新高さを読むため）。
        SyncTrackTerrainIfDue(false);

        // このステップの掘削・堆積で貯めた alphamap 変更を 1 回の SetAlphamaps でまとめて反映する。
        FlushDugTerrainAlphamaps();

        // swap
        var temp = heightmapRT0;
        heightmapRT0 = heightmapRT1;
        heightmapRT1 = temp;

        RenderTexture.active = prevRT;
    }
}
