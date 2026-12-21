// TB20e の左右の履帯（ゴムクローラ）を、当たり判定と「動くベルト」として再現する部品。
//
// 目的: 以前は左右3個ずつの WheelCollider（サスペンション付きの点接地）で車体を支えていたため、
//       アームを動かして重心が前後に動くとサスペンションが沈み、車体が前へ傾いた。実機は履帯の底面が
//       地面に面で接しており、転倒しない範囲では傾かない。そこで履帯の形の当たり判定で車体を支え、
//       走行は「履帯と地面の接点に、ベルトの速さの目標相対速度を与える」方法で行う。
// 仕組み: PhysX の接触変更（Unity の Physics.ContactModifyEvent、2021.2 以降）で、履帯の当たり判定と
//       他の物体との接点ごとに目標相対速度（SetTargetVelocity）を入れる。摩擦はこの目標速度に近づける向きに
//       働くので、引っ張る力の上限は「摩擦係数 × 接地力」になり、ゴム履帯の滑りを自然に再現できる。
//       その場旋回の横すべり抵抗も、同じ摩擦で生じる。
//       1本の履帯を前後に分けた複数の当たり判定（区画）で表す。PhysX は当たり判定の組ごとに接点を1つの
//       「パッチ」にまとめ、摩擦をその両端の2点で効かせるため、1本の当たり判定だと横すべりの抵抗が
//       前後端（旋回中心から ±0.58 m）だけに集中する。すると旋回の抵抗モーメントが一様な接地圧の場合
//       （腕の長さ 接地長/4 ≈ 0.29 m）の約2倍になり、その場旋回が 1.6°/s しか回らなかった（2026-12-15 計測、
//       指令からの計算値は 28.6°/s）。区画に分けると、摩擦の作用点が接地長に沿って分布する。
//       採らなかった方法: (1) 車輪を残して履帯の箱を足す → 車輪のサスペンションと箱の両方が接地し、
//       箱の摩擦が走行を妨げる。(2) 摩擦 0 の箱＋車体へ力を直接加える → 摩擦と駆動を自前で計算する必要があり、
//       PhysicMaterial の摩擦が使えない。
// 使い方: 車体（Rigidbody）の GameObject に付け、leftTrack・rightTrack に履帯の区画の当たり判定（車体の子）を入れる。
//       DiffDriveController の crawlerTracks にこの部品を入れると、走行指令（/<ns>/tracks/cmd_vel）が
//       SetTrackSpeeds に渡り、オドメトリはベルトの速さ（実機の走行モータの回転に相当）から計算される。
//       シーンへの配置は Assets/Editor/Tb20eCrawlerSetup.cs が行う。
// 前提: 履帯の当たり判定の GameObject は +z が車体の前向き（Tb20eCrawlerSetup がそう置く）。
//       接触変更の処理は物理の計算スレッドから呼ばれるので、Unity の API（transform など）は触らず、
//       FixedUpdate で計算したワールド座標のベルト速度だけを読む。
// 出典（2026-12-15 確認）: Takeuchi TB20e Brochure（takeuchi-mfg.co.uk, 2024年4月版）
//       走行速度 1速 2.1 km/h・2速 4.0 km/h、けん引力 20.7 kN、運転質量 2,011 kg（2023年11月版は 1,930 kg）。
using System.Collections.Generic;
using Unity.Collections;
using UnityEngine;

[DisallowMultipleComponent]
public class Tb20eCrawlerTracks : MonoBehaviour
{
    [Tooltip("左の履帯の区画の当たり判定（車体の子。+z が前向き）")]
    public Collider[] leftTrack = new Collider[0];

    [Tooltip("右の履帯の区画の当たり判定（車体の子。+z が前向き）")]
    public Collider[] rightTrack = new Collider[0];

    // 2速 4.0 km/h（＝1.11 m/s）を上限にする。DiffDriveController の maxLinearVelocity（3 m/s）は実機より速いため、
    // ベルト側でも実機の最高速で切る。
    [Tooltip("ベルトの最高速度 [m/s]。実機の2速 4.0 km/h")]
    public float maxBeltSpeed = 4.0f / 3.6f;

    // 走行モータは油圧で、指令から速さが立ち上がるまでに時間がかかる。公開値がないため、
    // 1速 0.58 m/s へ約 0.6 s で達する値（推定）。急な段差状の速度目標で車体が跳ねるのも防ぐ。
    [Tooltip("ベルトの加減速の上限 [m/s²]（推定値）")]
    public float maxBeltAcceleration = 1.0f;

    /// <summary>左のベルトの今の速さ [m/s]（前進が正）。オドメトリに使う。</summary>
    public float LeftBeltSpeed { get; private set; }

    /// <summary>右のベルトの今の速さ [m/s]（前進が正）。</summary>
    public float RightBeltSpeed { get; private set; }

    /// <summary>左右の履帯の中心間距離の半分 [m]。差動走行の計算に使う。</summary>
    public float TreadHalf => Mathf.Abs(MeanLocalX(leftTrack) - MeanLocalX(rightTrack)) / 2;

    /// <summary>左右どちらかに走行指令（非 0）が入っているか。</summary>
    public bool HasTravelCommand => Mathf.Abs(leftCommand) > CommandEpsilon || Mathf.Abs(rightCommand) > CommandEpsilon;

    /// <summary>
    /// 停止状態から走行指令が入った瞬間に呼ばれる通知。
    /// 履帯専用の地形（SoilParticleSettings）は旋回・走行中には高さを写さないため、
    /// 掘削直後の走行開始時に一度だけ最新の地形を写して段差の食い違いを防ぐ目的で使う。
    /// </summary>
    public static event System.Action<Tb20eCrawlerTracks> OnTravelStarted;

    // 走行指令が 0 とみなすしきい値 [m/s]。微小な数値誤差で停止↔走行を繰り返さないための余裕。
    const float CommandEpsilon = 1e-4f;

    float leftCommand, rightCommand;

    // 履帯の当たり判定の InstanceID → その履帯の接地面のワールド速度 [m/s]。
    // FixedUpdate（主スレッド、物理計算の前）でだけ書き、接触変更（物理計算中、複数スレッド）では読むだけにする。
    static readonly Dictionary<int, Vector3> BeltVelocities = new Dictionary<int, Vector3>();
    static int subscribers;

    // 目標相対速度の符号。履帯が接触の組の1つ目の時に「+ベルト速度」を入れると、車体がベルトの向きへ進む
    // （2026-12-15、Tb20eMotionTest の走行試験で確かめた。−にした crawler_drive では前進指令 0.5 m/s で
    // −0.50 m/s と逆に走った）。履帯が2つ目の時は符号を反転する。
    const float TargetVelocitySignWhenTrackIsFirst = 1f;

    /// <summary>
    /// 左右のベルトの目標速度を設定する（前進が正、[m/s]）。実際のベルト速度は加減速の上限で近づく。
    /// </summary>
    public void SetTrackSpeeds(float left, float right)
    {
        bool wasStopped = !HasTravelCommand;
        leftCommand = Mathf.Clamp(left, -maxBeltSpeed, maxBeltSpeed);
        rightCommand = Mathf.Clamp(right, -maxBeltSpeed, maxBeltSpeed);
        // 停止から動き始める瞬間だけ通知する（走行中の連続指令で毎回地形を書き換えないため）。
        if (wasStopped && HasTravelCommand)
            OnTravelStarted?.Invoke(this);
    }

    void OnEnable()
    {
        // 接触変更は、どちらかの当たり判定で有効にした接触の組だけに呼ばれる。
        foreach (var track in AllSegments())
            track.hasModifiableContacts = true;
        if (subscribers++ == 0) Physics.ContactModifyEvent += ModifyContacts;
    }

    void OnDisable()
    {
        foreach (var track in AllSegments())
            BeltVelocities.Remove(track.GetInstanceID());
        if (--subscribers == 0) Physics.ContactModifyEvent -= ModifyContacts;
    }

    void FixedUpdate()
    {
        // 1. ベルトの速さを、加減速の上限で指令へ近づける
        float step = maxBeltAcceleration * Time.fixedDeltaTime;
        LeftBeltSpeed = Mathf.MoveTowards(LeftBeltSpeed, leftCommand, step);
        RightBeltSpeed = Mathf.MoveTowards(RightBeltSpeed, rightCommand, step);
        // 2. 接触変更で使う、接地面のワールド速度を更新する（このあと物理計算が走る）
        foreach (var segment in leftTrack)
            if (segment) BeltVelocities[segment.GetInstanceID()] = segment.transform.forward * LeftBeltSpeed;
        foreach (var segment in rightTrack)
            if (segment) BeltVelocities[segment.GetInstanceID()] = segment.transform.forward * RightBeltSpeed;
    }

    /// <summary>
    /// 物理計算中に呼ばれ、履帯が関わる接点ごとに、ベルトの速さを目標相対速度として入れる。
    /// 接触面の法線方向の成分は除く（押し付け・離れの向きの速度は変えない）。
    /// </summary>
    static void ModifyContacts(PhysicsScene scene, NativeArray<ModifiableContactPair> pairs)
    {
        for (int p = 0; p < pairs.Length; p++)
        {
            var pair = pairs[p];
            float sign;
            if (BeltVelocities.TryGetValue(pair.colliderInstanceID, out var belt)) sign = TargetVelocitySignWhenTrackIsFirst;
            else if (BeltVelocities.TryGetValue(pair.otherColliderInstanceID, out belt)) sign = -TargetVelocitySignWhenTrackIsFirst;
            else continue;
            if (belt == Vector3.zero) continue;  // 停止中は通常の摩擦（静止摩擦で止まる）のまま
            for (int i = 0; i < pair.contactCount; i++)
            {
                Vector3 normal = pair.GetNormal(i);
                Vector3 tangential = belt - Vector3.Dot(belt, normal) * normal;
                // ModifiableContactPair は PhysX の接点データを直接指すので、配列へ書き戻す必要はない。
                pair.SetTargetVelocity(i, sign * tangential);
            }
        }
    }

    /// <summary>左右すべての区画の当たり判定（未設定の要素は除く）。</summary>
    IEnumerable<Collider> AllSegments()
    {
        foreach (var segment in leftTrack) if (segment) yield return segment;
        foreach (var segment in rightTrack) if (segment) yield return segment;
    }

    /// <summary>区画の中心の、車体座標での左右位置の平均 [m]。区画がなければ 0。</summary>
    float MeanLocalX(Collider[] segments)
    {
        float sum = 0; int n = 0;
        foreach (var segment in segments)
            if (segment) { sum += transform.InverseTransformPoint(segment.bounds.center).x; n++; }
        return n > 0 ? sum / n : 0;
    }

    /// <summary>試験の記録用に、ベルトの状態と当たり判定の範囲を1行にする。</summary>
    public string Describe()
    {
        string Track(Collider[] segments)
        {
            var bounds = new Bounds(); bool first = true; string material = "none";
            foreach (var c in segments)
            {
                if (!c) continue;
                if (first) { bounds = c.bounds; first = false; } else bounds.Encapsulate(c.bounds);
                if (c.sharedMaterial) material = c.sharedMaterial.name;
            }
            return $"segments={segments.Length} bounds_center={bounds.center.ToString("F3")} bounds_size={bounds.size.ToString("F3")} material={material}";
        }
        return $"crawler left[{Track(leftTrack)}] right[{Track(rightTrack)}] tread_half={TreadHalf:0.###} " +
               $"belt_speed L={LeftBeltSpeed:0.###} R={RightBeltSpeed:0.###} max={maxBeltSpeed:0.###} accel={maxBeltAcceleration}";
    }
}
