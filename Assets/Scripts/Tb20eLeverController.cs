using System;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// <summary>
/// TB20e のレバー操作量を受信し、レバー→速度のアクチュエータ近似で各作業機を動かす。
/// 操作中は速度駆動、中立時は任意の位置保持で油圧ロックを近似する。
/// 操作中も、指令と逆向きへ押し戻す外力には位置保持と同じばねで抵抗する（逆流防止）。
/// これがないと、保持中の小さな補正レバー（数%）で中立保持が外れ、速度差×velocityResistance の
/// 弱い力しか残らず、掘削の反力で関節が10°以上押し流される（2026-11-13の掘削試験）。
/// また、任意で操作中の停止時トルク上限（xDrive.forceLimit）をレバー量の関数にでき、
/// 速度駆動と逆流防止ばねの両方に同じ上限がかかる（既定は無効＝シーンの forceLimit を保つ。
/// TB20e（ロードセンシング）では停止時の力はレバー量に依らずリリーフ相当になるのが原理のため
/// SimpleScene では無効。オープンセンタ機などの比較用）。
/// </summary>
public class Tb20eLeverController : MonoBehaviour
{
    /// <summary>
    /// レバー操作量 [%] に対する停止時トルク上限倍率の折れ線点。
    /// TB20e（ロードセンシング）では停止時の力はレバー量に依らずリリーフ相当になるのが原理のため
    /// SimpleScene では無効。オープンセンタ機などの比較用。
    /// （参考: Takeuchi TB20e Brochure 2023/2026 の仕様は Load Sensing System + 2電動モータ駆動
    /// 固定容量ギアポンプ P1 50.7 L/min・20.6 MPa, P2 10.0 L/min・19.6 MPa。ブーム最大トルクは
    /// TB216 内径 60 mm 代用と Unity ピン幾何 0.261 m の積で約 15.2 kN·m となり、現行推定 17.2 kN·m と約11%差。）
    /// </summary>
    [Serializable]
    public struct ForceLimitCurvePoint
    {
        [Range(0.0f, 100.0f)]
        [Tooltip("レバー入力の絶対値 [%]。昇順に並べる。")]
        public float leverPercent;

        [Range(0.0f, 1.0f)]
        [Tooltip("停止時トルク上限の倍率（基準 xDrive.forceLimit に対する 0〜1）。")]
        public float forceLimitScale;
    }

    [Serializable]
    public sealed class LeverAxis
    {
        [Tooltip("購読する std_msgs/Float64 topic 名。[robot_name] は root GameObject 名に置換される。")]
        public string topicName;

        [Tooltip("速度指令を適用する ArticulationBody。")]
        public ArticulationBody targetArticulationBody;

        [Tooltip("正のレバー入力に対する関節の回転方向。実行時は符号だけを使用する。")]
        public float positiveDirectionSign = 1.0f;

        [Min(0.0f)]
        [Tooltip("正レバー100%での無負荷角速度 [deg/s]。既存sceneの値を引き継ぐ。")]
        public float fullLeverTargetSpeedDegPerSecond = 50.0f;

        [Min(0.0f)]
        [Tooltip("負レバー側の最高速度倍率。1なら正負対称。実測値に合わせる。")]
        public float negativeSpeedRatio = 1.0f;

        [Range(0.0f, 99.0f)]
        public float deadbandPercent = 0.0f;

        [Range(0.0f, 5.0f)]
        [Tooltip("入力のむだ時間 [s]。未校正の初期値は0。")]
        public float deadTimeSeconds = 0.0f;

        [Min(0.0f)]
        [Tooltip("流量応答の一次遅れ時定数 [s]。未校正の初期値は0。")]
        public float responseTimeSeconds = 0.0f;

        [Min(0.0f)]
        [Tooltip("速度差→駆動トルクの係数（xDrive.damping）。油圧抵抗の近似。0なら駆動力も出ない。未校正。")]
        public float velocityResistance = 10000.0f;

        [Tooltip("中立・指令途絶・非常停止時に、その時点の角度を有限の力で保持する。")]
        public bool neutralHoldEnabled = true;

        [Min(0.0f)]
        [Tooltip("中立保持の位置ゲイン。保持力は既存 xDrive.forceLimit で制限される。未校正。")]
        public float neutralHoldStiffness = 200000.0f;

        [Tooltip("操作中に、外力で指令と逆向きへ押し戻されるのを中立保持と同じ強さで止める（油圧の逆流防止の近似）。")]
        public bool backflowBlockEnabled = true;

        [Tooltip("true のとき、操作中（中立以外）に停止時へ出せる力の上限（xDrive.forceLimit）をレバー量の曲線で制限する。既定 false は従来動作。")]
        public bool leverForceLimitEnabled = false;

        [Tooltip("レバー量 [%]（絶対値）に対する xDrive.forceLimit 倍率（0〜1）の折れ線表。leverPercent 昇順で指定する。")]
        public ForceLimitCurvePoint[] leverForceLimitCurve = Array.Empty<ForceLimitCurvePoint>();

        // 起動後の初回物理更新で読み取った、シーン本来の xDrive.forceLimit [N·m]。
        // 中立保持へ戻した時に上限を元の値へ復元するために保持する（Start 後に他スクリプトが書き換えた値も拾う）。
        [NonSerialized]
        internal bool hasBaseForceLimit;

        [NonSerialized]
        internal float baseForceLimit;

        [NonSerialized]
        internal bool isHolding;

        // 逆流防止の状態。blockDirection は指令の向き（+1/-1、0=無効）、
        // blockPositionDegrees はその向きに最も進んだ位置で、ここより後ろへは戻さない。
        [NonSerialized]
        internal int blockDirection;

        [NonSerialized]
        internal float blockPositionDegrees;

        // 今、押し戻されていてばねを効かせているか。
        [NonSerialized]
        internal bool blockEngaged;

        [NonSerialized]
        internal float holdPositionDegrees;

        [NonSerialized]
        internal readonly Tb20eActuatorResponse response = new Tb20eActuatorResponse();

        [NonSerialized]
        internal float latestLeverInput;

        [NonSerialized]
        internal double lastMessageTime;

        [NonSerialized]
        internal bool hasReceivedMessage;

        // ROS から最後に受信した時刻。キー入力（SubmitKeyboardLevers）では更新しない。
        // キー入力が ROS 指令を上書きしないよう、ROS が来ているかの判定にだけ使う。
        [NonSerialized]
        internal double lastRosMessageTime;

        [NonSerialized]
        internal bool hasRosMessage;
    }

    [Header("Lever Axes")]
    public LeverAxis boom = new LeverAxis
    {
        topicName = "/manipulated_boom_lever",
        positiveDirectionSign = -1.0f
    };

    public LeverAxis arm = new LeverAxis
    {
        topicName = "/manipulated_arm_lever"
    };

    public LeverAxis bucket = new LeverAxis
    {
        topicName = "/manipulated_bucket_lever"
    };

    public LeverAxis swing = new LeverAxis
    {
        topicName = "/manipulated_swing_lever",
        positiveDirectionSign = -1.0f
    };

    [Header("Upper Body Inertia")]
    [Tooltip("true のとき、上部旋回体（body_link）の慣性テンソルが未設定（automaticInertiaTensor=true）のまま異常値になっている場合に実機相当値へ補正する。")]
    public bool overrideUpperBodyInertia = true;

    // 上部旋回体（1,010 kg, 約 1.6m × 1.0m × 1.2m）の直方体近似 I = m/12*(a^2+b^2) [kg·m²]。
    // 軸は base_link が y 軸 +90° 回転しているため x=前後（ロール）, y=上下（ヨー）, z=左右（ピッチ）。
    // シーンでは重心だけを手動で下げ（automaticCenterOfMass=false）、慣性は自動計算のままだったため
    // I=(2267.67, 146.43, 2284.63) とロール・ピッチが実機の約7〜11倍、ヨーが約半分になり、
    // 掘削後の着地・boom_up で揺れが長引いていた（2026-12-23 計測: boom_up の yawr 最大 14.8→2.2°/s）。
    [Tooltip("上部旋回体（body_link）の慣性テンソル [kg·m²]（x=前後, y=上下, z=左右）。")]
    public Vector3 upperBodyInertiaTensor = new Vector3(205f, 300f, 337f);

    [Header("Safety")]
    [Min(0.0f)]
    [Tooltip("この秒数を超えて指令が届かなければ、その軸の速度指令と遅延履歴をゼロにする。")]
    public float commandTimeoutSeconds = 0.2f;

    // 逆流防止のばねを効かせ始める押し戻し量 [deg]。角度の計算誤差で効いたり切れたりしない程度の小ささ。
    private const float BackflowEngageDegrees = 0.02f;

    private ROSConnection ros;
    private EmergencyStop emergencyStop;

    // Other command paths must not restore a position servo on these axes.
    public static bool Owns(ArticulationBody body)
    {
        if (body == null) return false;
        foreach (var controller in body.GetComponentsInParent<Tb20eLeverController>())
        {
            if (controller.isActiveAndEnabled &&
                (controller.boom?.targetArticulationBody == body ||
                 controller.arm?.targetArticulationBody == body ||
                 controller.bucket?.targetArticulationBody == body ||
                 controller.swing?.targetArticulationBody == body)) return true;
        }
        return false;
    }

    private void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();
        emergencyStop = EmergencyStop.GetEmergencyStop(gameObject);

        ApplyUpperBodyInertiaIfNeeded();
        InvalidateAllCommands();
        SubscribeAxis(boom, nameof(boom));
        SubscribeAxis(arm, nameof(arm));
        SubscribeAxis(bucket, nameof(bucket));
        SubscribeAxis(swing, nameof(swing));
    }

    /// <summary>
    /// 上部旋回体（swing 軸の ArticulationBody）の慣性テンソルが自動計算のままの場合に、
    /// シーンファイルを変更せず実機相当の直方体近似値へ補正する。
    /// すでに手動設定（automaticInertiaTensor=false）されている場合は上書きしない。
    /// </summary>
    private void ApplyUpperBodyInertiaIfNeeded()
    {
        if (!overrideUpperBodyInertia) return;
        ArticulationBody upper = swing?.targetArticulationBody;
        if (upper == null || !upper.automaticInertiaTensor) return;
        if (upperBodyInertiaTensor.x <= 0f || upperBodyInertiaTensor.y <= 0f || upperBodyInertiaTensor.z <= 0f) return;
        upper.automaticInertiaTensor = false;
        upper.inertiaTensor = upperBodyInertiaTensor;
        upper.inertiaTensorRotation = Quaternion.identity;
        Debug.Log($"[{nameof(Tb20eLeverController)}] Applied upper body inertia {upperBodyInertiaTensor} to {upper.name}.", this);
    }

    private void FixedUpdate()
    {
        if (emergencyStop != null && emergencyStop.isEmergencyStop)
        {
            InvalidateAllCommands();
            return;
        }

        double now = Time.timeAsDouble;
        ApplyAxis(boom, now);
        ApplyAxis(arm, now);
        ApplyAxis(bucket, now);
        ApplyAxis(swing, now);
    }

    private void OnDisable()
    {
        InvalidateAllCommands();
        // Recapture the actual pose on re-enable, even if moved while disabled.
        foreach (var axis in new[] { boom, arm, bucket, swing })
            if (axis != null)
            {
                axis.isHolding = false;
                axis.blockDirection = 0;
                axis.blockEngaged = false;
            }
    }

    private void SubscribeAxis(LeverAxis axis, string axisName)
    {
        if (axis == null)
        {
            Debug.LogWarning($"[{nameof(Tb20eLeverController)}] {axisName} settings are missing.", this);
            return;
        }

        if (axis.targetArticulationBody == null)
        {
            Debug.LogWarning(
                $"[{nameof(Tb20eLeverController)}] {axisName} ArticulationBody is not assigned.",
                this);
        }

        if (string.IsNullOrWhiteSpace(axis.topicName))
        {
            Debug.LogWarning($"[{nameof(Tb20eLeverController)}] {axisName} topic name is empty.", this);
            return;
        }

        string preprocessedTopicName = Utils.PreprocessNamespace(gameObject, axis.topicName);
        ros.Subscribe<Float64Msg>(preprocessedTopicName, message => OnLeverCommand(axis, message));
    }

    /// <summary>
    /// どれか 1 軸でも、commandTimeoutSeconds 以内に ROS のレバー指令が届いていれば true。
    /// キーボード操作（Tb20eKeyboardLever）が、ROS 指令を上書きしないための判定。
    /// 値が不正で軸が止められた指令も、ROS が生きている印として数える。
    /// </summary>
    public bool HasRecentRosCommand()
    {
        double now = Time.timeAsDouble;
        return IsRosCommandRecent(boom, now) || IsRosCommandRecent(arm, now)
            || IsRosCommandRecent(bucket, now) || IsRosCommandRecent(swing, now);
    }

    private bool IsRosCommandRecent(LeverAxis axis, double now)
    {
        return axis != null && axis.hasRosMessage
            && now - axis.lastRosMessageTime <= commandTimeoutSeconds;
    }

    /// <summary>
    /// キーボードのレバー量 [%]（-100〜100）を、ROS 指令と同じ経路（最新のレバー入力）へ渡す。
    /// 物理更新ごとに呼ぶ前提で、受信時刻も更新するのでタイムアウトで途切れない。
    /// 離した（0）時も呼び続けることで、不感帯内の中立として中立保持へ入る。
    /// ROS の指令が来ている間の判定は呼び出し側（HasRecentRosCommand）が行う。
    /// 非常停止中は何もしない。
    /// </summary>
    public void SubmitKeyboardLevers(float boomLever, float armLever, float bucketLever, float swingLever)
    {
        if (emergencyStop != null && emergencyStop.isEmergencyStop) return;

        double now = Time.timeAsDouble;
        SubmitKeyboardLever(boom, boomLever, now);
        SubmitKeyboardLever(arm, armLever, now);
        SubmitKeyboardLever(bucket, bucketLever, now);
        SubmitKeyboardLever(swing, swingLever, now);
    }

    private static void SubmitKeyboardLever(LeverAxis axis, float lever, double now)
    {
        if (axis == null) return;
        axis.latestLeverInput = Mathf.Clamp(lever, -100.0f, 100.0f);
        axis.lastMessageTime = now;
        axis.hasReceivedMessage = true;
    }

    private void OnLeverCommand(LeverAxis axis, Float64Msg message)
    {
        if (!isActiveAndEnabled) return;

        axis.lastRosMessageTime = Time.timeAsDouble;
        axis.hasRosMessage = true;

        if (message == null || double.IsNaN(message.data) || double.IsInfinity(message.data))
        {
            InvalidateCommand(axis);
            Debug.LogWarning($"[{nameof(Tb20eLeverController)}] Invalid lever command stopped the axis.", this);
            return;
        }

        if (emergencyStop != null && emergencyStop.isEmergencyStop)
        {
            InvalidateCommand(axis);
            return;
        }

        axis.latestLeverInput = Mathf.Clamp((float)message.data, -100.0f, 100.0f);
        axis.lastMessageTime = Time.timeAsDouble;
        axis.hasReceivedMessage = true;
    }

    private void ApplyAxis(LeverAxis axis, double now)
    {
        if (axis == null || axis.targetArticulationBody == null) return;

        if (!axis.hasReceivedMessage || !FiniteNonnegative(commandTimeoutSeconds)
            || now - axis.lastMessageTime > commandTimeoutSeconds
            || !FiniteNonnegative(axis.fullLeverTargetSpeedDegPerSecond)
            || !FiniteNonnegative(axis.negativeSpeedRatio)
            || !FiniteNonnegative(axis.velocityResistance)
            || !FiniteNonnegative(axis.deadbandPercent) || axis.deadbandPercent >= 100
            || !FiniteNonnegative(axis.deadTimeSeconds) || axis.deadTimeSeconds > 5
            || !FiniteNonnegative(axis.responseTimeSeconds))
        {
            InvalidateCommand(axis);
            return;
        }

        ArticulationBody body = axis.targetArticulationBody;
        // Start() 後の初回物理更新で基準 forceLimit を取得する（テスト用の Start() 上書きを消さないため）。
        if (axis.leverForceLimitEnabled && !axis.hasBaseForceLimit && FiniteNonnegative(body.xDrive.forceLimit))
        {
            axis.baseForceLimit = body.xDrive.forceLimit;
            axis.hasBaseForceLimit = true;
        }

        if (Mathf.Abs(axis.latestLeverInput) <= axis.deadbandPercent)
        {
            // Closing the valve cancels pending flow; do not replay delayed motion.
            axis.response.Reset();
            SetNeutral(axis);
            return;
        }

        float velocity = (float)axis.response.Step(now, Time.fixedDeltaTime,
            axis.latestLeverInput, axis.deadbandPercent, axis.deadTimeSeconds,
            axis.responseTimeSeconds, axis.fullLeverTargetSpeedDegPerSecond,
            axis.negativeSpeedRatio);
        velocity *= axis.positiveDirectionSign < 0 ? -1 : 1;
        ArticulationDrive drive = body.xDrive;
        // Limits act on the actual position; there is no accumulated target to unwind.
        if (body.twistLock == ArticulationDofLock.LimitedMotion && body.dofCount == 1)
        {
            float position = body.jointPosition[0] * Mathf.Rad2Deg;
            if ((position >= drive.upperLimit && velocity > 0)
                || (position <= drive.lowerLimit && velocity < 0)) velocity = 0;
        }
        // 操作中の速度駆動と逆流防止ばねの両方に同じ上限をかけるため、xDrive.forceLimit をレバー量から算出する。
        // 実行中に無効へ戻された場合は、保持している基準値へ復元する。
        float? forceLimitOverride = axis.hasBaseForceLimit
            ? (axis.leverForceLimitEnabled
                ? axis.baseForceLimit * EvaluateForceLimitScale(axis.leverForceLimitCurve, Mathf.Abs(axis.latestLeverInput))
                : axis.baseForceLimit)
            : (float?)null;
        SetVelocity(axis, velocity, forceLimitOverride);
    }

    private static bool FiniteNonnegative(float value)
    {
        return !float.IsNaN(value) && !float.IsInfinity(value) && value >= 0;
    }

    /// <summary>
    /// レバー入力の絶対値 [%] に対応する停止時トルク上限倍率（0〜1）を折れ線表から求める。
    /// 表が空または有効な点が無い場合は安全側として 1.0（基準 forceLimit そのまま）を返す。
    /// </summary>
    public static float EvaluateForceLimitScale(ForceLimitCurvePoint[] curve, float absLeverPercent)
    {
        if (curve == null || curve.Length == 0) return 1.0f;
        float lever = float.IsNaN(absLeverPercent) || float.IsInfinity(absLeverPercent)
            ? 0.0f : Mathf.Clamp(absLeverPercent, 0.0f, 100.0f);

        float prevX = 0.0f;
        float prevY = 1.0f;
        bool hasPrev = false;
        for (int i = 0; i < curve.Length; i++)
        {
            float x = curve[i].leverPercent;
            float y = curve[i].forceLimitScale;
            if (!FiniteNonnegative(x) || !FiniteNonnegative(y)) continue;
            x = Mathf.Clamp(x, 0.0f, 100.0f);
            y = Mathf.Clamp01(y);

            if (!hasPrev)
            {
                if (lever <= x) return y;
                prevX = x;
                prevY = y;
                hasPrev = true;
                continue;
            }

            if (lever <= x)
            {
                float span = x - prevX;
                if (span <= 1e-5f) return y;
                return Mathf.Lerp(prevY, y, (lever - prevX) / span);
            }
            prevX = x;
            prevY = y;
        }
        return hasPrev ? prevY : 1.0f;
    }

    private static void SetNeutral(LeverAxis axis)
    {
        var body = axis.targetArticulationBody;
        if (body == null) return;
        float? baseLimit = axis.hasBaseForceLimit ? axis.baseForceLimit : (float?)null;
        if (!axis.neutralHoldEnabled || body.dofCount != 1
            || !FiniteNonnegative(axis.neutralHoldStiffness)
            || axis.neutralHoldStiffness <= 0)
        {
            SetVelocity(axis, 0, baseLimit);
            return;
        }

        var drive = body.xDrive;
        if (!axis.isHolding)
        {
            float position = body.jointPosition[0] * Mathf.Rad2Deg;
            if (float.IsNaN(position) || float.IsInfinity(position))
            {
                SetVelocity(axis, 0, baseLimit);
                return;
            }
            // 押し戻されている最中に弁を閉じた時は、押し戻される前の位置を保持目標にする。
            if (axis.blockDirection != 0) position = axis.blockPositionDegrees;
            axis.blockDirection = 0;
            axis.holdPositionDegrees = body.twistLock == ArticulationDofLock.LimitedMotion
                ? Mathf.Clamp(position, drive.lowerLimit, drive.upperLimit) : position;
            axis.isHolding = true;
        }
        drive.driveType = ArticulationDriveType.Force;
        drive.target = axis.holdPositionDegrees;
        drive.targetVelocity = 0;
        drive.stiffness = axis.neutralHoldStiffness;
        drive.damping = FiniteNonnegative(axis.velocityResistance) ? axis.velocityResistance : 0;
        // 中立（閉じたスプール）では、基準の finite forceLimit へ戻して油圧ロックを保つ。
        if (baseLimit.HasValue) drive.forceLimit = baseLimit.Value;
        body.xDrive = drive;
        body.linearDamping = 0;
        body.angularDamping = 0;
        body.jointFriction = 0;
    }

    private static void SetVelocity(LeverAxis axis, float velocity, float? forceLimitOverride = null)
    {
        bool wasHolding = axis.isHolding;
        axis.isHolding = false;
        if (axis.targetArticulationBody == null) return;
        var body = axis.targetArticulationBody;
        var drive = body.xDrive;
        drive.driveType = ArticulationDriveType.Force;
        drive.stiffness = 0;
        drive.damping = FiniteNonnegative(axis.velocityResistance) ? axis.velocityResistance : 0;
        drive.targetVelocity = float.IsNaN(velocity) || float.IsInfinity(velocity) ? 0 : velocity;
        UpdateBackflowBlock(axis, body, drive.targetVelocity, wasHolding);
        if (axis.blockEngaged)
        {
            // 押し戻されている間だけ、最も進んだ位置へ戻すばねを効かせる。
            drive.stiffness = axis.neutralHoldStiffness;
            drive.target = axis.blockPositionDegrees;
        }
        // 曲線有効時は、速度駆動と逆流防止ばねの両方に同じレバー依存上限を適用する。
        // 無効時はシーンの finite forceLimit をそのまま保つ。
        if (forceLimitOverride.HasValue) drive.forceLimit = forceLimitOverride.Value;
        body.xDrive = drive;
        body.linearDamping = 0;
        body.angularDamping = 0;
        body.jointFriction = 0;
    }

    /// <summary>
    /// 逆流防止の基準位置を更新する。指令の向きが変わった時だけ基準を取り直し、
    /// 同じ向きの間は進んだ分だけ基準を進める（戻った分は基準に入れない）。
    /// </summary>
    private static void UpdateBackflowBlock(LeverAxis axis, ArticulationBody body, float velocity, bool wasHolding)
    {
        axis.blockEngaged = false;
        if (velocity == 0 || !axis.backflowBlockEnabled || body.dofCount != 1
            || !FiniteNonnegative(axis.neutralHoldStiffness) || axis.neutralHoldStiffness <= 0)
        {
            axis.blockDirection = 0;
            return;
        }
        float position = body.jointPosition[0] * Mathf.Rad2Deg;
        if (float.IsNaN(position) || float.IsInfinity(position))
        {
            axis.blockDirection = 0;
            return;
        }
        int direction = velocity > 0 ? 1 : -1;
        if (axis.blockDirection != direction)
        {
            // 中立保持から動き出す時は保持位置を引き継ぎ、保持中に押されていた分を手放さない。
            axis.blockPositionDegrees = wasHolding ? axis.holdPositionDegrees : position;
            axis.blockDirection = direction;
        }
        axis.blockPositionDegrees = direction > 0
            ? Mathf.Max(axis.blockPositionDegrees, position)
            : Mathf.Min(axis.blockPositionDegrees, position);
        // ばねは両向きに働くので、普通に進んでいる時まで効かせると、1ステップの間に進んだ分を
        // 引き戻して速度が指令より大きく落ちる（15°の指令が11.5°で止まった）。押し戻された時だけ効かせる。
        axis.blockEngaged = direction * (position - axis.blockPositionDegrees) < -BackflowEngageDegrees;
    }

    private void InvalidateAllCommands()
    {
        InvalidateCommand(boom);
        InvalidateCommand(arm);
        InvalidateCommand(bucket);
        InvalidateCommand(swing);
    }

    private static void InvalidateCommand(LeverAxis axis)
    {
        if (axis == null)
            return;

        axis.response.Reset();
        SetNeutral(axis);
        axis.latestLeverInput = 0.0f;
        axis.hasReceivedMessage = false;
    }
}
