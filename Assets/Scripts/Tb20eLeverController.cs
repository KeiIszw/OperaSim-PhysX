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
/// </summary>
public class Tb20eLeverController : MonoBehaviour
{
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

        InvalidateAllCommands();
        SubscribeAxis(boom, nameof(boom));
        SubscribeAxis(arm, nameof(arm));
        SubscribeAxis(bucket, nameof(bucket));
        SubscribeAxis(swing, nameof(swing));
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
        ArticulationBody body = axis.targetArticulationBody;
        ArticulationDrive drive = body.xDrive;
        // Limits act on the actual position; there is no accumulated target to unwind.
        if (body.twistLock == ArticulationDofLock.LimitedMotion && body.dofCount == 1)
        {
            float position = body.jointPosition[0] * Mathf.Rad2Deg;
            if ((position >= drive.upperLimit && velocity > 0)
                || (position <= drive.lowerLimit && velocity < 0)) velocity = 0;
        }
        SetVelocity(axis, velocity);
    }

    private static bool FiniteNonnegative(float value)
    {
        return !float.IsNaN(value) && !float.IsInfinity(value) && value >= 0;
    }

    private static void SetNeutral(LeverAxis axis)
    {
        var body = axis.targetArticulationBody;
        if (body == null) return;
        if (!axis.neutralHoldEnabled || body.dofCount != 1
            || !FiniteNonnegative(axis.neutralHoldStiffness)
            || axis.neutralHoldStiffness <= 0)
        {
            SetVelocity(axis, 0);
            return;
        }

        var drive = body.xDrive;
        if (!axis.isHolding)
        {
            float position = body.jointPosition[0] * Mathf.Rad2Deg;
            if (float.IsNaN(position) || float.IsInfinity(position))
            {
                SetVelocity(axis, 0);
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
        // Preserve the scene's finite force limit; holding may yield under overload.
        body.xDrive = drive;
        body.linearDamping = 0;
        body.angularDamping = 0;
        body.jointFriction = 0;
    }

    private static void SetVelocity(LeverAxis axis, float velocity)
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
        // Keep the scene's finite force limit and joint limits.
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
