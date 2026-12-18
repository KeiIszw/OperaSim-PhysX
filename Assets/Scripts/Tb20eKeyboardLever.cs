// TB20e の上部作業機（ブーム・アーム・バケット・旋回）を、キーボードで動かす部品。
//
// 目的: ROS を経由せず Unity だけで建機を動かす。キー入力は ROS のレバー指令と同じ経路
//       （Tb20eLeverController のレバー入力 -100〜100）へ流し込むので、レバー→速度近似・
//       中立保持・逆流防止・応答遅れの模擬は ROS 操作時と同じに効く（関節は直接書き換えない）。
// 既定の割り当て（ISO 操作パターン）:
//       左レバー  W=アーム出し（ダンプ側）  S=アーム引き（掘削側）  A=左旋回  D=右旋回
//       右レバー  I=ブーム下げ  K=ブーム上げ  J=バケット掘削（巻き込み）  L=バケットダンプ
//       押している間はレバー 100%（正負）、離せば 0（中立）。別軸は同時に押せる。
//       同じ軸の正負キーを同時に押すと 0。走行（履帯）とブレードは対象外。
// 視点との切り替え: Shift を押している間は、WASDQE が視点移動・IJKL が視点回転（Tb20eCameraController）になり、
//       建機操作キーはすべて無視する。Shift 中に押されたキーは、一度離すまで建機操作に使わない
//       （Shift+W や Shift+I のあと Shift だけ離しても建機は動かない）。
// ROS との関係: どれか 1 軸でも、Tb20eLeverController.commandTimeoutSeconds 以内に ROS のレバー指令が
//       届いていれば、キー入力は全軸で無効（ROS 指令を上書きしない）。ROS が止まって
//       タイムアウトした後からキーが効く。
// 停止: アプリのフォーカスを失った時、この部品を無効にした時は、全軸 0（中立保持）にする。
// 配置: Play 開始時に、Tb20eLeverController を持つ機体へ自動で付ける（シーンの書き換え不要、
//       有効な Tb20eLeverController があるのは SimpleScene だけ）。キーは Inspector で変更できる。
//       HttpScene は JointPosController の位置指令で動かすシーンなので、レバー部品は無効のまま
//       にする（有効にすると JointPosController が対象関節から外れ、位置指令が効かなくなる）。
// 注意: 旧 articulationCtrl（I/K/J/L で関節を直接動かす）は両シーンで無効のまま。有効にすると二重に動く。
using System.Collections.Generic;
using UnityEngine;

[DisallowMultipleComponent]
[RequireComponent(typeof(Tb20eLeverController))]
public class Tb20eKeyboardLever : MonoBehaviour
{
    [Header("左レバー")]
    [Tooltip("アームを出す（ダンプ側）。アームのレバー負側。")]
    public KeyCode armOutKey = KeyCode.W;
    [Tooltip("アームを引く（掘削側）。アームのレバー正側。")]
    public KeyCode armInKey = KeyCode.S;
    [Tooltip("左旋回（上から見て反時計回り）。旋回のレバー正側。")]
    public KeyCode swingLeftKey = KeyCode.A;
    [Tooltip("右旋回（上から見て時計回り）。旋回のレバー負側。")]
    public KeyCode swingRightKey = KeyCode.D;

    [Header("右レバー")]
    [Tooltip("ブームを下げる。ブームのレバー負側。")]
    public KeyCode boomDownKey = KeyCode.I;
    [Tooltip("ブームを上げる。ブームのレバー正側。")]
    public KeyCode boomUpKey = KeyCode.K;
    [Tooltip("バケット掘削（巻き込み）。バケットのレバー正側。")]
    public KeyCode bucketScoopKey = KeyCode.J;
    [Tooltip("バケットダンプ。バケットのレバー負側。")]
    public KeyCode bucketDumpKey = KeyCode.L;

    [Header("レバー量")]
    [Range(0.0f, 100.0f)]
    [Tooltip("キーを押している間のレバー量 [%]。仕様は 100。")]
    public float leverPercent = 100.0f;

    // 建機操作に使うキーの一覧。Shift 中の押下の追跡対象。
    private readonly List<KeyCode> operationKeys = new List<KeyCode>();

    // Shift 中に押されていて、まだ離されていないキー。離されるまで建機操作に使わない。
    private readonly HashSet<KeyCode> suppressedKeys = new HashSet<KeyCode>();

    private Tb20eLeverController lever;
    private bool applicationFocused = true;

    /// <summary>
    /// Play 開始時に、Tb20eLeverController を持つ機体すべてへこの部品を付ける。
    /// シーンを書き換えずに両シーンで使うため（Tb20eCameraController と同じ方式）。
    /// </summary>
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void AttachToLeverControllers()
    {
        foreach (var controller in FindObjectsOfType<Tb20eLeverController>())
        {
            if (controller.GetComponent<Tb20eKeyboardLever>() == null)
            {
                controller.gameObject.AddComponent<Tb20eKeyboardLever>();
            }
        }
    }

    private void Awake()
    {
        lever = GetComponent<Tb20eLeverController>();
    }

    private void OnEnable()
    {
        // 有効にした時点で押されているキーは、一度離されるまで使わない（押しっぱなしでの誤発進を防ぐ）。
        MarkHeldKeysSuppressed();
    }

    private void OnDisable()
    {
        suppressedKeys.Clear();
        if (lever != null) lever.SubmitKeyboardLevers(0.0f, 0.0f, 0.0f, 0.0f);
    }

    private void OnApplicationFocus(bool focused)
    {
        applicationFocused = focused;
        if (!focused)
        {
            // フォーカスを失うと KeyUp が届かず、押したままに見える恐れがあるので、すぐ中立へ戻す。
            suppressedKeys.Clear();
            if (lever != null) lever.SubmitKeyboardLevers(0.0f, 0.0f, 0.0f, 0.0f);
        }
        else
        {
            // 戻った時に押されているキーは、離されるまで使わない。
            MarkHeldKeysSuppressed();
        }
    }

    // Shift の押し下げを取りこぼさないよう、押下の追跡は毎フレーム行う。
    private void Update()
    {
        TrackSuppressedKeys();
    }

    private void FixedUpdate()
    {
        TrackSuppressedKeys();
        if (lever == null) return;

        // 1. フォーカスがない間、Shift 中、ROS 指令が届いている間は、キーを使わない。
        //    ROS 指令が届いている間は何も渡さず、ROS の指令をそのまま通す。
        if (lever.HasRecentRosCommand()) return;

        if (!applicationFocused || Tb20eKeyInput.IsShiftHeld())
        {
            lever.SubmitKeyboardLevers(0.0f, 0.0f, 0.0f, 0.0f);
            return;
        }

        // 2. 押されているキーから、軸ごとのレバー量を決めて渡す（離していれば 0 を渡し、中立保持にする）。
        lever.SubmitKeyboardLevers(
            AxisValue(boomUpKey, boomDownKey),
            AxisValue(armInKey, armOutKey),
            AxisValue(bucketScoopKey, bucketDumpKey),
            AxisValue(swingLeftKey, swingRightKey));
    }

    /// <summary>
    /// 正負のキーから軸のレバー量を返す。正だけ押せば +leverPercent、負だけなら -leverPercent、
    /// 両方または無し、あるいは Shift 中に押されたキーだけなら 0。
    /// </summary>
    private float AxisValue(KeyCode positiveKey, KeyCode negativeKey)
    {
        bool positive = IsUsable(positiveKey);
        bool negative = IsUsable(negativeKey);
        if (positive == negative) return 0.0f;
        return positive ? leverPercent : -leverPercent;
    }

    /// <summary>キーが押されていて、かつ Shift 中の押下として止められていなければ true。</summary>
    private bool IsUsable(KeyCode key)
    {
        return Tb20eKeyInput.GetKey(key) && !suppressedKeys.Contains(key);
    }

    /// <summary>
    /// Shift 中に押されているキーを「止める」一覧へ入れ、離されたキーを一覧から外す。
    /// 一覧にあるキーは、離されるまで建機操作に使わない。
    /// </summary>
    private void TrackSuppressedKeys()
    {
        CollectOperationKeys();
        bool shiftHeld = Tb20eKeyInput.IsShiftHeld();
        foreach (var key in operationKeys)
        {
            if (!Tb20eKeyInput.GetKey(key)) suppressedKeys.Remove(key);
            else if (shiftHeld) suppressedKeys.Add(key);
        }
    }

    private void MarkHeldKeysSuppressed()
    {
        CollectOperationKeys();
        foreach (var key in operationKeys)
        {
            if (Tb20eKeyInput.GetKey(key)) suppressedKeys.Add(key);
        }
    }

    // Inspector でキーを変えても追跡対象が古くならないよう、毎回一覧を作り直す。
    private void CollectOperationKeys()
    {
        operationKeys.Clear();
        operationKeys.Add(armOutKey);
        operationKeys.Add(armInKey);
        operationKeys.Add(swingLeftKey);
        operationKeys.Add(swingRightKey);
        operationKeys.Add(boomDownKey);
        operationKeys.Add(boomUpKey);
        operationKeys.Add(bucketScoopKey);
        operationKeys.Add(bucketDumpKey);
    }
}
