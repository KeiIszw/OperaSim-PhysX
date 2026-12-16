// TB20e のキーボード操作（Tb20eKeyboardLever・Tb20eCameraController）が共有する、キー状態の読み取り口。
//
// 目的: 通常は Input.GetKey をそのまま使い、自動試験（Tb20eKeyboardTest）だけがキー状態を差し替えられるようにする。
//       xdotool で Unity のウィンドウへキーを送る方法は、ウィンドウのフォーカスや配置に左右されるため採らなかった。
// 使い方: キーの状態は Tb20eKeyInput.GetKey(KeyCode) で読む。試験は Reader へ関数を入れ、終わったら Input.GetKey に戻す。
// 副作用: なし。Play 開始のたびに Reader を Input.GetKey へ戻す（Domain Reload を切っていても試験の差し替えが残らないようにする）。
using System;
using UnityEngine;

public static class Tb20eKeyInput
{
    /// <summary>キーが押されているかを返す関数。既定は旧 Input Manager の Input.GetKey。</summary>
    public static Func<KeyCode, bool> Reader = Input.GetKey;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
    static void ResetReader()
    {
        Reader = Input.GetKey;
    }

    /// <summary>指定キーが押されている間 true。</summary>
    public static bool GetKey(KeyCode key)
    {
        return Reader(key);
    }

    /// <summary>左右どちらかの Shift が押されている間 true。視点移動と建機操作の切り替えに使う。</summary>
    public static bool IsShiftHeld()
    {
        return Reader(KeyCode.LeftShift) || Reader(KeyCode.RightShift);
    }
}
