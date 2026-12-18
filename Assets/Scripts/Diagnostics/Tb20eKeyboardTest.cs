// TB20e のキーボード操作（Tb20eKeyboardLever）と視点移動の Shift 併用（Tb20eCameraController）を確かめる自動試験。
//
// 目的: 実際にキーを押さなくても、Tb20eKeyInput.Reader へ押下状態を注入して、次の挙動を実測で確認する。
//       a. 各キーで対応する軸が動く向きと量   b. 離すと中立に戻り、保持（無操作ドリフトなし）
//       c. Shift+WASDQE で視点移動、Shift+IJKL で両視点（1/2切替）の角度回転ができ建機は動かない／Shift なしでは視点が動かない（ピッチ上限あり）
//       d. Shift+W / Shift+I / Shift+J 中に Shift だけ離しても建機が動かない（キーを離して押し直すと動く）
//       e. ROS のレバー指令が届いている間はキーが効かず、止めて 0.2 s 後から効く（"_ros" ラベルでは実際の ROS も使う）
//       f. 同じ軸の正負同時押しで 0、別軸の同時押し、フォーカス喪失・部品の無効化で全軸 0
// 起動: エディタの Tb20eKeyboardTestRunner が <一時フォルダ>/tb20e_unity_bridge/keyboard_test_request に
//       ラベルを書いてから Play を始めると、シーン読込後にこの部品が自動で作られる。要求ファイルがなければ何もしない。
//       ラベルに "_ros" を含むと、最後に実際の ROS 指令を待つ段（e_ros）を加える。この段は、別プロセスから
//       ブーム topic へ 0.0 を送る前提で、keyboard_test_ros_window ファイルが現れてから 3 s 間を ROS 区間として記録する。
// 出力: <一時フォルダ>/tb20e_unity_bridge/keyboard_test_<ラベル>.txt（実測値と判定）。終了時に keyboard_test_done を書く。
// 注意: ROS 受信を模した指令は、Tb20eLeverController の OnLeverCommand をリフレクションで呼んで作る
//       （本物の ROS を使わなくても同じ経路を通る）。試験後は Tb20eKeyInput.Reader を Input.GetKey に戻す。
using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Reflection;
using System.Text;
using RosMessageTypes.Std;
using UnityEngine;

public class Tb20eKeyboardTest : MonoBehaviour
{
    static readonly string BridgeDir = Path.Combine(Path.GetTempPath(), "tb20e_unity_bridge");
    static string RequestPath => Path.Combine(BridgeDir, "keyboard_test_request");
    static string DonePath => Path.Combine(BridgeDir, "keyboard_test_done");
    static string RosWindowPath => Path.Combine(BridgeDir, "keyboard_test_ros_window");

    // キーを押す時間と、離した後に見る時間 [s]。
    const float PressSeconds = 1.0f;
    const float ReleaseObserveSeconds = 1.0f;
    // 無操作ドリフト（b）を見る時間 [s]。
    const float IdleSeconds = 3.0f;
    // 「動いた」とみなす最小の角度変化 [deg]。物理の揺れ（中立保持の微小なたわみ）より十分大きく取る。
    const float MovedDegrees = 2.0f;
    // 「動かなかった」とみなす最大の角度変化 [deg]。
    const float StillDegrees = 0.3f;
    // 視点が「動いた」とみなす最小の移動量 [m]。自由視点の速度 10 m/s を 0.5 s で 5 m 程度。
    const float CameraMovedMeters = 0.5f;
    const float CameraStillMeters = 0.001f;

    string label;
    Tb20eLeverController lever;
    Tb20eKeyboardLever keyboard;
    Tb20eCameraController cameraController;
    Transform tip;
    Transform swingBody;
    readonly HashSet<KeyCode> pressed = new HashSet<KeyCode>();
    readonly StringBuilder report = new StringBuilder();
    int failures;

    // 軸の並び: 0=boom 1=arm 2=bucket 3=swing
    static readonly string[] AxisNames = { "boom", "arm", "bucket", "swing" };

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void CreateIfRequested()
    {
        if (!File.Exists(RequestPath)) return;
        var requestedLabel = File.ReadAllText(RequestPath).Trim();
        File.Delete(RequestPath);
        if (string.IsNullOrEmpty(requestedLabel)) requestedLabel = "run";
        new GameObject("Tb20eKeyboardTest").AddComponent<Tb20eKeyboardTest>().label = requestedLabel;
    }

    void Start()
    {
        Tb20eKeyInput.Reader = key => pressed.Contains(key);
        lever = FindObjectOfType<Tb20eLeverController>();
        keyboard = lever.GetComponent<Tb20eKeyboardLever>();
        cameraController = FindObjectOfType<Tb20eCameraController>();
        tip = FindDeep(lever.transform, "Tip");
        swingBody = lever.swing.targetArticulationBody.transform;
        StartCoroutine(Run());
    }

    void OnDestroy()
    {
        Tb20eKeyInput.Reader = Input.GetKey;
    }

    IEnumerator Run()
    {
        Log($"label={label} scene={UnityEngine.SceneManagement.SceneManager.GetActiveScene().name}");
        Log($"keyboardLever={(keyboard != null)} cameraController={(cameraController != null)} tip={(tip != null)}");
        Log($"commandTimeoutSeconds={lever.commandTimeoutSeconds}");
        yield return new WaitForSeconds(2.0f);

        // a, b: 各キーを 1 s 押し、離した後の保持を見る。
        Log("== a/b: キー別の動き ==");
        var keyOrder = new[]
        {
            KeyCode.W, KeyCode.S, KeyCode.A, KeyCode.D, KeyCode.I, KeyCode.K, KeyCode.J, KeyCode.L
        };
        foreach (var key in keyOrder)
        {
            yield return PressAndObserve(key);
        }

        Log("== b: 無操作ドリフト（キーなし）==");
        var idleStart = Snapshot();
        yield return new WaitForSeconds(IdleSeconds);
        var idleEnd = Snapshot();
        for (int axis = 0; axis < 4; axis++)
        {
            float delta = idleEnd.angles[axis] - idleStart.angles[axis];
            Check($"idle drift {AxisNames[axis]} {IdleSeconds}s", Mathf.Abs(delta) <= StillDegrees, $"delta={delta:F3}deg");
        }

        yield return CameraTests();
        yield return ShiftReleaseTests();
        yield return RosTests();
        yield return MiscTests();
        if (label.Contains("_ros")) yield return RealRosTest();

        Finish();
    }

    /// <summary>キーを PressSeconds 押し、離して ReleaseObserveSeconds 観察して、各軸の変化量を記録・判定する。</summary>
    IEnumerator PressAndObserve(KeyCode key)
    {
        var before = Snapshot();
        pressed.Add(key);
        yield return new WaitForSeconds(PressSeconds);
        var during = Snapshot();
        pressed.Remove(key);
        yield return new WaitForSeconds(ReleaseObserveSeconds);
        var after = Snapshot();

        var line = new StringBuilder($"key {key}: 押下中の変化[deg] ");
        for (int axis = 0; axis < 4; axis++)
        {
            line.Append($"{AxisNames[axis]}={during.angles[axis] - before.angles[axis]:+0.00;-0.00;0.00} ");
        }
        line.Append($"| 離した後 {ReleaseObserveSeconds}s の変化[deg] ");
        for (int axis = 0; axis < 4; axis++)
        {
            line.Append($"{AxisNames[axis]}={after.angles[axis] - during.angles[axis]:+0.00;-0.00;0.00} ");
        }
        line.Append($"| 刃先Δ(x,y,z)=({(during.tip - before.tip).x:F2},{(during.tip - before.tip).y:F2},{(during.tip - before.tip).z:F2}) ");
        line.Append($"刃先の旋回体からの水平距離Δ={during.reach - before.reach:+0.00;-0.00}m 旋回体yawΔ={Mathf.DeltaAngle(before.swingYaw, during.swingYaw):+0.0;-0.0}deg "
            + $"前方向の回転（上から見て時計回りが正）={Vector3.SignedAngle(before.forward, during.forward, Vector3.up):+0.0;-0.0}deg");
        Log(line.ToString());

        // 押した軸が動いたこと、ほかの軸が動いていないこと、離した後に動き続けない（保持）ことを判定する。
        // ブーム・アーム・バケットは関節端に当たると動かないので、動かない場合は判定せず記録だけ残す。
        int pressedAxis = AxisOf(key);
        float moved = during.angles[pressedAxis] - before.angles[pressedAxis];
        Log($"  -> {key} は {AxisNames[pressedAxis]} 軸を {moved:+0.00;-0.00}deg 動かした（関節角の増減）");
        Check($"key {key} moves {AxisNames[pressedAxis]}", Mathf.Abs(moved) >= MovedDegrees, $"moved={moved:F2}deg");
        for (int axis = 0; axis < 4; axis++)
        {
            float afterDrift = after.angles[axis] - during.angles[axis];
            Check($"key {key} release hold {AxisNames[axis]}", Mathf.Abs(afterDrift) <= 0.6f,
                $"release drift={afterDrift:F3}deg（惰性で止まるまでの分を含む）");
        }
    }

    /// <summary>キーに対応する軸（0=boom 1=arm 2=bucket 3=swing）。</summary>
    static int AxisOf(KeyCode key)
    {
        switch (key)
        {
            case KeyCode.I: case KeyCode.K: return 0;
            case KeyCode.W: case KeyCode.S: return 1;
            case KeyCode.J: case KeyCode.L: return 2;
            default: return 3;
        }
    }

    /// <summary>c: Shift なしでは視点が動かず、Shift+WASDQE で視点が動き建機は動かない。</summary>
    IEnumerator CameraTests()
    {
        Log("== c: 視点移動と Shift ==");
        if (cameraController == null)
        {
            Check("camera controller present", false, "Tb20eCameraController が見つからない");
            yield break;
        }
        var camTransform = cameraController.transform;
        var keys = new[] { KeyCode.W, KeyCode.A, KeyCode.S, KeyCode.D, KeyCode.Q, KeyCode.E };
        foreach (var key in keys)
        {
            // Shift なし: 視点は動かない（建機は動く）。
            var cam0 = camTransform.position;
            pressed.Add(key);
            yield return new WaitForSeconds(0.5f);
            pressed.Remove(key);
            float noShiftMoved = Vector3.Distance(cam0, camTransform.position);
            Check($"camera no-shift {key} still", noShiftMoved <= CameraStillMeters, $"moved={noShiftMoved:F4}m");
            yield return new WaitForSeconds(1.0f);
            ResetMachineObservation();
        }
        foreach (var key in keys)
        {
            // Shift あり: 視点が動き、建機は動かない。
            var cam0 = camTransform.position;
            var machine0 = Snapshot();
            pressed.Add(KeyCode.LeftShift);
            yield return new WaitForSeconds(0.1f);
            pressed.Add(key);
            yield return new WaitForSeconds(0.5f);
            pressed.Remove(key);
            pressed.Remove(KeyCode.LeftShift);
            float shiftMoved = Vector3.Distance(cam0, camTransform.position);
            var machine1 = Snapshot();
            float maxMachine = MaxAngleChange(machine0, machine1);
            Check($"camera shift+{key} moves", shiftMoved >= CameraMovedMeters, $"moved={shiftMoved:F3}m");
            Check($"machine shift+{key} still", maxMachine <= StillDegrees, $"maxAxisΔ={maxMachine:F3}deg");
            yield return new WaitForSeconds(0.5f);
            ResetMachineObservation();
        }
        // Shift 速度は boostMultiplier 廃止後、1 倍のまま: 0.5 s あたりの移動量が 5 m 前後であること。
        var cam1 = camTransform.position;
        pressed.Add(KeyCode.RightShift);
        pressed.Add(KeyCode.W);
        yield return new WaitForSeconds(0.5f);
        pressed.Remove(KeyCode.W);
        pressed.Remove(KeyCode.RightShift);
        float rightShiftMoved = Vector3.Distance(cam1, camTransform.position);
        Log($"RightShift+W 0.5s 視点移動={rightShiftMoved:F3}m（freeMoveSpeed={cameraController.freeMoveSpeed}m/s なら約{cameraController.freeMoveSpeed * 0.5f:F1}m、加速なし）");
        Check("camera RightShift+W moves without boost", rightShiftMoved >= CameraMovedMeters
            && rightShiftMoved <= cameraController.freeMoveSpeed * 0.5f * 1.6f, $"moved={rightShiftMoved:F3}m");
        yield return new WaitForSeconds(0.5f);

        // Shift なしの I/K/J/L では視点角度が変わらないこと。
        var lookKeys = new[] { KeyCode.I, KeyCode.K, KeyCode.J, KeyCode.L };
        foreach (var key in lookKeys)
        {
            var rot0 = camTransform.rotation;
            pressed.Add(key);
            yield return new WaitForSeconds(0.3f);
            pressed.Remove(key);
            float noShiftDeg = Quaternion.Angle(rot0, camTransform.rotation);
            Check($"camera no-shift {key} rotation still", noShiftDeg <= 0.1f, $"rotΔ={noShiftDeg:F3}deg");
            yield return new WaitForSeconds(0.3f);
        }
        // ブーム上限・バケットを戻すため K を少し押してから確認する（次の Shift+I 等の誤動作防止のため待機も挟む）。
        pressed.Add(KeyCode.K);
        yield return new WaitForSeconds(0.4f);
        pressed.Remove(KeyCode.K);
        yield return new WaitForSeconds(0.5f);

        // 自由視点（2）および運転席視点（1）の双方で Shift+I/K/J/L により角度が変わり、建機が動かないこと。
        yield return CheckShiftLookInView("free", camTransform);

        pressed.Add(KeyCode.Alpha1);
        yield return new WaitForSeconds(0.1f);
        pressed.Remove(KeyCode.Alpha1);
        yield return new WaitForSeconds(0.1f);
        yield return CheckShiftLookInView("driver", camTransform);

        // 自由視点へ戻し、ピッチ上限（±89°付近で反転しない）を確認する。
        pressed.Add(KeyCode.Alpha2);
        yield return new WaitForSeconds(0.1f);
        pressed.Remove(KeyCode.Alpha2);
        yield return new WaitForSeconds(0.1f);

        pressed.Add(KeyCode.LeftShift);
        pressed.Add(KeyCode.I);
        yield return new WaitForSeconds(2.5f);
        pressed.Remove(KeyCode.I);
        float upDot = camTransform.forward.y;
        float upUpY = camTransform.up.y;
        Check("camera pitch up clamp no flip", upDot > 0.98f && upUpY > 0.0f, $"forward.y={upDot:F4} up.y={upUpY:F4}");

        pressed.Add(KeyCode.K);
        yield return new WaitForSeconds(3.0f);
        pressed.Remove(KeyCode.K);
        float downDot = camTransform.forward.y;
        float downUpY = camTransform.up.y;
        Check("camera pitch down clamp no flip", downDot < -0.98f && downUpY > 0.0f, $"forward.y={downDot:F4} up.y={downUpY:F4}");

        // 水平付近へ戻しておく。
        pressed.Add(KeyCode.I);
        yield return new WaitForSeconds(1.0f);
        pressed.Remove(KeyCode.I);
        pressed.Remove(KeyCode.LeftShift);
        yield return new WaitForSeconds(0.3f);
    }

    /// <summary>現在の視点で Shift+I/K/J/L により意図した向きへ視点が回転し、建機が動かないことを確認する。</summary>
    IEnumerator CheckShiftLookInView(string viewName, Transform camTransform)
    {
        var lookSpecs = new (KeyCode key, string dir, float expectedSign)[]
        {
            (KeyCode.I, "pitch_up", 1.0f),
            (KeyCode.K, "pitch_down", -1.0f),
            (KeyCode.J, "yaw_left", -1.0f),
            (KeyCode.L, "yaw_right", 1.0f),
        };
        foreach (var (key, dir, sign) in lookSpecs)
        {
            var rot0 = camTransform.rotation;
            var fwd0 = camTransform.forward;
            var machine0 = Snapshot();
            pressed.Add(KeyCode.LeftShift);
            yield return new WaitForSeconds(0.05f);
            pressed.Add(key);
            yield return new WaitForSeconds(0.4f);
            pressed.Remove(key);
            pressed.Remove(KeyCode.LeftShift);
            var fwd1 = camTransform.forward;
            float angleDeg = Quaternion.Angle(rot0, camTransform.rotation);
            float dirDelta = dir.StartsWith("pitch")
                ? (fwd1.y - fwd0.y)
                : Vector3.SignedAngle(Vector3.ProjectOnPlane(fwd0, Vector3.up), Vector3.ProjectOnPlane(fwd1, Vector3.up), Vector3.up);
            var machine1 = Snapshot();
            float maxMachine = MaxAngleChange(machine0, machine1);
            Check($"camera {viewName} shift+{key} ({dir}) rotates", angleDeg >= 10.0f && dirDelta * sign > 0.0f,
                $"angleΔ={angleDeg:F2}deg dirDelta={dirDelta:F3}");
            Check($"machine {viewName} shift+{key} still", maxMachine <= StillDegrees, $"maxAxisΔ={maxMachine:F3}deg");
            yield return new WaitForSeconds(0.2f);
        }
    }

    /// <summary>d: Shift 中に押されたキーは、離すまで建機操作に使わない。</summary>
    IEnumerator ShiftReleaseTests()
    {
        Log("== d: Shift 解除での誤発進防止 ==");
        yield return new WaitForSeconds(1.0f);
        // d1: Shift を先に押し、W を押し、Shift だけ離して W を押し続ける。
        var before = Snapshot();
        pressed.Add(KeyCode.LeftShift);
        yield return new WaitForSeconds(0.1f);
        pressed.Add(KeyCode.W);
        yield return new WaitForSeconds(0.5f);
        pressed.Remove(KeyCode.LeftShift);
        yield return new WaitForSeconds(1.0f);
        var afterShiftRelease = Snapshot();
        float armMoved = afterShiftRelease.angles[1] - before.angles[1];
        Check("d1 Shift+W then release Shift: arm still", Mathf.Abs(armMoved) <= StillDegrees, $"armΔ={armMoved:F3}deg");
        // W を離して押し直すと動く。
        pressed.Remove(KeyCode.W);
        yield return new WaitForSeconds(0.2f);
        pressed.Add(KeyCode.W);
        yield return new WaitForSeconds(0.8f);
        pressed.Remove(KeyCode.W);
        var afterRepress = Snapshot();
        float armMoved2 = afterRepress.angles[1] - afterShiftRelease.angles[1];
        Check("d1 W re-press after release: arm moves", Mathf.Abs(armMoved2) >= MovedDegrees, $"armΔ={armMoved2:F3}deg");
        yield return new WaitForSeconds(1.0f);

        // d2: W を先に押して動かし、そのあと Shift を押す → 建機は止まる。Shift を離しても W を離すまで動かない。
        pressed.Add(KeyCode.W);
        yield return new WaitForSeconds(0.5f);
        var movingStart = Snapshot();
        pressed.Add(KeyCode.LeftShift);
        yield return new WaitForSeconds(0.3f);
        var shiftStart = Snapshot();
        yield return new WaitForSeconds(0.7f);
        var shiftEnd = Snapshot();
        float armDuringShift = shiftEnd.angles[1] - shiftStart.angles[1];
        Check("d2 W then Shift: arm stops during Shift", Mathf.Abs(armDuringShift) <= StillDegrees, $"armΔ(0.3s後から0.7s)={armDuringShift:F3}deg");
        pressed.Remove(KeyCode.LeftShift);
        yield return new WaitForSeconds(1.0f);
        var afterShift = Snapshot();
        float armAfterShift = afterShift.angles[1] - shiftEnd.angles[1];
        Check("d2 Shift release while W held: arm still", Mathf.Abs(armAfterShift) <= StillDegrees, $"armΔ={armAfterShift:F3}deg");
        pressed.Remove(KeyCode.W);
        yield return new WaitForSeconds(1.0f);

        // d3: Shift+I のあと Shift だけ離して I を押し続けてもブームは動かず、I を離して押し直すと動く。
        before = Snapshot();
        pressed.Add(KeyCode.LeftShift);
        yield return new WaitForSeconds(0.05f);
        pressed.Add(KeyCode.I);
        yield return new WaitForSeconds(0.4f);
        pressed.Remove(KeyCode.LeftShift);
        yield return new WaitForSeconds(0.8f);
        var afterIRelease = Snapshot();
        float boomHeld = afterIRelease.angles[0] - before.angles[0];
        Check("d3 Shift+I then release Shift: boom still", Mathf.Abs(boomHeld) <= StillDegrees, $"boomΔ={boomHeld:F3}deg");
        pressed.Remove(KeyCode.I);
        yield return new WaitForSeconds(0.2f);
        pressed.Add(KeyCode.I);
        yield return new WaitForSeconds(0.8f);
        pressed.Remove(KeyCode.I);
        float boomRepress = Snapshot().angles[0] - afterIRelease.angles[0];
        Check("d3 I re-press after release: boom moves", Mathf.Abs(boomRepress) >= MovedDegrees, $"boomΔ={boomRepress:F3}deg");
        pressed.Add(KeyCode.K);
        yield return new WaitForSeconds(0.8f);
        pressed.Remove(KeyCode.K);
        yield return new WaitForSeconds(0.5f);

        // d4: Shift+J のあと Shift だけ離して J を押し続けてもバケットは動かず、J を離して押し直すと動く。
        before = Snapshot();
        pressed.Add(KeyCode.LeftShift);
        yield return new WaitForSeconds(0.05f);
        pressed.Add(KeyCode.J);
        yield return new WaitForSeconds(0.4f);
        pressed.Remove(KeyCode.LeftShift);
        yield return new WaitForSeconds(0.8f);
        var afterJRelease = Snapshot();
        float bucketHeld = afterJRelease.angles[2] - before.angles[2];
        Check("d4 Shift+J then release Shift: bucket still", Mathf.Abs(bucketHeld) <= StillDegrees, $"bucketΔ={bucketHeld:F3}deg");
        pressed.Remove(KeyCode.J);
        yield return new WaitForSeconds(0.2f);
        pressed.Add(KeyCode.J);
        yield return new WaitForSeconds(0.8f);
        pressed.Remove(KeyCode.J);
        float bucketRepress = Snapshot().angles[2] - afterJRelease.angles[2];
        Check("d4 J re-press after release: bucket moves", Mathf.Abs(bucketRepress) >= MovedDegrees, $"bucketΔ={bucketRepress:F3}deg");
        yield return new WaitForSeconds(0.5f);
    }

    /// <summary>e: ROS のレバー指令が届いている間はキーが効かず、止めて timeout 後からキーが効く（OnLeverCommand を直接呼んで模擬）。</summary>
    IEnumerator RosTests()
    {
        Log("== e: ROS 指令との優先（OnLeverCommand 呼び出しで模擬）==");
        // ブームへ 0.0 を物理更新ごとに送りながら、I（ブーム下げ）と W（アーム）を押し続ける。
        var before = Snapshot();
        pressed.Add(KeyCode.I);
        pressed.Add(KeyCode.W);
        float rosEnd = Time.time + 1.5f;
        while (Time.time < rosEnd)
        {
            InjectRos(lever.boom, 0.0);
            yield return new WaitForFixedUpdate();
        }
        var during = Snapshot();
        float boomDuring = during.angles[0] - before.angles[0];
        float armDuring = during.angles[1] - before.angles[1];
        Check("e ROS boom=0 active: boom ignores I", Mathf.Abs(boomDuring) <= StillDegrees, $"boomΔ={boomDuring:F3}deg");
        Check("e ROS boom=0 active: arm ignores W (all axes disabled)", Mathf.Abs(armDuring) <= StillDegrees, $"armΔ={armDuring:F3}deg");

        // ROS を止め、止めた時刻から keyboard 入力が最新レバーに現れるまでの時間を測る。
        float lastRos = Time.time;
        float keyboardStartedAt = -1;
        float observeEnd = Time.time + 1.0f;
        while (Time.time < observeEnd)
        {
            yield return new WaitForFixedUpdate();
            if (keyboardStartedAt < 0 && Mathf.Abs(lever.boom.latestLeverInput) > 1.0f) keyboardStartedAt = Time.time - lastRos;
        }
        pressed.Remove(KeyCode.I);
        pressed.Remove(KeyCode.W);
        var after = Snapshot();
        float boomAfter = after.angles[0] - during.angles[0];
        Log($"ROS 停止から キー入力が効き始めるまで={keyboardStartedAt:F3}s（commandTimeoutSeconds={lever.commandTimeoutSeconds}、物理更新 {Time.fixedDeltaTime}s 刻み）");
        Check("e after ROS timeout: keyboard resumes", keyboardStartedAt >= lever.commandTimeoutSeconds - 0.05f
            && keyboardStartedAt <= lever.commandTimeoutSeconds + 0.1f, $"resumeAfter={keyboardStartedAt:F3}s");
        Check("e after ROS timeout: boom moves", Mathf.Abs(boomAfter) >= MovedDegrees, $"boomΔ={boomAfter:F3}deg");
        yield return new WaitForSeconds(1.0f);

        // ROS の指令が非ゼロ（ブーム下げ）の時は、ROS の指令どおりに動き、キーで上書きしない。
        before = Snapshot();
        pressed.Add(KeyCode.K); // ブーム上げ（ROS と逆向き）
        rosEnd = Time.time + 1.0f;
        while (Time.time < rosEnd)
        {
            InjectRos(lever.boom, -50.0);
            yield return new WaitForFixedUpdate();
        }
        pressed.Remove(KeyCode.K);
        after = Snapshot();
        float boomRos = after.angles[0] - before.angles[0];
        Log($"ROS boom=-50 を 1s 送りながら K を押した: boomΔ={boomRos:+0.00;-0.00}deg（ROS の向き＝ブーム下げ側のはず）");
        Check("e ROS boom=-50 moves boom down despite K", boomRos >= MovedDegrees, $"boomΔ={boomRos:F3}deg");
        yield return new WaitForSeconds(1.5f);
    }

    /// <summary>f: 同じ軸の正負同時押し、別軸の同時押し、フォーカス喪失、部品の無効化。</summary>
    IEnumerator MiscTests()
    {
        Log("== f: 同時押し・フォーカス喪失・無効化 ==");
        yield return new WaitForSeconds(0.5f);
        // f1: 同じ軸の正負同時押し → 0。
        var before = Snapshot();
        pressed.Add(KeyCode.W);
        pressed.Add(KeyCode.S);
        yield return new WaitForSeconds(0.8f);
        pressed.Remove(KeyCode.W);
        pressed.Remove(KeyCode.S);
        float armBoth = Snapshot().angles[1] - before.angles[1];
        Check("f1 W+S same axis: arm 0", Mathf.Abs(armBoth) <= StillDegrees, $"armΔ={armBoth:F3}deg");
        yield return new WaitForSeconds(0.5f);

        // f2: 別軸の同時押し（W アーム + A 旋回 + J バケット）。
        before = Snapshot();
        pressed.Add(KeyCode.W);
        pressed.Add(KeyCode.A);
        pressed.Add(KeyCode.J);
        yield return new WaitForSeconds(0.8f);
        pressed.Remove(KeyCode.W);
        pressed.Remove(KeyCode.A);
        pressed.Remove(KeyCode.J);
        var after = Snapshot();
        Check("f2 W+A+J simultaneous: arm", Mathf.Abs(after.angles[1] - before.angles[1]) >= MovedDegrees, $"armΔ={after.angles[1] - before.angles[1]:F2}deg");
        Check("f2 W+A+J simultaneous: swing", Mathf.Abs(after.angles[3] - before.angles[3]) >= MovedDegrees, $"swingΔ={after.angles[3] - before.angles[3]:F2}deg");
        Check("f2 W+A+J simultaneous: bucket", Mathf.Abs(after.angles[2] - before.angles[2]) >= MovedDegrees, $"bucketΔ={after.angles[2] - before.angles[2]:F2}deg");
        yield return new WaitForSeconds(1.0f);

        // f3: フォーカスを失ったら、押したままでも全軸 0。
        pressed.Add(KeyCode.W);
        yield return new WaitForSeconds(0.4f);
        float leverBeforeFocusLoss = lever.arm.latestLeverInput;
        keyboard.SendMessage("OnApplicationFocus", false);
        yield return new WaitForFixedUpdate();
        yield return new WaitForFixedUpdate();
        float leverAfterFocusLoss = lever.arm.latestLeverInput;
        var focusLost = Snapshot();
        yield return new WaitForSeconds(0.8f);
        float armFocusLost = Snapshot().angles[1] - focusLost.angles[1];
        Log($"フォーカス喪失: 直前のアームレバー={leverBeforeFocusLoss:F0}% 直後={leverAfterFocusLoss:F0}%、喪失後 0.8s のアーム変化={armFocusLost:F3}deg");
        Check("f3 focus lost: arm lever 0", Mathf.Abs(leverAfterFocusLoss) < 0.01f && Mathf.Abs(leverBeforeFocusLoss) > 1f, $"before={leverBeforeFocusLoss} after={leverAfterFocusLoss}");
        Check("f3 focus lost: arm still", Mathf.Abs(armFocusLost) <= StillDegrees, $"armΔ={armFocusLost:F3}deg");
        keyboard.SendMessage("OnApplicationFocus", true);
        yield return new WaitForSeconds(0.4f);
        float leverAfterFocusBack = lever.arm.latestLeverInput;
        Check("f3 focus back with W held: still ignored", Mathf.Abs(leverAfterFocusBack) < 0.01f, $"lever={leverAfterFocusBack}");
        pressed.Remove(KeyCode.W);
        yield return new WaitForSeconds(0.3f);
        pressed.Add(KeyCode.W);
        yield return new WaitForSeconds(0.4f);
        Check("f3 W re-press after focus back: works", Mathf.Abs(lever.arm.latestLeverInput) > 1f, $"lever={lever.arm.latestLeverInput}");
        pressed.Remove(KeyCode.W);
        yield return new WaitForSeconds(0.5f);

        // f4: 部品を無効化したら、押していても全軸 0。
        pressed.Add(KeyCode.W);
        yield return new WaitForSeconds(0.4f);
        float leverBeforeDisable = lever.arm.latestLeverInput;
        keyboard.enabled = false;
        yield return new WaitForFixedUpdate();
        yield return new WaitForFixedUpdate();
        float leverAfterDisable = lever.arm.latestLeverInput;
        var disabled = Snapshot();
        yield return new WaitForSeconds(0.8f);
        float armDisabled = Snapshot().angles[1] - disabled.angles[1];
        Log($"部品無効化: 直前のアームレバー={leverBeforeDisable:F0}% 直後={leverAfterDisable:F0}%、無効化後 0.8s のアーム変化={armDisabled:F3}deg");
        Check("f4 disabled: arm lever 0", Mathf.Abs(leverAfterDisable) < 0.01f && Mathf.Abs(leverBeforeDisable) > 1f, $"before={leverBeforeDisable} after={leverAfterDisable}");
        Check("f4 disabled: arm still", Mathf.Abs(armDisabled) <= StillDegrees, $"armΔ={armDisabled:F3}deg");
        keyboard.enabled = true;
        pressed.Remove(KeyCode.W);
        yield return new WaitForSeconds(0.5f);
    }

    /// <summary>
    /// 実際の ROS を使う段。別プロセスがブーム topic へ 0.0 を送る区間（keyboard_test_ros_window ファイルが現れてから 3 s）を挟み、
    /// I（ブーム下げ）を押し続けたまま、0.1 s ごとのブーム角を記録する。
    /// </summary>
    IEnumerator RealRosTest()
    {
        Log("== e_ros: 実際の ROS 指令（別プロセスから 0.0 を連続送信）==");
        if (File.Exists(RosWindowPath)) File.Delete(RosWindowPath);
        pressed.Add(KeyCode.K); // まずブームを上限へ戻す
        yield return new WaitForSeconds(2.0f);
        pressed.Remove(KeyCode.K);
        yield return new WaitForSeconds(0.5f);
        Log("e_ros: 準備完了（keyboard_test_ready を書く）");
        File.WriteAllText(Path.Combine(BridgeDir, "keyboard_test_ready"), "ready");
        // 外部が keyboard_test_ros_window を作るまで待つ（最大 60 s）。
        float waitEnd = Time.realtimeSinceStartup + 60.0f;
        while (!File.Exists(RosWindowPath) && Time.realtimeSinceStartup < waitEnd) yield return null;
        // I を押し続けて 10 s、0.1 s ごとに記録する。外部は ready 通知後、一定時間後に 3 s 間 publish する。
        var series = new StringBuilder("t,boom_deg,boom_lever_input,ros_recent\n");
        pressed.Add(KeyCode.I);
        float t0 = Time.time;
        float samplesEnd = t0 + 10.0f;
        while (Time.time < samplesEnd)
        {
            series.Append($"{Time.time - t0:F2},{lever.boom.targetArticulationBody.jointPosition[0] * Mathf.Rad2Deg:F3},{lever.boom.latestLeverInput:F1},{(lever.HasRecentRosCommand() ? 1 : 0)}\n");
            yield return new WaitForSeconds(0.1f);
        }
        pressed.Remove(KeyCode.I);
        File.WriteAllText(Path.Combine(BridgeDir, $"keyboard_test_{label}_ros_series.csv"), series.ToString());
        Log($"e_ros 時系列を keyboard_test_{label}_ros_series.csv に書いた");
    }

    // ---- 計測の補助 ----

    struct State
    {
        public float[] angles;
        public Vector3 tip;
        public float reach;
        public float swingYaw;
        // 旋回体の前方（ローカル -X）を水平面へ落とした向き。旋回の左右を確かめるために使う。
        public Vector3 forward;
    }

    State Snapshot()
    {
        var state = new State { angles = new float[4] };
        var axes = new[] { lever.boom, lever.arm, lever.bucket, lever.swing };
        for (int axis = 0; axis < 4; axis++)
        {
            var body = axes[axis].targetArticulationBody;
            state.angles[axis] = body != null ? body.jointPosition[0] * Mathf.Rad2Deg : float.NaN;
        }
        if (tip != null)
        {
            state.tip = tip.position;
            var horizontal = tip.position - swingBody.position;
            horizontal.y = 0;
            state.reach = horizontal.magnitude;
        }
        state.swingYaw = swingBody.eulerAngles.y;
        state.forward = Vector3.ProjectOnPlane(swingBody.TransformDirection(Vector3.left), Vector3.up);
        return state;
    }

    static float MaxAngleChange(State from, State to)
    {
        float max = 0;
        for (int axis = 0; axis < 4; axis++) max = Mathf.Max(max, Mathf.Abs(to.angles[axis] - from.angles[axis]));
        return max;
    }

    // 以前の動きが次の判定へ残らないよう、物理が落ち着くのを待つ目的の空関数（観測の基準は Snapshot で取り直す）。
    void ResetMachineObservation() { }

    /// <summary>ROS 受信を模す。Tb20eLeverController の OnLeverCommand（private）を呼ぶので、受信時刻の更新も同じ経路を通る。</summary>
    void InjectRos(Tb20eLeverController.LeverAxis axis, double value)
    {
        var method = typeof(Tb20eLeverController).GetMethod("OnLeverCommand", BindingFlags.Instance | BindingFlags.NonPublic);
        method.Invoke(lever, new object[] { axis, new Float64Msg(value) });
    }

    void Check(string name, bool ok, string detail)
    {
        if (!ok) failures++;
        Log($"[{(ok ? "PASS" : "FAIL")}] {name}: {detail}");
    }

    void Log(string line)
    {
        report.AppendLine(line);
        Debug.Log($"Tb20eKeyboardTest[{label}] {line}");
    }

    void Finish()
    {
        Log($"== 終了: failures={failures} ==");
        Directory.CreateDirectory(BridgeDir);
        File.WriteAllText(Path.Combine(BridgeDir, $"keyboard_test_{label}.txt"), report.ToString(), new UTF8Encoding(false));
        File.WriteAllText(DonePath, failures.ToString(CultureInfo.InvariantCulture));
        enabled = false;
#if UNITY_EDITOR
        // Tb20ePushTest と同じ理由（Play 終了後の待ちが動かないことがある）で、バッチモードではここで終了する。
        if (Application.isBatchMode) UnityEditor.EditorApplication.Exit(failures == 0 ? 0 : 1);
#endif
    }

    static Transform FindDeep(Transform root, string name)
    {
        foreach (var child in root.GetComponentsInChildren<Transform>(true))
        {
            if (child.name == name) return child;
        }
        return null;
    }
}
