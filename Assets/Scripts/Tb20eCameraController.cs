// TB20e シーンのカメラ操作。1キーで運転席からの一人称視点、2キーで元の自由視点に切り替える。
//
// 操作（両視点共通）: Shift を押している間だけ、W/S 前後、A/D 左右、E/Q 上下で移動し、
//                     I/K で上下（ピッチ）、J/L で左右（ヨー）に視点の角度を回す
//                     （Shift なしの WASD/IJKL は建機のキーボード操作 Tb20eKeyboardLever が使うので、視点は動かない）。
//                     マウス右ボタンを押したまま動かすと視点の向きを変える（押している間だけカーソルを隠す）。
// 運転席視点では位置・向きを旋回体（Tb20eLeverController.swing の ArticulationBody）基準で持つので、
// 旋回・走行に合わせてカメラも付いて行く。WASDQE は運転席内での目の位置の微調整、IJKL・右ドラッグは向きの調整になり、
// 1キーをもう一度押すと既定の目の位置・向きへ戻る。
//
// シーンファイルを書き換えずに使えるよう、Play開始時に Tb20eLeverController があるシーンの
// 視点カメラ（FreeFlyCamera 付き、なければ MainCamera）へ自動で付け、その FreeFlyCamera（左クリックでカーソル固定する旧操作）を止める。
using UnityEngine;

[DisallowMultipleComponent]
public class Tb20eCameraController : MonoBehaviour
{
    [Header("運転席視点（旋回体ローカル座標）")]
    [Tooltip("旋回体原点から見た運転者の目の位置 [m]。旋回体は -X が前方。座席（座面上端 y=0.73、背もたれ前面 x=0.41）に座った目の高さとして決めた。")]
    public Vector3 driverEyeOffset = new Vector3(0.30f, 1.40f, 0.0f);
    [Tooltip("運転席視点の初期の見下ろし角 [deg]。")]
    public float driverInitialPitch = 12.0f;
    [Tooltip("運転席視点での移動速度 [m/s]。")]
    public float driverMoveSpeed = 0.5f;
    [Tooltip("運転席視点の near clip [m]。キャノピーの柱で前が欠けないよう小さくする。")]
    public float driverNearClip = 0.05f;

    [Header("自由視点")]
    public float freeMoveSpeed = 10.0f;
    public float scrollSpeed = 55.0f;

    [Header("共通")]
    [Tooltip("右ドラッグ時の回転感度 [deg/マウス入力]。")]
    public float mouseSensitivity = 2.0f;
    [Tooltip("Shift+I/K/J/L で視点の角度を回す速度 [deg/s]。")]
    public float keyLookSpeed = 90.0f;
    public KeyCode driverViewKey = KeyCode.Alpha1;
    public KeyCode freeViewKey = KeyCode.Alpha2;

    // 旋回体で -X 方向が機体前方なので、その向きを向く基準回転。
    static readonly Quaternion DriverBaseRotation = Quaternion.LookRotation(Vector3.left, Vector3.up);

    Transform upperBody;
    Camera cam;
    bool driverView;
    Vector3 eyeOffset;
    float yaw;
    float pitch;
    Vector3 savedFreePosition;
    Quaternion savedFreeRotation;
    float savedNearClip;
    bool prevDriverKey;
    bool prevFreeKey;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void AttachToMainCamera()
    {
        if (FindObjectOfType<Tb20eLeverController>() == null) return;
        // SimpleScene の視点カメラは MainCamera タグが付いていないので、FreeFlyCamera を持つカメラを優先する
        // （センサー用カメラに付けないため）。見つからなければ MainCamera を使う。
        Camera target = null;
        foreach (var candidate in FindObjectsOfType<Camera>())
        {
            if (candidate.GetComponent("FreeFlyCamera") != null) { target = candidate; break; }
        }
        if (target == null) target = Camera.main;
        if (target != null && target.GetComponent<Tb20eCameraController>() == null)
        {
            target.gameObject.AddComponent<Tb20eCameraController>();
        }
    }

    void Start()
    {
        cam = GetComponent<Camera>();
        // FreeFlyCamera は別アセンブリなので型名で探して止める（操作キーが重なるため）。
        if (GetComponent("FreeFlyCamera") is Behaviour freeFly) freeFly.enabled = false;
        Cursor.lockState = CursorLockMode.None;
        Cursor.visible = true;

        var lever = FindObjectOfType<Tb20eLeverController>();
        var body = lever != null ? lever.swing.targetArticulationBody : null;
        upperBody = body != null ? body.transform : null;
        if (upperBody == null)
        {
            Debug.LogWarning("[Tb20eCameraController] 旋回体が見つからないため、運転席視点は使えません。");
        }
        SetFreeAnglesFromTransform();
    }

    void Update()
    {
        // Tb20eKeyInput 経由で立ち上がりエッジを拾い、実入力と自動試験（Tb20eKeyboardTest）の双方で視点切替できるようにする。
        bool driverPressed = Tb20eKeyInput.GetKey(driverViewKey);
        bool freePressed = Tb20eKeyInput.GetKey(freeViewKey);
        if (driverPressed && !prevDriverKey && upperBody != null) EnterDriverView();
        if (freePressed && !prevFreeKey && driverView) ExitDriverView();
        prevDriverKey = driverPressed;
        prevFreeKey = freePressed;

        UpdateCursor();
        Vector2 look = Input.GetMouseButton(1)
            ? new Vector2(Input.GetAxis("Mouse X"), Input.GetAxis("Mouse Y")) * mouseSensitivity
            : Vector2.zero;
        Vector2 keyLook = ReadLookKeyInput() * (keyLookSpeed * Time.unscaledDeltaTime);
        yaw += look.x + keyLook.x;
        // 真上・真下で姿勢が反転しないよう ±89° に制限する。
        pitch = Mathf.Clamp(pitch - look.y - keyLook.y, -89.0f, 89.0f);

        Vector3 move = ReadMoveInput();

        if (driverView)
        {
            // 目の位置は「水平の視線方向」を基準に動かす（見下ろしていても W で床へ潜らない）。
            Quaternion heading = Quaternion.Euler(0.0f, yaw, 0.0f);
            Vector3 horizontal = heading * new Vector3(move.x, 0.0f, move.z);
            Vector3 local = DriverBaseRotation * horizontal + Vector3.up * move.y;
            eyeOffset += local * driverMoveSpeed * Time.unscaledDeltaTime;
        }
        else
        {
            transform.rotation = Quaternion.Euler(pitch, yaw, 0.0f);
            Vector3 delta = transform.right * move.x + transform.up * move.y + transform.forward * move.z;
            delta += transform.forward * Input.mouseScrollDelta.y * scrollSpeed * 0.02f;
            transform.position += delta * freeMoveSpeed * Time.unscaledDeltaTime;
        }
    }

    // 旋回体の動きは物理更新後に確定するので、描画直前に追従させる。
    void LateUpdate()
    {
        if (!driverView || upperBody == null) return;
        transform.SetPositionAndRotation(
            upperBody.TransformPoint(eyeOffset),
            upperBody.rotation * DriverBaseRotation * Quaternion.Euler(pitch, yaw, 0.0f));
    }

    void EnterDriverView()
    {
        if (!driverView)
        {
            savedFreePosition = transform.position;
            savedFreeRotation = transform.rotation;
            savedNearClip = cam.nearClipPlane;
        }
        // 運転席視点中にもう一度押した場合も、既定の目の位置・向きへ戻す。
        driverView = true;
        eyeOffset = driverEyeOffset;
        yaw = 0.0f;
        pitch = driverInitialPitch;
        cam.nearClipPlane = driverNearClip;
        LateUpdate();
    }

    void ExitDriverView()
    {
        driverView = false;
        transform.SetPositionAndRotation(savedFreePosition, savedFreeRotation);
        cam.nearClipPlane = savedNearClip;
        SetFreeAnglesFromTransform();
    }

    void SetFreeAnglesFromTransform()
    {
        Vector3 euler = transform.eulerAngles;
        pitch = Mathf.DeltaAngle(0.0f, euler.x);
        yaw = euler.y;
    }

    /// <summary>
    /// 視点の回転方向（x=右向きヨー正、y=上向きピッチ変化正、各 -1〜1）。
    /// Shift を押している間だけ I/K（上下）・J/L（左右）を読み、押していなければ零ベクトル
    /// （I/K/J/L は建機操作に使うため）。
    /// </summary>
    static Vector2 ReadLookKeyInput()
    {
        Vector2 look = Vector2.zero;
        if (!Tb20eKeyInput.IsShiftHeld()) return look;
        if (Tb20eKeyInput.GetKey(KeyCode.L)) look.x += 1.0f;
        if (Tb20eKeyInput.GetKey(KeyCode.J)) look.x -= 1.0f;
        if (Tb20eKeyInput.GetKey(KeyCode.I)) look.y += 1.0f;
        if (Tb20eKeyInput.GetKey(KeyCode.K)) look.y -= 1.0f;
        return look;
    }

    /// <summary>
    /// 視点の移動方向（x=右、y=上、z=前、各 -1〜1）。Shift を押している間だけ WASDQE を読み、
    /// 押していなければ零ベクトル（W/A/S/D は建機操作に使うため）。
    /// </summary>
    static Vector3 ReadMoveInput()
    {
        Vector3 move = Vector3.zero;
        if (!Tb20eKeyInput.IsShiftHeld()) return move;
        if (Tb20eKeyInput.GetKey(KeyCode.W)) move.z += 1.0f;
        if (Tb20eKeyInput.GetKey(KeyCode.S)) move.z -= 1.0f;
        if (Tb20eKeyInput.GetKey(KeyCode.D)) move.x += 1.0f;
        if (Tb20eKeyInput.GetKey(KeyCode.A)) move.x -= 1.0f;
        if (Tb20eKeyInput.GetKey(KeyCode.E)) move.y += 1.0f;
        if (Tb20eKeyInput.GetKey(KeyCode.Q)) move.y -= 1.0f;
        return move;
    }

    // 右ボタンを押している間だけカーソルを固定・非表示にし、離したら戻す。
    static void UpdateCursor()
    {
        bool looking = Input.GetMouseButton(1);
        Cursor.lockState = looking ? CursorLockMode.Locked : CursorLockMode.None;
        Cursor.visible = !looking;
    }
}
