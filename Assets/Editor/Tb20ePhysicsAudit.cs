// TB20e の物理設定（質量・重心・関節駆動・コライダー）を一覧にして書き出すエディタ用ツール。
//
// 目的: シーンや FBX 由来の prefab 階層は YAML から名前を解決しにくいので、Unity 自身に
//       実際の値を読ませて、質量・駆動力の見直し前後を同じ形式で比べられるようにする。
// 使い方（Editor を閉じた状態で）:
//   Unity -batchmode -nographics -quit -projectPath <OperaSim-PhysX> \
//         -executeMethod Tb20ePhysicsAudit.DumpSimpleScene -logFile <log>
//   メニュー「Tools/TB20e/物理設定を書き出す」からも実行できる（今開いているシーンが対象）。
//   -auditScene HttpScene を付けると HttpScene を書き出す（既定は SimpleScene）。
// 出力: <一時フォルダ>/tb20e_unity_bridge/physics_audit.txt（上書き）。シーンは変更しない。
using System.IO;
using System.Linq;
using System.Text;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

public static class Tb20ePhysicsAudit
{
    const string ScenePath = "Assets/Scenes/SimpleScene.unity";

    /// <summary>バッチモード用。SimpleScene を開いて書き出す。</summary>
    public static void DumpSimpleScene()
    {
        // -auditScene <名前> で別のシーンを選べる（HttpScene の変更前後を比べるため）。
        var args = System.Environment.GetCommandLineArgs();
        var scenePath = ScenePath;
        for (int i = 0; i < args.Length - 1; i++)
            if (args[i] == "-auditScene") scenePath = $"Assets/Scenes/{args[i + 1]}.unity";
        Debug.Log("Tb20ePhysicsAudit: opening " + scenePath);
        EditorSceneManager.OpenScene(scenePath, OpenSceneMode.Single);
        Debug.Log("Tb20ePhysicsAudit: scene opened");
        DumpOpenScene();
    }

    /// <summary>今開いているシーンの TB20e と、シーン内のすべての剛体を書き出す。</summary>
    [MenuItem("Tools/TB20e/物理設定を書き出す")]
    public static void DumpOpenScene()
    {
        var text = new StringBuilder();
        var controller = Object.FindObjectOfType<Tb20eLeverController>(true);
        if (controller == null)
        {
            text.AppendLine("Tb20eLeverController が見つからない");
        }
        else
        {
            // 1. 操作対象の関節がどの部品か（名前と経路）
            foreach (var (label, axis) in new[] {("boom", controller.boom), ("arm", controller.arm),
                                               ("bucket", controller.bucket), ("swing", controller.swing)})
                text.AppendLine($"axis {label} -> {PathOf(axis.targetArticulationBody ? axis.targetArticulationBody.transform : null)}");
            // 2. TB20e の最上位から下を、剛体・コライダーつきで表示する
            var root = controller.transform.root;
            text.AppendLine($"root: {PathOf(root)}");
            Walk(root, 0, text);
        }
        // 3. 地形の当たり判定の摩擦材（履帯との摩擦は両者の組み合わせで決まるため）
        foreach (var terrainCollider in Object.FindObjectsOfType<TerrainCollider>(true))
            text.AppendLine($"terrain collider {PathOf(terrainCollider.transform)} material={(terrainCollider.sharedMaterial ? terrainCollider.sharedMaterial.name : "none（既定 0.6/0.6 Average）")}{ColliderDetail(terrainCollider)}");
        // 4. シーン内のすべての剛体（仮置きの重りを探すため、TB20e の外も含める）
        text.AppendLine("--- all rigidbodies / articulation bodies in scene ---");
        foreach (var rb in Object.FindObjectsOfType<Rigidbody>(true))
            text.AppendLine($"RB mass={rb.mass} kinematic={rb.isKinematic} active={rb.gameObject.activeInHierarchy} pos={rb.transform.position} {PathOf(rb.transform)}");
        foreach (var ab in Object.FindObjectsOfType<ArticulationBody>(true))
            text.AppendLine($"AB mass={ab.mass} root={ab.isRoot} {PathOf(ab.transform)}");

        var dir = Path.Combine(Path.GetTempPath(), "tb20e_unity_bridge");
        Directory.CreateDirectory(dir);
        File.WriteAllText(Path.Combine(dir, "physics_audit.txt"), text.ToString());
        Debug.Log("Tb20ePhysicsAudit: wrote " + Path.Combine(dir, "physics_audit.txt"));
    }

    /// <summary>1つの Transform とその子を、剛体・関節・コライダーの情報つきで1行ずつ書く。</summary>
    static void Walk(Transform t, int depth, StringBuilder text)
    {
        var line = new StringBuilder(new string(' ', depth * 2) + t.name);
        if (!t.gameObject.activeSelf) line.Append(" [inactive]");
        line.Append($" localPos={t.localPosition}");
        // 回転は 0 以外の時だけ書く（部品の前後・左右の向きを確かめるため。全行に書くと読みにくい）。
        if (t.localRotation != Quaternion.identity) line.Append($" localRot={t.localEulerAngles}");
        var rb = t.GetComponent<Rigidbody>();
        if (rb) line.Append($" | RB mass={rb.mass} com={rb.centerOfMass} kinematic={rb.isKinematic} gravity={rb.useGravity}");
        var ab = t.GetComponent<ArticulationBody>();
        if (ab)
        {
            line.Append($" | AB mass={ab.mass} com={ab.centerOfMass} autoCom={ab.automaticCenterOfMass} root={ab.isRoot} immovable={ab.immovable} type={ab.jointType}");
            if (ab.jointType != ArticulationJointType.FixedJoint)
            {
                var d = ab.xDrive;
                line.Append($" drive[lo={d.lowerLimit} hi={d.upperLimit} k={d.stiffness} c={d.damping} fmax={d.forceLimit} mode={d.driveType}]");
            }
        }
        // Rigidbody 同士・Rigidbody と ArticulationBody をつなぐ Joint（重りの固定方法を見るため）
        foreach (var joint in t.GetComponents<Joint>())
            line.Append($" | {joint.GetType().Name}(to={(joint.connectedBody ? PathOf(joint.connectedBody.transform) : joint.connectedArticulationBody ? PathOf(joint.connectedArticulationBody.transform) : "world")}, break={joint.breakForce})");
        var colliders = t.GetComponents<Collider>();
        if (colliders.Length > 0)
            line.Append(" | col=" + string.Join(",", colliders.Select(c => c.GetType().Name + (c.enabled ? "" : "(off)") + (c.isTrigger ? "(trigger)" : "") + ColliderDetail(c))));
        var scripts = t.GetComponents<MonoBehaviour>().Where(m => m != null).Select(m => m.GetType().Name).ToArray();
        if (scripts.Length > 0) line.Append(" | scripts=" + string.Join(",", scripts));
        text.AppendLine(line.ToString());
        foreach (Transform child in t) Walk(child, depth + 1, text);
    }

    /// <summary>
    /// 接地と摩擦に関わるコライダーの詳細（寸法・摩擦材・車輪のサスペンション）を短い文字列にする。
    /// 履帯の当たり判定を足す前後で、車輪の設定と車体の箱が地面に届くかを比べるために使う。
    /// 対象外の種類（メッシュの形状など）は空文字を返す。
    /// </summary>
    static string ColliderDetail(Collider c)
    {
        var text = new StringBuilder();
        if (c is BoxCollider box) text.Append($"[center={box.center} size={box.size}]");
        if (c is MeshCollider mesh) text.Append($"[mesh={(mesh.sharedMesh ? mesh.sharedMesh.name : "none")} convex={mesh.convex} modifiable={mesh.hasModifiableContacts}]");
        if (c is WheelCollider wheel)
        {
            var spring = wheel.suspensionSpring;
            text.Append($"[r={wheel.radius} center={wheel.center} suspDist={wheel.suspensionDistance} spring={spring.spring} damper={spring.damper} " +
                        $"target={spring.targetPosition} wheelMass={wheel.mass} fwdStiff={wheel.forwardFriction.stiffness} sideStiff={wheel.sidewaysFriction.stiffness}]");
        }
        var material = c.sharedMaterial;
        if (material) text.Append($"[mat={material.name} us={material.staticFriction} ud={material.dynamicFriction} combine={material.frictionCombine}]");
        return text.ToString();
    }

    static string PathOf(Transform t)
    {
        if (t == null) return "(none)";
        var path = t.name;
        for (var p = t.parent; p != null; p = p.parent) path = p.name + "/" + path;
        return path;
    }
}
