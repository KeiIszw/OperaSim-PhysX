// TB20e の機体の当たり判定に付けて、接触（何と何が、いつ、どれだけの力積で当たったか）を記録する診断用の部品。
//
// 目的: 掘削後の旋回中に 1 物理更新だけ車体のヨー角速度が跳ねる「一瞬の衝撃」（2026-12-16）の原因を、
//       接触の相手（土の粒・地形・自分の部品）と力積から特定するため。Tb20eDigSwingTest が機体の
//       Rigidbody と各 ArticulationBody に付け、同じ StringBuilder へ書かせる。
// 記録の形式（1 行 1 接触）: t,self_body,self_collider,other,other_kind,event,impulse_Ns,min_separation_m,normal_y
//   t は接触を解いた物理更新の時刻（Time.time）。Tb20eDigSwingTest の CSV の t（FixedUpdate の時刻）では、
//   その次の行に結果が出る。other_kind は rock（土の粒）/ terrain（地形）/ self（自分の機体の部品）/ other。
// 注意: 接触の通知を受けるだけで、物理の計算は変えない（Unity の接触通知は解法に影響しない）。
using System.Globalization;
using System.Text;
using UnityEngine;

public class Tb20eContactLogger : MonoBehaviour
{
    /// <summary>書き込み先。null の間は何も書かない（試験の終了後に通知が来ても書かないため）。</summary>
    public StringBuilder sink;
    /// <summary>機体の根元（自分の部品どうしの接触を見分けるため）。</summary>
    public Transform machineRoot;
    /// <summary>
    /// 続いている接触（Stay）を書く最小の力積 [N·s]。履帯と地形は毎回 100 N·s 前後（自重 約19 kN × 0.005 s）の
    /// 接触が続くので、それより小さい粒の軽い接触まで全部書くと量が多くなりすぎる。1 N·s は 1 物理更新で
    /// 200 N に当たり、粒（数 kg）が当たった時の値は拾える大きさ。
    /// </summary>
    public float minStayImpulse = 1f;

    void OnCollisionEnter(Collision c) => Log("enter", c);
    void OnCollisionStay(Collision c) => Log("stay", c);
    void OnCollisionExit(Collision c) => Log("exit", c);

    /// <summary>1 つの接触の組を 1 行にして書く。最小の離れ（負＝めり込み）と、いちばん深い点の法線の上向き成分も書く。</summary>
    void Log(string ev, Collision c)
    {
        if (sink == null) return;
        float impulse = c.impulse.magnitude;
        if (ev == "stay" && impulse < minStayImpulse) return;
        string selfCollider = name;
        float minSep = float.NaN, normalY = float.NaN;
        for (int i = 0; i < c.contactCount; i++)
        {
            var p = c.GetContact(i);
            if (i == 0) selfCollider = p.thisCollider != null ? p.thisCollider.name : name;
            if (float.IsNaN(minSep) || p.separation < minSep) { minSep = p.separation; normalY = p.normal.y; }
        }
        string kind = c.collider.GetComponent<RockObjectDetector>() != null ? "rock"
            : c.collider is TerrainCollider ? "terrain"
            : machineRoot != null && c.transform.IsChildOf(machineRoot) ? "self" : "other";
        sink.Append(F(Time.time)).Append(',').Append(name).Append(',').Append(selfCollider).Append(',')
            .Append(c.collider.name).Append(',').Append(kind).Append(',').Append(ev).Append(',')
            .Append(F(impulse)).Append(',').Append(F(minSep)).Append(',').Append(F(normalY)).AppendLine();
    }

    static string F(float v) => v.ToString("0.#####", CultureInfo.InvariantCulture);
}
