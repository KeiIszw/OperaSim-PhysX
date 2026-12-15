// TB20e の車体の前後傾き・機体全体の重心・車輪サスペンションの沈みを測る、診断試験用の計算部品。
//
// 目的: 「アームを動かすと車体が前へ傾く」原因を数値で示すため、押し付け試験（Tb20ePushTest）と
//       動作試験（Tb20eMotionTest）で同じ定義の傾き・重心を記録する。
// 使い方: 試験の開始時に new Tb20eBalanceProbe(controller) を作り、物理更新ごとに各メソッドを呼ぶ。
//         シーンも機体も変更しない（読み取りだけ）。
// 座標の約束: 「前」は車体（Rigidbody）の +z（ブレードと前輪の側）。
//         前後傾きは前側が下がる向きを正 [deg]。重心の前後位置は旋回中心から前向きを正 [m]。
using System.Collections.Generic;
using UnityEngine;

public class Tb20eBalanceProbe
{
    readonly Rigidbody chassis;
    readonly List<ArticulationBody> links = new List<ArticulationBody>();
    readonly List<WheelCollider> wheels = new List<WheelCollider>();
    // 車体（Rigidbody）の座標系で表した前向き・旋回中心。車体と一緒に動くので、傾いても同じ基準で測れる。
    readonly Vector3 forwardLocal;
    readonly Vector3 swingAxisLocal;
    readonly Quaternion startRotation;

    /// <summary>
    /// 機体の部品を集め、前向きと旋回中心を開始時の姿勢から決める。
    /// </summary>
    /// <param name="controller">TB20e のレバー制御部品（車体 Rigidbody と同じ GameObject にある）。</param>
    public Tb20eBalanceProbe(Tb20eLeverController controller)
    {
        chassis = controller.GetComponent<Rigidbody>();
        startRotation = chassis.rotation;
        // 有効な関節リンクだけを重心に数える（作業前から無効になっている thumb_link などは除く）
        foreach (var body in controller.GetComponentsInChildren<ArticulationBody>(false)) links.Add(body);
        wheels.AddRange(controller.GetComponentsInChildren<WheelCollider>(true));
        var swing = controller.swing.targetArticulationBody;
        Vector3 swingAxis = swing.transform.TransformPoint(swing.anchorPosition);
        // 前向きは車体の +z。base_link が y 軸まわりに +90° 回してあり、ブーム側（base_link の −x）とブレードが
        // 車体の +z を向く。前輪（left_fornt_wheel_link）も +z 側にある（Tb20ePhysicsAudit の書き出しで確認）。
        // 旋回中心からブームの付け根へ向かう方向は、ブームの付け根が横へずれているため約 13° 斜めになり使えない。
        forwardLocal = Vector3.forward;
        swingAxisLocal = chassis.transform.InverseTransformPoint(swingAxis);
    }

    /// <summary>機体全体（車体 Rigidbody ＋ 有効な関節リンク）の重心のワールド座標。</summary>
    public Vector3 MachineCenterOfMass()
    {
        float massSum = chassis.mass;
        Vector3 moment = chassis.worldCenterOfMass * chassis.mass;
        foreach (var link in links)
        {
            massSum += link.mass;
            moment += link.worldCenterOfMass * link.mass;
        }
        return moment / massSum;
    }

    /// <summary>機体全体の質量 [kg]。</summary>
    public float MachineMass()
    {
        float massSum = chassis.mass;
        foreach (var link in links) massSum += link.mass;
        return massSum;
    }

    /// <summary>重心の前後位置 [m]（旋回中心から前向きを正、車体の座標系で測る）。</summary>
    public float ComForwardOfSwingAxis()
    {
        Vector3 local = chassis.transform.InverseTransformPoint(MachineCenterOfMass()) - swingAxisLocal;
        return Vector3.Dot(local, forwardLocal);
    }

    /// <summary>車体の前後傾き [deg]。開始時からの変化ではなく水平面に対する角度で、前側が下がる向きを正とする。</summary>
    public float PitchFrontDownDeg()
    {
        Vector3 forwardWorld = chassis.transform.TransformDirection(forwardLocal);
        return -Mathf.Asin(Mathf.Clamp(forwardWorld.y, -1f, 1f)) * Mathf.Rad2Deg;
    }

    /// <summary>開始時の姿勢からの傾きの大きさ [deg]（向きを問わない）。</summary>
    public float TiltFromStartDeg() => Vector3.Angle(chassis.transform.up, startRotation * Vector3.up);

    /// <summary>車体の前向きのワールド方向（走行速度の計測に使う）。</summary>
    public Vector3 ForwardWorld() => chassis.transform.TransformDirection(forwardLocal);

    /// <summary>旋回中心から前向きに測った、ワールド点の前後位置 [m]（車体の座標系）。</summary>
    public float ForwardOfSwingAxis(Vector3 worldPoint)
    {
        Vector3 local = chassis.transform.InverseTransformPoint(worldPoint) - swingAxisLocal;
        return Vector3.Dot(local, forwardLocal);
    }

    /// <summary>
    /// 車輪ごとのサスペンションの沈み [m]（伸びきりからの縮み量）と、接地点の前後位置 [m]。
    /// 車輪が無効か接地していなければ沈みは NaN。名前の順に並べて返す。
    /// </summary>
    public List<(string name, float compression, float contactForward)> WheelStates()
    {
        var result = new List<(string, float, float)>();
        foreach (var wheel in wheels)
        {
            float compression = float.NaN, contactForward = float.NaN;
            if (wheel.enabled && wheel.GetGroundHit(out var hit))
            {
                // 車輪の中心から接地点までの距離から半径を引いたものが、今のサスペンションの伸び。
                Vector3 center = wheel.transform.TransformPoint(wheel.center);
                float extension = Vector3.Dot(center - hit.point, chassis.transform.up) - wheel.radius;
                compression = wheel.suspensionDistance - extension;
                contactForward = ForwardOfSwingAxis(hit.point);
            }
            result.Add((wheel.name, compression, contactForward));
        }
        result.Sort((a, b) => string.CompareOrdinal(a.Item1, b.Item1));
        return result;
    }

    /// <summary>車輪の設定（半径・サスペンションのばね・減衰・ストローク・目標位置）を1行ずつの文字列にする。</summary>
    public string WheelSettings()
    {
        var text = new System.Text.StringBuilder();
        foreach (var wheel in wheels)
        {
            var spring = wheel.suspensionSpring;
            text.AppendLine($"wheel {wheel.name} enabled={wheel.enabled} r={wheel.radius} suspensionDistance={wheel.suspensionDistance} " +
                            $"spring={spring.spring} damper={spring.damper} targetPosition={spring.targetPosition} " +
                            $"forward_of_swing_axis={ForwardOfSwingAxis(wheel.transform.TransformPoint(wheel.center)):0.###}");
        }
        return text.ToString();
    }
}
