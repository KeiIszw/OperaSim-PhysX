// 試験の時だけ、土の掘削（地形の変形・土の粒の生成・地形の自然崩壊）をその Play の間止める切り替え。
//
// 目的: 回帰試験では、掘削で地形が変わったり土の粒が出たりすると、毎回の条件がそろわず結果がぶれる。
//       硬い地面として試したい時に、シーンの既定（掘削あり）を変えずにオフにできるようにする。
// 使い方: Play を始める前に <一時フォルダ>/tb20e_unity_bridge/soil_mode に "rigid" と書く
//       （回帰試験の run_regression.py --soil rigid が書く）。シーン読み込み後にこの処理が読み、
//       ファイルを消してから、シーン内のすべての SoilParticleSettings の enable を false にする。
//       "default" と書いた時とファイルがない時は何もしない（シーンの設定どおり掘削あり）。
// 出力: 読んだ結果を同じフォルダの soil_mode_applied に「モード 対象の数 UNIX秒」の1行で書く
//       （試験側が、指定が本当に効いたかを確かめるため）。
// なぜ読んだら消すか: 試験が途中で落ちてファイルが残っても、影響を次の1回の Play だけにとどめ、
//       画面で使う時の既定の動作を変えないため。試験側は Play のたびに書き直す。
// SoilParticleSettings.enable が false の時: バケットが地形に触れても地形を削らず粒も出さない
//       （OnBucketCollision・ModifyTerrain が何もしない）。地形の自然崩壊（ThermalErosion）と
//       粒どうしの力の計算（FixedUpdate）も止まるので、地形は Play 開始時の形のまま変わらない。
using System;
using System.IO;
using UnityEngine;

public static class Tb20eSoilModeSwitch
{
    static readonly string BridgeDir = Path.Combine(Path.GetTempPath(), "tb20e_unity_bridge");
    static string RequestPath => Path.Combine(BridgeDir, "soil_mode");
    static string AppliedPath => Path.Combine(BridgeDir, "soil_mode_applied");

    /// <summary>Play のシーン読み込み後に1回呼ばれ、要求があれば掘削を止める。</summary>
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void ApplyIfRequested()
    {
        if (!File.Exists(RequestPath)) return;
        string mode;
        try
        {
            mode = File.ReadAllText(RequestPath).Trim();
            File.Delete(RequestPath);
        }
        catch (IOException e)
        {
            Debug.LogWarning("[Tb20eSoilModeSwitch] soil_mode を読めません: " + e.Message);
            return;
        }

        int changed = 0;
        if (mode == "rigid")
        {
            // シーン内（DontDestroyOnLoad へ移ったものを含む）のすべての地形の掘削設定を止める
            foreach (var soil in UnityEngine.Object.FindObjectsOfType<SoilParticleSettings>(true))
            {
                soil.enable = false;
                changed++;
            }
            Debug.Log($"[Tb20eSoilModeSwitch] 掘削オフ（rigid）: SoilParticleSettings {changed} 個の enable を false にした");
        }
        else if (mode != "default")
        {
            Debug.LogWarning("[Tb20eSoilModeSwitch] 不明なモード: " + mode + "（何も変えない）");
        }
        File.WriteAllText(AppliedPath, $"{mode} {changed} {DateTimeOffset.UtcNow.ToUnixTimeSeconds()}\n");
    }
}
