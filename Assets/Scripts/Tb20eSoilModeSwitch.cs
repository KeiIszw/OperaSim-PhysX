// 試験の時だけ、土の掘削（地形の変形・土の粒の生成・地形の自然崩壊）をその Play の間止める切り替え。
//
// 目的: 回帰試験では、掘削で地形が変わったり土の粒が出たりすると、毎回の条件がそろわず結果がぶれる。
//       硬い地面として試したい時に、シーンの既定（掘削あり）を変えずにオフにできるようにする。
// 使い方: Play を始める前に <一時フォルダ>/tb20e_unity_bridge/soil_mode に "rigid" と書く
//       （回帰試験の run_regression.py --soil rigid が書く）。シーン読み込み後にこの処理が読み、
//       ファイルを消してから、シーン内のすべての SoilParticleSettings の enable を false にする。
//       "default" と書いた時とファイルがない時は何もしない（シーンの設定どおり掘削あり）。
//       土の硬さ（SoilParticleSettings の hardnessPreset）も同じファイルで指定できる:
//         "soft" / "medium" / "hard"      段階（値は SoilParticleSettings の段階表）
//         "hardness <閾値N> <係数>"        数値指定。閾値＝掘れ始める接触力 [N]、係数＝閾値を超えた力 1 N あたり毎秒削る体積 [m³/(N·s)]（0 は毎回粒 1 個分）
//         末尾に "log" を足すと、接触力と掘削の記録を Play 終了時に <一時フォルダ>/tb20e_unity_bridge/soil_contacts.csv へ書く
//         （例: "medium log"。診断用で、掘削の動作は変わらない）。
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

        // 先頭の語がモード、残りは数値と "log"。記録の mode には指定した文字列全体を使う（試験側が効いたかを確かめるため）。
        var words = mode.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
        bool record = Array.IndexOf(words, "log") >= 0;
        string head = words.Length > 0 ? words[0] : "";
        int changed = 0;
        if (head == "rigid")
        {
            // シーン内（DontDestroyOnLoad へ移ったものを含む）のすべての地形の掘削設定を止める
            foreach (var soil in UnityEngine.Object.FindObjectsOfType<SoilParticleSettings>(true))
            {
                soil.enable = false;
                changed++;
            }
            Debug.Log($"[Tb20eSoilModeSwitch] 掘削オフ（rigid）: SoilParticleSettings {changed} 個の enable を false にした");
        }
        else if (head == "soft" || head == "medium" || head == "hard" || head == "default")
        {
            foreach (var soil in UnityEngine.Object.FindObjectsOfType<SoilParticleSettings>(true))
            {
                soil.TrySetHardnessPreset(head);
                changed++;
            }
            if (head != "default") Debug.Log($"[Tb20eSoilModeSwitch] 土の硬さ {head}: SoilParticleSettings {changed} 個");
        }
        else if (head == "hardness" && words.Length >= 3 &&
                 float.TryParse(words[1], System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out float thresholdN) &&
                 float.TryParse(words[2], System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out float rate))
        {
            foreach (var soil in UnityEngine.Object.FindObjectsOfType<SoilParticleSettings>(true))
            {
                soil.SetHardnessCustom(thresholdN, rate);
                changed++;
            }
            Debug.Log($"[Tb20eSoilModeSwitch] 土の硬さ 数値指定: 閾値 {thresholdN} N、係数 {rate} m³/(N·s)、SoilParticleSettings {changed} 個");
        }
        else if (head == "log")
        {
            // "log" だけの指定: 硬さは変えず、記録だけ取る（下で diagRecordContacts を立てる）
        }
        else
        {
            Debug.LogWarning("[Tb20eSoilModeSwitch] 不明なモード: " + mode + "（何も変えない）");
        }
        if (record)
            foreach (var soil in UnityEngine.Object.FindObjectsOfType<SoilParticleSettings>(true)) soil.diagRecordContacts = true;
        File.WriteAllText(AppliedPath, $"{mode} {changed} {DateTimeOffset.UtcNow.ToUnixTimeSeconds()}\n");
    }
}
