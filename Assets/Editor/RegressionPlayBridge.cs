// 回帰試験スクリプト（ros2_ws の unity_regression）から Unity Editor の Play を切り替えるための橋渡し。
//
// 目的: 画面のPlayボタンを座標でクリックする方法は、通知バナーやウィンドウ配置で外れるため、
//       ファイル経由の指令に置き換える。Playの停止→開始でシーン（地形・土粒子・機体姿勢）が
//       初期状態へ戻るので、試験ごとに同じ条件から始められる。
// 使い方: <一時フォルダ>/tb20e_unity_bridge/command に "play" か "stop" と書く。
//       "refresh" と書くと、書き換えたスクリプトを読み込み直す（コンパイル中は state が "changing"）。
//       処理すると command を消し、同じフォルダの state に現在の状態を1行で書く
//       （"playing" / "stopped" / "changing"、空白区切りでUTCのUNIX秒）。
// 副作用: Editorの更新のたびに command の有無を調べ、状態が変わった時と1秒ごとに state を上書きする。
//       ビルド後のプレイヤーには含まれない（Editorフォルダ）。
using System;
using System.IO;
using UnityEditor;
using UnityEngine;

[InitializeOnLoad]
public static class RegressionPlayBridge
{
    static readonly string Dir = Path.Combine(Path.GetTempPath(), "tb20e_unity_bridge");
    static readonly string CommandPath = Path.Combine(Dir, "command");
    static readonly string StatePath = Path.Combine(Dir, "state");
    static double nextHeartbeat;
    static string lastState = "";

    static RegressionPlayBridge()
    {
        Directory.CreateDirectory(Dir);
        EditorApplication.update += Poll;
        EditorApplication.playModeStateChanged += _ => WriteState();
        WriteState();
    }

    static string CurrentState()
    {
        // 切り替えの途中（isPlayingとisPlayingOrWillChangePlaymodeが食い違う間）と
        // コンパイル中は、試験側が「まだ待つ」と判断できるよう別の状態にする。
        if (EditorApplication.isCompiling) return "changing";
        if (EditorApplication.isPlaying != EditorApplication.isPlayingOrWillChangePlaymode) return "changing";
        return EditorApplication.isPlaying ? "playing" : "stopped";
    }

    static void WriteState()
    {
        lastState = CurrentState();
        long unixSec = DateTimeOffset.UtcNow.ToUnixTimeSeconds();
        try
        {
            // 読み手が書きかけの行を読まないよう、別名で書いてから置き換える。
            string tmp = StatePath + ".tmp";
            File.WriteAllText(tmp, lastState + " " + unixSec + "\n");
            File.Copy(tmp, StatePath, true);
        }
        catch (IOException e)
        {
            Debug.LogWarning("[RegressionPlayBridge] state を書けません: " + e.Message);
        }
    }

    static void Poll()
    {
        if (CurrentState() != lastState || EditorApplication.timeSinceStartup >= nextHeartbeat)
        {
            nextHeartbeat = EditorApplication.timeSinceStartup + 1.0;
            WriteState();
        }
        if (!File.Exists(CommandPath)) return;
        string command;
        try
        {
            command = File.ReadAllText(CommandPath).Trim();
            File.Delete(CommandPath);
        }
        catch (IOException)
        {
            return; // 書き込み中に読んだ場合は次の更新で読み直す。
        }
        // refresh: 外から書き換えたスクリプトを、Editorを前面にしなくても読み込み直させる。
        if (command == "refresh") AssetDatabase.Refresh();
        else if (command == "play") EditorApplication.isPlaying = true;
        else if (command == "stop") EditorApplication.isPlaying = false;
        else Debug.LogWarning("[RegressionPlayBridge] 不明な指令: " + command);
    }
}
