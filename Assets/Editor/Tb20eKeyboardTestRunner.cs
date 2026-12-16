// バッチモードから TB20e のキーボード操作試験（Tb20eKeyboardTest）を 1 回流して終了する、エディタ用の起動役。
//
// 使い方（Editor を閉じた状態で）:
//   Unity -batchmode -nographics -projectPath <OperaSim-PhysX> \
//         -executeMethod Tb20eKeyboardTestRunner.Run -keyboardTestScene SimpleScene \
//         -keyboardTestLabel simple -logFile <log>
//   -quit は付けない（Play を最後まで回すため。終わったらこのクラスが Exit する）。
// 流れ: 指定シーンを開く → 要求ファイルにラベルを書く → Play 開始 → 試験が keyboard_test_done を書いたら
//       Play を止め、編集モードへ戻ってから終了する（Tb20ePushTestRunner と同じ。Play 中の Exit は止まることがある）。
//       終了コードは、試験の失敗数が 0 なら 0、あれば 1、時間切れなら 2。
// 副作用: シーンは保存しない。<一時フォルダ>/tb20e_unity_bridge/ に要求・完了・結果ファイルを書く。
using System;
using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;

public static class Tb20eKeyboardTestRunner
{
    const double TimeoutSeconds = 240;
    static readonly string BridgeDir = Path.Combine(Path.GetTempPath(), "tb20e_unity_bridge");
    static double deadline;
    static int exitCode;

    public static void Run()
    {
        var scene = ArgumentAfter("-keyboardTestScene") ?? "SimpleScene";
        var label = ArgumentAfter("-keyboardTestLabel") ?? scene;
        // ROS 区間を試験で待つ時は、待ち時間が長いので時間切れを延ばす。
        var timeout = label.Contains("_ros") ? TimeoutSeconds + 120 : TimeoutSeconds;
        Directory.CreateDirectory(BridgeDir);
        File.Delete(Path.Combine(BridgeDir, "keyboard_test_done"));
        File.Delete(Path.Combine(BridgeDir, "keyboard_test_ready"));
        EditorSceneManager.OpenScene($"Assets/Scenes/{scene}.unity", OpenSceneMode.Single);
        File.WriteAllText(Path.Combine(BridgeDir, "keyboard_test_request"), label);
        deadline = EditorApplication.timeSinceStartup + timeout;
        EditorApplication.update += WaitForDone;
        EditorApplication.EnterPlaymode();
    }

    static void WaitForDone()
    {
        var donePath = Path.Combine(BridgeDir, "keyboard_test_done");
        if (File.Exists(donePath))
        {
            EditorApplication.update -= WaitForDone;
            exitCode = File.ReadAllText(donePath).Trim() == "0" ? 0 : 1;
            EditorApplication.playModeStateChanged += ExitAfterPlay;
            EditorApplication.ExitPlaymode();
        }
        else if (EditorApplication.timeSinceStartup > deadline)
        {
            EditorApplication.update -= WaitForDone;
            UnityEngine.Debug.LogError("Tb20eKeyboardTestRunner: timeout");
            EditorApplication.Exit(2);
        }
    }

    static void ExitAfterPlay(PlayModeStateChange change)
    {
        if (change == PlayModeStateChange.EnteredEditMode) EditorApplication.Exit(exitCode);
    }

    static string ArgumentAfter(string name)
    {
        var args = Environment.GetCommandLineArgs();
        for (int i = 0; i < args.Length - 1; i++)
            if (args[i] == name) return args[i + 1];
        return null;
    }
}
