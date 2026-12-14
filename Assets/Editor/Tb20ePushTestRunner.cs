// バッチモードから TB20e の押し付け試験（Tb20ePushTest）を1回流して終了する、エディタ用の起動役。
//
// 使い方（Editor を閉じた状態で）:
//   Unity -batchmode -nographics -projectPath <OperaSim-PhysX> \
//         -executeMethod Tb20ePushTestRunner.Run -pushTestLabel before -logFile <log>
//   -quit は付けない（Play を最後まで回すため。終わったらこのクラスが Exit する）。
// 流れ: SimpleScene を開く → 要求ファイルにラベルを書く → Play 開始 → 試験が push_test_done を書いたら
//       Play を止め、編集モードへ戻ってから終了する（Play 中に Exit すると終了処理が止まることがあった）。
//       180 s たっても終わらなければ終了コード 2 で抜ける（試験は約14 s）。
// 副作用: シーンは保存しない。<一時フォルダ>/tb20e_unity_bridge/ に要求・完了ファイルを書く。
using System;
using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;

public static class Tb20ePushTestRunner
{
    const string ScenePath = "Assets/Scenes/SimpleScene.unity";
    const double TimeoutSeconds = 180;
    static readonly string BridgeDir = Path.Combine(Path.GetTempPath(), "tb20e_unity_bridge");
    static double deadline;

    public static void Run()
    {
        var label = ArgumentAfter("-pushTestLabel") ?? "run";
        Directory.CreateDirectory(BridgeDir);
        File.Delete(Path.Combine(BridgeDir, "push_test_done"));
        EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
        File.WriteAllText(Path.Combine(BridgeDir, "push_test_request"), label);
        deadline = EditorApplication.timeSinceStartup + TimeoutSeconds;
        EditorApplication.update += WaitForDone;
        EditorApplication.EnterPlaymode();
    }

    static void WaitForDone()
    {
        if (File.Exists(Path.Combine(BridgeDir, "push_test_done")))
        {
            EditorApplication.update -= WaitForDone;
            EditorApplication.playModeStateChanged += ExitAfterPlay;
            EditorApplication.ExitPlaymode();
        }
        else if (EditorApplication.timeSinceStartup > deadline)
        {
            EditorApplication.update -= WaitForDone;
            UnityEngine.Debug.LogError("Tb20ePushTestRunner: timeout");
            EditorApplication.Exit(2);
        }
    }

    static void ExitAfterPlay(PlayModeStateChange change)
    {
        if (change == PlayModeStateChange.EnteredEditMode) EditorApplication.Exit(0);
    }

    static string ArgumentAfter(string name)
    {
        var args = Environment.GetCommandLineArgs();
        for (int i = 0; i < args.Length - 1; i++)
            if (args[i] == name) return args[i + 1];
        return null;
    }
}
