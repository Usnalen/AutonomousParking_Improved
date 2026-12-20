#if UNITY_EDITOR
using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;
using AutonomousParking;

[InitializeOnLoad]
public static class DemoSceneInstaller
{
    private const string ScenePath="Assets/Scenes/AutonomousParking.unity";

    static DemoSceneInstaller()
    {
        EditorApplication.delayCall += EnsureSceneExists;
    }

    [MenuItem("Tools/Autonomous Parking/Create or Rebuild Demo Scene")]
    public static void CreateScene()
    {
        if(!Directory.Exists("Assets/Scenes")) Directory.CreateDirectory("Assets/Scenes");
        Scene scene=EditorSceneManager.NewScene(NewSceneSetup.EmptyScene,NewSceneMode.Single);
        GameObject cameraObject=new GameObject("Main Camera");
        Camera camera=cameraObject.AddComponent<Camera>();
        cameraObject.tag="MainCamera";
        camera.orthographic=true;
        camera.clearFlags=CameraClearFlags.SolidColor;
        camera.transform.position=new Vector3(15f,9f,-10f);
        camera.backgroundColor=new Color(0.94f,0.95f,0.97f);
        GameObject simulation=new GameObject("AutonomousParkingSimulation");
        simulation.AddComponent<ParkingSimulation>();
        EditorSceneManager.SaveScene(scene,ScenePath);
        EditorBuildSettings.scenes=new[]{new EditorBuildSettingsScene(ScenePath,true)};
        AssetDatabase.SaveAssets();
        Debug.Log("Autonomous Parking demo scene created: "+ScenePath);
    }

    private static void EnsureSceneExists()
    {
        if(!File.Exists(ScenePath)) CreateScene();
    }
}
#endif
