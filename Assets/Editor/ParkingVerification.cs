#if UNITY_EDITOR
using System;
using System.Collections.Generic;
using UnityEditor;
using UnityEngine;
using AutonomousParking;

// Запуск непосредственно C# контроллера без сцены, без Test Framework и без сетевых пакетов.
public static class ParkingVerification
{
    [MenuItem("Tools/Autonomous Parking/Run Verification Tests")]
    public static void Run()
    {
        int passed=0,failed=0;
        RunCase("Открытая площадка",MapData.Open(),0,ref passed,ref failed);
        RunCase("Коридор",MapData.Corridor(),0,ref passed,ref failed);
        RunCase("Двор",MapData.Complex(),0,ref passed,ref failed);
        RunCase("Неподвижное препятствие во время движения",MapData.Open(),1,ref passed,ref failed);
        RunCase("Движущееся препятствие",MapData.Open(),2,ref passed,ref failed);
        RunCase("Перекрытый въезд (ожидается блокировка)",MapData.Open(),3,ref passed,ref failed);
        Debug.Log($"Parking verification: {passed} passed, {failed} failed.");
    }
    private static void RunCase(string name,MapData map,int mode,ref int passed,ref int failed)
    {
        try
        {
            map.Validate();var s=map.playerStart;var car=new VehicleState(s.x,s.y,s.heading,s.length,s.width,s.minRadius,Color.blue,s.maxForwardSpeed,s.maxReverseSpeed,s.sensorRange);
            var obs=new List<MovingObstacle>();var c=new ParkingController();c.Reset(car,map);bool inserted=false,done=false;
            if(mode==3){var wall=new VehicleState(21,8.5f,0,2.4f,3.8f,3,Color.red);obs.Add(new MovingObstacle(wall,Vector2.zero,0));}
            var walls=map.CollisionRects();
            for(int i=0;i<9600;i++)
            {
                if(!inserted&&mode>0&&mode<3&&c.Distance>2f)
                {
                    var v=new VehicleState(12,mode==1?8.5f:3f,mode==1?0:Mathf.PI/2,2f,1.3f,3,Color.red);
                    obs.Add(new MovingObstacle(v,mode==1?Vector2.zero:Vector2.up,mode==1?0:1.6f));inserted=true;
                }
                foreach(var o in obs)o.Step(0.025f,map,car,obs,walls);
                obs.RemoveAll(o=>!o.IsAlive);
                c.Step(car,map,obs,0.025f);
                if(!CollisionModel.Free(car.Pose,car,map,walls,obs,0,0))throw new Exception("Обнаружено пересечение кузова");
                if(c.Phase==ParkingPhase.Done){done=true;break;}
                if(mode==3&&c.Phase==ParkingPhase.Blocked)break;
            }
            if(mode==3){if(done||c.Phase!=ParkingPhase.Blocked)throw new Exception("Перекрытый гараж не распознан");}
            else if(!done||!c.IsParked(car,map))throw new Exception("Цель не достигнута: "+c.Status);
            passed++;Debug.Log($"PASS {name}: {c.Elapsed:F1} с, {c.Distance:F1} м, повторный поиск {c.Replans}, смены направления {c.DirectionChanges}");
        }
        catch(Exception ex){failed++;Debug.LogError("FAIL "+name+": "+ex.Message);}
    }
}
#endif
