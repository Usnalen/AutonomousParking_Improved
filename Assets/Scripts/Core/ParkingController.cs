using System.Collections.Generic;
using UnityEngine;

namespace AutonomousParking
{
    public sealed class ParkingController
    {
        private PathPlanner planner;
        private List<PathSegment> route=new List<PathSegment>();
        private List<Rect> walls;
        private int index,reverseIndex;
        private float part,wait,elapsed;
        private int lastGear;
        private bool finalLeg;
        private readonly RangeSensors sensors=new RangeSensors();
        public ParkingPhase Phase{get;private set;}
        public string Status{get;private set;}
        public string LastRule{get;private set;}="—";
        public FuzzyResult LastFuzzy{get;private set;}
        public Vector2 PreGaragePoint{get;private set;}
        public Vector2 GarageTarget{get;private set;}
        public readonly List<Vector2> Trail=new List<Vector2>();
        public readonly List<Vector2> FrontTrail=new List<Vector2>();
        public readonly List<Vector2> Plan=new List<Vector2>();
        public int DirectionChanges{get;private set;}
        public int StopCount{get;private set;}
        public int Replans{get;private set;}
        public int Expanded{get;private set;}
        public float Distance{get;private set;}
        public float Elapsed=>elapsed;
        public bool IsParked(VehicleState car,MapData map)
        {
            Rect g=map.garage.ToRect();
            foreach(var p in car.Corners)if(p.x<g.xMin+0.03f||p.x>g.xMax-0.03f||p.y<g.yMin+0.03f||p.y>g.yMax-0.03f)return false;
            return Mathf.Abs(car.Speed)<0.02f&&Mathf.Abs(Geometry2D.NormalizeAngle(car.Heading-Mathf.PI))<5f*Mathf.Deg2Rad;
        }
        public void Reset(VehicleState car,MapData map)
        {
            Trail.Clear();Trail.Add(car.RearAxle);FrontTrail.Clear();FrontTrail.Add(car.RearAxle+car.Forward*car.WheelBase);Plan.Clear();DirectionChanges=StopCount=Replans=Expanded=0;Distance=elapsed=wait=0;lastGear=0;
            walls=map.CollisionRects();planner=null;route.Clear();index=0;part=0;finalLeg=false;PreGaragePoint=map.Stage.Rear;GarageTarget=map.Target(car).Rear;
            Phase=ParkingPhase.Planning;Status="Поиск безопасного маршрута";LastRule="—";LastFuzzy=null;
        }
        private void BeginPlan(VehicleState car,MapData map,List<MovingObstacle> obstacles)
        {
            // Если уже идём задним ходом по оси гаража, можно перепланировать только прямой участок.
            var target=map.Target(car);var stage=map.Stage;
            finalLeg=Mathf.Abs(Geometry2D.NormalizeAngle(car.Heading-Mathf.PI))<0.005f && Mathf.Abs(car.RearAxle.y-target.Rear.y)<0.015f && car.RearAxle.x>=stage.Rear.x-0.02f && car.RearAxle.x<=target.Rear.x;
            planner=new PathPlanner(car,map,obstacles,finalLeg?car.Pose:stage,lastGear==0?map.playerStart.initialDirection:lastGear);
            route.Clear();Plan.Clear();part=0;index=0;wait=0;Phase=ParkingPhase.Planning;Status="Hybrid A*: поиск допустимого пути";
        }
        private bool FinishPlan(VehicleState car,MapData map,List<MovingObstacle> obstacles)
        {
            if(planner.Result==null)return false;
            route=new List<PathSegment>(planner.Result);
            reverseIndex=route.Count;
            var p=car.Pose;foreach(var s in route)p=p.Advance(s,s.Length);
            var target=map.Target(car);float reverseDistance=target.Rear.x-p.Rear.x;
            if(reverseDistance<-0.02f||Mathf.Abs(p.Rear.y-target.Rear.y)>0.03f||Mathf.Abs(Geometry2D.NormalizeAngle(p.Heading-Mathf.PI))>0.015f)return false;
            if(reverseDistance>0.001f)
            {
                var park=new PathSegment(reverseDistance,0,-1);
                int count=Mathf.Max(1,Mathf.CeilToInt(reverseDistance/0.1f));
                for(int i=1;i<=count;i++)if(!CollisionModel.Free(p.Advance(park,reverseDistance*i/count),car,map,walls,obstacles,0,0.08f))return false;
                route.Add(park);
            }
            Plan.Clear();p=car.Pose;Plan.Add(p.Rear);
            foreach(var s in route){int n=Mathf.Max(1,Mathf.CeilToInt(s.Length/0.3f));for(int i=1;i<=n;i++)Plan.Add(p.Advance(s,s.Length*i/n).Rear);p=p.Advance(s,s.Length);}
            Phase=ParkingPhase.Approach;Status="Маршрут рассчитан";part=0;index=0;wait=0;return true;
        }
        public void Step(VehicleState car,MapData map,List<MovingObstacle> obstacles,float dt)
        {
            if(Phase==ParkingPhase.Done)return;elapsed+=dt;
            if(Phase==ParkingPhase.Planning||Phase==ParkingPhase.Blocked)
            {
                car.Speed=0;
                if(IsParked(car,map)){Phase=ParkingPhase.Done;Status="Парковка выполнена";return;}
                if(Phase==ParkingPhase.Blocked){wait+=dt;if(wait<1.6f)return;Replans++;BeginPlan(car,map,obstacles);}
                if(planner==null)BeginPlan(car,map,obstacles);
                planner.Advance(55);Expanded=planner.Expanded;
                if(!planner.Finished)return;
                bool ok=FinishPlan(car,map,obstacles);planner=null;
                if(!ok){Phase=ParkingPhase.Blocked;Status="Нет безопасного пути. Повторный поиск";wait=0;return;}
            }
            if(index>=route.Count)
            {
                car.Speed=0;
                if(IsParked(car,map)&&lastGear==-1){Phase=ParkingPhase.Done;Status="Успех: автомобиль полностью внутри, заезд задним ходом";LastRule="Цель достигнута";}
                else {Phase=ParkingPhase.Blocked;Status="Поза не достигнута — повторный поиск";wait=0;}
                return;
            }
            var seg=route[index];int gear=seg.Gear;
            float remaining=DistanceUntilStop();
            var sr=sensors.Measure(car,map,obstacles);
            float clearance=Mathf.Max(0,(gear>0?sr.Front:sr.Rear)-car.Length*0.5f);
            LastFuzzy=FuzzyEngine.InferSpeed(clearance,Mathf.Abs(seg.Curvature*car.MinRadius),remaining,seg.Curvature*car.MinRadius);
            float speedLimit=(gear>0?car.MaxForwardSpeed:car.MaxReverseSpeed)*LastFuzzy.Speed;
            float safeDistance=SafeDistance(car,map,obstacles,Mathf.Min(remaining,Mathf.Max(1.0f,car.Speed*car.Speed/(2*car.MaxDeceleration)+Mathf.Abs(car.Speed)*0.7f+0.4f)));
            bool obstructed=safeDistance+0.02f<Mathf.Min(remaining,Mathf.Max(1.0f,car.Speed*car.Speed/(2*car.MaxDeceleration)+Mathf.Abs(car.Speed)*0.7f+0.4f));
            float usable=obstructed?Mathf.Max(0,safeDistance-0.18f):remaining;
            float targetSpeed=Mathf.Min(speedLimit,Mathf.Sqrt(2*car.MaxDeceleration*usable)*0.86f);
            float old=Mathf.Abs(car.Speed), next=Mathf.MoveTowards(old,targetSpeed,(targetSpeed<old?car.MaxDeceleration:car.MaxAcceleration)*dt);
            float move=Mathf.Min(remaining,(old+next)*0.5f*dt);
            if(obstructed)move=Mathf.Min(move,Mathf.Max(0,safeDistance-0.015f));
            else if(remaining<0.001f)move=remaining;
            if(move>0.000001f)
            {
                ParkingPose nextPose=PoseAfter(car.Pose,move,index,part,out int ni,out float np);
                if(CollisionModel.Free(nextPose,car,map,walls,obstacles,0,0.025f))
                {
                    car.SetPose(nextPose);index=ni;part=np;Distance+=move;
                    if(lastGear!=gear){if(lastGear!=0)DirectionChanges++;lastGear=gear;}
                    car.Speed=gear*next;car.Steer=Mathf.Atan(car.WheelBase*seg.Curvature);
                    if(remaining-move<0.00001f)car.Speed=0;
                    if(Trail.Count==0||Vector2.Distance(car.RearAxle,Trail[Trail.Count-1])>0.08f){Trail.Add(car.RearAxle);FrontTrail.Add(car.RearAxle+car.Forward*car.WheelBase);}
                }
                else {car.Speed=0;obstructed=true;}
            }
            else {car.Speed=0;}
            if(obstructed&&Mathf.Abs(car.Speed)<0.05f)
            {
                if(wait==0)StopCount++;wait+=dt;Phase=ParkingPhase.Waiting;Status="Препятствие: торможение и ожидание";
                if(wait>1.25f){Replans++;BeginPlan(car,map,obstacles);}
            }
            else
            {
                wait=0;Phase=index>=reverseIndex?ParkingPhase.ReverseIn:Mathf.Abs(seg.Curvature)>0.001f?ParkingPhase.Turn:ParkingPhase.Approach;
                Status=Phase==ParkingPhase.ReverseIn?"Точный заезд задним ходом":Phase==ParkingPhase.Turn?"Манёвр с ограничением радиуса":"Движение по рассчитанному пути";
            }
            LastRule=LastFuzzy.DominantRule+$" | μ: {LastFuzzy.Speed:F2} | зазор: {clearance:F1} м";
        }
        private float DistanceUntilStop()
        {
            if(index>=route.Count)return 0;float d=route[index].Length-part;int gear=route[index].Gear;
            for(int i=index+1;i<route.Count&&route[i].Gear==gear&&i!=reverseIndex;i++)d+=route[i].Length;return d;
        }
        private ParkingPose PoseAfter(ParkingPose pose,float distance,int i,float p,out int ni,out float np)
        {
            int gear=route[i].Gear;
            while(distance>0.0000001f&&i<route.Count&&route[i].Gear==gear)
            {
                float left=route[i].Length-p,step=Mathf.Min(left,distance);
                pose=pose.Advance(route[i],step);distance-=step;p+=step;
                if(p>=route[i].Length-0.0000001f){i++;p=0;}else break;
            }
            ni=i;np=p;return pose;
        }
        private float SafeDistance(VehicleState car,MapData map,List<MovingObstacle> obstacles,float horizon)
        {
            if(horizon<=0)return 0;
            int n=Mathf.Max(1,Mathf.CeilToInt(horizon/0.09f));
            for(int i=1;i<=n;i++)
            {
                float d=horizon*i/n;var pose=PoseAfter(car.Pose,d,index,part,out _,out _);
                float t=d/Mathf.Max(0.7f,Mathf.Abs(car.Speed));
                if(!CollisionModel.Free(pose,car,map,walls,obstacles,0,0.05f)||!CollisionModel.Free(pose,car,map,walls,obstacles,Mathf.Min(t,1.8f),0.05f))return horizon*(i-1)/n;
            }
            return horizon;
        }
    }
}
