using System.Collections.Generic;
using UnityEngine;
namespace AutonomousParking
{
    public sealed class MovingObstacle
    {
        public VehicleState Vehicle;
        public Vector2 Velocity;
        private Vector2 desired;
        public bool IsAlive{get;private set;}=true;
        public bool IsStatic=>desired.sqrMagnitude<0.0001f;
        public MovingObstacle(VehicleState vehicle,Vector2 direction,float speed)
        {
            Vehicle=vehicle;desired=direction.normalized*speed;Velocity=desired;
            if(desired.sqrMagnitude>0.001f)Vehicle.Heading=Mathf.Atan2(desired.y,desired.x);
        }
        public MovingObstacle Snapshot()=>new MovingObstacle(Vehicle.Clone(),Vector2.zero,0);
        public Vector2 Predict(float t)=>Vehicle.RearAxle+Velocity*t;
        public void Step(float dt,MapData map,VehicleState player,List<MovingObstacle> others,List<Rect> walls)
        {
            if(!IsAlive||IsStatic)return;
            Vector2 dir=desired.normalized;
            float speed=Mathf.MoveTowards(Velocity.magnitude,desired.magnitude,2f*dt);
            var look=new ParkingPose(Vehicle.RearAxle+dir*(speed*dt+speed*speed/7f+0.18f),Vehicle.Heading);
            if(!Clear(look,player,others,walls))speed=Mathf.MoveTowards(Velocity.magnitude,0,3.5f*dt);
            var p=new ParkingPose(Vehicle.RearAxle+dir*speed*dt,Vehicle.Heading);
            if(!Clear(p,player,others,walls)){Velocity=Vector2.zero;Vehicle.Speed=0;return;}
            Velocity=dir*speed;Vehicle.Speed=speed;Vehicle.SetPose(p);
            float m=Vehicle.Length+0.5f;
            if(p.Rear.x < -m||p.Rear.x>map.worldWidth+m||p.Rear.y < -m||p.Rear.y>map.worldHeight+m)IsAlive=false;
        }
        private bool Clear(ParkingPose pose,VehicleState player,List<MovingObstacle> others,List<Rect> walls)
        {
            if(CollisionModel.Overlap(pose,Vehicle.Length,Vehicle.Width,player.Pose,player.Length,player.Width,0.07f))return false;
            foreach(var w in walls)if(CollisionModel.Wall(pose,Vehicle.Length,Vehicle.Width,w,0.025f))return false;
            foreach(var o in others)if(o!=this&&o.IsAlive&&CollisionModel.Overlap(pose,Vehicle.Length,Vehicle.Width,o.Vehicle.Pose,o.Vehicle.Length,o.Vehicle.Width,0.04f))return false;
            return true;
        }
    }
}
