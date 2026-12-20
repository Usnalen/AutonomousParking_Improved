using System.Collections.Generic;
using UnityEngine;

namespace AutonomousParking
{
    public static class CollisionModel
    {
        // SAT с четырьмя осями без выделения массивов на каждом шаге поиска.
        public static bool Overlap(ParkingPose a, float al, float aw, ParkingPose b, float bl, float bw, float padding = 0f)
        {
            Vector2 u = new Vector2(Mathf.Cos(a.Heading), Mathf.Sin(a.Heading)), v = new Vector2(-u.y,u.x);
            Vector2 s = new Vector2(Mathf.Cos(b.Heading), Mathf.Sin(b.Heading)), t = new Vector2(-s.y,s.x);
            Vector2 d = b.Rear + s*(bl*VehicleState.CenterOffsetRatio) - a.Rear - u*(al*VehicleState.CenterOffsetRatio);
            float x=al*0.5f+padding, y=aw*0.5f+padding, z=bl*0.5f, w=bw*0.5f;
            return Axis(d,u,u,v,s,t,x,y,z,w) && Axis(d,v,u,v,s,t,x,y,z,w) && Axis(d,s,u,v,s,t,x,y,z,w) && Axis(d,t,u,v,s,t,x,y,z,w);
        }
        private static bool Axis(Vector2 d, Vector2 axis, Vector2 u, Vector2 v, Vector2 s, Vector2 t,float x,float y,float z,float w)
        {
            return Mathf.Abs(Vector2.Dot(d,axis)) <= x*Mathf.Abs(Vector2.Dot(axis,u))+y*Mathf.Abs(Vector2.Dot(axis,v))+z*Mathf.Abs(Vector2.Dot(axis,s))+w*Mathf.Abs(Vector2.Dot(axis,t));
        }
        public static bool Wall(ParkingPose p, float l, float w, Rect r, float padding = 0f)
            => Overlap(p,l,w,new ParkingPose(new Vector2(r.xMin+r.width*VehicleState.RearOverhangRatio,r.center.y),0),r.width,r.height,padding);
        public static bool InBounds(ParkingPose p, float l,float w,MapData map,float padding = 0f)
        {
            float c=Mathf.Cos(p.Heading), s=Mathf.Sin(p.Heading);
            Vector2 center=p.Rear+new Vector2(c,s)*l*VehicleState.CenterOffsetRatio;
            float ex=Mathf.Abs(c)*(l*0.5f+padding)+Mathf.Abs(s)*(w*0.5f+padding), ey=Mathf.Abs(s)*(l*0.5f+padding)+Mathf.Abs(c)*(w*0.5f+padding);
            return center.x-ex>=0 && center.x+ex<=map.worldWidth && center.y-ey>=0 && center.y+ey<=map.worldHeight;
        }
        public static bool Free(ParkingPose p, VehicleState car, MapData map,List<Rect> walls,List<MovingObstacle> obstacles,float future,float padding)
        {
            if (!InBounds(p,car.Length,car.Width,map,padding)) return false;
            foreach(var wall in walls) if(Wall(p,car.Length,car.Width,wall,padding)) return false;
            foreach(var o in obstacles) if(o.IsAlive && Overlap(p,car.Length,car.Width,new ParkingPose(o.Predict(future),o.Vehicle.Heading),o.Vehicle.Length,o.Vehicle.Width,padding)) return false;
            return true;
        }
    }
}
