using System.Collections.Generic;
using UnityEngine;
namespace AutonomousParking
{
    public sealed class SensorReadings
    {
        public float[] Rays=new float[12]; // метр, расстояние от центра до попадания
        public float Front=>Mathf.Min(Rays[0],Mathf.Min(Rays[1],Rays[11]));
        public float Rear=>Mathf.Min(Rays[6],Mathf.Min(Rays[5],Rays[7]));
        public float Left=>Mathf.Min(Rays[3],Mathf.Min(Rays[2],Rays[4]));
        public float Right=>Mathf.Min(Rays[9],Mathf.Min(Rays[8],Rays[10]));
    }
    public sealed class RangeSensors
    {
        public static readonly float[] Angles={0,30,60,90,120,150,180,-150,-120,-90,-60,-30};
        public SensorReadings Measure(VehicleState car,MapData map,List<MovingObstacle> obstacles)
        {
            var result=new SensorReadings();var walls=map.CollisionRects();
            // Границы — четыре тонкие стены.
            walls.Add(new Rect(-0.02f,0,0.02f,map.worldHeight));walls.Add(new Rect(map.worldWidth,0,0.02f,map.worldHeight));
            walls.Add(new Rect(0,-0.02f,map.worldWidth,0.02f));walls.Add(new Rect(0,map.worldHeight,map.worldWidth,0.02f));
            for(int i=0;i<12;i++)
            {
                float a=car.Heading+Angles[i]*Mathf.Deg2Rad;Vector2 p=car.Center,q=p+new Vector2(Mathf.Cos(a),Mathf.Sin(a))*car.SensorRange;
                float best=car.SensorRange;
                foreach(var w in walls)if(Geometry2D.SegmentRect(p,q,w,out float t))best=Mathf.Min(best,t*car.SensorRange);
                foreach(var o in obstacles)
                {
                    var v=o.Vehicle;Vector2 f=v.Forward,s=new Vector2(-f.y,f.x),d1=p-v.Center,d2=q-v.Center;
                    Vector2 lp=new Vector2(Vector2.Dot(d1,f),Vector2.Dot(d1,s)),lq=new Vector2(Vector2.Dot(d2,f),Vector2.Dot(d2,s));
                    if(Geometry2D.SegmentRect(lp,lq,new Rect(-v.Length/2,-v.Width/2,v.Length,v.Width),out float t))best=Mathf.Min(best,t*car.SensorRange);
                }
                result.Rays[i]=best;
            }
            return result;
        }
    }
}
