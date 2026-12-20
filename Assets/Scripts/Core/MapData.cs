using System;
using System.Collections.Generic;
using UnityEngine;

namespace AutonomousParking
{
    [Serializable] public class RectData
    {
        public float x,y,width,height;
        public Rect ToRect()=>new Rect(x,y,width,height);
    }
    [Serializable] public class PointData { public float x,y; public Vector2 ToVector()=>new Vector2(x,y); }
    [Serializable] public class CarStartData
    {
        public float x=4f,y=8.5f,heading=0f,length=2.2f,width=1.15f,minRadius=3.6f;
        public float maxForwardSpeed=4f,maxReverseSpeed=2f,sensorRange=8f;
        public int initialDirection=1;
    }
    [Serializable] public class MapData
    {
        public string name="Открытая площадка";
        public float worldWidth=30f,worldHeight=18f;
        public RectData garage=new RectData{x=23f,y=6.5f,width=5f,height=4f};
        public List<RectData> walls=new List<RectData>();
        public CarStartData playerStart=new CarStartData();
        public PointData preGaragePoint=null;
        public static MapData Open()=>new MapData();
        public static MapData Corridor()
        {
            var m=Open(); m.name="Коридор";
            m.walls.Add(new RectData{x=9,y=0,width=0.8f,height=6.4f});
            m.walls.Add(new RectData{x=9,y=11.6f,width=0.8f,height=6.4f});
            return m;
        }
        public static MapData Complex()
        {
            var m=Open(); m.name="Двор с препятствиями";
            m.playerStart.x=3; m.playerStart.y=3; m.playerStart.heading=Mathf.PI/4f;
            m.walls.Add(new RectData{x=8,y=5,width=3,height=3});
            m.walls.Add(new RectData{x=13,y=11,width=3.8f,height=2.5f});
            m.walls.Add(new RectData{x=19,y=1,width=2.5f,height=3});
            return m;
        }
        public float GarageCenterY=>garage.y+garage.height*0.5f;
        public ParkingPose Stage
        {
            get { float x=preGaragePoint==null?garage.x-1.6f:Mathf.Min(preGaragePoint.x,garage.x-0.8f); return new ParkingPose(new Vector2(x,GarageCenterY),Mathf.PI); }
        }
        public ParkingPose Target(VehicleState car)=>new ParkingPose(new Vector2(garage.x+garage.width*0.5f+car.Length*VehicleState.CenterOffsetRatio,GarageCenterY),Mathf.PI);
        public List<Rect> GarageRects()
        {
            const float t=0.32f;
            return new List<Rect>{new Rect(garage.x,garage.y-t,garage.width+t,t),new Rect(garage.x,garage.y+garage.height,garage.width+t,t),new Rect(garage.x+garage.width,garage.y,t,garage.height)};
        }
        public List<Rect> CollisionRects()
        {
            var r=GarageRects(); foreach(var w in walls) r.Add(w.ToRect()); return r;
        }
        public void Validate()
        {
            if(walls==null) walls=new List<RectData>();
            if(worldWidth<8 || worldHeight<8 || worldWidth>120 || worldHeight>120) throw new Exception("Размер карты: от 8 до 120 м.");
            if(garage==null || playerStart==null) throw new Exception("Не заданы гараж или автомобиль.");
            if(playerStart.length<1 || playerStart.width<0.5f || playerStart.minRadius<0.5f || playerStart.maxForwardSpeed<=0 || playerStart.maxReverseSpeed<=0 || playerStart.sensorRange<=0) throw new Exception("Некорректные параметры автомобиля.");
            if(garage.width<playerStart.length+0.5f || garage.height<playerStart.width+0.5f || garage.x<0 || garage.y<0.32f || garage.x+garage.width+0.32f>worldWidth || garage.y+garage.height+0.32f>worldHeight) throw new Exception("Гараж слишком мал или находится за границами карты.");
            foreach(var w in walls) if(w==null || w.width<=0 || w.height<=0) throw new Exception("Некорректная стена.");
        }
    }
}
