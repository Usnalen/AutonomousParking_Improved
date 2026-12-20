using System.Collections.Generic;
using UnityEngine;

namespace AutonomousParking
{
    public sealed class VehicleState
    {
        public Vector2 RearAxle;
        public float Heading,Speed,Steer;
        public readonly float Length,Width,WheelBase,MaxForwardSpeed,MaxReverseSpeed,MaxAcceleration=2f,MaxDeceleration=3.5f,MaxSteer,MinRadius,SensorRange;
        public Color Color;
        public VehicleState(float x,float y,float heading,float length,float width,float minRadius,Color color,float forward=4f,float reverse=2f,float sensorRange=8f)
        {
            RearAxle=new Vector2(x,y); Heading=heading; Length=length; Width=width;
            WheelBase=length*0.72f; MinRadius=Mathf.Max(minRadius,0.5f); MaxSteer=Mathf.Atan(WheelBase/MinRadius);
            MaxForwardSpeed=forward;MaxReverseSpeed=reverse;SensorRange=sensorRange;Color=color;
        }
        public ParkingPose Pose=>new ParkingPose(RearAxle,Heading);
        public Vector2 Forward=>new Vector2(Mathf.Cos(Heading),Mathf.Sin(Heading));
        public const float RearOverhangRatio=0.13f;
        public const float CenterOffsetRatio=0.5f-RearOverhangRatio;
        public Vector2 Center=>RearAxle+Forward*(Length*CenterOffsetRatio);
        public Vector2[] Corners=>Geometry2D.Corners(RearAxle,Heading,Length,Width);
        public void SetPose(ParkingPose pose){RearAxle=pose.Rear;Heading=pose.Heading;}
        public VehicleState Clone(){var c=new VehicleState(RearAxle.x,RearAxle.y,Heading,Length,Width,MinRadius,Color,MaxForwardSpeed,MaxReverseSpeed,SensorRange);c.Speed=Speed;c.Steer=Steer;return c;}
        public void Step(float dt,float targetSpeed,float normalizedSteer)
        {
            targetSpeed=Mathf.Clamp(targetSpeed,-MaxReverseSpeed,MaxForwardSpeed);
            float old=Speed; Speed=Mathf.MoveTowards(Speed,targetSpeed,(Mathf.Abs(targetSpeed)<Mathf.Abs(Speed)||targetSpeed*Speed<0?MaxDeceleration:MaxAcceleration)*dt);
            Steer=Mathf.Clamp(normalizedSteer,-1,1)*MaxSteer;
            SetPose(Pose.Advance((old+Speed)*0.5f*dt,Mathf.Tan(Steer)/WheelBase));
        }
        public bool IsColliding(MapData map,List<MovingObstacle> obstacles)=>!CollisionModel.Free(Pose,this,map,map.CollisionRects(),obstacles,0,0.02f);
    }
}
