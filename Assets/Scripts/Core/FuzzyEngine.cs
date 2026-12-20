using System.Collections.Generic;
using UnityEngine;
namespace AutonomousParking
{
    public enum ParkingPhase { Planning, Approach, Turn, ReverseIn, Waiting, Blocked, Done }
    public sealed class FuzzyResult
    {
        public float Speed,Steering;
        public string DominantRule;
        public List<string> ActiveRules=new List<string>();
    }
    public static class FuzzyEngine
    {
        public static float Trap(float x,float a,float b,float c,float d)
        {
            if(x<=a||x>=d)return 0; if(x>=b&&x<=c)return 1;
            return x<b?(x-a)/(b-a):(d-x)/(d-c);
        }
        public static float Tri(float x,float a,float b,float c)=>Trap(x,a,b,b,c);
        // Mamdani: расстояние до препятствия, кривизна пути, остаток до остановки.
        // Нечёткий регулятор управляет скоростью, геометрический план отвечает за допустимый руль.
        public static FuzzyResult InferSpeed(float clearance, float curvature, float remaining, float steering)
        {
            float near = Mathf.Clamp01((2.3f-clearance)/1.8f);
            float clear = Mathf.Clamp01((clearance-0.8f)/2.5f);
            float bend = Mathf.Clamp01(curvature);
            float end = Mathf.Clamp01((2.0f-remaining)/1.8f);
            float slow = Mathf.Max(near,end);
            float medium = Mathf.Min(1f-slow,Mathf.Max(bend,1f-clear));
            float fast = Mathf.Min(1f-slow,Mathf.Min(clear,1f-bend));
            float num=0,den=0;
            for(int i=0;i<=60;i++)
            {
                float x=i/60f;
                float a=Mathf.Min(slow,Trap(x,-0.01f,0.12f,0.27f,0.5f));
                float b=Mathf.Min(medium,Tri(x,0.25f,0.52f,0.79f));
                float c=Mathf.Min(fast,Trap(x,0.6f,0.82f,1f,1.01f));
                float mu=Mathf.Max(a,Mathf.Max(b,c));num+=mu*x;den+=mu;
            }
            var r=new FuzzyResult{Speed=den>0?num/den:0.35f,Steering=steering};
            if(slow>0)r.ActiveRules.Add($"Близко / конец пути: {slow:F2}");
            if(medium>0)r.ActiveRules.Add($"Поворот / ограниченный обзор: {medium:F2}");
            if(fast>0)r.ActiveRules.Add($"Свободный прямой путь: {fast:F2}");
            r.DominantRule=slow>=medium&&slow>=fast?"Снизить скорость":medium>=fast?"Умеренная скорость":"Свободный путь";
            return r;
        }
    }
}
