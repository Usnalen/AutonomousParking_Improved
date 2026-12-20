using System;
using UnityEngine;

namespace AutonomousParking
{
    public static class Geometry2D
    {
        public static float NormalizeAngle(float a)
        {
            while (a > Mathf.PI) a -= 2f * Mathf.PI;
            while (a < -Mathf.PI) a += 2f * Mathf.PI;
            return a;
        }

        public static Vector2[] Corners(Vector2 rear, float heading, float length, float width)
        {
            Vector2 forward = new Vector2(Mathf.Cos(heading), Mathf.Sin(heading));
            Vector2 side = new Vector2(-forward.y, forward.x);
            Vector2 center = rear + forward * (length * VehicleState.CenterOffsetRatio);
            Vector2 h = forward * (length * 0.5f);
            Vector2 w = side * (width * 0.5f);
            return new[] { center - h - w, center + h - w, center + h + w, center - h + w };
        }

        public static bool IntersectsAabbObb(Rect rect, Vector2[] obb)
        {
            Vector2[] a = {
                new Vector2(rect.xMin, rect.yMin), new Vector2(rect.xMax, rect.yMin),
                new Vector2(rect.xMax, rect.yMax), new Vector2(rect.xMin, rect.yMax)
            };
            return !Separated(a, obb) && !Separated(obb, a);
        }

        public static bool IntersectsObb(Vector2[] a, Vector2[] b)
        {
            return !Separated(a, b) && !Separated(b, a);
        }

        private static bool Separated(Vector2[] a, Vector2[] b)
        {
            for (int i = 0; i < a.Length; i++)
            {
                Vector2 edge = a[(i + 1) % a.Length] - a[i];
                Vector2 axis = new Vector2(-edge.y, edge.x).normalized;
                Project(a, axis, out float amin, out float amax);
                Project(b, axis, out float bmin, out float bmax);
                if (amax < bmin || bmax < amin) return true;
            }
            return false;
        }

        private static void Project(Vector2[] points, Vector2 axis, out float min, out float max)
        {
            min = float.PositiveInfinity;
            max = float.NegativeInfinity;
            foreach (Vector2 p in points)
            {
                float d = Vector2.Dot(p, axis);
                min = Mathf.Min(min, d);
                max = Mathf.Max(max, d);
            }
        }

        public static bool SegmentRect(Vector2 p, Vector2 q, Rect r, out float t)
        {
            float lo = 0f, hi = 1f;
            Vector2 d = q - p;
            bool Clip(float p0, float delta, float min, float max)
            {
                if (Mathf.Abs(delta) < 1e-6f) return p0 >= min && p0 <= max;
                float a = (min - p0) / delta, b = (max - p0) / delta;
                if (a > b) { float tmp = a; a = b; b = tmp; }
                lo = Mathf.Max(lo, a);
                hi = Mathf.Min(hi, b);
                return lo <= hi;
            }
            bool hit = Clip(p.x, d.x, r.xMin, r.xMax) && Clip(p.y, d.y, r.yMin, r.yMax);
            t = lo;
            return hit;
        }

        public static bool SegmentCircle(Vector2 a, Vector2 b, Vector2 center, float radius, out float t)
        {
            Vector2 d = b - a;
            float denom = d.sqrMagnitude;
            t = denom < 1e-8f ? 0f : Mathf.Clamp01(Vector2.Dot(center - a, d) / denom);
            return (a + d * t - center).sqrMagnitude <= radius * radius;
        }
    }
}