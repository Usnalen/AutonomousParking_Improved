using System;
using System.Collections.Generic;
using UnityEngine;

namespace AutonomousParking
{
    // Короткий участок пути с постоянной кривизной. Длина всегда положительна.
    public struct PathSegment
    {
        public float Length, Curvature;
        public int Gear;
        public PathSegment(float length, float curvature, int gear) { Length = length; Curvature = curvature; Gear = gear; }
    }

    public struct ParkingPose
    {
        public Vector2 Rear;
        public float Heading;
        public ParkingPose(Vector2 rear, float heading) { Rear = rear; Heading = heading; }
        public ParkingPose Advance(float signedDistance, float curvature)
        {
            float end = Heading + signedDistance * curvature;
            Vector2 p;
            if (Mathf.Abs(curvature) < 0.00001f)
                p = Rear + new Vector2(Mathf.Cos(Heading), Mathf.Sin(Heading)) * signedDistance;
            else
                p = Rear + new Vector2(Mathf.Sin(end) - Mathf.Sin(Heading), Mathf.Cos(Heading) - Mathf.Cos(end)) / curvature;
            return new ParkingPose(p, Geometry2D.NormalizeAngle(end));
        }
        public ParkingPose Advance(PathSegment segment, float distance) => Advance(segment.Gear * distance, segment.Curvature);
    }

    // Hybrid A*: поза непрерывна, ячейки x/y/угла используются только для закрытого множества.
    // Аналитическое соединение (6 семейств Дубинса, в обоих направлениях) обеспечивает точную конечную позу.
    public sealed class PathPlanner
    {
        private sealed class Node
        {
            public ParkingPose Pose;
            public Node Parent;
            public PathSegment Segment;
            public float G, F;
            public int Gear;
        }
        private readonly VehicleState vehicle;
        private readonly MapData map;
        private readonly ParkingPose goal;
        private readonly List<Rect> walls;
        private readonly List<MovingObstacle> obstacles;
        private readonly List<Node> heap = new List<Node>();
        private readonly Dictionary<long, float> best = new Dictionary<long, float>();
        private readonly float radius, cell;
        private int expanded;
        public bool Finished { get; private set; }
        public List<PathSegment> Result { get; private set; }
        public int Expanded => expanded;
        public PathPlanner(VehicleState car, MapData map, List<MovingObstacle> dynamicObstacles, ParkingPose goal, int initialGear = 0)
        {
            vehicle = car; this.map = map; this.goal = goal;
            radius = car.MinRadius; cell = Mathf.Clamp(radius * 0.16f, 0.25f, 0.65f);
            walls = map.CollisionRects(); obstacles = new List<MovingObstacle>();
            // Снимок препятствий: поиск не опирается на меняющиеся во время него координаты.
            foreach (var o in dynamicObstacles) if (o.IsAlive) obstacles.Add(o.Snapshot());
            var start = new ParkingPose(car.RearAxle, car.Heading);
            if (!Free(start) || !Free(goal)) { Finished = true; return; }
            var n = new Node { Pose = start, G = 0, F = H(start), Gear = initialGear };
            Push(n); best[Key(n)] = 0;
        }
        private float H(ParkingPose p) => Vector2.Distance(p.Rear, goal.Rear) + 0.55f * radius * Mathf.Abs(Geometry2D.NormalizeAngle(p.Heading - goal.Heading));
        private long Key(Node n)
        {
            int x = Mathf.RoundToInt(n.Pose.Rear.x / cell), y = Mathf.RoundToInt(n.Pose.Rear.y / cell);
            int a = Mathf.RoundToInt((n.Pose.Heading + Mathf.PI) * 36f / (2f * Mathf.PI)) % 36;
            return ((long)(x + 2048) << 28) | ((long)(y + 2048) << 12) | ((long)a << 2) | (uint)(n.Gear + 1);
        }
        private void Push(Node n)
        {
            int i = heap.Count; heap.Add(n);
            while (i > 0) { int p = (i - 1) / 2; if (heap[p].F <= n.F) break; heap[i] = heap[p]; i = p; }
            heap[i] = n;
        }
        private Node Pop()
        {
            Node root = heap[0], last = heap[heap.Count - 1]; heap.RemoveAt(heap.Count - 1);
            if (heap.Count == 0) return root;
            int i = 0;
            while (2 * i + 1 < heap.Count)
            {
                int j = 2 * i + 1; if (j + 1 < heap.Count && heap[j + 1].F < heap[j].F) j++;
                if (heap[j].F >= last.F) break; heap[i] = heap[j]; i = j;
            }
            heap[i] = last; return root;
        }
        public void Advance(int budget)
        {
            if (Finished) return;
            while (budget-- > 0 && heap.Count > 0 && expanded < 24000)
            {
                Node n = Pop(); if (best.TryGetValue(Key(n), out float g) && n.G > g + 0.001f) continue;
                expanded++;
                if (expanded == 1 || expanded % 5 == 0 || H(n.Pose) < radius * 2f)
                {
                    var shot = Connect(n.Pose, n.Gear);
                    if (shot != null)
                    {
                        var path = new List<PathSegment>(); for (Node p = n; p.Parent != null; p = p.Parent) path.Add(p.Segment);
                        path.Reverse(); path.AddRange(shot); Result = Merge(path); Finished = true; return;
                    }
                }
                float step = Mathf.Clamp(radius * 0.32f, 0.65f, 1.35f);
                foreach (int gear in new[] { 1, -1 })
                    foreach (float k in new[] { 0f, 1f, -1f, 0.5f, -0.5f })
                    {
                        var seg = new PathSegment(step, k / radius, gear);
                        if (!SegmentFree(n.Pose, seg)) continue;
                        var child = new Node { Pose = n.Pose.Advance(seg, step), Gear = gear, Parent = n, Segment = seg };
                        child.G = n.G + step * (gear < 0 ? 1.12f : 1f) + (n.Gear != 0 && gear != n.Gear ? 1.8f : 0f) + 0.08f * Mathf.Abs(k);
                        long key = Key(child); if (best.TryGetValue(key, out float prev) && prev <= child.G) continue;
                        best[key] = child.G; child.F = child.G + 1.35f * H(child.Pose); Push(child);
                    }
            }
            if (heap.Count == 0 || expanded >= 24000) Finished = true;
        }
        private bool Free(ParkingPose p) => CollisionModel.Free(p, vehicle, map, walls, obstacles, 0f, 0.12f);
        private bool SegmentFree(ParkingPose start, PathSegment s)
        {
            int count = Mathf.Max(1, Mathf.CeilToInt(s.Length / 0.13f));
            for (int i = 1; i <= count; i++) if (!Free(start.Advance(s, s.Length * i / count))) return false;
            return true;
        }
        private List<PathSegment> Connect(ParkingPose start, int previousGear)
        {
            if (Vector2.Distance(start.Rear, goal.Rear) < 0.001f && Mathf.Abs(Geometry2D.NormalizeAngle(start.Heading - goal.Heading)) < 0.001f) return new List<PathSegment>();
            var candidates = new List<(List<PathSegment> path, float cost)>();
            foreach (int gear in new[] { 1, -1 })
            {
                float offset = gear < 0 ? Mathf.PI : 0f;
                Vector2 v = goal.Rear - start.Rear;
                float d = v.magnitude / radius, angle = Mathf.Atan2(v.y, v.x);
                float a = Mod(start.Heading + offset - angle), b = Mod(goal.Heading + offset - angle);
                for (int type = 0; type < 6; type++)
                {
                    if (!Dubins(type, a, b, d, out float t, out float p, out float q)) continue;
                    string kind = new[] { "LSL", "RSR", "LSR", "RSL", "RLR", "LRL" }[type];
                    float[] lengths = { t, p, q }; var path = new List<PathSegment>(); float total = 0;
                    for (int i = 0; i < 3; i++)
                    {
                        float l = lengths[i] * radius; if (l < 0.0001f) continue;
                        float k = (kind[i] == 'L' ? 1 : kind[i] == 'R' ? -1 : 0) * gear / radius;
                        path.Add(new PathSegment(l, k, gear)); total += l;
                    }
                    candidates.Add((path, total * (gear < 0 ? 1.12f : 1f) + (previousGear != 0 && previousGear != gear ? 1.8f : 0f)));
                }
            }
            candidates.Sort((x, y) => x.cost.CompareTo(y.cost));
            foreach (var candidate in candidates)
            {
                ParkingPose p = start; bool clear = true;
                foreach (var s in candidate.path)
                {
                    if (!SegmentFree(p, s)) { clear = false; break; }
                    p = p.Advance(s, s.Length);
                }
                if (clear && Vector2.Distance(p.Rear, goal.Rear) < 0.025f && Mathf.Abs(Geometry2D.NormalizeAngle(p.Heading - goal.Heading)) < 0.01f) return candidate.path;
            }
            return null;
        }
        private static float Mod(float v) { float m = v % (2f * Mathf.PI); return m < 0 ? m + 2f * Mathf.PI : m; }
        private static bool Dubins(int type, float a, float b, float d, out float t, out float p, out float q)
        {
            float sa = Mathf.Sin(a), sb = Mathf.Sin(b), ca = Mathf.Cos(a), cb = Mathf.Cos(b), c = Mathf.Cos(a - b), v, z;
            t = p = q = 0f;
            switch (type)
            {
                case 0: v = 2 + d*d - 2*c + 2*d*(sa-sb); if (v < 0) return false; z = Mathf.Atan2(cb-ca, d+sa-sb); t=Mod(-a+z); p=Mathf.Sqrt(v); q=Mod(b-z); break;
                case 1: v = 2 + d*d - 2*c + 2*d*(-sa+sb); if (v < 0) return false; z = Mathf.Atan2(ca-cb, d-sa+sb); t=Mod(a-z); p=Mathf.Sqrt(v); q=Mod(-b+z); break;
                case 2: v = -2 + d*d + 2*c + 2*d*(sa+sb); if (v < 0) return false; p=Mathf.Sqrt(v); z=Mathf.Atan2(-ca-cb,d+sa+sb)-Mathf.Atan2(-2f,p); t=Mod(-a+z); q=Mod(-b+z); break;
                case 3: v = d*d - 2 + 2*c - 2*d*(sa+sb); if (v < 0) return false; p=Mathf.Sqrt(v); z=Mathf.Atan2(ca+cb,d-sa-sb)-Mathf.Atan2(2f,p); t=Mod(a-z); q=Mod(b-z); break;
                case 4: v=(6-d*d+2*c+2*d*(sa-sb))/8; if (Mathf.Abs(v)>1) return false; p=Mod(2*Mathf.PI-Mathf.Acos(v)); t=Mod(a-Mathf.Atan2(ca-cb,d-sa+sb)+p/2); q=Mod(a-b-t+p); break;
                default: v=(6-d*d+2*c+2*d*(-sa+sb))/8; if (Mathf.Abs(v)>1) return false; p=Mod(2*Mathf.PI-Mathf.Acos(v)); t=Mod(-a-Mathf.Atan2(ca-cb,d+sa-sb)+p/2); q=Mod(b-a-t+p); break;
            }
            return true;
        }
        public static List<PathSegment> Merge(IEnumerable<PathSegment> source)
        {
            var result = new List<PathSegment>();
            foreach (var s in source)
            {
                if (s.Length < 0.0001f) continue;
                int i = result.Count - 1;
                if (i >= 0 && result[i].Gear == s.Gear && Mathf.Abs(result[i].Curvature-s.Curvature) < 0.00001f)
                { var last = result[i]; last.Length += s.Length; result[i] = last; }
                else result.Add(s);
            }
            return result;
        }
    }
}
