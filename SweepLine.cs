using CGUtilities;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace CGAlgorithms.Algorithms.SegmentIntersection
{
    public class SweepLine : Algorithm
    {
        const double eps = 1e-9;
        const double pointEps = 1e-6;

        private enum EventType
        {
            LeftEndpoint = 0,
            Intersection = 1,
            Vertical = 2,
            RightEndpoint = 3
        }

        private class Seg
        {
            public int Id;
            public Point Left;
            public Point Right;
            public double Slope;
            public bool IsVertical;
            public bool InActive;

            public Seg(int id, Line line)
            {
                Id = id;
                if (line.Start.X < line.End.X - eps ||
                    (Math.Abs(line.Start.X - line.End.X) <= eps && line.Start.Y <= line.End.Y))
                {
                    Left = line.Start;
                    Right = line.End;
                }
                else
                {
                    Left = line.End;
                    Right = line.Start;
                }

                double dx = Right.X - Left.X;
                IsVertical = Math.Abs(dx) <= eps;
                Slope = IsVertical ? double.PositiveInfinity : (Right.Y - Left.Y) / dx;
            }

            // probe segment for querying neighbors around a point
            public Seg(Point p)
            {
                Id = -1;
                Left = p;
                Right = p;
                Slope = 0;
                IsVertical = false;
            }

            public double GetY(double x)
            {
                if (IsVertical || Id == -1) return Left.Y;
                return Left.Y + Slope * (x - Left.X);
            }
        }

        private class SweepEvent : IComparable<SweepEvent>
        {
            public Point Pt;
            public EventType Type;
            public Seg First;
            public Seg Second;

            public SweepEvent(Point pt, EventType type, Seg first, Seg second = null)
            {
                Pt = pt;
                Type = type;
                First = first;
                Second = second;
            }

            public int CompareTo(SweepEvent other)
            {
                if (Math.Abs(Pt.X - other.Pt.X) > eps) return Pt.X.CompareTo(other.Pt.X);
                if (Math.Abs(Pt.Y - other.Pt.Y) > eps) return Pt.Y.CompareTo(other.Pt.Y);
                if (Type != other.Type) return Type.CompareTo(other.Type);
                int c1 = First.Id.CompareTo(other.First.Id);
                if (c1 != 0) return c1;
                int id2a = Second == null ? -1 : Second.Id;
                int id2b = other.Second == null ? -1 : other.Second.Id;
                return id2a.CompareTo(id2b);
            }
        }

        // simple AVL tree for the active status structure, O(log n) add/remove/above/below
        private class StatusTree
        {
            private class Node
            {
                public Seg Seg;
                public Node Left, Right;
                public int Height = 1;
                public Node(Seg seg) { Seg = seg; }
            }

            private Node root;
            private readonly Comparison<Seg> cmp;

            public StatusTree(Comparison<Seg> comparison) { cmp = comparison; }

            public void Add(Seg seg) { root = Insert(root, seg); }

            public bool Remove(Seg seg)
            {
                bool removed = false;
                root = Delete(root, seg, ref removed);
                return removed;
            }

            public Seg FindAbove(Seg target)
            {
                Seg best = null;
                Node cur = root;
                while (cur != null)
                {
                    if (cmp(cur.Seg, target) > 0)
                    {
                        best = cur.Seg;
                        cur = cur.Left;
                    }
                    else
                    {
                        cur = cur.Right;
                    }
                }
                return best;
            }

            public Seg FindBelow(Seg target)
            {
                Seg best = null;
                Node cur = root;
                while (cur != null)
                {
                    if (cmp(cur.Seg, target) < 0)
                    {
                        best = cur.Seg;
                        cur = cur.Right;
                    }
                    else
                    {
                        cur = cur.Left;
                    }
                }
                return best;
            }

            // range query for vertical segments in O(log n + k)
            public void CollectInYRange(double x, double yMin, double yMax, List<Seg> hits)
            {
                Collect(root, x, yMin, yMax, hits);
            }

            private void Collect(Node node, double x, double yMin, double yMax, List<Seg> hits)
            {
                if (node == null) return;
                double y = node.Seg.GetY(x);
                if (y >= yMin - eps) Collect(node.Left, x, yMin, yMax, hits);
                if (y >= yMin - eps && y <= yMax + eps) hits.Add(node.Seg);
                if (y <= yMax + eps) Collect(node.Right, x, yMin, yMax, hits);
            }

            private Node Insert(Node node, Seg seg)
            {
                if (node == null) return new Node(seg);
                int c = cmp(seg, node.Seg);
                if (c < 0) node.Left = Insert(node.Left, seg);
                else if (c > 0) node.Right = Insert(node.Right, seg);
                else return node;
                return Balance(node);
            }

            private Node Delete(Node node, Seg seg, ref bool removed)
            {
                if (node == null) return null;
                int c = cmp(seg, node.Seg);
                if (c < 0) node.Left = Delete(node.Left, seg, ref removed);
                else if (c > 0) node.Right = Delete(node.Right, seg, ref removed);
                else
                {
                    removed = true;
                    if (node.Left == null) return node.Right;
                    if (node.Right == null) return node.Left;
                    Node succ = node.Right;
                    while (succ.Left != null) succ = succ.Left;
                    node.Seg = succ.Seg;
                    bool dummy = false;
                    node.Right = Delete(node.Right, succ.Seg, ref dummy);
                }
                return Balance(node);
            }

            private static int H(Node n) { return n == null ? 0 : n.Height; }

            private static void Update(Node n)
            {
                n.Height = 1 + Math.Max(H(n.Left), H(n.Right));
            }

            private static Node RotateRight(Node y)
            {
                Node x = y.Left;
                y.Left = x.Right;
                x.Right = y;
                Update(y);
                Update(x);
                return x;
            }

            private static Node RotateLeft(Node x)
            {
                Node y = x.Right;
                x.Right = y.Left;
                y.Left = x;
                Update(x);
                Update(y);
                return y;
            }

            private static Node Balance(Node n)
            {
                Update(n);
                int bf = H(n.Left) - H(n.Right);
                if (bf > 1)
                {
                    if (H(n.Left.Left) < H(n.Left.Right)) n.Left = RotateLeft(n.Left);
                    return RotateRight(n);
                }
                if (bf < -1)
                {
                    if (H(n.Right.Right) < H(n.Right.Left)) n.Right = RotateRight(n.Right);
                    return RotateLeft(n);
                }
                return n;
            }
        }

        private double sweepX;
        private bool compareAfter;

        private int CompareSegments(Seg a, Seg b)
        {
            if (a.Id == b.Id) return 0;

            double ya = a.GetY(sweepX);
            double yb = b.GetY(sweepX);
            if (Math.Abs(ya - yb) > eps) return ya.CompareTo(yb);

            if (Math.Abs(a.Slope - b.Slope) > eps)
                return compareAfter ? a.Slope.CompareTo(b.Slope) : b.Slope.CompareTo(a.Slope);

            return a.Id.CompareTo(b.Id);
        }

        public override void Run(List<Point> points, List<Line> lines, List<Polygon> polygons, ref List<Point> outPoints, ref List<Line> outLines, ref List<Polygon> outPolygons)
        {
            if (outPoints == null) outPoints = new List<Point>();
            if (outLines == null) outLines = new List<Line>();
            if (outPolygons == null) outPolygons = new List<Polygon>();

            if (lines == null || lines.Count < 2)
                return;

            var events = new SortedSet<SweepEvent>();
            var active = new StatusTree(CompareSegments);
            var checkedPairs = new HashSet<long>();
            var seenPoints = new HashSet<Tuple<long, long>>();
            var verticals = new List<Seg>();

            for (int i = 0; i < lines.Count; i++)
            {
                var s = new Seg(i, lines[i]);
                if (s.IsVertical)
                {
                    verticals.Add(s);
                    events.Add(new SweepEvent(s.Left, EventType.Vertical, s));
                }
                else
                {
                    events.Add(new SweepEvent(s.Left, EventType.LeftEndpoint, s));
                    events.Add(new SweepEvent(s.Right, EventType.RightEndpoint, s));
                }
            }

            // check vertical segments that touch at an endpoint on the same x
            if (verticals.Count > 1)
            {
                verticals.Sort((a, b) =>
                {
                    if (Math.Abs(a.Left.X - b.Left.X) > eps) return a.Left.X.CompareTo(b.Left.X);
                    return a.Left.Y.CompareTo(b.Left.Y);
                });
                for (int i = 1; i < verticals.Count; i++)
                {
                    if (Math.Abs(verticals[i].Left.X - verticals[i - 1].Left.X) <= eps &&
                        Math.Abs(verticals[i].Left.Y - verticals[i - 1].Right.Y) <= eps)
                    {
                        AddUniquePoint(outPoints, seenPoints, verticals[i].Left);
                    }
                }
            }

            var rangeHits = new List<Seg>();
            var crossing = new List<Seg>();
            var crossingIds = new HashSet<int>();

            while (events.Count > 0)
            {
                SweepEvent curr = events.Min;
                events.Remove(curr);

                if (curr.Type == EventType.LeftEndpoint)
                {
                    Seg s = curr.First;
                    sweepX = curr.Pt.X;
                    compareAfter = true;

                    active.Add(s);
                    s.InActive = true;

                    Seg above = active.FindAbove(s);
                    Seg below = active.FindBelow(s);
                    CheckIntersection(s, above, curr.Pt.X, events, checkedPairs, outPoints, seenPoints);
                    CheckIntersection(s, below, curr.Pt.X, events, checkedPairs, outPoints, seenPoints);
                }
                else if (curr.Type == EventType.Intersection)
                {
                    Point pt = curr.Pt;
                    crossing.Clear();
                    crossingIds.Clear();

                    CollectCrossing(curr.First, crossing, crossingIds);
                    CollectCrossing(curr.Second, crossing, crossingIds);

                    // drain any other intersection events at the exact same point
                    while (events.Count > 0)
                    {
                        SweepEvent peek = events.Min;
                        if (peek.Type != EventType.Intersection || !SamePoint(peek.Pt, pt))
                            break;
                        events.Remove(peek);
                        CollectCrossing(peek.First, crossing, crossingIds);
                        CollectCrossing(peek.Second, crossing, crossingIds);
                    }

                    if (crossing.Count == 0)
                        continue;

                    sweepX = pt.X;
                    compareAfter = false;

                    // also include any adjacent active segment passing through the same intersection point
                    Seg seed = crossing[0];
                    Seg up = active.FindAbove(seed);
                    while (up != null && Math.Abs(up.GetY(pt.X) - pt.Y) <= pointEps)
                    {
                        CollectCrossing(up, crossing, crossingIds);
                        up = active.FindAbove(up);
                    }
                    Seg dn = active.FindBelow(seed);
                    while (dn != null && Math.Abs(dn.GetY(pt.X) - pt.Y) <= pointEps)
                    {
                        CollectCrossing(dn, crossing, crossingIds);
                        dn = active.FindBelow(dn);
                    }

                    int removedCount = 0;
                    for (int i = 0; i < crossing.Count; i++)
                    {
                        if (active.Remove(crossing[i]))
                        {
                            crossing[i].InActive = false;
                            removedCount++;
                        }
                    }

                    if (removedCount == 0)
                        continue;

                    AddUniquePoint(outPoints, seenPoints, pt);

                    compareAfter = true;
                    Seg lowest = null, highest = null;
                    for (int i = 0; i < crossing.Count; i++)
                    {
                        Seg s = crossing[i];
                        if (s.Right.X > pt.X + eps)
                        {
                            active.Add(s);
                            s.InActive = true;
                            if (lowest == null || CompareSegments(s, lowest) < 0) lowest = s;
                            if (highest == null || CompareSegments(s, highest) > 0) highest = s;
                        }
                    }

                    if (lowest != null)
                    {
                        Seg newAbove = active.FindAbove(highest);
                        Seg newBelow = active.FindBelow(lowest);
                        CheckIntersection(highest, newAbove, pt.X, events, checkedPairs, outPoints, seenPoints);
                        CheckIntersection(lowest, newBelow, pt.X, events, checkedPairs, outPoints, seenPoints);
                    }
                    else
                    {
                        Seg probe = new Seg(pt);
                        Seg above = active.FindAbove(probe);
                        Seg below = active.FindBelow(probe);
                        CheckIntersection(above, below, pt.X, events, checkedPairs, outPoints, seenPoints);
                    }
                }
                else if (curr.Type == EventType.Vertical)
                {
                    Seg v = curr.First;
                    sweepX = v.Left.X;
                    compareAfter = true;

                    rangeHits.Clear();
                    active.CollectInYRange(v.Left.X, v.Left.Y, v.Right.Y, rangeHits);
                    for (int i = 0; i < rangeHits.Count; i++)
                    {
                        double iy = rangeHits[i].GetY(v.Left.X);
                        AddUniquePoint(outPoints, seenPoints, new Point(v.Left.X, iy));
                    }
                }
                else if (curr.Type == EventType.RightEndpoint)
                {
                    Seg s = curr.First;
                    if (!s.InActive)
                        continue;

                    sweepX = curr.Pt.X;
                    compareAfter = false;

                    Seg above = active.FindAbove(s);
                    Seg below = active.FindBelow(s);

                    active.Remove(s);
                    s.InActive = false;
                    CheckIntersection(above, below, curr.Pt.X, events, checkedPairs, outPoints, seenPoints);
                }
            }
        }

        private static void CollectCrossing(Seg s, List<Seg> list, HashSet<int> ids)
        {
            if (s != null && s.InActive && ids.Add(s.Id))
                list.Add(s);
        }

        private void CheckIntersection(Seg s1, Seg s2, double currX, SortedSet<SweepEvent> events, HashSet<long> checkedPairs, List<Point> outPoints, HashSet<Tuple<long, long>> seenPoints)
        {
            if (s1 == null || s2 == null)
                return;

            int minId = Math.Min(s1.Id, s2.Id);
            int maxId = Math.Max(s1.Id, s2.Id);
            long key = ((long)minId << 32) | (uint)maxId;
            if (!checkedPairs.Add(key))
                return;

            Point hit = FindIntersection(s1, s2);
            if (hit == null || hit.X < currX - eps)
                return;

            // if two segments meet right at their shared left endpoint, they are already in post-x order
            if (Math.Abs(hit.X - currX) <= eps && SamePoint(hit, s1.Left) && SamePoint(hit, s2.Left))
            {
                AddUniquePoint(outPoints, seenPoints, hit);
                return;
            }

            events.Add(new SweepEvent(hit, EventType.Intersection, s1, s2));
        }

        private static bool SamePoint(Point a, Point b)
        {
            return Math.Abs(a.X - b.X) <= pointEps && Math.Abs(a.Y - b.Y) <= pointEps;
        }

        private static Point FindIntersection(Seg s1, Seg s2)
        {
            double x1 = s1.Left.X, y1 = s1.Left.Y;
            double x2 = s1.Right.X, y2 = s1.Right.Y;
            double x3 = s2.Left.X, y3 = s2.Left.Y;
            double x4 = s2.Right.X, y4 = s2.Right.Y;

            double denom = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4);
            if (Math.Abs(denom) <= eps)
                return null;

            double t = ((x1 - x3) * (y3 - y4) - (y1 - y3) * (x3 - x4)) / denom;
            double u = -((x1 - x2) * (y1 - y3) - (y1 - y2) * (x1 - x3)) / denom;

            if (t >= -eps && t <= 1.0 + eps && u >= -eps && u <= 1.0 + eps)
                return new Point(x1 + t * (x2 - x1), y1 + t * (y2 - y1));

            return null;
        }

        private static void AddUniquePoint(List<Point> outPoints, HashSet<Tuple<long, long>> seen, Point candidate)
        {
            long kx = (long)Math.Round(candidate.X * 1e6);
            long ky = (long)Math.Round(candidate.Y * 1e6);
            for (long dx = -1; dx <= 1; dx++)
            {
                for (long dy = -1; dy <= 1; dy++)
                {
                    if (seen.Contains(Tuple.Create(kx + dx, ky + dy)))
                        return;
                }
            }
            seen.Add(Tuple.Create(kx, ky));
            outPoints.Add(candidate);
        }

        public override string ToString()
        {
            return "Sweep Line";
        }
    }
}
