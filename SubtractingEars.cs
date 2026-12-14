using CGUtilities;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace CGAlgorithms.Algorithms.PolygonTriangulation
{
    public class SubtractingEars : Algorithm
    {
        const double eps = 1e-9;

        List<Point> vertices;
        int[] prev, next;
        bool[] isConvex, isEar, removed;

        public override void Run(List<Point> points, List<Line> lines, List<Polygon> polygons, ref List<Point> outPoints, ref List<Line> outLines, ref List<Polygon> outPolygons)
        {
            if (outPoints == null) outPoints = new List<Point>();
            if (outLines == null) outLines = new List<Line>();
            if (outPolygons == null) outPolygons = new List<Polygon>();

            // CGUI also copies the polygon edges into lines, so only use lines/points when there is no polygon
            if (polygons != null && polygons.Count > 0)
            {
                foreach (Polygon polygon in polygons)
                {
                    List<Point> polygonPoints = new List<Point>();
                    foreach (Line l in polygon.lines)
                        polygonPoints.Add(l.Start);
                    Triangulate(polygonPoints, outLines);
                }
            }
            else if (lines != null && lines.Count >= 3)
            {
                Triangulate(lines.Select(l => l.Start).ToList(), outLines);
            }
            else if (points != null && points.Count >= 3)
            {
                Triangulate(points, outLines);
            }
        }

        private void Triangulate(List<Point> polygonPoints, List<Line> outLines)
        {
            vertices = PrepareVertices(polygonPoints);
            int n = vertices.Count;
            if (n <= 3) return;

            prev = new int[n];
            next = new int[n];
            isConvex = new bool[n];
            isEar = new bool[n];
            removed = new bool[n];

            for (int i = 0; i < n; i++)
            {
                prev[i] = (i - 1 + n) % n;
                next[i] = (i + 1) % n;
            }

            // initialization: convex/reflex in O(n), then ears in O(n^2)
            for (int i = 0; i < n; i++)
                isConvex[i] = CheckConvex(i);

            Queue<int> ears = new Queue<int>();
            for (int i = 0; i < n; i++)
            {
                isEar[i] = CheckEar(i);
                if (isEar[i]) ears.Enqueue(i);
            }

            int remaining = n;
            while (remaining > 3)
            {
                int ear = -1;
                while (ears.Count > 0)
                {
                    int candidate = ears.Dequeue();
                    if (!removed[candidate] && isEar[candidate])
                    {
                        ear = candidate;
                        break;
                    }
                }
                if (ear == -1) ear = FallbackEar(remaining);

                // crop the ear in O(1)
                int p = prev[ear], nx = next[ear];
                outLines.Add(new Line(vertices[p], vertices[nx]));
                next[p] = nx;
                prev[nx] = p;
                removed[ear] = true;
                isEar[ear] = false;
                remaining--;

                if (remaining == 3) break;

                // only the two neighbours can change
                isConvex[p] = CheckConvex(p);
                isConvex[nx] = CheckConvex(nx);

                isEar[p] = CheckEar(p);
                if (isEar[p]) ears.Enqueue(p);
                isEar[nx] = CheckEar(nx);
                if (isEar[nx]) ears.Enqueue(nx);
            }
        }

        private bool CheckConvex(int i)
        {
            return Cross(vertices[prev[i]], vertices[i], vertices[next[i]]) > eps;
        }

        private bool CheckEar(int i)
        {
            if (!isConvex[i]) return false;

            Point a = vertices[prev[i]], b = vertices[i], c = vertices[next[i]];

            // walk the remaining vertices and make sure none of them is inside (or on) triangle abc
            for (int k = next[next[i]]; k != prev[i]; k = next[k])
            {
                Point w = vertices[k];
                if (SamePoint(w, a) || SamePoint(w, b) || SamePoint(w, c)) continue;

                if (Cross(a, b, w) > -eps && Cross(b, c, w) > -eps && Cross(c, a, w) > -eps)
                    return false;
            }
            return true;
        }

        // only reached on nearly degenerate input, takes any convex vertex so the loop never hangs
        private int FallbackEar(int remaining)
        {
            int start = 0;
            while (removed[start]) start++;

            int k = start;
            for (int count = 0; count < remaining; count++)
            {
                if (isConvex[k]) return k;
                k = next[k];
            }
            return start;
        }

        private static List<Point> PrepareVertices(List<Point> input)
        {
            List<Point> result = new List<Point>();
            foreach (Point p in input)
            {
                if (result.Count == 0 || !result[result.Count - 1].Equals(p))
                    result.Add(p);
            }
            while (result.Count > 1 && result[result.Count - 1].Equals(result[0]))
                result.RemoveAt(result.Count - 1);

            // make sure the polygon is counter clockwise
            double area = 0;
            for (int i = 0; i < result.Count; i++)
            {
                Point p = result[i], q = result[(i + 1) % result.Count];
                area += p.X * q.Y - q.X * p.Y;
            }
            if (area < 0) result.Reverse();

            return result;
        }

        private static double Cross(Point a, Point b, Point c)
        {
            return (b.X - a.X) * (c.Y - b.Y) - (b.Y - a.Y) * (c.X - b.X);
        }

        private static bool SamePoint(Point a, Point b)
        {
            return Math.Abs(a.X - b.X) < eps && Math.Abs(a.Y - b.Y) < eps;
        }

        public override string ToString()
        {
            return "Subtracting Ears";
        }
    }
}
