using CGUtilities;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace CGAlgorithms.Algorithms.PolygonTriangulation
{
    public class MonotonePartitioning : Algorithm
    {
        enum VertexType { Start, End, Split, Merge, Regular }

        const double eps = 1e-9;

        List<Point> vertices;
        VertexType[] type;
        int[] helper;
        int n;
        int currentVertex;
        EdgeTree statusTree;
        List<Line> diagonals;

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
                    MakeMonotone(polygonPoints, outLines);
                }
            }
            else if (lines != null && lines.Count >= 3)
            {
                MakeMonotone(lines.Select(l => l.Start).ToList(), outLines);
            }
            else if (points != null && points.Count >= 3)
            {
                MakeMonotone(points, outLines);
            }
        }

        private void MakeMonotone(List<Point> polygonPoints, List<Line> outLines)
        {
            vertices = PrepareVertices(polygonPoints);
            n = vertices.Count;
            if (n <= 3) return;

            diagonals = outLines;
            type = new VertexType[n];
            helper = new int[n];
            for (int i = 0; i < n; i++)
                type[i] = GetVertexType(i);

            // event queue Q: vertices from top to bottom
            List<int> events = Enumerable.Range(0, n).ToList();
            events.Sort((a, b) => a == b ? 0 : (IsBelow(b, a) ? -1 : 1));

            // status T holds edge e_i = (v_i, v_i+1), only edges that have the interior to their right
            statusTree = new EdgeTree(CompareEdges);

            foreach (int i in events)
            {
                currentVertex = i;
                switch (type[i])
                {
                    case VertexType.Start: HandleStartVertex(i); break;
                    case VertexType.End: HandleEndVertex(i); break;
                    case VertexType.Split: HandleSplitVertex(i); break;
                    case VertexType.Merge: HandleMergeVertex(i); break;
                    case VertexType.Regular: HandleRegularVertex(i); break;
                }
            }
        }

        private void HandleStartVertex(int i)
        {
            statusTree.Add(i);
            helper[i] = i;
        }

        private void HandleEndVertex(int i)
        {
            int e = Prev(i);
            if (type[helper[e]] == VertexType.Merge)
                AddDiagonal(i, helper[e]);
            statusTree.Remove(e);
        }

        private void HandleSplitVertex(int i)
        {
            int ej = LeftEdge();
            if (ej != -1)
            {
                AddDiagonal(i, helper[ej]);
                helper[ej] = i;
            }
            statusTree.Add(i);
            helper[i] = i;
        }

        private void HandleMergeVertex(int i)
        {
            int e = Prev(i);
            if (type[helper[e]] == VertexType.Merge)
                AddDiagonal(i, helper[e]);
            statusTree.Remove(e);

            int ej = LeftEdge();
            if (ej != -1)
            {
                if (type[helper[ej]] == VertexType.Merge)
                    AddDiagonal(i, helper[ej]);
                helper[ej] = i;
            }
        }

        private void HandleRegularVertex(int i)
        {
            // interior lies to the right of v_i when we are going down the left chain
            if (IsBelow(Next(i), i))
            {
                int e = Prev(i);
                if (type[helper[e]] == VertexType.Merge)
                    AddDiagonal(i, helper[e]);
                statusTree.Remove(e);
                statusTree.Add(i);
                helper[i] = i;
            }
            else
            {
                int ej = LeftEdge();
                if (ej != -1)
                {
                    if (type[helper[ej]] == VertexType.Merge)
                        AddDiagonal(i, helper[ej]);
                    helper[ej] = i;
                }
            }
        }

        private VertexType GetVertexType(int i)
        {
            bool prevBelow = IsBelow(Prev(i), i);
            bool nextBelow = IsBelow(Next(i), i);
            bool convex = Cross(vertices[Prev(i)], vertices[i], vertices[Next(i)]) > 0;

            if (prevBelow && nextBelow) return convex ? VertexType.Start : VertexType.Split;
            if (!prevBelow && !nextBelow) return convex ? VertexType.End : VertexType.Merge;
            return VertexType.Regular;
        }

        // p is below q if p.y < q.y, or same y and p.x > q.x (index breaks exact duplicates)
        private bool IsBelow(int p, int q)
        {
            if (Math.Abs(vertices[p].Y - vertices[q].Y) > eps) return vertices[p].Y < vertices[q].Y;
            if (Math.Abs(vertices[p].X - vertices[q].X) > eps) return vertices[p].X > vertices[q].X;
            return p > q;
        }

        // edge directly left of the current vertex, O(log n)
        private int LeftEdge()
        {
            return statusTree.FindLeft(-1);
        }

        // -1 stands for the current vertex itself, used as the search key
        private int CompareEdges(int a, int b)
        {
            if (a == b) return 0;
            double xa = EdgeX(a), xb = EdgeX(b);
            if (Math.Abs(xa - xb) > eps) return xa.CompareTo(xb);
            return a.CompareTo(b);
        }

        // x of edge e on the sweep line passing through the current vertex
        private double EdgeX(int e)
        {
            double y = vertices[currentVertex].Y;
            if (e == -1) return vertices[currentVertex].X;

            Point upper = vertices[e], lower = vertices[Next(e)];
            double dy = lower.Y - upper.Y;
            if (Math.Abs(dy) < eps) return upper.X; // horizontal edge
            return upper.X + (y - upper.Y) / dy * (lower.X - upper.X);
        }

        private void AddDiagonal(int a, int b)
        {
            diagonals.Add(new Line(vertices[a], vertices[b]));
        }

        private int Prev(int i) { return (i - 1 + n) % n; }
        private int Next(int i) { return (i + 1) % n; }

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

        // simple AVL tree for the sweep line status T
        private class EdgeTree
        {
            private class Node
            {
                public int Edge;
                public Node Left, Right;
                public int Height = 1;
                public Node(int edge) { Edge = edge; }
            }

            private Node root;
            private readonly Comparison<int> cmp;

            public EdgeTree(Comparison<int> comparison) { cmp = comparison; }

            public void Add(int edge) { root = Insert(root, edge); }
            public void Remove(int edge) { root = Delete(root, edge); }

            public int FindLeft(int key)
            {
                int best = -1;
                Node cur = root;
                while (cur != null)
                {
                    if (cmp(cur.Edge, key) < 0)
                    {
                        best = cur.Edge;
                        cur = cur.Right;
                    }
                    else
                    {
                        cur = cur.Left;
                    }
                }
                return best;
            }

            private Node Insert(Node node, int edge)
            {
                if (node == null) return new Node(edge);
                int c = cmp(edge, node.Edge);
                if (c < 0) node.Left = Insert(node.Left, edge);
                else if (c > 0) node.Right = Insert(node.Right, edge);
                else return node;
                return Balance(node);
            }

            private Node Delete(Node node, int edge)
            {
                if (node == null) return null;
                int c = cmp(edge, node.Edge);
                if (c < 0) node.Left = Delete(node.Left, edge);
                else if (c > 0) node.Right = Delete(node.Right, edge);
                else
                {
                    if (node.Left == null) return node.Right;
                    if (node.Right == null) return node.Left;
                    Node succ = node.Right;
                    while (succ.Left != null) succ = succ.Left;
                    node.Edge = succ.Edge;
                    node.Right = Delete(node.Right, succ.Edge);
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

        public override string ToString()
        {
            return "Monotone Partitioning";
        }
    }
}
