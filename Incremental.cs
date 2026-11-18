using CGUtilities;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace CGAlgorithms.Algorithms.ConvexHull
{
    public class Incremental : Algorithm
    {
        public override void Run(List<Point> points, List<Line> lines, List<Polygon> polygons, ref List<Point> outPoints, ref List<Line> outLines, ref List<Polygon> outPolygons)
        {
            if (points == null || points.Count == 0)
                return;

            //sort points 
            List<Point> sorted = new List<Point>(points);
            sorted.Sort((a, b) =>
            {
                if (Math.Abs(a.X - b.X) > Constants.Epsilon)
                    return a.X.CompareTo(b.X);
                if (Math.Abs(a.Y - b.Y) > Constants.Epsilon)
                    return a.Y.CompareTo(b.Y);
                return 0;
            });

            //remove dup points
            List<Point> unique = new List<Point>();
            for (int i = 0; i < sorted.Count; i++){
                if (unique.Count == 0 ||
                    Math.Abs(sorted[i].X - unique[unique.Count - 1].X) > Constants.Epsilon ||
                    Math.Abs(sorted[i].Y - unique[unique.Count - 1].Y) > Constants.Epsilon)
                {
                    unique.Add(sorted[i]);
                }
            }

            if (unique.Count <= 2){
                outPoints = unique;
                return;
            }

            List<Point> lower = new List<Point>();
            foreach (Point p in unique){
                while (lower.Count >= 2 &&
                        HelperMethods.CheckTurn(new Line(lower[lower.Count - 2], lower[lower.Count - 1]), p) != Enums.TurnType.Left)
                {
                    lower.RemoveAt(lower.Count - 1);
                }
                lower.Add(p);
            }

            List<Point> upper = new List<Point>();
            for (int i = unique.Count - 1; i >= 0; i--){
                Point p = unique[i];
                while (upper.Count >= 2 &&
                        HelperMethods.CheckTurn(new Line(upper[upper.Count - 2], upper[upper.Count - 1]), p) != Enums.TurnType.Left)
                {
                    upper.RemoveAt(upper.Count - 1);
                }
                upper.Add(p);
            }

            //collinear
            if (lower.Count == 2 && upper.Count == 2 &&
                lower[0].Equals(upper[1]) && lower[1].Equals(upper[0])){
                outPoints = new List<Point> { lower[0], lower[1] };
                return;
            }

            lower.RemoveAt(lower.Count - 1);
            upper.RemoveAt(upper.Count - 1);

            lower.AddRange(upper);
            outPoints = lower;
        }

        public override string ToString()
        {
            return "Convex Hull - Incremental";
        }
    }
}