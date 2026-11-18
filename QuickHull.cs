using CGUtilities;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace CGAlgorithms.Algorithms.ConvexHull
{
    public class QuickHull : Algorithm
    {
        public override void Run(List<Point> points, List<Line> lines, List<Polygon> polygons, ref List<Point> outPoints, ref List<Line> outLines, ref List<Polygon> outPolygons)
        {
            if (points == null || points.Count == 0)
                return;

            //remove dup points
            List<Point> uniquePoints = HelperMethods.RemoveDuplicatePoints(points);

            if (uniquePoints.Count <= 2){
                outPoints = new List<Point>(uniquePoints);
                return;
            }

            Point minPt = uniquePoints[0];
            Point maxPt = uniquePoints[0];

            for (int i = 1; i < uniquePoints.Count; i++){
                Point p = uniquePoints[i];
                if (p.X < minPt.X - Constants.Epsilon || (Math.Abs(p.X - minPt.X) <= Constants.Epsilon && p.Y < minPt.Y)){
                    minPt = p;
                }
                if (p.X > maxPt.X + Constants.Epsilon || (Math.Abs(p.X - maxPt.X) <= Constants.Epsilon && p.Y > maxPt.Y)){
                    maxPt = p;
                }
            }

            List<Point> leftSet = new List<Point>();
            List<Point> rightSet = new List<Point>();

            Line ab = new Line(minPt, maxPt);
            Line ba = new Line(maxPt, minPt);

            for (int i = 0; i < uniquePoints.Count; i++){
                Point p = uniquePoints[i];
                if (p.Equals(minPt) || p.Equals(maxPt))
                    continue;

                if (HelperMethods.CheckTurn(ab, p) == Enums.TurnType.Left)
                    leftSet.Add(p);
                else if (HelperMethods.CheckTurn(ba, p) == Enums.TurnType.Left)
                    rightSet.Add(p);
            }

            List<Point> hull = new List<Point>();
            hull.Add(minPt);
            FindHull(leftSet, minPt, maxPt, hull);
            hull.Add(maxPt);
            FindHull(rightSet, maxPt, minPt, hull);

            outPoints = hull;
        }

        private void FindHull(List<Point> subset, Point a, Point b, List<Point> hull)
        {
            if (subset.Count == 0)
                return;

            //finding the max perp dist from the line segment ab
            int farthestIndex = -1;
            double maxCross = -1.0;
            Point abVec = a.Vector(b);

            for (int i = 0; i < subset.Count; i++){
                Point p = subset[i];
                double cross = Math.Abs(HelperMethods.CrossProduct(abVec, a.Vector(p)));
                if (cross > maxCross + Constants.Epsilon){
                    maxCross = cross;
                    farthestIndex = i;
                }
            }

            if (farthestIndex == -1)
                return;

            Point c = subset[farthestIndex];

            //create the subsets
            List<Point> leftOfAC = new List<Point>();
            List<Point> leftOfCB = new List<Point>();

            Line ac = new Line(a, c);
            Line cb = new Line(c, b);

            for (int i = 0; i < subset.Count; i++){
                if (i == farthestIndex)
                    continue;

                Point p = subset[i];
                if (HelperMethods.CheckTurn(ac, p) == Enums.TurnType.Left)
                    leftOfAC.Add(p);
                else if (HelperMethods.CheckTurn(cb, p) == Enums.TurnType.Left)
                    leftOfCB.Add(p);
            }

            //recursively find the hull on the subsaets
            FindHull(leftOfAC, a, c, hull);
            hull.Add(c);
            FindHull(leftOfCB, c, b, hull);
        }

        public override string ToString()
        {
            return "Convex Hull - Quick Hull";
        }
    }
}