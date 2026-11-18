using CGUtilities;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace CGAlgorithms.Algorithms.ConvexHull
{
    public class JarvisMarch : Algorithm
    {
        public override void Run(List<Point> points, List<Line> lines, List<Polygon> polygons, ref List<Point> outPoints, ref List<Line> outLines, ref List<Polygon> outPolygons)
        {
            if (points == null || points.Count == 0)
                return;

            //remove dup points
            List<Point> uniquePoints = HelperMethods.RemoveDuplicatePoints(points);

            if (uniquePoints.Count <= 2)
            {
                outPoints = new List<Point>(uniquePoints);
                return;
            }

            //find the leftmost point
            int startIndex = HelperMethods.GetLowestLeftmostPointIndex(uniquePoints);
            Point start = uniquePoints[startIndex];

            List<Point> hull = new List<Point>();
            Point current = start;

            //o(nh)
            do
            {
                hull.Add(current);
                Point next = uniquePoints[0];

                for (int i = 0; i < uniquePoints.Count; i++)
                {
                    Point candidate = uniquePoints[i];
                    if (candidate.Equals(current))
                        continue;

                    if (next.Equals(current))
                    {
                        next = candidate;
                        continue;
                    }

                    Enums.TurnType turn = HelperMethods.CheckTurn(new Line(current, next), candidate);

                    //selecting most ccw point or if colinear select the farthest
                    if (turn == Enums.TurnType.Right ||
                        (turn == Enums.TurnType.Colinear && HelperMethods.Sqdist(current, candidate) > HelperMethods.Sqdist(current, next)))
                    {
                        next = candidate;
                    }
                }

                //collinear
                if (hull.Count == 2 && hull[0].Equals(next))
                    break;

                current = next;

            } while (!current.Equals(start));

            outPoints = hull;
        }

        public override string ToString()
        {
            return "Convex Hull - Jarvis March";
        }
    }
}