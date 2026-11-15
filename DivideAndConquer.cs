using CGUtilities;
using System;
using System.Collections.Generic;
using System.Linq;

namespace CGAlgorithms.Algorithms.ConvexHull
{
    public class DivideAndConquer : Algorithm
    {
        public override void Run(List<Point> points, List<Line> lines, List<Polygon> polygons, ref List<Point> outPoints, ref List<Line> outLines, ref List<Polygon> outPolygons)
        {
            if (points == null)
            {
                outPoints = new List<Point>();
                return;
            }

            if (points.Count == 0)
            {
                outPoints = new List<Point>();
                return;
            }

           
            var sortedPoints = points.OrderBy(p => p.X).ThenBy(p => p.Y).ToList();

            
            var uniquePoints = new List<Point> { sortedPoints[0] };
            for (int i = 1; i < sortedPoints.Count; i++)
            {
                if (sortedPoints[i].X != sortedPoints[i - 1].X ||
                    sortedPoints[i].Y != sortedPoints[i - 1].Y)
                {
                    uniquePoints.Add(sortedPoints[i]);
                }
            }

            if (uniquePoints.Count <= 2)
            {
                outPoints = uniquePoints;
                return;
            }

            // Step 3: Global Collinearity Check (If all points lie on a single line, return the two extremes)
            bool allCollinear = true;
            for (int i = 2; i < uniquePoints.Count; i++)
            {
                if (Orientation(uniquePoints[0], uniquePoints[1], uniquePoints[i]) != 0)
                {
                    allCollinear = false;
                    break;
                }
            }

            if (allCollinear)
            {
                outPoints = new List<Point> { uniquePoints.First(), uniquePoints.Last() };
                return;
            }

            // Step 4: Execute Divide and Conquer
            var rawHull = ComputeHull(uniquePoints);

            // Step 5: Clean up any intermediate collinear points created during the tangent merges
            outPoints = RemoveCollinearPoints(rawHull);
        }

        public override string ToString()
        {
            return "Convex Hull - Divide & Conquer";
        }

        private List<Point> ComputeHull(List<Point> points)
        {
            if (points.Count <= 3)
            {
                return BruteForceHull(points);
            }

            // Check if all points in this subproblem are collinear
            bool collinear = true;
            for (int i = 2; i < points.Count; i++)
            {
                if (Orientation(points[0], points[1], points[i]) != 0)
                {
                    collinear = false;
                    break;
                }
            }
            if (collinear)
            {
                return new List<Point> { points.First(), points.Last() };
            }

            int mid = points.Count / 2;
            List<Point> leftPoints = points.GetRange(0, mid);
            List<Point> rightPoints = points.GetRange(mid, points.Count - mid);

            List<Point> leftHull = ComputeHull(leftPoints);
            List<Point> rightHull = ComputeHull(rightPoints);

            return MergeHulls(leftHull, rightHull);
        }

        private List<Point> MergeHulls(List<Point> leftHull, List<Point> rightHull)
        {
            int n1 = leftHull.Count;
            int n2 = rightHull.Count;

            int uL = GetRightmostPoint(leftHull, true);
            int uR = GetLeftmostPoint(rightHull, true);
            
            // Find Upper Tangent
            while (true)
            {
                bool changed = false;
                // Move uL CCW (up)
                while (n1 > 1 && Orientation(rightHull[uR], leftHull[uL], leftHull[(uL + 1) % n1]) < 0)
                {
                    uL = (uL + 1) % n1;
                    changed = true;
                }
                // Move uR CW (up)
                while (n2 > 1 && Orientation(leftHull[uL], rightHull[uR], rightHull[(uR - 1 + n2) % n2]) > 0)
                {
                    uR = (uR - 1 + n2) % n2;
                    changed = true;
                }
                if (!changed) break;
            }

            int lL = GetRightmostPoint(leftHull, false);
            int lR = GetLeftmostPoint(rightHull, false);

            // Find Lower Tangent
            while (true)
            {
                bool changed = false;
                // Move lL CW (down)
                while (n1 > 1 && Orientation(rightHull[lR], leftHull[lL], leftHull[(lL - 1 + n1) % n1]) > 0)
                {
                    lL = (lL - 1 + n1) % n1;
                    changed = true;
                }
                // Move lR CCW (down)
                while (n2 > 1 && Orientation(leftHull[lL], rightHull[lR], rightHull[(lR + 1) % n2]) < 0)
                {
                    lR = (lR + 1) % n2;
                    changed = true;
                }
                if (!changed) break;
            }

            // Construct the merged hull
            List<Point> mergedHull = new List<Point>();
            int curr = uL;
            mergedHull.Add(leftHull[curr]);
            while (curr != lL)
            {
                curr = (curr + 1) % n1;
                mergedHull.Add(leftHull[curr]);
            }

            curr = lR;
            mergedHull.Add(rightHull[curr]);
            while (curr != uR)
            {
                curr = (curr + 1) % n2;
                mergedHull.Add(rightHull[curr]);
            }

            return mergedHull;
        }

        private List<Point> BruteForceHull(List<Point> points)
        {
            if (points.Count <= 2) return points;

            int orientation = Orientation(points[0], points[1], points[2]);
            if (orientation > 0) // CCW
            {
                return new List<Point> { points[0], points[1], points[2] };
            }
            else if (orientation < 0) // CW
            {
                return new List<Point> { points[0], points[2], points[1] };
            }
            else // Collinear
            {
                // Already sorted, so 0 and 2 are the extreme ends
                return new List<Point> { points[0], points[2] }; 
            }
        }

        // > 0 means CCW (Left turn)
        // < 0 means CW (Right turn)
        // == 0 means Collinear
        // Scale the tolerance with the products in the determinant. This keeps
        // small-coordinate geometry from being classified as collinear just
        // because its cross product is numerically small in absolute terms.
        private int Orientation(Point a, Point b, Point c)
        {
            double firstProduct = (b.X - a.X) * (c.Y - a.Y);
            double secondProduct = (b.Y - a.Y) * (c.X - a.X);
            double cross = firstProduct - secondProduct;
            double tolerance = 1e-12 * (Math.Abs(firstProduct) + Math.Abs(secondProduct));

            if (cross > tolerance) return 1;
            if (cross < -tolerance) return -1;
            return 0;
        }

        private int GetRightmostPoint(List<Point> hull, bool preferMaxY)
        {
            int best = 0;
            for (int i = 1; i < hull.Count; i++)
            {
                if (hull[i].X > hull[best].X)
                    best = i;
                else if (hull[i].X == hull[best].X)
                {
                    if (preferMaxY && hull[i].Y > hull[best].Y) best = i;
                    else if (!preferMaxY && hull[i].Y < hull[best].Y) best = i;
                }
            }
            return best;
        }

        private int GetLeftmostPoint(List<Point> hull, bool preferMaxY)
        {
            int best = 0;
            for (int i = 1; i < hull.Count; i++)
            {
                if (hull[i].X < hull[best].X)
                    best = i;
                else if (hull[i].X == hull[best].X)
                {
                    if (preferMaxY && hull[i].Y > hull[best].Y) best = i;
                    else if (!preferMaxY && hull[i].Y < hull[best].Y) best = i;
                }
            }
            return best;
        }

        private List<Point> RemoveCollinearPoints(List<Point> hull)
        {
            if (hull.Count <= 2) return hull;

            var result = new List<Point>();
            int n = hull.Count;

            for (int i = 0; i < n; i++)
            {
                Point prev = hull[(i - 1 + n) % n];
                Point curr = hull[i];
                Point next = hull[(i + 1) % n];

                // If cross product is NOT 0, the point is an actual corner of the convex hull
                if (Orientation(prev, curr, next) != 0)
                {
                    result.Add(curr);
                }
            }

            return result;
        }
    }
}
