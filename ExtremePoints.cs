using CGUtilities;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace CGAlgorithms.Algorithms.ConvexHull
{
    public class ExtremePoints : Algorithm
    {
        public override void Run(List<Point> points, List<Line> lines, List<Polygon> polygons, ref List<Point> outPoints, ref List<Line> outLines, ref List<Polygon> outPolygons)
        {
            //handling dyplicates
            List<Point> uniquePoints = new List<Point>();

            foreach (Point p in points)
            {
                if (!uniquePoints.Any(existing => existing.Equals(p)))
                    uniquePoints.Add(p);
            }
            int n=uniquePoints.Count;
            List<Point>hull=new List<Point>(uniquePoints);

            if (n < 3)
            {
                outPoints = new List<Point>(uniquePoints);
                outLines = new List<Line>();
                outPolygons = new List<Polygon>();
                return;
            }
            for(int i = 0; i < n; i++)
            {
                for(int j = i + 1; j < n; j++)
                {
                    for(int k = j + 1; k < n; k++)
                    {
                        for(int l = 0; l < n; l++)
                        {
                            if(l != k && l != j && l != i)
                            {
                                Enums.PointInPolygon location=HelperMethods.PointInTriangle(uniquePoints[l],uniquePoints[k],uniquePoints[j],uniquePoints[i]);
                                
                                if(location==Enums.PointInPolygon.Inside || location == Enums.PointInPolygon.OnEdge)
                                {
                                    if(hull.Contains(uniquePoints[l]))
                                        hull.Remove(uniquePoints[l]);
                                }
                                
                            }
                        }
                    }
                }
            }
            outPoints = hull.ToList();
            outLines = new List<Line>();
            outPolygons = new List<Polygon>();
        }

        public override string ToString()
        {
            return "Convex Hull - Extreme Points";
        }
    }
}
