using CGUtilities;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace CGAlgorithms.Algorithms.ConvexHull
{
    public class ExtremeSegments : Algorithm
    {
        public override void Run(List<Point> points, List<Line> lines, List<Polygon> polygons, ref List<Point> outPoints, ref List<Line> outLines, ref List<Polygon> outPolygons)
        {
            int n=points.Count;
            List<Point>hull=new List<Point>();

            if (n < 3)
            {
                outPoints = new List<Point>(points);
                outLines = new List<Line>();
                outPolygons = new List<Polygon>();
                return;
            }

            for(int i = 0; i < n; i++)
            {
                

                for(int j = i + 1; j < n; j++)
                {
                    bool sawLeft=false;
                    bool sawRight=false;
                    bool hasCollinearPointOutsideSegment = false;
                    Line checkLine=new Line(points[i],points[j]);
                    
                    for(int k = 0; k < n; k++)
                    {
                        if(k == i || k == j) continue;
                        
                        Enums.TurnType turn = HelperMethods.CheckTurn(checkLine, points[k]);
                        if(turn == Enums.TurnType.Left)
                        {
                            sawLeft=true;
                        }
                        else if(turn == Enums.TurnType.Right)
                        {
                            sawRight=true;
                        }
                        else if(turn == Enums.TurnType.Colinear &&
                                !HelperMethods.PointOnSegment(points[k], points[i], points[j]))
                        {
                            hasCollinearPointOutsideSegment = true;
                        }

                        if((sawLeft && sawRight) || hasCollinearPointOutsideSegment)
                        {
                            break;
                        }
                    }
                    if((sawLeft && sawRight) || hasCollinearPointOutsideSegment)
                    {
                        continue;
                    }
                    else
                    {
                        if(!hull.Contains(points[i])){
                            hull.Add(points[i]);
                        }

                        if(!hull.Contains(points[j])){
                            hull.Add(points[j]);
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
            return "Convex Hull - Extreme Segments";
        }
    }
}
