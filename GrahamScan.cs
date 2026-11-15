using CGUtilities;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace CGAlgorithms.Algorithms.ConvexHull
{
    public class GrahamScan : Algorithm
    {
        public override void Run(List<Point> points, List<Line> lines, List<Polygon> polygons, ref List<Point> outPoints, ref List<Line> outLines, ref List<Polygon> outPolygons)
        {
            List<Point> uniquePoints = new List<Point>();

            foreach (Point p in points)
            {
                if (!uniquePoints.Any(existing => existing.Equals(p)))
                    uniquePoints.Add(p);
            }

            if (uniquePoints.Count < 3)
            {
                outPoints = uniquePoints;
                outLines = new List<Line>();
                outPolygons = new List<Polygon>();
                return;
            }
            
            Point pivot=points.OrderBy(p=>p.Y).ThenBy(p=>p.X).First();
            
            List<Point> OrderedPoints = new List<Point>(points);
            OrderedPoints.RemoveAll(p => p.Equals(pivot));

            OrderedPoints.Sort((a, b) =>
            {
                
                Enums.TurnType turn=HelperMethods.CheckTurn(new Line(pivot,a),b);

                if(turn==Enums.TurnType.Left) return -1;
                if(turn == Enums.TurnType.Right) return 1;

                double distanceA=Math.Pow(a.X-pivot.X,2)+Math.Pow(a.Y-pivot.Y,2);
                double distanceB=Math.Pow(b.X-pivot.X,2)+Math.Pow(b.Y-pivot.Y,2);


                    return distanceA.CompareTo(distanceB);




            });
            OrderedPoints.Insert(0,pivot);

            int n=OrderedPoints.Count;

            Stack<Point>hull=new Stack<Point>();
           
            hull.Push(OrderedPoints[0]);
            hull.Push(OrderedPoints[1]);

            for(int i=2;i<n;i++){

                Point nextPoint=OrderedPoints[i];
                while(hull.Count >= 2)
                {
                    Point top=hull.Pop();
                    Point belowTop=hull.Peek();


                    Enums.TurnType turn=HelperMethods.CheckTurn(new Line(belowTop, top),nextPoint);

                    if(turn == Enums.TurnType.Left) {
                        hull.Push(top);
                        break;

                    }

                    }
                hull.Push(nextPoint);
            }
            outPoints = hull.Reverse().ToList();
            outLines = new List<Line>();
            outPolygons = new List<Polygon>();
        }

        

        public override string ToString()
        {
            return "Convex Hull - Graham Scan";
        }
    }
}
