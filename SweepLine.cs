using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace CGAlgorithms.Algorithms.SegmentIntersection
{
    class SweepLine : Algorithm
    {
        private enum event_type
        {
            left_endpoint = 0,
            intersection = 1,
            right_endpoint = 2
        }

        private class sweep_event : IComparable<sweep_event>
        {
            public CGUtilities.Point pt { get; set; }
            public event_type type { get; set; }
            public seg first { get; set; }
            public seg second { get; set; } 

            public sweep_event(CGUtilities.Point pt, event_type type, seg first, seg second = null)
            {
                this.pt = pt;
                this.type = type;
                this.first = first;
                this.second = second;
            }

            public int CompareTo(sweep_event other)
            {
                if (Math.Abs(pt.X - other.pt.X) > 1e-9)
                    return pt.X.CompareTo(other.pt.X);

                if (Math.Abs(pt.Y - other.pt.Y) > 1e-9)
                    return pt.Y.CompareTo(other.pt.Y);

                if (type != other.type)
                    return type.CompareTo(other.type);

                int id_cmp = first.id.CompareTo(other.first.id);
                if (id_cmp != 0)
                    return id_cmp;

                if (second != null && other.second != null)
                    return second.id.CompareTo(other.second.id);

                return 0;
            }
        }

        private class seg : IComparable<seg>
        {
            public int id { get; }
            public CGUtilities.Point left { get; }
            public CGUtilities.Point right { get; }
            public static double sweep_x { get; set; }

            public seg(int id, CGUtilities.Line line)
            {
                this.id = id;
                if (line.Start.X < line.End.X || (Math.Abs(line.Start.X - line.End.X) <= 1e-9 && line.Start.Y < line.End.Y))
                {
                    left = line.Start;
                    right = line.End;
                }
                else
                {
                    left = line.End;
                    right = line.Start;
                }
            }

            public double get_y()
            {
                if (Math.Abs(right.X - left.X) <= 1e-9)
                    return left.Y; 

                double t = (sweep_x - left.X) / (right.X - left.X);
                return left.Y + t * (right.Y - left.Y);
            }

            public int CompareTo(seg other)
            {
                if (id == other.id) return 0;

                double y1 = get_y();
                double y2 = other.get_y();

                if (Math.Abs(y1 - y2) > 1e-9)
                    return y1.CompareTo(y2);

                double s1 = get_slope();
                double s2 = other.get_slope();
                if (Math.Abs(s1 - s2) > 1e-9)
                    return s1.CompareTo(s2);

                return id.CompareTo(other.id);
            }

            private double get_slope()
            {
                if (Math.Abs(right.X - left.X) <= 1e-9)
                    return double.PositiveInfinity;
                return (right.Y - left.Y) / (right.X - left.X);
            }
        }

        public override void Run(List<CGUtilities.Point> points, List<CGUtilities.Line> lines, List<CGUtilities.Polygon> polygons, ref List<CGUtilities.Point> outPoints, ref List<CGUtilities.Line> outLines, ref List<CGUtilities.Polygon> outPolygons)
        {
            if (lines == null || lines.Count < 2)
                return;

            var events = new SortedSet<sweep_event>();
            var active = new SortedSet<seg>();
            var checked_pairs = new HashSet<string>();

            for (int i = 0; i < lines.Count; i++)
            {
                var s = new seg(i, lines[i]);
                events.Add(new sweep_event(s.left, event_type.left_endpoint, s));
                events.Add(new sweep_event(s.right, event_type.right_endpoint, s));
            }

            while (events.Count > 0)
            {
                sweep_event curr = events.Min;
                events.Remove(curr);

                if (curr.type == event_type.left_endpoint)
                {
                    seg s = curr.first;
                    seg.sweep_x = curr.pt.X + 1e-7;
                    active.Add(s);
                    seg above = get_above(active, s);
                    seg below = get_below(active, s);
                    check_intersection(s, above, curr.pt.X, events, checked_pairs, outPoints);
                    check_intersection(s, below, curr.pt.X, events, checked_pairs, outPoints);
                }
                else if (curr.type == event_type.right_endpoint)
                {
                    seg s = curr.first;
                    seg.sweep_x = curr.pt.X - 1e-7;

                    seg above = get_above(active, s);
                    seg below = get_below(active, s);

                    active.Remove(s);
                    check_intersection(above, below, curr.pt.X, events, checked_pairs, outPoints);
                }
                else if (curr.type == event_type.intersection)
                {
                    seg s1 = curr.first;
                    seg s2 = curr.second;
                    seg.sweep_x = curr.pt.X - 1e-7;
                    bool removed1 = active.Remove(s1);
                    bool removed2 = active.Remove(s2);

                    if (!removed1 && !removed2)
                        continue;

                    add_unique_point(outPoints, curr.pt);

                    seg.sweep_x = curr.pt.X + 1e-7;
                    if (removed1) active.Add(s1);
                    if (removed2) active.Add(s2);

                    if (removed1 && removed2)
                    {
                        seg upper = s1.CompareTo(s2) > 0 ? s1 : s2;
                        seg lower = upper == s1 ? s2 : s1;

                        seg new_above = get_above(active, upper);
                        seg new_below = get_below(active, lower);

                        check_intersection(upper, new_above, curr.pt.X, events, checked_pairs, outPoints);
                        check_intersection(lower, new_below, curr.pt.X, events, checked_pairs, outPoints);
                    }
                }
            }
        }

        private seg get_above(SortedSet<seg> active, seg target)
        {
            var view = active.GetViewBetween(target, active.Max);
            foreach (var s in view)
            {
                if (s.id != target.id)
                    return s;
            }
            return null;
        }

        private seg get_below(SortedSet<seg> active, seg target)
        {
            var view = active.GetViewBetween(active.Min, target);
            foreach (var s in view.Reverse())
            {
                if (s.id != target.id)
                    return s;
            }
            return null;
        }

        private void check_intersection(seg s1, seg s2, double curr_x, SortedSet<sweep_event> events, HashSet<string> checked_pairs, List<CGUtilities.Point> outPoints)
        {
            if (s1 == null || s2 == null)
                return;

            int min_id = Math.Min(s1.id, s2.id);
            int max_id = Math.Max(s1.id, s2.id);
            string key = $"{min_id}_{max_id}";

            if (checked_pairs.Contains(key))
                return;
                
            if (same_point(s1.left, s2.left) || same_point(s1.left, s2.right) ||
                same_point(s1.right, s2.left) || same_point(s1.right, s2.right))
            {
                checked_pairs.Add(key);
                return;
            }

            CGUtilities.Point hit = find_intersection(s1, s2);
            if (hit != null && hit.X >= curr_x - 1e-9)
            {
                checked_pairs.Add(key);
                events.Add(new sweep_event(hit, event_type.intersection, s1, s2));
            }
        }

        private bool same_point(CGUtilities.Point a, CGUtilities.Point b)
        {
            return Math.Abs(a.X - b.X) <= 1e-7 && Math.Abs(a.Y - b.Y) <= 1e-7;
        }

        private CGUtilities.Point find_intersection(seg s1, seg s2)
        {
            double x1 = s1.left.X, y1 = s1.left.Y;
            double x2 = s1.right.X, y2 = s1.right.Y;
            double x3 = s2.left.X, y3 = s2.left.Y;
            double x4 = s2.right.X, y4 = s2.right.Y;

            double denom = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4);

            if (Math.Abs(denom) <= 1e-9)
                return null;

            double t = ((x1 - x3) * (y3 - y4) - (y1 - y3) * (x3 - x4)) / denom;
            double u = -((x1 - x2) * (y1 - y3) - (y1 - y2) * (x1 - x3)) / denom;

            if (t >= -1e-9 && t <= 1.0 + 1e-9 && u >= -1e-9 && u <= 1.0 + 1e-9)
            {
                double ix = x1 + t * (x2 - x1);
                double iy = y1 + t * (y2 - y1);
                return new CGUtilities.Point(ix, iy);
            }

            return null;
        }

        private void add_unique_point(List<CGUtilities.Point> out_points, CGUtilities.Point candidate)
        {
            foreach (var p in out_points)
            {
                if (same_point(p, candidate))
                    return;
            }
            out_points.Add(candidate);
        }

        public override string ToString()
        {
            return "Sweep Line";
        }
    }
}