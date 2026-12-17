using System;
using System.Collections.Generic;
using System.Linq;


namespace LLCore;

public static class HdmGeometryHelper
{
    public static double[][] BuildTrueRoadTop(SectionResult r)
    {
        var pts = new List<double[]>();
        double lx = 0.0, ly = r.CenterY;
        var leftPts = new List<double[]>();
        if (r.LeftSlabs != null)
        {
            for (int i = r.LeftSlabs.Length - 1; i >= 0; i--)
            {
                double w = r.LeftSlabs[i][0];
                double slopePct = r.LeftSlabs[i][1];
                lx -= w;
                ly += w * (slopePct / 100.0);
                leftPts.Add(new[] { lx, ly });
            }
            leftPts.Reverse();
            pts.AddRange(leftPts);
        }
        pts.Add(new[] { 0.0, r.CenterY });
        double rx = 0.0, ry = r.CenterY;
        if (r.RightSlabs != null)
        {
            for (int i = 0; i < r.RightSlabs.Length; i++)
            {
                double w = r.RightSlabs[i][0];
                double slopePct = r.RightSlabs[i][1];
                rx += w;
                ry += w * (slopePct / 100.0);
                pts.Add(new[] { rx, ry });
            }
        }
        return pts.ToArray();
    }

    public static List<(double midX, double midY, double slopePct, double angleRad)> GetRoadSlabSlopes(SectionResult r)
    {
        var list = new List<(double, double, double, double)>();
        double lx = 0.0, ly = r.CenterY;
        if (r.LeftSlabs != null)
        {
            for (int i = r.LeftSlabs.Length - 1; i >= 0; i--)
            {
                double w = r.LeftSlabs[i][0];
                double slopePct = r.LeftSlabs[i][1];
                double nx = lx - w, ny = ly + w * (slopePct / 100.0);
                if (w >= 0.8)
                {
                    double ang = Math.Atan2(ly - ny, lx - nx);
                    list.Add(((lx + nx) * 0.5, (ly + ny) * 0.5, slopePct, ang));
                }
                lx = nx; ly = ny;
            }
        }
        double rx = 0.0, ry = r.CenterY;
        if (r.RightSlabs != null)
        {
            for (int i = 0; i < r.RightSlabs.Length; i++)
            {
                double w = r.RightSlabs[i][0];
                double slopePct = r.RightSlabs[i][1];
                double nx = rx + w, ny = ry + w * (slopePct / 100.0);
                if (w >= 0.8)
                {
                    double ang = Math.Atan2(ny - ry, nx - rx);
                    list.Add(((rx + nx) * 0.5, (ry + ny) * 0.5, slopePct, ang));
                }
                rx = nx; ry = ny;
            }
        }
        return list;
    }

    public static List<double> GetDesignFeatureXs(SectionResult r, double[][] roadTop, double minGap)
    {
        var raw = new List<double> { 0.0 };
        foreach (var p in roadTop) raw.Add(p[0]);
        foreach (var p in r.LeftSlopeTrimmed) raw.Add(p[0]);
        foreach (var p in r.RightSlopeTrimmed) raw.Add(p[0]);
        if (r.LToe.Length >= 2) raw.Add(r.LToe[0]);
        if (r.RToe.Length >= 2) raw.Add(r.RToe[0]);

        raw.Sort();
        var filtered = new List<double>();
        foreach (double x in raw)
        {
            if (filtered.Count == 0 || Math.Abs(x - filtered[^1]) >= minGap) filtered.Add(x);
            else if (Math.Abs(x) < 1e-4) filtered[^1] = 0.0;
        }
        return filtered;
    }

    public static List<double> GetGroundSampleXs(SectionResult r, List<double> designXs, HdmPlotConfig cfg, double minGap)
    {
        if (cfg.GroundSampleMode == GroundBandSampleMode.MatchDesignPoints)
            return designXs;

        var raw = new List<double> { 0.0 };
        double minX = r.Bounds[0], maxX = r.Bounds[2];
        if (cfg.GroundSampleMode == GroundBandSampleMode.EqualInterval)
        {
            double step = Math.Max(0.5, cfg.GroundEqualStepMeters);
            for (double x = -step; x >= minX - 1e-4; x -= step) raw.Add(x);
            for (double x = step; x <= maxX + 1e-4; x += step) raw.Add(x);
        }
        else
        {
            foreach (var gp in r.Ground)
                if (gp[0] >= minX - 0.5 && gp[0] <= maxX + 0.5) raw.Add(gp[0]);
        }

        raw.Sort();
        var filtered = new List<double>();
        foreach (double x in raw)
        {
            if (filtered.Count == 0 || Math.Abs(x - filtered[^1]) >= minGap) filtered.Add(x);
            else if (Math.Abs(x) < 1e-4) filtered[^1] = 0.0;
        }
        return filtered;
    }
}

