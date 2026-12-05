#include "ClosestPoint.h"

#include <algorithm>
#include <cmath>
#include <limits>

using chai3d::cDot;
using chai3d::cVector3d;

namespace
{
const int    MAX_ITERATIONS = 20;
const double EPS_DISTANCE   = 1e-9;    
const double EPS_COSINE     = 1e-9;    
const double MAX_STEP       = 0.25;    
}

SurfaceProjection closestPoint(const Surface& s, const cVector3d& p, double u, double v)
{
    u = std::clamp(u, 0.0, 1.0);
    v = std::clamp(v, 0.0, 1.0);
    SurfaceDerivatives D = s.derivatives(u, v, 2);

    int iteration = 0;
    for (; iteration < MAX_ITERATIONS; iteration++)
    {
        cVector3d r = D.S - p;
        double distance = r.length();
        if (distance <= EPS_DISTANCE) break;      

        // converged when r is perpendicular to both tangents 
        double f = cDot(r, D.Su), g = cDot(r, D.Sv);
        bool doneU = std::fabs(f) <= EPS_COSINE * D.Su.length() * distance;
        bool doneV = std::fabs(g) <= EPS_COSINE * D.Sv.length() * distance;

        // at an edge of the parameter square, a parameter that would have to leave [0, 1] to get closer stays on the edge
        bool holdU = (u <= 0.0 && f > 0.0) || (u >= 1.0 && f < 0.0);
        bool holdV = (v <= 0.0 && g > 0.0) || (v >= 1.0 && g < 0.0);
        if ((doneU || holdU) && (doneV || holdV)) break;

        // Newton matrix
        double a = cDot(D.Su, D.Su) + cDot(r, D.Suu);
        double b = cDot(D.Su, D.Sv) + cDot(r, D.Suv);
        double c = cDot(D.Sv, D.Sv) + cDot(r, D.Svv);
        if (!(a > 0.0 && c > 0.0 && a * c - b * b > 1e-12 * a * c))
        {
            a = cDot(D.Su, D.Su);
            b = cDot(D.Su, D.Sv);
            c = cDot(D.Sv, D.Sv);
        }

        double du = 0.0, dv = 0.0;
        if (holdU)
        {
            if (c > 0.0) dv = -g / c;
        }
        else if (holdV)
        {
            if (a > 0.0) du = -f / a;
        }
        else
        {
            double det = a * c - b * b;
            if (det <= 0.0) break;    // the tangents are parallel
            du = -(c * f - b * g) / det;
            dv = -(a * g - b * f) / det;
        }
        double length = std::hypot(du, dv);
        if (length > MAX_STEP)
        {
            du *= MAX_STEP / length;
            dv *= MAX_STEP / length;
        }

        // take the step if it brings S closer to p; otherwise halve it
        double un = u, vn = v;
        bool closer = false;
        for (double step = 1.0; step > 1e-6 && !closer; step *= 0.5)
        {
            un = std::clamp(u + step * du, 0.0, 1.0);
            vn = std::clamp(v + step * dv, 0.0, 1.0);
            closer = (s.evaluate(un, vn) - p).lengthsq() < distance * distance;
        }
        if (!closer) break;

        // also converged when the step moves the point by less than EPS_DISTANCE
        double moved = ((un - u) * D.Su + (vn - v) * D.Sv).length();
        u = un;
        v = vn;
        D = s.derivatives(u, v, 2);
        if (moved <= EPS_DISTANCE)
        {
            iteration++;
            break;
        }
    }

    SurfaceProjection result;
    result.u = u;
    result.v = v;
    result.point = D.S;
    cVector3d n = chai3d::cCross(D.Su, D.Sv);
    double nLength = n.length();
    result.normal = (nLength > 1e-12) ? n / nLength : cVector3d(0, 0, 1);
    cVector3d r = p - D.S;
    result.distance = r.length();
    result.perpendicular = result.distance <= 1e-7 ||
                           std::fabs(cDot(r, result.normal)) >= (1.0 - 1e-6) * result.distance;
    result.iterations = iteration;
    return result;
}

void nearestSample(const Surface& s, const cVector3d& p, int n, double& u, double& v)
{
    double best = std::numeric_limits<double>::infinity();
    u = v = 0.5;
    for (int i = 0; i <= n; i++)
        for (int j = 0; j <= n; j++)
        {
            double ui = double(i) / n, vj = double(j) / n;
            double d2 = (s.evaluate(ui, vj) - p).lengthsq();
            if (d2 < best)
            {
                best = d2;
                u = ui;
                v = vj;
            }
        }
}
