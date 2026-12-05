#include "Surface.h"

#include <algorithm>

using chai3d::cVector3d;

SurfaceDerivatives Surface::derivatives(double u, double v, int order) const
{
    // central differences 
    const double h = 1e-4;
    double uc = std::clamp(u, h, 1.0 - h), vc = std::clamp(v, h, 1.0 - h);

    SurfaceDerivatives D;
    D.S = evaluate(u, v);
    if (order < 1) return D;

    cVector3d c  = evaluate(uc, vc);
    cVector3d pu = evaluate(uc + h, vc), mu = evaluate(uc - h, vc);
    cVector3d pv = evaluate(uc, vc + h), mv = evaluate(uc, vc - h);
    D.Su = (pu - mu) / (2.0 * h);
    D.Sv = (pv - mv) / (2.0 * h);
    if (order < 2) return D;

    D.Suu = (pu - 2.0 * c + mu) / (h * h);
    D.Svv = (pv - 2.0 * c + mv) / (h * h);
    D.Suv = (evaluate(uc + h, vc + h) - evaluate(uc + h, vc - h)
           - evaluate(uc - h, vc + h) + evaluate(uc - h, vc - h)) / (4.0 * h * h);
    return D;
}

cVector3d Surface::normalAt(double u, double v) const
{
    SurfaceDerivatives D = derivatives(u, v, 1);
    cVector3d n = chai3d::cCross(D.Su, D.Sv);
    double length = n.length();
    return (length > 1e-12) ? n / length : cVector3d(0, 0, 1);
}

void Surface::paramsAt(double x, double y, double& u, double& v) const
{
    u = paramU(x);
    v = paramV(y);
}

double Surface::height(double x, double y) const
{
    double u, v;
    paramsAt(x, y, u, v);
    return evaluate(u, v).z();
}

cVector3d Surface::normal(double x, double y) const
{
    double u, v;
    paramsAt(x, y, u, v);
    return normalAt(u, v);
}

double Surface::paramU(double x) const
{
    return std::clamp((x - xMin) / (xMax - xMin), 0.0, 1.0);
}

double Surface::paramV(double y) const
{
    return std::clamp((y - yMin) / (yMax - yMin), 0.0, 1.0);
}
