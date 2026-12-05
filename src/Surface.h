#pragma once

#include "chai3d.h"
#include <cmath>
#include <memory>
#include <vector>

// S(u, v) and its partial derivatives
struct SurfaceDerivatives
{
    chai3d::cVector3d S;                // point
    chai3d::cVector3d Su, Sv;           // first derivatives (tangents)
    chai3d::cVector3d Suu, Suv, Svv;    // second derivatives
};

class Surface
{
public:
    virtual ~Surface() = default;

    double xMin = -0.5, xMax = 0.5;
    double yMin = -0.5, yMax = 0.5;

    // ---- parametric form -----------------------------------------------------

    // the surface point S(u, v)
    virtual chai3d::cVector3d evaluate(double u, double v) const = 0;

    // S and its derivatives up to `order` (1 or 2)
    virtual SurfaceDerivatives derivatives(double u, double v, int order = 2) const;

    // unit normal
    chai3d::cVector3d normalAt(double u, double v) const;

    // ---- height-field view ---------------------------------------------------

    virtual void paramsAt(double x, double y, double& u, double& v) const;

    // height of the surface point above or below (x, y), and its normal
    virtual double height(double x, double y) const;
    chai3d::cVector3d normal(double x, double y) const;

    // the starting layout: x -> u, y -> v (clamped to [0, 1])
    double paramU(double x) const;
    double paramV(double y) const;

    bool inDomain(double x, double y) const
    {
        return x >= xMin && x <= xMax && y >= yMin && y <= yMax;
    }
};


using SurfacePtr = std::shared_ptr<const Surface>;
SurfacePtr currentSurface();
void setSurface(SurfacePtr surface);


//------------------------------------------------------------------------------
// MATLAB's "peaks" function 
//
//   peaks(px, py) = 3 (1-px)^2 e^(-px^2 - (py+1)^2)
//                 - 10 (px/5 - px^3 - py^5) e^(-px^2 - py^2)
//                 - 1/3 e^(-(px+1)^2 - py^2)
//
//------------------------------------------------------------------------------
class PeaksSurface : public Surface
{
public:
    chai3d::cVector3d evaluate(double u, double v) const override
    {
        double x = xMin + u * (xMax - xMin);
        double y = yMin + v * (yMax - yMin);
        return chai3d::cVector3d(x, y, height(x, y));
    }

    double height(double x, double y) const override
    {
        double px, py;
        toPeaks(x, y, px, py);
        return HEIGHT_SCALE * peaks(px, py);
    }

private:
    static constexpr double DOMAIN_SCALE = 6.0;     
    static constexpr double HEIGHT_SCALE = 0.018;   

    static double peaks(double px, double py)
    {
        return 3.0 * (1.0 - px) * (1.0 - px) * std::exp(-px * px - (py + 1.0) * (py + 1.0))
             - 10.0 * (px / 5.0 - px * px * px - std::pow(py, 5)) * std::exp(-px * px - py * py)
             - 1.0 / 3.0 * std::exp(-(px + 1.0) * (px + 1.0) - py * py);
    }

    static void toPeaks(double x, double y, double& px, double& py)
    {
        double xs = DOMAIN_SCALE * x, ys = DOMAIN_SCALE * y;
        px = (-xs + ys) / std::sqrt(2.0);
        py = (-xs - ys) / std::sqrt(2.0);
    }
};
