#pragma once
#include "BSpline.h"
#include "Surface.h"

#include <functional>
#include <vector>

class NurbsSurface : public Surface
{
public:
    NurbsSurface(int numU, int numV, int orderU = 4, int orderV = 4);

    int numU() const   { return m_numU; }
    int numV() const   { return m_numV; }
    int orderU() const { return m_kU; }
    int orderV() const { return m_kV; }

    // control point coordinates and weights
    double  x(int i, int j) const { return m_x[index(i, j)]; }
    double& x(int i, int j)       { return m_x[index(i, j)]; }
    double  y(int i, int j) const { return m_y[index(i, j)]; }
    double& y(int i, int j)       { return m_y[index(i, j)]; }
    double  z(int i, int j) const { return m_z[index(i, j)]; }
    double& z(int i, int j)       { return m_z[index(i, j)]; }
    double  w(int i, int j) const { return m_w[index(i, j)]; }
    double& w(int i, int j)       { return m_w[index(i, j)]; }

    // control point P_ij
    chai3d::cVector3d controlPoint(int i, int j) const
    {
        int k = index(i, j);
        return chai3d::cVector3d(m_x[k], m_y[k], m_z[k]);
    }

    // Q(u, v): Algorithm 2.3.1 CPSC 689
    chai3d::cVector3d evaluate(double u, double v) const override;

    // Q and its exact partial derivatives up to order k (at most 2)
    SurfaceDerivatives derivatives(double u, double v, int order = 2) const override;

    // (u, v) of the surface point straight above or below (x, y)
    void paramsAt(double px, double py, double& u, double& v) const override;

    // Global surface interpolation 
    void interpolateHeights(const std::function<double(double, double)>& target);

    // Direct manipulation
    void moveSurfacePoint(double u, double v, const chai3d::cVector3d& delta);

private:
    int index(int i, int j) const { return i * m_numV + j; }

    int m_numU, m_numV, m_kU, m_kV;
    Knots m_U, m_V;
    std::vector<double> m_grevilleU, m_grevilleV;   // in [0, 1]
    std::vector<double> m_x, m_y, m_z, m_w;
};
