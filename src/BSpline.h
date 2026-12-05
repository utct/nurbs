#pragma once

// B-spline and NURBS curve evaluation

#include "math/CVector3d.h"
#include <algorithm>
#include <cassert>
#include <vector>

using Knots = std::vector<double>;

// Standard knot sequence for order k, m+1 control points
// We have k 0's, evenly spaced interior knots, and k 1's
Knots standardKnots(int m, int k);

// Index of focus delta (udelta <= u < u{delta+1})
// u = 1 (the last knot) uses the last segment, delta = m. Returns -1 outside.
int findDelta(double u, const Knots& knots, int m, int k);

// Multiplicity mu of knots[i]
int multiplicity(const Knots& knots, int i);


//Computing E[1]δ from set of input Ei
template <typename P>
P evaluateBSplineAtDelta(double u, int d, const std::vector<P>& points, const Knots& knots, int k,
                         std::vector<std::vector<P>>* levels = nullptr)
{
    // c[0] = Pdelta, c[1] = P(delta-1), ..., c[k-1] = P(delta-k+1)
    std::vector<P> c(k);
    for (int i = 0; i < k; i++) {
        c[i] = points[d - i];
    }

    if (levels) levels->push_back(c);
    // for r=k to 2 step -1
    for (int r = k; r >= 2; r--) {
        int i = d;
        // for s=0 to r-2
        for (int s = 0; s <= r - 2; s++) {
            // omega=(u - U[i]) / (U[i + r-1] - U[i])
            double omega = (u - knots[i]) / (knots[i + r - 1] - knots[i]);
            c[s] = omega * c[s] + (1.0 - omega) * c[s + 1];
            i--;
        }
        if (levels) levels->emplace_back(c.begin(), c.begin() + (r - 1));
    }

    return c[0];
}

// Curve point at u and finding delta
template <typename P>
P evaluateBSpline(double u, const std::vector<P>& points, const Knots& knots, int k,
                  std::vector<std::vector<P>>* levels = nullptr)
{
    int m = int(points.size()) - 1;
    int d = findDelta(u, knots, m, k);
    assert(d >= 0 && "u is outside the knot range");
    return evaluateBSplineAtDelta(u, d, points, knots, k, levels);
}


// The E delta 1 rounds with k active control points
// (c[0] = Pdelta, ..., c[k-1] = P(delta-k+1)
template <typename P>
P evaluateActiveInPlace(double u, int d, P* c, const Knots& knots, int k)
{
    for (int r = k; r >= 2; r--) {
        int i = d;
        for (int s = 0; s <= r - 2; s++) {
            double omega = (u - knots[i]) / (knots[i + r - 1] - knots[i]);
            c[s] = omega * c[s] + (1.0 - omega) * c[s + 1];
            i--;
        }
    }
    return c[0];
}

//------------------------------------------------------------------------------
// The k basis functions that are non-zero at u (knots[d] <= u < knots[d+1]):
//   N[r] = N_(d-k+1+r), k(u)   for r = 0..k-1   (ascending index)
// Triangular de Boor-Cox recursion (course notes §1.3.4; Piegl & Tiller,
// Algorithm A2.2). They are >= 0 and sum to 1. k must be <= MAX_ORDER.
//------------------------------------------------------------------------------
static const int MAX_ORDER = 8;
void basisFunctions(double u, int d, const Knots& knots, int k, double* N);

//------------------------------------------------------------------------------
// The same k basis functions and their derivatives up to order n:
//   ders[a][r] = a-th derivative of N_(d-k+1+r), k at u     (a = 0..n, r = 0..k-1)
// ders[0] is what basisFunctions gives. Derivatives above the degree (k - 1)
// are zero. Piegl & Tiller, Algorithm A2.3. Used for the exact surface
// derivatives that the closest-point (Newton) projection needs.
//------------------------------------------------------------------------------
void basisFunctionDerivatives(double u, int d, const Knots& knots, int k, int n, double ders[][MAX_ORDER]);

// i-th sample, u = i * du. Rounding error just below 1 counts as 1.
inline double sampleU(int i, double du)
{
    double u = double(i) * du;
    return (u > 1.0 - 1e-9) ? 1.0 : u;
}

// Incremental approach (Figure 1.3.22): curve from u = 0 to 1 with the
// standard knot sequence
template <typename P>
std::vector<P> sampleBSpline(const std::vector<P>& points, int k, double du)
{
    int m = int(points.size()) - 1;
    Knots knots = standardKnots(m, k);
    if (knots.empty() || du <= 0.0) return {};

    // Each time u passes a knot, add its multiplicity mu to delta
    int d = k - 1;

    // Step by du
    std::vector<P> curve;
    double u = 0.0;
    for (int i = 0; u < 1.0; i++) {
        u = sampleU(i, du);

        // Passing the knot u{delta+1} adds its multiplicity to delta.
        // Big steps can pass more than one knot.
        // u = 1 stays in the last segment (delta = m).
        while (d < m && u >= knots[d + 1]) {
            d = std::min(d + multiplicity(knots, d + 1), m);
        }

        curve.push_back(evaluateBSplineAtDelta(u, d, points, knots, k));
    }

    return curve;
}


//------------------------------------------------------------------------------
// NURBS (lift-project, §1.4)
//------------------------------------------------------------------------------

// A 3D point lifted with its weight: (w x, w y, w z, w)
struct HomogeneousPoint
{
    double x = 0.0, y = 0.0, z = 0.0, w = 0.0;
};

inline HomogeneousPoint operator+(const HomogeneousPoint& a, const HomogeneousPoint& b)
{
    return { a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w };
}

inline HomogeneousPoint operator*(double s, const HomogeneousPoint& a)
{
    return { s * a.x, s * a.y, s * a.z, s * a.w };
}

// lifts a point with weight w
HomogeneousPoint toHomogeneous(const chai3d::cVector3d& point, double weight);

// lifts each point with weight w_i
std::vector<HomogeneousPoint> toHomogeneous(const std::vector<chai3d::cVector3d>& points,
                                            const std::vector<double>& weights);

// projects back to 3D by dividing by w (weights are always positive)
chai3d::cVector3d fromHomogeneous(const HomogeneousPoint& h);

// S(u) of the lifted control points, projected back (sampled from u = 0 to 1)
std::vector<chai3d::cVector3d> sampleNURBS(const std::vector<chai3d::cVector3d>& points,
                                           const std::vector<double>& weights, int k, double du);
