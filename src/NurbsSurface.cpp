#include "NurbsSurface.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <stdexcept>

using chai3d::cVector3d;

namespace
{
// Greville abscissae
std::vector<double> greville(const Knots& U, int numPoints, int k)
{
    std::vector<double> xi(numPoints, 0.0);
    for (int i = 0; i < numPoints; i++)
    {
        if (k == 1) { xi[i] = 0.5 * (U[i] + U[i + 1]); continue; }
        double sum = 0.0;
        for (int j = i + 1; j <= i + k - 1; j++) sum += U[j];
        xi[i] = sum / (k - 1);
    }
    return xi;
}

// Collocation matrix 
std::vector<double> collocation(const Knots& U, const std::vector<double>& xi, int k)
{
    int n = int(xi.size());
    std::vector<double> A(n * n, 0.0);
    for (int r = 0; r < n; r++)
    {
        int d = findDelta(xi[r], U, n - 1, k);
        double N[MAX_ORDER];
        basisFunctions(xi[r], d, U, k, N);
        for (int t = 0; t < k; t++) A[r * n + (d - k + 1 + t)] = N[t];
    }
    return A;
}

std::vector<double> solve(std::vector<double> A, std::vector<double> b)
{
    int n = int(b.size());
    for (int c = 0; c < n; c++)
    {
        int pivot = c;
        for (int r = c + 1; r < n; r++)
            if (std::fabs(A[r * n + c]) > std::fabs(A[pivot * n + c])) pivot = r;
        if (pivot != c)
        {
            for (int k = 0; k < n; k++) std::swap(A[c * n + k], A[pivot * n + k]);
            std::swap(b[c], b[pivot]);
        }
        for (int r = c + 1; r < n; r++)
        {
            double f = A[r * n + c] / A[c * n + c];
            if (f == 0.0) continue;
            for (int k = c; k < n; k++) A[r * n + k] -= f * A[c * n + k];
            b[r] -= f * b[c];
        }
    }
    std::vector<double> x(n, 0.0);
    for (int r = n - 1; r >= 0; r--)
    {
        double s = b[r];
        for (int k = r + 1; k < n; k++) s -= A[r * n + k] * x[k];
        x[r] = s / A[r * n + r];
    }
    return x;
}

cVector3d xyz(const HomogeneousPoint& h) { return cVector3d(h.x, h.y, h.z); }
} // namespace


NurbsSurface::NurbsSurface(int numU, int numV, int orderU, int orderV)
    : m_numU(numU), m_numV(numV), m_kU(orderU), m_kV(orderV)
{
    if (orderU < 1 || orderV < 1 || orderU > MAX_ORDER || orderV > MAX_ORDER ||
        numU < orderU || numV < orderV)
        throw std::invalid_argument("NurbsSurface: need 1 <= order <= MAX_ORDER and at least order control points");

    m_U = standardKnots(numU - 1, orderU);
    m_V = standardKnots(numV - 1, orderV);
    m_grevilleU = greville(m_U, numU, orderU);
    m_grevilleV = greville(m_V, numV, orderV);
    m_x.assign(numU * numV, 0.0);
    m_y.assign(numU * numV, 0.0);
    m_z.assign(numU * numV, 0.0);
    m_w.assign(numU * numV, 1.0);
    for (int i = 0; i < numU; i++)
        for (int j = 0; j < numV; j++)
        {
            x(i, j) = xMin + m_grevilleU[i] * (xMax - xMin);
            y(i, j) = yMin + m_grevilleV[j] * (yMax - yMin);
        }
}

// Algorithm 2.3.1 on the lifted control points (CPSC 689)
cVector3d NurbsSurface::evaluate(double u, double v) const
{
    u = std::clamp(u, 0.0, 1.0);
    v = std::clamp(v, 0.0, 1.0);
    int du = findDelta(u, m_U, m_numU - 1, m_kU);
    int dv = findDelta(v, m_V, m_numV - 1, m_kV);

    HomogeneousPoint C[MAX_ORDER], D[MAX_ORDER];
    for (int a = 0; a < m_kU; a++)              // rows i = du, du-1, ..., du-kU+1
    {
        int i = du - a;
        for (int b = 0; b < m_kV; b++)          // D[b] = P_(i, dv-b), lifted
        {
            int j = dv - b;
            D[b] = toHomogeneous(controlPoint(i, j), w(i, j));
        }
        C[a] = evaluateActiveInPlace(v, dv, D, m_V, m_kV);   // E_delta along v
    }
    return fromHomogeneous(evaluateActiveInPlace(u, du, C, m_U, m_kU));   // then along u
}

// derivatives
SurfaceDerivatives NurbsSurface::derivatives(double u, double v, int order) const
{
    order = std::clamp(order, 0, 2);
    u = std::clamp(u, 0.0, 1.0);
    v = std::clamp(v, 0.0, 1.0);
    int du = findDelta(u, m_U, m_numU - 1, m_kU);
    int dv = findDelta(v, m_V, m_numV - 1, m_kV);

    // Nu[a][r] = a-th derivative of N_(du-kU+1+r)(u); the same for Nv
    double Nu[3][MAX_ORDER], Nv[3][MAX_ORDER];
    basisFunctionDerivatives(u, du, m_U, m_kU, order, Nu);
    basisFunctionDerivatives(v, dv, m_V, m_kV, order, Nv);

    // A[a][b] = d^(a+b) Qw / du^a dv^b
    HomogeneousPoint A[3][3];
    for (int r = 0; r < m_kU; r++)
    {
        int i = du - m_kU + 1 + r;
        HomogeneousPoint row[3];               // row[b] = sum_s Nv[b][s] Pw_(i, j)
        for (int s = 0; s < m_kV; s++)
        {
            int j = dv - m_kV + 1 + s;
            HomogeneousPoint Pw = toHomogeneous(controlPoint(i, j), w(i, j));
            for (int b = 0; b <= order; b++) row[b] = row[b] + Nv[b][s] * Pw;
        }
        for (int a = 0; a <= order; a++)
            for (int b = 0; a + b <= order; b++)
                A[a][b] = A[a][b] + Nu[a][r] * row[b];
    }

    const double w0 = A[0][0].w;
    SurfaceDerivatives D;
    D.S = xyz(A[0][0]) / w0;
    if (order >= 1)
    {
        D.Su = (xyz(A[1][0]) - A[1][0].w * D.S) / w0;
        D.Sv = (xyz(A[0][1]) - A[0][1].w * D.S) / w0;
    }
    if (order >= 2)
    {
        D.Suu = (xyz(A[2][0]) - 2.0 * A[1][0].w * D.Su - A[2][0].w * D.S) / w0;
        D.Suv = (xyz(A[1][1]) - A[1][0].w * D.Sv - A[0][1].w * D.Su - A[1][1].w * D.S) / w0;
        D.Svv = (xyz(A[0][2]) - 2.0 * A[0][1].w * D.Sv - A[0][2].w * D.S) / w0;
    }
    return D;
}

// Newton's method on F(u, v) = (X(u, v) - x, Y(u, v) - y) = 0
void NurbsSurface::paramsAt(double px, double py, double& u, double& v) const
{
    u = paramU(px);
    v = paramV(py);
    for (int iteration = 0; iteration < 20; iteration++)
    {
        SurfaceDerivatives D = derivatives(u, v, 1);
        double ex = D.S.x() - px, ey = D.S.y() - py;
        if (std::fabs(ex) < 1e-12 && std::fabs(ey) < 1e-12) return;

        // [Xu Xv; Yu Yv] (du, dv) = -(ex, ey)
        double a = D.Su.x(), b = D.Sv.x(), c = D.Su.y(), d = D.Sv.y();
        double det = a * d - b * c;
        if (std::fabs(det) < 1e-12) return;      // the surface is vertical here: keep the last estimate
        double un = std::clamp(u - (d * ex - b * ey) / det, 0.0, 1.0);
        double vn = std::clamp(v - (a * ey - c * ex) / det, 0.0, 1.0);
        if (un == u && vn == v) return;           // (x, y) is beyond the surface's edge: stay at the edge
        u = un;
        v = vn;
    }
}

void NurbsSurface::interpolateHeights(const std::function<double(double, double)>& target)
{
    std::fill(m_w.begin(), m_w.end(), 1.0);
    for (int i = 0; i < m_numU; i++)
        for (int j = 0; j < m_numV; j++)
        {
            x(i, j) = xMin + m_grevilleU[i] * (xMax - xMin);
            y(i, j) = yMin + m_grevilleV[j] * (yMax - yMin);
        }

    // target values at the Greville points: T[i][j] = target(x_i, y_j)
    std::vector<double> T(m_numU * m_numV);
    for (int i = 0; i < m_numU; i++)
        for (int j = 0; j < m_numV; j++)
            T[index(i, j)] = target(x(i, j), y(i, j));

    // The surface at Greville point (r, c) is (Au Z Av^T)[r][c]
    std::vector<double> Au = collocation(m_U, m_grevilleU, m_kU);
    std::vector<double> Av = collocation(m_V, m_grevilleV, m_kV);

    std::vector<double> W(m_numU * m_numV);
    for (int j = 0; j < m_numV; j++)
    {
        std::vector<double> column(m_numU);
        for (int i = 0; i < m_numU; i++) column[i] = T[index(i, j)];
        std::vector<double> solution = solve(Au, column);
        for (int i = 0; i < m_numU; i++) W[index(i, j)] = solution[i];
    }
    for (int i = 0; i < m_numU; i++)
    {
        std::vector<double> row(W.begin() + index(i, 0), W.begin() + index(i, 0) + m_numV);
        std::vector<double> solution = solve(Av, row);
        for (int j = 0; j < m_numV; j++) z(i, j) = solution[j];
    }
}

void NurbsSurface::moveSurfacePoint(double u, double v, const cVector3d& delta)
{
    u = std::clamp(u, 0.0, 1.0);
    v = std::clamp(v, 0.0, 1.0);
    int du = findDelta(u, m_U, m_numU - 1, m_kU);
    int dv = findDelta(v, m_V, m_numV - 1, m_kV);
    double Nu[MAX_ORDER], Nv[MAX_ORDER];
    basisFunctions(u, du, m_U, m_kU, Nu);
    basisFunctions(v, dv, m_V, m_kV, Nv);

    // rational basis functions R_ij = w_ij Nu_i Nv_j / sum(w N N)
    double R[MAX_ORDER][MAX_ORDER];
    double denominator = 0.0;
    for (int a = 0; a < m_kU; a++)
        for (int b = 0; b < m_kV; b++)
        {
            R[a][b] = w(du - m_kU + 1 + a, dv - m_kV + 1 + b) * Nu[a] * Nv[b];
            denominator += R[a][b];
        }

    double sumSquares = 0.0;
    for (int a = 0; a < m_kU; a++)
        for (int b = 0; b < m_kV; b++)
        {
            R[a][b] /= denominator;
            sumSquares += R[a][b] * R[a][b];
        }
    if (sumSquares <= 0.0) return;

    for (int a = 0; a < m_kU; a++)
        for (int b = 0; b < m_kV; b++)
        {
            int k = index(du - m_kU + 1 + a, dv - m_kV + 1 + b);
            double share = R[a][b] / sumSquares;
            m_x[k] += share * delta.x();
            m_y[k] += share * delta.y();
            m_z[k] += share * delta.z();
        }
}
