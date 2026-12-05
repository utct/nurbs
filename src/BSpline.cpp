#include "BSpline.h"

// Standard knot sequence
Knots standardKnots(int m, int k) {
        if (k < 1 || k > m + 1) return {};

        int numInterior = m - k + 1;
        double increment = 1.0 / double(m - k + 2);

        Knots knots;
        for (int i = 0; i < k; i++) {
                knots.push_back(0.0);
        }
        for (int j = 1; j <= numInterior; j++) {
                knots.push_back(double(j) * increment);
        }
        for (int i = 0; i < k; i++) {
                knots.push_back(1.0);
        }
        return knots;
}

// delta with knots[delta] <= u < knots[delta+1]
int findDelta(double u, const Knots& knots, int m, int k) {
        for (int i = 0; i <= m + k - 1; i++) {
                if (u >= knots[i] && u < knots[i + 1]) return i;
        }

        // we use the last segment for u at the end
        if (u == knots[m + 1]) return m;

        return -1;
}

// Multiplicity mu
int multiplicity(const Knots& knots, int i) {
        int mu = 1;
        while (i + mu < int(knots.size()) && knots[i + mu] == knots[i]) mu++;
        return mu;
}

// Non-zero basis functions at u
// With p = k - 1 the degree, N[j] after round j holds the degree-j functions
// N(d-j), ..., N_d - each round splits every function into its two
// higher-degree neighbours using the de Boor-Cox weights.
void basisFunctions(double u, int d, const Knots& knots, int k, double* N) {
        double left[MAX_ORDER], right[MAX_ORDER];
        N[0] = 1.0;
        for (int j = 1; j < k; j++) {
                left[j]  = u - knots[d + 1 - j];
                right[j] = knots[d + j] - u;
                double saved = 0.0;
                for (int r = 0; r < j; r++) {
                        double temp = N[r] / (right[r + 1] + left[j - r]);
                        N[r] = saved + right[r + 1] * temp;
                        saved = left[j - r] * temp;
                }
                N[j] = saved;
        }
}

// Basis functions and their derivatives 
void basisFunctionDerivatives(double u, int d, const Knots& knots, int k, int n, double ders[][MAX_ORDER]) {
        const int p = k - 1;
        double ndu[MAX_ORDER][MAX_ORDER];
        double left[MAX_ORDER], right[MAX_ORDER];
        double a[2][MAX_ORDER];

        ndu[0][0] = 1.0;
        for (int j = 1; j <= p; j++) {
                left[j]  = u - knots[d + 1 - j];
                right[j] = knots[d + j] - u;
                double saved = 0.0;
                for (int r = 0; r < j; r++) {
                        ndu[j][r] = right[r + 1] + left[j - r];  // knot difference
                        double temp = ndu[r][j - 1] / ndu[j][r];
                        ndu[r][j] = saved + right[r + 1] * temp;  // basis function
                        saved = left[j - r] * temp;
                }
                ndu[j][j] = saved;
        }
        for (int j = 0; j <= p; j++) ders[0][j] = ndu[j][p];

        // derivatives above the degree are zero
        const int top = std::min(n, p);
        for (int m = top + 1; m <= n; m++)
                for (int j = 0; j <= p; j++) ders[m][j] = 0.0;

        for (int r = 0; r <= p; r++) {
                int s1 = 0, s2 = 1;
                a[0][0] = 1.0;
                for (int m = 1; m <= top; m++) {
                        double value = 0.0;
                        int rk = r - m, pk = p - m;
                        if (r >= m) {
                                a[s2][0] = a[s1][0] / ndu[pk + 1][rk];
                                value = a[s2][0] * ndu[rk][pk];
                        }
                        int j1 = (rk >= -1) ? 1 : -rk;
                        int j2 = (r - 1 <= pk) ? m - 1 : p - r;
                        for (int j = j1; j <= j2; j++) {
                                a[s2][j] = (a[s1][j] - a[s1][j - 1]) / ndu[pk + 1][rk + j];
                                value += a[s2][j] * ndu[rk + j][pk];
                        }
                        if (r <= pk) {
                                a[s2][m] = -a[s1][m - 1] / ndu[pk + 1][r];
                                value += a[s2][m] * ndu[r][pk];
                        }
                        ders[m][r] = value;
                        std::swap(s1, s2);
                }
        }

        // multiply the m-th derivatives by p (p - 1) ... (p - m + 1)
        double factor = p;
        for (int m = 1; m <= top; m++) {
                for (int j = 0; j <= p; j++) ders[m][j] *= factor;
                factor *= (p - m);
        }
}

// -------------- NURBS --------------
// lifts a point with weight w
HomogeneousPoint toHomogeneous(const chai3d::cVector3d& p, double w) {
        return { w * p.x(), w * p.y(), w * p.z(), w };
}

// lifts each point with weight w
std::vector<HomogeneousPoint> toHomogeneous(const std::vector<chai3d::cVector3d>& points,
                                            const std::vector<double>& weights) {
        std::vector<HomogeneousPoint> lifted;
        for (size_t i = 0; i < points.size(); i++) {
                lifted.push_back(toHomogeneous(points[i], weights[i]));
        }
        return lifted;
}

// projects back to 3D by dividing by w
chai3d::cVector3d fromHomogeneous(const HomogeneousPoint& h) {
        return chai3d::cVector3d(h.x / h.w, h.y / h.w, h.z / h.w);
}

// B-spline of the lifted points (back projection)
std::vector<chai3d::cVector3d> sampleNURBS(const std::vector<chai3d::cVector3d>& points,
                                           const std::vector<double>& weights, int k, double du) {
        // Efficient algorithm (in homogeneous coordinates).
        std::vector<HomogeneousPoint> lifted = sampleBSpline(toHomogeneous(points, weights), k, du);
        std::vector<chai3d::cVector3d> curve;
        for (const auto& h : lifted) {
                curve.push_back(fromHomogeneous(h));
        }
        return curve;
}
