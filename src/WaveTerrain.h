#pragma once

#include "Surface.h"

#include <algorithm>
#include <cmath>
#include <vector>

inline double organTone(double angle)
{
    return std::sin(angle) + 0.35 * std::sin(2.0 * angle) + 0.15 * std::sin(3.0 * angle);
}

inline std::vector<float> terrainWave(const Surface& s, double u0, double v0, int size, double orbit, double gain)
{
    const double PI = 3.14159265358979323846;
    std::vector<double> angle(size), h(size);
    double mean = 0.0;
    for (int k = 0; k < size; k++)
    {
        angle[k] = 2.0 * PI * k / size;
        h[k] = s.evaluate(u0 + orbit * std::cos(angle[k]), v0 + orbit * std::sin(angle[k])).z();
        mean += h[k] / size;
    }

    // tilt
    double c1 = 0.0, s1 = 0.0;
    for (int k = 0; k < size; k++)
    {
        c1 += 2.0 / size * (h[k] - mean) * std::cos(angle[k]);
        s1 += 2.0 / size * (h[k] - mean) * std::sin(angle[k]);
    }

    std::vector<double> wave(size);
    double waveSquares = 0.0, toneSquares = 0.0, peak = 0.0;
    for (int k = 0; k < size; k++)
    {
        double curvature = h[k] - mean - c1 * std::cos(angle[k]) - s1 * std::sin(angle[k]);
        double tone = organTone(angle[k]);
        wave[k] = tone + gain * curvature;
        waveSquares += wave[k] * wave[k];
        toneSquares += tone * tone;
        peak = std::max(peak, std::fabs(wave[k]));
    }

    double scale = std::min(std::sqrt(toneSquares / waveSquares), 2.0 / peak);
    std::vector<float> table(size + 3);
    for (int i = 0; i < size + 3; i++) table[i] = float(scale * wave[(i - 1 + size) % size]);
    return table;
}
