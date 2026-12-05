#pragma once

#include "Surface.h"

struct SurfaceProjection
{
    double u = 0.0, v = 0.0;            // parameters of the closest point
    chai3d::cVector3d point;            // S(u, v)
    chai3d::cVector3d normal;           // unit normal (Su x Sv)
    double distance = 0.0;              
    bool perpendicular = false;         
                                
    int iterations = 0;
};

SurfaceProjection closestPoint(const Surface& s, const chai3d::cVector3d& p, double u, double v);

// (u, v) of the nearest of (n + 1) x (n + 1) evenly spaced samples
void nearestSample(const Surface& s, const chai3d::cVector3d& p, int n, double& u, double& v);
