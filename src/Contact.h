#pragma once
//------------------------------------------------------------------------------
// Contact between the pointer and the surface, and the force that results.
//------------------------------------------------------------------------------
#include "chai3d.h"
#include "ClosestPoint.h"
#include "Surface.h"

struct Contact
{
    bool touching = false;              // the pointer is inside the surface
    bool over = false;                  // the pointer is over or under the surface (not off its edge)
    double depth = 0.0;                 // penetration depth: distance to the surface, world units
    double u = 0.0, v = 0.0;            // parameters of the closest surface point
    chai3d::cVector3d surfacePoint;     // closest point on the surface
    chai3d::cVector3d normal;           // surface normal there (pointing out)
    chai3d::cVector3d force;            // newtons
};

// what the haptic loop remembers from one frame
struct ContactTracker
{
    bool valid = false;        // u, v hold last frame's closest point
    bool touching = false;
    double u = 0.5, v = 0.5;
    unsigned frame = 0;
};

// Penalty (spring) contact
inline Contact computeContact(const Surface& s, const chai3d::cVector3d& p, double stiffness, ContactTracker& t)
{
    SurfaceProjection best;
    if (t.valid && t.touching)
    {
        best = closestPoint(s, p, t.u, t.v);
    }
    else
    {
        best = closestPoint(s, p, s.paramU(p.x()), s.paramV(p.y()));
        auto consider = [&](double u, double v) {
            SurfaceProjection other = closestPoint(s, p, u, v);
            if (other.distance < best.distance) best = other;
        };
        if (t.valid) consider(t.u, t.v);
        if (t.frame++ % 32 == 0)
        {
            double u, v;
            nearestSample(s, p, 16, u, v);
            consider(u, v);
        }
    }

    Contact c;
    c.u = best.u;
    c.v = best.v;
    c.surfacePoint = best.point;
    c.normal = best.normal;
    c.over = best.perpendicular;

    // which side of the surface the pointer is on? > 0 outside, < 0 inside
    double side = chai3d::cDot(p - best.point, best.normal);
    c.touching = c.over && side < 0.0;
    if (c.touching)
    {
        c.depth = -side;
        c.force = (stiffness * c.depth) * c.normal;
    }

    t.valid = true;
    t.touching = c.touching;
    t.u = best.u;
    t.v = best.v;
    return c;
}
