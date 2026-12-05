#pragma once
//------------------------------------------------------------------------------
// Press mode ("clay")
//------------------------------------------------------------------------------
#include "Contact.h"

#include <algorithm>

// pushing down surface?
struct PressState
{
    bool yielding = false;

    bool update(const Contact& c, bool allowed, double startDepth, double yieldDepth, double deadBand)
    {
        if (!allowed || !c.touching)                              yielding = false;
        else if (!yielding && c.depth > startDepth)               yielding = true;    // pressed hard enough: it gives
        else if (yielding && c.depth < yieldDepth - deadBand)     yielding = false;   // eased off: rigid again
        return yielding;
    }
};

// How far to move the touched surface point 
inline chai3d::cVector3d pressYield(const Contact& c, double yieldDepth, double deadBand, double maxStep)
{
    if (!c.touching || c.depth <= yieldDepth + deadBand) return chai3d::cVector3d(0, 0, 0);
    double sink = std::min(c.depth - yieldDepth, maxStep);
    return -sink * c.normal;
}
