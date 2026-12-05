#pragma once

#include "chai3d.h"
#include "dhdc.h"
#include "Surface.h"
#include <algorithm>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>

class Pointer
{
public:
    virtual ~Pointer() = default;
    virtual std::string name() const = 0;
    virtual chai3d::cVector3d position() = 0;
    virtual bool button() = 0;
    virtual void setForce(const chai3d::cVector3d& force) = 0;
    virtual bool hasForceFeedback() const = 0;

    virtual double stiffness() const = 0;

    // false (Falcon not in valid pos)
    virtual bool ready() { return true; }

    // raise button
    virtual bool secondaryButton() { return false; }

    // grab button
    virtual bool grabButton() { return false; }
};

class DhdPointer : public Pointer
{
public:
    // Opens the first device
    static std::unique_ptr<DhdPointer> open()
    {
        if (dhdGetDeviceCount() < 1) return nullptr;
        int id = dhdOpen();
        if (id < 0)
        {
            std::cout << "Could not open the haptic device: " << dhdErrorGetLastStr() << std::endl;
            return nullptr;
        }
        return std::unique_ptr<DhdPointer>(new DhdPointer(id));
    }

    ~DhdPointer() override
    {
        dhdSetForce(0.0, 0.0, 0.0, m_id);
        dhdEnableForce(DHD_OFF, m_id);
        dhdClose(m_id);
    }

    std::string name() const override { return m_name; }

    chai3d::cVector3d position() override
    {
        double x = 0.0, y = 0.0, z = 0.0;
        dhdGetPosition(&x, &y, &z, m_id);
        return m_scale * chai3d::cVector3d(x, y, z);
    }

    // Grip buttons
    static constexpr int GRAB_BUTTON = 2;

    bool button() override { return dhdGetButton(0, m_id) == DHD_ON; }

    bool secondaryButton() override
    {
        for (int b = 1; b <= 3; b++)
            if (b != GRAB_BUTTON && dhdGetButton(b, m_id) == DHD_ON) return true;
        return false;
    }

    bool grabButton() override { return dhdGetButton(GRAB_BUTTON, m_id) == DHD_ON; }

    void setForce(const chai3d::cVector3d& force) override
    {
        // stay below the device's force limit
        chai3d::cVector3d f = force;
        double maxForce = 0.8 * m_maxForce;
        if (f.length() > maxForce) f = maxForce * chai3d::cNormalize(f);
        dhdSetForce(f.x(), f.y(), f.z(), m_id);
    }

    bool hasForceFeedback() const override { return true; }

    double stiffness() const override { return 0.5 * m_maxStiffness / m_scale; }

    bool ready() override
    {
        int status[DHD_MAX_STATUS] = { 0 };
        if (dhdGetStatus(status, m_id) < 0) return false;
        return status[DHD_STATUS_RESET] == 0;
    }

private:
    explicit DhdPointer(int id) : m_id(id)
    {
        m_name = dhdGetSystemName(m_id);
        if (dhdGetSystemType(m_id) == DHD_DEVICE_FALCON)
        {
            // Falcon specifications 
            m_maxForce = 8.0;            // N
            m_maxStiffness = 3000.0;     // N/m
            m_workspaceRadius = 0.04;    // m
        }
        m_scale = 0.6 / m_workspaceRadius;
        dhdEnableForce(DHD_ON, m_id);
    }

    int m_id;
    std::string m_name;
    double m_maxForce = 8.0, m_maxStiffness = 2000.0, m_workspaceRadius = 0.05;
    double m_scale = 1.0;
};


//------------------------------------------------------------------------------
// Mouse stand-in. The mouse picks (x, y) over the surface; the pointer then
// sits at "hover" above the surface there. Scroll or the arrow keys change the
// hover; a negative hover means pressing into the surface. There is nothing to
// push back, so the force is only drawn on screen.
//
// While the grab button is held, the pointer stops following the surface's
// height (the grabbed surface follows the pointer instead): it moves in a
// level plane, and scrolling moves it up or down.
//------------------------------------------------------------------------------
class MousePointer : public Pointer
{
public:
    std::string name() const override { return "Mouse stand-in (no haptic device)"; }

    // called from the graphics thread (GLFW callbacks)
    void setXY(double x, double y)  { std::lock_guard<std::mutex> l(m_mutex); m_x = x; m_y = y; }
    void setButton(bool pressed)    { std::lock_guard<std::mutex> l(m_mutex); m_button = pressed; }
    void setButton2(bool pressed)   { std::lock_guard<std::mutex> l(m_mutex); m_button2 = pressed; }
    void setGrab(bool pressed)
    {
        std::lock_guard<std::mutex> l(m_mutex);
        if (pressed && !m_grab) m_grabBase = m_lastBase;
        m_grab = pressed;
    }
    void resetHover()               { std::lock_guard<std::mutex> l(m_mutex); m_hover = 0.05; }


    void limitHover(double lowest)  { std::lock_guard<std::mutex> l(m_mutex); m_hover = std::max(m_hover, lowest); }
    void changeHover(double dz)
    {
        std::lock_guard<std::mutex> l(m_mutex);
        m_hover = std::clamp(m_hover + dz, -0.15, 0.30);
    }

    chai3d::cVector3d position() override
    {
        double x, y, hover, base;
        bool grab;
        {
            std::lock_guard<std::mutex> l(m_mutex);
            x = m_x; y = m_y; hover = m_hover; grab = m_grab; base = m_grabBase;
        }
        if (!grab)
        {
            SurfacePtr s = currentSurface();
            base = (s && s->inDomain(x, y)) ? s->height(x, y) : 0.0;
            std::lock_guard<std::mutex> l(m_mutex);
            m_lastBase = base;
        }
        return chai3d::cVector3d(x, y, base + hover);
    }

    bool button() override { std::lock_guard<std::mutex> l(m_mutex); return m_button; }
    bool secondaryButton() override { std::lock_guard<std::mutex> l(m_mutex); return m_button2; }
    bool grabButton() override { std::lock_guard<std::mutex> l(m_mutex); return m_grab; }
    void setForce(const chai3d::cVector3d&) override {}
    bool hasForceFeedback() const override { return false; }
    double stiffness() const override { return 40.0; }

private:
    std::mutex m_mutex;
    double m_x = 0.0, m_y = 0.0, m_hover = 0.05;
    double m_lastBase = 0.0, m_grabBase = 0.0;     // surface height under the pointer; kept while grabbing
    bool m_button = false, m_button2 = false, m_grab = false;
};
