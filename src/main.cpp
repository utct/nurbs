#include "chai3d.h"
#include <GLFW/glfw3.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <iostream>
#include <memory>
#include <mutex>

#include "Contact.h"
#include "NurbsSurface.h"
#include "OscSender.h"
#include "Pointer.h"
#include "Sculpt.h"
#include "WaveTerrain.h"
#include "Surface.h"

using namespace chai3d;
using namespace std;

//------------------------------------------------------------------------------
// SHARED SURFACE
//------------------------------------------------------------------------------

static mutex      g_surfaceMutex;
static SurfacePtr g_surface;

SurfacePtr currentSurface()
{
    lock_guard<mutex> lock(g_surfaceMutex);
    return g_surface;
}

void setSurface(SurfacePtr surface)
{
    lock_guard<mutex> lock(g_surfaceMutex);
    g_surface = surface;
}

//------------------------------------------------------------------------------
// STATE
//------------------------------------------------------------------------------

// pointer
static unique_ptr<Pointer> g_pointer;
static MousePointer*       g_mouse = nullptr;   

struct DisplayState
{
    cVector3d position;
    Contact   contact;
    bool      button = false;    // dig
    bool      ready  = true;     
    bool      button2 = false;   // raise
    bool      grabbing = false;  
    double    grabU = 0.0, grabV = 0.0;   
    cVector3d force;             
    bool      pressing = false;  
};
static mutex        g_displayMutex;
static DisplayState g_display;

static const double ARROW_SCALE = 0.04;

// sound, values are sent to PlugData over OSC 
static unique_ptr<OscSender> g_osc;
static double g_heightMin = 0.0, g_heightMax = 1.0;  
static const double DEPTH_FULL = 0.03;                

// notes
static const int    NOTE_COUNT      = 10;
static const double NOTE_HYSTERESIS = 0.2;            // fraction of a band
static int          g_noteDegree    = 0;


static const int    WAVE_SIZE   = 256;     
static const double WAVE_ORBIT  = 0.07;    // radius 
static const double WAVE_GAIN   = 70.0;    
                                        
static const double WAVE_SMOOTH = 0.35;    

// sculpting (NURBS surface only)
static shared_ptr<const NurbsSurface> g_nurbs;       
static shared_ptr<const NurbsSurface> g_nurbsInitial;   // r reset
static bool         g_surfaceChanged = false;         
static const double SCULPT_SPEED = 0.12;           
static const double RAISE_SPEED  = 0.06;              
static const double SCULPT_MIN = -0.30, SCULPT_MAX = 0.30;   
static const double REACH_XY   = 0.60;                
static const double GRAB_STEP  = 0.01;                 
static const double GRAB_STIFFNESS = 0.25;             
static const double GRAB_FADE_IN   = 0.25;             

// PRESS MODE 
static atomic<bool> g_pressMode{ false };
static const double PRESS_START_DEPTH = 0.03;         
static const double PRESS_YIELD_DEPTH = 0.025;        
static const double PRESS_DEAD_BAND   = 0.002;         
static const double PRESS_STEP        = 0.02;          

// sculpted points stay within reach of the Falcon
static bool inReach(const cVector3d& p)
{
    return p.z() > SCULPT_MIN && p.z() < SCULPT_MAX && fabs(p.x()) < REACH_XY && fabs(p.y()) < REACH_XY;
}
static bool         g_canSculpt = false;               // NURBS surface (set once before the haptics thread starts)

static const int MESH_RESOLUTION = 96;
static const int GRID_LINES      = 24;

// scene
static cWorld*            world    = nullptr;
static cCamera*           camera   = nullptr;
static cViewport*         viewport = nullptr;
static cDirectionalLight* light    = nullptr;
static cMesh*             surfaceMesh   = nullptr;
static cMultiSegment*     gridLines     = nullptr;
static cShapeSphere*      cursor        = nullptr;
static cShapeSphere*      contactMarker = nullptr;
static cShapeLine*        forceArrow    = nullptr;
static cFontPtr           font;
static cLabel*            labelMode   = nullptr;
static cLabel*            labelState  = nullptr;

// threads and timing
static cThread*          hapticsThread = nullptr;
static volatile bool     simulationRunning  = false;
static volatile bool     simulationFinished = true;
static cFrequencyCounter freqCounterGraphics;
static cFrequencyCounter freqCounterHaptics;

// window
static GLFWwindow* window = nullptr;
static int framebufferW = 0, framebufferH = 0;

//------------------------------------------------------------------------------
// DECLARATIONS
//------------------------------------------------------------------------------

// (n + 1) x (n + 1) samples of the surface over (u, v), with N's
struct SurfaceSamples
{
    int n = 0;
    vector<cVector3d> position, normal;  // i * (n + 1) + j  (i  u, j  v)
};

cColorf surfaceColor(double height);
void computeHeightRange(const Surface& s);
void sampleSurface(const Surface& s, int n, SurfaceSamples& samples);
void buildSurfaceMesh(cMesh* mesh, const SurfaceSamples& samples);
void buildGridLines(cMultiSegment* lines, const SurfaceSamples& samples, int numLines);
void rebuildSurfaceGraphics(const Surface& s);
void updateWindowTitle();
void renderGraphics();
void renderHaptics();
void onExit();

void onErrorCallback(int error, const char* description);
void onFrameBufferSizeCallback(GLFWwindow*, int width, int height);
void onWindowContentScaleCallback(GLFWwindow*, float xscale, float yscale);
void onKeyCallback(GLFWwindow*, int key, int scancode, int action, int mods);
void onCursorPosCallback(GLFWwindow*, double xpos, double ypos);
void onMouseButtonCallback(GLFWwindow*, int button, int action, int mods);
void onScrollCallback(GLFWwindow*, double xoffset, double yoffset);

//==============================================================================

int main(int argc, char* argv[])
{
    //--------------------------------------------------------------------------
    // WINDOW
    //--------------------------------------------------------------------------

    if (!glfwInit())
    {
        cout << "failed to initialize GLFW" << endl;
        return 1;
    }
    glfwSetErrorCallback(onErrorCallback);

    const GLFWvidmode* mode = glfwGetVideoMode(glfwGetPrimaryMonitor());
    int windowW = (int)(0.9 * mode->height);
    int windowH = (int)(0.6 * mode->height);

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 2);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
    glfwWindowHint(GLFW_DOUBLEBUFFER, GLFW_TRUE);
    glfwWindowHint(GLFW_SAMPLES, 4);
    glfwWindowHint(GLFW_SCALE_TO_MONITOR, GLFW_TRUE);

    window = glfwCreateWindow(windowW, windowH, "NURBS haptics", NULL, NULL);
    if (!window)
    {
        cout << "failed to create window" << endl;
        glfwTerminate();
        return 1;
    }

    glfwSetKeyCallback(window, onKeyCallback);
    glfwSetFramebufferSizeCallback(window, onFrameBufferSizeCallback);
    glfwSetWindowContentScaleCallback(window, onWindowContentScaleCallback);
    glfwSetCursorPosCallback(window, onCursorPosCallback);
    glfwSetMouseButtonCallback(window, onMouseButtonCallback);
    glfwSetScrollCallback(window, onScrollCallback);
    glfwGetFramebufferSize(window, &framebufferW, &framebufferH);
    glfwSetWindowPos(window, (mode->width - windowW) / 2, (mode->height - windowH) / 2);
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

#ifdef GLEW_VERSION
    if (glewInit() != GLEW_OK)
    {
        cout << "failed to initialize GLEW" << endl;
        glfwTerminate();
        return 1;
    }
#endif

    //--------------------------------------------------------------------------
    // SURFACE
    //--------------------------------------------------------------------------

    // 24 x 24 cubic NURBS 
    bool usePeaks = false;
    for (int i = 1; i < argc; i++)
        if (strcmp(argv[i], "--peaks") == 0) usePeaks = true;

    PeaksSurface peaks;
    if (usePeaks)
    {
        setSurface(make_shared<PeaksSurface>());
    }
    else
    {
        auto nurbs = make_shared<NurbsSurface>(24, 24, 4, 4);
        nurbs->interpolateHeights([&](double x, double y) { return peaks.height(x, y); });
        g_nurbsInitial = nurbs;
        g_nurbs = nurbs;
        g_canSculpt = true;
        setSurface(nurbs);
    }
    cout << "Surface: " << (usePeaks ? "analytic peaks (no sculpting)" : "NURBS 24 x 24, cubic") << endl;

    // --press: start in press mode, M to switch modes
    for (int i = 1; i < argc; i++)
        if (strcmp(argv[i], "--press") == 0 && g_canSculpt) g_pressMode = true;
    updateWindowTitle();
    cout << "Mode: " << (g_pressMode ? "press (push into the surface to sculpt)" : "buttons") << "   (M switches)" << endl;

    // height range for colours and notes
    computeHeightRange(*currentSurface());

    //--------------------------------------------------------------------------
    // WORLD, CAMERA, LIGHT
    //--------------------------------------------------------------------------

    world = new cWorld();
    world->m_backgroundColor.setWhite();

    // camera in front of the surface (+x), looking down at it, z up.
    // On screen, +y is to the right and +x is toward the viewer, matching
    // the haptic device's own axes.
    camera = new cCamera(world);
    world->addChild(camera);
    camera->set(cVector3d(1.3, 0.0, 0.9),
                cVector3d(0.0, 0.0, 0.0),
                cVector3d(0.0, 0.0, 1.0));
    camera->setClippingPlanes(0.01, 10.0);

    light = new cDirectionalLight(world);
    world->addChild(light);
    light->setEnabled(true);
    light->setDir(-0.8, -0.3, -1.0);

    surfaceMesh = new cMesh();
    world->addChild(surfaceMesh);
    gridLines = new cMultiSegment();
    world->addChild(gridLines);
    rebuildSurfaceGraphics(*currentSurface());

    cursor = new cShapeSphere(0.015);
    world->addChild(cursor);

    contactMarker = new cShapeSphere(0.007);
    contactMarker->m_material->setBlack();
    world->addChild(contactMarker);

    forceArrow = new cShapeLine(cVector3d(0, 0, 0), cVector3d(0, 0, 0));
    forceArrow->setLineWidth(3.0);
    forceArrow->m_colorPointA.setRedCrimson();
    forceArrow->m_colorPointB.setRedCrimson();
    world->addChild(forceArrow);

    //--------------------------------------------------------------------------
    // The Falcon Connection :)
    //--------------------------------------------------------------------------

    // --mouse
    bool forceMouse = false;
    for (int i = 1; i < argc; i++)
        if (strcmp(argv[i], "--mouse") == 0) forceMouse = true;

    // Falcon (or another Force Dimension device) DHD driver 
    if (!forceMouse) g_pointer = DhdPointer::open();

    // mouse stand-in
    if (!g_pointer)
    {
        auto mouse = make_unique<MousePointer>();
        g_mouse = mouse.get();
        g_pointer = std::move(mouse);
    }
    cout << "Pointer: " << g_pointer->name() << endl;

    g_osc = make_unique<OscSender>(9000);
    cout << "Sending OSC /touch to 127.0.0.1:" << g_osc->port() << endl;

    //--------------------------------------------------------------------------
    // LABELS
    //--------------------------------------------------------------------------

    font = NEW_CFONT_CALIBRI_20();

    labelMode = new cLabel(font);
    labelMode->m_fontColor.setBlack();
    labelMode->setText("c. points, x, y, z, blend, moving vertical/horizontal, layers, closest point, clay");
    camera->m_frontLayer->addChild(labelMode);

    labelState = new cLabel(font);
    labelState->m_fontColor.setBlack();
    camera->m_frontLayer->addChild(labelState);

    float contentScaleW, contentScaleH;
    glfwGetWindowContentScale(window, &contentScaleW, &contentScaleH);
    viewport = new cViewport(camera, contentScaleW, contentScaleH);

    //--------------------------------------------------------------------------
    // RUN
    //--------------------------------------------------------------------------

    hapticsThread = new cThread();
    hapticsThread->start(renderHaptics, CTHREAD_PRIORITY_HAPTICS);
    atexit(onExit);

    while (!glfwWindowShouldClose(window))
    {
        renderGraphics();
        glfwPollEvents();
    }

    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}

//------------------------------------------------------------------------------
// SURFACE COLOUR
//------------------------------------------------------------------------------

cColorf surfaceColor(double height)
{
    const cColorf low(0.45f, 0.04f, 0.04f), high(0.95f, 0.30f, 0.22f);
    double range = g_heightMax - g_heightMin;
    float t = (range > 0.0) ? (float)cClamp((height - g_heightMin) / range, 0.0, 1.0) : 0.5f;
    return cColorf(low.getR() + t * (high.getR() - low.getR()),
                   low.getG() + t * (high.getG() - low.getG()),
                   low.getB() + t * (high.getB() - low.getB()));
}

//------------------------------------------------------------------------------
// HEIGHT RANGE
//------------------------------------------------------------------------------

void computeHeightRange(const Surface& s)
{
    const int n = 100;
    double hMin = 1e9, hMax = -1e9;
    for (int i = 0; i <= n; i++)
        for (int j = 0; j <= n; j++)
        {
            double h = s.evaluate(double(i) / n, double(j) / n).z();
            hMin = min(hMin, h);
            hMax = max(hMax, h);
        }
    g_heightMin = hMin;
    g_heightMax = hMax;
}

//------------------------------------------------------------------------------
// SURFACE SAMPLES
//------------------------------------------------------------------------------

void sampleSurface(const Surface& s, int n, SurfaceSamples& g)
{
    const int count = (n + 1) * (n + 1);
    g.n = n;
    g.position.resize(count);
    g.normal.resize(count);
    for (int i = 0; i <= n; i++)
        for (int j = 0; j <= n; j++)
            g.position[i * (n + 1) + j] = s.evaluate(double(i) / n, double(j) / n);

    auto P = [&](int i, int j) { return g.position[cClamp(i, 0, n) * (n + 1) + cClamp(j, 0, n)]; };
    for (int i = 0; i <= n; i++)
        for (int j = 0; j <= n; j++)
        {
            cVector3d normal = cCross(P(i + 1, j) - P(i - 1, j), P(i, j + 1) - P(i, j - 1));
            double length = normal.length();
            g.normal[i * (n + 1) + j] = (length > 1e-12) ? normal / length : cVector3d(0, 0, 1);
        }
}

void rebuildSurfaceGraphics(const Surface& s)
{
    static SurfaceSamples samples;
    sampleSurface(s, MESH_RESOLUTION, samples);
    buildSurfaceMesh(surfaceMesh, samples);
    buildGridLines(gridLines, samples, GRID_LINES);
}

//------------------------------------------------------------------------------
// SURFACE MESH
//------------------------------------------------------------------------------

void buildSurfaceMesh(cMesh* mesh, const SurfaceSamples& g)
{
    const int n = g.n;
    const unsigned int count = (n + 1) * (n + 1);
    const bool create = (mesh->getNumVertices() != count);
    if (create) mesh->clear();

    for (unsigned int k = 0; k < count; k++)
    {
        const cVector3d& p = g.position[k];
        if (create)
        {
            mesh->newVertex(p, g.normal[k], cVector3d(0, 0, 0), surfaceColor(p.z()));
        }
        else
        {
            mesh->m_vertices->setLocalPos(k, p);
            mesh->m_vertices->setNormal(k, g.normal[k]);
            mesh->m_vertices->setColor(k, surfaceColor(p.z()));
        }
    }

    if (create)
    {
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++)
            {
                unsigned int v00 = i * (n + 1) + j, v01 = v00 + 1;
                unsigned int v10 = v00 + (n + 1),  v11 = v10 + 1;
                mesh->newTriangle(v00, v10, v11);
                mesh->newTriangle(v00, v11, v01);
            }
        mesh->setUseVertexColors(true);
        mesh->setUseCulling(false);
    }
    mesh->markForUpdate(false);
}

//------------------------------------------------------------------------------
// GRID LINES
//------------------------------------------------------------------------------

static const float GRID_OPACITY = 0.3f;

void buildGridLines(cMultiSegment* lines, const SurfaceSamples& g, int numLines)
{
    const int n = g.n, every = n / numLines;
    const unsigned int count = 2 * (numLines + 1) * (n + 1);
    const bool create = (lines->getNumVertices() != count);
    if (create) lines->clear();

    const double lift = 0.003;
    unsigned int vertex = 0;
    for (int direction = 0; direction < 2; direction++)
        for (int l = 0; l <= numLines; l++)
            for (int k = 0; k <= n; k++, vertex++)
            {
                int i = (direction == 0) ? l * every : k;      // along u
                int j = (direction == 0) ? k : l * every;      // along v
                int sample = i * (n + 1) + j;
                cVector3d p = g.position[sample] + lift * g.normal[sample];
                cColorf c = surfaceColor(g.position[sample].z());
                c.set((1.0f - GRID_OPACITY) * c.getR(), (1.0f - GRID_OPACITY) * c.getG(),
                      (1.0f - GRID_OPACITY) * c.getB());
                if (create)
                {
                    lines->newVertex(p, c);
                    if (k > 0) lines->newSegment(vertex - 1, vertex);
                }
                else
                {
                    lines->m_vertices->setLocalPos(vertex, p);
                    lines->m_vertices->setColor(vertex, c);
                }
            }

    if (create)
    {
        lines->setUseVertexColors(true);
        lines->setLineWidth(1.0);
    }
    lines->markForUpdate(false);
}

//------------------------------------------------------------------------------
// GRAPHICS
//------------------------------------------------------------------------------

void renderGraphics()
{
    if (viewport == nullptr) return;

    DisplayState d;
    {
        lock_guard<mutex> lock(g_displayMutex);
        d = g_display;
    }

    // SCULPTING (NURBS only)
    static double lastTime = glfwGetTime();
    double now = glfwGetTime();
    double dt  = cClamp(now - lastTime, 0.0, 0.05);
    lastTime = now;

    auto editSurface = [](double u, double v, const cVector3d& delta) {
        auto edited = make_shared<NurbsSurface>(*g_nurbs);
        edited->moveSurfacePoint(u, v, delta);
        g_nurbs = edited;
        setSurface(edited);
        g_surfaceChanged = true;
    };
    if (g_nurbs && d.grabbing)
    {
        cVector3d target(cClamp(d.position.x(), -REACH_XY, REACH_XY),
                         cClamp(d.position.y(), -REACH_XY, REACH_XY),
                         cClamp(d.position.z(), SCULPT_MIN, SCULPT_MAX));
        cVector3d delta = target - g_nurbs->evaluate(d.grabU, d.grabV);
        double length = delta.length();
        if (length > GRAB_STEP) delta *= GRAB_STEP / length;
        if (length > 1e-6) editSurface(d.grabU, d.grabV, delta);
    }
    else if (g_nurbs && d.ready && d.contact.touching && (d.button || d.button2))
    {
        double press  = cClamp(d.contact.depth / DEPTH_FULL, 0.2, 1.0);
        double amount = d.button ? -SCULPT_SPEED * press * dt : RAISE_SPEED * dt;
        cVector3d delta = amount * d.contact.normal;
        if (inReach(d.contact.surfacePoint + delta)) editSurface(d.contact.u, d.contact.v, delta);
    }
    else if (g_nurbs && d.pressing)
    {
        // press mode
        cVector3d delta = pressYield(d.contact, PRESS_YIELD_DEPTH, PRESS_DEAD_BAND, PRESS_STEP);
        if (delta.length() > 0.0 && inReach(d.contact.surfacePoint + delta))
        {
            if (g_mouse) g_mouse->limitHover(-PRESS_YIELD_DEPTH);
            editSurface(d.contact.u, d.contact.v, delta);
        }
    }

    if (g_surfaceChanged)
    {
        rebuildSurfaceGraphics(*currentSurface());
        g_surfaceChanged = false;
    }

    // cursor
    cVector3d proxy = d.contact.touching ? d.contact.surfacePoint : d.position;
    cursor->setLocalPos(proxy);

    // colour of the ball
    if (d.grabbing)                               cursor->m_material->setYellowGold();
    else if (d.button || d.button2 || d.pressing) cursor->m_material->setGreenMediumAquamarine();
    else if (d.contact.touching)      cursor->m_material->setOrangeCoral();
    else                              cursor->m_material->setBlueRoyal();

    // the closest point on the surface, while the pointer is over (or under) 
    SurfacePtr s = currentSurface();
    bool overSurface = s && d.contact.over;
    contactMarker->setShowEnabled(overSurface);
    if (overSurface) contactMarker->setLocalPos(d.contact.surfacePoint);

    forceArrow->m_pointA = proxy;
    forceArrow->m_pointB = proxy + ARROW_SCALE * d.force;

    // sound
    //   /touch  x  y  height  depth  touching  note
    if (g_osc && s)
    {
        double hRange = max(g_heightMax - g_heightMin, 1e-9);
        double hNorm  = overSurface ? (d.contact.surfacePoint.z() - g_heightMin) / hRange : 0.0;

        double band = cClamp(hNorm, 0.0, 1.0) * NOTE_COUNT;
        if (overSurface && (band < g_noteDegree - NOTE_HYSTERESIS || band > g_noteDegree + 1 + NOTE_HYSTERESIS))
            g_noteDegree = cClamp((int)floor(band), 0, NOTE_COUNT - 1);

        g_osc->send("/touch", {
            (float)cClamp((d.position.x() - s->xMin) / (s->xMax - s->xMin), 0.0, 1.0),
            (float)cClamp((d.position.y() - s->yMin) / (s->yMax - s->yMin), 0.0, 1.0),
            (float)cClamp(hNorm, 0.0, 1.0),
            (float)cClamp(d.contact.depth / DEPTH_FULL, 0.0, 1.0),
            d.contact.touching ? 1.0f : 0.0f,
            (float)g_noteDegree });

        // the waveform around the touched point, eased toward from frame to frame
        static vector<float> wave;
        vector<float> target = terrainWave(*s, d.contact.u, d.contact.v, WAVE_SIZE, WAVE_ORBIT, WAVE_GAIN);
        if (wave.size() != target.size()) wave = target;
        for (size_t i = 0; i < wave.size(); i++) wave[i] += float(WAVE_SMOOTH) * (target[i] - wave[i]);
        g_osc->send("/wave", wave);
    }

    // labels
    int displayW = viewport->getDisplayWidth();
    int displayH = viewport->getDisplayHeight();

    (void)displayW;
    labelState->setText(d.ready ? "" : "Falcon not homed yet: pull the grip all the way out, then push it all the way in.");

    labelMode->setLocalPos(20, displayH - 35);
    labelState->setLocalPos(20, displayH - 68);

    // render
    world->updateShadowMaps(false, false);
    viewport->renderView(framebufferW, framebufferH);
    glFinish();
    glfwSwapBuffers(window);
    freqCounterGraphics.signal(1);
}

//------------------------------------------------------------------------------
// HAPTICS
//------------------------------------------------------------------------------

void renderHaptics()
{
    simulationRunning  = true;
    simulationFinished = false;

    int  loop  = 0;
    bool ready = false;
    ContactTracker tracker;    // last frame's closest point

    bool      grabbing = false;
    double    grabU = 0.0, grabV = 0.0;
    cVector3d grabAnchor;
    auto      grabStart = chrono::steady_clock::now();

    PressState press;         

    while (simulationRunning)
    {
        
        if (loop++ % 100 == 0) ready = g_pointer->ready();

        SurfacePtr s = currentSurface();
        cVector3d p  = g_pointer->position();

        Contact c;
        if (s && ready) c = computeContact(*s, p, g_pointer->stiffness(), tracker);

        // grab
        bool digButton   = g_pointer->button();
        bool raiseButton = g_pointer->secondaryButton();
        bool grabButton  = g_pointer->grabButton();
        if (!grabButton || !ready || !g_canSculpt)
        {
            grabbing = false;
        }
        else if (!grabbing && c.touching)
        {
            grabbing   = true;
            grabU      = c.u;
            grabV      = c.v;
            grabAnchor = g_nurbsInitial->evaluate(grabU, grabV);   // set once at startup, never changed: safe to read here
            grabStart  = chrono::steady_clock::now();
        }

        cVector3d force = c.force;

        // press mode
        bool canPress = g_pressMode && g_canSculpt && ready && !grabbing && !digButton && !raiseButton &&
                        inReach(c.surfacePoint - PRESS_YIELD_DEPTH * c.normal);
        if (press.update(c, canPress, PRESS_START_DEPTH, PRESS_YIELD_DEPTH, PRESS_DEAD_BAND) &&
            c.depth > PRESS_YIELD_DEPTH)
            force = (g_pointer->stiffness() * PRESS_YIELD_DEPTH) * c.normal;

        if (grabbing)
        {
            double t = chrono::duration<double>(chrono::steady_clock::now() - grabStart).count() / GRAB_FADE_IN;
            double fade = (t >= 1.0) ? 1.0 : t * t * (3.0 - 2.0 * t);
            force += (fade * GRAB_STIFFNESS * g_pointer->stiffness()) * (grabAnchor - p);
        }
        g_pointer->setForce(force);

        {
            lock_guard<mutex> lock(g_displayMutex);
            g_display.position = p;
            g_display.contact  = c;
            g_display.force    = force;
            g_display.button   = digButton;
            g_display.ready    = ready;
            g_display.button2  = raiseButton;
            g_display.grabbing = grabbing;
            g_display.grabU    = grabU;
            g_display.grabV    = grabV;
            g_display.pressing = press.yielding;
        }

        freqCounterHaptics.signal(1);

        if (!g_pointer->hasForceFeedback()) cSleepMs(1);
    }

    g_pointer->setForce(cVector3d(0, 0, 0));
    simulationFinished = true;
}

//------------------------------------------------------------------------------

void onExit()
{
    simulationRunning = false;
    while (!simulationFinished) cSleepMs(100);

    g_pointer.reset();      // releases the force 
    g_mouse = nullptr;

    delete hapticsThread;
    delete world;
}

//------------------------------------------------------------------------------
// INPUT CALLBACKS
//------------------------------------------------------------------------------

void onCursorPosCallback(GLFWwindow* w, double xpos, double ypos)
{
    if (!g_mouse) return;
    SurfacePtr s = currentSurface();
    if (!s) return;

    int width, height;
    glfwGetWindowSize(w, &width, &height);
    double u = cClamp(xpos / width, 0.0, 1.0);    // left .. right
    double v = cClamp(ypos / height, 0.0, 1.0);   // top .. bottom

    // left-right moves along y, up-down moves along x (top = far side)
    g_mouse->setXY(s->xMin + v * (s->xMax - s->xMin),
                   s->yMin + u * (s->yMax - s->yMin));
}

// mouse fallback
void onMouseButtonCallback(GLFWwindow*, int button, int action, int mods)
{
    if (!g_mouse) return;
    bool pressed = (action == GLFW_PRESS);

    if (button == GLFW_MOUSE_BUTTON_LEFT)
    {
        if (pressed && (mods & GLFW_MOD_SHIFT)) g_mouse->setGrab(true);
        else if (pressed)                       g_mouse->setButton(true);
        else
        {
            g_mouse->setButton(false);
            g_mouse->setGrab(false);
        }
    }
    
    else if (button == GLFW_MOUSE_BUTTON_RIGHT)  g_mouse->setButton2(pressed);
    else if (button == GLFW_MOUSE_BUTTON_MIDDLE) g_mouse->setGrab(pressed);
}

void onScrollCallback(GLFWwindow*, double, double yoffset)
{
    if (g_mouse) g_mouse->changeHover(-0.004 * yoffset);
}

void onKeyCallback(GLFWwindow* w, int key, int, int action, int)
{
    if (action != GLFW_PRESS && action != GLFW_REPEAT) return;

    if (key == GLFW_KEY_ESCAPE || key == GLFW_KEY_Q)
        glfwSetWindowShouldClose(w, GLFW_TRUE);
    else if (g_mouse && key == GLFW_KEY_DOWN)
        g_mouse->changeHover(-0.01);
    else if (g_mouse && key == GLFW_KEY_UP)
        g_mouse->changeHover(+0.01);
    else if (g_mouse && key == GLFW_KEY_H)
        g_mouse->resetHover();
    else if (key == GLFW_KEY_M && action == GLFW_PRESS && g_canSculpt)
    {
        // switch modes
        g_pressMode = !g_pressMode;
        updateWindowTitle();
        cout << "Mode: " << (g_pressMode ? "press (push into the surface to sculpt)" : "buttons") << endl;
    }
    else if ((key == GLFW_KEY_R || key == GLFW_KEY_C) && g_nurbsInitial)
    {
        // reset the surface
        g_nurbs = g_nurbsInitial;
        setSurface(g_nurbs);
        g_surfaceChanged = true;
    }
}

void updateWindowTitle()
{
    if (window) glfwSetWindowTitle(window, g_pressMode ? "NURBS haptics - press mode" : "NURBS haptics");
}

void onFrameBufferSizeCallback(GLFWwindow*, int width, int height)
{
    framebufferW = width;
    framebufferH = height;
}

void onWindowContentScaleCallback(GLFWwindow*, float xscale, float yscale)
{
    if (viewport) viewport->setContentScale(xscale, yscale);
}

void onErrorCallback(int, const char* description)
{
    cout << "GLFW error: " << description << endl;
}
