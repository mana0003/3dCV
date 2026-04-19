// PerspectiveCamera.cpp
// Assignment 1 – Parts 2 & 3  |  3d Computer Vision, HTWG Konstanz
// (c) Student, 2026
//
// -----------------------------------------------------------------------
// General perspective projection (lecture §2.2, slide 63-65):
//
//   Camera coordinates:
//     (xc, yc, zc)^T  =  R^T * (P - N)
//   where  R = [m_camX | m_camY | m_opticalAxis]  (columns = camera axes)
//
//   Image coordinates (affine version A, slide 63):
//     x'  =  x0'  -  f * xc / zc
//     y'  =  y0'  -  f * yc / zc
//
//   Homogeneous version B (slide 64):
//     [x']     [ f  0  x0'] [ r11 r21 r31  -x~0 ] [x]
//     [y'] ~=  [ 0  f  y0'] [ r12 r22 r32  -y~0 ] [y]
//     [1 ]     [ 0  0  -1 ] [ r13 r23 r33  -z~0 ] [z]
//                                                  [1]
// -----------------------------------------------------------------------

#include "PerspectiveCamera.h"
#include "Hexahedron.h"

#include <QColor>
#include <cmath>

// Color palette (matching SceneManager convention)
static const QColor COL_IMAGE_PLANE (255,  80,  80, 80);  // semi-transparent pink
static const QColor COL_BORDER      (220,  30,  30);
static const QColor COL_PROJ_CENTRE (200,   0, 200);       // magenta
static const QColor COL_PRINCIPAL   (255, 255,   0);       // yellow
static const QColor COL_AXIS_X      (220,  50,  50);       // red
static const QColor COL_AXIS_Y      ( 50, 220,  50);       // green
static const QColor COL_OPTICAL     (180,  20,  20);       // dark red
static const QColor COL_FRUSTUM     (160,  60,  60);
static const QColor COL_PROJECTED   ( 20, 230,  20);       // bright green

// =========================================================================
// Constructor
// =========================================================================
PerspectiveCamera::PerspectiveCamera(const QVector3D& N,
                                     const QVector3D& viewDir,
                                     const QVector3D& upDir,
                                     float focalLen,
                                     float imgW,
                                     float imgH)
    : m_N(N)            // Added the leading colon here
    , m_f(focalLen)     // Corrected the comma sequence
    , m_x0p(0.0f)
    , m_y0p(0.0f)
    , m_imgW(imgW)
    , m_imgH(imgH)
{
    // Assign the type inside the constructor body
    type = SceneObjectType::ST_PERSPECTIVE_CAMERA;

    // Build orthonormal camera frame:
    // -z_cam  = viewDir   (camera looks along -z_cam toward the scene)
    //  x_cam  = viewDir × upDir   (right)
    //  y_cam  = z_cam    × x_cam  (true up)
    QVector3D vd  = viewDir.normalized();
    m_opticalAxis = -vd; // z_cam

    m_camX = QVector3D::crossProduct(vd, upDir.normalized()).normalized();
    m_camY = QVector3D::crossProduct(m_opticalAxis, m_camX).normalized();
}

// =========================================================================
// SceneObject interface
// =========================================================================

void PerspectiveCamera::affineMap(const QMatrix4x4& M)
{
    // Transform centre of projection
    m_N = M.map(m_N);

    // Rotate the three camera axes (no translation for direction vectors)
    QMatrix4x4 R = M;
    R.setColumn(3, QVector4D(0,0,0,1));
    m_camX        = R.map(m_camX       ).normalized();
    m_camY        = R.map(m_camY       ).normalized();
    m_opticalAxis = R.map(m_opticalAxis).normalized();
}

void PerspectiveCamera::draw(const RenderCamera& renderer,
                             const QColor&       /*color*/,
                             float               /*lineWidth*/) const
{
    drawBody(renderer);
    drawProjections(renderer);
}

// =========================================================================
// Register objects for projection
// =========================================================================
void PerspectiveCamera::addSceneObject(const SceneObject* obj)
{
    if (obj && obj != this)
        m_objects.push_back(obj);
}

// =========================================================================
// Core math: project P → image coordinates (x', y')
// =========================================================================
bool PerspectiveCamera::projectPoint(const QVector3D& P, QVector2D& imgPt) const
{
    QVector3D d = P - m_N;

    // (xc, yc, zc) = R^T * d   with R columns = (m_camX, m_camY, m_opticalAxis)
    float xc = QVector3D::dotProduct(m_camX,        d);
    float yc = QVector3D::dotProduct(m_camY,        d);
    float zc = QVector3D::dotProduct(m_opticalAxis, d);

    if (std::abs(zc) < 1e-7f) return false;   // on camera xy-plane

    // Affine perspective projection (lecture §2.2, slide 63)
    imgPt.setX(m_x0p - m_f * xc / zc);
    imgPt.setY(m_y0p - m_f * yc / zc);
    return true;
}

// =========================================================================
// Helpers
// =========================================================================

// Map image-plane 2-D coords (u, v) to a 3-D world point.
// The image plane sits at distance f from N along -m_opticalAxis.
QVector3D PerspectiveCamera::imagePlanePt(float u, float v) const
{
    // Centre of image plane: N + f * (-m_opticalAxis) = N - f * m_opticalAxis
    // (because m_opticalAxis = -viewDir, so -m_opticalAxis = viewDir)
    QVector3D centre = m_N - m_f * m_opticalAxis;
    return centre + u * m_camX + v * m_camY;
}

void PerspectiveCamera::imagePlaneCorners(QVector3D& tl, QVector3D& tr,
                                          QVector3D& bl, QVector3D& br) const
{
    float hw = m_imgW * 0.5f;
    float hh = m_imgH * 0.5f;
    tl = imagePlanePt(-hw,  hh);
    tr = imagePlanePt( hw,  hh);
    bl = imagePlanePt(-hw, -hh);
    br = imagePlanePt( hw, -hh);
}

// =========================================================================
// Draw camera body (Part 2 visualisation)
// =========================================================================
void PerspectiveCamera::drawBody(const RenderCamera& renderer) const
{
    QVector3D tl, tr, bl, br;
    imagePlaneCorners(tl, tr, bl, br);

    // ---- 1. Image plane – semi-transparent filled quad --------------------
    renderer.renderPlane(tl, tr, br, bl, COL_IMAGE_PLANE, 0.30f);

    // ---- 2. Image plane border --------------------------------------------
    renderer.renderLine(tl, tr, COL_BORDER, 2.0f);
    renderer.renderLine(tr, br, COL_BORDER, 2.0f);
    renderer.renderLine(br, bl, COL_BORDER, 2.0f);
    renderer.renderLine(bl, tl, COL_BORDER, 2.0f);

    // ---- 3. Principal point H (image plane centre + any offset) -----------
    QVector3D H = imagePlanePt(m_x0p, m_y0p);
    renderer.renderPoint(H, COL_PRINCIPAL, 8.0f);

    // draw a small cross at H
    float cs = m_imgW * 0.04f;
    renderer.renderLine(H - cs * m_camX, H + cs * m_camX, COL_PRINCIPAL, 1.5f);
    renderer.renderLine(H - cs * m_camY, H + cs * m_camY, COL_PRINCIPAL, 1.5f);

    // ---- 4. Centre of projection N ----------------------------------------
    renderer.renderPoint(m_N, COL_PROJ_CENTRE, 10.0f);

    // ---- 5. Camera axes (extrinsic pose) ----------------------------------
    float axLen = m_f * 0.7f;
    renderer.renderLine(m_N, m_N + axLen * m_camX,        COL_AXIS_X,   2.5f);
    renderer.renderLine(m_N, m_N + axLen * m_camY,        COL_AXIS_Y,   2.5f);
    renderer.renderLine(m_N, H,                            COL_OPTICAL,  1.5f); // optical axis

    // ---- 6. Frustum lines: N → four corners of image plane ----------------
    renderer.renderLine(m_N, tl, COL_FRUSTUM, 1.0f);
    renderer.renderLine(m_N, tr, COL_FRUSTUM, 1.0f);
    renderer.renderLine(m_N, bl, COL_FRUSTUM, 1.0f);
    renderer.renderLine(m_N, br, COL_FRUSTUM, 1.0f);
}

// =========================================================================
// Draw projections of all registered scene objects  (Part 3)
// =========================================================================
void PerspectiveCamera::drawProjections(const RenderCamera& renderer) const
{
    for (const SceneObject* obj : m_objects)
    {
        if (!obj) continue;

        SceneObjectType t = obj->getType();

        if (t == SceneObjectType::ST_HEXAHEDRON ||
            t == SceneObjectType::ST_CUBE)
        {
            // Hexahedron (and Cube) inherits from std::vector<QVector3D>
            // and uses a static edgeList – we cast and iterate.
            const Hexahedron* hex = static_cast<const Hexahedron*>(obj);

            // Project every vertex
            const unsigned eCount = Hexahedron::edgeCount;
            for (unsigned i = 0; i < 2 * eCount; i += 2)
            {
                unsigned idxA = Hexahedron::edgeList[i    ];
                unsigned idxB = Hexahedron::edgeList[i + 1];

                if (idxA >= hex->size() || idxB >= hex->size()) continue;

                QVector2D pA, pB;
                if (!projectPoint((*hex)[idxA], pA)) continue;
                if (!projectPoint((*hex)[idxB], pB)) continue;

                // Only draw if both points land on (or near) the image plane
                float hw = m_imgW * 1.5f;  // allow 1.5× margin
                float hh = m_imgH * 1.5f;
                if (std::abs(pA.x()) > hw || std::abs(pA.y()) > hh) continue;
                if (std::abs(pB.x()) > hw || std::abs(pB.y()) > hh) continue;

                // Map 2-D image coords back to 3-D world points on image plane
                QVector3D wA = imagePlanePt(pA.x(), pA.y());
                QVector3D wB = imagePlanePt(pB.x(), pB.y());

                renderer.renderLine(wA, wB, COL_PROJECTED, 2.0f);
            }

            // Draw projected vertices as points
            for (const QVector3D& v : *hex)
            {
                QVector2D ip;
                if (!projectPoint(v, ip)) continue;
                if (std::abs(ip.x()) > m_imgW * 1.5f) continue;
                if (std::abs(ip.y()) > m_imgH * 1.5f) continue;
                renderer.renderPoint(imagePlanePt(ip.x(), ip.y()),
                                     COL_PROJECTED, 5.0f);
            }
        }
        // Additional object types (Plane, Axes, etc.) can be added here.
    }
}