// PerspectiveCamera.cpp

#include "PerspectiveCamera.h" // Kamera wird in die Welt gesetzt
#include <QColor>
#include <cmath>

static const QColor COL_IMAGE_PLANE (255,  80,  80, 80);  // semi-transparent pink
static const QColor COL_BORDER      (220,  30,  30);
static const QColor COL_PROJ_CENTRE (200,   0, 200);      // magenta
static const QColor COL_PRINCIPAL   (255, 255,   0);      // yellow
static const QColor COL_AXIS_X      (220,  50,  50);      // red
static const QColor COL_AXIS_Y      ( 50, 220,  50);      // green
static const QColor COL_OPTICAL     (180,  20,  20);      // dark red
static const QColor COL_FRUSTUM     (160,  60,  60);

PerspectiveCamera::PerspectiveCamera(const QVector3D& N,
                                     const QVector3D& viewDir,
                                     const QVector3D& upDir,
                                     float focalLen,
                                     float imgW,
                                     float imgH)
    : m_N(N)
    , m_f(focalLen)
    , m_x0p(0.0f)
    , m_y0p(0.0f)
    , m_imgW(imgW)
    , m_imgH(imgH)
{
    type = SceneObjectType::ST_PERSPECTIVE_CAMERA;

    QVector3D vd  = viewDir.normalized();
    m_opticalAxis = -vd; // z_cam

    // extrinsic camera parameters
    m_camX = QVector3D::crossProduct(vd, upDir.normalized()).normalized();
    m_camY = QVector3D::crossProduct(m_opticalAxis, m_camX).normalized();
}

void PerspectiveCamera::affineMap(const QMatrix4x4& M)
{
    m_N = M.map(m_N);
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
}

bool PerspectiveCamera::projectPoint(const QVector3D& P, QVector2D& imgPt) const
{
    QVector3D d = P - m_N; // pulls the point viritually to the Camera

    float xc = QVector3D::dotProduct(m_camX,        d); // scalar product is executed by using the world coordinate and local coordinate of the camera
    float yc = QVector3D::dotProduct(m_camY,        d);
    float zc = QVector3D::dotProduct(m_opticalAxis, d);

    if (std::abs(zc) < 1e-7f) return false; // The point lies exactly in the plane of the camera lens, then result false because we cant deivde by 0

    imgPt.setX(m_x0p - m_f * xc / zc);
    imgPt.setY(m_y0p - m_f * yc / zc);
    return true;
}

QVector3D PerspectiveCamera::imagePlanePt(float u, float v) const // Convert 2-D image coords (u,v) to a 3-D point ON the image plane.
{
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

void PerspectiveCamera::drawBody(const RenderCamera& renderer) const
{
    QVector3D tl, tr, bl, br;
    imagePlaneCorners(tl, tr, bl, br);

    renderer.renderPlane(tl, tr, br, bl, COL_IMAGE_PLANE, 0.30f);
    renderer.renderLine(tl, tr, COL_BORDER, 2.0f);
    renderer.renderLine(tr, br, COL_BORDER, 2.0f);
    renderer.renderLine(br, bl, COL_BORDER, 2.0f);
    renderer.renderLine(bl, tl, COL_BORDER, 2.0f);

    // intrinsic camera parameters
    QVector3D H = imagePlanePt(m_x0p, m_y0p);
    renderer.renderPoint(H, COL_PRINCIPAL, 8.0f);

    float cs = m_imgW * 0.04f;
    renderer.renderLine(H - cs * m_camX, H + cs * m_camX, COL_PRINCIPAL, 1.5f);
    renderer.renderLine(H - cs * m_camY, H + cs * m_camY, COL_PRINCIPAL, 1.5f);

    renderer.renderPoint(m_N, COL_PROJ_CENTRE, 10.0f);

    float axLen = m_f * 0.7f;
    renderer.renderLine(m_N, m_N + axLen * m_camX, COL_AXIS_X, 2.5f);
    renderer.renderLine(m_N, m_N + axLen * m_camY, COL_AXIS_Y, 2.5f);
    renderer.renderLine(m_N, H, COL_OPTICAL, 1.5f);

    renderer.renderLine(m_N, tl, COL_FRUSTUM, 1.0f);
    renderer.renderLine(m_N, tr, COL_FRUSTUM, 1.0f);
    renderer.renderLine(m_N, bl, COL_FRUSTUM, 1.0f);
    renderer.renderLine(m_N, br, COL_FRUSTUM, 1.0f);
}