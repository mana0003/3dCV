#pragma once
//
// PerspectiveCamera – Assignment 1, Parts 2 & 3
//
// General perspective camera model, lecture §2.2 (slides 63-65):
//
//   Camera coords:  (xc, yc, zc)^T  =  R^T * (P - N)
//
//   Image coords:   x' = x0' - f * xc / zc
//                   y' = y0' - f * yc / zc
//
// Intrinsic:  f (focal length), H=(x0',y0') (principal point)
// Extrinsic:  N (centre of projection), R (rotation matrix, columns = camera axes)
//

#include "SceneObject.h"
#include "RenderCamera.h"

#include <QVector2D>
#include <QVector3D>
#include <QColor>
#include <vector>

// Forward declaration so we can store raw pointers to registered objects.
class SceneObject;

class PerspectiveCamera : public SceneObject
{
public:
    // -----------------------------------------------------------------------
    // Constructor
    //   N         – centre of projection in world space
    //   viewDir   – direction the camera looks toward (normalised internally)
    //   upDir     – approximate world-up vector (will be orthogonalised)
    //   focalLen  – focal length f > 0
    //   imgW/H    – physical size of the image plane (for visualisation)
    // -----------------------------------------------------------------------
    PerspectiveCamera(const QVector3D& N,
                      const QVector3D& viewDir,
                      const QVector3D& upDir,
                      float focalLen,
                      float imgW,
                      float imgH);

    ~PerspectiveCamera() override = default;

    // SceneObject interface --------------------------------------------------
    // draw() visualises the camera body AND draws the projected image.
    void draw(const RenderCamera& renderer,
              const QColor&       color,
              float               lineWidth) const override;

    void affineMap(const QMatrix4x4& M) override;


    // -----------------------------------------------------------------------
    // Project one 3-D world point to 2-D image coordinates.
    // Returns false if the point lies on the camera's xy-plane (zc == 0).
    // -----------------------------------------------------------------------
    bool projectPoint(const QVector3D& P, QVector2D& imgPt) const;

    /// Convert 2-D image coords (u,v) to a 3-D point ON the image plane.
    QVector3D imagePlanePt(float u, float v) const;

    // Getters
    QVector3D N()  const { return m_N; }
    float     f()  const { return m_f; }
    QVector3D getCamX()          const { return m_camX; }
    QVector3D getCamY()          const { return m_camY; }
    QVector3D getOpticalAxis()   const { return m_opticalAxis; }
    float     getImageWidth()    const { return m_imgW; }
    float     getImageHeight()   const { return m_imgH; }

private:
    // Extrinsic ---------------------------------------------------------------
    QVector3D m_N;           ///< centre of projection (world coords)
    QVector3D m_camX;        ///< camera x-axis (right)     in world coords
    QVector3D m_camY;        ///< camera y-axis (up)        in world coords
    QVector3D m_opticalAxis; ///< camera z-axis = -viewDir  in world coords

    // Intrinsic ---------------------------------------------------------------
    float m_f;               ///< focal length
    float m_x0p;             ///< principal point x' (image-plane offset)
    float m_y0p;             ///< principal point y' (image-plane offset)
    float m_imgW;            ///< image-plane width  (visualisation)
    float m_imgH;            ///< image-plane height (visualisation)

    /// Fill the four corners of the image plane (world coords).
    void imagePlaneCorners(QVector3D& tl, QVector3D& tr,
                           QVector3D& bl, QVector3D& br) const;

    /// Draw image plane, axes, frustum lines, principal point.
    void drawBody(const RenderCamera& renderer) const;

};