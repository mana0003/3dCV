//
// PCA — Principal Component Analysis on a 3D point cloud
//
// Part 1: compute() finds centroid and principal axes via eigendecomposition of
//         the covariance matrix (using Eigen::SelfAdjointEigenSolver).
//         draw() visualises the three axes scaled by sqrt(eigenvalue).
//
// Part 2: alignTo() applies the PCA frame of one cloud onto another:
//         p  →  V_ref * V_src^T * (p - c_src) + c_ref
//
// (c) Manal Amjad, 2026
//
#pragma once

#include "SceneObject.h"
#include "PointCloud.h"

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>

class PCA : public SceneObject
{
public:
    PCA();
    virtual ~PCA() override = default;

    // compute PCA from a point cloud
    void compute(const PointCloud& cloud);

    // transform 'cloud' (which has this PCA) so it aligns with 'ref'
    void alignTo(PointCloud& cloud, const PCA& ref) const;

    bool isComputed() const { return computed; }

    virtual void affineMap(const QMatrix4x4& M) override;
    virtual void draw(const RenderCamera& camera,
                      const QColor&       color     = COLOR_AXES,
                      float               lineWidth = 3.0f) const override;

    const Eigen::Matrix3d& getEigenvectors() const { return eigenvectors; }
    const Eigen::Vector3d& getEigenvalues()  const { return eigenvalues;  }
    QVector3D              getCentroid()     const { return centroid;      }

private:
    QVector3D       centroid;
    Eigen::Vector3d eigenvalues;   // descending order
    Eigen::Matrix3d eigenvectors;  // columns = principal axes, descending eigenvalue
    bool            computed = false;
};
