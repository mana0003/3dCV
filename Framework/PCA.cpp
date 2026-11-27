//
// (c) Manal Amjad, 2026
//
#include "PCA.h"
#include <cmath>
#include <iostream>

PCA::PCA()
{
    type = SceneObjectType::ST_PCA;
}


void PCA::compute(const PointCloud& cloud)
{
    if (cloud.isEmpty()) return;
    const int N = cloud.size();

    // 1. centroid
    Eigen::Vector3d mu = Eigen::Vector3d::Zero();
    for (const auto& p : cloud)
        mu += Eigen::Vector3d(p.x(), p.y(), p.z());
    mu /= N;
    centroid = QVector3D(float(mu.x()), float(mu.y()), float(mu.z())); // Baryzentrum

    // 2. covariance matrix  C = (1/N) * sum_i (q_i * q_i^T),  q_i = p_i - mu
    Eigen::Matrix3d C = Eigen::Matrix3d::Zero();
    for (const auto& p : cloud) {
        Eigen::Vector3d q(p.x() - mu.x(), p.y() - mu.y(), p.z() - mu.z());
        C += q * q.transpose();
    }
    C /= N;

    // 3. eigendecomposition — SelfAdjointEigenSolver returns eigenvalues in ascending order
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(C);
    if (solver.info() != Eigen::Success) {
        std::cerr << "PCA: eigendecomposition failed\n";
        return;
    }

    // reverse to descending order (largest variance first)
    eigenvalues  = solver.eigenvalues() .reverse();
    eigenvectors = solver.eigenvectors().rowwise().reverse();

    // enforce right-handed system: e3 = e1 x e2 crossprod
    eigenvectors.col(2) = eigenvectors.col(0).cross(eigenvectors.col(1));

    computed = true;

    std::cout << "PCA centroid: ("
              << centroid.x() << ", " << centroid.y() << ", " << centroid.z() << ")\n";
    std::cout << "PCA eigenvalues: "
              << eigenvalues(0) << ", " << eigenvalues(1) << ", " << eigenvalues(2) << "\n";
}

// ---------------------------------------------------------------------------
// Part 2 — align cloud (whose PCA is *this) to the reference PCA frame
//   transformation:  p  ->  V_ref * V_src^T * (p - c_src) + c_ref
// ---------------------------------------------------------------------------
void PCA::alignTo(PointCloud& cloud, const PCA& ref) const
{
    if (!computed || !ref.computed) return;

    // resolve eigenvector sign ambiguity: flip so each axis roughly agrees with ref
    Eigen::Matrix3d V  = eigenvectors;
    Eigen::Matrix3d VR = ref.eigenvectors;
    for (int i = 0; i < 3; ++i)
        if (V.col(i).dot(VR.col(i)) < 0.0) V.col(i) = -V.col(i);

    // rotation: R = V_ref * V_src^T
    Eigen::Matrix3d R = VR * V.transpose();

    // translation: t = c_ref - R * c_src
    Eigen::Vector3d cSrc(centroid.x(), centroid.y(), centroid.z());
    Eigen::Vector3d cRef(ref.centroid.x(), ref.centroid.y(), ref.centroid.z());
    Eigen::Vector3d t = cRef - R * cSrc;

    // build QMatrix4x4 (row, col notation)
    QMatrix4x4 M;
    M.setToIdentity();
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            M(r, c) = float(R(r, c));
    M(0, 3) = float(t(0));
    M(1, 3) = float(t(1));
    M(2, 3) = float(t(2));

    cloud.affineMap(M);
    std::cout << "PCA alignment applied.\n";
}


void PCA::affineMap(const QMatrix4x4& M)
{
    // transform centroid as a point
    QVector4D c4(centroid, 1.0f); // drehen + verschieben
    c4       = M * c4;
    centroid = QVector3D(c4);

    // transform eigenvectors as directions (no translation)
    for (int i = 0; i < 3; ++i) {
        QVector4D v4(float(eigenvectors(0,i)),
                     float(eigenvectors(1,i)),
                     float(eigenvectors(2,i)), 0.0f); // nur drehen
        v4 = M * v4;
        eigenvectors.col(i) = Eigen::Vector3d(v4.x(), v4.y(), v4.z()).normalized();
    }
}

void PCA::draw(const RenderCamera& camera, const QColor& /*color*/, float lineWidth) const
{
    if (!computed) return;

    const QColor axisColors[3] = { QColor(255, 255,   0),   // yellow  — largest variance
                                   QColor(  0, 255, 255),   // cyan    — 2nd variance
                                   QColor(255,   0, 255) }; // magenta — smallest variance

    // scale: 2 * sigma (two standard deviations) so axes are clearly visible
    for (int i = 0; i < 3; ++i) {
        float     scale = 2.0f * float(std::sqrt(std::max(0.0, eigenvalues(i))));
        QVector3D tip   = centroid + scale * QVector3D(float(eigenvectors(0,i)),
                                                       float(eigenvectors(1,i)),
                                                       float(eigenvectors(2,i)));
        camera.renderLine(centroid, tip, axisColors[i], lineWidth);
    }
}
