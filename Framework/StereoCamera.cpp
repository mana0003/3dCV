//
//  StereoCamera.cpp
//  Assignment 2 – Parts 1, 2, 3  |  3d Computer Vision, HTWG Konstanz
//
//
//  THEORIE – Stereo-Normal-Case (Vorlesung §3, Folie ~80-90)
//  ----------------------------------------------------------
//
//  Aufbau:
//          N1 ←── b ───→ N2
//           \            /
//            \          /
//             P  (3-D)
//
//  Beide Kameras haben:
//    • dieselbe Brennweite f
//    • dieselbe optische Achse (parallel, beide schauen in die gleiche Richtung)
//    • N2 = N1 + b * x̂  (b = Baseline, x̂ = gemeinsame x-Achse)
//
//  Projektion von P in linke/rechte Kamera:
//    xL = f * (Px - N1x) / (Pz - N1z)   (vereinfacht: N1z = N2z)
//    xR = f * (Px - N2x) / (Pz - N2z)
//       = f * (Px - N1x - b) / (Pz - N1z)
//
//  Disparität:
//    d = xL - xR = f * b / Z_cam
//    ⟹  Z_cam = f * b / d
//
//  Dann:
//    X_cam = xL * Z_cam / f
//    Y_cam = yL * Z_cam / f
//
//  Rücktransformation in Weltkoordinaten:
//    P_world = N1 + X_cam * m_camX + Y_cam * m_camY - Z_cam * m_opticalAxis
//              ^                                       ^
//              Projektionszentrum linke Kamera         optische Achse zeigt von
//                                                      der Kamera WEG (Konvention)
//
//

#include "StereoCamera.h"
#include <QtMath>
#include <QMatrix4x4>

// Farben für die zweite Kamera (etwas anders als Kamera 1, damit man sie unterscheiden kann)
static const QColor COL2_IMAGE_PLANE(80, 80, 255, 80);   // bläulich, halbtransparent

// Farbe der rekonstruierten Punkte
static const QColor COL_BASELINE    (200, 200, 200);      // weiß/grau = Verbindungslinie Kameras

//
//  Hilfsfunktion: Zweite Kamera erzeugen
//
PerspectiveCamera StereoCamera::buildCam2(const PerspectiveCamera& cam1,
                                          float baseline,
                                          float errorDeg)
{

    //  Normal-Case-Aufbau:
    //  N2 = N1 + baseline * camX1
    // Im Normal Case sitzt cam2 RECHTS von cam1 (positiver camX-Richtung),
    // Plus, weil camX nach rechts zeigt → cam2 nach rechts versetzt (gemäß Folie 20).

    QVector3D N2 = cam1.N() + baseline * cam1.getCamX();

    QVector3D viewDir2 = -cam1.getOpticalAxis(); // optische Achse zeigt von Kamera weg
    // viewDir = -opticalAxis (Konvention)

    QVector3D upDir2   =  cam1.getCamY();


    //  Part 3: Kleiner Rotationsfehler um die y-Achse der Kamera
    //  (simuliert Kalibrierungsfehler)

    if (std::abs(errorDeg) > 1e-5f) {
        // Rotationsmatrix um camY-Achse
        QMatrix4x4 rot;
        rot.setToIdentity();
        rot.rotate(errorDeg, cam1.getCamY()); // Qt-Funktion: Grad, Achse
        viewDir2 = rot.map(viewDir2).normalized();
    }

    return PerspectiveCamera(N2, viewDir2, upDir2,
                             cam1.f(),
                             cam1.getImageWidth(),
                             cam1.getImageHeight());
}

//
//  Konstruktor
//
StereoCamera::StereoCamera(const PerspectiveCamera& cam1,
                           float baseline,
                           float errorDeg)
    : m_cam1    (cam1)
    , m_cam2    (buildCam2(cam1, baseline, errorDeg))
    , m_baseline(baseline)
    , m_errorDeg(errorDeg)
{
    type = SceneObjectType::ST_STEREO_CAMERA;
}

//
//  affineMap – transformiert beide Kameras mit derselben Matrix
//
void StereoCamera::affineMap(const QMatrix4x4& M)
{
    m_cam1.affineMap(M);
    m_cam2.affineMap(M);
}

//
//  draw – zeichnet beide Kameras + Baseline + rekonstruierte Punkte
//
void StereoCamera::draw(const RenderCamera& renderer,
                        const QColor& /*color*/,
                        float /*lineWidth*/) const
{
    // --- Kamera 1 wird bereits vom SceneManager gezeichnet ---
    // --- Kamera 2 zeichnen ---
    m_cam2.draw(renderer, COL2_IMAGE_PLANE, 2.0f);

    // Baseline visualisieren (Linie zwischen den Projektionszentren)
    renderer.renderLine(m_cam1.N(),
                        m_cam2.N(),
                        COL_BASELINE, 2.0f);
}

//
//  reconstruct – Stereo-Normal-Case für EIN Punktpaar
//
QVector3D StereoCamera::reconstruct(const QVector2D& imgPtLeft,
                                    const QVector2D& imgPtRight) const
{

    //  Disparität (= Unterschied der x-Bildkoordinaten)
    //  d = xL - xR
    //  Achtung: Falls d ≈ 0, liegt der Punkt im Unendlichen → guard
    float xL = imgPtLeft .x();
    float yL = imgPtLeft .y();
    float xR = imgPtRight.x();

    float d = xL - xR;                         // Disparität
    if (std::abs(d) < 1e-7f)
        return QVector3D(0, 0, 0);             // degenerierter Fall

    float f = m_cam1.f();
    float b = m_baseline;

    //  Tiefe (Kamerakoordinaten der rechten Kamera)
    float Zc =  f * b / d;                     // Z im Kamerasystem
    float Xc =  xL * Zc / f;                   // X im Kamerasystem
    float Yc =  yL * Zc / f;                   // Y im Kamerasystem


    //  Rücktransformation: Kamerakoordinaten → Weltkoordinaten
    QVector3D P = m_cam1.N()
                  + Xc * m_cam1.getCamX()
                  + Yc * m_cam1.getCamY()
                  - Zc * m_cam1.getOpticalAxis(); // optische Achse zeigt von Kamera WEG,

    return P;
}

//
//  reconstructAll – Batch-Version
//
std::vector<QVector3D> StereoCamera::reconstructAll(
    const std::vector<QVector2D>& ptsLeft,
    const std::vector<QVector2D>& ptsRight) const
{
    std::vector<QVector3D> result;
    size_t n = std::min(ptsLeft.size(), ptsRight.size());
    result.reserve(n);
    for (size_t i = 0; i < n; ++i)
        result.push_back(reconstruct(ptsLeft[i], ptsRight[i]));
    return result;
}