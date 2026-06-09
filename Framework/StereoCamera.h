#pragma once
// =============================================================================
//  StereoCamera.h
//  Assignment 2 – Parts 1, 2, 3  |  3d Computer Vision, HTWG Konstanz
//
//  Dieses Objekt enthält ZWEI PerspectiveCamera-Instanzen und implementiert:
//    - Part 1 : Darstellung der zweiten Kamera
//    - Part 2 : Stereo-Rekonstruktion (Normal Case)
//    - Part 3 : Fehlerfortpflanzung (1°-Fehler in 2. Kamera)
// =============================================================================

#include "SceneObject.h"
#include "PerspectiveCamera.h"
#include <QVector3D>
#include <QVector2D>
#include <QColor>
#include <vector>

class StereoCamera : public SceneObject
{
public:
    // -------------------------------------------------------------------------
    //  Konstruktor
    //  cam1      : die erste Kamera (aus Assignment 1)
    //  baseline  : Versatz der zweiten Kamera entlang der gemeinsamen x-Achse
    //  errorDeg  : Winkel in Grad, um den cam2 für Part 3 um die y-Achse
    //               gedreht wird (0 = kein Fehler, 1 = Part 3)
    // -------------------------------------------------------------------------
    StereoCamera(const PerspectiveCamera& cam1,
                 float baseline   = 2.0f,
                 float errorDeg   = 0.0f);

    // SceneObject-Interface
    void affineMap(const QMatrix4x4& M) override;
    void draw(const RenderCamera& renderer,
              const QColor& color,
              float lineWidth) const override;

    // -------------------------------------------------------------------------
    //  Stereo-Rekonstruktion (Normal Case)
    //
    //  Eingabe : korrespondierende 2-D-Bildpunkte xL/xR  (u,v in Bildkoord.)
    //  Ausgabe : rekonstruierter 3-D-Punkt P
    //
    //  Im Normal-Case gilt:
    //    • beide Kameras sind koplanar (gleiche y-Koordinate)
    //    • Baseline b läuft entlang der gemeinsamen x-Achse
    //    • Tiefe: Z = f * b / (xL - xR)      (Disparität d = xL - xR)
    //    • X    = xL * Z / f
    //    • Y    = yL * Z / f
    // -------------------------------------------------------------------------
    QVector3D reconstruct(const QVector2D& imgPtLeft,
                          const QVector2D& imgPtRight) const;

    // Batch-Rekonstruktion: alle Punkte aus den 2-D-Listen rekonstruieren
    // Gibt die rekonstruierten 3-D-Punkte zurück
    std::vector<QVector3D> reconstructAll(
        const std::vector<QVector2D>& ptsLeft,
        const std::vector<QVector2D>& ptsRight) const;

    // Zugriff auf die Einzelkameras (z.B. für SceneManager)
    const PerspectiveCamera& cam1() const { return m_cam1; }
    const PerspectiveCamera& cam2() const { return m_cam2; }

private:
    PerspectiveCamera m_cam1;       // linke  Kamera (= Kamera aus Assignment 1)
    PerspectiveCamera m_cam2;       // rechte Kamera (verschoben um baseline)
    float             m_baseline;   // Abstand der beiden Projektionszentren
    float             m_errorDeg;   // Rotationsfehler für Part 3

    // Hilfsfunktion: zweite Kamera aus erster ableiten
    static PerspectiveCamera buildCam2(const PerspectiveCamera& cam1,
                                       float baseline,
                                       float errorDeg);
};