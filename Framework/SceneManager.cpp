//
//  A very simple class for rudimentary scene management
//
//  (c) Georg Umlauf, 2021+2022+2023+2024
//

#include "SceneManager.h"
#include "PerspectiveCamera.h"
#include "Hexahedron.h"
#include "StereoCamera.h"
#include "PCA.h"
using enum SceneObjectType;


//  Hilfsfunktion: Projektion aller Kanten eines Hexahedrons
//  Gibt Paare (links, rechts) korrespondierender 2-D-Bildpunkte zurück,
//  die auf der Bildebene der angegebenen Kamera liegen.

static void projectHexEdges(const Hexahedron*       hex,
                            const PerspectiveCamera& cam,
                            const RenderCamera&      renderer,
                            const QColor&            edgeColor,
                            float                    lineWidth,
                            float                    clipHW,  // half-width  clip
                            float                    clipHH,  // half-height clip
                            // optional: collect projected 2-D points
                            std::vector<QVector2D>*  pts2d = nullptr)
{
    for (unsigned i = 0; i < 2 * Hexahedron::edgeCount; i += 2) {
        unsigned idxA = Hexahedron::edgeList[i];
        unsigned idxB = Hexahedron::edgeList[i + 1];
        if (idxA >= hex->size() || idxB >= hex->size()) continue;

        QVector2D pA, pB;
        if (!cam.projectPoint((*hex)[idxA], pA)) continue;
        if (!cam.projectPoint((*hex)[idxB], pB)) continue;

        // Clipping (verhindert riesige Linien bei fast-hinter-Kamera-Punkten)
        if (std::abs(pA.x()) > clipHW || std::abs(pA.y()) > clipHH) continue;
        if (std::abs(pB.x()) > clipHW || std::abs(pB.y()) > clipHH) continue;

        // 2-D → zurück auf 3-D-Bildebene, dann rendern
        renderer.renderLine(cam.imagePlanePt(pA.x(), pA.y()),
                            cam.imagePlanePt(pB.x(), pB.y()),
                            edgeColor, lineWidth);

        // Punkte für Rekonstruktion sammeln (jeder Eckpunkt nur einmal)
        if (pts2d) {
            pts2d->push_back(pA);
            pts2d->push_back(pB);
        }
    }
}


//  Hilfsfunktion: Projektion aller ECKEN (nicht Kanten) eines Hexahedrons
//  Wird für die Stereo-Rekonstruktion gebraucht: wir brauchen korrespondierende
//  Eckpunkte, nicht Kantenpaare.

static void projectHexVertices(const Hexahedron*       hex,
                               const PerspectiveCamera& cam,
                               float                    clipHW,
                               float                    clipHH,
                               std::vector<QVector2D>&  pts2d,
                               std::vector<bool>&       valid)
{
    for (unsigned i = 0; i < hex->size(); ++i) {
        QVector2D p;
        bool ok = cam.projectPoint((*hex)[i], p);
        if (ok && std::abs(p.x()) <= clipHW && std::abs(p.y()) <= clipHH) {
            pts2d.push_back(p);
            valid.push_back(true);
        } else {
            pts2d.push_back(QVector2D(0,0));
            valid.push_back(false);
        }
    }
}

//
// iterates all objects under its control and has them drawn by the renderer
//
void SceneManager::draw(const RenderCamera& renderer, const QColor& color) const
{
    // Abgabe 3: isVisible()-Check — unsichtbare Objekte (z.B. ausgeblendete Bäume) überspringen
    for (auto obj : *this) if (obj && obj->isVisible()) {
        switch (obj->getType()) {
        case ST_AXES:
            obj->draw(renderer,COLOR_AXES,2.0f);
            break;
        case ST_PLANE:
            obj->draw(renderer,COLOR_PLANE,0.3f);
            break;
        case ST_CUBE:
        case ST_HEXAHEDRON:
            obj->draw(renderer,color,2.0f);
            break;
        case ST_POINT_CLOUD:
            obj->draw(renderer,COLOR_POINT_CLOUD,3.0f);     // last argument unused
            break;
        // Abgabe 3: KD-Tree zeichnen — die eigentliche Farbwahl passiert in KDTree::drawNode()
        case ST_KD_TREE:
            obj->draw(renderer, COLOR_SCENE, 2.0f);   // COLOR_SCENE wird intern ignoriert
            break;
        // Abgabe 3: Oct-Tree zeichnen — die eigentliche Farbwahl passiert in OctTree::drawNode()
        case ST_OCT_TREE:
            obj->draw(renderer, COLOR_SCENE, 2.0f);   // COLOR_SCENE wird intern ignoriert
            break;
        // Abgabe 5: PCA-Achsen zeichnen (Farben werden intern in PCA::draw gewählt)
        case ST_PCA:
            obj->draw(renderer, QColor(), 4.0f);
            break;
        case ST_PERSPECTIVE_CAMERA: {
            // TODO: Assignement 1, Part 3
            // This is the place to invoke the perspective camera's projection method and draw the projected objects.
            // 1. Zuerst die Kamera selbst zeichnen (Linse, Frustum, etc.)
            const PerspectiveCamera* cam = static_cast<const PerspectiveCamera*>(obj);
            cam->draw(renderer, color, 2.0f);

            // 2. Jetzt geht der Manager alle Objekte in der Szene durch
            for (auto sceneObj : *this) {
                // Kamera überspringen
                if (!sceneObj || sceneObj == cam) continue;

                // Wenn es ein Würfel ist, projizieren wir ihn
                if (sceneObj->getType() == ST_HEXAHEDRON || sceneObj->getType() == ST_CUBE) {
                    const Hexahedron* hex = static_cast<const Hexahedron*>(sceneObj);

                    // Alle Kanten (Linien) des Würfels durchgehen
                    for (unsigned i = 0; i < 2 * Hexahedron::edgeCount; i += 2) {
                        unsigned idxA = Hexahedron::edgeList[i];
                        unsigned idxB = Hexahedron::edgeList[i + 1];

                        if (idxA >= hex->size() || idxB >= hex->size()) continue;

                        QVector2D pA, pB;
                        // Die 3D-Punkte durch die Kameralinse auf 2D (pA, pB) projizieren
                        if (cam->projectPoint((*hex)[idxA], pA) && cam->projectPoint((*hex)[idxB], pB)) {

                            // Checken ob der Punkt grob auf dem Bild ist, damit keine Endlos-Linien entstehen
                            float hw = 6.0f;
                            float hh = 6.0f;
                            if (std::abs(pA.x()) > hw || std::abs(pA.y()) > hh) continue;
                            if (std::abs(pB.x()) > hw || std::abs(pB.y()) > hh) continue;

                            // Die berechneten 2D-Pixel wieder als 3D-Punkte auf die Leinwand legen
                            QVector3D wA = cam->imagePlanePt(pA.x(), pA.y());
                            QVector3D wB = cam->imagePlanePt(pB.x(), pB.y());

                            // Grüne Linie auf die Leinwand zeichnen
                            renderer.renderLine(wA, wB, QColor(20, 230, 20), 2.0f);
                        }
                    }
                }
            }
                break;
            }
        case ST_STEREO_CAMERA: {
            // TODO: Assignement 2, Part 1 - 3
            // Part 1: This is the place to invoke the stereo camera's projection method and draw the projected objects.
            // Part 2: This is the place to invoke the stereo camera's reconstruction method.
            // Part 3: This is the place to invoke the stereo camera's reconstruction method using misaligned stereo cameras.
            const StereoCamera* stereo =
                static_cast<const StereoCamera*>(obj);

            // === Part 1: Beide Kameras zeichnen ===========================
            // Kamera 1
            stereo->cam1().draw(renderer, color, 2.0f);
            // Kamera 2 + Baseline werden von stereo->draw() gezeichnet
            stereo->draw(renderer, color, 2.0f);

            // === Part 2 & 3: Projektion + Rekonstruktion ==================
            for (auto sceneObj : *this) {
                if (!sceneObj) continue;
                if (sceneObj->getType() != ST_HEXAHEDRON &&
                    sceneObj->getType() != ST_CUBE) continue;

                const Hexahedron* hex =
                    static_cast<const Hexahedron*>(sceneObj);

                // Clip großzügig: Szene ist breiter als die Bildebene,
                // daher auf das 4-fache der Bildgröße erweitern damit
                // alle Würfel vollständig abgebildet werden
                const float clipHW = stereo->cam1().getImageWidth()  * 2.0f;
                const float clipHH = stereo->cam1().getImageHeight() * 2.0f;

                // --- Projektion auf linke Kamera (grün) ---
                projectHexEdges(hex, stereo->cam1(), renderer,
                                QColor(20, 230, 20), 2.0f,
                                clipHW, clipHH);

                // --- Projektion auf rechte Kamera (blau) --
                projectHexEdges(hex, stereo->cam2(), renderer,
                                QColor(60, 100, 255), 2.0f,
                                clipHW, clipHH);

                // --- Rekonstruktion: Ecken projizieren und rekonstruieren --
                std::vector<QVector2D> ptsL, ptsR;
                std::vector<bool>      validL, validR;

                projectHexVertices(hex, stereo->cam1(),
                                   clipHW, clipHH, ptsL, validL);
                projectHexVertices(hex, stereo->cam2(),
                                   clipHW, clipHH, ptsR, validR);

                // Nur Punkte rekonstruieren, die in BEIDEN Kameras sichtbar sind
                size_t n = std::min({ptsL.size(), ptsR.size(),
                                     validL.size(), validR.size()});

                // Farbe: orange = korrekte Rekonstruktion, rot = mit Fehler
                // (Part 3 hat errorDeg != 0 → andere Farbe)
                QColor reconColor = QColor(255, 200, 0);   // orange = Part 2

                for (size_t i = 0; i < n; ++i) {
                    if (!validL[i] || !validR[i]) continue;

                    QVector3D P = stereo->reconstruct(ptsL[i], ptsR[i]);

                    // Rekonstruierten Punkt als Kugel/Punkt rendern
                    renderer.renderPoint(P, reconColor, 8.0f);

                    // Verbindungslinie: Original-3D-Punkt → Rekonstruktion
                    // (zeigt den Rekonstruktionsfehler bei Part 3)
                    renderer.renderLine((*hex)[i], P,
                                        QColor(255, 255, 255, 80), 1.0f);
                }
            }
            break;
        }

        default: break;
        }
    }
}