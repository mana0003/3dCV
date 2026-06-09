//
// Oct-Tree — Abgabe 3, Part 3
//
// Implementierung nach der formalen Quadtree/Octree-Definition des Professors
// (Vorlesung 04, Folien 4/18-23), auf 3D erweitert
//
#pragma once

#include "SceneObject.h"   // Basisklasse für alle Szenenobjekte
#include "PointCloud.h"    // Punktwolken-Klasse, aus der der Baum gebaut wird
#include <vector>          // std::vector für die Punktmengen pro Oktant
#include <memory>          // std::unique_ptr für die Kindknoten

// Anzahl der Ebenen, die visualisiert werden (0, 1, 2 → erste 3 Ebenen)
static constexpr int OCT_VIS_LEVELS = 3;

// ---------------------------------------------------------------------------
// OctNode — ein einzelner Knoten des Oct-Trees
// ---------------------------------------------------------------------------
struct OctNode {
    int depth = 0;       // Tiefe im Baum (Wurzel = 0)

    QVector3D bboxMin;   // minimale Ecke der Bounding Box dieser Zelle
    QVector3D bboxMax;   // maximale Ecke der Bounding Box dieser Zelle

    // 8 Kinder für die 8 Oktanten — Index kodiert welcher Oktant:
    //   Bit 0 gesetzt → p.x >= mid.x  (rechte Hälfte in X)
    //   Bit 1 gesetzt → p.y >= mid.y  (obere Hälfte in Y)
    //   Bit 2 gesetzt → p.z >= mid.z  (hintere Hälfte in Z)
    // → Index 0 = (xmin,ymin,zmin)-(xmid,ymid,zmid)  [linke-untere-vordere Zelle]
    // → Index 7 = (xmid,ymid,zmid)-(xmax,ymax,zmax)  [rechte-obere-hintere Zelle]
    std::unique_ptr<OctNode> children[8];   // leere Oktanten bleiben nullptr
};

// ---------------------------------------------------------------------------
// OctTree — der eigentliche Baum, als SceneObject für die Szene
// ---------------------------------------------------------------------------
class OctTree : public SceneObject   // erbt von SceneObject → wird vom SceneManager gezeichnet
{
public:
    OctTree();                        // Konstruktor setzt type = ST_OCT_TREE
    ~OctTree() override = default;    // Destruktor: unique_ptr räumt den Baum automatisch auf

    // Baut den Baum aus einer fertig geladenen (und skalierten) Punktwolke auf
    void build(const PointCloud& cloud);

    // Pflichtmethoden aus SceneObject:
    void affineMap(const QMatrix4x4& M) override;                       // no-op: Baum ist statisch
    void draw(const RenderCamera& camera,
              const QColor&       color     = COLOR_SCENE,
              float               lineWidth = 2.0f) const override;     // zeichnet die Partitionszellen

private:
    std::unique_ptr<OctNode> root;   // Wurzelknoten des Baums

    // Rekursive Aufbaufunktion — spiegelt die formale Quadtree-Definition (Folie 4/21-23)
    // node    : aktueller Knoten (bereits mit bboxMin/bboxMax belegt)
    // pts     : alle Punkte der Wolke (unveränderlich)
    // indices : Indizes der Punkte, die in diese Zelle fallen
    // depth   : aktuelle Baumtiefe
    void buildNode(OctNode*                      node,
                   const std::vector<QVector3D>& pts,
                   const std::vector<int>&        indices,
                   int                            depth);

    // Zeichnet rekursiv die Bounding Boxes der Knoten bis Tiefe OCT_VIS_LEVELS
    void drawNode(const OctNode*      node,
                  const RenderCamera& camera,
                  float               lineWidth) const;
};
