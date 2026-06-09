//
// KD-Tree (3D-tree) — Abgabe 3, Part 2
//
// Implementierung nach dem Algorithmus des Professors:
//   ConstructBalanced2DTree (Vorlesung 04, Folien 4/41-43), auf 3D erweitert (Folie 4/49)
//
#pragma once

#include "SceneObject.h"   // Basisklasse für alle Szenenobjekte (draw, affineMap, type, visible)
#include "PointCloud.h"    // Punktwolken-Klasse, aus der der Baum gebaut wird
#include <vector>          // std::vector für die sortierten Index-Arrays
#include <memory>          // std::unique_ptr für die Kindknoten (automatisches Speichermanagement)

// Anzahl der Ebenen, die visualisiert werden (0, 1, 2 → erste 3 Ebenen des Baums)
static constexpr int KD_VIS_LEVELS = 3;

// ---------------------------------------------------------------------------
// KDNode — ein einzelner Knoten des KD-Baums
// ---------------------------------------------------------------------------
struct KDNode {
    int   depth      = 0;       // Tiefe im Baum (Wurzel = 0)
    int   axis       = 0;       // Schnittachse: 0=X, 1=Y, 2=Z  (wechselt pro Ebene)
    float splitValue = 0.0f;    // Koordinatenwert des Medianpunktes auf der Schnittachse

    QVector3D bboxMin;          // untere linke vordere Ecke der Bounding Box dieser Zelle
    QVector3D bboxMax;          // obere rechte hintere Ecke der Bounding Box dieser Zelle

    // Zeiger auf linkes/rechtes Kind — unique_ptr gibt Speicher automatisch frei
    std::unique_ptr<KDNode> left;   // Punkte mit Koordinate < splitValue
    std::unique_ptr<KDNode> right;  // Punkte mit Koordinate >= splitValue
};

// ---------------------------------------------------------------------------
// KDTree — der eigentliche Baum, als SceneObject für die Szene
// ---------------------------------------------------------------------------
class KDTree : public SceneObject   // erbt von SceneObject → wird vom SceneManager gezeichnet
{
public:
    KDTree();                        // Konstruktor setzt type = ST_KD_TREE
    ~KDTree() override = default;    // Destruktor: unique_ptr räumt den Baum automatisch auf

    // Baut den Baum aus einer fertig geladenen (und skalierten) Punktwolke auf
    void build(const PointCloud& cloud);

    // Pflichtmethoden aus SceneObject (müssen implementiert werden):
    void affineMap(const QMatrix4x4& M) override;                          // no-op: Baum ist statisch
    void draw(const RenderCamera& camera,
              const QColor&       color     = COLOR_SCENE,
              float               lineWidth = 2.0f) const override;        // zeichnet die Partitionszellen

private:
    std::unique_ptr<KDNode> root;   // Wurzelknoten des Baums

    // Drei global vorsortierte Index-Arrays — analogon zu den Sequenzen X, Y des Professors
    // (Folie 4/41), hier auf 3D erweitert: sortedByAxis[0]=X, [1]=Y, [2]=Z
    // Jedes Array enthält die Indizes aller Punkte, sortiert nach der jeweiligen Koordinate
    std::vector<int> sortedByAxis[3];

    // Rekursive Aufbaufunktion — spiegelt ConstructBalanced2DTree (Folie 4/43)
    // pts      : alle Punkte der Wolke (unveränderlich)
    // lo, hi   : aktueller Indexbereich in sortedByAxis[axis] (inklusiv)
    // bmin/bmax: Bounding Box der aktuellen Partition-Zelle
    // depth    : aktuelle Baumtiefe
    std::unique_ptr<KDNode> buildNode(const std::vector<QVector3D>& pts,
                                      int lo, int hi,
                                      QVector3D bmin, QVector3D bmax,
                                      int depth);

    // Zeichnet rekursiv die Bounding Boxes der Knoten bis Tiefe KD_VIS_LEVELS
    void drawNode(const KDNode*       node,
                  const RenderCamera& camera,
                  float               lineWidth) const;
};
