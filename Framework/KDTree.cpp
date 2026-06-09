#include "KDTree.h"
#include "Hexahedron.h"   // wird in drawNode gebraucht, um die Bounding Box zu zeichnen
#include <algorithm>      // std::sort, std::stable_partition, std::nth_element
#include <limits>         // std::numeric_limits<float>::max() für AABB-Initialisierung
#include <numeric>        // std::iota — füllt ein Array mit aufsteigenden Zahlen (0,1,2,...)


// Hilfsfunktionen: Farbe und Linienbreite je Baumebene


// Gibt die Wireframe-Farbe für die jeweilige Tiefe zurück
static QColor levelColor(int depth)
{
    switch (depth) {
        case 0:  return QColor(255,   0,   0);   // Ebene 0 (Wurzel) → Rot
        case 1:  return QColor(  0, 220,   0);   // Ebene 1           → Grün
        case 2:  return QColor(  0, 100, 255);   // Ebene 2           → Blau
        default: return QColor(255, 255, 255);   // tiefer (nicht gezeichnet) → Weiß
    }
}

// Gibt die Linienbreite für die jeweilige Tiefe zurück — tiefere Ebenen dünner
static float levelWidth(int depth)
{
    return 3.0f - float(depth) * 0.8f;   // Tiefe 0→3.0, Tiefe 1→2.2, Tiefe 2→1.4
}


// Konstruktor


KDTree::KDTree()
{
    // Setzt den Typ auf ST_KD_TREE, damit SceneManager::draw() dieses Objekt
    // im switch-case korrekt behandelt und draw() aufruft
    type = SceneObjectType::ST_KD_TREE;
}


// build() — öffentliche Methode zum Aufbau des Baums aus einer Punktwolke


void KDTree::build(const PointCloud& cloud)
{
    if (cloud.isEmpty()) return;   // Sicherheitscheck: keine Punkte → nichts zu tun

    // Schritt 1: Punktwolke in ein einfaches std::vector<QVector3D> kopieren
    // Die PointCloud speichert QVector4D (homogene Koordinaten),
    // wir brauchen nur XYZ für den Baum
    const int n = cloud.size();                  // Anzahl der Punkte
    std::vector<QVector3D> pts(n);               // Array mit n 3D-Punkten
    for (int i = 0; i < n; ++i)
        pts[i] = QVector3D(cloud[i].x(),         // X-Koordinate des i-ten Punktes
                           cloud[i].y(),         // Y-Koordinate
                           cloud[i].z());        // Z-Koordinate

    // Schritt 2: Drei global vorsortierte Index-Arrays anlegen
    // Analogon zu den Sequenzen X und Y
    // hier auf 3 Dimensionen erweitert
    //
    // sortedByAxis[a][i] = Index des i-ten Punktes, sortiert nach Achse a

    sortedByAxis[0].resize(n);                                   // Array für X-Sortierung
    std::iota(sortedByAxis[0].begin(), sortedByAxis[0].end(), 0); // füllen: 0,1,2,...,n-1

    sortedByAxis[1].resize(n);                                   // Array für Y-Sortierung
    std::iota(sortedByAxis[1].begin(), sortedByAxis[1].end(), 0); // füllen: 0,1,2,...,n-1

    sortedByAxis[2].resize(n);                                   // Array für Z-Sortierung
    std::iota(sortedByAxis[2].begin(), sortedByAxis[2].end(), 0); // füllen: 0,1,2,...,n-1

    // Jedes Array nach der jeweiligen Koordinate sortieren
    for (int a = 0; a < 3; ++a)
        std::sort(sortedByAxis[a].begin(), sortedByAxis[a].end(),
                  [&](int i, int j){ return pts[i][a] < pts[j][a]; }); // Vergleich nach Achse a

    // Schritt 3: Eng anliegende AABB (Axis-Aligned Bounding Box) berechnen
    // aus den tatsächlich skalierten Punktkoordinaten
    float inf = std::numeric_limits<float>::max();   // größtmöglicher float-Wert
    QVector3D bmin( inf,  inf,  inf);                // Minimum: mit +∞ initialisieren
    QVector3D bmax(-inf, -inf, -inf);                // Maximum: mit −∞ initialisieren
    for (const auto& p : pts)                        // alle Punkte durchgehen
        for (int a = 0; a < 3; ++a) {               // alle drei Achsen prüfen
            if (p[a] < bmin[a]) bmin[a] = p[a];     // neues Minimum gefunden
            if (p[a] > bmax[a]) bmax[a] = p[a];     // neues Maximum gefunden
        }

    // ------------------------------------------------------------------
    // Schritt 4: Rekursiven Aufbau starten
    // Indexbereich: [0, n-1], Bounding Box der gesamten Wolke, Tiefe 0
    // ------------------------------------------------------------------
    root = buildNode(pts, 0, n - 1, bmin, bmax, 0);
}


// buildNode() — rekursiver Kern, spiegelt ConstructBalanced2DTree (Folie 4/43)
//
// pts      : alle Punkte (unveränderlich, nur Lesezugriff)
// lo, hi   : aktueller Indexbereich in sortedByAxis[axis] (inklusiv)
// bmin/bmax: Bounding Box der aktuellen Zelle (wird von oben nach unten weitergegeben)
// depth    : aktuelle Tiefe im Baum


std::unique_ptr<KDNode> KDTree::buildNode(const std::vector<QVector3D>& pts,
                                           int lo, int hi,
                                           QVector3D bmin, QVector3D bmax,
                                           int depth)
{
    // Neuen Knoten anlegen und Grunddaten setzen
    auto node     = std::make_unique<KDNode>();  // neuer Knoten auf dem Heap
    node->depth   = depth;                       // aktuelle Tiefe speichern
    node->bboxMin = bmin;                        // Bounding Box dieser Zelle speichern
    node->bboxMax = bmax;

    // Abbruchbedingung (Folie 4/43, Zeile 1: "if l <= r" → hier negiert):
    // lo > hi → leerer Bereich (keine Punkte mehr)
    // depth >= KD_VIS_LEVELS + 2 → weit genug für Visualisierung, kein weiteres Splitting nötig
    if (lo > hi || depth >= KD_VIS_LEVELS + 2)
        return node;   // Blattknoten: keine Kinder

    // Schnittachse bestimmt durch Modulo der Tiefe (Folie 4/49: "cycle through k dimensions")
    // Tiefe 0→X(0), Tiefe 1→Y(1), Tiefe 2→Z(2), Tiefe 3→X(0), ...
    int axis   = depth % 3;
    node->axis = axis;   // in Knoten speichern

    // Medianindex berechnen
    int m = (lo + hi) / 2;

    // Splitwert = Koordinatenwert des Medianpunkts auf der aktuellen Achse
    // sortedByAxis[axis][m] → Index des Medianpunkts in pts
    // pts[...][axis]        → seine Koordinate auf der Schnittachse
    node->splitValue = pts[ sortedByAxis[axis][m] ][axis];

    // PartitionField
    // Die beiden *anderen* sortierten Arrays (nicht die aktuelle Achse) werden
    // im Bereich [lo..hi] stabil partitioniert:
    // → Punkte mit Koordinate < splitValue kommen in [lo..m-1]
    // → Punkte mit Koordinate >= splitValue kommen in [m..hi]
    // Die relative Reihenfolge innerhalb jeder Hälfte bleibt erhalten (stable_partition)
    for (int a = 0; a < 3; ++a) {
        if (a == axis) continue;   // eigene Achse überspringen, ist bereits sortiert
        std::stable_partition(
            sortedByAxis[a].begin() + lo,        // Anfang des Teilbereichs
            sortedByAxis[a].begin() + hi + 1,    // Ende des Teilbereichs (exklusiv)
            [&](int idx){                         // Bedingung: Punkt gehört zur linken Hälfte?
                return pts[idx][axis] < node->splitValue;
            });
    }

    // Bounding Boxes der Kinder berechnen:
    // Linkes Kind: wie Elternknoten, aber Maximum der Schnittachse = splitValue
    QVector3D lmax = bmax;  lmax[axis] = node->splitValue;
    // Rechtes Kind: wie Elternknoten, aber Minimum der Schnittachse = splitValue
    QVector3D rmin = bmin;  rmin[axis] = node->splitValue;

    // Rekursion für linkes und rechtes Kind (Folie 4/43, Zeilen 10-11)
    // Linkes Kind:  Punkte im Bereich [lo, m-1]  (kleiner als Median)
    node->left  = buildNode(pts, lo,    m - 1, bmin, lmax, depth + 1);
    // Rechtes Kind: Punkte im Bereich [m+1, hi]  (größer als Median)
    node->right = buildNode(pts, m + 1, hi,    rmin, bmax, depth + 1);

    return node;   // fertigen Knoten mit beiden Kindern zurückgeben
}


// drawNode() — zeichnet rekursiv die Bounding Boxes der ersten KD_VIS_LEVELS Ebenen
//
// Jede Bounding Box entspricht einer Zelle der kd-Partition
// (Folie 4/47: "kd-partition"-Diagramm), hier als Hexahedron-Wireframe


void KDTree::drawNode(const KDNode*       node,
                      const RenderCamera& camera,
                      float               /*lineWidth*/) const
{
    if (!node) return;                           // Sicherheitscheck: Nullzeiger
    if (node->depth >= KD_VIS_LEVELS) return;   // nur erste 3 Ebenen zeichnen (0, 1, 2)

    // Farbe und Breite abhängig von der Tiefe bestimmen
    QColor color = levelColor(node->depth);
    float  width = levelWidth(node->depth);

    // Bounding Box als Wireframe-Hexahedron zeichnen:
    const QVector3D& lo = node->bboxMin;   // minimale Ecke der Zelle
    const QVector3D& hi = node->bboxMax;   // maximale Ecke der Zelle

    // Hexahedron-Konstruktor erwartet: Ursprung (min-Ecke) + dx, dy, dz (Kantenlängen)
    Hexahedron box(QVector4D(lo.x(), lo.y(), lo.z(), 1.0f),  // homogene Ursprungskoordinate
                   hi.x() - lo.x(),   // Breite in X
                   hi.y() - lo.y(),   // Höhe in Y
                   hi.z() - lo.z());  // Tiefe in Z
    box.draw(camera, color, width);   // Wireframe mit entsprechender Farbe und Breite rendern

    // Rekursiv linkes und rechtes Kind zeichnen
    drawNode(node->left.get(),  camera, width);
    drawNode(node->right.get(), camera, width);
}


// draw() — Entry-Point, wird vom SceneManager aufgerufen


void KDTree::draw(const RenderCamera& camera, const QColor& /*color*/, float lineWidth) const
{
    drawNode(root.get(), camera, lineWidth);   // Zeichnung ab der Wurzel starten
}


// affineMap() — intentional no-op
// Der Baum wird einmalig aus der (bereits skalierten) Punktwolke gebaut.
// Key_Z im glwidget bewegt nur ST_POINT_CLOUD-Objekte, nicht den Baum.

void KDTree::affineMap(const QMatrix4x4& /*M*/)
{}
