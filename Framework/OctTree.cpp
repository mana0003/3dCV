//
// Oct-Tree — Abgabe 3, Part 3
//
// Implementierung nach der formalen Quadtree/Octree-Definition des Professors
// (Vorlesung 04, Folien 4/18-23), auf 3D erweitert:
//
//   OctTree(Würfel s, Punktmenge P):
//     wenn card(P) < 2:              ← Abbruch: "weniger als 2 Punkte" (Folie 23)
//       Blatt speichern (P und s)
//     sonst:
//       Teile s am Mittelpunkt in 8 gleiche Teilwürfel (Oktanten)
//       Weise jeden Punkt p dem richtigen Oktanten zu
//       Erstelle Kindknoten nur für nicht-leere Oktanten
//       Rekursion für jedes Kind
//
// Oktanten-Index-Kodierung (Bit 0=X, Bit 1=Y, Bit 2=Z):
//   0: (xmin,ymin,zmin)-(xmid,ymid,zmid)   1: (xmid,ymin,zmin)-(xmax,ymid,zmid)
//   2: (xmin,ymid,zmin)-(xmid,ymax,zmid)   3: (xmid,ymid,zmin)-(xmax,ymax,zmid)
//   4: (xmin,ymin,zmid)-(xmid,ymid,zmax)   5: (xmid,ymin,zmid)-(xmax,ymid,zmax)
//   6: (xmin,ymid,zmid)-(xmid,ymax,zmax)   7: (xmid,ymid,zmid)-(xmax,ymax,zmax)
//
#include "OctTree.h"
#include "Hexahedron.h"   // wird in drawNode gebraucht, um die Bounding Box zu zeichnen
#include <limits>         // std::numeric_limits<float>::max() für AABB-Initialisierung
#include <numeric>        // std::iota — füllt ein Array mit aufsteigenden Zahlen (0,1,2,...)


// Hilfsfunktionen: Farbe und Linienbreite je Baumebene


// Gibt die Wireframe-Farbe für die jeweilige Tiefe zurück
static QColor octLevelColor(int depth)
{
    switch (depth) {
        case 0:  return QColor(255, 165,   0);   // Ebene 0 (Wurzel) → Orange
        case 1:  return QColor(255, 255,   0);   // Ebene 1           → Gelb
        case 2:  return QColor(  0, 255, 220);   // Ebene 2           → Cyan
        default: return QColor(200, 200, 200);   // tiefer (nicht gezeichnet) → Grau
    }
}

// Gibt die Linienbreite für die jeweilige Tiefe zurück — tiefere Ebenen dünner
static float octLevelWidth(int depth)
{
    return 3.0f - float(depth) * 0.8f;   // Tiefe 0→3.0, Tiefe 1→2.2, Tiefe 2→1.4
}


// Konstruktor


OctTree::OctTree()
{
    // Setzt den Typ auf ST_OCT_TREE, damit SceneManager::draw() dieses Objekt
    // im switch-case korrekt behandelt und draw() aufruft
    type = SceneObjectType::ST_OCT_TREE;
}


// build() — öffentliche Methode zum Aufbau des Baums aus einer Punktwolke


void OctTree::build(const PointCloud& cloud)
{
    if (cloud.isEmpty()) return;   // Sicherheitscheck: keine Punkte → nichts zu tun

    // ------------------------------------------------------------------
    // Schritt 1: Punktwolke in ein einfaches std::vector<QVector3D> kopieren
    // ------------------------------------------------------------------
    const int n = cloud.size();             // Anzahl der Punkte
    std::vector<QVector3D> pts(n);          // Array mit n 3D-Punkten
    for (int i = 0; i < n; ++i)
        pts[i] = QVector3D(cloud[i].x(),    // X-Koordinate des i-ten Punktes
                           cloud[i].y(),    // Y-Koordinate
                           cloud[i].z());   // Z-Koordinate

    // ------------------------------------------------------------------
    // Schritt 2: Eng anliegende AABB berechnen (aus tatsächlich skalierten Daten)
    // ------------------------------------------------------------------
    float inf = std::numeric_limits<float>::max();   // größtmöglicher float-Wert
    QVector3D bmin( inf,  inf,  inf);                // Minimum: mit +∞ initialisieren
    QVector3D bmax(-inf, -inf, -inf);                // Maximum: mit −∞ initialisieren
    for (const auto& p : pts)                        // alle Punkte durchgehen
        for (int a = 0; a < 3; ++a) {               // alle drei Achsen prüfen
            if (p[a] < bmin[a]) bmin[a] = p[a];     // neues Minimum gefunden
            if (p[a] > bmax[a]) bmax[a] = p[a];     // neues Maximum gefunden
        }

    // ------------------------------------------------------------------
    // Schritt 3: Index-Array mit allen Punkten anlegen (0, 1, 2, ..., n-1)
    // ------------------------------------------------------------------
    std::vector<int> all(n);                          // Array mit n Einträgen
    std::iota(all.begin(), all.end(), 0);             // füllen: 0, 1, 2, ..., n-1

    // ------------------------------------------------------------------
    // Schritt 4: Wurzelknoten anlegen und rekursiven Aufbau starten
    // ------------------------------------------------------------------
    root = std::make_unique<OctNode>();   // Wurzelknoten auf dem Heap anlegen
    root->depth   = 0;                   // Wurzel hat Tiefe 0
    root->bboxMin = bmin;                // Bounding Box = gesamte Punktwolke
    root->bboxMax = bmax;

    buildNode(root.get(), pts, all, 0);  // rekursiv den Baum aufbauen
}


// buildNode() — rekursiver Kern
// Entspricht der formalen Quadtree-Definition des Professors (Folien 4/21-23),
// auf 8 Oktanten in 3D erweitert
//
// node    : aktueller Knoten (bboxMin/bboxMax bereits gesetzt)
// pts     : alle Punkte (unveränderlich)
// indices : Indizes der Punkte, die in diese Zelle fallen
// depth   : aktuelle Tiefe im Baum


void OctTree::buildNode(OctNode*                      node,
                        const std::vector<QVector3D>& pts,
                        const std::vector<int>&        indices,
                        int                            depth)
{
    // Abbruchbedingung (Folie 4/23: "Stop, when the point sets contain less than two points")
    // Außerdem: wenn wir tief genug für die Visualisierung sind, nicht weiter splitten
    if (indices.size() < 2 || depth >= OCT_VIS_LEVELS + 2) return;

    // Mittelpunkt der Bounding Box berechnen (Folie 4/21: "mid = (min+max)/2")
    // An diesem Punkt wird in alle drei Richtungen gleichzeitig geteilt
    QVector3D mid = (node->bboxMin + node->bboxMax) * 0.5f;

    // Jeden Punkt einem der 8 Oktanten zuweisen (NE/NW/SW/SE, hier auf 3D erweitert)
    // Der Oktanten-Index wird als 3-Bit-Zahl kodiert:
    //   Bit 0 (Wert 1): p.x >= mid.x → rechte Hälfte
    //   Bit 1 (Wert 2): p.y >= mid.y → obere Hälfte
    //   Bit 2 (Wert 4): p.z >= mid.z → hintere Hälfte
    std::vector<int> childIdx[8];                         // 8 leere Listen, eine pro Oktant
    for (int idx : indices) {                             // alle Punkte dieser Zelle durchgehen
        const QVector3D& p = pts[static_cast<size_t>(idx)];   // Punkt aus dem Array holen
        int ci = (p.x() >= mid.x() ? 1 : 0)              // Bit 0: X-Hälfte bestimmen
               | (p.y() >= mid.y() ? 2 : 0)              // Bit 1: Y-Hälfte bestimmen
               | (p.z() >= mid.z() ? 4 : 0);             // Bit 2: Z-Hälfte bestimmen
        childIdx[ci].push_back(idx);                      // Punkt in den richtigen Oktanten
    }

    // Kindknoten nur für nicht-leere Oktanten erstellen
    for (int c = 0; c < 8; ++c) {                        // alle 8 möglichen Oktanten
        if (childIdx[c].empty()) continue;               // leerer Oktant → kein Kindknoten

        // Bounding Box des Kindknotens aus dem Oktanten-Index berechnen:
        // Startpunkt: gesamte Elternzelle (wird dann pro Achse angepasst)
        QVector3D cmin = node->bboxMin;   // Minimum: zunächst = Minimum des Elternknotens
        QVector3D cmax = mid;             // Maximum: zunächst = Mittelpunkt des Elternknotens

        // Bit 0 gesetzt → Punkt liegt in der rechten X-Hälfte → X-Bereich anpassen
        if (c & 1) { cmin[0] = mid.x(); cmax[0] = node->bboxMax.x(); }
        // Bit 1 gesetzt → Punkt liegt in der oberen Y-Hälfte → Y-Bereich anpassen
        if (c & 2) { cmin[1] = mid.y(); cmax[1] = node->bboxMax.y(); }
        // Bit 2 gesetzt → Punkt liegt in der hinteren Z-Hälfte → Z-Bereich anpassen
        if (c & 4) { cmin[2] = mid.z(); cmax[2] = node->bboxMax.z(); }

        // Neuen Kindknoten anlegen und Daten setzen
        node->children[c] = std::make_unique<OctNode>();     // Kindknoten auf Heap anlegen
        node->children[c]->depth   = depth + 1;              // Tiefe = Elterntiefe + 1
        node->children[c]->bboxMin = cmin;                   // berechnete Bounding Box setzen
        node->children[c]->bboxMax = cmax;

        // Rekursiv weiterbauen mit den Punkten dieses Oktanten
        buildNode(node->children[c].get(), pts, childIdx[c], depth + 1);
    }
}


// drawNode() — zeichnet rekursiv die Bounding Boxes der ersten OCT_VIS_LEVELS Ebenen
//
// Jede Bounding Box entspricht einer Zelle der Oct-Partition
// (analogon zu Folie 4/19: "Quadtree partition"-Diagramm), als Hexahedron-Wireframe


void OctTree::drawNode(const OctNode*      node,
                       const RenderCamera& camera,
                       float               /*lineWidth*/) const
{
    if (!node) return;                            // Sicherheitscheck: Nullzeiger
    if (node->depth >= OCT_VIS_LEVELS) return;   // nur erste 3 Ebenen zeichnen (0, 1, 2)

    // Farbe und Breite abhängig von der Tiefe bestimmen
    QColor color = octLevelColor(node->depth);
    float  width = octLevelWidth(node->depth);

    // Bounding Box als Wireframe-Hexahedron zeichnen
    const QVector3D& lo = node->bboxMin;   // minimale Ecke der Zelle
    const QVector3D& hi = node->bboxMax;   // maximale Ecke der Zelle

    // Hexahedron-Konstruktor: Ursprung (min-Ecke) + dx, dy, dz (Kantenlängen)
    Hexahedron box(QVector4D(lo.x(), lo.y(), lo.z(), 1.0f),  // homogene Ursprungskoordinate
                   hi.x() - lo.x(),   // Breite in X
                   hi.y() - lo.y(),   // Höhe in Y
                   hi.z() - lo.z());  // Tiefe in Z
    box.draw(camera, color, width);   // Wireframe mit Farbe und Breite rendern

    // Alle 8 Kinder rekursiv zeichnen (nullptr-Kinder werden oben abgefangen)
    for (int c = 0; c < 8; ++c)
        drawNode(node->children[c].get(), camera, width);
}


// draw() — Entry-Point, wird vom SceneManager aufgerufen


void OctTree::draw(const RenderCamera& camera, const QColor& /*color*/, float lineWidth) const
{
    drawNode(root.get(), camera, lineWidth);   // Zeichnung ab der Wurzel starten
}


// affineMap() — intentional no-op (Baum ist statisch)

void OctTree::affineMap(const QMatrix4x4& /*M*/)
{}
