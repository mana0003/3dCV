//
// (c) Nico Brügel, 2021
// (c) Georg Umlauf, 2021+2022+2024+2026
//
#include "glwidget.h"

#if defined(__APPLE__)
// we're on macOS and according to their documentation Apple hates developers
#include <OpenGL/gl.h>
#include <OpenGL/glu.h>
#elif defined(WIN32) || defined(_WIN32) || defined(__WIN32) && !defined(__CYGWIN__)
// windows, even if it's case insensitive QT-Create might generate a warning
#include "./external/freeglut/include/GL/freeglut.h"
#else
// hopefully on linux
// If can't be found, ensure that the following is installed:
// libglu1-mesa-dev and/or mesa-common-dev
#include <GL/gl.h>
#include <GL/glu.h>
#endif

#include <QApplication>
#include <QMouseEvent>
#include <QFileDialog>
#include <QMessageBox>
#include <QAbstractButton>

#include <cassert>
#include <iostream>

#include "Axes.h"
#include "Plane.h"
#include "PointCloud.h"
#include "Cube.h"
#include "PerspectiveCamera.h"
#include "StereoCamera.h"
#include "KDTree.h"
#include "OctTree.h"
#include "PCA.h"

using namespace std;
using namespace Qt;

GLWidget::GLWidget(QWidget* parent) : QOpenGLWidget(parent), pointSize(5)
{
    // enable mouse-events, even if no mouse-button is pressed -> yields smoother mouse-move reactions
    setMouseTracking(true);

    // setup render camera and connect its signals
    renderer = new RenderCamera();
    renderer->reset();
    connect(renderer, &RenderCamera::changed, this, &GLWidget::onRendererChanged);

    // setup the scene
    sceneManager.push_back(new Axes(E0,QMatrix4x4()));    // the global world coordinate system
    //sceneManager.push_back(new Plane(E0+4*E3,-E3));       // some plane

    // TODO: Assignment 1, Part 1
    //       Add here your own new 3d scene objects, e.g. cubes, hexahedra, etc.,
    //       analog to line 50 above and the respective Axes-class
    //
    // 1. Ein normaler Einheitswürfel im Ursprung (als Referenz)
    Cube* cube = new Cube(E0, 1);
    //sceneManager.push_back(cube);                         // Assignment 1 — hidden for cleaner view

    // 2. Ein stark verzerrter Würfel (Scherung)
    Hexahedron* verzerrterWuerfel = new Hexahedron();

    // Wir bauen uns unsere eigene affine Transformationsmatrix
    QMatrix4x4 shearMatrix;
    shearMatrix.setToIdentity(); // Startet als Einheitsmatrix

    // Hier passiert die Verzerrung
    shearMatrix(0, 1) = 0.8f; // x-Achse abhängig von y verschieben (Scherung)
    shearMatrix(0, 2) = 0.3f; // x-Achse abhängig von z verschieben
    shearMatrix(1, 2) = 0.4f; // y-Achse abhängig von z verschieben

    // Verzerrte Würfel translatieren
    QMatrix4x4 translationMatrix;
    translationMatrix.translate(3.0f, 0.0f, -2.0f);

    // Matrizen multiplizieren: Zuerst wird verzerrt, dann verschoben
    QMatrix4x4 finaleTransformation = translationMatrix * shearMatrix;

    // Wende die Mathematik auf die 3D-Punkte des Würfels an
    verzerrterWuerfel->affineMap(finaleTransformation);
    // sceneManager.push_back(verzerrterWuerfel);   // Assignment 1 — hidden for cleaner view

    // 3. Noch ein langgezogener Quader (Skalierung)
    Hexahedron* quader = new Hexahedron(
        QVector4D(-2.0f, 0.0f, -4.0f, 1.0f), // Position
        1.0f, 3.0f, 1.0f                     // Breite, Höhe, Tiefe
        );
    // sceneManager.push_back(quader);              // Assignment 1 — hidden for cleaner view

    // TODO: Assignement 1, Part 2
    //       Add here your own new scene object that represents a perspective camera.
    //       Its draw-method should draw all relevant camera parameters, e.g. image plane, view axes, etc.
    //
    const QVector3D camPos  (-4.0f, 3.0f, 4.0f);
    const QVector3D lookAt  ( 1.0f, 0.5f, 0.0f);
    const QVector3D viewDir = (lookAt - camPos).normalized();
    const QVector3D upDir   ( 0.0f, 1.0f, 0.0f);

    PerspectiveCamera* pcam = new PerspectiveCamera(
        camPos, viewDir, upDir,
        3.0f,
        4.0f, 3.0f);

    // TODO: Assignement 1, Part 3
    //       Add to your perspective camera methods to project the other scene objects onto its image plane
    //       and to draw the projected objects. These methods have to be invoked in Scene.cpp/Scene::draw.
    //
   /* sceneManager.push_back(pcam); */               // Assignment 1 — hidden for cleaner view

    // TODO: Assignement 2, Part 1 - 3
    //       Add here your own new scene object that represents a stereo camera pair.
    //       - Part 1: Its draw-method should draw all relevant parameters of both cameras, e.g. image planes, view axes, etc.
    //       - Part 1: Its projection method should project the other scene objects onto their image planes
    //         and draw the projected objects.
    //       - Part 2: Its reconstruction method should reconstruct the 3d geometry of the other scene objects from their stereo projections.
    //       - Part 3: Its reconstruction method should reconstruct the 3d geometry of the other scene objects from misaligned stereo projections.
    //       - This has to be used in Scene.cpp/Scene::draw.
    //

    PerspectiveCamera cam1(camPos, viewDir, upDir,
                           3.0f,    // Brennweite
                           4.0f,    // Bildbreite
                           3.0f);   // Bildhöhe


    //  Assignment 2, Part 1: Stereo-Kamera (cam1 + cam2 automatisch abgeleitet)
     // baseline = 2.0f  →  cam2 ist 2 Einheiten rechts von cam1
     // errorDeg = 0.0f  →  kein Fehler (Part 2)

    // StereoCamera* stereo = new StereoCamera(cam1,
    //                                         4.0f,   // Baseline
    //                                         0.0f);  // kein Rotationsfehler
    // sceneManager.push_back(stereo);


    //  Assignment 2, Part 3: Stereo-Kamera MIT Rotationsfehler
    //  errorDeg = 1.0f  →  cam2 ist um 1° gedreht (Kalibrierungsfehler)
    // StereoCamera* stereoErr = new StereoCamera(cam1, 4.1f, - 1.0f);
    // sceneManager.push_back(stereoErr);
}
//
// destructor has nothing to do, since it's under Qt control
//
GLWidget::~GLWidget()
{
}

//
// initializes the canvas and OpenGL context
//
void GLWidget::initializeGL()
{
      // ensure GL flags
      glEnable(GL_POINT_SMOOTH);
      glEnable(GL_BLEND);
      glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
      glClearColor(0.4f,0.4f,0.4f,1);                       // screen background color
      glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
      glEnable(GL_DEPTH_TEST);
      glEnable(GL_VERTEX_PROGRAM_POINT_SIZE);               //required for gl_PointSize
}

//
// redraws the canvas
//
void GLWidget::paintGL()
{
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    renderer->setup();

    sceneManager.draw(*renderer,COLOR_SCENE);
}

//
// reacts on resize events
//
void GLWidget::resizeGL(int width, int height)
{
    QMatrix4x4 projectionMatrix;
    projectionMatrix.setToIdentity();
    projectionMatrix.perspective(70.0f, GLfloat(width) / GLfloat(height), 0.01f, 100.0f);
    renderer->setProjectionMatrix(projectionMatrix);
}

//
// reacts on mouse-wheel events
//
void GLWidget::wheelEvent(QWheelEvent* event)
{
    // read the wheel angle and move renderer in/out
    if (event->angleDelta().y() > 0) renderer->forward ();
    else                             renderer->backward();
}

//
// reacts on key-release events
//
void GLWidget::keyReleaseEvent(QKeyEvent * event)
{
    switch ( event->key() )
    {
        // release renderer's axis of rotation
      case Key_X: X_Pressed=false; break;
      case Key_Y: Y_Pressed=false; break;
        // for unhandled events, call keyReleaseEvent of parent class
      default: QWidget::keyReleaseEvent(event); break;
    }
    update();
}

//
// reacts on key-press events
//
void GLWidget::keyPressEvent(QKeyEvent * event)
{
    switch ( event->key() )
    {
        // trigger translation of renderer using keyboard
    case Key_4:
    case Key_Left:     renderer->left    (); break;
    case Key_6:
    case Key_Right:    renderer->right   (); break;
    case Key_9:
    case Key_PageUp:   renderer->forward (); break;
    case Key_3:
    case Key_PageDown: renderer->backward(); break;
    case Key_8:
    case Key_Up:       renderer->up      (); break;
    case Key_2:
    case Key_Down:     renderer->down    (); break;
        // reset renderer's position
    case Key_R:        renderer->reset   (); break;
        // clamp renderer's axis of rotation
    case Key_X:        X_Pressed=true;       break;
    case Key_Y:        Y_Pressed=true;       break;    // translate point cloud
    case Key_Z: {
        QMatrix4x4 A;
        A.translate(0.0f,0.0f,event->modifiers()&ShiftModifier?-0.1f:0.1f);
        for (auto s: sceneManager) if (s->getType()==SceneObjectType::ST_POINT_CLOUD) s->affineMap(A);
        break;
    }
        // Abgabe 5, Part 2: PCA-Alignment — press 'A' to align all clouds to the first one
    case Key_A: {
        if (pcaObjects.size() >= 2) {
            const PCA* reference = pcaObjects[0];
            for (size_t i = 1; i < pcaObjects.size(); ++i) {
                pcaObjects[i]->alignTo(*pointClouds[i], *reference);
                pcaObjects[i]->compute(*pointClouds[i]);   // recompute PCA after alignment
            }
            cout << "PCA alignment done (" << pcaObjects.size()-1 << " cloud(s) aligned)." << endl;
        } else {
            cout << "PCA alignment: need at least 2 point clouds loaded." << endl;
        }
        break;
    }
        // quit application
    case Key_Q:
    case Key_Escape: QApplication::instance()->quit(); break;
        // for unhandled events call keyPressEvent of parent class
    default: QWidget::keyPressEvent(event);  break;
    }
    update();
}

//
// reacts on mouse-move events
//
void GLWidget::mouseMoveEvent(QMouseEvent *event)
{
    QPoint d = event->pos()-prevMousePosition;
    prevMousePosition = event->pos();

    // if left-mouse-button is pressed, trigger rotation of renderer
    if (event->buttons() & Qt::LeftButton)
    {
        renderer->rotate(X_Pressed?0:d.y(), Y_Pressed?0:d.x(), 0);
    }
    // if right-mouse-button is pressed, trigger translation of renderer
    else if ( event->buttons() & Qt::RightButton)
    {
        if (d.x() < 0) renderer->right();
        if (d.x() > 0) renderer->left();
        if (d.y() < 0) renderer->down();
        if (d.y() > 0) renderer->up();
    }
}

//
// triggers re-draw, if renderer emits changed-signal
//
void GLWidget::onRendererChanged()
{
    update();
}

//
// updates the point size in each point cloud in the scene management
//
void GLWidget::setPointSize(int size)
{
    assert(size > 0);
    pointSize = size;
    for (auto s: sceneManager) if (s->getType()==SceneObjectType::ST_POINT_CLOUD) reinterpret_cast<PointCloud*>(s)->setPointSize(unsigned(pointSize));
    update();
}

//
// 1. reacts on push button click
// 2. opens file dialog
// 3. loads ply-file data to new point cloud
// 4. attaches new point cloud to scene management
//
void GLWidget::openFileDialog()
{
    const QString filePath   = QFileDialog::getOpenFileName(this, tr("Open PLY file"), "../data", tr("PLY Files (*.ply)"));
    PointCloud*   pointCloud = new PointCloud;

    if (!filePath.isEmpty() && pointCloud)
    {
         cout << filePath.toStdString() << endl;
         pointCloud->loadPLY(filePath);
         pointCloud->setPointSize(unsigned(pointSize));
         sceneManager.push_back(pointCloud);

         // Abgabe 5, Part 1: PCA aus der geladenen Punktwolke berechnen und visualisieren
         PCA* pca = new PCA;
         pca->compute(*pointCloud);
         sceneManager.push_back(pca);
         pcaObjects.push_back(pca);
         pointClouds.push_back(pointCloud);

         // Abgabe 3, Part 2: KD-Tree aus der geladenen Punktwolke aufbauen
         KDTree* kdTree = new KDTree;          // neues KDTree-Objekt auf dem Heap anlegen
         kdTree->build(*pointCloud);           // Baum rekursiv aufbauen (Median-Split, 3 Achsen)
         sceneManager.push_back(kdTree);       // in Szene eintragen → wird ab jetzt gezeichnet
         kdTrees.push_back(kdTree);            // Zeiger merken → Radio-Button kann setVisible() aufrufen

         // Abgabe 3, Part 3: Oct-Tree aus der geladenen Punktwolke aufbauen
         OctTree* octTree = new OctTree;       // neues OctTree-Objekt auf dem Heap anlegen
         octTree->build(*pointCloud);          // Baum rekursiv aufbauen (Mittelpunkt-Split, 8 Oktanten)
         sceneManager.push_back(octTree);      // in Szene eintragen → wird ab jetzt gezeichnet
         octTrees.push_back(octTree);          // Zeiger merken → Radio-Button kann setVisible() aufrufen

         update();
         return;
     }
     delete pointCloud;
}

//
// controls radio button clicks
//
void GLWidget::radioButtonClicked()
{
    if (!sender()) return;   // Sicherheitscheck: kein Sender-Objekt → nichts tun

    // sender() gibt ein QObject zurück — wir casten es zu QAbstractButton,
    // um isChecked() lesen zu können (radio buttons sind QAbstractButton-Unterklassen)
    QAbstractButton* btn  = qobject_cast<QAbstractButton*>(sender());
    if (!btn) return;   // Cast fehlgeschlagen → sicherheitshalber abbrechen

    const QString name    = btn->objectName();   // Name des geklickten Buttons ("radioButton_1" oder "radioButton_2")
    const bool    checked = btn->isChecked();    // true = Button ist jetzt aktiviert, false = deaktiviert

    if (name == "radioButton_1") {
        // radioButton_1 steuert den KD-Tree:
        // alle gespeicherten KD-Bäume sichtbar oder unsichtbar schalten
        for (auto* t : kdTrees)  t->setVisible(checked);
    }
    if (name == "radioButton_2") {
        // radioButton_2 steuert den Oct-Tree:
        // alle gespeicherten Oct-Bäume sichtbar oder unsichtbar schalten
        for (auto* t : octTrees) t->setVisible(checked);
    }
    update();   // Szene neu zeichnen, damit die Änderung sofort sichtbar wird
}

//
// controls check box clicks
//
void GLWidget::checkBoxClicked()
{
    QMessageBox::warning(this, "Feature" ,"ups hier fehlt noch was");
}

//
// controls spin box changes
//
void GLWidget::spinBoxValueChanged(int)
{
    QMessageBox::warning(this, "Feature" ,"ups hier fehlt noch was");
}

