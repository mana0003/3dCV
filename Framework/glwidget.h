//
// Widget für Interaktion und Kontrolle
//
// (c) Nico Brügel, 2021
// (c) Georg Umlauf, 2021+2022+2024
//
#pragma once

#include <QOpenGLWidget>
#include <vector>

#include "RenderCamera.h"
#include "SceneManager.h"
#include "KDTree.h"    // Abgabe 3: KDTree-Klasse, Zeiger werden als Member gespeichert
#include "OctTree.h"   // Abgabe 3: OctTree-Klasse, Zeiger werden als Member gespeichert
#include "PCA.h"       // Abgabe 5: PCA-Klasse

class GLWidget : public QOpenGLWidget
{
    Q_OBJECT
private:
    // scene and scene control
    int           pointSize;
    SceneManager  sceneManager;

public:
    GLWidget(QWidget* parent = nullptr);
    ~GLWidget() Q_DECL_OVERRIDE;

public slots:
    // button + slider controls
    void openFileDialog     ();    // opens and loads a PLY file to a point cloud
    void radioButtonClicked ();    // handles radio buttons
    void checkBoxClicked    ();    // handle check boxes
    void spinBoxValueChanged(int); // handles spin  boxes changes
    void setPointSize       (int);

protected:
    // painting the canvas
    void paintGL     (                     ) Q_DECL_OVERRIDE;
    void initializeGL(                     ) Q_DECL_OVERRIDE;
    void resizeGL    (int width, int height) Q_DECL_OVERRIDE;

protected:
    // mouse + wheel + key navigation
    void keyPressEvent  (QKeyEvent   *event) Q_DECL_OVERRIDE;   // handles key-press   events
    void keyReleaseEvent(QKeyEvent   *event) Q_DECL_OVERRIDE;   // handles key-release events
    void wheelEvent     (QWheelEvent *event) Q_DECL_OVERRIDE;   // handles wheel       events
    void mouseMoveEvent (QMouseEvent *event) Q_DECL_OVERRIDE;   // handles mouse-move  events

private slots:
    // handle changes of the renderer
    void onRendererChanged();

private:
    // interaction control
    bool   X_Pressed = false;
    bool   Y_Pressed = false;
    QPoint prevMousePosition;

    // rendering control
    RenderCamera* renderer=nullptr;

    // Abgabe 3: Zeiger auf alle erzeugten KD- und Oct-Bäume (je einer pro geladener Punktwolke)
    // Werden gebraucht, um setVisible() beim Klick auf die Radio-Buttons aufzurufen
    std::vector<KDTree*>   kdTrees;    // alle KD-Bäume in der Szene
    std::vector<OctTree*>  octTrees;   // alle Oct-Bäume in der Szene

    // Abgabe 5: Zeiger auf alle PCA-Objekte und zugehörige PointClouds
    std::vector<PCA*>         pcaObjects;   // je eine PCA pro geladener Punktwolke
    std::vector<PointCloud*>  pointClouds;  // Zeiger auf die geladenen Punktwolken
};


