//
// (c) Georg Umlauf, 2021
//
#include "mainwindow.h"
#include <QFileDialog>
#include <QKeyEvent>
#include <iostream>

MainWindow::MainWindow(QWidget *parent)
	: QMainWindow(parent), ui(new Ui::MainWindowClass)
{
    ui->setupUi(this);
	ui->glwidget->setFocusPolicy(Qt::StrongFocus);
    ui->glwidget->setFocus();

    connect(ui->pushButton,       &QPushButton ::clicked,      ui->glwidget, &GLWidget  ::openFileDialog);
    connect(ui->radioButton_1,    &QRadioButton::clicked,      ui->glwidget, &GLWidget  ::radioButtonClicked);
    connect(ui->radioButton_2,    &QRadioButton::clicked,      ui->glwidget, &GLWidget  ::radioButtonClicked);
    connect(ui->horizontalSlider, &QSlider     ::valueChanged, this,         &MainWindow::updatePointSize);

    // Abgabe 3: Radio-Buttons als unabhängige Toggles konfigurieren
    // Standardmäßig sind Radio-Buttons in Qt "auto-exclusive": nur einer kann
    // gleichzeitig aktiviert sein. Wir wollen aber beide unabhängig steuern,
    // damit KD-Tree und Oct-Tree einzeln ein-/ausgeblendet werden können.
    ui->radioButton_1->setAutoExclusive(false);   // KD-Tree-Button: nicht mehr an radioButton_2 gekoppelt
    ui->radioButton_2->setAutoExclusive(false);   // Oct-Tree-Button: nicht mehr an radioButton_1 gekoppelt

    // Beide Buttons beim Start aktiviert → beide Bäume sind zunächst sichtbar
    ui->radioButton_1->setChecked(true);   // KD-Tree startet sichtbar
    ui->radioButton_2->setChecked(true);   // Oct-Tree startet sichtbar

    // Beschriftungen anpassen, damit klar ist, was jeder Button steuert
    ui->radioButton_1->setText("Show KD-tree");    // Button 1 = KD-Tree ein/aus
    ui->radioButton_2->setText("Show Oct-tree");   // Button 2 = Oct-Tree ein/aus

    updatePointSize(3);
}

MainWindow::~MainWindow()
{
	delete ui;
}

void MainWindow::updatePointSize(int value)
{
    std::cout << "new pointsize: " << value << std::endl;
    ui->glwidget->setPointSize(value);
}
