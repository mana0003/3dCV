# 3D Computer Vision Framework

![Point cloud rendering](Framework/banner_2_pointcloud.png)

A C++/Qt/OpenGL framework built in the **3D Computer Vision** course at HTWG Konstanz.
All core algorithms are implemented from scratch on top of Eigen.

## Features
- **Perspective camera model** – projection of 3D scenes into the image plane
- **Stereo camera & 3D reconstruction** – triangulation of points from two views, including an analysis of how calibration errors distort the reconstruction
- **Point cloud processing** – loading PLY files, spatial search with a **KD-tree** and an **octree**
- **PCA** – principal component analysis of point clouds (e.g. for orientation and fitted planes)
- **Interactive viewer** – Qt GUI with OpenGL rendering and a movable render camera

## Tech stack
C++20 · Qt (Widgets, OpenGL) · Eigen 3.4 · freeglut · qmake

## Build
1. Install Qt (with Qt Creator) and open `Framework/Framework.pro`.
2. Put the dependencies into `Framework/external/`:
   - [Eigen 3.4.0](https://eigen.tuxfamily.org) → `Framework/external/eigen-3.4.0`
   - [freeglut](https://freeglut.sourceforge.net) → `Framework/external/freeglut` (`include/`, `lib/x64`)
3. Build and run. Point clouds (`.ply`, e.g. the Stanford Bunny) can be loaded via the file dialog.

## Project structure
| File | Content |
|---|---|
| `PerspectiveCamera.*` | Camera model and projection |
| `StereoCamera.*` | Stereo setup and 3D reconstruction |
| `KDTree.*`, `OctTree.*` | Spatial data structures for point clouds |
| `PCA.*` | Principal component analysis |
| `PointCloud.*` | PLY loading and rendering |
| `SceneManager.*`, `glwidget.*` | Scene setup and OpenGL rendering |
