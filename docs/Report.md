# Report
## Table of Contents
1. [Introduction](#1-introduction)
2. [Problem Statement](#2-problem-statement)
3. [Mathematical Formulation](#3-mathematical-formulation)
4. [MATLAB Implementation](#4-MATLAB-Implementation)
5. [Numerical Results and Validation](#5-Numerical-Results-and-Validation)
6. [Critical Discussion](#6-Critical-Discussion)
7. [Conclusion](#7-Conclusion)

## 1. Introduction
Modern manufacturing of complex mechanical components relies on the integration of Computer-Aided Design (CAD), Computer-Aided Manufacturing (CAM), and Computer Numerical Control (CNC) technologies.

CAD systems are used to create the geometry of a part using mathematical representations such as points, curves, surfaces, and volumes. Complex geometries are commonly described by parametric models, including B-splines and NURBS, which provide a flexible and accurate representation of free-form shapes.

The designed geometry is then transferred to a CAM system, where the machining strategy and the corresponding toolpaths are generated. These toolpaths define the trajectory that the cutting tool must follow to manufacture the desired part.
![alt text](image.png)

Figure 1. Digital manufacturing chain from CAD design to CNC machining.

The generated toolpath is subsequently processed by a postprocessor, which converts the CAM data into a machine-specific NC program. This program contains the motion and machining instructions required by the target machine tool.

Finally, the CNC controller interprets the NC code, performs trajectory interpolation and motion planning, and generates the axis commands necessary to execute the machining process. The complete CAD/CAM/CNC chain enables the transformation of a digital design into a physical component through an automated manufacturing workflow.

Although this digital manufacturing chain is well established, several challenges arise during the generation and execution of toolpaths. These challenges motivate the problem addressed in this work and are discussed in the following section.

## 2. Problem Statement
## 3. Mathematical Formulation
## 4. MATLAB Implementation
## 5. Numerical Results and Validation
## 6. Critical Discussion
## 7. Conclusion

## References