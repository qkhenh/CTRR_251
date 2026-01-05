/*
This file containing the two structs
*/

#ifndef PATHNODE_H
#define PATHNODE_H

#include "Algo.h"
using namespace std;

struct PathNode {
    string name;
    double f;
    double g;
    double h;
    PathNode* next;

    PathNode() : name("") , f(0), g(0), h(0), next(nullptr) {}
};

struct NodeIn4 {
    int id;
    int x, y;
    double f, g, h;
    int parent_id;
    string directionFromParent; // Dùng cho Task 3

    NodeIn4() {
        id = -1;
        f = 0;
        g = 1e18; // Vô cùng
        h = 0;
        parent_id = -1;
        directionFromParent = "";
    }
};

#endif