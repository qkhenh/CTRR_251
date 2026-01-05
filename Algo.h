/*
This file including the initialization of four required functions
*/

#ifndef ALGO_H
#define ALGO_H

#include <iostream>
#include <vector>
#include <cmath>
#include <algorithm>
#include <string>
#include <fstream>

#include "PathNode.h"
using namespace std;

PathNode* findShortestPathMatrix(double adjMatrix[100][100], int start, int goal);

PathNode* findShortestPath2D(double adjMatrix[100][100], int coords[100][2], int start, int goal, int mode);

PathNode* findPathInMaze(int maze[100][100], int m, int n, int startX, int startY, int goalX, int goalY);

PathNode* findPathInMaze2(int maze[100][100], int m, int n, int startX, int startY, int goalX, int goalY, double weightMatrix[100][100]);

#endif