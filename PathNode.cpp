/*
This file including support function, the two mode h(n) calculation for task 2, the createPathNode func
*/

#include "Algo.h"
#include "PathNode.h"
using namespace std;

double ManhattanDistance(int x1, int y1, int x2, int y2) 
{
    return abs(x1 - x2) + abs(y1 - y2);
}

double EuclideanDistance(int x1, int y1, int x2, int y2) 
{
    return sqrt(pow(x1 - x2, 2) + pow(y1 - y2, 2));
}

PathNode* createPathNode(string name, double f, double g, double h) 
{
    PathNode* newnode = new PathNode();
    newnode->name = name;
    newnode->f = f;
    newnode->g = g;
    newnode->h = h;
    newnode->next = nullptr;
    return newnode;
}