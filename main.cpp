#include <iostream>
#include "Algo.h"

using namespace std;

void printPath(PathNode* head) 
{
    cout << "Solution Path:\n";
    while (head != nullptr) {
        cout << "Node: " << head->name 
             << " | f: " << head->f 
             << " | g: " << head->g 
             << " | h: " << head->h << "\n";
        head = head->next;
    }
    cout << "-------------------\n";
}

int main() {
    // --- TEST TASK 1 ---
    cout << "=== Test Task 1: Matrix Graph (A* with BFS heuristic) ===\n";
    double adj[100][100] = {0};
    
    // Tạo đồ thị phức tạp hơn để test tie-breaking
    // Path 1: 0 -> 4 -> 47 -> 52 -> 1 (expected)
    // Path 2: 0 -> 10 -> 20 -> 18 -> 1 (alternative)
    adj[0][4] = 1;   adj[0][10] = 1;
    adj[4][47] = 1;  adj[10][20] = 1;
    adj[47][52] = 1; adj[20][18] = 1;
    adj[52][1] = 1;  adj[18][1] = 1;
    
    int start = 0;
    int goal = 1;
    PathNode* path1 = findShortestPathMatrix(adj, start, goal);
    cout << "Start: " << start << ", Goal: " << goal << "\n";
    printPath(path1);

    // Test case đơn giản hơn
    cout << "\n=== Test Task 1: Simple path ===\n";
    double adj2[100][100] = {0};
    adj2[0][1] = 1; 
    adj2[1][2] = 1;
    adj2[2][3] = 1;
    PathNode* path1b = findShortestPathMatrix(adj2, 0, 3);
    cout << "Start: 0, Goal: 3\n";
    printPath(path1b);

    // --- TEST TASK 2 ---
    cout << "\n=== Test Task 2: 2D Space (A* with Manhattan/Euclidean) ===\n";
    double adj3[100][100] = {0};
    int coords[100][2] = {0};
    
    // Tạo đồ thị với tọa độ
    coords[0][0] = 0; coords[0][1] = 0; // Node 0 at (0,0)
    coords[1][0] = 1; coords[1][1] = 1; // Node 1 at (1,1)
    coords[2][0] = 2; coords[2][1] = 2; // Node 2 at (2,2)
    coords[3][0] = 3; coords[3][1] = 3; // Node 3 at (3,3)
    
    adj3[0][1] = 1.5; // weight from 0 to 1
    adj3[1][2] = 1.5; // weight from 1 to 2
    adj3[2][3] = 1.5; // weight from 2 to 3
    
    cout << "Mode 1: Manhattan Distance\n";
    PathNode* path2a = findShortestPath2D(adj3, coords, 0, 3, 1);
    printPath(path2a);
    
    cout << "Mode 2: Euclidean Distance\n";
    PathNode* path2b = findShortestPath2D(adj3, coords, 0, 3, 2);
    printPath(path2b);

    // --- TEST TASK 3 ---
    cout << "\n=== Test Task 3: Maze Navigation (returns directions) ===\n";
    int maze[100][100] = {0};
    // Tạo maze 5x5
    // 0 = đường đi, 1 = tường
    // S 0 0 0 0
    // 1 1 0 1 0
    // 0 0 0 1 0
    // 0 1 1 1 0
    // 0 0 0 0 G
    maze[1][0] = 1; maze[1][1] = 1; maze[1][3] = 1;
    maze[2][3] = 1;
    maze[3][1] = 1; maze[3][2] = 1; maze[3][3] = 1;
    
    cout << "Maze 5x5: Start (0,0) -> Goal (4,4)\n";
    PathNode* path3 = findPathInMaze(maze, 5, 5, 0, 0, 4, 4);
    printPath(path3);

    // Test maze đơn giản hơn
    cout << "\nSimple Maze 3x3:\n";
    int maze2[100][100] = {0};
    maze2[1][0] = 1; // tường
    maze2[1][2] = 1; // tường
    // 0 0 0
    // 1 0 1
    // 0 0 0
    PathNode* path3b = findPathInMaze(maze2, 3, 3, 0, 0, 2, 2);
    printPath(path3b);

    // --- TEST TASK 4 ---
    cout << "\n=== Test Task 4: Maze to Weight Matrix ===\n";
    double weightMatrix[100][100];
    int maze3[100][100] = {0};
    maze3[0][1] = 1; // tường
    maze3[1][1] = 1; // tường
    // 0 1 0
    // 0 1 0
    // 0 0 0
    
    cout << "Maze 3x3 with wall: Start (0,0) -> Goal (0,2)\n";
    PathNode* path4 = findPathInMaze2(maze3, 3, 3, 0, 0, 0, 2, weightMatrix);
    printPath(path4);
    
    // In ra weight matrix để kiểm tra
    cout << "Weight Matrix (non-zero entries):\n";
    for (int i = 0; i < 9; i++) {
        for (int j = 0; j < 9; j++) {
            if (weightMatrix[i][j] > 0) {
                cout << "  [" << i << "][" << j << "] = " << weightMatrix[i][j] << "\n";
            }
        }
    }

    return 0;
}