#include "Algo.h"
#include "PathNode.cpp"

using namespace std;

//! Task 1
/*
g(n): đếm số đỉnh
h(n): ước lượng bằng bfs
*/
//# hàm tính h(n): theo task 1, h(n) là ước lượng số đỉnh, giảm dần sau khi travel
void calculateHeuristic(double adjMatrix[100][100], int goal, vector<double>& heuristic_value) 
{
    int num_v = 100; 
    
    //khởi tạo h(n) = vô cùng, h(n) là mảng 1 chiều vì node được quy định theo số thứ tự từ 0 -> 99, chứ không phải tọa độ
    for(int i = 0; i < num_v; ++i) 
    {
        heuristic_value[i] = 1e9; //dương vô cùng
    }
    
    /*
    Dùng BFS để duyệt hàng xóm của từng node, do không có tọa độ (x, y) mà chỉ có ma trận kề
    Duyệt từ đích để lấy heuristic_value map, vì nếu duyệt từ start thì không thể ước lượng còn lại bao nhiêu đỉnh nữa mới tới goal (ma trận kề = mù map)
    */
    vector<int> queue_simulation; //queue, nhưng mà bị cấm nên xài vector, FIFO thì dùng head xong head++
    int head = 0;
    
    queue_simulation.push_back(goal);
    heuristic_value[goal] = 0; 
    
    while(head < queue_simulation.size()) 
    {
        int check = queue_simulation[head]; //lấy đỉnh 
        head++;
        
        for (int v = 0; v < num_v; ++v) 
        {
            if (abs(adjMatrix[v][check]) > 1e-9) // tồn tại cạnh?
            { 
                if (heuristic_value[v] > heuristic_value[check] + 1) 
                {
                    // nếu khoảng cách hiện tại của v lớn hơn đường đi qua check + 1, thì gán, đẩy v vào queue để sau này xét ngược về start
                    heuristic_value[v] = heuristic_value[check] + 1;
                    queue_simulation.push_back(v);
                }
            }
        }
    }
}

PathNode* findShortestPathMatrix(double adjMatrix[100][100], int start, int goal) 
{
    const int maximum_vertex = 100;

    //tính toán mảng heuristic_value
    vector<double> heuristic_value(maximum_vertex);
    calculateHeuristic(adjMatrix, goal, heuristic_value);

    if (heuristic_value[start] >= 1e9) return nullptr;

    vector<NodeIn4> nodes(maximum_vertex);
    for(int i = 0; i < maximum_vertex; ++i) 
    {
        nodes[i].id = i;
    }

    vector<bool> fixed_list(maximum_vertex, false); //dùng để chứa những đỉnh đã xét và chốt rồi, không xét lại = true
    vector<int> check_list; //dùng để chứa những đỉnh sắp tới dùng để xét, là queue

    nodes[start].g = 0;
    nodes[start].h = heuristic_value[start];
    nodes[start].f = nodes[start].g + nodes[start].h;
    nodes[start].parent_id = -1;

    check_list.push_back(start);

    while (!check_list.empty()) 
    {
        int best_index = -1; //id của đỉnh ok nhất
        double minF = 1e18;
        int best_node_pos = -1; //position của đỉnh trong check_list, xíu nữa xóa cho dễ 

        //tìm đỉnh tốt nhất
        for (size_t i = 0; i < check_list.size(); ++i) 
        {
            int curr_id = check_list[i];
            double curr_f = nodes[curr_id].f;
            double curr_g = nodes[curr_id].g;

            bool is_better_f = (curr_f < minF - 1e-9);
            bool is_equal_f  = (abs(curr_f - minF) < 1e-9); //chênh lệch quá bé 
            bool is_better_g = (best_index == -1 || curr_g > nodes[best_index].g + 1e-9); //best_index == -1 -> chưa chọn được ai
            bool is_equal_g  = (best_index != -1 && abs(curr_g - nodes[best_index].g) < 1e-9);
            bool is_smaller_id = (best_index == -1 || curr_id < best_index);

            //nếu f tốt hơn, hoặc f = nhau như g tốt hơn, hoặc f = nhau, g = nhau nhưng có id nhỏ hơn
            if (is_better_f || (is_equal_f && is_better_g) || (is_equal_f && is_equal_g && is_smaller_id)) 
            {
                minF = curr_f;
                best_index = curr_id;
                best_node_pos = i;
            }
        }

        if (best_index == -1) break; 

        if (best_index == goal) 
        {
            PathNode* head = nullptr;
            int curr = goal;
            
            while (curr != -1) 
            {
                PathNode* newNode = createPathNode(to_string(curr), nodes[curr].f, nodes[curr].g, nodes[curr].h);
                newNode->next = head;
                head = newNode;
                curr = nodes[curr].parent_id;
            }
            return head;
        }

        //xóa đỉnh vừa xét, cho nó vào danh sách đỉnh không xét nữa
        check_list.erase(check_list.begin() + best_node_pos); 
        fixed_list[best_index] = true;
        
        //sau khi tìm được đỉnh tốt nhất, tìm hàng xóm của đỉnh tốt nhất, cụ thể ở đây v là hàng xóm của best_index, hay best_index là cha của v
        for (int v = 0; v < maximum_vertex; ++v) 
        {
            if (abs(adjMatrix[best_index][v]) > 1e-9) 
            { 
                if (fixed_list[v]) continue; //fixed_list[v] = true thì skip, initialize đang là false, nếu false chạy tiếp

                double new_g = nodes[best_index].g + 1; 
                double new_f = new_g + heuristic_value[v];

                bool in_open_list = false;
                for (int id : check_list) 
                {
                    if (id == v) in_open_list = true;
                }
                
                //đường đi ngắn hơn (g bé hơn)
                bool is_better_path = (new_g < nodes[v].g - 1e-9);

                //đường đi như nhau, nhưng cha mới (best_index) < cha cũ
                bool is_equal_path_but_better_parent  = (abs(new_g - nodes[v].g) < 1e-9 && best_index < nodes[v].parent_id);
                
                if (!in_open_list) //chưa gặp, thì đẩy vào check_list, lấy parent_id = best_index
                {
                    nodes[v].id = v;
                    nodes[v].g = new_g;
                    nodes[v].h = heuristic_value[v]; 
                    nodes[v].f = new_f;
                    nodes[v].parent_id = best_index;
                    check_list.push_back(v);
                }

                else if (is_better_path || is_equal_path_but_better_parent) // gặp rồi, thì cập nhật parent_id, cập nhật lại giá trị f, g, h
                {
                    nodes[v].g = new_g;
                    nodes[v].f = new_f;
                    nodes[v].parent_id = best_index;
                }
            }
        }
    }
    return nullptr;
}

//! TASK 2 
/*
g(n): bằng tổng weight 
h(n): tùy vào mode
*/
PathNode* findShortestPath2D(double adjMatrix[100][100], int coordinate[100][2], int start, int goal, int mode) 
{
    //initialize giống task 1, khác cái h(n)
    const int maximum_vertex = 100;
    vector<NodeIn4> nodes(maximum_vertex);
    vector<bool> fixed_list(maximum_vertex, false);
    vector<int> check_list;

    nodes[start].id = start;
    nodes[start].g = 0;

    if (mode == 1) nodes[start].h = ManhattanDistance(coordinate[start][0], coordinate[start][1], coordinate[goal][0], coordinate[goal][1]);
    else nodes[start].h = EuclideanDistance(coordinate[start][0], coordinate[start][1], coordinate[goal][0], coordinate[goal][1]);
    
    nodes[start].f = nodes[start].g + nodes[start].h;
    nodes[start].parent_id = -1;
    check_list.push_back(start);

    while (!check_list.empty()) 
    {
        int best_index = -1;
        double minF = 1e18;
        int best_node_pos = -1;

        for (size_t i = 0; i < check_list.size(); ++i) 
        {
            int k = check_list[i];

            if (nodes[k].f < minF - 1e-9) 
            {
                minF = nodes[k].f;
                best_index = k;
                best_node_pos = i;
            } 

            else if (abs(nodes[k].f - minF) < 1e-9) 
            {
                if (k < best_index || best_index == -1) 
                {
                    minF = nodes[k].f;
                    best_index = k;
                    best_node_pos = i;
                }
            }
        }

        if (best_index == -1) break;

        if (best_index == goal) 
        {
            vector<PathNode*> path_nodes;
            int curr = goal;
            while (curr != -1) 
            {
                string name = "(" + to_string(coordinate[curr][0]) + "," + to_string(coordinate[curr][1]) + ")";
                path_nodes.push_back(createPathNode(name, nodes[curr].f, nodes[curr].g, nodes[curr].h));
                curr = nodes[curr].parent_id;
            }
            
            PathNode* head = nullptr;
            PathNode* tail = nullptr;
            for (int i = path_nodes.size() - 1; i >= 0; --i) 
            {
                if (head == nullptr) 
                { 
                    head = path_nodes[i]; 
                    tail = head; 
                }

                else 
                { 
                    tail->next = path_nodes[i]; 
                    tail = tail->next; 
                }
            }
            return head;
        }

        check_list.erase(check_list.begin() + best_node_pos);
        fixed_list[best_index] = true;

        for (int v = 0; v < maximum_vertex; ++v) 
        {
            if (adjMatrix[best_index][v] > 0) 
            { 
                if (fixed_list[v]) continue;

                double new_g = nodes[best_index].g + adjMatrix[best_index][v];

                bool in_open_list = false;
                for (int id : check_list) if (id == v) in_open_list = true;

                if (!in_open_list || new_g < nodes[v].g) 
                {
                    nodes[v].id = v;
                    nodes[v].g = new_g;
                    if (mode == 1) nodes[v].h = ManhattanDistance(coordinate[v][0], coordinate[v][1], coordinate[goal][0], coordinate[goal][1]);
                    else nodes[v].h = EuclideanDistance(coordinate[v][0], coordinate[v][1], coordinate[goal][0], coordinate[goal][1]);

                    nodes[v].f = nodes[v].g + nodes[v].h;
                    nodes[v].parent_id = best_index;

                    if (!in_open_list) check_list.push_back(v);
                }
            }
        }
    }
    return nullptr;
}

//! TASK 3 
/*
g(n): tổng trọng số
h(n): mahattan (đề yêu cầu)
*/
PathNode* findPathInMaze(int maze[100][100], int m, int n, int startX, int startY, int goalX, int goalY) {
    int dx[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
    int dy[8] = {0, 0, -1, 1, -1, 1, -1, 1};
    string directions[8] = {"Up", "Down", "Left", "Right", "Up-Left", "Up-Right", "Down-Left", "Down-Right"};
    double moveCost[8] = {1.0, 1.0, 1.0, 1.0, 1.5, 1.5, 1.5, 1.5};

    auto get_idx = [&](int row, int col) 
    {
        return row * n + col;
    };

    auto get_row = [&](int id) 
    {
        return id / n;
    };

    auto get_col = [&](int id) 
    { 
        return id % n; 
    };

    int startID = get_idx(startX, startY);
    int goalID = get_idx(goalX, goalY);
    int max_nodes = m * n;

    vector<NodeIn4> nodes(max_nodes);
    vector<bool> fixed_list(max_nodes, false);     
    vector<int> check_list;

    nodes[startID].id = startID;
    nodes[startID].g = 0;   
    nodes[startID].h = ManhattanDistance(startX, startY, goalX, goalY);
    nodes[startID].f = nodes[startID].h + nodes[startID].g;
    nodes[startID].parent_id = -1;
    check_list.push_back(startID);

    while (!check_list.empty()) 
    {
        int best_index = -1;
        double minF = 1e18;
        int list_index = -1;

        for (size_t index = 0; index < check_list.size(); ++index) 
        {
            int k = check_list[index];

            if (nodes[k].f < minF - 1e-9) 
            {
                minF = nodes[k].f;
                best_index = k;
                list_index = index;

            } 

            else if (abs(nodes[k].f - minF) < 1e-9) 
            {
                if (k < best_index || best_index == -1) 
                {
                    minF = nodes[k].f;
                    best_index = k;
                    list_index = index;
                }
            }
        }

        if (best_index == -1) break;

        if (best_index == goalID) {
            vector<PathNode*> path_nodes;
            int curr = goalID;
            while (nodes[curr].parent_id != -1) 
            {
                path_nodes.push_back(createPathNode(nodes[curr].directionFromParent, nodes[curr].f, nodes[curr].g, nodes[curr].h));
                curr = nodes[curr].parent_id;
            }

            PathNode* head = nullptr;
            PathNode* tail = nullptr;

            for (int i = path_nodes.size() - 1; i >= 0; --i) 
            {
                if (head == nullptr) 
                { 
                    head = path_nodes[i]; 
                    tail = head; 
                }

                else 
                { 
                    tail->next = path_nodes[i]; 
                    tail = tail->next; 
                }
            }
            return head;
        } 
        
        check_list.erase(check_list.begin() + list_index);
        fixed_list[best_index] = true;

        //current tọa độ của current best_index
        int cx = get_row(best_index); 
        int cy = get_col(best_index);
        
        //tìm hàng xóm, duyệt theo 8 hướng
        for (int i = 0; i < 8; ++i) 
        {
            //new coordinate của hàng xóm best_index
            int nx = cx + dx[i];
            int ny = cy + dy[i];
            
            //điều kiện nằm trong bản đồ và không phải tường
            if (nx >= 0 && nx < m && ny >= 0 && ny < n && maze[nx][ny] == 0) 
            {
                int neighborID = get_idx(nx, ny);
                if (fixed_list[neighborID]) continue;
    
                double new_g = nodes[best_index].g + moveCost[i];
    
                bool in_open_list = false;
                for (int id : check_list)
                {
                    if (id == neighborID) in_open_list = true;
                } 
    
                if (!in_open_list || new_g < nodes[neighborID].g) 
                {
                    nodes[neighborID].id = neighborID;
                    nodes[neighborID].g = new_g;
                    nodes[neighborID].h = ManhattanDistance(nx, ny, goalX, goalY);
                    nodes[neighborID].f = nodes[neighborID].g + nodes[neighborID].h;
                    nodes[neighborID].parent_id = best_index;
                    nodes[neighborID].directionFromParent = directions[i];
    
                    if (!in_open_list) check_list.push_back(neighborID);
                }
            }
        }
    }
    return nullptr;
}

//! TASK 4 
PathNode* findPathInMaze2(int maze[100][100], int m, int n, int startX, int startY, int goalX, int goalY, double weightMatrix[100][100]) 
{
    int total_nodes = m * n;
    
    for (int i = 0; i < 100; ++i) 
    {
        for (int j = 0; j < 100; ++j) 
        {
            weightMatrix[i][j] = 0;
        }
    }

    int dx[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
    int dy[8] = {0, 0, -1, 1, -1, 1, -1, 1};    
    double moveCost[8] = {1.0, 1.0, 1.0, 1.0, 1.5, 1.5, 1.5, 1.5};

    for (int r = 0; r < m; r++) 
    {
        for (int c = 0; c < n; c++) 
        {
            if (maze[r][c] == 1) continue; // là tường thì bỏ qua 

            int u = r * n + c;
            if (u >= 100) continue; // đỉnh tối đa là 99

            for (int i = 0; i < 8; ++i) 
            {
                int nr = r + dx[i];
                int nc = c + dy[i];

                if (nr >= 0 && nr < m && nc >= 0 && nc < n && maze[nr][nc] == 0)    
                {
                    int v = nr * n + nc;
                    if (v < 100) weightMatrix[u][v] = moveCost[i];
                }
            }
        }
    }

    vector<NodeIn4> nodes(total_nodes);
    vector<bool> fixed_list(total_nodes, false);
    vector<int> check_list;

    int startID = startX * n + startY;
    int goalID = goalX * n + goalY;

    nodes[startID].id = startID;
    nodes[startID].g = 0;
    nodes[startID].h = ManhattanDistance(startX, startY, goalX, goalY);
    nodes[startID].f = nodes[startID].g + nodes[startID].h;
    nodes[startID].parent_id = -1;
    check_list.push_back(startID);

    while (!check_list.empty()) 
    {
        int best_index = -1;
        double minF = 1e18;
        int list_index = -1;
        
        //tìm đỉnh tốt nhất
        for (size_t index = 0; index < check_list.size(); ++index) 
        {
            int k = check_list[index];
            if (nodes[k].f < minF - 1e-9) 
            {
                minF = nodes[k].f;
                best_index = k;
                list_index = index;
            } 

            else if (abs(nodes[k].f - minF) < 1e-9) 
            {
                if (k < best_index || best_index == -1) 
                {
                    minF = nodes[k].f;
                    best_index = k;
                    list_index = index;
                }
            }
        }

        if (best_index == -1) break;

        if (best_index == goalID) 
        {
            vector<PathNode*> path_nodes;
            int curr = goalID;  

            while (curr != -1) 
            {
                int r = curr / n;
                int c = curr % n;
                string name = "(" + to_string(r) + ", " + to_string(c) + ")";
                path_nodes.push_back(createPathNode(name, nodes[curr].f, nodes[curr].g, nodes[curr].h));
                curr = nodes[curr].parent_id;
            }

            PathNode* head = nullptr;
            PathNode* tail = nullptr;

            for (int i = path_nodes.size() - 1; i >= 0; --i) 
            {
                if (head == nullptr) 
                { 
                    head = path_nodes[i]; 
                    tail = head; 
                }

                else 
                { 
                    tail->next = path_nodes[i]; 
                    tail = tail->next; 
                }
            }
            return head;
        }
        
        check_list.erase(check_list.begin() + list_index);
        fixed_list[best_index] = true;
        
        //tìm hàng xóm của best_index
        for (int v = 0; v < total_nodes; ++v) 
        {
            if (best_index < 100 && v < 100 && weightMatrix[best_index][v] > 0) 
            {
                if (fixed_list[v]) continue;

                double new_g = nodes[best_index].g + weightMatrix[best_index][v];
                
                bool in_open_list = false;
                for (int id : check_list) if (id == v) in_open_list = true;

                if (!in_open_list || new_g < nodes[v].g) 
                {
                    nodes[v].id = v;
                    nodes[v].g = new_g;
                    int vr = v / n;
                    int vc = v % n;
                    nodes[v].h = ManhattanDistance(vr, vc, goalX, goalY);
                    nodes[v].f = nodes[v].g + nodes[v].h;
                    nodes[v].parent_id = best_index;

                    if (!in_open_list) check_list.push_back(v);
                }
            }
        }
    }
    return nullptr; 
}