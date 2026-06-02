#include "grid_topology.hpp"

template <typename GridType>
bool GridTopology<GridType>::IsConnected(
    const GridType& grid
) {
    return CountConnectedComponents(grid) == 1;
}

template <typename GridType>
int GridTopology<GridType>::CountConnectedComponents(
    const GridType& grid
) {
    std::vector<std::vector<bool>> visited(grid.rows, std::vector<bool>(grid.cols, false));
    int count = 0;

    for (int j = 0; j < grid.rows; ++j) 
    {
        for (int i = 0; i < grid.cols; ++i) 
        {
            if (!visited[j][i] && grid.IsFree(i, j)) 
            {
                FloodFill(grid, i, j, visited);
                ++count;
            }
        }
    }

    return count;
}

template <typename GridType>
void GridTopology<GridType>::FloodFill(
    const GridType& grid,
    int si, 
    int sj, 
    std::vector<std::vector<bool>>& visited
) {
    std::queue<std::pair<int, int>> q;
    q.emplace(si, sj);
    visited[sj][si] = true;

    const int dx[] = {1, -1, 0, 0};
    const int dy[] = {0, 0, 1, -1};

    while (!q.empty()) 
    {
        auto [i, j] = q.front(); q.pop();
        for (int d = 0; d < 4; ++d) 
        {
            int ni = i + dx[d], nj = j + dy[d];
            if (
                (ni >= 0 && ni < grid.cols && nj >= 0 && nj < grid.rows) &&
                (!visited[nj][ni] && grid.IsFree(ni, nj)) 
            ) {
                visited[nj][ni] = true;
                q.emplace(ni, nj);
            }
        }
    }
}