
import heapq

# 0 = Open path
# 1 = Wall

maze = [
    [0, 0, 0, 1, 0],
    [1, 1, 0, 1, 0],
    [0, 0, 0, 0, 0],
    [0, 1, 1, 1, 0],
    [0, 0, 0, 0, 0]
]

start = (0, 0)
goal = (4, 4)


# Manhattan distance heuristic
def heuristic(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def astar(maze, start, goal):
    rows = len(maze)
    cols = len(maze[0])

    open_list = []
    heapq.heappush(open_list, (0, start))

    came_from = {}
    g_score = {start: 0}

    while open_list:
        current_f, current = heapq.heappop(open_list)

        if current == goal:
            path = []
            while current in came_from:
                path.append(current)
                current = came_from[current]

            path.append(start)
            return path[::-1]

        row, col = current

        # Up, Down, Left, Right
        directions = [
            (-1, 0),
            (1, 0),
            (0, -1),
            (0, 1)
        ]

        for dr, dc in directions:
            neighbor = (row + dr, col + dc)
            nr, nc = neighbor

            if (0 <= nr < rows and
                0 <= nc < cols and
                maze[nr][nc] == 0):

                tentative_g = g_score[current] + 1

                if tentative_g < g_score.get(neighbor, float("inf")):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g

                    f_score = (
                        tentative_g + heuristic(neighbor, goal)
                    )

                    heapq.heappush(
                        open_list, (f_score, neighbor)
                    )

    return None


def visualize_maze(maze, start, goal, path):

    import matplotlib.pyplot as plt

    rows = len(maze)
    cols = len(maze[0])

    plt.figure(figsize=(8, 8))

    # Display the maze
    plt.imshow(maze, cmap="binary", origin="upper")

    # Draw grid lines
    plt.xticks(range(cols))
    plt.yticks(range(rows))
    plt.grid(True, color="gray", linewidth=1)

    # Display shortest path
    if path:
        path_rows = [p[0] for p in path]
        path_cols = [p[1] for p in path]

        plt.plot(
            path_cols,
            path_rows,
            color="blue",
            linewidth=4,
            marker="o",
            label="Shortest Path"
        )

    # Mark start
    plt.scatter(
        start[1], start[0],
        color="green",
        s=200,
        label="Start",
        zorder=5
    )

    # Mark goal
    plt.scatter(
        goal[1], goal[0],
        color="red",
        s=200,
        label="Goal",
        zorder=5
    )

    plt.title("Maze Solver Using A* Search")
    plt.xlabel("Column")
    plt.ylabel("Row")
    plt.legend()
    plt.tight_layout()
    plt.show()


 
# RUN THE ALGORITHM

path = astar(maze, start, goal)

if path:
    print("Shortest path found:")
    print(path)

    print("Number of moves:", len(path) - 1)

else:
    print("No path exists!")

# DISPLAY THE MAZE
visualize_maze(maze, start, goal, path)
