import rclpy
from rclpy.node import Node
from math import sqrt
import heapq

class CustomPathPlanner(Node):
    def _init_(self):
        super()._init_('custom_path_planner')
        self.get_logger().info("Custom path planner initialized.")

    def create_dijkstra_planner(self, start, goal, obstacles, grid_size):
        
        def euclidean_distance(p1, p2):
            return sqrt((p1[0] - p2[0])*2 + (p1[1] - p2[1])*2)

        # Initializing the priority queue
        frontier = []
        heapq.heappush(frontier, (0, start))

        # Initializing cost and parent dictionaries
        cost_so_far = {start: 0}
        parent = {start: None}

        while frontier:
            current_cost, current = heapq.heappop(frontier)

            # Debugging logging
            self.get_logger().debug(f"Exploring node {current} with cost {current_cost}")

            if current == goal:
                self.get_logger().info("Goal reached!")
                break

            # To explore neighbors
            for dx, dy in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
                neighbor = (current[0] + dx, current[1] + dy)
                if 0 <= neighbor[0] < grid_size[0] and 0 <= neighbor[1] < grid_size[1]:
                    if neighbor not in obstacles:
                        new_cost = cost_so_far[current] + euclidean_distance(current, neighbor)
                        if neighbor not in cost_so_far or new_cost < cost_so_far[neighbor]:
                            cost_so_far[neighbor] = new_cost
                            priority = new_cost
                            heapq.heappush(frontier, (priority, neighbor))
                            parent[neighbor] = current

        # Reconstructing the path
        path = []
        current = goal
        while current is not None:
            path.append(current)
            current = parent[current]
        path.reverse()

        self.get_logger().info(f"Path found: {path}")
        return path

    def plan_path(self, start, goal, obstacles, grid_size):
        return self.create_dijkstra_planner(start, goal, obstacles, grid_size)

# used example
if _name_ == '_main_':
    rclpy.init()
    planner = CustomPathPlanner()

    # defining parameters
    start = (0, 0)
    goal = (4, 4)
    obstacles = {(2, 2), (2, 3), (3, 2)}
    grid_size = (5, 5)

    # Planning and printing the path
    path = planner.plan_path(start, goal, obstacles, grid_size)
    print(f"Planned path: {path}")

    rclpy.shutdown()