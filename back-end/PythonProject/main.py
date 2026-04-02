from fastapi import FastAPI
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel
from typing import List, Tuple
import heapq
import math

app = FastAPI()

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_methods=["*"],
    allow_headers=["*"],
)


class PathRequest(BaseModel):
    start: List[int]
    end: List[int]
    obstacles: List[List[int]]


class Node:
    def __init__(self, position: Tuple[int, int, int], parent=None):
        self.position = position
        self.parent = parent
        self.g = 0
        self.h = 0
        self.f = 0

    def __lt__(self, other):
        return self.f < other.f


def get_heuristic(current: Tuple[int, int, int], target: Tuple[int, int, int]) -> float:
    return math.sqrt((current[0] - target[0]) ** 2 + (current[2] - target[2]) ** 2)


def calculate_3d_astar(start_coords, end_coords, obstacle_list):
    start_node = Node(tuple(start_coords))
    end_node = Node(tuple(end_coords))

    obstacles = set(tuple(obs) for obs in obstacle_list)
    open_list = []
    closed_set = set()

    heapq.heappush(open_list, start_node)

    directions = [
        (1, 0, 0),
        (-1, 0, 0),
        (0, 0, 1),
        (0, 0, -1)
    ]

    # 🚀 AI ki sochne ki limit barha di (For Confusing Roads)
    max_iterations = 50000
    iterations = 0

    while len(open_list) > 0:
        iterations += 1
        if iterations > max_iterations:
            return {"error": "Path blocked or too complex"}

        current_node = heapq.heappop(open_list)
        closed_set.add(current_node.position)

        if current_node.position == end_node.position:
            path = []
            current = current_node
            while current is not None:
                path.append(list(current.position))
                current = current.parent
            return path[::-1]

        for dx, dy, dz in directions:
            node_position = (
                current_node.position[0] + dx,
                current_node.position[1] + dy,
                current_node.position[2] + dz
            )

            # 🏙️ Mega City limit increased to 100
            # 2. 🏙️ GIGANTIC 50x50 CITY Bounds Check (-150 to 150)
            if (node_position[0] < -150 or node_position[0] > 150 or
                    node_position[1] < 0 or node_position[1] > 150 or
                    node_position[2] < -150 or node_position[2] > 150):
                continue

            if node_position in obstacles:
                continue

            if node_position in closed_set:
                continue

            neighbor = Node(node_position, current_node)
            move_cost = 1
            neighbor.g = current_node.g + move_cost
            neighbor.h = get_heuristic(neighbor.position, end_node.position)
            neighbor.f = neighbor.g + neighbor.h

            already_in_open = False
            for open_node in open_list:
                if neighbor.position == open_node.position and neighbor.g >= open_node.g:
                    already_in_open = True
                    break

            if not already_in_open:
                heapq.heappush(open_list, neighbor)

    return {"error": "No path found"}


@app.post("/get-flight-path")
async def get_flight_path(request: PathRequest):
    print(f"📡 AI Route Request! Start: {request.start}, End: {request.end}")
    flight_path = calculate_3d_astar(request.start, request.end, request.obstacles)

    if isinstance(flight_path, dict) and "error" in flight_path:
        return {"status": "failed", "message": flight_path["error"]}

    return {
        "status": "success",
        "message": "Optimal path calculated",
        "total_waypoints": len(flight_path),
        "path": flight_path
    }