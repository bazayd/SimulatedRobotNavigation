from controller import Robot
import math
import heapq
import json
import os

# =============================================================================
# NODE CLASSES
# =============================================================================
class Node:
    """Base class for all nodes in the navigation graph"""
    def __init__(self, name, position, node_type="waypoint"):
        self.name = name
        self.position = position
        self.node_type = node_type
        self.neighbors = []
    
    def __repr__(self):
        return f"{self.node_type.capitalize()}('{self.name}', {self.position})"

class CornerNode(Node):
    """Corner node - intersection of two hallways"""
    def __init__(self, name, position):
        super().__init__(name, position, node_type="corner")

class DoorNode(Node):
    """Door node - entrance to a room"""
    def __init__(self, name, position, room_number=None):
        super().__init__(name, position, node_type="door")
        self.room_number = room_number
        self.wall_normal = [0, 1]
    
    def __repr__(self):
        room_info = f", Room {self.room_number}" if self.room_number else ""
        return f"Door('{self.name}', {self.position}{room_info})"

# =============================================================================
# NAVIGATION GRAPH
# =============================================================================
class NavigationGraph:
    """Graph structure for navigation"""
    def __init__(self):
        self.nodes = {}
    
    def add_node(self, node):
        self.nodes[node.name] = node
    
    def add_edge(self, node1_name, node2_name, bidirectional=True):
        if node1_name in self.nodes and node2_name in self.nodes:
            if node2_name not in self.nodes[node1_name].neighbors:
                self.nodes[node1_name].neighbors.append(node2_name)
            if bidirectional and node1_name not in self.nodes[node2_name].neighbors:
                self.nodes[node2_name].neighbors.append(node1_name)
    
    def get_position(self, node_name):
        return self.nodes[node_name].position if node_name in self.nodes else None
    
    def get_neighbors(self, node_name):
        return self.nodes[node_name].neighbors if node_name in self.nodes else []
    
    def find_door_by_room(self, room_number):
        for name, node in self.nodes.items():
            if isinstance(node, DoorNode) and node.room_number == room_number:
                return name
        return None

# =============================================================================
# LOAD GRAPH FROM PARAMETRIC HALLWAYS
# =============================================================================
def load_graph_from_hallways(filename):
    """Load parametric hallway definition and auto-generate graph"""
    graph = NavigationGraph()
    
    controller_dir = os.path.dirname(os.path.abspath(__file__))
    config_path = os.path.join(controller_dir, filename)
    
    try:
        with open(config_path, 'r') as f:
            config = json.load(f)
    except FileNotFoundError:
        print(f"ERROR: Config file not found at {config_path}")
        return None
    
    hallways = config['hallways']
    corners = {}
    
    for hallway in hallways:
        start = tuple(hallway['start'])
        end = tuple(hallway['end'])
        
        if start not in corners:
            corners[start] = []
        if end not in corners:
            corners[end] = []
        
        corners[start].append(hallway['name'])
        corners[end].append(hallway['name'])
    
    corner_node_map = {}
    for pos, connected_halls in corners.items():
        x, y = pos
        node_name = f"corner_{int(x*10):+d}_{int(y*10):+d}"
        corner_node = CornerNode(node_name, pos)
        graph.add_node(corner_node)
        corner_node_map[pos] = node_name
        print(f"Created corner: {node_name} at {pos}")
    
    for hallway in hallways:
        start_pos = tuple(hallway['start'])
        end_pos = tuple(hallway['end'])
        
        start_node = corner_node_map[start_pos]
        end_node = corner_node_map[end_pos]
        
        orientation = "vertical" if start_pos[0] == end_pos[0] else "horizontal"
        door_nodes = []
        
        for door_info in hallway['doors']:
            door_pos = tuple(door_info['position'])
            room_number = door_info['room']
            side = door_info['side']
            
            wall_normals = {
                "north": [0, 1], "south": [0, -1],
                "east": [1, 0], "west": [-1, 0]
            }
            wall_normal = wall_normals.get(side, [0, 1])
            
            door_name = f"door_{room_number}"
            door_node = DoorNode(door_name, door_pos, room_number=room_number)
            door_node.wall_normal = wall_normal
            graph.add_node(door_node)
            door_nodes.append(door_name)
            print(f"Created door: {door_name} at {door_pos}, side={side}")
        
        fixed_coord = start_pos[1] if orientation == "horizontal" else start_pos[0]
        corners_on_hallway = []
        
        if orientation == "horizontal":
            for corner_pos in corners.keys():
                if abs(corner_pos[1] - fixed_coord) < 0.01:
                    min_x = min(start_pos[0], end_pos[0])
                    max_x = max(start_pos[0], end_pos[0])
                    if min_x <= corner_pos[0] <= max_x:
                        corners_on_hallway.append(corner_node_map[corner_pos])
        else:
            for corner_pos in corners.keys():
                if abs(corner_pos[0] - fixed_coord) < 0.01:
                    min_y = min(start_pos[1], end_pos[1])
                    max_y = max(start_pos[1], end_pos[1])
                    if min_y <= corner_pos[1] <= max_y:
                        corners_on_hallway.append(corner_node_map[corner_pos])
        
        if orientation == "horizontal":
            corners_on_hallway.sort(key=lambda n: graph.nodes[n].position[0])
            door_nodes.sort(key=lambda d: graph.nodes[d].position[0])
        else:
            corners_on_hallway.sort(key=lambda n: graph.nodes[n].position[1])
            door_nodes.sort(key=lambda d: graph.nodes[d].position[1])
        
        all_nodes = []
        c_idx, d_idx = 0, 0
        
        while c_idx < len(corners_on_hallway) or d_idx < len(door_nodes):
            if c_idx >= len(corners_on_hallway):
                all_nodes.append(door_nodes[d_idx])
                d_idx += 1
            elif d_idx >= len(door_nodes):
                all_nodes.append(corners_on_hallway[c_idx])
                c_idx += 1
            else:
                corner_node = graph.nodes[corners_on_hallway[c_idx]]
                door_node = graph.nodes[door_nodes[d_idx]]
                
                if orientation == "horizontal":
                    if corner_node.position[0] < door_node.position[0]:
                        all_nodes.append(corners_on_hallway[c_idx])
                        c_idx += 1
                    else:
                        all_nodes.append(door_nodes[d_idx])
                        d_idx += 1
                else:
                    if corner_node.position[1] < door_node.position[1]:
                        all_nodes.append(corners_on_hallway[c_idx])
                        c_idx += 1
                    else:
                        all_nodes.append(door_nodes[d_idx])
                        d_idx += 1
        
        for i in range(len(all_nodes) - 1):
            graph.add_edge(all_nodes[i], all_nodes[i+1])
            print(f"Connected: {all_nodes[i]} -> {all_nodes[i+1]}")
            
    print(f"\nGenerated graph with {len(graph.nodes)} nodes")
    return graph

# =============================================================================
# PATHFINDING - A*
# =============================================================================
def euclidean_distance(pos1, pos2):
    return math.sqrt((pos1[0] - pos2[0])**2 + (pos1[1] - pos2[1])**2)

def astar(graph, start_node, goal_node):
    frontier = [(0, start_node)]
    came_from = {start_node: None}
    cost_so_far = {start_node: 0}
    
    while frontier:
        _, current = heapq.heappop(frontier)
        
        if current == goal_node:
            break
        
        for neighbor in graph.get_neighbors(current):
            new_cost = cost_so_far[current] + euclidean_distance(
                graph.get_position(current), 
                graph.get_position(neighbor)
            )
            
            if neighbor not in cost_so_far or new_cost < cost_so_far[neighbor]:
                cost_so_far[neighbor] = new_cost
                priority = new_cost + euclidean_distance(
                    graph.get_position(neighbor), 
                    graph.get_position(goal_node)
                )
                heapq.heappush(frontier, (priority, neighbor))
                came_from[neighbor] = current
    
    if goal_node not in came_from:
        return None
    
    path = []
    current = goal_node
    while current is not None:
        path.append(current)
        current = came_from[current]
    path.reverse()
    return path

# =============================================================================
# ROBOT SETUP
# =============================================================================
robot = Robot()
timestep = 64

gps = robot.getDevice("gps")
gps.enable(timestep)

left_motor = robot.getDevice("left wheel")
right_motor = robot.getDevice("right wheel")

left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))
left_motor.setVelocity(0)
right_motor.setVelocity(0)

# Sensors
distance_sensors = []
for i in range(16):
    sensor_name = f'so{i}'
    sensor = robot.getDevice(sensor_name)
    if sensor:
        sensor.enable(timestep)
        distance_sensors.append((i, sensor))

# LiDAR
lidar = robot.getDevice("lidar")
if lidar:
    lidar.enable(timestep)
    lidar.enablePointCloud()
    print("✓ LiDAR detected - using enhanced exploration")
else:
    lidar = None
    print("⚠ LiDAR not detected")

# Camera
camera = robot.getDevice("camera")
if camera:
    camera.enable(timestep)

# OCR
try:
    import numpy as np
    from PIL import Image
    import pytesseract
    HAS_OCR = True
except ImportError:
    HAS_OCR = False

for _ in range(10):
    robot.step(timestep)

# =============================================================================
# SENSOR FUNCTIONS
# =============================================================================
def check_lidar_obstacle():
    if lidar is None:
        return False
    ranges = lidar.getRangeImage()
    if not ranges:
        return False
    num_points = len(ranges)
    center_start = int(num_points * 0.45)
    center_end = int(num_points * 0.55)
    obstacle_count = 0
    for i in range(center_start, center_end):
        if 0.15 < ranges[i] < 0.5:
            obstacle_count += 1
    return obstacle_count >= 3

def get_wall_distances():
    if lidar is None:
        return None, None
    ranges = lidar.getRangeImage()
    if not ranges:
        return None, None
    num_points = len(ranges)
    left_start, left_end = int(num_points * 0.75), int(num_points * 0.85)
    right_start, right_end = int(num_points * 0.15), int(num_points * 0.25)
    left_distances = [ranges[i] for i in range(left_start, left_end) if 0.05 < ranges[i] < 5.0]
    right_distances = [ranges[i] for i in range(right_start, right_end) if 0.05 < ranges[i] < 5.0]
    return (min(left_distances) if left_distances else None,
            min(right_distances) if right_distances else None)

# =============================================================================
# ROOM VERIFICATION
# =============================================================================
def verify_room_number_ocr(expected_room):
    if camera is None or not HAS_OCR:
        return True
    width, height = camera.getWidth(), camera.getHeight()
    image_data = camera.getImage()
    if not image_data:
        return False
    try:
        image_array = np.frombuffer(image_data, np.uint8).reshape((height, width, 4))
        image_rgb = image_array[:, :, [2, 1, 0]]
        pil_image = Image.fromarray(image_rgb)
        text = pytesseract.image_to_string(pil_image, config='--psm 6')
        detected_numbers = ''.join(filter(str.isdigit, text))
        if detected_numbers and int(detected_numbers) == expected_room:
            return True
        return False
    except:
        return False

def verify_room_at_door(door_node):
    print(f"Verifying Room {door_node.room_number}...")
    pos1 = get_position()
    for _ in range(10):
        left_motor.setVelocity(1.0)
        right_motor.setVelocity(1.0)
        robot.step(timestep)
    pos2 = get_position()
    stop()
    
    dx, dy = pos2[0] - pos1[0], pos2[1] - pos1[1]
    current_heading = 0 if math.sqrt(dx**2 + dy**2) < 0.01 else math.atan2(dy, dx)
    
    wall_normal = door_node.wall_normal
    target_heading = math.atan2(-wall_normal[1], -wall_normal[0])
    angle_to_turn = normalize_angle(target_heading - current_heading)
    
    turn_steps = int(abs(angle_to_turn) / (math.pi/2) * 25)
    if abs(angle_to_turn) > math.radians(5):
        if angle_to_turn > 0:
            for _ in range(turn_steps):
                left_motor.setVelocity(1.5)
                right_motor.setVelocity(-1.5)
                robot.step(timestep)
        else:
            for _ in range(turn_steps):
                left_motor.setVelocity(-1.5)
                right_motor.setVelocity(1.5)
                robot.step(timestep)
        stop()
    
    for _ in range(50):
        robot.step(timestep)
    
    verified = verify_room_number_ocr(door_node.room_number)
    
    if abs(angle_to_turn) > math.radians(5):
        if angle_to_turn > 0:
            for _ in range(turn_steps):
                left_motor.setVelocity(-1.5)
                right_motor.setVelocity(1.5)
                robot.step(timestep)
        else:
            for _ in range(turn_steps):
                left_motor.setVelocity(1.5)
                right_motor.setVelocity(-1.5)
                robot.step(timestep)
        stop()
    
    return verified

def handle_door_arrival(node, is_final_destination=False):
    if not isinstance(node, DoorNode):
        return
    if is_final_destination:
        for _ in range(20):
            robot.step(timestep)
        verify_room_at_door(node)

# =============================================================================
# NAVIGATION FUNCTIONS
# =============================================================================
def get_position():
    vals = gps.getValues()
    return (vals[0], vals[1])

def distance(pos1, pos2):
    return math.sqrt((pos1[0] - pos2[0])**2 + (pos1[1] - pos2[1])**2)

def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2 * math.pi
    while angle < -math.pi:
        angle += 2 * math.pi
    return angle

def find_nearest_node(graph):
    current_pos = get_position()
    min_dist, nearest = float('inf'), None
    for name, node in graph.nodes.items():
        dist = distance(current_pos, node.position)
        if dist < min_dist:
            min_dist, nearest = dist, name
    return nearest, min_dist

def stop():
    left_motor.setVelocity(0)
    right_motor.setVelocity(0)
    for _ in range(5):
        robot.step(timestep)

def turn_until_facing_target(target_pos, turn_speed=2.5):
    max_attempts = 15
    attempt = 0
    while attempt < max_attempts:
        attempt += 1
        pos1 = get_position()
        dx, dy = target_pos[0] - pos1[0], target_pos[1] - pos1[1]
        if math.sqrt(dx**2 + dy**2) < 0.8:
            return True
        desired_heading = math.atan2(dy, dx)
        
        for _ in range(20):
            left_motor.setVelocity(1.0)
            right_motor.setVelocity(1.0)
            robot.step(timestep)
        
        pos2 = get_position()
        stop()
        
        dx_actual, dy_actual = pos2[0] - pos1[0], pos2[1] - pos1[1]
        if math.sqrt(dx_actual**2 + dy_actual**2) < 0.05:
            return False
        
        heading_error = normalize_angle(desired_heading - math.atan2(dy_actual, dx_actual))
        if abs(heading_error) < math.radians(10):
            return True
        
        turn_steps = int(abs(heading_error) / (math.pi/2) * 30)
        if heading_error > 0:
            for _ in range(turn_steps):
                left_motor.setVelocity(-turn_speed)
                right_motor.setVelocity(turn_speed)
                robot.step(timestep)
        else:
            for _ in range(turn_steps):
                left_motor.setVelocity(turn_speed)
                right_motor.setVelocity(-turn_speed)
                robot.step(timestep)
        stop()
    return False

# =============================================================================
# LIDAR-ENHANCED EXPLORATION
# =============================================================================
FRONTIER_DISTANCE = 4.0
NODE_REACHED_THRESHOLD = 1.0
MAX_SPEED = 5.0
NORMAL_SPEED = 4.0
TURN_SPEED = 4.0
LIDAR_SAFE_DISTANCE = 0.8

def explore():
    """LiDAR-enhanced frontier-based exploration"""
    start_pos = get_position()
    start_node = Node("start", start_pos, "waypoint")
    graph = NavigationGraph()
    graph.add_node(start_node)
    
    last_viable_node = start_node
    frontier = []
    node_counter = 0
    room_counter = 0
    failed_attempts = {}
    explored_directions = set()
    
    # Initial scan
    print("\nScanning environment with LiDAR...")
    initial_frontiers = scan_for_frontiers_lidar(start_pos)
    for fp in initial_frontiers:
        frontier.append(fp)
    
    print(f"LiDAR found {len(initial_frontiers)} initial frontier directions")
    
    iteration = 0
    max_iterations = 200
    
    while frontier and iteration < max_iterations:
        iteration += 1
        frontier_pos = frontier.pop(0)
        
        if frontier_pos in failed_attempts and failed_attempts[frontier_pos] > 2:
            continue
        
        print(f"\n{'='*60}")
        print(f"ITERATION {iteration}: Exploring to {frontier_pos}")
        print(f"{'='*60}")
        
        if not is_path_clear_lidar(get_position(), frontier_pos):
            print(f"  LiDAR shows path blocked")
            continue
        
        success = navigate_to_position_lidar(frontier_pos, last_viable_node.position)
        current_pos = get_position()
        
        if success or distance(current_pos, frontier_pos) < NODE_REACHED_THRESHOLD:
            print(f"  ✓ Reached frontier at {current_pos}")
            
            if frontier_pos in failed_attempts:
                del failed_attempts[frontier_pos]
            
            node_counter += 1
            node_name = f"hall{node_counter}"
            new_node = Node(node_name, current_pos, "waypoint")
            
            if check_for_door_lidar():
                room_counter += 1
                node_name = f"door{room_counter}"
                new_node = DoorNode(node_name, current_pos, room_counter)
                print(f"  🚪 Found door! Creating {node_name}")
            
            graph.add_node(new_node)
            graph.add_edge(last_viable_node.name, new_node.name)
            last_viable_node = new_node
            
            new_frontiers = scan_for_frontiers_lidar(current_pos)
            for nf in new_frontiers:
                is_known = any(distance(nf, n.position) < NODE_REACHED_THRESHOLD 
                              for n in graph.nodes.values())
                is_in_frontier = any(distance(nf, fp) < NODE_REACHED_THRESHOLD 
                                    for fp in frontier)
                
                dx, dy = nf[0]-current_pos[0], nf[1]-current_pos[1]
                dir_key = (round(dx/FRONTIER_DISTANCE), round(dy/FRONTIER_DISTANCE))
                
                if not is_known and not is_in_frontier and dir_key not in explored_directions:
                    if is_path_clear_lidar(current_pos, nf):
                        frontier.append(nf)
                        explored_directions.add(dir_key)
                        print(f"  ➕ Added frontier: {nf}")
        else:
            print(f"  ✗ Failed to reach frontier")
            failed_attempts[frontier_pos] = failed_attempts.get(frontier_pos, 0) + 1
            navigate_to_position_lidar(last_viable_node.position, current_pos)
        
        if iteration % 10 == 0:
            full_scan = full_360_scan_lidar(get_position())
            for sf in full_scan:
                if not any(distance(sf, n.position) < NODE_REACHED_THRESHOLD 
                          for n in graph.nodes.values()) and sf not in frontier:
                    frontier.append(sf)
    
    print(f"\n{'='*60}")
    print(f"EXPLORATION COMPLETE!")
    print(f"{'='*60}")
    print(f"Graph: {len(graph.nodes)} nodes, {room_counter} doors")
    return graph

def scan_for_frontiers_lidar(position, max_distance=FRONTIER_DISTANCE*2):
    if lidar is None:
        return [(position[0]+FRONTIER_DISTANCE, position[1]),
                (position[0]-FRONTIER_DISTANCE, position[1]),
                (position[0], position[1]+FRONTIER_DISTANCE),
                (position[0], position[1]-FRONTIER_DISTANCE)]
    
    ranges = lidar.getRangeImage()
    if not ranges:
        return []
    
    frontiers = []
    num_points = len(ranges)
    points_to_check = num_points // 2
    
    for i in range(points_to_check):
        angle = (i / points_to_check) * math.pi - math.pi/2
        dist = ranges[i]
        
        if dist > max_distance * 0.8:
            dx, dy = math.cos(angle) * FRONTIER_DISTANCE, math.sin(angle) * FRONTIER_DISTANCE
            fp = (position[0] + dx, position[1] + dy)
            if not any(distance(fp, ufp) < FRONTIER_DISTANCE * 0.5 for ufp in frontiers):
                frontiers.append(fp)
    
    return frontiers[:8]

def full_360_scan_lidar(position):
    if lidar is None:
        return []
    
    ranges = lidar.getRangeImage()
    if not ranges:
        return []
    
    frontiers = []
    num_points = len(ranges)
    
    for i in range(num_points):
        angle = (i / num_points) * 2 * math.pi
        if ranges[i] > FRONTIER_DISTANCE * 1.5:
            dx, dy = math.cos(angle) * FRONTIER_DISTANCE, math.sin(angle) * FRONTIER_DISTANCE
            fp = (position[0] + dx, position[1] + dy)
            if not any(distance(fp, existing) < FRONTIER_DISTANCE * 0.3 for existing in frontiers):
                frontiers.append(fp)
    
    return frontiers

def is_path_clear_lidar(start, target):
    """Fixed path clearance check"""
    if lidar is None:
        return True
    
    ranges = lidar.getRangeImage()
    if not ranges:
        return True
    
    num_points = len(ranges)
    
    # Get LiDAR specs
    try:
        max_range = lidar.getMaxRange()
    except:
        max_range = 5.0
    
    direction = math.atan2(target[1] - start[1], target[0] - start[0])
    
    # Check a wider cone (60 degrees instead of 30)
    for i in range(num_points):
        angle = (i / num_points) * 2 * math.pi
        angle_diff = abs(normalize_angle(angle - direction))
        
        if angle_diff < math.radians(60):  # Increased from 30 to 60 degrees
            val = ranges[i]
            
            # Ignore max range readings (clear path)
            if val >= max_range * 0.95:
                continue
            
            # Ignore very close readings (might be robot itself)
            if val < 0.2:
                continue
            
            # If there's something at a reasonable distance
            dist_to_target = distance(start, target)
            if 0.3 < val < dist_to_target * 0.7:  # Only block if obstacle is in the way
                print(f"    Path blocked: obstacle at {val:.2f}m at angle {math.degrees(angle_diff):.1f}°")
                return False
    
    print(f"    Path clear to target")
    return True

def check_for_door_lidar():
    if lidar is None:
        return False
    
    ranges = lidar.getRangeImage()
    if not ranges:
        return False
    
    num_points = len(ranges)
    center = ranges[num_points//4:3*num_points//4]
    
    if len(center) < 3:
        return False
    
    avg_center = sum(center) / len(center)
    left_avg = sum(ranges[:num_points//4]) / (num_points//4) if num_points//4 > 0 else 0
    right_avg = sum(ranges[3*num_points//4:]) / (num_points//4) if num_points//4 > 0 else 0
    
    return avg_center > 2.0 and (left_avg < 0.8 or right_avg < 0.8)

def navigate_to_position_lidar(target, start, max_attempts=5):
    print(f"  Navigating {distance(start, target):.2f} units")
    
    if distance(get_position(), start) > 0.5:
        if not drive_to_position_lidar(start):
            return False
    
    for attempt in range(max_attempts):
        print(f"    Attempt {attempt+1}/{max_attempts}")
        
        if not is_path_clear_lidar(get_position(), target):
            alt = find_alternative_path_lidar(get_position(), target)
            if alt and drive_to_position_lidar(alt):
                continue
            return False
        
        if not turn_until_facing_target(target, TURN_SPEED):
            continue
        
        if drive_to_position_lidar(target):
            return True
        
        backup_with_lidar()
        turn_to_find_path_lidar()
    
    return False

def find_alternative_path_lidar(current, target):
    if lidar is None:
        return None
    
    ranges = lidar.getRangeImage()
    if not ranges:
        return None
    
    best_angle, max_dist = None, 0
    num_points = len(ranges)
    
    for i in range(num_points):
        if ranges[i] > max_dist:
            max_dist = ranges[i]
            best_angle = (i / num_points) * 2 * math.pi
    
    if best_angle and max_dist > FRONTIER_DISTANCE:
        dx, dy = math.cos(best_angle) * FRONTIER_DISTANCE * 0.7, math.sin(best_angle) * FRONTIER_DISTANCE * 0.7
        return (current[0] + dx, current[1] + dy)
    return None

def drive_to_position_lidar(target):
    step, max_steps = 0, 1500
    stuck_counter, prev_dist = 0, float('inf')
    
    while step < max_steps:
        step += 1
        current = get_position()
        dist = distance(current, target)
        
        if dist < NODE_REACHED_THRESHOLD:
            stop()
            return True
        
        if check_lidar_obstacle():
            stop()
            backup_with_lidar()
            return False
        
        speed_factor = 1.0
        if lidar:
            ranges = lidar.getRangeImage()
            if ranges:
                front = ranges[len(ranges)//4:3*len(ranges)//4]
                if front:
                    min_front = min(front)
                    if min_front < 1.5:
                        speed_factor = max(0.3, min_front / 1.5)
        
        base_speed = MAX_SPEED * speed_factor if dist > 3.0 else NORMAL_SPEED * speed_factor
        
        left_wall, right_wall = get_wall_distances()
        correction = 0
        
        if left_wall and right_wall:
            wall_diff = right_wall - left_wall
            correction = wall_diff * 0.6
            if left_wall < LIDAR_SAFE_DISTANCE:
                correction = -1.0
            elif right_wall < LIDAR_SAFE_DISTANCE:
                correction = 1.0
        
        left_speed = max(0, min(MAX_SPEED, base_speed - correction))
        right_speed = max(0, min(MAX_SPEED, base_speed + correction))
        
        left_motor.setVelocity(left_speed)
        right_motor.setVelocity(right_speed)
        
        if abs(dist - prev_dist) < 0.02:
            stuck_counter += 1
            if stuck_counter > 50:
                stop()
                return False
        else:
            stuck_counter = 0
        
        prev_dist = dist
        robot.step(timestep)
    
    stop()
    return False

def backup_with_lidar():
    for _ in range(50):
        if check_lidar_obstacle():
            break
        left_motor.setVelocity(-NORMAL_SPEED)
        right_motor.setVelocity(-NORMAL_SPEED)
        robot.step(timestep)
    stop()

def turn_to_find_path_lidar():
    best_angle, max_dist = 0, 0
    ranges_history = []
    
    for step in range(60):
        left_motor.setVelocity(TURN_SPEED)
        right_motor.setVelocity(-TURN_SPEED)
        robot.step(timestep)
        
        if lidar:
            ranges = lidar.getRangeImage()
            if ranges:
                ranges_history.append((step, ranges))
    
    stop()
    
    for step, ranges in ranges_history:
        if ranges:
            avg = sum(ranges) / len(ranges)
            if avg > max_dist:
                max_dist = avg
                best_angle = (step / 60) * math.pi
    
    if best_angle > 0:
        turn_steps = int((best_angle / math.pi) * 60)
        for _ in range(turn_steps):
            left_motor.setVelocity(TURN_SPEED)
            right_motor.setVelocity(-TURN_SPEED)
            robot.step(timestep)
        stop()

# =============================================================================
# MAIN
# =============================================================================
print("="*60)
print("LIDAR-ENHANCED EXPLORATION NAVIGATION")
print("="*60)

if lidar is None:
    print("ERROR: LiDAR required for exploration!")
    stop()
    exit()

graph = explore()

if graph and len(graph.nodes) > 0:
    print(f"\nExploration complete! Graph has {len(graph.nodes)} nodes")
    
    doors = [n for n in graph.nodes.values() if isinstance(n, DoorNode)]
    waypoints = [n for n in graph.nodes.values() if n.node_type == "waypoint"]
    
    print(f"  - {len(doors)} doors")
    print(f"  - {len(waypoints)} waypoints")
    
    if doors:
        DESTINATION = doors[0].name
        print(f"\nNavigating to first discovered door: {DESTINATION}")
    elif len(graph.nodes) > 1:
        farthest = max(graph.nodes.values(), key=lambda n: distance(n.position, get_position()))
        DESTINATION = farthest.name
        print(f"\nNavigating to farthest node: {DESTINATION}")
    else:
        DESTINATION = "start"
    
    nearest, dist = find_nearest_node(graph)
    
    if nearest:
        path = astar(graph, nearest, DESTINATION)
        
        if path:
            print(f"Path: {' -> '.join(path)}\n")
            
            for i in range(len(path)-1):
                next_node = path[i+1]
                next_pos = graph.get_position(next_node)
                print(f"Going to: {next_node}")
                
                turn_until_facing_target(next_pos, TURN_SPEED)
                success = drive_to_position_lidar(next_pos)
                
                if not success:
                    print("Navigation failed!")
                    break
                
                if isinstance(graph.nodes[next_node], DoorNode) and next_node == DESTINATION:
                    handle_door_arrival(graph.nodes[next_node], True)
                
                for _ in range(30):
                    robot.step(timestep)
            
            print(f"\n✓ ARRIVED AT DESTINATION")
    
    stop()
else:
    print("ERROR: Exploration failed!")
    stop()