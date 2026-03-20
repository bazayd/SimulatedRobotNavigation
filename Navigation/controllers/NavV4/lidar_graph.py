"""
lidar_graph.py
--------------
Pipeline: LiDAR scans + GPS pose  →  Occupancy Grid  →  Skeleton  →  Adjacency Graph

Designed for use inside a Webots Python robot controller.
Requires: numpy, scipy, scikit-image, networkx, matplotlib (optional, for debug viz)

Usage (inside your Webots controller loop):
    mapper = IndoorMapper(resolution=0.05, map_size=20.0)
    # Each timestep:
    mapper.update(lidar_distances, lidar_angles_rad, gps_x, gps_y, heading_rad)
    # After exploration is done (or periodically):
    graph = mapper.build_graph()
    path  = mapper.shortest_path(graph, start_node, goal_node)
"""

import numpy as np
import networkx as nx
from scipy.ndimage import binary_dilation, label
from skimage.morphology import skeletonize, disk
from skimage.measure import label as sk_label
import warnings

warnings.filterwarnings("ignore")


# ─────────────────────────────────────────────
#  1.  OCCUPANCY GRID
# ─────────────────────────────────────────────

class OccupancyGrid:
    """
    2-D probabilistic occupancy grid using log-odds updates.

    Coordinate convention
    ---------------------
    World origin (0, 0) maps to grid cell (origin_row, origin_col).
    X  →  column axis (east)
    Y  →  row axis    (north)
    """

    LOG_ODD_FREE     = np.log(0.3 / 0.7)   # update when ray passes through
    LOG_ODD_OCCUPIED = np.log(0.9 / 0.1)   # update at ray endpoint (hit)
    LOG_ODD_MIN      = -5.0
    LOG_ODD_MAX      =  5.0
    PROB_THRESH      =  0.6                 # cell is "occupied" above this

    def __init__(self, resolution: float = 0.05, map_size: float = 20.0):
        """
        Parameters
        ----------
        resolution : metres per cell  (e.g. 0.05 = 5 cm)
        map_size   : total side length of the square map in metres
        """
        self.res  = resolution
        self.size = map_size
        self.n    = int(map_size / resolution)          # cells per side
        self.log_odds = np.zeros((self.n, self.n), dtype=np.float32)
        self.origin_r = self.n // 2                     # world (0,0) in grid
        self.origin_c = self.n // 2

    # ── coordinate helpers ──────────────────────────────────────────────────

    def world_to_cell(self, wx: float, wy: float):
        """World (x, y) metres  →  (row, col) integer grid indices."""
        col = int(self.origin_c + wx / self.res)
        row = int(self.origin_r - wy / self.res)        # Y flipped (screen coords)
        return row, col

    def cell_to_world(self, row: int, col: int):
        """Grid (row, col)  →  world (x, y) metres."""
        wx = (col - self.origin_c) * self.res
        wy = (self.origin_r - row) * self.res
        return wx, wy

    def in_bounds(self, row: int, col: int) -> bool:
        return 0 <= row < self.n and 0 <= col < self.n

    # ── Bresenham ray-cast ───────────────────────────────────────────────────

    def _bresenham(self, r0, c0, r1, c1):
        """Yield all grid cells along the line from (r0,c0) to (r1,c1)."""
        cells = []
        dr, dc = abs(r1 - r0), abs(c1 - c0)
        sr, sc = (1 if r0 < r1 else -1), (1 if c0 < c1 else -1)
        err = dr - dc
        r, c = r0, c0
        while True:
            cells.append((r, c))
            if r == r1 and c == c1:
                break
            e2 = 2 * err
            if e2 > -dc:
                err -= dc
                r   += sr
            if e2 < dr:
                err += dr
                c   += sc
        return cells

    # ── single scan update ───────────────────────────────────────────────────

    def update(self,
               distances:  np.ndarray,
               angles_rad: np.ndarray,
               robot_x:    float,
               robot_y:    float,
               heading:    float,
               max_range:  float = 8.0):
        """
        Integrate one LiDAR sweep into the log-odds grid.

        Parameters
        ----------
        distances  : (N,) array of range readings in metres
        angles_rad : (N,) array of beam angles relative to robot heading
        robot_x/y  : GPS position in world metres
        heading    : robot yaw in radians (east = 0, CCW positive)
        max_range  : ignore readings beyond this distance (likely noise)
        """
        r0, c0 = self.world_to_cell(robot_x, robot_y)

        for dist, ang in zip(distances, angles_rad):
            # absolute beam direction in world frame
            world_angle = heading + ang

            if dist >= max_range or dist <= 0.0:
                # no hit – mark ray as free up to max_range
                end_x = robot_x + max_range * np.cos(world_angle)
                end_y = robot_y + max_range * np.sin(world_angle)
                hit   = False
            else:
                end_x = robot_x + dist * np.cos(world_angle)
                end_y = robot_y + dist * np.sin(world_angle)
                hit   = True

            r1, c1 = self.world_to_cell(end_x, end_y)
            cells  = self._bresenham(r0, c0, r1, c1)

            # free cells (all but last)
            for r, c in cells[:-1]:
                if self.in_bounds(r, c):
                    self.log_odds[r, c] = np.clip(
                        self.log_odds[r, c] + self.LOG_ODD_FREE,
                        self.LOG_ODD_MIN, self.LOG_ODD_MAX)

            # occupied cell (endpoint)
            if hit and self.in_bounds(r1, c1):
                self.log_odds[r1, c1] = np.clip(
                    self.log_odds[r1, c1] + self.LOG_ODD_OCCUPIED,
                    self.LOG_ODD_MIN, self.LOG_ODD_MAX)

    # ── binary maps ─────────────────────────────────────────────────────────

    @property
    def occupied(self) -> np.ndarray:
        """Boolean mask: True where the cell is probably occupied."""
        prob = 1.0 / (1.0 + np.exp(-self.log_odds))
        return prob > self.PROB_THRESH

    @property
    def free(self) -> np.ndarray:
        """Boolean mask: True where the cell is probably free."""
        prob = 1.0 / (1.0 + np.exp(-self.log_odds))
        return prob < (1.0 - self.PROB_THRESH)


# ─────────────────────────────────────────────
#  2.  SKELETON EXTRACTOR
# ─────────────────────────────────────────────

class SkeletonExtractor:
    """
    Thin the free-space map to a 1-pixel skeleton, then extract
    topological nodes (junctions + endpoints) and their connections.
    """

    def __init__(self, min_branch_length: int = 5):
        """
        Parameters
        ----------
        min_branch_length : prune skeleton branches shorter than this (cells)
        """
        self.min_branch_length = min_branch_length

    # ── public API ───────────────────────────────────────────────────────────

    def extract(self, free_mask: np.ndarray):
        """
        Parameters
        ----------
        free_mask : boolean 2-D array from OccupancyGrid.free

        Returns
        -------
        skeleton  : boolean 2-D array (thinned free space)
        nodes     : list of (row, col) for junction/endpoint cells
        adj       : dict  node_index → list of neighbour node indices with
                    pixel-distance weights  {(r,c): [(idx, dist), ...]}
        """
        # inflate walls slightly so the skeleton stays away from obstacles
        inflated_free = self._inflate_free(free_mask)
        skeleton      = skeletonize(inflated_free)
        skeleton      = self._prune_short_branches(skeleton)

        nodes   = self._find_nodes(skeleton)
        adj     = self._trace_edges(skeleton, nodes)
        return skeleton, nodes, adj

    # ── internals ────────────────────────────────────────────────────────────

    @staticmethod
    def _inflate_free(free_mask: np.ndarray, radius: int = 2) -> np.ndarray:
        """Erode free space (= dilate walls) to keep skeleton away from walls."""
        occupied = ~free_mask
        grown    = binary_dilation(occupied, structure=disk(radius))
        return ~grown

    @staticmethod
    def _neighbor_count(skeleton: np.ndarray, r: int, c: int) -> int:
        """Count 8-connected skeleton neighbours of cell (r, c)."""
        patch = skeleton[max(0,r-1):r+2, max(0,c-1):c+2].copy()
        patch[1, 1] = False          # exclude self
        return int(patch.sum())

    def _find_nodes(self, skeleton: np.ndarray):
        """
        Return list of (row, col) for:
          - endpoints   : exactly 1 neighbour
          - junctions   : 3 or more neighbours
        """
        rows, cols = np.where(skeleton)
        nodes = []
        for r, c in zip(rows, cols):
            n = self._neighbor_count(skeleton, r, c)
            if n == 1 or n >= 3:
                nodes.append((int(r), int(c)))
        return nodes

    def _trace_edges(self, skeleton: np.ndarray, nodes):
        """
        Walk along skeleton branches between nodes.

        Returns a dict:
            node_pos → list of (neighbour_node_pos, pixel_length)
        """
        node_set = set(map(tuple, nodes))
        adj      = {n: [] for n in node_set}

        visited_edges = set()

        for start in nodes:
            # BFS / DFS trace from each node along the skeleton
            stack = [(start, start, 0)]   # (current, came_from, length)
            while stack:
                cur, prev, length = stack.pop()
                r, c = cur

                # 8-connected neighbours on the skeleton
                neighbours = [
                    (r+dr, c+dc)
                    for dr in [-1, 0, 1]
                    for dc in [-1, 0, 1]
                    if (dr != 0 or dc != 0)
                    and skeleton[r+dr, c+dc]
                    and (r+dr, c+dc) != prev
                ]

                for nb in neighbours:
                    step = np.sqrt((nb[0]-r)**2 + (nb[1]-c)**2)  # 1 or √2
                    new_len = length + step

                    if tuple(nb) in node_set:
                        # reached another node → record edge
                        edge = (min(start, nb), max(start, nb))
                        if edge not in visited_edges:
                            visited_edges.add(edge)
                            adj[start].append((nb, new_len))
                            adj[nb].append((start, new_len))
                    elif skeleton[nb]:
                        stack.append((nb, cur, new_len))

        return adj

    def _prune_short_branches(self, skeleton: np.ndarray) -> np.ndarray:
        """Remove dangling branches shorter than min_branch_length."""
        skel = skeleton.copy()
        changed = True
        while changed:
            changed = False
            rows, cols = np.where(skel)
            for r, c in zip(rows, cols):
                if self._neighbor_count(skel, r, c) == 1:
                    # trace this branch
                    branch = [(r, c)]
                    prev, cur = (r, c), (r, c)
                    for _ in range(self.min_branch_length):
                        nbs = [
                            (r2, c2)
                            for dr in [-1, 0, 1]
                            for dc in [-1, 0, 1]
                            if (dr != 0 or dc != 0)
                            for r2, c2 in [(cur[0]+dr, cur[1]+dc)]
                            if skel[r2, c2] and (r2, c2) != prev
                        ]
                        if not nbs:
                            break
                        prev, cur = cur, nbs[0]
                        branch.append(cur)
                        if self._neighbor_count(skel, cur[0], cur[1]) >= 3:
                            break   # hit a junction
                    else:
                        # branch too short → prune
                        for br, bc in branch:
                            skel[br, bc] = False
                        changed = True
        return skel


# ─────────────────────────────────────────────
#  3.  GRAPH BUILDER
# ─────────────────────────────────────────────

class GraphBuilder:
    """
    Converts skeleton adjacency dict into a NetworkX graph with
    world-coordinate node attributes and metre-distance edge weights.
    """

    def __init__(self, grid: OccupancyGrid):
        self.grid = grid

    def build(self, nodes, adj) -> nx.Graph:
        """
        Parameters
        ----------
        nodes : list of (row, col)
        adj   : dict from SkeletonExtractor.extract()

        Returns
        -------
        G : nx.Graph
            node attributes : x, y  (world metres)
            edge attributes : weight (metres), pixel_length
        """
        G = nx.Graph()

        # add nodes with world coords
        for i, (r, c) in enumerate(nodes):
            wx, wy = self.grid.cell_to_world(r, c)
            G.add_node(i, row=r, col=c, x=wx, y=wy)

        # index lookup
        pos_to_idx = {tuple(n): i for i, n in enumerate(nodes)}

        # add edges
        seen = set()
        for src_pos, neighbours in adj.items():
            src_idx = pos_to_idx.get(tuple(src_pos))
            if src_idx is None:
                continue
            for dst_pos, px_length in neighbours:
                dst_idx = pos_to_idx.get(tuple(dst_pos))
                if dst_idx is None:
                    continue
                edge = (min(src_idx, dst_idx), max(src_idx, dst_idx))
                if edge not in seen:
                    seen.add(edge)
                    world_dist = px_length * self.grid.res
                    G.add_edge(src_idx, dst_idx,
                               weight=world_dist,
                               pixel_length=px_length)

        # remove isolated nodes (no edges)
        isolates = list(nx.isolates(G))
        G.remove_nodes_from(isolates)

        return G


# ─────────────────────────────────────────────
#  4.  TOP-LEVEL MAPPER  (main interface)
# ─────────────────────────────────────────────

class IndoorMapper:
    """
    Convenience wrapper that owns the grid, extractor, and graph builder.

    Typical Webots controller usage
    --------------------------------
        mapper = IndoorMapper(resolution=0.05, map_size=20.0)

        # inside the simulation loop:
        distances, angles = read_lidar(lidar_device)
        x, y              = gps.getValues()[:2]
        heading           = imu.getRollPitchYaw()[2]   # or compass
        mapper.update(distances, angles, x, y, heading)

        # once exploration is done:
        G = mapper.build_graph()
        path = mapper.shortest_path(G, start=(0,0), goal=(3,4))
    """

    def __init__(self,
                 resolution:        float = 0.05,
                 map_size:          float = 20.0,
                 min_branch_length: int   = 5):
        self.grid      = OccupancyGrid(resolution, map_size)
        self.extractor = SkeletonExtractor(min_branch_length)
        self.builder   = GraphBuilder(self.grid)
        self._graph    = None

    # ── data ingestion ───────────────────────────────────────────────────────

    def update(self,
               distances:  np.ndarray,
               angles_rad: np.ndarray,
               robot_x:    float,
               robot_y:    float,
               heading:    float,
               max_range:  float = 8.0):
        """Feed one LiDAR scan into the occupancy grid."""
        self.grid.update(distances, angles_rad,
                         robot_x, robot_y, heading, max_range)

    # ── graph construction ───────────────────────────────────────────────────

    def build_graph(self) -> nx.Graph:
        """
        Run skeleton extraction and graph building on the current grid.
        Call this after sufficient exploration.

        Returns
        -------
        nx.Graph with node attributes (x, y) and edge attribute 'weight' (metres)
        """
        free_mask           = self.grid.free
        _, nodes, adj       = self.extractor.extract(free_mask)
        self._graph         = self.builder.build(nodes, adj)
        return self._graph

    # ── navigation ───────────────────────────────────────────────────────────

    def nearest_node(self, G: nx.Graph, wx: float, wy: float) -> int:
        """Return the graph node index closest to world position (wx, wy)."""
        best_idx  = None
        best_dist = float("inf")
        for idx, data in G.nodes(data=True):
            d = np.hypot(data["x"] - wx, data["y"] - wy)
            if d < best_dist:
                best_dist = d
                best_idx  = idx
        return best_idx

    def shortest_path(self,
                      G:     nx.Graph,
                      start: tuple,
                      goal:  tuple):
        """
        Compute shortest path between two world positions.

        Parameters
        ----------
        start, goal : (x, y) in world metres

        Returns
        -------
        path_nodes  : list of node indices  (empty if no path)
        path_coords : list of (x, y) world coords for each node
        total_dist  : total path length in metres
        """
        s_idx = self.nearest_node(G, *start)
        g_idx = self.nearest_node(G, *goal)

        try:
            path_nodes = nx.shortest_path(G, s_idx, g_idx, weight="weight")
        except nx.NetworkXNoPath:
            return [], [], float("inf")

        path_coords = [(G.nodes[n]["x"], G.nodes[n]["y"]) for n in path_nodes]
        total_dist  = nx.shortest_path_length(G, s_idx, g_idx, weight="weight")
        return path_nodes, path_coords, total_dist

    # ── debug visualisation ──────────────────────────────────────────────────

    def visualize(self, G: nx.Graph = None, save_path: str = None):
        """
        Draw occupancy grid + skeleton + graph overlay.
        Requires matplotlib.
        """
        try:
            import matplotlib.pyplot as plt
            import matplotlib.patches as mpatches
        except ImportError:
            print("matplotlib not available – skipping visualisation")
            return

        free_mask          = self.grid.free
        occupied_mask      = self.grid.occupied
        _, nodes, adj      = self.extractor.extract(free_mask)

        fig, axes = plt.subplots(1, 2, figsize=(14, 7))

        # left: occupancy grid
        display = np.ones((*occupied_mask.shape, 3))
        display[free_mask]     = [0.95, 0.95, 0.95]   # free  → light grey
        display[occupied_mask] = [0.15, 0.15, 0.15]   # wall  → dark
        axes[0].imshow(display, origin="upper")
        axes[0].set_title("Occupancy Grid")
        axes[0].axis("off")

        # right: graph overlay on free space
        axes[1].imshow(display, origin="upper")

        if G is not None and len(G.nodes) > 0:
            # draw edges
            for u, v in G.edges():
                ru, cu = G.nodes[u]["row"], G.nodes[u]["col"]
                rv, cv = G.nodes[v]["row"], G.nodes[v]["col"]
                axes[1].plot([cu, cv], [ru, rv], "b-", linewidth=1.0, alpha=0.7)
            # draw nodes
            rows = [G.nodes[n]["row"] for n in G.nodes]
            cols = [G.nodes[n]["col"] for n in G.nodes]
            axes[1].scatter(cols, rows, c="red", s=20, zorder=5)

        axes[1].set_title(f"Topological Graph  ({len(G.nodes) if G else 0} nodes)")
        axes[1].axis("off")

        plt.tight_layout()
        if save_path:
            plt.savefig(save_path, dpi=150)
            print(f"Saved visualisation to {save_path}")
        else:
            plt.show()


# ─────────────────────────────────────────────
#  5.  WEBOTS INTEGRATION SNIPPET
# ─────────────────────────────────────────────

WEBOTS_EXAMPLE = """
# ── paste this into your Webots robot controller ──────────────────────────

from controller import Robot, Lidar, GPS, InertialUnit
from lidar_graph import IndoorMapper
import numpy as np

TIME_STEP   = 32
EXPLORE_SEC = 60          # seconds of exploration before building graph

robot  = Robot()
lidar  = robot.getDevice("lidar")
gps    = robot.getDevice("gps")
imu    = robot.getDevice("inertial unit")

lidar.enable(TIME_STEP)
lidar.enablePointCloud()
gps.enable(TIME_STEP)
imu.enable(TIME_STEP)

mapper    = IndoorMapper(resolution=0.05, map_size=20.0)
graph     = None
elapsed   = 0.0

while robot.step(TIME_STEP) != -1:
    elapsed += TIME_STEP / 1000.0

    # ── read sensors ──────────────────────────────────────────────────────
    raw        = lidar.getRangeImage()                  # flat list of floats
    fov        = lidar.getFov()
    n_rays     = lidar.getHorizontalResolution()
    distances  = np.array(raw, dtype=np.float32)
    angles     = np.linspace(-fov/2, fov/2, n_rays)    # evenly-spaced beams

    pos        = gps.getValues()
    robot_x, robot_y = float(pos[0]), float(pos[1])
    heading    = float(imu.getRollPitchYaw()[2])        # yaw

    # ── update map ────────────────────────────────────────────────────────
    mapper.update(distances, angles, robot_x, robot_y, heading)

    # ── build graph once after exploration ───────────────────────────────
    if graph is None and elapsed >= EXPLORE_SEC:
        graph = mapper.build_graph()
        print(f"Graph built: {graph.number_of_nodes()} nodes, "
              f"{graph.number_of_edges()} edges")

        # example path query
        _, coords, dist = mapper.shortest_path(graph,
                                               start=(robot_x, robot_y),
                                               goal=(2.0, 3.0))
        print(f"Path to (2,3): {len(coords)} waypoints, {dist:.2f} m")

    # ... your navigation / motor control code here
"""

# ─────────────────────────────────────────────
#  6.  SELF-TEST  (run directly to verify)
# ─────────────────────────────────────────────

if __name__ == "__main__":
    print("Running self-test with synthetic LiDAR data ...")
    import time

    rng    = np.random.default_rng(42)
    mapper = IndoorMapper(resolution=0.05, map_size=20.0)

    # Simulate a robot driving a rough square, scanning walls
    waypoints = [
        (0.0,  0.0, 0.0),
        (2.0,  0.0, 0.0),
        (2.0,  2.0, np.pi/2),
        (0.0,  2.0, np.pi),
        (0.0,  0.0, -np.pi/2),
    ]

    N_RAYS  = 180
    ANGLES  = np.linspace(-np.pi/2, np.pi/2, N_RAYS)

    for (x, y, heading) in waypoints:
        for _ in range(10):       # 10 scans per waypoint
            # Fake wall distances: ~3 m ahead, noise on sides
            dists = 3.0 + rng.normal(0, 0.05, N_RAYS)
            dists = np.clip(dists, 0.1, 7.9).astype(np.float32)
            mapper.update(dists, ANGLES,
                          x + rng.normal(0, 0.02),
                          y + rng.normal(0, 0.02),
                          heading)

    t0 = time.perf_counter()
    G  = mapper.build_graph()
    dt = time.perf_counter() - t0

    print(f"  Grid size  : {mapper.grid.n} x {mapper.grid.n} cells")
    print(f"  Nodes      : {G.number_of_nodes()}")
    print(f"  Edges      : {G.number_of_edges()}")
    print(f"  Build time : {dt*1000:.1f} ms")

    if G.number_of_nodes() >= 2:
        node_list = list(G.nodes)
        n0, n1 = node_list[0], node_list[-1]
        x0, y0 = G.nodes[n0]["x"], G.nodes[n0]["y"]
        x1, y1 = G.nodes[n1]["x"], G.nodes[n1]["y"]
        _, coords, dist = mapper.shortest_path(G, (x0, y0), (x1, y1))
        print(f"  Test path  : {len(coords)} waypoints, {dist:.2f} m")
    else:
        print("  (not enough nodes to test pathfinding)")

    print("Self-test complete.")
    # mapper.visualize(G, save_path="graph_debug.png")  # uncomment if matplotlib available
