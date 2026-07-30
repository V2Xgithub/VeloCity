import sumolib
import numpy as np
from collections import defaultdict, deque
import sys
import os
import subprocess
import traci
import heapq
import math
import xml.etree.ElementTree as ET
import pickle
import time


# ---------------------------------------------------------------------------
# Route Writing
# ---------------------------------------------------------------------------

def write_optimized_routes(original_route_file, output_route_file,
                           agent_spawn_times, agent_first_speeds,
                           agent_depart_lanes=None, dt=0.5):
    """
    Updates the SUMO routes XML with the newly optimized departure times,
    departure speeds, and departure lane per vehicle.

    agent_spawn_times  – { veh_id: actual_spawn_step }
    agent_first_speeds – { veh_id: v_spawn }
    agent_depart_lanes – { veh_id: lane_index }
    """
    tree = ET.parse(original_route_file)
    root = tree.getroot()

    other_elements = [child for child in root if child.tag != 'vehicle']
    vehicles       = [child for child in root if child.tag == 'vehicle']

    vehicles.sort(key=lambda v: agent_spawn_times.get(v.get('id'), float('inf')))

    valid_vehicles = []

    for vehicle in vehicles:
        veh_id = vehicle.get('id')
        if veh_id not in agent_spawn_times:
            continue
        if agent_spawn_times[veh_id] > 10000:
            continue

        # Spawn-alignment fix: vehicle departs one step before plan[0] so it
        # physically reaches x_spawn by t_spawn * DT.
        optimized_depart_s = max(0.0, (agent_spawn_times[veh_id] - 1) * dt)
        vehicle.set('depart',          f"{optimized_depart_s:.2f}")
        vehicle.set('departSpeed',     str(float(agent_first_speeds.get(veh_id, 0))))
        vehicle.set('departPos',       '0')
        vehicle.set('insertionChecks', 'none')

        # ── pin vehicle to the planned departure lane ────────────────
        if agent_depart_lanes and veh_id in agent_depart_lanes:
            vehicle.set('departLane', str(agent_depart_lanes[veh_id]))

        valid_vehicles.append(vehicle)

    root[:] = other_elements + valid_vehicles
    tree.write(output_route_file, encoding='UTF-8', xml_declaration=True)
    print(f"Optimized routes written to {output_route_file}")
    sys.stdout.flush()


# ---------------------------------------------------------------------------
# Logging helpers
# ---------------------------------------------------------------------------

def build_planned_positions_log(all_plans, agent_trajectories):
    """
    Converts plans into a physical (px, py, v_int) log keyed by macro-step t.
    Schema: { agent_id: { t: (px, py, v_int) } }
    """
    planned_log = {}
    for agent_id, plan in all_plans.items():
        traj = agent_trajectories[agent_id]
        planned_log[agent_id] = {}

        x_spawn, v_spawn, t_spawn = plan[0]
        if t_spawn > 0:
            px, py = traj[0]
            planned_log[agent_id][t_spawn - 1] = (px, py, v_spawn)

        for x_cell, v_int, t in plan:
            px, py = traj[x_cell]
            planned_log[agent_id][t] = (px, py, v_int)

    return planned_log


# ---------------------------------------------------------------------------
# TraCI execution
# ---------------------------------------------------------------------------

def execute_sumo_simulation(sumocfg_file, traci_lookup,
                            planned_log=None,
                            edge_lane_map=None,
                            dt=0.5, sumo_step=0.5):  # sumo_step = dt for correct energy computation
    """
    Runs SUMO via TraCI, overriding vehicle behaviors with our MAPF plans.

    edge_lane_map – { agent_id: { edge_id: lane_idx } }
        Built once from the BFS lane sequence.  At each step the vehicle's
        actual SUMO road ID is used to look up the required lane.

    Returns sumo_log: { agent_id: { t: (x, y, speed_ms, fuel_mg_s, elec_wh_s) } }
    """
    print(f"Starting TraCI Execution (Control dt={dt}s, SUMO step={sumo_step}s)...")
    sys.stdout.flush()

    traci.start(["sumo", "-c", sumocfg_file,
                 "--step-length", str(sumo_step),
                 "--collision.action", "warn",
                 "--gui-settings-file", "../gui-settings.xml",
                 "--collision.check-junctions", "true",
                 "--device.emissions.probability", "1",
                 "--no-warnings", "true"])

    controlled_vehicles  = set()

    step              = 0
    sumo_steps_per_dt = int(round(dt / sumo_step))
    sumo_log          = defaultdict(dict)

    while traci.simulation.getMinExpectedNumber() > 0:
        active_vehicles = traci.vehicle.getIDList()

        # ── 0. POSITION SAMPLING (start of macro-step) ──────────────────
        for veh_id in active_vehicles:
            x, y         = traci.vehicle.getPosition(veh_id)
            speed_ms     = traci.vehicle.getSpeed(veh_id)
            fuel_mg_s    = traci.vehicle.getFuelConsumption(veh_id)
            elec_wh_s    = traci.vehicle.getElectricityConsumption(veh_id)
            sumo_log[veh_id][step] = (x, y, speed_ms, fuel_mg_s, elec_wh_s)

        # ── 1. BEHAVIOR INJECTION ────────────────────────────────────────
        for veh_id in active_vehicles:

            # Initialise newly spawned vehicles
            if veh_id not in controlled_vehicles:
                traci.vehicle.setSpeedMode(veh_id, 0)
                traci.vehicle.setLaneChangeMode(veh_id, 0)
                controlled_vehicles.add(veh_id)

            # ── Speed injection ──────────────────────────────────────────
            if veh_id in traci_lookup and step in traci_lookup[veh_id]:
                traci.vehicle.setSpeed(veh_id, float(traci_lookup[veh_id][step]))

            # ── Lane injection ──────────────────────────────────────────────────────
            if edge_lane_map and veh_id in edge_lane_map:
                try:
                    road_id = traci.vehicle.getRoadID(veh_id)
                    if not road_id.startswith(':'):  # skip internal junction lanes
                        required_lane = edge_lane_map[veh_id].get(road_id)
                        if required_lane is not None:
                            # Safety guard: the BFS guarantees validity, but single-lane
                            # roads the vehicle passes through transiently must be checked.
                            num_lanes = traci.edge.getLaneNumber(road_id)
                            if required_lane < num_lanes:
                                traci.vehicle.changeLane(veh_id, required_lane, 100.0)
                except Exception:
                    pass

        # ── 2. SIMULATION ADVANCE ────────────────────────────────────────
        for _ in range(sumo_steps_per_dt):
            traci.simulationStep()
            # Intercept vehicles that depart in fine sub-steps
            for veh_id in traci.simulation.getDepartedIDList():
                if veh_id not in controlled_vehicles:
                    traci.vehicle.setSpeedMode(veh_id, 0)
                    traci.vehicle.setLaneChangeMode(veh_id, 0)
                    controlled_vehicles.add(veh_id)

        step += 1

    traci.close()
    print("Simulation Complete. All vehicles reached their destinations.")
    sys.stdout.flush()
    return dict(sumo_log)


def format_plans_for_traci(all_plans):
    """
    Builds { agent_id: { t: v_int } } for O(1) speed lookups inside TraCI loop.

    At macro-step t_curr, inject v_next so SUMO moves the vehicle from
    x_curr → x_next during [t_curr, t_curr+1].
    """
    traci_lookup = {}
    for agent_id, plan in all_plans.items():
        traci_lookup[agent_id] = {}

        x_spawn, v_spawn, t_spawn = plan[0]
        if t_spawn > 0:
            traci_lookup[agent_id][t_spawn - 1] = v_spawn

        for i in range(len(plan) - 1):
            _x_curr, _v_curr, t_curr = plan[i]
            _x_next, v_next,  _t_next = plan[i + 1]
            traci_lookup[agent_id][t_curr] = v_next

    return traci_lookup


def build_edge_lane_map(agent_lane_info):
    """
    Returns { agent_id: { edge_id: lane_idx } }.
    """
    result = {}
    for agent_id, info in agent_lane_info.items():
        result[agent_id] = dict(zip(info['edge_ids'], info['lane_sequence']))
    return result


# ---------------------------------------------------------------------------
# Collision / reservation table
# ---------------------------------------------------------------------------

class PhysicalReservationTable:
    """
    Reserves physical space-time cells.
    Key insight: two vehicles collide iff they occupy the same physical cell
    at the same time step — only track (gx, gy, t).
    """
    def __init__(self, resolution=0.5, conflict_radius=1.25):
        self.res = resolution
        r_cells  = conflict_radius / resolution
        r_int    = int(math.ceil(r_cells))
        self._disk = tuple(
            (dx, dy)
            for dx in range(-r_int, r_int + 1)
            for dy in range(-r_int, r_int + 1)
            if dx * dx + dy * dy <= r_cells * r_cells
        )
        self.occupied:           defaultdict[int, set]  = defaultdict(set)
        self.occupied_per_agent: defaultdict[int, dict] = defaultdict(dict)

    def _cell(self, x, y):
        return int(x / self.res + 0.5), int(y / self.res + 0.5)

    def is_free(self, x, y, t) -> bool:
        return self._cell(x, y) not in self.occupied[t]

    def reserve(self, x, y, t, agent_id):
        gx, gy       = self._cell(x, y)
        t_set        = self.occupied[t]
        t_set_agent  = self.occupied_per_agent[t]
        for dx, dy in self._disk:
            t_set.add((gx + dx, gy + dy))
            t_set_agent[(gx + dx, gy + dy)] = agent_id

    def extract(self):
        times = sorted(self.occupied.keys())
        all_x, all_y = [], []
        for t in times:
            for gx, gy in self.occupied[t]:
                all_x.append(gx * self.res)
                all_y.append(gy * self.res)
        min_x, max_x = min(all_x), max(all_x)
        min_y, max_y = min(all_y), max(all_y)
        return times, self.occupied, (min_x, max_x, min_y, max_y)


# ---------------------------------------------------------------------------
# A* planner helpers
# ---------------------------------------------------------------------------

def is_move_safe(agent, x_curr, x_next, t_next, r_table, stride=4):
    """Checks the swept physical footprint using Sparse Checking (Stride)."""
    tail_idx = max(0, x_curr - agent.length + 1)
    hw = agent.width_m / 2.0

    indices_to_check = list(range(tail_idx, x_next + 1, stride))
    if indices_to_check[-1] != x_next:
        indices_to_check.append(x_next)

    for idx in indices_to_check:
        px, py = agent.traj_xs[idx], agent.traj_ys[idx]
        nx, ny = agent.traj_nx[idx], agent.traj_ny[idx]
        if not r_table.is_free(px + nx * hw, py + ny * hw, t_next): return False
        if not r_table.is_free(px - nx * hw, py - ny * hw, t_next): return False
    return True


def plan_tube_trajectory(agent, r_table, max_delay=120):
    goal_x    = len(agent.trajectory) - 1
    max_spawn = agent.spawn_time + max_delay
    WAITING   = -1

    start_key = (WAITING, 0, agent.spawn_time)
    h0        = math.ceil(goal_x / agent.max_speed) if agent.max_speed > 0 else 0
    open_set  = [(agent.spawn_time + h0, agent.spawn_time, WAITING, 0, start_key, None)]
    closed_set = set()
    came_from  = {}

    while open_set:
        f, t, x, v, current_key, parent_key = heapq.heappop(open_set)
        if current_key in closed_set:
            continue
        closed_set.add(current_key)
        if parent_key is not None:
            came_from[current_key] = parent_key

        if x == goal_x:
            path = [current_key]
            c = current_key
            while c in came_from:
                c = came_from[c]
                path.append(c)
            path.reverse()
            path = [(x2, v2, t2) for x2, v2, t2 in path if x2 != WAITING]
            return path, path[0][2]

        t_next = t + 1

        if x == WAITING:
            if t_next <= max_spawn:
                wkey = (WAITING, 0, t_next)
                if wkey not in closed_set:
                    h = math.ceil(goal_x / agent.max_speed) if agent.max_speed > 0 else 0
                    heapq.heappush(open_set, (t_next + h, t_next, WAITING, 0, wkey, current_key))

            for v_spawn in range(0, agent.max_speed + 1):
                x_spawn = min(v_spawn, goal_x)
                if not is_move_safe(agent, 0, x_spawn, t_next, r_table):
                    continue
                nkey = (x_spawn, v_spawn, t_next)
                if nkey not in closed_set:
                    h = math.ceil((goal_x - x_spawn) / agent.max_speed) if agent.max_speed > 0 else 0
                    heapq.heappush(open_set, (t_next + h, t_next, x_spawn, v_spawn, nkey, current_key))
        else:
            min_a = max(agent.min_acc, -v)
            max_a = min(agent.max_acc, agent.max_speed - v)

            for a in range(max_a, min_a - 1, -1):
                v_next = v + a
                x_next = min(x + v_next, goal_x)
                if not is_move_safe(agent, x, x_next, t_next, r_table):
                    continue
                nkey = (x_next, v_next, t_next)
                if nkey not in closed_set:
                    h = math.ceil((goal_x - x_next) / agent.max_speed) if agent.max_speed > 0 else 0
                    heapq.heappush(open_set, (t_next + h, t_next, x_next, v_next, nkey, current_key))

    return None, None


def commit_tube_plan(agent, plan, r_table):
    goal_x     = len(agent.trajectory) - 1
    trajectory = agent.trajectory
    hw         = agent.width_m / 2.0

    for i in range(len(plan) - 1):
        x_curr, _v_curr, _t_curr = plan[i]
        x_next, _v_next, t_next  = plan[i + 1]

        tail_idx       = max(0, x_curr - agent.length + 1)
        buffered_rear  = max(0,      tail_idx - REAR_BUFFER_CELLS)
        buffered_front = min(goal_x, x_next   + FRONT_BUFFER_CELLS)

        for idx in range(buffered_rear, buffered_front + 1):
            px, py = trajectory[idx]
            nx, ny = agent.traj_nx[idx], agent.traj_ny[idx]
            r_table.reserve(px,            py,            t_next, agent.id)
            r_table.reserve(px + nx * hw,  py + ny * hw,  t_next, agent.id)
            r_table.reserve(px - nx * hw,  py - ny * hw,  t_next, agent.id)

    final_x, _, final_t = plan[-1]
    final_tail     = max(0, final_x - agent.length + 1)
    buffered_rear  = max(0,      final_tail - REAR_BUFFER_CELLS)
    buffered_front = min(goal_x, final_x    + FRONT_BUFFER_CELLS)

    for idx in range(buffered_rear, buffered_front + 1):
        px, py = trajectory[idx]
        r_table.reserve(px, py, final_t, agent.id)


# ---------------------------------------------------------------------------
# Agent
# ---------------------------------------------------------------------------

class Agent:
    def __init__(self, agent_id, S_i, min_acc, max_acc, max_speed,
                 length_cells, spawn_time, trajectory, width_m=1.25):
        self.id        = agent_id
        self.S_i       = S_i
        self.min_acc   = min_acc
        self.max_acc   = max_acc
        self.max_speed = max_speed
        self.length    = length_cells
        self.spawn_time = spawn_time
        self.trajectory = trajectory
        self.traj_xs   = tuple(p[0] for p in trajectory)
        self.traj_ys   = tuple(p[1] for p in trajectory)
        self.width_m   = width_m

        self.traj_nx = []
        self.traj_ny = []
        for i in range(len(trajectory)):
            if i == 0 and len(trajectory) > 1:
                dx = trajectory[1][0] - trajectory[0][0]
                dy = trajectory[1][1] - trajectory[0][1]
            elif i == len(trajectory) - 1:
                dx = trajectory[-1][0] - trajectory[-2][0]
                dy = trajectory[-1][1] - trajectory[-2][1]
            else:
                dx = trajectory[i + 1][0] - trajectory[i - 1][0]
                dy = trajectory[i + 1][1] - trajectory[i - 1][1]
            norm = math.hypot(dx, dy)
            if norm == 0:
                self.traj_nx.append(0.0)
                self.traj_ny.append(0.0)
            else:
                self.traj_nx.append(-dy / norm)
                self.traj_ny.append(dx / norm)

    def __repr__(self):
        return (f"Agent({self.id} | v_max:{self.max_speed}, "
                f"acc:[{self.min_acc},{self.max_acc}], "
                f"len:{self.length}c, spawn_t:{self.spawn_time})")


# ---------------------------------------------------------------------------
# Demand ingestion
# ---------------------------------------------------------------------------

def ingest_sumo_demand(route_file, spatial_hasher, dt=0.5, ds=0.5):
    """Parses routes.rou.xml, discretizes kinematics, and constructs Agent objects."""
    print("Ingesting SUMO demand and discretizing kinematics...")
    tree = ET.parse(route_file)
    root = tree.getroot()

    vtypes = {}
    for vtype in root.findall('vType'):
        vtype_id     = vtype.get('id')
        length_m     = float(vtype.get('length',   5.0))
        max_speed_ms = float(vtype.get('maxSpeed', 15.0))
        accel_ms2    = float(vtype.get('accel',     2.6))
        decel_ms2    = float(vtype.get('decel',     4.5))

        vtypes[vtype_id] = {
            'max_speed': int(round(max_speed_ms)),
            'max_acc':   int(round(accel_ms2 / 2.0)),
            'min_acc':   int(round(-decel_ms2 / 2.0)),
            'length':    int(math.ceil(length_m / ds)),
        }

    default_type = {'max_speed': 13, 'max_acc': 1, 'min_acc': -2, 'length': 5}

    agents = []
    for vehicle in root.findall('vehicle'):
        veh_id   = vehicle.get('id')
        depart_s = float(vehicle.get('depart', 0.0))
        type_id  = vehicle.get('type', 'default')
        kinematics = vtypes.get(type_id, default_type)
        spawn_step = int(round(depart_s / dt))

        if veh_id not in spatial_hasher.agent_trajectories:
            print(f"  Warning: No valid trajectory generated for {veh_id}. Skipping.")
            sys.stdout.flush()
            continue
        trajectory = spatial_hasher.agent_trajectories[veh_id]

        depart_speed_str = vehicle.get('departSpeed', '0')
        if depart_speed_str == 'max':
            S_i = kinematics['max_speed']
        else:
            try:
                S_i = int(round(float(depart_speed_str)))
            except ValueError:
                S_i = 0

        agents.append(Agent(
            agent_id    = veh_id,
            S_i         = S_i,
            min_acc     = kinematics['min_acc'],
            max_acc     = kinematics['max_acc'],
            max_speed   = kinematics['max_speed'],
            length_cells= kinematics['length'],
            spawn_time  = spawn_step,
            trajectory  = trajectory,
        ))

    print(f"Successfully generated {len(agents)} discretely-quantized Agents.")
    sys.stdout.flush()
    return agents


# ---------------------------------------------------------------------------
# Route generation
# ---------------------------------------------------------------------------

def generate_city_routes(area: str = "custom", period: float = 2.0,
                         sim_length: float = 120.0, seed: int = 42):
    """Dynamically generates SUMO routes using randomTrips.py."""
    print("\n--- GENERATING CITY TRAFFIC ---")
    if 'SUMO_HOME' in os.environ:
        tools_path = os.path.join(os.environ['SUMO_HOME'], 'tools')
    else:
        sys.exit("Error: 'SUMO_HOME' environment variable is not set.")

    # Ensure output directory exists
    os.makedirs(f"../data/{area}/p{period}", exist_ok=True)

    command = [
        PY_INTERPRETER, os.path.join(tools_path, "randomTrips.py"),
        "-n", f"../data/{area}/map.net.xml",
        "-r", f"../data/{area}/p{period}/routes_seed_{seed}.rou.xml",
        "-o", f"../data/{area}/p{period}/trips_seed_{seed}.trips.xml",
        "-e", str(sim_length),
        "-p", str(period),
        "--fringe-factor", "10000",
        "--validate",
        "--additional-files", f"../data/{area}/vtypes.add.xml",
        "--trip-attributes", 'type="ev"',
        "--seed", str(seed),
    ]
    try:
        subprocess.run(command, check=True, stdout=subprocess.DEVNULL)
        print(f"Successfully generated routes to ../data/{area}/p{period}/routes_seed_{seed}.rou.xml")
        sys.stdout.flush()
    except subprocess.CalledProcessError as e:
        print(f"Error generating routes: {e}")
        sys.stdout.flush()
        sys.exit(1)


# ---------------------------------------------------------------------------
# SUMOSpatialHasher
# ---------------------------------------------------------------------------


class SUMOSpatialHasher:
    def __init__(self, net_file, route_file, resolution=0.5):
        print("Loading SUMO Network...")
        self.net = sumolib.net.readNet(net_file, withInternal=True)
        self.route_file = route_file
        self.resolution = resolution

        self.agent_trajectories = {}  # agent_id -> [(x,y), ...]
        self.agent_lane_info = {}  # agent_id -> dict
        self.conflict_map = {}

    def _find_valid_lane_sequence(self, edge_ids):
        """BFS over (edge_index, lane_index) to find a fully-connected lane assignment."""
        if not edge_ids:
            return []

        try:
            edges = [self.net.getEdge(eid) for eid in edge_ids]
        except Exception as exc:
            print(f"    Lane BFS: edge lookup failed - {exc}")
            return None

        n = len(edges)
        if n == 1:
            return [0]

        queue = deque()
        visited = {}

        for li in range(len(edges[0].getLanes())):
            s = (0, li)
            visited[s] = None
            queue.append(s)

        while queue:
            ei, li = queue.popleft()
            if ei >= n - 1:
                continue

            curr_lane = edges[ei].getLanes()[li]
            next_eid = edge_ids[ei + 1]

            for conn in curr_lane.getOutgoing():
                to_lane = conn.getToLane()
                if to_lane.getEdge().getID() == next_eid:
                    to_li = to_lane.getIndex()
                    ns = (ei + 1, to_li)
                    if ns not in visited:
                        visited[ns] = (ei, li)
                        queue.append(ns)

        goals = [(n - 1, li) for li in range(len(edges[n - 1].getLanes())) if (n - 1, li) in visited]
        if not goals:
            return None

        goal = min(goals, key=lambda s: s[1])
        path = []
        state = goal
        while state is not None:
            path.append(state[1])
            state = visited[state]
        path.reverse()
        return path

    def _get_continuous_route_shape_and_meta(self, edge_ids, lane_sequence):
        """
        Constructs the continuous physical shape of a route while tracking per-point metadata.
        """
        full_shape = []
        point_metadata = []

        for i, (eid, li) in enumerate(zip(edge_ids, lane_sequence)):
            current_lane = self.net.getEdge(eid).getLanes()[li]
            lane_shape = current_lane.getShape()

            # 1. Add normal lane points
            for pt in lane_shape:
                full_shape.append(pt)
                point_metadata.append((eid, li))

            # 2. Add the internal junction lane connecting to the next edge
            if i < len(edge_ids) - 1:
                next_eid = edge_ids[i + 1]
                next_li = lane_sequence[i + 1]

                via_shape = []
                for conn in current_lane.getOutgoing():
                    to_lane = conn.getToLane()
                    if (to_lane.getEdge().getID() == next_eid and
                            to_lane.getIndex() == next_li):
                        via_lane_id = conn.getViaLaneID()
                        if via_lane_id:
                            via_lane = self.net.getLane(via_lane_id)
                            via_shape = via_lane.getShape()
                        break

                if via_shape:
                    for pt in via_shape:
                        full_shape.append(pt)
                        point_metadata.append(None)  # None signifies internal junction cell

        return full_shape, point_metadata

    def _discretize_continuous_route(self, shape, point_metadata):
        """
        Walks along the continuous polyline.
        """
        discrete_points = []
        cell_metadata = []

        if not shape:
            return discrete_points, cell_metadata

        discrete_points.append(tuple(shape[0]))
        cell_metadata.append(point_metadata[0])
        dist_since_last = 0.0

        for i in range(len(shape) - 1):
            p0 = np.array(shape[i])
            p1 = np.array(shape[i + 1])
            meta = point_metadata[i]  # Metadata associated with the segment starting at p0

            seg_vec = p1 - p0
            seg_len = np.linalg.norm(seg_vec)

            if seg_len < 1e-9:
                continue

            seg_dir = seg_vec / seg_len
            next_emit = self.resolution - dist_since_last

            while next_emit <= seg_len:
                discrete_points.append(tuple(p0 + seg_dir * next_emit))
                cell_metadata.append(meta)
                next_emit += self.resolution

            # Carry the remainder into the next segment
            dist_since_last = seg_len - (next_emit - self.resolution)

        return discrete_points, cell_metadata

    def build_trajectories(self):
        print("Parsing Routes and Discretizing Trajectories (lane-aware)...")
        tree = ET.parse(self.route_file)
        root = tree.getroot()

        for vehicle in root.findall('vehicle'):
            veh_id = vehicle.get('id')
            route_elem = vehicle.find('route')
            if route_elem is None:
                continue

            edge_ids = route_elem.get('edges').split()

            # Step 1: Find valid lane sequence
            lane_seq = self._find_valid_lane_sequence(edge_ids)
            if lane_seq is None:
                print(f"  Warning: no feasible lane path for {veh_id}. Dropping.")
                continue

            # Step 2: Build flattened shape and metadata arrays
            shape, point_meta = self._get_continuous_route_shape_and_meta(edge_ids, lane_seq)

            # Step 3: Discretize the continuous polyline
            trajectory, cell_meta = self._discretize_continuous_route(shape, point_meta)

            if len(trajectory) < 2:
                print(f"  Warning: degenerate trajectory for {veh_id}. Dropping.")
                continue

            # Step 4: Store results
            self.agent_trajectories[veh_id] = trajectory
            self.agent_lane_info[veh_id] = {
                'edge_ids': edge_ids,
                'lane_sequence': lane_seq,
                'cell_metadata': cell_meta,
                'depart_lane': lane_seq[0],
            }

        print(f"Generated lane-aware trajectories for {len(self.agent_trajectories)} agents.")
        sys.stdout.flush()


# ---------------------------------------------------------------------------
# Metrics
# ---------------------------------------------------------------------------

def compute_network_metrics(tripinfo_file):
    """Parses SUMO's tripinfo XML to calculate macroscopic mobility / energy metrics."""
    print(f"Analyzing metrics from {tripinfo_file}...")
    if not os.path.exists(tripinfo_file):
        print("Error: Tripinfo file not found.")
        return {}

    sys.stdout.flush()

    tree = ET.parse(tripinfo_file)
    root = tree.getroot()

    travel_times, time_losses, route_lengths = [], [], []
    fuel_consumptions, elec_consumptions, arrival_times = [], [], []

    for trip in root.findall('tripinfo'):
        travel_times.append(float(trip.get('duration')))
        time_losses.append(float(trip.get('timeLoss')))
        route_lengths.append(float(trip.get('routeLength')))
        arrival_times.append(float(trip.get('arrival')))
        emissions = trip.find('emissions')
        if emissions is not None:
            fuel_consumptions.append(float(emissions.get('fuel_abs', 0)))
            elec_consumptions.append(float(emissions.get('electricity_abs', 0)))

    n = len(travel_times)
    if n == 0:
        return {}

    max_arrival    = max(arrival_times)
    throughput_vph = (n / max_arrival) * 3600 if max_arrival > 0 else 0

    return {
        "throughput_veh_per_hour"  : throughput_vph,
        "avg_travel_time_s"        : np.mean(travel_times),
        "avg_time_loss_s"          : np.mean(time_losses),
        "avg_route_length_m"       : np.mean(route_lengths),
        "total_fuel_consumed_mg"   : sum(fuel_consumptions),
        "total_elec_consumed_Wh"   : sum(elec_consumptions),
        "total_vehicles_arrived"   : n,
    }


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

if __name__ == "__main__":

    PY_INTERPRETER = "python3.8"

    # Generate the calculated values for each scenario
    tokyo_vals = [3600 / (250 * i) for i in range(1, 11)]
    manhattan_vals = [3600 / (1500 * i) for i in range(1, 11)]
    rome_vals = [3600 / (6000 * i) for i in range(1, 11)]
    bologna_vals = [3600 / (2500 * i) for i in range(1, 11)]

    # Initialize the flat list
    scenarios = []

    # Zip the sequences together and append tuples to the list
    for t, m, r, b in zip(tokyo_vals, manhattan_vals, rome_vals, bologna_vals):
        scenarios.append(("tokyo", t))
        scenarios.append(("manhattan", m))
        scenarios.append(("rome", r))
        scenarios.append(("bologna", b))


    scenarios.sort(key=lambda x: x[0])

    print(f"Total tuples: {len(scenarios)}")
    print(scenarios)

    SEEDS = [42, 101, 789, 987, 2026]

    for (area, period) in scenarios:

        for seed in SEEDS:

            print("*" * 80)
            print(f"Processing {area} with period {period} | Seed: {seed}...")
            sys.stdout.flush()

            net_file           = f"../data/{area}/map.net.xml"
            sumocfg_file       = f"../data/{area}/sim.sumocfg"
            original_route_file = f"../data/{area}/p{period}/routes_seed_{seed}.rou.xml"
            optimized_route_file = f"../data/{area}/p{period}/optimized_routes_seed_{seed}.rou.xml"

            generate_city_routes(area=area, period=period, sim_length=3600., seed=seed)
            print(f"Route generation complete.")

            DT = 0.5   # seconds per step
            DS = 0.5   # metres per cell
            FRONT_BUFFER_CELLS = int(2.5 / DS)
            REAR_BUFFER_CELLS  = int(2.5 / DS)

            print(f"=== Starting MAPF-SUMO Integration Pipeline for '{area}' with period '{period}' | seed '{seed}' ===")
            sys.stdout.flush()

            # ── Phase 1: Spatial Discretisation ────────────────────────────────────
            print("\n--- Phase 1: Spatial Discretization ---")
            hasher = SUMOSpatialHasher(
                net_file   = net_file,
                route_file = original_route_file,
                resolution = DS,
            )
            hasher.build_trajectories()
            sys.stdout.flush()

            # ── Phase 2: Demand Ingestion ───────────────────────────────────────────
            print("\n--- Phase 2: Kinematic Discretization ---")
            agents = ingest_sumo_demand(
                route_file     = original_route_file,
                spatial_hasher = hasher,
                dt = DT, ds = DS,
            )
            sys.stdout.flush()

            # ── Phase 3: Space-Time Planning ──────────────────────────────
            print("\n--- Phase 3: Space-Time Planning ---")
            r_table = PhysicalReservationTable()

            sys.stdout.flush()

            all_plans          = {}
            actual_spawn_times = {}
            successful_agents  = 0
            failed_agents      = 0
            planning_time      = []

            for agent in agents:
                print(f"Planning {agent.id}... ", end="", flush=True)
                t_start = time.time()
                plan, spawn_step = plan_tube_trajectory(agent=agent, r_table=r_table, max_delay=0)
                planning_time.append(time.time() - t_start)

                if plan:
                    all_plans[agent.id]          = plan
                    actual_spawn_times[agent.id] = spawn_step
                    commit_tube_plan(agent, plan, r_table)
                    delay_steps = spawn_step - agent.spawn_time
                    print(f"Success. (Arrival: t={plan[-1][2]}, Delay: {delay_steps * DT}s)")
                    successful_agents += 1
                else:
                    # Skip SUMO inconsistent generation
                    actual_spawn_times[agent.id] = agent.spawn_time + 10000
                    failed_agents += 1

                sys.stdout.flush()

            agent_first_speeds = {
                agent_id: plan[0][1]
                for agent_id, plan in all_plans.items()
            }

            print(f"Routing Complete: {successful_agents} succeeded, {failed_agents} failed.")
            print(f"Average planning time: {np.mean(planning_time):.4f}s | "
                  f"Min: {np.min(planning_time):.4f}s | Max: {np.max(planning_time):.4f}s")

            print("\nPlanning times (s):")
            for agent_id, t in zip(all_plans.keys(), planning_time):
                print(f"{t:.4f}")
            print()
            sys.stdout.flush()

            active_reservation_profile = {}
            if r_table.occupied:
                max_t = max(r_table.occupied.keys())
                for t in range(max_t + 1):
                    active_reservation_profile[t] = {
                        "active_entries": len(r_table.occupied[t]),
                    }

            reservation_metrics_dir = f"../data/{area}/results"
            os.makedirs(reservation_metrics_dir, exist_ok=True)
            metrics_pkl_path = os.path.join(reservation_metrics_dir,
                                            f"active_reservations_{area}_p{period}_seed_{seed}.pkl")
            with open(metrics_pkl_path, 'wb') as f:
                pickle.dump(active_reservation_profile, f)
            print(f"Reservation profile table metric recorded to {metrics_pkl_path}")

            planning_dir = f"../data/{area}/results"
            os.makedirs(planning_dir, exist_ok=True)
            planning_file = os.path.join(planning_dir, f"planning_{area}_p{period}_seed_{seed}.txt")

            with open(planning_file, "w") as f:
                f.write("agent_id,planning_time_s\n")
                for agent_id, t in zip(all_plans.keys(), planning_time):
                    f.write(f"{agent_id},{t:.4f}\n")

            # # Save reservation table
            # with open(f'../data/{area}/p{period}/reservation_table.pkl', 'wb') as f:
            #     pickle.dump(r_table, f)

            # ── Phase 4: SUMO Execution ─────────────────────────────────────────────
            if successful_agents > 0:
                print("\n--- Phase 4: SUMO Execution ---")
                sys.stdout.flush()

                # ── 4a. Collect per-vehicle departure lanes ─────────────────
                agent_depart_lanes = {
                    agent_id: hasher.agent_lane_info[agent_id]['depart_lane']
                    for agent_id in all_plans
                    if agent_id in hasher.agent_lane_info
                }

                # ── 4b. Write optimised route XML ────────────────────────────────
                write_optimized_routes(
                    original_route_file  = original_route_file,
                    output_route_file    = optimized_route_file,
                    agent_spawn_times    = actual_spawn_times,
                    agent_first_speeds   = agent_first_speeds,
                    agent_depart_lanes   = agent_depart_lanes,
                    dt                   = DT,
                )

                # ── 4c. Re-point sumocfg + add tripinfo output ───────────────────
                tree = ET.parse(sumocfg_file)
                root = tree.getroot()
                route_files_elem = root.find('input/route-files')
                if route_files_elem is not None:
                    route_files_elem.set('value', f"optimized_routes_seed_{seed}.rou.xml")

                output_elem = root.find('output')
                if output_elem is None:
                    output_elem = ET.SubElement(root, 'output')
                tripinfo_elem = output_elem.find('tripinfo-output')
                if tripinfo_elem is None:
                    tripinfo_elem = ET.SubElement(output_elem, 'tripinfo-output')
                tripinfo_elem.set('value', f"tripinfos_seed_{seed}.xml")

                optimized_sumocfg = f"../data/{area}/p{period}/optimized_sim_seed_{seed}.sumocfg"
                tree.write(optimized_sumocfg)

                # ── 4d. Format A* plans for O(1) TraCI speed lookups ────────────
                traci_lookup = format_plans_for_traci(all_plans)

                # ── 4e. Build lane-change schedule ─────────────────────────
                edge_lane_map = build_edge_lane_map(hasher.agent_lane_info)

                # ── 4f. Build planned-position log ──────────────────────────────
                planned_log = build_planned_positions_log(all_plans, hasher.agent_trajectories)

                # ── 4g. Run the simulation ───────────────────────────────────────
                sumo_log = execute_sumo_simulation(
                    sumocfg_file         = optimized_sumocfg,
                    traci_lookup         = traci_lookup,
                    planned_log          = planned_log,
                    edge_lane_map = edge_lane_map,
                    dt                   = DT,
                )

                # ── 4h. Assemble comparison log ──────────────────────────────────
                comparison_log = {}
                all_ids = set(planned_log) | set(sumo_log)
                for agent_id in all_ids:
                    p_agent = planned_log.get(agent_id, {})
                    s_agent = sumo_log.get(agent_id, {})
                    all_ts  = sorted(set(p_agent) | set(s_agent))
                    comparison_log[agent_id] = {
                        t: {
                            "planned": p_agent.get(t),
                            "sumo"   : s_agent.get(t),
                        }
                        for t in all_ts
                    }

                with open(f'../data/{area}/p{period}/comparison_log_seed_{seed}.pkl', 'wb') as f:
                    pickle.dump(comparison_log, f)
                print(f"Comparison log saved to ../data/{area}/p{period}/comparison_log_seed_{seed}.pkl")

                # ── Phase 5: Network Metrics ──────────────────────────────────────
                print("\n--- Phase 5: Network Performance Metrics ---")
                results = compute_network_metrics(f"../data/{area}/p{period}/tripinfos_seed_{seed}.xml")
                sys.stdout.flush()

                if results:
                    print(f"Total Vehicles Served: {results['total_vehicles_arrived']}")
                    print(f"Throughput:            {results['throughput_veh_per_hour']:.2f} veh/hr")
                    print(f"Average Travel Time:   {results['avg_travel_time_s']:.2f} s")
                    if results['total_fuel_consumed_mg'] > 0:
                        print(f"Total Fuel Consumed:   {results['total_fuel_consumed_mg'] / 1e6:.4f} kg")
                    if results['total_elec_consumed_Wh'] > 0:
                        print(f"Total Energy Consumed: {results['total_elec_consumed_Wh'] / 1000:.4f} kWh")
                    sys.stdout.flush()

                    # Write to file in results directory
                    results_dir = f"../data/{area}/results"
                    os.makedirs(results_dir, exist_ok=True)
                    results_file = os.path.join(results_dir, f"velocity_{area}_p{period}_seed_{seed}.txt")
                    with open(results_file, 'w') as f:
                        f.write(f"Total Vehicles Served: {results['total_vehicles_arrived']}\n")
                        f.write(f"Throughput:            {results['throughput_veh_per_hour']:.2f} veh/hr\n")
                        f.write(f"Average Travel Time:   {results['avg_travel_time_s']:.2f} s\n")
                        if results['total_fuel_consumed_mg'] > 0:
                            f.write(f"Total Fuel Consumed:   {results['total_fuel_consumed_mg'] / 1e6:.4f} kg\n")
                        if results['total_elec_consumed_Wh'] > 0:
                            f.write(f"Total Energy Consumed: {results['total_elec_consumed_Wh'] / 1000:.4f} kWh\n")

            else:
                print("\nNo valid plans generated. Aborting TraCI execution.")
                sys.stdout.flush()