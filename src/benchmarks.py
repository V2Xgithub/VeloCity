import os
import subprocess
import sys
import xml.etree.ElementTree as ET
import time
import sumolib
import shutil
from main import compute_network_metrics

class GridlockError(Exception):
    """Raised when SUMO aborts due to vehicle teleportation / severe congestion."""
    pass


def generate_priority_network(original_net, output_net):
    """
    Uses sumolib to find all traffic light junctions, then uses netconvert
    to strip them, leaving only priority rules.
    """
    original_net = os.path.normpath(original_net)
    output_net = os.path.normpath(output_net)

    print(f"  -> Converting {original_net} to priority-only network...")
    sys.stdout.flush()

    # 1. Identify all nodes controlled by traffic lights
    net = sumolib.net.readNet(original_net, withPrograms=False)
    tls_nodes = [node.getID() for node in net.getNodes() if "traffic_light" in node.getType()]

    if not tls_nodes:
        # If there are no traffic lights, just copy the file
        shutil.copy(original_net, output_net)
        return

    # 2. Run netconvert and explicitly unset those specific nodes
    command = [
        "netconvert",
        "-s", original_net,
        "--tls.unset", ",".join(tls_nodes),
        "-o", output_net
    ]

    try:
        subprocess.run(command, check=True, stdout=subprocess.DEVNULL)
    except subprocess.CalledProcessError as e:
        print(f"\n[!] Netconvert failed. Run this command manually to see the error:")
        print(" ".join(command))
        sys.stdout.flush()
        raise


def override_network_speeds(input_net, output_net, target_speed="13.0"):
    """
    Parses a SUMO network file and forces every lane to allow the target speed.
    This ensures headless benchmark vehicles are not artificially restricted
    by street signs, matching the TraCI SpeedMode=0 behavior.
    """
    print(f"  -> Elevating all street speed limits to {target_speed} m/s in {os.path.basename(output_net)}...")
    sys.stdout.flush()
    tree = ET.parse(input_net)
    root = tree.getroot()

    # Iterate through every lane (both standard roads and internal intersection paths)
    for lane in root.iter('lane'):
        if 'speed' in lane.attrib:
            lane.set('speed', str(target_speed))

    tree.write(output_net, encoding='UTF-8', xml_declaration=True)


def inject_car_following_model(original_route_file, output_route_file, cf_model, model_params=None):
    """
    Modifies the vType in the routes XML to use a specific car-following model
    and forces the vehicles to use SUMO's internal Electric Vehicle physics.
    """
    print(f"  -> Injecting {cf_model} (Electric) into {output_route_file}...")
    tree = ET.parse(original_route_file)
    root = tree.getroot()

    if model_params is None:
        model_params = {}

    # 1. Map all existing vTypes
    vtypes = {v.get('id'): v for v in root.findall('vType')}

    # 2. Check what type the generated vehicles actually use (likely 'ev')
    requested_types = set(veh.get('type') for veh in root.findall('vehicle') if veh.get('type') is not None)

    # 3. Inject the requested vType directly into the route XML if it's missing.
    # (Bypasses the need to load external vtypes.add.xml during headless execution)
    for t_id in requested_types:
        if t_id not in vtypes:
            new_vtype = ET.Element('vType', id=t_id, length='5.0', maxSpeed='13.0')
            root.insert(0, new_vtype)
            vtypes[t_id] = new_vtype

    # Default fallback
    if not vtypes:
        default_vtype = ET.Element('vType', id='default', length='5.0', maxSpeed='13.0')
        root.insert(0, default_vtype)
        vtypes['default'] = default_vtype

    # 4. Apply Car-Following AND Electric Vehicle Emission Models
    for vtype in vtypes.values():
        vtype.set('carFollowModel', cf_model)
        vtype.set('emissionClass', 'Energy/unknown')  # Forces EV Kinematics

        for key, value in model_params.items():
            vtype.set(key, str(value))

        if 'insertionChecks' in vtype.attrib:
            del vtype.attrib['insertionChecks']

    # Ensure vehicles use this vType and remove MAPF-specific forced depart speeds
    for vehicle in root.findall('vehicle'):
        if 'departSpeed' in vehicle.attrib:
            vehicle.set('departSpeed', 'max')
        if 'departPos' in vehicle.attrib:
            del vehicle.attrib['departPos']

    tree.write(output_route_file, encoding='UTF-8', xml_declaration=True)


def run_headless_sumo(net_file, route_file, tripinfo_file, max_teleports=0, time_to_teleport=300):
    """
    Executes SUMO headlessly. Aborts immediately if gridlock/teleportation occurs.
    """
    command = [
        "sumo",  # "sumo" for headless execution
        "-n", net_file,
        "-r", route_file,
        "--tripinfo-output", tripinfo_file,
        "--device.emissions.probability", "1",
        "--collision.action", "warn",
        "--step-length", "0.5",
        "--time-to-teleport", str(time_to_teleport), # Seconds at standstill before teleport
        "--max-num-teleports", str(max_teleports),   # Aborts sim instantly if teleports > max
        "--no-warnings", "true"
    ]

    t_start = time.time()
    try:
        # Capture stderr so we can verify why SUMO aborted
        subprocess.run(command, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
    except subprocess.CalledProcessError as e:
        # Check if the abort was caused by teleportation / gridlock
        if "teleport" in e.stderr.lower() or "maximum number of teleports" in e.stderr.lower():
            raise GridlockError(f"Gridlock detected (Vehicle teleported after waiting {time_to_teleport}s).")
        else:
            # If it failed for a syntax/XML error, print the real error and re-raise
            print(f"\n[!] SUMO crashed unexpectedly:\n{e.stderr}")
            raise

    t_end = time.time()
    return t_end - t_start


def run_benchmarks(area, period, seed, failed_benchmarks):
    print(f"=== Starting Autonomous Mobility Benchmarks for '{area}' with period '{period}'  | seed '{seed}' ===")

    data_dir = f"../data/{area}"
    original_net = os.path.join(data_dir, "map.net.xml")

    # New network files specifically for benchmarking
    base_net = os.path.join(data_dir, f"p{period}/benchmark_map.net.xml")
    priority_net = os.path.join(data_dir, f"p{period}/priority_map.net.xml")
    base_routes = os.path.join(data_dir, f"p{period}/optimized_routes_seed_{seed}.rou.xml")

    # 1. Prepare Base Network: Keep traffic lights, but normalize speeds to 13 m/s
    if not os.path.exists(base_net):
        override_network_speeds(original_net, base_net, target_speed="13.0")

    # 2. Prepare Priority Network: Strip traffic lights, then normalize speeds to 13 m/s
    if not os.path.exists(priority_net):
        generate_priority_network(original_net, priority_net)
        override_network_speeds(priority_net, priority_net, target_speed="13.0")

    # Define the benchmark configurations
    # Schema: (Name, Network File, Car-Following Model, Model Parameters)
    benchmarks = [
        ("1. Krauss [TLS]", base_net, "Krauss", {}),
        ("2. Krauss [Priority]", priority_net, "Krauss", {}),
        ("3. IDM [TLS]", base_net, "IDM", {"tau": 1.0, "stepping": 0.25}),
        ("4. IDM [Priority]", priority_net, "IDM", {"tau": 1.0, "stepping": 0.25}),
        ("5. EIDM [TLS]", base_net, "EIDM", {"tpreview": 4.0}),
        ("6. EIDM [Priority]", priority_net, "EIDM", {"tpreview": 4.0}),
        ("7. CACC [TLS]", base_net, "CACC", {"collisionAvoidanceOverride": 2.0}),
        ("8. CACC [Priority]", priority_net, "CACC", {"collisionAvoidanceOverride": 2.0})
    ]

    results = {}

    for name, net_file, cf_model, params in benchmarks:
        print(f"\nRunning Benchmark: {name}")

        if name in failed_benchmarks:
            print("  -> SKIPPED: Flagged as FAILED at a lower density or previous seed.")
            results[name] = {}
            continue

        # Setup distinct output files
        safe_name = name.split()[0].replace(".", "")
        route_out = os.path.join(data_dir, f"p{period}/optimized_routes_{safe_name}_seed_{seed}.rou.xml")
        tripinfo_out = os.path.join(data_dir, f"p{period}/tripinfo_{safe_name}_seed_{seed}.xml")

        # Prepare routes with the specific car-following model
        inject_car_following_model(base_routes, route_out, cf_model, params)

        # Execute
        print("  -> Simulating...")
        try:
            # You can lower time_to_teleport (e.g., to 180) if you don't want to wait
            # 5 simulated minutes before declaring gridlock.
            compute_time = run_headless_sumo(net_file, route_out, tripinfo_out, max_teleports=0, time_to_teleport=300)
            metrics = compute_network_metrics(tripinfo_out)
            metrics['compute_time_s'] = compute_time
            results[name] = metrics
        except GridlockError as e:
            print(f"  [!] ABORTED: {e}")
            print("  -> Flagging as FAILED / GRIDLOCK and proceeding to next benchmark.")
            failed_benchmarks.add(name)
            results[name] = {}

        sys.stdout.flush()

    # Print Comparison Table
    print("\n" + "=" * 105)
    print(f"{'Benchmark Model':<35} | {'Throughput (v/h)':<18} | {'Avg Travel Time (s)':<20} | {'Energy (kWh)':<15}")
    print("=" * 105)

    for name, metrics in results.items():
        if not metrics:
            print(f"{name:<35} | {'FAILED / DEADLOCK':<18} | {'N/A':<20} | {'N/A':<15}")
            continue

        throughput = f"{metrics.get('throughput_veh_per_hour', 0):.2f}"
        travel_time = f"{metrics.get('avg_travel_time_s', 0):.2f}"
        energy_kwh = f"{metrics.get('total_elec_consumed_Wh', 0) / 1000:.4f}"

        print(f"{name:<35} | {throughput:<18} | {travel_time:<20} | {energy_kwh:<15}")

    print("=" * 105)
    sys.stdout.flush()

    # Write to file in results directory
    results_dir = f"../data/{area}/results"
    os.makedirs(results_dir, exist_ok=True)
    results_file = os.path.join(results_dir, f"benchmarks_{area}_p{period}_seed_{seed}.txt")
    with open(results_file, 'w') as f:
        f.write(f"{'Benchmark Model':<35} | {'Throughput (v/h)':<18} | {'Avg Travel Time (s)':<20} | {'Energy (kWh)':<15}\n")
        f.write("=" * 105 + "\n")

        for name, metrics in results.items():
            if not metrics:
                f.write(f"{name:<35} | {'FAILED / DEADLOCK':<18} | {'N/A':<20} | {'N/A':<15}\n")
                continue

            throughput = f"{metrics.get('throughput_veh_per_hour', 0):.2f}"
            travel_time = f"{metrics.get('avg_travel_time_s', 0):.2f}"
            energy_kwh = f"{metrics.get('total_elec_consumed_Wh', 0) / 1000:.4f}"

            f.write(f"{name:<35} | {throughput:<18} | {travel_time:<20} | {energy_kwh:<15}\n")


if __name__ == "__main__":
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

    scenarios.sort(key=lambda x: (x[0], -x[1]))

    print(f"Total tuples: {len(scenarios)}")
    print(scenarios)

    SEEDS = [42, 101, 789, 987, 2026]

    failed_benchmarks_per_area = {area: set() for area in ["tokyo", "manhattan", "rome", "bologna"]}

    for (area, period) in scenarios:
        for seed in SEEDS:
            run_benchmarks(area=area, period=period, seed=seed, failed_benchmarks=failed_benchmarks_per_area[area])