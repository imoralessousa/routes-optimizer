import sys
import os
from datetime import datetime, timedelta
from ortools.constraint_solver import routing_enums_pb2, pywrapcp

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))
from common.ors_client import get_ors_client
from common.geocoding import geocode_address
from common.validation import parse_clock, validate_address, validate_coordinates, validate_square_matrix
from common.visualization import show_interactive_map

SERVICE_TIME_MIN = 0  # Minutes


def read_time_window_addresses(filename):
    addresses = []
    windows = []
    with open(filename, 'r', encoding='utf-8') as f:
        for line in f:
            if not line.strip():
                continue
            parts = [p.strip() for p in line.strip().split('|')]
            addr = parts[0]
            if len(parts) == 3:
                minutes_start = parse_clock(parts[1])
                minutes_end = parse_clock(parts[2])
                if minutes_start >= minutes_end:
                    raise ValueError(
                        f"Invalid time window range: {line.strip()}"
                    )
            elif len(parts) == 1:
                minutes_start = 0
                minutes_end = 24 * 60
            else:
                raise ValueError(
                    f"Invalid format (expected 'Address | HH:MM | HH:MM'): {line.strip()}"
                )
            addresses.append(addr)
            windows.append((minutes_start, minutes_end))
    return addresses, windows

def get_time_matrix(client, coords):
    matrix = client.distance_matrix(
        locations=coords,
        profile='driving-car',
        metrics=['duration'],
        units='m'
    )
    return [[int(cell / 60) for cell in row] for row in matrix['durations']]

def solve_time_window_tsp(time_matrix, time_windows, start_time_min):
    size = len(time_matrix)
    manager = pywrapcp.RoutingIndexManager(size, 1, [0], [size - 1])
    routing = pywrapcp.RoutingModel(manager)

    def time_callback(from_index, to_index):
        from_node = manager.IndexToNode(from_index)
        to_node = manager.IndexToNode(to_index)
        return time_matrix[from_node][to_node] + SERVICE_TIME_MIN

    transit_callback_index = routing.RegisterTransitCallback(time_callback)
    routing.SetArcCostEvaluatorOfAllVehicles(transit_callback_index)

    routing.AddDimension(
        transit_callback_index,
        720,          # Maximum slack
        1440,         # Maximum time (24 hours)
        False,        # Do not set start time to zero
        "Time"
    )

    time_dimension = routing.GetDimensionOrDie("Time")

    start_index = routing.Start(0)
    time_dimension.CumulVar(start_index).SetValue(start_time_min)

    for location_idx, (start, end) in enumerate(time_windows):
        if location_idx == 0 or location_idx == len(time_windows) - 1:
            continue  # Do not set a window for the start or end
        index = manager.NodeToIndex(location_idx)
        time_dimension.CumulVar(index).SetRange(start, end)

    routing.AddVariableMinimizedByFinalizer(time_dimension.CumulVar(routing.Start(0)))
    routing.AddVariableMinimizedByFinalizer(time_dimension.CumulVar(routing.End(0)))

    search_params = pywrapcp.DefaultRoutingSearchParameters()
    search_params.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
    search_params.local_search_metaheuristic = routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
    search_params.time_limit.seconds = 30

    solution = routing.SolveWithParameters(search_params)

    if not solution:
        return None, None

    route = []
    arrival_times = []

    index = routing.Start(0)
    while not routing.IsEnd(index):
        node = manager.IndexToNode(index)
        route.append(node)
        time_var = time_dimension.CumulVar(index)
        arrival_times.append(solution.Value(time_var))
        index = solution.Value(routing.NextVar(index))

    # Add the final node.
    node = manager.IndexToNode(index)
    route.append(node)
    time_var = time_dimension.CumulVar(index)
    arrival_times.append(solution.Value(time_var))

    return route, arrival_times


def main():
    client = get_ors_client()

    print("📍 Starting address:")
    start_address = input("> ").strip()

    print("🏁 Final address:")
    end_address = input("> ").strip()

    print("⏰ What time does the route start? (HH:MM)")
    start_time_str = input("> ")
    try:
        start_address = validate_address(start_address)
        end_address = validate_address(end_address)
        start_min = parse_clock(start_time_str)
    except ValueError as exc:
        print(f"Invalid input: {exc}")
        return
    start_dt = datetime(2000, 1, 1) + timedelta(minutes=start_min)

    print("📁 Reading 'time_windows.txt'...")
    try:
        middle_addresses, middle_windows = read_time_window_addresses(
            os.path.join(
                os.path.dirname(os.path.dirname(__file__)),
                "time_window_tsp",
                "time_windows.txt",
            )
        )
        middle_addresses = [
            validate_address(address) for address in middle_addresses
        ]
    except (FileNotFoundError, OSError, ValueError) as exc:
        print(f"Could not read the time window file: {exc}")
        return

    addresses = [start_address] + middle_addresses + [end_address]
    time_windows = [(start_min, 24 * 60)] + middle_windows + [(start_min, 24 * 60)]

    print("📍 Geocoding addresses...")
    coordinates = []
    for addr in addresses:
        coord = geocode_address(client, addr)
        if coord is None:
            print(f"❌ Could not geocode: {addr}")
            return
        coordinates.append(coord)
    if not validate_coordinates(coordinates):
        print("Invalid coordinates were returned.")
        return

    print("🕒 Calculating the time matrix...")
    try:
        time_matrix = get_time_matrix(client, coordinates)
    except Exception as exc:
        print(f"Could not calculate the time matrix: {exc}")
        return
    if not validate_square_matrix(time_matrix, len(coordinates)):
        print("The time matrix has invalid or missing values.")
        return

    print("🧠 Solving the TSP with time windows...")
    route, arrival_times = solve_time_window_tsp(time_matrix, time_windows, start_min)

    if route is None:
        print("❌ No solution was found.")
        return

    print("\n✅ Best visit order:")
    ordered_addresses = []
    ordered_coords = []
    arrival_times_text = []

    for i, idx in enumerate(route):
        addr = addresses[idx]
        coord = coordinates[idx]
        arrival_dt = start_dt + timedelta(minutes=(arrival_times[i] - start_min))
        arrival_time_text = arrival_dt.strftime("%H:%M")

        if i == 0:
            label = f"📍 Start: {addr}"
        elif i == len(route) - 1:
            label = f"🏁 End: {addr}"
        else:
            label = f"🔹 Stop: {addr}"

        print(f" - {label} (🕒 {arrival_time_text})")
        ordered_addresses.append(addr)
        ordered_coords.append(coord)
        arrival_times_text.append(arrival_time_text)


    try:
        response = client.directions(
            ordered_coords,
            profile='driving-car',
            format='geojson',
        )
        geometry = response['features'][0]['geometry']['coordinates']
    except Exception as exc:
        print(f"Could not get the route geometry: {exc}")
        return
    folium_coords = [[lat, lng] for lng, lat in geometry]

    print("\n🗺️ Showing the interactive map...")

    show_interactive_map(
        routes=[folium_coords],
        names=["Route with time windows"],
        colors=["blue"],
        locations=[ordered_addresses],
        coordinates=[ordered_coords]
    )

if __name__ == "__main__":
    main()
