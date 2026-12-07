import sys
import os
import datetime
from math import ceil
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from ortools.constraint_solver import routing_enums_pb2, pywrapcp
from common.ors_client import get_ors_client
from common.geocoding import geocode_address
from common.validation import (
    find_skipped_nodes,
    parse_clock,
    validate_address,
    validate_coordinates,
    validate_square_matrix,
    validate_vehicle_count,
)
from common.visualization import show_interactive_map


SERVICE_TIME_MIN = 5  # Stop time for each destination, in minutes
MAX_MINUTES = 1440    # Planning horizon (one day)


def parse_time_window_line(line):
    parts = [p.strip() for p in line.strip().split('|')]
    address = parts[0]
    if len(parts) == 3:
        start_minutes = parse_clock(parts[1])
        end_minutes = parse_clock(parts[2])
        if start_minutes >= end_minutes:
            raise ValueError(
                f"Invalid time window range: {line.strip()}"
            )
    elif len(parts) == 1:
        start_minutes = 0
        end_minutes = MAX_MINUTES
    else:
        raise ValueError(
            f"Invalid format (expected 'Address | HH:MM | HH:MM'): {line.strip()}"
        )
    return address, start_minutes, end_minutes


def load_time_window_data(file_path):
    addresses = []
    time_windows = []
    with open(file_path, "r", encoding="utf-8") as f:
        for line in f:
            if line.strip():
                addr, start, end = parse_time_window_line(line)
                addresses.append(addr)
                time_windows.append((start, end))
    return addresses, time_windows


def get_time_matrix(client, coordinates):
    matrix = client.distance_matrix(
        locations=coordinates,
        profile='driving-car',
        metrics=['duration'],
        units='m'
    )
    return [[ceil(cell / 60) for cell in row] for row in matrix['durations']]


def solve_vrp_with_time_windows(
    time_matrix,
    time_windows,
    num_vehicles,
    depot_index,
    departure_minutes,
):
    size = len(time_matrix)
    manager = pywrapcp.RoutingIndexManager(size, num_vehicles, depot_index)
    routing = pywrapcp.RoutingModel(manager)

    def time_callback(from_index, to_index):
        from_node = manager.IndexToNode(from_index)
        to_node = manager.IndexToNode(to_index)
        service_time = SERVICE_TIME_MIN if from_node != depot_index else 0
        return int(time_matrix[from_node][to_node]) + service_time

    transit_callback_index = routing.RegisterTransitCallback(time_callback)
    routing.SetArcCostEvaluatorOfAllVehicles(transit_callback_index)

    routing.AddDimension(
        transit_callback_index,
        60,             # Slack
        MAX_MINUTES,    # Maximum total time
        False,          # We set the start time below
        "Time"
    )
    time_dimension = routing.GetDimensionOrDie("Time")

    for location_idx, (open_time, close_time) in enumerate(time_windows):
        index = manager.NodeToIndex(location_idx)
        time_dimension.CumulVar(index).SetRange(open_time, close_time)

    for vehicle_id in range(num_vehicles):
        start_index = routing.Start(vehicle_id)
        time_dimension.CumulVar(start_index).SetRange(
            departure_minutes,
            departure_minutes,
        )

    # Allow destinations to be skipped if they cannot be visited.
    for i in range(1, size):
        routing.AddDisjunction([manager.NodeToIndex(i)], 100000)

    search_parameters = pywrapcp.DefaultRoutingSearchParameters()
    search_parameters.first_solution_strategy = (
        routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC)
    search_parameters.local_search_metaheuristic = (
        routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH)
    search_parameters.time_limit.seconds = 30

    solution = routing.SolveWithParameters(search_parameters)
    if not solution:
        print("❌ No solution was found.")
        return []

    routes = []
    for vehicle_id in range(num_vehicles):
        index = routing.Start(vehicle_id)
        route = []
        while not routing.IsEnd(index):
            route.append(manager.IndexToNode(index))
            index = solution.Value(routing.NextVar(index))
        route.append(manager.IndexToNode(index))
        routes.append(route)
    return routes


def main():
    client = get_ors_client()

    print("🚚 How many vehicles will you use?")
    try:
        num_vehicles = validate_vehicle_count(input("> "))
    except ValueError as exc:
        print(f"Invalid input: {exc}")
        return

    print("🏭 Enter the depot address for all vehicles:")
    depot_address = input("> ")

    print("⏰ What time will the vehicles leave? (HH:MM)")
    try:
        departure_time_text = input("> ").strip()
        departure_minutes = parse_clock(departure_time_text)
    except ValueError as exc:
        print(f"Invalid input: {exc}")
        return

    print("📁 Reading 'time_windows.txt'...")
    try:
        data_path = os.path.join(
            os.path.dirname(os.path.dirname(__file__)),
            "time_window_vrp",
            "time_windows.txt",
        )
        addresses, time_windows = load_time_window_data(data_path)
        addresses = [validate_address(address) for address in addresses]
    except (FileNotFoundError, OSError, ValueError) as exc:
        print(f"Could not read the time window file: {exc}")
        return
    try:
        depot_address = validate_address(depot_address)
    except ValueError as exc:
        print(f"Invalid input: {exc}")
        return

    all_addresses = [depot_address] + addresses
    all_time_windows = [(departure_minutes, MAX_MINUTES)] + time_windows

    print("📍 Geocoding addresses...")
    coordinates = []
    for addr in all_addresses:
        coord = geocode_address(client, addr)
        if coord is None:
            print(f"⛔ Could not geocode: {addr}")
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

    print("🚚 Calculating routes...")
    routes = solve_vrp_with_time_windows(
        time_matrix,
        all_time_windows,
        num_vehicles,
        depot_index=0,
        departure_minutes=departure_minutes,
    )

    if not routes:
        return

    colors = ["blue", "green", "red", "purple", "orange", "darkred", "cadetblue", "black"]

    skipped_nodes = find_skipped_nodes(routes, len(all_addresses))
    if skipped_nodes:
        print("\n⚠️ Destinations not assigned:")
        for node in skipped_nodes:
            print(f" - {all_addresses[node]}")

    route_geometries = []
    route_locations = []
    route_coordinates = []
    route_names = []

    for i, route in enumerate(routes):
        if len(route) <= 2:
            print(f"\n🛻 Vehicle {i + 1}: No stops assigned.")
            continue

        print(f"\n🛻 Vehicle {i + 1} route:")
        for idx in route:
            addr = all_addresses[idx]
            window = all_time_windows[idx]
            print(f" - {addr} (⏰ {window[0] // 60:02d}:{window[0] % 60:02d} - {window[1] // 60:02d}:{window[1] % 60:02d})")

        coords = [coordinates[idx] for idx in route]
        try:
            response = client.directions(
                coords,
                profile='driving-car',
                format='geojson',
            )
            geometry = response['features'][0]['geometry']['coordinates']
        except Exception as exc:
            print(f"Could not get the geometry for Vehicle {i + 1}: {exc}")
            continue

        latlng = [[lat, lng] for lng, lat in geometry]
        route_geometries.append(latlng)
        route_locations.append([all_addresses[idx] for idx in route])
        route_coordinates.append(coords)
        route_names.append(f"Vehicle {i + 1}")

    show_interactive_map(
        routes=route_geometries,
        names=route_names,
        colors=colors,
        locations=route_locations,
        coordinates=route_coordinates
    )


if __name__ == "__main__":
    main()
