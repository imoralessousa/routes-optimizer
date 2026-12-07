import sys
import os
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from common.ors_client import get_ors_client
from common.geocoding import geocode_address
from common.validation import validate_address, validate_coordinates, validate_square_matrix, validate_vehicle_count
from common.visualization import show_interactive_map
from ortools.constraint_solver import routing_enums_pb2, pywrapcp


def get_input_data():
    print("🚚 How many vehicles will you use?")
    try:
        n_vehicles = int(input("> "))
    except ValueError:
        print("❌ The number of vehicles must be an integer.")
        return None, None, None

    print("🏭 Enter the depot address (start and end for all vehicles):")
    depot = input("> ")

    print("\n📁 Reading addresses from 'destinations.txt'...")
    try:
        data_path = os.path.join(
            os.path.dirname(os.path.dirname(__file__)),
            "vrp",
            "destinations.txt",
        )
        with open(data_path, "r", encoding="utf-8") as f:
            locations = [line.strip() for line in f if line.strip()]
        print(f"✔️ Loaded {len(locations)} addresses.")
    except FileNotFoundError:
        print("❌ Could not find 'destinations.txt'. Make sure the file exists.")
        return None, None, None

    return n_vehicles, depot, locations


def get_distance_matrix(client, coordinates):
    matrix = client.distance_matrix(
        locations=coordinates,
        profile='driving-car',
        metrics=['distance'],
        units='m'
    )
    return matrix['distances']


def solve_vrp(matrix, n_vehicles, depot_index):
    size = len(matrix)
    manager = pywrapcp.RoutingIndexManager(size, n_vehicles, depot_index)
    routing = pywrapcp.RoutingModel(manager)

    def distance_callback(from_index, to_index):
        from_node = manager.IndexToNode(from_index)
        to_node = manager.IndexToNode(to_index)
        return int(matrix[from_node][to_node])

    transit_index = routing.RegisterTransitCallback(distance_callback)
    routing.SetArcCostEvaluatorOfAllVehicles(transit_index)

    routing.AddDimension(
        transit_index,
        0,                # No slack
        10_000_000,       # Large limit (10,000 km)
        True,             # Start at zero
        "Distance"
    )

    distance_dimension = routing.GetDimensionOrDie("Distance")

    distance_dimension.SetGlobalSpanCostCoefficient(100)

    search_params = pywrapcp.DefaultRoutingSearchParameters()
    search_params.first_solution_strategy = (
        routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
    )
    search_params.local_search_metaheuristic = (
        routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
    )
    search_params.time_limit.seconds = 30

    solution = routing.SolveWithParameters(search_params)
    if not solution:
        print("❌ No solution was found.")
        return []

    routes = []
    for vehicle_id in range(n_vehicles):
        index = routing.Start(vehicle_id)
        route = []
        while not routing.IsEnd(index):
            route.append(manager.IndexToNode(index))
            index = solution.Value(routing.NextVar(index))
        route.append(manager.IndexToNode(index))
        routes.append(route)

    return routes



def get_vehicle_routes_geometries(client, full_coords, routes):
    geometries = []
    durations = []
    distances_km = []

    for route in routes:
        coords = [full_coords[i] for i in route]
        try:
            response = client.directions(coords, profile='driving-car', format='geojson')
        except Exception as exc:
            print(f"Could not get the geometry for a route: {exc}")
            geometries.append([])
            durations.append(0)
            distances_km.append(0)
            continue
        
        features = response.get('features', [])
        if not features:
            print("❌ No route features were returned.")
            geometries.append([])
            durations.append(0)
            distances_km.append(0)
            continue
        
        properties = features[0].get('properties', {})
        summary = properties.get('summary', {})
        duration_sec = summary.get('duration', 0)
        distance_m = summary.get('distance', 0)
        
        geometry = features[0].get('geometry', {}).get('coordinates', [])
        latlng = [[lat, lng] for lng, lat in geometry] if geometry else []

        geometries.append(latlng)
        durations.append(duration_sec / 60 if duration_sec else 0)
        distances_km.append(distance_m / 1000 if distance_m else 0)

    return geometries, durations, distances_km


def main():
    client = get_ors_client()
    n_vehicles, depot, locs = get_input_data()
    if not all([n_vehicles, depot, locs]):
        return
    try:
        n_vehicles = validate_vehicle_count(n_vehicles)
        addresses = [validate_address(depot)] + [
            validate_address(address) for address in locs
        ]
    except ValueError as exc:
        print(f"Invalid input: {exc}")
        return

    print("\n📍 Geocoding addresses...")
    coordinates = []
    for addr in addresses:
        coord = geocode_address(client, addr)
        if coord is None:
            print("⛔ Stopping because an address could not be geocoded.")
            return
        coordinates.append(coord)
    if not validate_coordinates(coordinates):
        print("Invalid coordinates were returned.")
        return

    print("📐 Calculating the distance matrix...")
    try:
        matrix = get_distance_matrix(client, coordinates)
    except Exception as exc:
        print(f"Could not calculate the distance matrix: {exc}")
        return
    if not validate_square_matrix(matrix, len(coordinates)):
        print("The distance matrix has invalid or missing values.")
        return

    print("🚚 Calculating vehicle routes...")
    routes = solve_vrp(matrix, n_vehicles, depot_index=0)
    if not routes:
        print("No valid VRP solution was found.")
        return

    colors = ["blue", "green", "red", "purple", "orange", "darkred", "cadetblue", "black"]
    route_geoms, durations, distances_km = get_vehicle_routes_geometries(client, coordinates, routes)

    for i, (r, d, km) in enumerate(zip(routes, durations, distances_km)):
        print(f"\n🛻 Vehicle {i + 1} route (Duration: {d:.1f} min | Distance: {km:.2f} km):")
        for idx in r:
            print(f" - {addresses[idx]}")

    route_locations = []
    route_coordinates = []
    for route in routes:
        route_names = [addresses[idx] for idx in route]
        route_coords = [coordinates[idx] for idx in route]
        route_locations.append(route_names)
        route_coordinates.append(route_coords)

    show_interactive_map(
        routes=route_geoms,
        names=[f"Vehicle {i + 1}" for i in range(len(route_geoms))],
        colors=colors,
        locations=route_locations,
        coordinates=route_coordinates
    )

if __name__ == "__main__":
    main()
