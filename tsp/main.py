import sys
import os
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from common.ors_client import get_ors_client
from common.geocoding import geocode_address
from common.validation import validate_address, validate_coordinates, validate_square_matrix
from common.visualization import show_interactive_map
from ortools.constraint_solver import routing_enums_pb2, pywrapcp


def get_addresses():
    print("🟢 Enter the starting address (A):")
    start = input("> ")

    print("\n🟡 Enter the final address (B):")
    end = input("> ")

    print("\n🔵 Enter stop addresses, one per line (press ENTER to finish):")
    middle = []
    while True:
        line = input("> ")
        if not line.strip():
            break
        middle.append(line.strip())

    return start, middle, end

def get_distance_matrix(client, locations):
    matrix = client.distance_matrix(
        locations=locations,
        profile='driving-car',
        metrics=['distance'],
        units='m'
    )
    return matrix['distances']

def solve_tsp(matrix):
    size = len(matrix)
    manager = pywrapcp.RoutingIndexManager(size, 1, [0], [size - 1])
    routing = pywrapcp.RoutingModel(manager)

    def distance_callback(from_index, to_index):
        from_node = manager.IndexToNode(from_index)
        to_node = manager.IndexToNode(to_index)
        return int(matrix[from_node][to_node])

    transit_callback_index = routing.RegisterTransitCallback(distance_callback)
    routing.SetArcCostEvaluatorOfAllVehicles(transit_callback_index)

    search_params = pywrapcp.DefaultRoutingSearchParameters()
    search_params.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC

    solution = routing.SolveWithParameters(search_params)

    if not solution:
        print("❌ No solution was found.")
        return

    index = routing.Start(0)
    route = []
    while not routing.IsEnd(index):
        route.append(manager.IndexToNode(index))
        index = solution.Value(routing.NextVar(index))
    route.append(manager.IndexToNode(index))

    return route

def get_full_route_geometry(client, coordinates):
    response = client.directions(coordinates, profile='driving-car', format='geojson')
    geometry = response['features'][0]['geometry']['coordinates']
    duration_sec = response['features'][0]['properties']['summary']['duration']
    duration_min = duration_sec / 60
    return [[lat, lng] for lng, lat in geometry], duration_min

def main():
    client = get_ors_client()
    start, middle, end = get_addresses()
    try:
        addresses = [validate_address(start)] + [
            validate_address(address) for address in middle
        ] + [validate_address(end)]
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

    print("🧮 Finding the best route...")
    route = solve_tsp(matrix)
    if not route:
        print("No valid route was found.")
        return

    ordered_addresses = [addresses[i] for i in route]
    ordered_coords = [coordinates[i] for i in route]

    print("\n✅ Best order for the addresses:")
    for step, addr in enumerate(ordered_addresses):
        label = (
            "A (Start)" if step == 0 else
            "B (End)" if step == len(ordered_addresses) - 1 else
            f"Stop {step}"
        )
        print(f" - {label}: {addr}")

    try:
        full_route, duration = get_full_route_geometry(client, ordered_coords)
    except Exception as exc:
        print(f"Could not get the route geometry: {exc}")
        return

    print(f"\n⏱️  Estimated duration: {duration:.1f} minutes")

    show_interactive_map(
        routes=[full_route],
        names=["TSP Route"],
        colors=["blue"],
        locations=[ordered_addresses],
        coordinates=[ordered_coords]
    )

if __name__ == "__main__":
    main()
