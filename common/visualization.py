import os
import webbrowser

import folium
from typing import Any


def show_interactive_map(
    routes: list[list[list[float]]],
    names: list[str],
    colors: list[str],
    locations: list[list[str]],
    coordinates: list[list[list[float]]],
    filename: str = "route_map.html",
) -> Any:
    """Create and open a map with routes and markers for each stop."""
    if not routes or not all(routes):
        print("No valid routes were provided for the map.")
        return

    map_view = folium.Map(location=routes[0][0], zoom_start=6)

    for i, route in enumerate(routes):
        folium.PolyLine(
            locations=route,
            color=colors[i % len(colors)],
            weight=4,
            opacity=0.8,
            tooltip=names[i]
        ).add_to(map_view)

        stop_names = locations[i]
        stop_coordinates = coordinates[i]

        for j, (stop_name, coordinate) in enumerate(
            zip(stop_names, stop_coordinates)
        ):
            marker_color = (
                "green" if j == 0 else
                "red" if j == len(stop_names) - 1 else
                'blue'
            )
            folium.Marker(
                location=[coordinate[1], coordinate[0]],
                tooltip=stop_name,
                popup=stop_name,
                icon=folium.Icon(color=marker_color)
            ).add_to(map_view)
            
    map_view.save(filename)
    webbrowser.open(f"file://{os.path.abspath(filename)}")
