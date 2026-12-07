from collections.abc import Sequence
from typing import Any


def validate_vehicle_count(value: Any) -> int:
    """Validate and normalize a positive vehicle count."""
    try:
        count = int(value)
    except (TypeError, ValueError) as exc:
        raise ValueError("The number of vehicles must be an integer.") from exc
    if count < 1:
        raise ValueError("The number of vehicles must be greater than zero.")
    return count


def validate_address(address: Any) -> str:
    """Validate and normalize a non-empty address."""
    if not isinstance(address, str) or not address.strip():
        raise ValueError("The address cannot be empty.")
    return address.strip()


def validate_coordinates(coordinate_list: Sequence[Any]) -> bool:
    """Validate longitude/latitude coordinates and their ranges."""
    if not coordinate_list:
        raise ValueError("At least one coordinate is required.")
    for coordinate in coordinate_list:
        if (
            not isinstance(coordinate, (list, tuple))
            or len(coordinate) != 2
            or coordinate[0] is None
            or coordinate[1] is None
        ):
            return False
        try:
            longitude = float(coordinate[0])
            latitude = float(coordinate[1])
        except (TypeError, ValueError):
            return False
        if not (-180 <= longitude <= 180 and -90 <= latitude <= 90):
            return False
    return True


def validate_square_matrix(matrix: Any, expected_size: int | None = None) -> bool:
    """Validate a non-negative square matrix."""
    if not isinstance(matrix, (list, tuple)) or not matrix:
        return False
    size = len(matrix)
    if expected_size is not None and size != expected_size:
        return False
    for row in matrix:
        if not isinstance(row, (list, tuple)) or len(row) != size:
            return False
        for value in row:
            if value is None:
                return False
            try:
                numeric_value = float(value)
            except (TypeError, ValueError):
                return False
            if numeric_value < 0:
                return False
    return True


def parse_clock(value: str) -> int:
    """Parse an HH:MM string into minutes from midnight."""
    if not isinstance(value, str):
        raise ValueError("Time must use the HH:MM format.")
    try:
        hour, minute = (int(part) for part in value.strip().split(":"))
    except (TypeError, ValueError) as exc:
        raise ValueError("Time must use the HH:MM format.") from exc
    if hour < 0 or hour > 23 or minute < 0 or minute > 59:
        raise ValueError("Time must be between 00:00 and 23:59.")
    return hour * 60 + minute


def find_skipped_nodes(
    routes: Sequence[Sequence[int]],
    node_count: int,
) -> list[int]:
    """Return destination nodes not present in any generated route."""
    visited = {
        node
        for route in routes
        for node in route
    }
    return [
        node
        for node in range(1, node_count)
        if node not in visited
    ]
