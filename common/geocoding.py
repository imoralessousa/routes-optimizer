from typing import Any


def geocode_address(
    client: Any,
    address: str,
) -> list[float] | None:
    """Geocode an address and return its [longitude, latitude] coordinates."""
    try:
        geocode = client.pelias_search(text=address)
        coords = geocode['features'][0]['geometry']['coordinates']
        return coords  # [longitude, latitude]
    except (IndexError, KeyError, TypeError):
        print(f"Address not found: {address}")
        return None
    except Exception as exc:
        print(f"Could not geocode '{address}': {exc}")
        return None
