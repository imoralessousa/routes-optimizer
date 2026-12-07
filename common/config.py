import os

from dotenv import load_dotenv


def load_api_key() -> str:
    """Load and validate the OpenRouteService API key."""
    load_dotenv()
    api_key = os.getenv("ORS_API_KEY")
    if not api_key:
        raise ValueError("ORS_API_KEY was not found in the .env file")
    return api_key
