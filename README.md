# Routes Optimizer

An educational demo for route optimization with Python, OR-Tools, and
OpenRouteService.

## Features

- TSP with a fixed start and end.
- VRP with multiple vehicles.
- TSP with time windows.
- VRP with time windows.
- Geocoding and interactive maps with Folium.
- Basic data and matrix validation.
- Local tests with pytest.

## Requirements

- Python 3.10 or newer.
- An OpenRouteService API key.
- Internet access for geocoding and route calculation.

## Installation

```bash
python -m venv .venv
.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
```

Python 3.11 is recommended on Windows. OR-Tools uses native packages, so
Windows Application Control may block the program on some computers.

## Setup

1. Replace the `ORS_API_KEY` value with your key.
2. Do not publish or share the `.env` file.

You can get a key by creating an account on the OpenRouteService dashboard.
If you shared a key by accident, disable it and create a new one.

## Run

Run these commands from the repository root:

```bash
python tsp/main.py
python vrp/main.py
python time_window_tsp/main.py
python time_window_vrp/main.py
```

Example input files:

- `vrp/destinations.txt`
- `time_window_tsp/time_windows.txt`
- `time_window_vrp/time_windows.txt`

The program creates local HTML files with the maps.

## Input format

Write simple addresses one per line. Files with time windows use this format:

```text
Calle Mayor 10, Madrid | 12:00 | 14:00
Calle Atocha 45, Madrid
```

A line without times is available all day.

## Tests

Install the development dependencies and run pytest:

```bash
python -m pip install -r requirements-dev.txt
python -m pytest -q
```

## Limitations

Results depend on OpenRouteService and its API limits. The optimizer uses
distance or time matrices. Results can be approximate because the search has
a time limit.

- The search is limited to 30 seconds.
- The VRP with time windows can skip destinations it cannot visit. It prints
  the skipped destinations in the console.
- The current VRP does not use vehicle capacity.
- Routes are not guaranteed if traffic, road closures, or provider travel times
  change.
- Real API calls use your OpenRouteService quota.
