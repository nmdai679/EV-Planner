# EV-Planner

A Flask and Leaflet web application for planning electric vehicle (EV) routes across Vietnam with battery-aware charging station stops using A\* search, spatial indexing (`cKDTree`), and OSRM/Nominatim routing.

## Features
- Geocode origin and destination addresses in Vietnam via Nominatim.
- Search battery-feasible routes with `heapq`-based A\* (`solve_astar`) considering vehicle range, reserve threshold, and charging stops.
- Fast nearest-station and expressway/toll lookup using `scipy.spatial.cKDTree`.
- Interactive Leaflet map rendering with `folium` and `MarkerCluster`.

## Project Structure
```text
N2/
├── app.py           # Flask web server and Leaflet map interface
├── planner.py       # EVRoutePlanner, cKDTree spatial queries, OSRM/Nominatim client, A* solver
├── models.py        # Dataclasses (ChargingStation, TramThuPhi, DuongCaoToc, EVConfig, AStarNode)
├── data_loader.py   # Loaders for Vietnam charging stations, toll booths, and expressway JSON data
├── utils.py         # Distance and helper utilities
└── run.py           # Application entry point
```

## Setup & Run
1. Install Python dependencies:
   ```bash
   pip install -r requirements.txt
   ```
2. Run the app from the `N2` directory:
   ```bash
   python app.py
   ```
3. Open `http://127.0.0.1:5000` in your browser.
