# Route graphs

This folder contains Nav2 Route Server / route graph files used by the main
control panel and `route_runner.py`.

- `active.geojson` — active route graph. It is empty in a fresh clone; create
  and save your own route from the GUI route tool.
- `placeholder.geojson` — neutral placeholder graph.
- `empty.geojson` — empty FeatureCollection.

Additional `routes/` files at the repository root hold saved mission routes
and example graphs. No location-specific route data is included.
