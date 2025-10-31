# Factory Vehicle Routing Example

This example demonstrates how to build a richer factory shuttle routing model with Gurobi. The
problem features multiple heterogeneous trucks, time windows, on-site service times, vehicle
capacity tracking, and penalties for late or missed deliveries.

## Scenario
A factory must deliver materials from a central depot to eight production work centers during a
single shift. Each location has:

- A delivery time window when material handling crews are available.
- A service duration representing loading/unloading time at the dock.
- A pallet demand that consumes vehicle capacity.

Three trucks with different capacities and shift lengths are available. Routes must start and end at
the depot. Vehicles can be left unused, but activating them incurs a fixed cost.

## Model Highlights
- **Routing decisions**: Binary variables decide which arcs each truck travels.
- **Time feasibility**: Big-M constraints propagate arrival times, enforcing time windows and shift
  length limits. Late arrivals are allowed but penalized.
- **Capacity propagation**: Continuous variables track remaining pallet load after each stop,
  ensuring the total delivered demand never exceeds truck capacity.
- **Optional service**: Work centers may be skipped at a high penalty, allowing the model to trade
  feasibility against lateness and fleet usage.

## Running the example
1. Ensure a functional Gurobi license and install `gurobipy`.
2. Execute the script:
   ```bash
   python factory_vehicle_routing.py
   ```
3. The solver output lists which trucks are used, their ordered stops with arrival times and
   remaining loads, and any locations left unserved or served late.

Feel free to tailor the data dictionaries in the script—such as time windows, demands, penalties,
or vehicle settings—to match your own plant logistics scenario.
