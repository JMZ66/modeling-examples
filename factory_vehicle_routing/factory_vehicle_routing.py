import math
from typing import Dict, List, Tuple

import gurobipy as gp
from gurobipy import GRB


Location = Tuple[float, float]

def build_factory_data() -> Tuple[List[str], Dict[str, Location], Dict[str, Tuple[int, int]], Dict[str, int], Dict[str, int]]:
    """Create locations, time windows, service times, and demand for each work center."""
    locations: Dict[str, Location] = {
        "Depot": (0.0, 0.0),
        "AssemblyA": (2.0, 9.0),
        "AssemblyB": (-1.0, 7.5),
        "Welding": (4.5, 5.0),
        "PaintShop": (9.0, 6.0),
        "Warehouse": (-3.5, 4.0),
        "QA": (6.5, 1.5),
        "Packaging": (1.5, -2.5),
        "ColdStorage": (-4.0, -1.5),
    }

    # Time windows are in minutes from the beginning of the shift
    time_windows: Dict[str, Tuple[int, int]] = {
        "AssemblyA": (60, 210),
        "AssemblyB": (45, 180),
        "Welding": (150, 300),
        "PaintShop": (90, 270),
        "Warehouse": (30, 240),
        "QA": (180, 360),
        "Packaging": (210, 390),
        "ColdStorage": (195, 360),
    }

    # Service times (minutes spent on site for loading/unloading)
    service_times: Dict[str, int] = {
        "AssemblyA": 18,
        "AssemblyB": 15,
        "Welding": 20,
        "PaintShop": 22,
        "Warehouse": 25,
        "QA": 16,
        "Packaging": 18,
        "ColdStorage": 15,
    }

    # Material demand (e.g., pallets) required at each work center
    demand: Dict[str, int] = {
        "AssemblyA": 4,
        "AssemblyB": 3,
        "Welding": 2,
        "PaintShop": 5,
        "Warehouse": 6,
        "QA": 3,
        "Packaging": 4,
        "ColdStorage": 2,
    }

    nodes = list(locations.keys())
    return nodes, locations, time_windows, service_times, demand


def build_travel_times(locations: Dict[str, Location]) -> Dict[str, Dict[str, int]]:
    """Compute travel times (in minutes) between locations using Euclidean distance."""
    travel_times: Dict[str, Dict[str, int]] = {}
    for i, (xi, yi) in locations.items():
        travel_times[i] = {}
        for j, (xj, yj) in locations.items():
            if i == j:
                travel_times[i][j] = 0
            else:
                # Convert distance (in arbitrary units) to travel time in minutes
                distance = math.hypot(xi - xj, yi - yj)
                travel_times[i][j] = int(round(6 + 7.5 * distance))
    return travel_times


def optimize_vehicle_routes():
    nodes, locations, time_windows, service_times, demand = build_factory_data()
    travel_time = build_travel_times(locations)

    depot = "Depot"
    clients = [n for n in nodes if n != depot]

    vehicles = {
        "Truck-1": {"capacity": 12, "start": 0, "max_route": 420},
        "Truck-2": {"capacity": 10, "start": 0, "max_route": 390},
        "Truck-3": {"capacity": 8, "start": 30, "max_route": 360},
    }

    big_m_time = max(t for row in travel_time.values() for t in row.values()) + max(service_times.values()) + max(v["max_route"] for v in vehicles.values())

    model = gp.Model("FactoryVehicleRouting")

    x = model.addVars(
        ((k, i, j) for k in vehicles for i in nodes for j in nodes if i != j),
        vtype=GRB.BINARY,
        name="route",
    )

    y = model.addVars(((k, i) for k in vehicles for i in clients), vtype=GRB.BINARY, name="visitByVehicle")
    visit = model.addVars(clients, vtype=GRB.BINARY, name="served")
    miss = model.addVars(clients, vtype=GRB.BINARY, name="miss")
    lateness = model.addVars(clients, lb=0.0, name="lateness")

    arrival = model.addVars(((k, i) for k in vehicles for i in clients), lb=0.0, name="arrival")
    end_time = model.addVars(vehicles.keys(), lb=0.0, name="endTime")

    load = model.addVars(((k, i) for k in vehicles for i in clients), lb=0.0, name="remainingLoad")
    start_load = model.addVars(vehicles.keys(), lb=0.0, name="startLoad")
    vehicle_used = model.addVars(vehicles.keys(), vtype=GRB.BINARY, name="vehicleUsed")

    # Depot departure/return balance
    for k in vehicles:
        model.addConstr(gp.quicksum(x[k, depot, j] for j in clients) == vehicle_used[k], name=f"departOnce[{k}]")
        model.addConstr(gp.quicksum(x[k, i, depot] for i in clients) == vehicle_used[k], name=f"returnOnce[{k}]")

    # Flow conservation and linkage between x and y
    for k in vehicles:
        for i in clients:
            outgoing = gp.quicksum(x[k, i, j] for j in nodes if j != i)
            incoming = gp.quicksum(x[k, j, i] for j in nodes if j != i)
            model.addConstr(outgoing == y[k, i], name=f"outFlow[{k},{i}]")
            model.addConstr(incoming == y[k, i], name=f"inFlow[{k},{i}]")
            model.addConstr(y[k, i] <= vehicle_used[k], name=f"visitRequiresVehicle[{k},{i}]")

    # Each client is either served by exactly one vehicle or marked missed
    for i in clients:
        model.addConstr(gp.quicksum(y[k, i] for k in vehicles) == visit[i], name=f"uniqueServe[{i}]")
        model.addConstr(visit[i] + miss[i] == 1, name=f"visitOrMiss[{i}]")

    # Time window constraints
    for k in vehicles:
        start_time = vehicles[k]["start"]
        for i in clients:
            window_start, window_end = time_windows[i]
            model.addConstr(arrival[k, i] >= window_start * y[k, i], name=f"arrivalLower[{k},{i}]")
            model.addConstr(
                arrival[k, i] <= window_end + lateness[i] + big_m_time * (1 - y[k, i]),
                name=f"arrivalUpper[{k},{i}]",
            )

        # End of route must respect driver shift
        model.addConstr(end_time[k] <= start_time + vehicles[k]["max_route"], name=f"shiftLimit[{k}]")
        model.addConstr(end_time[k] >= start_time * vehicle_used[k], name=f"endAfterStart[{k}]")

    # Propagate arrival times along arcs
    for k in vehicles:
        start_time = vehicles[k]["start"]
        for j in clients:
            travel = travel_time[depot][j]
            model.addConstr(
                arrival[k, j] >= start_time + travel - big_m_time * (1 - x[k, depot, j]),
                name=f"departDepot[{k},{j}]",
            )
        for i in clients:
            for j in clients:
                if i == j:
                    continue
                travel = travel_time[i][j]
                service = service_times[i]
                model.addConstr(
                    arrival[k, j]
                    >= arrival[k, i]
                    + service
                    + travel
                    - big_m_time * (1 - x[k, i, j]),
                    name=f"seqTime[{k},{i},{j}]",
                )
            # Update end time on return to depot
            travel_back = travel_time[i][depot]
            model.addConstr(
                end_time[k]
                >= arrival[k, i]
                + service_times[i]
                + travel_back
                - big_m_time * (1 - x[k, i, depot]),
                name=f"returnTime[{k},{i}]",
            )

    # Load propagation and capacity limits
    for k, vehicle in vehicles.items():
        capacity = vehicle["capacity"]
        model.addConstr(start_load[k] <= capacity * vehicle_used[k], name=f"startLoadCap[{k}]")
        for i in clients:
            model.addConstr(load[k, i] <= capacity * y[k, i], name=f"loadZero[{k},{i}]")

        for j in clients:
            demand_j = demand[j]
            model.addConstr(
                load[k, j]
                >= start_load[k]
                - demand_j
                - capacity * (1 - x[k, depot, j]),
                name=f"loadFromDepotLB[{k},{j}]",
            )
            model.addConstr(
                load[k, j]
                <= start_load[k]
                - demand_j
                + capacity * (1 - x[k, depot, j]),
                name=f"loadFromDepotUB[{k},{j}]",
            )

        for i in clients:
            for j in clients:
                if i == j:
                    continue
                demand_j = demand[j]
                capacity = vehicles[k]["capacity"]
                model.addConstr(
                    load[k, j]
                    >= load[k, i]
                    - demand_j
                    - capacity * (1 - x[k, i, j]),
                    name=f"loadSeqLB[{k},{i},{j}]",
                )
                model.addConstr(
                    load[k, j]
                    <= load[k, i]
                    - demand_j
                    + capacity * (1 - x[k, i, j]),
                    name=f"loadSeqUB[{k},{i},{j}]",
                )

    travel_cost = gp.quicksum(travel_time[i][j] * x[k, i, j] for k in vehicles for i in nodes for j in nodes if i != j)
    late_penalty = 6.0
    miss_penalty = 750.0
    vehicle_penalty = 120.0

    model.setObjective(
        travel_cost
        + late_penalty * gp.quicksum(lateness[i] for i in clients)
        + miss_penalty * gp.quicksum(miss[i] for i in clients)
        + vehicle_penalty * gp.quicksum(vehicle_used[k] for k in vehicles),
        GRB.MINIMIZE,
    )

    model.optimize()

    if model.status != GRB.OPTIMAL:
        raise RuntimeError("Optimization did not find an optimal solution.")

    print("Objective value:", model.ObjVal)
    print()

    served_clients = [i for i in clients if visit[i].X > 0.5]
    missed_clients = [i for i in clients if miss[i].X > 0.5]

    for k in vehicles:
        if vehicle_used[k].X < 0.5:
            continue
        print(f"=== {k} route ===")
        route = [depot]
        next_node = None
        current = depot
        total_load = start_load[k].X
        print(f"Start load: {total_load:.2f} pallets")

        while True:
            for j in nodes:
                if j == current:
                    continue
                if (k, current, j) in x and x[k, current, j].X > 0.5:
                    next_node = j
                    break
            if next_node is None or next_node == depot:
                break
            arrival_time = arrival[k, next_node].X
            remaining = load[k, next_node].X
            print(
                f" -> Visit {next_node:12s} at t={arrival_time:5.1f} min, "
                f"deliver {demand[next_node]} pallets, remaining load {remaining:4.1f}"
            )
            current = next_node
            next_node = None
        print(f"Return to depot by t={end_time[k].X:.1f} min")
        print()

    if missed_clients:
        print("Unserved work centers (penalized):", ", ".join(missed_clients))
    else:
        print("All work centers scheduled for service.")

    print("\nLateness summary (minutes beyond window end):")
    for i in clients:
        if lateness[i].X > 1e-6:
            print(f" - {i:12s}: {lateness[i].X:.1f}")


if __name__ == "__main__":
    optimize_vehicle_routes()
