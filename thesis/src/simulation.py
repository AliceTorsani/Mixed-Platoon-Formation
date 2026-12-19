import traci

from src.platoon_formation.formation_algorithm import (
    VehicleObservation,
    form_platoon
)

from src.platoon_formation.lane_analysis import (
    get_lane_directions,
    get_connection_directions,
    get_incoming_edges
)

from src.scenario.vehicle_types import (
    classify_vehicle,
    HDV_UNCONNECTED
)


def collect_vehicle_observations(
    approach_edges,
    lane_directions,
    connection_directions
):
    observations_by_approach = {}

    vehicle_ids = traci.vehicle.getIDList()

    for vehicle_id in vehicle_ids:

        road_id = traci.vehicle.getRoadID(vehicle_id)

        # Consideriamo solo i veicoli sugli approcci dell'intersezione
        if road_id not in approach_edges:
            continue

        vehicle_lane_id = traci.vehicle.getLaneID(vehicle_id)
        lane_index = traci.vehicle.getLaneIndex(vehicle_id)

        vehicle_type_id = traci.vehicle.getTypeID(vehicle_id)
        category = classify_vehicle(vehicle_type_id)

        # Distanza dalla linea di arresto
        lane_position = traci.vehicle.getLanePosition(vehicle_id)
        lane_length = traci.lane.getLength(vehicle_lane_id)
        distance_to_stop_line = lane_length - lane_position

        # Manovre consentite dalla corsia
        allowed_directions = lane_directions.get(
            vehicle_lane_id, frozenset()
        )

        known_direction = None

        # La direzione è nota solo per CAV e HDV connessi
        # La direzione effettiva non viene letta per gli HDV non connessi
        if category != HDV_UNCONNECTED:

            route = traci.vehicle.getRoute(vehicle_id)
            route_index = traci.vehicle.getRouteIndex(vehicle_id)

            if route_index + 1 >= len(route):
                raise ValueError(
                    f"Impossibile determinare la prossima edge "
                    f"per il veicolo {vehicle_id}"
                )

            next_edge = route[route_index + 1]

            connection_key = (
                road_id,
                lane_index,
                next_edge
            )

            known_direction = connection_directions.get(connection_key)

            if known_direction is None:
                raise ValueError(
                    f"Direzione non trovata per il veicolo {vehicle_id}. "
                    f"Chiave: {connection_key}"
                )

        observation = VehicleObservation(
            vehicle_id=vehicle_id,
            category=category,
            distance_to_stop_line=distance_to_stop_line,
            lane_id=vehicle_lane_id,
            known_direction=known_direction,
            allowed_directions=allowed_directions
        )

        # Raggruppamento prima per approccio e poi per corsia
        observations_by_approach.setdefault(road_id, {})
        observations_by_approach[road_id].setdefault(
            vehicle_lane_id, []
        )

        observations_by_approach[road_id][vehicle_lane_id].append(
            observation
        )

    return observations_by_approach


def run_simulation(
    config_file,
    net_file,
    target_directions,
    junction_id="junction",
    snapshot_time=12.0,
    p0=0.8,
    q=0.7,
    seed=42,
    sumo_binary="sumo"
):
    """
    Avvia SUMO, raccoglie i veicoli presenti
    sulla corsia selezionata e forma il platoon.
    """

    lane_directions = get_lane_directions(net_file)

    connection_directions = get_connection_directions(net_file)

    sumo_command = [
        sumo_binary,
        "-c",
        config_file
    ]

    traci.start(sumo_command)

    try:

        while traci.simulation.getTime() < snapshot_time:
            traci.simulationStep()

        # Individuazione automatica degli approcci
        approach_edges = get_incoming_edges(
            net_file,
            junction_id
        )

        # Raccolta dei veicoli di tutti gli approcci
        observations_by_approach = collect_vehicle_observations(
            approach_edges=approach_edges,
            lane_directions=lane_directions,
            connection_directions=connection_directions
        )

        results = {}

        print("\n===================================")
        print(" CONTROLLO FORMAZIONE PLATOON")
        print("===================================")
        print(f"Istante: {snapshot_time} s")
        print(f"Numero di approcci: {len(approach_edges)}")

        # Elaborazione di ogni approccio
        for approach_index, approach_edge in enumerate(approach_edges):

            print("\n===================================")
            print(f" APPROCCIO: {approach_edge}")
            print("===================================")

            results[approach_edge] = {}

            number_of_lanes = traci.edge.getLaneNumber(approach_edge)

            # Elaborazione di ogni corsia dell'approccio
            for lane_index in range(number_of_lanes):

                lane_id = f"{approach_edge}_{lane_index}"

                # Recuperiamo la direzione target della corsia
                target_direction = (
                    target_directions
                    .get(approach_edge, {})
                    .get(lane_id)
                )

                if target_direction is None:
                    print(
                        f"\nCorsia {lane_id}: "
                        "direzione target non configurata. Saltata."
                    )
                    continue

                vehicles = (
                    observations_by_approach
                    .get(approach_edge, {})
                    .get(lane_id, [])
                )

                print(f"\n--- Corsia: {lane_id} ---")
                print(f"Direzione target: {target_direction}")
                print(f"Veicoli osservati: {len(vehicles)}")

                # Ordinamento dalla linea di arresto verso l'esterno
                for vehicle in sorted(
                    vehicles,
                    key=lambda v: v.distance_to_stop_line
                ):
                    print(
                        f"{vehicle.vehicle_id}: "
                        f"tipo={vehicle.category}, "
                        f"distanza={vehicle.distance_to_stop_line:.2f} m, "
                        f"direzione_nota={vehicle.known_direction}"
                    )

                if not vehicles:
                    print("Nessun veicolo presente.")
                    continue

                # Seed riproducibile e differente per ogni corsia
                lane_seed = seed + approach_index * 1000 + lane_index

                # Formazione indipendente del platoon
                result = form_platoon(
                    vehicles=vehicles,
                    target_direction=target_direction,
                    p0=p0,
                    q=q,
                    seed=lane_seed
                )

                results[approach_edge][lane_id] = result

                print("\nRisultato formazione:")
                print(f"Leader: {result.leader_id}")
                print(f"Veicoli inclusi: {result.platoon_ids}")

                print("Decisioni individuali:")

                for decision in result.decisions:
                    print(
                        f"{decision.vehicle_id}: "
                        f"incluso={decision.included}, "
                        f"motivo={decision.reason}, "
                        f"probabilità={decision.probability}, "
                        f"estrazione={decision.random_draw}"
                    )

        return results

    finally:
        traci.close()