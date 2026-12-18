import traci

from src.platoon_formation.formation_algorithm import (
    VehicleObservation,
    form_platoon
)

from src.platoon_formation.lane_analysis import (
    get_lane_directions,
    get_connection_directions
)

from src.scenario.vehicle_types import (
    classify_vehicle,
    HDV_UNCONNECTED
)


def collect_vehicle_observations(
    approach_edge,
    lane_directions,
    connection_directions
):
    observations_by_lane = {}

    vehicle_ids = traci.vehicle.getIDList()

    for vehicle_id in vehicle_ids:

        # Consideriamo solo i veicoli sull'approccio selezionato
        road_id = traci.vehicle.getRoadID(vehicle_id)

        if road_id != approach_edge:
            continue

        # Identifichiamo la corsia del veicolo
        vehicle_lane_id = traci.vehicle.getLaneID(vehicle_id)
        lane_index = traci.vehicle.getLaneIndex(vehicle_id)

        # Classifichiamo il veicolo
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

        # La direzione è nota solo per CAV e HDV connessi
        known_direction = None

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

        # Inseriamo il veicolo nel gruppo della sua corsia
        if vehicle_lane_id not in observations_by_lane:
            observations_by_lane[vehicle_lane_id] = []

        observations_by_lane[vehicle_lane_id].append(observation)

    return observations_by_lane


def run_simulation(
    config_file,
    net_file,
    approach_edge,
    target_directions,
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

        # Raccolta dei veicoli di tutte le corsie dell'approccio
        observations_by_lane = collect_vehicle_observations(
            approach_edge=approach_edge,
            lane_directions=lane_directions,
            connection_directions=connection_directions
        )

        results_by_lane = {}

        # Numero di corsie dell'approccio
        number_of_lanes = traci.edge.getLaneNumber(approach_edge)

        print("\n===================================")
        print(" CONTROLLO FORMAZIONE PLATOON")
        print("===================================")
        print(f"Istante: {snapshot_time} s")
        print(f"Approccio: {approach_edge}")

        # Elaborazione indipendente di ciascuna corsia
        for lane_index in range(number_of_lanes):

            lane_id = f"{approach_edge}_{lane_index}"

            # Direzione target assegnata a questa corsia
            target_direction = target_directions.get(lane_id)

            if target_direction is None:
                print(f"\nCorsia {lane_id}: nessuna direzione target assegnata.")
                continue

            vehicles = observations_by_lane.get(lane_id, [])

            print("\n-----------------------------------")
            print(f" CORSIA: {lane_id}")
            print("-----------------------------------")
            print(f"Direzione target: {target_direction}")
            print(f"Veicoli osservati: {len(vehicles)}")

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

            # Se la corsia non contiene veicoli, non c'è un platoon da formare
            if not vehicles:
                print("Nessun veicolo presente sulla corsia.")
                continue

            # Seed distinto e riproducibile per ogni corsia
            lane_seed = seed + lane_index

            result = form_platoon(
                vehicles=vehicles,
                target_direction=target_direction,
                p0=p0,
                q=q,
                seed=lane_seed
            )

            results_by_lane[lane_id] = result

            print("\nRisultato formazione:")
            print(f"Leader: {result.leader_id}")
            print(f"Veicoli inclusi: {result.platoon_ids}")

            print("\nDecisioni individuali:")

            for decision in result.decisions:
                print(
                    f"{decision.vehicle_id}: "
                    f"incluso={decision.included}, "
                    f"motivo={decision.reason}, "
                    f"probabilità={decision.probability}, "
                    f"estrazione={decision.random_draw}"
                )

        return results_by_lane

    finally:
        traci.close()