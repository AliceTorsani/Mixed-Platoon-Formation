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
    target_lane_id,
    lane_directions,
    connection_directions
):
    """
    Raccoglie esclusivamente i veicoli presenti
    sulla corsia selezionata dell'approccio.

    I veicoli appartenenti alle altre corsie
    vengono ignorati.
    """

    observations = []

    vehicle_ids = traci.vehicle.getIDList()

    for vehicle_id in vehicle_ids:

        road_id = traci.vehicle.getRoadID(vehicle_id)

        # Consideriamo soltanto l'approccio selezionato.
        if road_id != approach_edge:
            continue

        vehicle_lane_id = traci.vehicle.getLaneID(vehicle_id)

        # Consideriamo soltanto la corsia selezionata.
        if vehicle_lane_id != target_lane_id:
            continue

        lane_index = traci.vehicle.getLaneIndex(vehicle_id)

        vehicle_type_id = traci.vehicle.getTypeID(vehicle_id)
        category = classify_vehicle(vehicle_type_id)

        lane_position = traci.vehicle.getLanePosition(vehicle_id)
        lane_length = traci.lane.getLength(vehicle_lane_id)

        distance_to_stop_line = lane_length - lane_position

        allowed_directions = lane_directions.get(
            vehicle_lane_id,
            frozenset()
        )

        if not allowed_directions:
            raise ValueError(
                f"Nessuna direzione trovata per la corsia "
                f"{vehicle_lane_id}"
            )

        known_direction = None

        # La route viene letta soltanto per CAV e HDV connessi.
        if category != HDV_UNCONNECTED:

            route = traci.vehicle.getRoute(vehicle_id)
            route_index = traci.vehicle.getRouteIndex(vehicle_id)

            if route_index + 1 >= len(route):
                raise ValueError(
                    f"Route incompleta per il veicolo {vehicle_id}"
                )

            next_edge = route[route_index + 1]

            connection_key = (
                road_id,
                lane_index,
                next_edge
            )

            known_direction = connection_directions.get(
                connection_key
            )

            if known_direction is None:
                raise ValueError(
                    f"Connessione non trovata per {vehicle_id}: "
                    f"{connection_key}"
                )

        observations.append(
            VehicleObservation(
                vehicle_id=vehicle_id,
                category=category,
                distance_to_stop_line=distance_to_stop_line,
                lane_id=vehicle_lane_id,
                known_direction=known_direction,
                allowed_directions=allowed_directions
            )
        )

    return observations


def run_simulation(
    config_file,
    net_file,
    approach_edge="end1_junction",
    target_lane_id="end1_junction_1",
    target_direction="left",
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

    if target_lane_id not in lane_directions:
        raise ValueError(
            f"Corsia {target_lane_id} non presente nella rete."
        )

    sumo_command = [
        sumo_binary,
        "-c",
        config_file
    ]

    traci.start(sumo_command)

    try:

        while traci.simulation.getTime() < snapshot_time:
            traci.simulationStep()

        print("\n===================================")
        print(" CONTROLLO FORMAZIONE PLATOON")
        print("===================================")

        print(f"Istante: {traci.simulation.getTime():.1f} s")
        print(f"Approccio: {approach_edge}")
        print(f"Corsia analizzata: {target_lane_id}")
        print(f"Direzione target: {target_direction}")

        observations = collect_vehicle_observations(
            approach_edge=approach_edge,
            target_lane_id=target_lane_id,
            lane_directions=lane_directions,
            connection_directions=connection_directions
        )

        print(f"\nVeicoli osservati sulla corsia: {len(observations)}")

        for vehicle in observations:
            print(
                f"{vehicle.vehicle_id}: "
                f"tipo={vehicle.category}, "
                f"corsia={vehicle.lane_id}, "
                f"distanza={vehicle.distance_to_stop_line:.2f} m, "
                f"direzioni_consentite={sorted(vehicle.allowed_directions)}, "
                f"direzione_nota={vehicle.known_direction}"
            )

        result = form_platoon(
            vehicles=observations,
            target_direction=target_direction,
            p0=p0,
            q=q,
            seed=seed
        )

        print("\n===================================")
        print(" RISULTATO FORMAZIONE PLATOON")
        print("===================================")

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

        return result

    finally:
        traci.close()