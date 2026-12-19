from src.platoon_formation.lane_analysis import (
    get_incoming_edges,
    get_lane_directions
)

if __name__ == "__main__":

    net_file = "thesis/scenario/single_intersection/4way.net.xml"
    junction_id = "junction"

    incoming_edges = get_incoming_edges(
        net_file,
        junction_id
    )

    lane_directions = get_lane_directions(net_file)

    print("\n===================================")
    print(" ANALISI AUTOMATICA INTERSEZIONE")
    print("===================================")

    print(f"\nNodo centrale: {junction_id}")
    print(f"Numero di approcci: {len(incoming_edges)}")

    for edge_id in incoming_edges:

        print(f"\nApproccio: {edge_id}")

        lane_ids = sorted(
            lane_id
            for lane_id in lane_directions
            if lane_id.startswith(edge_id + "_")
        )

        for lane_id in lane_ids:
            directions = sorted(lane_directions[lane_id])

            print(
                f"  Corsia: {lane_id} "
                f"-> direzioni consentite: {directions}"
            )