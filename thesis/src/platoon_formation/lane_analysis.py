import xml.etree.ElementTree as ET

SUMO_DIRECTION_MAP = {
    "r": "right",
    "s": "straight",
    "l": "left",
    "t": "uturn"
}


def get_lane_directions(net_file):
    """
    Restituisce le direzioni consentite per ogni corsia.

    Esempio:
    {
        "end1_junction_0": frozenset({"straight", "right"}),
        "end1_junction_1": frozenset({"straight", "left"})
    }
    """
    tree = ET.parse(net_file)
    root = tree.getroot()

    lane_directions = {}

    for connection in root.findall("connection"):
        from_edge = connection.get("from")
        from_lane = connection.get("fromLane")
        sumo_direction = connection.get("dir")

        if not from_edge or from_lane is None:
            continue

        direction = SUMO_DIRECTION_MAP.get(sumo_direction)

        if direction is None:
            continue

        lane_id = f"{from_edge}_{from_lane}"

        lane_directions.setdefault(lane_id, set()).add(direction)

    return {
        lane_id: frozenset(directions)
        for lane_id, directions in lane_directions.items()
    }


def get_connection_directions(net_file):
    """
    Associa ogni connessione (arco di ingresso, corsia, arco
    di uscita) alla relativa direzione.

    Chiave: (from_edge, from_lane, to_edge)
    Valore: direzione (right, straight, left, uturn)
    """
    tree = ET.parse(net_file)
    root = tree.getroot()

    connection_directions = {}

    for connection in root.findall("connection"):
        from_edge = connection.get("from")
        from_lane = connection.get("fromLane")
        to_edge = connection.get("to")
        sumo_direction = connection.get("dir")

        if not all([from_edge, from_lane, to_edge]):
            continue

        direction = SUMO_DIRECTION_MAP.get(sumo_direction)

        if direction is None:
            continue

        key = (from_edge, int(from_lane), to_edge)
        connection_directions[key] = direction

    return connection_directions


def get_incoming_edges(net_file, junction_id):
    """
    Restituisce gli archi che entrano nel nodo dell'intersezione.
    Esclude gli archi interni alla junction.
    """
    tree = ET.parse(net_file)
    root = tree.getroot()

    incoming_edges = []

    for edge in root.findall("edge"):
        edge_id = edge.get("id")
        destination = edge.get("to")
        function = edge.get("function")

        if (
            destination == junction_id
            and function != "internal"
            and not edge_id.startswith(":")
        ):
            incoming_edges.append(edge_id)

    return sorted(incoming_edges)