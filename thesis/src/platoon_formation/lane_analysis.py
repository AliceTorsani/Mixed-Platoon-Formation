import xml.etree.ElementTree as ET


SUMO_DIRECTION_MAP = {
    "r": "right",
    "s": "straight",
    "l": "left",
    "t": "uturn"
}


def get_lane_directions(net_file):
    """
    Read the SUMO network and return the allowed directions
    for each incoming lane.

    Example:
        end1_junction_0 -> {'right'}
        end1_junction_1 -> {'straight', 'left'}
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

        if lane_id not in lane_directions:
            lane_directions[lane_id] = set()

        lane_directions[lane_id].add(direction)

    return {
        lane_id: frozenset(directions)
        for lane_id, directions in lane_directions.items()
    }
