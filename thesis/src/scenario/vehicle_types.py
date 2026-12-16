CAV = "CAV"
HDV_CONNECTED = "HDV_CONNECTED"
HDV_UNCONNECTED = "HDV_UNCONNECTED"


VEHICLE_TYPE_MAP = {
    "CAV": CAV,
    "HDV_CONNECTED": HDV_CONNECTED,
    "HDV_UNCONNECTED": HDV_UNCONNECTED
}


def classify_vehicle(sumo_type_id):
    """
    Convert a SUMO vehicle type ID into a thesis vehicle category.
    """

    if sumo_type_id not in VEHICLE_TYPE_MAP:
        raise ValueError(
            f"Unknown SUMO vehicle type: {sumo_type_id}"
        )

    return VEHICLE_TYPE_MAP[sumo_type_id]
