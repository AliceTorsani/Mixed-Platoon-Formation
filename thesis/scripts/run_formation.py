from src.simulation import run_simulation


if __name__ == "__main__":

    target_directions = {
        "end1_junction_0": "straight",
        "end1_junction_1": "left"
    }

    result = run_simulation(
        config_file="thesis/scenario/single_intersection/config.sumocfg",
        net_file="thesis/scenario/single_intersection/4way.net.xml",

        approach_edge="end1_junction",
        target_directions=target_directions,

        snapshot_time=12.0,

        p0=0.8,
        q=0.7,
        seed=42,

        sumo_binary="sumo"
    )
