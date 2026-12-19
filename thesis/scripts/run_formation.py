from src.simulation import run_simulation


if __name__ == "__main__":

    # Configurazione iniziale delle direzioni target.
    # Per ogni approccio:
    # corsia 0 -> straight
    # corsia 1 -> left

    target_directions = {

        "end1_junction": {
            "end1_junction_0": "straight",
            "end1_junction_1": "left"
        },

        "end2_junction": {
            "end2_junction_0": "straight",
            "end2_junction_1": "left"
        },

        "end3_junction": {
            "end3_junction_0": "straight",
            "end3_junction_1": "left"
        },

        "end4_junction": {
            "end4_junction_0": "straight",
            "end4_junction_1": "left"
        }
    }

    result = run_simulation(
        config_file="thesis/scenario/single_intersection/config.sumocfg",
        net_file="thesis/scenario/single_intersection/4way.net.xml",

        junction_id="junction",
        target_directions=target_directions,

        snapshot_time=12.0,

        p0=0.8,
        q=0.7,
        seed=42,

        sumo_binary="sumo"
    )
