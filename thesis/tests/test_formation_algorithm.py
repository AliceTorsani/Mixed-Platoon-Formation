import unittest

from src.platoon_formation.probability_model import (
    calculate_inclusion_probability
)

from src.platoon_formation.formation_algorithm import (
    VehicleObservation,
    form_platoon
)

from src.scenario.vehicle_types import (
    CAV,
    HDV_CONNECTED,
    HDV_UNCONNECTED
)


class TestProbabilityModel(unittest.TestCase):

    def test_probability_values(self):

        self.assertAlmostEqual(
            calculate_inclusion_probability(0), 0.8
        )

        self.assertAlmostEqual(
            calculate_inclusion_probability(1), 0.56
        )

        self.assertAlmostEqual(
            calculate_inclusion_probability(2), 0.392
        )

    def test_invalid_n(self):

        with self.assertRaises(ValueError):
            calculate_inclusion_probability(-1)


class TestFormationAlgorithm(unittest.TestCase):

    def test_single_intersection_example(self):

        vehicles = [

            VehicleObservation(
                vehicle_id="veh0",
                category=CAV,
                distance_to_stop_line=90,
                lane_id="end1_junction_1",
                known_direction="left"
            ),

            VehicleObservation(
                vehicle_id="veh1",
                category=HDV_CONNECTED,
                distance_to_stop_line=100,
                lane_id="end1_junction_1",
                known_direction="left"
            ),

            VehicleObservation(
                vehicle_id="veh2",
                category=HDV_UNCONNECTED,
                distance_to_stop_line=110,
                lane_id="end1_junction_1",
                allowed_directions=frozenset(
                    {"straight", "left"}
                )
            ),

            VehicleObservation(
                vehicle_id="veh3",
                category=HDV_UNCONNECTED,
                distance_to_stop_line=120,
                lane_id="end1_junction_1",
                allowed_directions=frozenset(
                    {"straight", "left"}
                )
            ),

            VehicleObservation(
                vehicle_id="veh4",
                category=CAV,
                distance_to_stop_line=130,
                lane_id="end1_junction_1",
                known_direction="left"
            ),

            VehicleObservation(
                vehicle_id="veh5",
                category=HDV_CONNECTED,
                distance_to_stop_line=140,
                lane_id="end1_junction_1",
                known_direction="straight"
            )
        ]

        result = form_platoon(
            vehicles=vehicles,
            target_direction="left",
            p0=0.8,
            q=0.7,
            seed=42
        )

        self.assertEqual(
            result.platoon_ids,
            ["veh0", "veh1", "veh2", "veh3", "veh4"]
        )

        self.assertEqual(result.leader_id, "veh0")

        self.assertEqual(
            result.decisions[-1].reason,
            "known_direction_mismatch"
        )


if __name__ == "__main__":
    unittest.main()
