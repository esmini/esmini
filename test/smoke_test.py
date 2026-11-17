import re
import math
import sys
from sys import platform
from test_common import *
import unittest
import argparse
import os.path

ESMINI_PATH = '../'
COMMON_ESMINI_ARGS = '--headless --fixed_timestep 0.1 --record sim.dat '
COMMON_REPLAYER_ARGS = '--file sim.dat --headless --time_scale 10 --res_path ../resources --quit_at_end '


class TestSuite(unittest.TestCase):

    def build_type(self, build_type):
        result = subprocess.run(
            ["cmake", "-B", "../build", "-N", "-L"],
            capture_output=True,
            text=True,
            check=True,
            shell=False
        )
        return result.stdout.find("CMAKE_BUILD_TYPE:STRING=" + build_type) != -1

    def test_relative_road_init_order(self):
        scenario = os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/relative_road_init_order.xosc')
        log, _, _, _ = run_scenario(scenario, COMMON_ESMINI_ARGS)

        self.assertTrue(re.search('Loading .*relative_road_init_order.xosc', log) is not None)
        csv = generate_csv()
        self.assertTrue(re.search(r'\n0\.000, 0, Car1, 100\.000, -1\.500, 0\.000', csv))
        self.assertTrue(re.search(r'\n0\.000, 1, Car2, 110\.000, -1\.600, 0\.000', csv))
        self.assertTrue(re.search(r'\n0\.000, 2, Car3, 105\.000, -1\.400, 0\.000', csv))

    def test_cut_in(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'resources/xosc/cut-in.xosc'), COMMON_ESMINI_ARGS + '--log_level debug')

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*cut-in.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('0.100.* CutInActStart: true, delay: 0.00, 0.1000 > 0.0000, edge: none', log)  is not None)
        self.assertTrue(re.search('\\n.8.300.* BrakeCondition_HWT_0.7: true, delay: 0.00, HWT: 0.70 > 0.70, edge rising', log)  is not None)
        self.assertTrue(re.search('\\n.17.300.* StopCondition: true, delay: 5.00, CutInManeuver, COMPLETE / END_TRANSITION == END_TRANSITION, edge: rising\\n', log)  is not None)
        self.assertTrue(re.search('\\n.22.300.* StopCondition: true\\n', log)  is not None)

    def test_continuous_repeat_objects(self):
        if not check_config_bool_true("RUN_OSI_TESTS"):
            self.skipTest("OSI support required")

        from osi2csv import OSIFile

        run_scenario(os.path.join(ESMINI_PATH, 'resources/xosc/tunnels.xosc'),
                     COMMON_ESMINI_ARGS + '--duration 0.2 --osi_file ground_truth.osi')
        osi = OSIFile(OSI_FILENAME)
        try:
            self.assertTrue(osi.read_next_message())
            objects = list(osi.osi_msg.stationary_object)
            barriers = [boundary for boundary in osi.osi_msg.lane_boundary
                        if boundary.classification.type == boundary.classification.TYPE_BARRIER]
        finally:
            osi.close()

        def world_vertex(base, index):
            vertex = base.base_polygon[index]
            ch = math.cos(base.orientation.yaw)
            sh = math.sin(base.orientation.yaw)
            return (base.position.x + vertex.x * ch - vertex.y * sh,
                    base.position.y + vertex.x * sh + vertex.y * ch)

        # Three continuous objects, each covering 150 m in fifteen adjoining segments.
        self.assertGreaterEqual(len(objects), 45)
        self.assertEqual(len({obj.id.value for obj in objects}), len(objects))
        for start, object_id, height in ((0, 2, 5.0), (15, 3, 5.0), (30, 4, 2.0)):
            segments = objects[start:start + 15]
            elevations = []
            for index, obj in enumerate(segments):
                with self.subTest(object_id=object_id, segment=index):
                    self.assertIn(f"object_id:{object_id}", obj.source_reference[0].identifier)
                    expected_type = (obj.classification.TYPE_BUILDING if object_id == 4
                                     else obj.classification.TYPE_BARRIER)
                    self.assertEqual(obj.classification.type, expected_type)
                    self.assertEqual(len(obj.base.base_polygon), 4)
                    self.assertAlmostEqual(obj.base.dimension.height, height)
                    elevations.append(obj.base.position.z)
                    if index > 0:
                        for previous_corner, current_corner in ((1, 0), (2, 3)):
                            previous = world_vertex(segments[index - 1].base, previous_corner)
                            current = world_vertex(obj.base, current_corner)
                            self.assertAlmostEqual(previous[0], current[0])
                            self.assertAlmostEqual(previous[1], current[1])
            self.assertGreater(max(elevations) - min(elevations), 1.0)

        # Tunnel 1 is represented by two walls and a roof, each with 26 segments.
        tunnel_components = [objects[start:start + 26] for start in (45, 71, 97)]
        for segments, height in zip(tunnel_components, (4.5, 4.5, 2.0)):
            self.assertEqual(len(segments), 26)
            elevations = []
            for index, obj in enumerate(segments):
                with self.subTest(tunnel_height=height, segment=index):
                    self.assertIn("object_id:1", obj.source_reference[0].identifier)
                    self.assertEqual(len(obj.base.base_polygon), 4)
                    self.assertAlmostEqual(obj.base.dimension.height, height)
                    elevations.append(obj.base.position.z)
                    if index > 0:
                        for previous_corner, current_corner in ((1, 0), (2, 3)):
                            previous = world_vertex(segments[index - 1].base, previous_corner)
                            current = world_vertex(obj.base, current_corner)
                            self.assertAlmostEqual(previous[0], current[0])
                            self.assertAlmostEqual(previous[1], current[1])
            self.assertGreater(max(elevations) - min(elevations), 1.0)
        for wall, roof in zip(tunnel_components[0], tunnel_components[2]):
            self.assertAlmostEqual(wall.base.position.z + wall.base.dimension.height / 2,
                                   roof.base.position.z - roof.base.dimension.height / 2)

        # Generated tunnel components already have STRUCTURE boundaries; only the
        # two authored barriers should get additional BARRIER boundaries.
        self.assertEqual(len(barriers), 2)
        ids = {obj.id.value for obj in objects}
        for boundary, object_id, width, height in zip(
                barriers, (2, 3), (10.0, 10.0), (5.0, 5.0)):
            self.assertNotIn(boundary.id.value, ids)
            ids.add(boundary.id.value)
            self.assertIn(f"object_id:{object_id}", boundary.source_reference[0].identifier)
            self.assertEqual(len(boundary.boundary_line), 16)
            elevations = []
            for point in boundary.boundary_line:
                self.assertAlmostEqual(point.width, width)
                self.assertAlmostEqual(point.height, height)
                elevations.append(point.position.z)
            self.assertGreater(max(elevations) - min(elevations), 1.0)

    def test_zero_gap_outline_repeats(self):
        if not check_config_bool_true("RUN_OSI_TESTS"):
            self.skipTest("OSI support required")

        from osi2csv import OSIFile

        run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/road_object_zero_gap_repeat.xosc'),
                     COMMON_ESMINI_ARGS + '--osi_file ground_truth.osi')
        osi = OSIFile(OSI_FILENAME)
        try:
            self.assertTrue(osi.read_next_message())
            gt = osi.osi_msg
            road_objects = {}
            for obj in gt.stationary_object:
                for identifier in obj.source_reference[0].identifier:
                    if identifier.startswith("object_id:"):
                        road_objects.setdefault(int(identifier.split(":")[1]), []).append(obj)
            self.assertEqual(len(road_objects[1]), 4)
            self.assertEqual(len(road_objects[2]), 3)
            self.assertNotIn(4, road_objects)
            for i, obj in enumerate(road_objects[1]):
                base = obj.base
                self.assertEqual(len(base.base_polygon), 2)
                self.assertAlmostEqual(base.position.x + base.base_polygon[0].x, 1.0 + 4.0 * i)
                self.assertAlmostEqual(base.position.y + base.base_polygon[0].y, 0.0)
                self.assertAlmostEqual(base.base_polygon[1].x - base.base_polygon[0].x, 4.0)
            for obj, offset in zip(road_objects[2], (0.0, 4.0, 9.6)):
                scale = 1.0 + offset / 10.0
                base = obj.base
                self.assertEqual(len(base.base_polygon), 4)
                self.assertAlmostEqual(base.position.x, 1.0 + offset)
                self.assertAlmostEqual(base.base_polygon[1].x - base.base_polygon[0].x, 4.0 * scale)
                self.assertAlmostEqual(base.base_polygon[2].y - base.base_polygon[1].y, scale)
                self.assertAlmostEqual(base.dimension.height, 2.0 * scale)
            barriers = [boundary for boundary in gt.lane_boundary
                        if boundary.classification.type == boundary.classification.TYPE_BARRIER]
            self.assertEqual(len(barriers), 6)
            self.assertEqual([len(boundary.boundary_line) for boundary in barriers[:5]],
                             [2] * 4 + [3])
            for i, boundary in enumerate(barriers[:4]):
                for k, point in enumerate(boundary.boundary_line):
                    self.assertAlmostEqual(point.position.x, 1.0 + 4.0 * (i + k))
                    self.assertAlmostEqual(point.position.y, 0.0)
                    self.assertAlmostEqual(point.position.z, 0.1 * point.position.x)
            reference_boundary = barriers[4]
            self.assertIn("object_id:2", reference_boundary.source_reference[0].identifier)
            for point, offset in zip(reference_boundary.boundary_line, (0.0, 4.0, 9.6)):
                scale = 1.0 + offset / 10.0
                self.assertAlmostEqual(point.position.x, 1.0 + offset)
                self.assertAlmostEqual(point.position.y, 3.0)
                self.assertAlmostEqual(point.position.z, 0.1 * (1.0 + offset) + 0.25)
                self.assertAlmostEqual(point.width, scale)
                self.assertAlmostEqual(point.height, 2.0 * scale)
            for point in barriers[-1].boundary_line:
                self.assertAlmostEqual(point.width, 0.6)
                self.assertAlmostEqual(point.height, 1.5)
        finally:
            osi.close()

    def test_guardrail_lane_boundaries(self):
        if not check_config_bool_true("RUN_OSI_TESTS"):
            self.skipTest("OSI support required")

        from osi2csv import OSIFile

        run_scenario(os.path.join(ESMINI_PATH, 'resources/xosc/cut-in.xosc'),
                     COMMON_ESMINI_ARGS + '--duration 0.2 --osi_file ground_truth.osi')
        osi = OSIFile(OSI_FILENAME)
        try:
            self.assertTrue(osi.read_next_message())
            gt = osi.osi_msg
            guardrails = [boundary for boundary in gt.lane_boundary
                          if boundary.classification.type == boundary.classification.TYPE_GUARD_RAIL]
            self.assertEqual(len(guardrails), 2)
            ids = {obj.id.value for obj in gt.stationary_object}
            ids.update(lane.id.value for lane in gt.lane)
            for boundary, object_id in zip(guardrails, (4, 5)):
                self.assertNotIn(boundary.id.value, ids)
                ids.add(boundary.id.value)
                self.assertIn(f"object_id:{object_id}", boundary.source_reference[0].identifier)
                self.assertGreater(len(boundary.boundary_line), 2)
                for point in boundary.boundary_line:
                    self.assertAlmostEqual(point.width, 0.05)
                    self.assertAlmostEqual(point.height, 0.2)
                objects = [obj for obj in gt.stationary_object
                           if f"object_id:{object_id}" in obj.source_reference[0].identifier]
                self.assertGreater(len(objects), 1)
                for obj in objects:
                    self.assertEqual(obj.classification.type, obj.classification.TYPE_BARRIER)
        finally:
            osi.close()

    def test_ltap_od(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'resources/xosc/ltap-od.xosc'), COMMON_ESMINI_ARGS \
            + '--disable_controllers')

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*ltap-od.xosc', log)  is not None)
        self.assertTrue(re.search('.*Added route waypoint 1, 209.10: road_id 15 lane_id -1 s 4.91 \\(intermediate\\)', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('\\n.5.600.* Synchronize masterTimeToDest \\(0.003\\) reached within this timestep \\(0.100\\)', log)  is not None)
        self.assertTrue(re.search('\\n.5.600.* QuitCondition: true, delay: 4.00, speed: 7.00 == 7.00, edge: rising', log)  is not None)
        self.assertTrue(re.search('\\n.9.600.* DoneCondition: true\\n', log)  is not None)
        self.assertTrue(re.search('\\n.9.600.* QuitCondition: true\\n', log)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('\\n5.600, 0, Ego, 30.463, -16.671, 0.000, 1.791, 0.000, 0.000, 10.000, -0.003, 2.920', csv))
        self.assertTrue(re.search('\\n5.600, 1, NPC, 22.230, 6.109, 0.000, 4.895, 0.000, 0.000, 7.000, 0.000, 5.992', csv))
        self.assertTrue(re.search('\\n6.500, 0, Ego, 28.542, -7.876, 0.000, 1.779, 0.000, 0.000, 10.000, -0.006, 3.502', csv))
        self.assertTrue(re.search('\\n6.500, 1, NPC, 24.455, 0.307, 0.000, 5.394, 0.000, 0.000, 7.000, 0.310, 5.143', csv))

    def test_variables(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/lane_change_trig_by_variable.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*lane_change_trig_by_variable.xosc', log)  is not None)
        self.assertTrue(re.search('\\n.*3.100.* Lane change Target condition by variable: true, delay: 0.00, 3.1000 > 3.0000, edge: rising', log)  is not None)
        self.assertTrue(re.search('\\n.*3.200.* Lane change Target condition by variable: true, delay: 0.00, variable DummyVariable 11 > 3, edge: rising', log)  is not None)

        csv = generate_csv()
        self.assertTrue(re.search('\\n0.500, 0, Truck, 55.800, -47.582, 0.000, 6.170, 0.000, 0.000, 20.000, 0.000, 3.439', csv))
        self.assertTrue(re.search('4.000, 0, Truck, 125.461, -53.978, 0.000, 0.021, 0.000, 0.000, 20.000, 0.018, 2.377\\n', csv))
        self.assertTrue(re.search('4.000, 1, Truck\\+, 119.462, -53.859, 0.000, 6.269, 0.000, 0.000, 20.000, 0.019, 2.377\\n', csv))
        self.assertTrue(re.search('\\n7.000, 0, Truck, 185.096, -58.777, 0.000, 6.065, 0.000, 0.000, 20.000, -0.017, 4.159', csv))

    def test_trajectory(self):
        # make sure OSI is supported, which should be the case when bin/osireceiver is present
        if (os.path.isfile('../bin/osireceiver') or os.path.isfile('../bin/osireceiver.exe')):

            log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'resources/xosc/trajectory-test.xosc'), COMMON_ESMINI_ARGS \
                + '--disable_controllers ' + '--osi_file')

            # Check some initialization steps
            self.assertTrue(re.search('Loading .*trajectory-test.xosc', log)  is not None)

            # Check some scenario events
            self.assertTrue(re.search('\\n.8.000.*FollowTrajectoryClothoidTrigger: true, delay: 0.00, FollowTrajectoryPLineEvent, COMPLETE / END_TRANSITION == END_TRANSITION, edge: rising', log)  is not None)
            self.assertTrue(re.search('\\n.24.200.* FollowTrajectoryNurbsAction runningState -> endTransition -> completeState', log)  is not None)

            # Check vehicle key positions
            csv = generate_csv()
            self.assertTrue(re.search('\\n4.000, 1, Target, 127.841, 13.026, -3.415, 0.402, 0.022, 0.000, 29.798, 0.157, 2.353', csv))
            self.assertTrue(re.search('\\n4.100, 0, Ego, 115.050, 4.866, -3.007, 0.281, 0.032, 0.000, 16.000, 0.021, 5.216', csv))
            self.assertTrue(re.search('\\n4.100, 1, Target, 129.919, 14.328, -3.468, 0.560, 0.020, 0.003, 24.524, 0.190, 3.077', csv))
            self.assertTrue(re.search('\\n11.100.*, 0, Ego, 200.717, 72.607, -2.443, 1.057, 6.263, 0.000, 16.000', csv))
            self.assertTrue(re.search('\\n11.100, 1, Target, 205.905, 66.447, -2.497, 2.508, 6.281, 6.263, 17.500, -0.236, 6.093', csv))
            self.assertTrue(re.search('\\n17.200, 0, Ego, 217.475, 166.881, 1.931, 1.733, 6.209, 0.000, 16.000, 0.021, 0.888', csv))
            self.assertTrue(re.search('\\n17.200, 1, Target, 210.442, 156.753, 1.238, 1.215, 6.217, 0.032, 14.615, 0.049, 0.263', csv))
            self.assertTrue(re.search('\\n25.000.*, 0, Ego, 206.077, 288.496, 5.435, 1.188, 6.238, 0.000, 16.000, -0.030, 5.601', csv))
            self.assertTrue(re.search('\\n25.000, 1, Target, 216.377, 307.653, 6.717, 0.967, 6.214, 0.000, 21.021, -0.030, 5.224', csv))
        else:
            print('skipping test_trajectory check for non OSI builds ', end='', file=sys.stderr)

    def test_synchronize(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'resources/xosc/synchronize.xosc'), COMMON_ESMINI_ARGS \
            + '--disable_controllers')

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*synchronize.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('.10.000.* Synchronize masterTimeToDest \\(0.046\\) reached within this timestep \\(0.100\\)', log)  is not None)
        self.assertTrue(re.search('\\n.10.000.* Synchronize_NPC_Event complete after 1 execution', log)  is not None)
        self.assertTrue(re.search('\\n.19.80.* Free_Speed_Condition_NPC: true, delay: 0.00, distance 3.61 < tolerance \\(5.00\\), edge: rising', log)  is not None)
        self.assertTrue(re.search('\\n.19.80.* Triggering entity 0: Ego', log)  is not None)
        self.assertTrue(re.search('\\n.32.300.* storyBoard runningState -> stopTransition -> completeState', log)  is not None)

        # Check vehicle key positions
        csv = generate_csv()

        self.assertTrue(re.search('\\n10.000.*, 0, Ego, 10.20.*, 299.95.*, -0.52.*, 1.55.*, 0.00.*, 0.00.*, 20.00.*', csv))
        self.assertTrue(re.search('\\n10.000.*, 1, NPC1, 6.70.*, 305.00.*, -0.53.*, 1.55.*, 0.00.*, 0.00.*, 20.00.*', csv))
        self.assertTrue(re.search('\\n10.000.*, 2, NPC2, 9.98.*, 284.97.*, -0.49.*, 1.55.*, 0.00.*, 0.00.*, 20.00.*', csv))
        self.assertTrue(re.search('\\n10.000.*, 3, NPC3, 13.85.*, 296.90.*, -0.52.*, 1.55.*, 0.00.*, 0.00.*, 20.00.*', csv))
        self.assertTrue(re.search('\\n10.000.*, 4, NPC4, 10.70.*, 329.92.*, -0.58.*, 1.55.*, 0.00.*, 0.00.*, 20.00.*', csv))
        self.assertTrue(re.search('\\n10.000.*, 5, MS1, 17.27.*, 299.76.*, -0.52.*, 1.55.*, 0.00.*, 0.00.*, 0.00.*', csv))
        self.assertTrue(re.search('\\n10.000.*, 6, MS2, 23.37.*, 499.07.*, -0.84.*, 1.51.*, 0.00.*, 0.00.*, 0.00.*', csv))

        self.assertTrue(re.search('\\n25.000, 1, NPC1, 22.630, 630.843, -0.831, 1.476, 0.001, 0.000, 29.999', csv))
        self.assertTrue(re.search('\\n25.000, 2, NPC2, 20.610, 565.559, -0.839, 1.495, 6.283, 0.000, 10.108', csv))
        self.assertTrue(re.search('\\n25.000, 3, NPC3, 25.712, 583.212, -0.832, 1.489, 6.283, 0.000, 17.000, -0.001, 3.364', csv))
        self.assertTrue(re.search('\\n25.000, 4, NPC4, 24.326, 610.368, -0.826, 1.481, 6.283, 0.000, 10.108', csv))

    def test_left_hand_by_heading(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'resources/xosc/left-hand-traffic_by_heading.xosc'), COMMON_ESMINI_ARGS \
            + '--disable_controllers')

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*left-hand-traffic_by_heading.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('\\n.3.80.* Lane change: true, delay: 0.00, rel_dist: 10.62 > 10.00, edge: rising', log)  is not None)
        self.assertTrue(re.search('\\n.5.80.* Lane change complete after 1 execution', log)  is not None)
        self.assertTrue(re.search('\\n.5.80.* QuitCondition: true, delay: 4.00, Lane change, COMPLETE / END_TRANSITION == END_TRANSITION, edge: rising', log)  is not None)
        self.assertTrue(re.search('\\n.9.80.* storyBoard runningState -> stopTransition -> completeState', log)  is not None)

        # Check vehicle key positions
        csv = generate_csv()

        self.assertTrue(re.search('\\n2.500, 0, Ego, -7.546, 115.028, -0.170, 1.566, 0.002, 6.283, 30.000, -0.000, 0.657', csv))
        self.assertTrue(re.search('\\n2.500, 1, OverTaker, -3.971, 115.014, -0.170, 1.566, 0.002, 0.000, 42.000, -0.000, 4.690', csv))
        self.assertTrue(re.search('\\n4.400, 0, Ego, -7.194, 172.027, -0.295, 1.563, 0.002, 6.283, 30.000, -0.000, 0.152', csv))
        self.assertTrue(re.search('\\n4.400, 1, OverTaker, -4.176, 194.808, -0.338, 1.610, 0.002, 0.000, 42.000, 0.006, 0.212', csv))
        self.assertTrue(re.search('\\n9.000, 1, OverTaker, -4.021, 387.929, -0.697, 1.544, 0.002, 0.000, 42.000, -0.000, 5.575', csv))
        self.assertTrue(re.search('\\n9.000, 0, Ego, -5.644, 310.019, -0.547, 1.555, 0.002, 6.283, 30.000, -0.000, 4.880', csv))

    def test_left_hand_using_road_rule(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'resources/xosc/left-hand-traffic_using_road_rule.xosc'), COMMON_ESMINI_ARGS \
            + '--disable_controllers')

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*left-hand-traffic_using_road_rule.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('\\n.3.80.* Lane change: true, delay: 0.00, rel_dist: 10.62 > 10.00, edge: rising', log)  is not None)
        self.assertTrue(re.search('\\n.5.80.* Lane change complete after 1 execution', log)  is not None)
        self.assertTrue(re.search('\\n.5.80.* QuitCondition: true, delay: 4.00, Lane change, COMPLETE / END_TRANSITION == END_TRANSITION, edge: rising', log)  is not None)
        self.assertTrue(re.search('\\n.9.80.* storyBoard runningState -> stopTransition -> completeState', log)  is not None)

        # Check vehicle key positions
        csv = generate_csv()

        self.assertTrue(re.search('\\n2.500, 0, Ego, -7.546, 115.028, -0.170, 1.566, 0.002, 0.000, 30.000, -0.000, 0.657', csv))
        self.assertTrue(re.search('\\n2.500, 1, OverTaker, -3.971, 115.014, -0.170, 1.566, 0.002, 0.000, 42.000, -0.000, 4.690', csv))
        self.assertTrue(re.search('\\n4.400, 0, Ego, -7.194, 172.027, -0.295, 1.563, 0.002, 0.000, 30.000, -0.000, 0.152', csv))
        self.assertTrue(re.search('\\n4.400, 1, OverTaker, -4.176, 194.808, -0.338, 1.610, 0.002, 0.000, 42.000, 0.006, 0.212', csv))
        self.assertTrue(re.search('\\n9.000, 1, OverTaker, -4.021, 387.929, -0.697, 1.544, 0.002, 0.000, 42.000, -0.000, 5.575', csv))
        self.assertTrue(re.search('\\n9.000, 0, Ego, -5.644, 310.019, -0.547, 1.555, 0.002, 0.000, 30.000, -0.000, 4.880', csv))

    def test_routing(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'resources/xosc/routing-test.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*routing-test.xosc', log)  is not None)

        # Route waypoints
        self.assertTrue(re.search('.*Added route waypoint 0, 0.00: road_id 242 lane_id 1 s 100.00 \\(scenario\\)', log)  is not None)
        self.assertTrue(re.search('.*Added route waypoint 3, 304.03: road_id 209 lane_id 1 s 35.97 \\(intermediate\\)', log)  is not None)
        self.assertTrue(re.search('.*Added route waypoint 6, 525.70: road_id 261 lane_id 1 s 50.00 \\(scenario\\)', log)  is not None)
        self.assertTrue(re.search('.*Added route waypoint 8, 629.37: road_id 266 lane_id -1 s 35.97 \\(intermediate\\)', log)  is not None)
        self.assertTrue(re.search('.*Added route waypoint 12, 1057.34: road_id 222 lane_id -1 s 20.00 \\(scenario\\)', log)  is not None)
        self.assertTrue(re.search('.*Added route waypoint 14, 1260.70: road_id 214 lane_id -1 s 5.35 \\(intermediate\\)', log)  is not None)
        self.assertTrue(re.search('.*Added route waypoint 15, 1291.57: road_id 197 lane_id -1 s 20.00 \\(scenario\\)', log)  is not None)

        # AcquirePosition waypoints
        self.assertTrue(re.search('\\n\\[25.500\\] \\[info\\] Added route waypoint 0, 0.00: road_id 197 lane_id -1 s 19.75 \\(scenario\\)', log)  is not None)
        self.assertTrue(re.search('\\n\\[25.500\\] \\[info\\] Added route waypoint 4, 467.50: road_id 283 lane_id 1 s 70.70 \\(intermediate\\)', log)  is not None)
        self.assertTrue(re.search('\\n\\[25.500\\] \\[info\\] Added route waypoint 7, 704.90: road_id 242 lane_id -1 s 40.00 \\(scenario\\)', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('\\n.*25.50.* AquirePosition condition: true, delay: 0.00, distance 0.25 < tolerance \\(2.00\\), edge: rising', log)  is not None)
        self.assertTrue(re.search('\\n.*25.50.* AquirePosition event complete after 1 execution', log)  is not None)
        self.assertTrue(re.search('\\n.*38.40.* Stop condition: true, delay: 0.00, distance 1.76 < tolerance \\(2.00\\), edge: rising', log)  is not None)
        self.assertTrue(re.search('\\n.*43.40.* QuitCondition: true, delay: 4.00, Stop event, COMPLETE / END_TRANSITION == COMPLETE, edge: rising', log)  is not None)
        self.assertTrue(re.search('\\n.*47.40.* QuitCondition: true\\n', log)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('\\n7.00.*, 0, Ego, 291.875, 25.606, 0.000, 1.571, 0.00.*, 0.00.*, 50.00.*', csv))
        self.assertTrue(re.search('\\n23.900, 0, Ego, 231.684, -3.515, 0.000, 6.068, 0.000, 0.000, 50.000.*', csv))
        self.assertTrue(re.search('\\n43.300, 0, Ego, 640.746, -1.875, 0.000, 0.000, 0.000, 0.000, 1.000', csv))
        self.assertTrue(re.search('\\n43.400, 0, Ego, 640.746, -1.875, 0.000, 0.000, 0.000, 0.000, 0.000', csv))

    def test_acc(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'resources/xosc/acc-test.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*acc-test.xosc', log)  is not None)
        self.assertTrue(re.search('.*Ego New position:.*$\\n^.*Pos\\(20.00, -1.53, 0.00\\) Rot\\(0.00, 0.00, 0.00\\) roadId 1 laneId -1 s 20.00 offset 0.00 t -1.53', log, re.MULTILINE))
        self.assertTrue(re.search('.*Target New position:.*$\\n^.*Pos\\(100.00, -1.53, 0.00\\) Rot\\(0.00, 0.00, 0.00\\) roadId 1 laneId -1 s 100.00 offset 0.00 t -1.53', log, re.MULTILINE))

        # Check some scenario events
        self.assertTrue(re.search('^.5.100.* LaneChange1Condition: true, delay: 0.00, 5.1000 > 5.0000, edge: rising', log, re.MULTILINE))
        self.assertTrue(re.search('^.7.100.* LaneChange2Condition: true, delay: 0.00, 7.1000 > 7.0000, edge: rising', log, re.MULTILINE))
        self.assertTrue(re.search('^.11.100.* BrakeCondition: true, delay: 0.00, 11.1000 > 11.0000, edge: rising', log, re.MULTILINE))
        self.assertTrue(re.search('^.17.100.* BrakeCondition: true, delay: 0.00, 17.1000 > 17.0000, edge: rising', log, re.MULTILINE))
        self.assertTrue(re.search('^.20.100.* Brake2Condition: true, delay: 0.00, 20.1000 > 20.0000, edge: rising', log, re.MULTILINE))
        self.assertTrue(re.search('^.21.400.* StopCondition: true, delay: 12.00, TargetBrake2Event, COMPLETE / END_TRANSITION == END_TRANSITION, edge: rising', log, re.MULTILINE))
        self.assertTrue(re.search('^.33.400.* StopCondition: true', log, re.MULTILINE))

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('\\n0.400, 0, Ego, 33.326, -1.535, 0.000, 0.000, 0.000, 0.000, 33.256, 0.000, 0.374', csv))
        self.assertTrue(re.search('\\n0.400, 1, Target, 103.333, -1.535, 0.000, 0.000, 0.000, 0.000, 8.333', csv))
        self.assertTrue(re.search('\\n4.900, 0, Ego, 123.036, -1.535, 0.000, 0.000, 0.000, 0.000, 10.442, 0.000, 5.362', csv))
        self.assertTrue(re.search('\\n4.900, 1, Target, 140.833, -1.535, 0.000, 0.000, 0.000, 0.000, 8.333', csv))
        self.assertTrue(re.search('\\n5.300, 0, Ego, 127.055, -1.535, 0.000, 0.000, 0.000, 0.000, 9.833, 0.000, 4.278', csv))
        self.assertTrue(re.search('\\n5.300, 1, Target, 144.164, -1.402, 0.000, 0.080, 0.000, 0.000, 8.333, 0.280, 0.527', csv))

        self.assertTrue(re.search('\\n7.200, 0, Ego, 148.401, -1.535, 0.000, 0.000, 0.000, 0.000, 14.140, 0.000, 2.436', csv))
        self.assertTrue(re.search('\\n7.800, 1, Target, 164.301, 0.000, 0.000, 5.868, 0.000, 0.000, 8.333, -0.118, 3.502', csv))
        self.assertTrue(re.search('\\n16.800, 0, Ego, 191.667, -1.535, 0.000, 0.000, 0.000, 0.000, 0.114, 0.000, 0.389', csv))
        self.assertTrue(re.search('\\n16.800, 1, Target, 199.772, -1.535, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 5.161', csv))
        self.assertTrue(re.search('\\n25.300, 0, Ego, 242.004, -1.535, 0.000, 0.000, 0.000, 0.000, 5.279, 0.000, 5.979', csv))
        self.assertTrue(re.search('\\n25.300, 1, Target, 254.782, -1.535, 0.000, 0.000, 0.000, 0.000, 5.000, 0.000, 5.253', csv))
        self.assertTrue(re.search('\\n33.100, 0, Ego, 281.292, -1.535, 0.000, 0.000, 0.000, 0.000, 5.000, 0.000, 5.133', csv))
        self.assertTrue(re.search('\\n33.100, 1, Target, 293.782, -1.535, 0.000, 0.000, 0.000, 0.000, 5.000, 0.000, 3.584', csv))

    def test_highway_driver(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'resources/xosc/highway_driver.xosc'), COMMON_ESMINI_ARGS)

        # Check entities are placed where they should be
        self.assertTrue(re.search('Loading .*highway_driver.xosc', log)  is not None)
        self.assertTrue(re.search('.*Ego New position:.*$\\n^.*Pos\\(8.38, 99.96, -0.14\\) Rot\\(1.57, 0.00, 0.00\\) roadId 0 laneId -3 s 100.00 offset 0.00 t -8.00', log, re.MULTILINE))
        self.assertTrue(re.search('.*Target1 New position:.*$\\n^.*Pos\\(8.72, 159.94, -0.27\\) Rot\\(1.56, 0.00, 0.00\\) roadId 0 laneId -3 s 160.00 offset 0.00 t -8.00', log, re.MULTILINE))
        self.assertTrue(re.search('.*Target2 New position:.*$\\n^.*Pos\\(5.45, 199.96, -0.35\\) Rot\\(1.56, 0.00, 0.00\\) roadId 0 laneId -2 s 200.00 offset 0.00 t -4.42', log, re.MULTILINE))
        self.assertTrue(re.search('.*Target3 New position:.*$\\n^.*Pos\\(12.42, 159.92, -0.27\\) Rot\\(1.56, 0.00, 0.00\\) roadId 0 laneId -4 s 160.00 offset 0.00 t -11.70', log, re.MULTILINE))
        self.assertTrue(re.search('.*Target4 New position:.*$\\n^.*Pos\\(9.21, 219.92, -0.38\\) Rot\\(1.56, 0.00, 0.00\\) roadId 0 laneId -3 s 220.00 offset 0.00 t -8.00', log, re.MULTILINE))
        self.assertTrue(re.search('.*Target5 New position:.*$\\n^.*Pos\\(13.35, 259.85, -0.45\\) Rot\\(1.56, 0.00, 0.00\\) roadId 0 laneId -4 s 260.00 offset 0.00 t -11.70', log, re.MULTILINE))
        self.assertTrue(re.search('.*Target6 New position:.*$\\n^.*Pos\\(9.91, 279.88, -0.49\\) Rot\\(1.56, 0.00, 0.00\\) roadId 0 laneId -3 s 280.00 offset 0.00 t -8.00', log, re.MULTILINE))
        self.assertTrue(re.search('.*Target7 New position:.*$\\n^.*Pos\\(29.67, 698.65, -0.95\\) Rot\\(1.46, 0.00, 0.00\\) roadId 0 laneId -2 s 700.00 offset 0.00 t -4.42', log, re.MULTILINE))
        self.assertTrue(re.search('.*Target8 New position:.*$\\n^.*Pos\\(33.23, 698.25, -0.95\\) Rot\\(1.46, 0.00, 0.00\\) roadId 0 laneId -3 s 700.00 offset 0.00 t -8.00', log, re.MULTILINE))
        self.assertTrue(re.search('.*Target9 New position:.*$\\n^.*Pos\\(36.90, 697.84, -0.95\\) Rot\\(1.46, 0.00, 0.00\\) roadId 0 laneId -4 s 700.00 offset 0.00 t -11.70', log, re.MULTILINE))

        # Check all lane changes occur as expected
        self.assertTrue(re.search('^.0.100.* LaneChangeAction_0 initState -> startTransition -> runningState', log, re.MULTILINE))
        self.assertTrue(re.search('^.2.100.* LaneChangeAction_0 runningState -> endTransition -> completeState', log, re.MULTILINE))
        self.assertTrue(re.search('^.9.500.* LaneChangeAction_1 initState -> startTransition -> runningState', log, re.MULTILINE))
        self.assertTrue(re.search('^.11.500.* LaneChangeAction_1 runningState -> endTransition -> completeState', log, re.MULTILINE))
        self.assertTrue(re.search('^.12.500.* LaneChangeAction_2 initState -> startTransition -> runningState', log, re.MULTILINE))
        self.assertTrue(re.search('^.14.500.* LaneChangeAction_2 runningState -> endTransition -> completeState', log, re.MULTILINE))
        self.assertTrue(re.search('^.22.800.* LaneChangeAction_3 initState -> startTransition -> runningState', log, re.MULTILINE))
        self.assertTrue(re.search('^.24.800.* LaneChangeAction_3 runningState -> endTransition -> completeState', log, re.MULTILINE))
        self.assertTrue(re.search('^.25.800.* LaneChangeAction_4 initState -> startTransition -> runningState', log, re.MULTILINE))
        self.assertTrue(re.search('^.27.800.* LaneChangeAction_4 runningState -> endTransition -> completeState', log, re.MULTILINE))
        self.assertTrue(re.search('^.31.300.* LaneChangeAction_5 initState -> startTransition -> runningState', log, re.MULTILINE))
        self.assertTrue(re.search('^.33.300.* LaneChangeAction_5 runningState -> endTransition -> completeState', log, re.MULTILINE))

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('\\n2.100, 0, Ego, 5.095, 152.272, -0.254, 1.564, 0.002, 0.000, 24.500, -0.042, 5.344', csv))
        self.assertTrue(re.search('\\n9.500, 0, Ego, 6.032, 256.098, -0.447, 1.559, 0.002, 0.000, 9.219, -0.000, 0.408', csv))
        self.assertTrue(re.search('\\n9.500, 2, Target2, 6.326, 279.121, -0.488, 1.557, 0.002, 0.000, 8.333, -0.000, 6.279', csv))
        self.assertTrue(re.search('\\n11.500, 0, Ego, 9.835, 274.183, -0.479, 1.558, 0.002, 0.000, 10.058, 0.272, 3.186', csv))
        self.assertTrue(re.search('\\n12.500, 0, Ego, 9.995, 285.929, -0.501, 1.557, 0.002, 0.000, 12.608, -0.000, 5.335', csv))
        self.assertTrue(re.search('\\n12.500, 4, Target4, 10.596, 324.076, -0.575, 1.553, 0.002, 0.000, 8.333, -0.000, 2.309', csv))
        self.assertTrue(re.search('\\n14.500, 0, Ego, 14.073, 310.885, -0.549, 1.555, 0.002, 0.000, 13.490, 0.156, 2.365', csv))
        self.assertTrue(re.search('\\n22.800, 0, Ego, 16.851, 426.601, -0.763, 1.537, 0.002, 0.000, 9.547, -0.001, 0.073', csv))
        self.assertTrue(re.search('\\n22.800, 5, Target5, 17.706, 449.796, -0.796, 1.531, 0.001, 0.000, 8.333, -0.001, 2.503', csv))
        self.assertTrue(re.search('\\n24.800, 0, Ego, 13.835, 445.486, -0.790, 1.532, 0.001, 0.000, 10.341, -0.266, 4.705', csv))
        self.assertTrue(re.search('\\n25.800, 0, Ego, 14.311, 457.362, -0.805, 1.529, 0.001, 0.000, 12.646, -0.001, 0.965', csv))
        self.assertTrue(re.search('\\n25.800, 6, Target6, 16.065, 494.783, -0.838, 1.518, 0.001, 0.000, 8.333, -0.001, 4.817', csv))
        self.assertTrue(re.search('\\n27.800, 0, Ego, 11.872, 482.641, -0.829, 1.522, 0.001, 0.000, 13.760, -0.148, 4.589', csv))
        self.assertTrue(re.search('\\n31.300, 0, Ego, 16.232, 554.865, -0.842, 1.499, 6.283, 0.000, 24.157, -0.001, 3.979', csv))
        self.assertTrue(re.search('\\n33.300, 0, Ego, 23.624, 602.437, -0.826, 1.484, 6.283, 0.000, 23.211, 0.045, 3.377', csv))
        self.assertTrue(re.search('\\n45.100, 0, Ego, 32.162, 688.648, -0.922, 1.461, 0.003, 0.000, 0.049, -0.001, 5.858', csv))

    def test_swarm(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'resources/xosc/swarm.xosc'), COMMON_ESMINI_ARGS + ' --seed 1')

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*swarm.xosc', log)  is not None)
        self.assertTrue(re.search('Using specified seed 1', log)  is not None)
        self.assertTrue(re.search('^.0.00.*Ego New position:.*$\\n^.*Pos\\(10.20, 299.87, -0.53\\) Rot\\(1.56, 0.00, 0.00\\) roadId 0 laneId -3 s 300.00 offset 0.00 t -8.00', log, re.MULTILINE))
        self.assertTrue(re.search('^.0.00.*Init Ego TeleportAction initState -> startTransition -> runningState', log, re.MULTILINE))
        self.assertTrue(re.search('^.0.00.*Init Ego LongitudinalAction runningState -> endTransition -> completeState', log, re.MULTILINE))

        # Check some scenario events
        self.assertTrue(re.search('^.0.00.* Swarm IR: 200.00, SMjA: 300.00, SMnA: 500.00, maxV: 75 vel: 30.00', log, re.MULTILINE))
        self.assertTrue(re.search('^.60.10.* SwarmStopTrigger: true, delay: 0.00, 60.1000 > 60.0000, edge: none', log, re.MULTILINE))
        # Check vehicle key positions
        csv = generate_csv()

        self.assertTrue(re.search('^40.00.*, 0, Ego, 33.31.*, 699.01.*, -0.95.*, 1.45.*, 0.00.*, 0.00.*, 10.00.*', csv, re.MULTILINE))
        # Random generators differ on platforms => random traffic will be repeatable only per platform
        if platform == "win32":
            self.assertTrue(re.search('^5.000, 0, Ego, 11.090, 349.861, -0.625, 1.550, 0.002, 0.000, 10.000, -0.000, 4.627', csv, re.MULTILINE))
            self.assertTrue(re.search('^5.000, 1, swarm_0, 5.455, 200.013, -0.348, 1.562, 0.002, 0.000, 30.000, -0.000, 1.315', csv, re.MULTILINE))
            self.assertTrue(re.search('^5.000, 2, swarm_1, -7.366, 400.878, -0.720, 4.684, 6.281, 0.000, 30.000, 0.001, 1.315', csv, re.MULTILINE))
            self.assertTrue(re.search('^5.000, 3, swarm_1\\+, -7.235, 405.326, -0.727, 4.683, 6.281, 0.000, 30.000, 0.000, 1.315', csv, re.MULTILINE))
            self.assertTrue(re.search('^19.100, 0, Ego, 15.857, 490.775, -0.835, 1.520, 0.001, 0.000, 10.000, -0.001, 5.360', csv, re.MULTILINE))
            self.assertTrue(re.search('^19.100, 31, swarm_24, -1.726, 329.960, -0.586, 4.694, 6.281, 0.000, 30.000, 0.000, 1.505', csv, re.MULTILINE))
            self.assertTrue(re.search('^19.100, 59, swarm_51, 41.946, 740.949, -1.075, 1.450, 0.003, 0.000, 30.000, 0.964, 2.288', csv, re.MULTILINE))
            self.assertTrue(re.search('^19.100, 60, swarm_51\\+, 41.224, 734.992, -1.059, 1.450, 0.003, 6.283, 30.000, 0.964, 2.288', csv, re.MULTILINE))
            self.assertTrue(re.search('^19.100, 61, swarm_51\\+\\+, 40.502, 729.036, -1.041, 1.450, 0.003, 6.283, 30.000, 0.964, 2.288', csv, re.MULTILINE))
            self.assertTrue(re.search('^19.100, 62, swarm_51\\+\\+\\+, 39.697, 722.384, -1.022, 1.450, 0.003, 6.283, 30.000, 0.964, 2.288', csv, re.MULTILINE))

        elif platform == "linux" or platform == "linux2":
            self.assertTrue(re.search('^14.000, 5, swarm_4, 18.132, 460.178, -0.808, 1.528, 0.001, 0.000, 30.000, -0.001, 3.869', csv, re.MULTILINE))
            self.assertTrue(re.search('^14.000, 11, swarm_9, -10.332, 235.059, -0.409, 4.702, 6.281, 0.000, 30.000, 0.000, 3.249', csv, re.MULTILINE))
            self.assertTrue(re.search('^14.000, 12, swarm_9\\+, -10.265, 241.059, -0.420, 4.701, 6.281, 0.000, 30.000, 0.000, 3.249', csv, re.MULTILINE))
            self.assertTrue(re.search('^14.000, 13, swarm_9\\+\\+, -10.197, 247.058, -0.430, 4.701, 6.281, 0.000, 30.000, 0.000, 3.249', csv, re.MULTILINE))
            self.assertTrue(re.search('^14.000, 14, swarm_9\\+\\+\\+, -10.117, 253.758, -0.442, 4.700, 6.281, 0.000, 30.000, 0.000, 3.249', csv, re.MULTILINE))
            self.assertTrue(re.search('^14.000, 15, swarm_10, 9.036, 409.992, -0.736, 1.540, 0.002, 0.000, 30.000, -0.001, 0.379', csv, re.MULTILINE))
            self.assertTrue(re.search('^14.000, 30, swarm_23, 13.871, 298.009, -0.524, 1.556, 0.002, 0.000, 30.000, -0.000, 4.185', csv, re.MULTILINE))
            self.assertTrue(re.search('^14.000, 31, swarm_23\\+, 13.806, 293.559, -0.516, 1.556, 0.002, 0.000, 30.000, 0.000, 4.185', csv, re.MULTILINE))
            self.assertTrue(re.search('^14.000, 36, swarm_28, 0.095, 555.285, -0.843, 4.640, 0.000, 0.000, 30.000, 0.000, 2.402', csv, re.MULTILINE))
            self.assertTrue(re.search('^29.000, 0, Ego, 22.523, 589.548, -0.829, 1.487, 6.283, 0.000, 10.000, -0.001, 5.474', csv, re.MULTILINE))
            self.assertTrue(re.search('^29.000, 18, swarm_13, 54.756, 838.004, -1.009, 1.429, 6.278, 0.000, 30.000, -0.001, 0.291', csv, re.MULTILINE))
            self.assertTrue(re.search('^29.000, 20, swarm_15, 20.793, 567.964, -0.838, 1.494, 6.283, 0.000, 10.021, -0.001, 5.690', csv, re.MULTILINE))
            self.assertTrue(re.search('^29.000, 55, swarm_44, 18.653, 538.164, -0.846, 1.504, 6.283, 0.000, 13.819, -0.001, 6.038', csv, re.MULTILINE))
            self.assertTrue(re.search('^29.000, 56, swarm_44\\+, 18.361, 533.723, -0.847, 1.506, 6.283, 6.283, 13.819, 0.000, 6.038', csv, re.MULTILINE))
            self.assertTrue(re.search('^29.000, 68, swarm_53, 16.135, 496.116, -0.839, 1.518, 0.001, 0.000, 18.013, -0.001, 5.875', csv, re.MULTILINE))
            self.assertTrue(re.search('^29.000, 86, swarm_67, 12.097, 392.129, -0.705, 1.544, 0.002, 0.000, 30.000, -0.001, 2.946', csv, re.MULTILINE))
            self.assertTrue(re.search('^29.000, 89, swarm_70, -5.470, 320.464, -0.567, 4.695, 6.281, 0.000, 30.000, 0.000, 5.158', csv, re.MULTILINE))


    def test_conflicting_domains(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/conflicting-domains.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*conflicting-domains.xosc', log))
        self.assertTrue(re.search('^.0.00.*Ego New position:.*$\\n^.*Pos\\(20.00, -1.53, 0.00\\) Rot\\(0.00, 0.00, 0.00\\) roadId 0 laneId -1 s 20.00 offset 0.00 t -1.53', log, re.MULTILINE))
        self.assertTrue(re.search('^.0.00.*Init Ego TeleportAction initState -> startTransition -> runningState', log, re.MULTILINE))
        self.assertTrue(re.search('^.0.00.*Init Ego LongitudinalAction initState -> startTransition -> runningState', log, re.MULTILINE))
        self.assertTrue(re.search('^.0.00.*TeleportAction runningState -> endTransition -> completeState', log, re.MULTILINE))

        # Check some scenario events
        self.assertTrue(re.search('^.2.00.* Stopping Init Ego LongitudinalAction on conflicting Longitudinal domain\\(s\\)', log, re.MULTILINE))
        self.assertTrue(re.search('^.2.00.* Speed action 2 initState -> startTransition -> runningState', log, re.MULTILINE))
        self.assertTrue(re.search('^.2.00.* Lane offset action 1 initState -> startTransition -> runningState', log, re.MULTILINE))

        self.assertTrue(re.search('^.4.10.* Stopping object Ego Lane offset action 1 on conflicting Lateral domain\\(s\\)', log, re.MULTILINE))
        self.assertTrue(re.search('^.4.10.* Lane offset action 1 runningState -> endTransition -> completeState', log, re.MULTILINE))
        self.assertTrue(re.search('^.4.10.* Lane offset action 2 initState -> startTransition -> runningState', log, re.MULTILINE))

        self.assertTrue(re.search('^.5.800.* Lane offset action 2 runningState -> endTransition -> completeState', log, re.MULTILINE))
        self.assertTrue(re.search('^.9.000.* Speed action 2 runningState -> endTransition -> completeState', log, re.MULTILINE))
        self.assertTrue(re.search('^.9.000.* Stop condition: true, delay: 4.00, speed: 20.00 >= 20.00, edge: none', log, re.MULTILINE))
        self.assertTrue(re.search('^.13.000.* Stop condition: true', log, re.MULTILINE))

        # Check vehicle key positions
        csv = generate_csv()

        self.assertTrue(re.search('^4.000, 0, Ego, 36.253, -0.686, 0.000, 0.105, 0.000, 0.000, 7.974, 0.003, 2.455', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.100, 0, Ego, 37.077, -0.600, 0.000, 0.105, 0.000, 0.000, 8.240, 0.002, 4.809', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.200, 0, Ego, 37.928, -0.600, 0.000, 0.000, 0.000, 0.000, 8.514, -0.354, 0.959', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.500, 0, Ego, 51.725, -1.488, 0.000, 6.249, 0.000, 0.000, 12.500, 0.035, 2.677', csv, re.MULTILINE))

    def test_follow_ghost(self): # MODIFIED CSV POSITIONS
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'resources/xosc/follow_ghost.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*follow_ghost.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.3.100.* SpeedEvent1 complete after 1 execution', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.3.600.* LaneChangeCondition1: true, delay: 0.00, 3.6000 > 3.5000, edge: rising', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.13.600.* StopCondition: true, delay: 6.00, StopEvent, COMPLETE / END_TRANSITION == COMPLETE, edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.19.600.* StopCondition: true$', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^-0.500, 1, Ego_ghost, 8.213, 60.470, -0.057, 1.567, 0.002, 0.000, 10.000, -0.000, 4.867', csv, re.MULTILINE))
        self.assertTrue(re.search('^2.100, 1, Ego_ghost, 8.400, 104.020, -0.146, 1.566, 0.002, 0.000, 23.000, -0.000, 3.632', csv, re.MULTILINE))
        self.assertTrue(re.search('^2.500, 0, Ego, 8.279, 77.127, -0.088, 1.567, 0.002, 6.283, 18.231, -0.000, 1.119', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.500, 0, Ego, 6.280, 180.365, -0.311, 1.644, 0.002, 0.000, 27.778, -0.007, 3.736', csv, re.MULTILINE))
        self.assertTrue(re.search('^13.000, 1, Ego_ghost, 11.305, 359.873, -0.645, 1.549, 0.002, 0.000, 6.000, -0.000, 0.420', csv, re.MULTILINE))
        self.assertTrue(re.search('^13.500, 0, Ego, 11.002, 345.614, -0.617, 1.551, 0.002, 0.000, 10.000, -0.000, 0.133', csv, re.MULTILINE))

    def test_follow_ghost_override_demo(self):
        log, _, _, _ = run_scenario(
            os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/follow_ghost_override_demo.xosc'),
            COMMON_ESMINI_ARGS)

        for action in ('BrakeAction', 'AccelerateAction', 'SteerAction', 'ReleaseAction'):
            self.assertIn(action + ' runningState -> endTransition -> completeState', log)
        self.assertIn('Ghost restart done', log)
        self.assertRegex(log, r'(?m)^\[17\.000\].* Quit: true$')

        csv_lines = generate_csv().splitlines()
        self.assertIn('1.500, 0, Ego, 125.833, -11.500, 0.000, 0.000, 0.000, 0.000, 13.889, 0.000, 0.660', csv_lines)
        self.assertIn('4.500, 0, Ego, 148.658, -11.500, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 5.356', csv_lines)
        self.assertIn('6.000, 0, Ego, 149.538, -11.500, 0.000, 0.000, 0.000, 0.000, 2.200, 0.000, 2.216', csv_lines)
        self.assertIn('8.500, 0, Ego, 173.227, -11.401, 0.000, 0.036, 0.000, 0.000, 15.300, 0.040, 4.529', csv_lines)
        self.assertIn('9.500, 0, Ego, 186.829, -9.606, 0.000, 0.260, 0.000, 0.000, 11.400, 0.120, 5.002', csv_lines)
        self.assertIn('10.000, 0, Ego, 191.362, -8.040, 0.000, 0.395, 0.000, 0.000, 8.400, 0.150, 5.292', csv_lines)
        self.assertIn('10.500, 0, Ego, 195.449, -7.121, 0.000, 0.119, 0.000, 0.000, 8.400, -0.149, 4.726', csv_lines)
        self.assertIn('16.500, 0, Ego, 245.814, -8.044, 0.000, 0.001, 0.000, 0.000, 8.400, -0.001, 4.213', csv_lines)

    def test_heading_trig(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/traj-heading-trig.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*traj-heading-trig.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.0.100.* MyLaneChangeEvent standbyState -> startTransition -> runningState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.1.500.* MyAlignOrientationStartCondition: true, delay: 0.00, distance 0.56 < tolerance \\(1.50\\), orientation \\[0.05, 0.00, 0.00\\] \\(tolerance 0.05\\), edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.12.700.* MyStopCondition: true, delay: 0.00, distance 0.56 < tolerance \\(1.00\\), orientation \\[0.95, 0.00, 0.00\\] \\(tolerance 0.05\\), edge: none', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^1.400, 0, Car0, 439.437, -1.051, 0.000, 0.048, 0.000, 0.000, 13.889, 0.007, 5.290', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 0, Car0, 440.824, -0.978, 0.000, 0.000, 0.000, 0.000, 13.889, -0.102, 2.975', csv, re.MULTILINE))
        self.assertTrue(re.search('^12.700, 0, Car0, 582.401, 41.634, 0.000, 0.955, 0.000, 0.000, 13.889, 0.030, 1.313', csv, re.MULTILINE))

    def test_relative_speed_trig(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/direction_dimension_trig.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*direction_dimension_trig.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.2.800.* EgoAccelRelCondition: true, delay: 0.00, relative_speed: -7.98 > -8.00, edge: rising', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.2.800.* EgoAccelRelEvent standbyState -> startTransition -> runningState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.4.800.* EgoAccelRelEvent runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^0.100, 1, OverTaker, 90.008, 19.989, 0.000, 5.356, 0.000, 0.000, 0.140, 0.000, 0.040', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 0, Ego, 50.997, -1.920, 0.000, 0.080, 0.000, 0.000, 10.000, 0.000, 2.857', csv, re.MULTILINE))
        self.assertTrue(re.search('^2.800, 0, Ego, 77.911, 0.233, 0.000, 0.080, 0.000, 0.000, 10.000, 0.000, 4.602', csv, re.MULTILINE))
        self.assertTrue(re.search('^2.800, 1, OverTaker, 93.410, 15.453, 0.000, 5.356, 0.000, 0.000, 3.920, 0.000, 3.674', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.300, 0, Ego, 98.096, 1.848, 0.000, 0.080, 0.000, 0.000, 17.500, 0.000, 1.770', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.300, 1, OverTaker, 97.946, 9.405, 0.000, 5.356, 0.000, 0.000, 6.020, 0.000, 0.141', csv, re.MULTILINE))

    def test_lane_change_at_hw_exit(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/highway_exit.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*highway_exit.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.3.400.* position trigger: true, delay: 0.00, distance 1.00 < tolerance \\(2.00\\), edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.3.400.* slowdown initState -> startTransition -> runningState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.3.400.* position trigger: true, delay: 1.00, distance 1.00 < tolerance \\(2.00\\), edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.4.400.* position trigger: true$', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.4.400.* Event slowdown event ended, overwritten by event lanechange event', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^3.400, 0, Ego, 129.000, -4.500, 0.000, 0.000, 0.000, 0.000, 35.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.400, 1, Target, 149.000, -4.500, 0.000, 0.000, 0.000, 0.000, 35.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.400, 0, Ego, 164.000, -4.500, 0.000, 0.000, 0.000, 0.000, 35.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.400, 1, Target, 182.509, -4.500, 0.000, 0.000, 0.000, 0.000, 31.250, 0.000, 2.201', csv, re.MULTILINE))
        self.assertTrue(re.search('^7.000, 0, Ego, 255.000, -4.500, 0.000, 0.000, 0.000, 0.000, 35.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^7.000, 1, Target, 263.726, -6.681, 0.000, 6.248, 0.000, 0.000, 31.250, 0.001, 1.866', csv, re.MULTILINE))
        self.assertTrue(re.search('^11.500, 0, Ego, 412.500, -4.500, 0.000, 0.000, 0.000, 0.000, 35.000, 0.000, 0.177', csv, re.MULTILINE))
        self.assertTrue(re.search('^11.500, 1, Target, 400.708, -30.906, 0.000, 5.933, 0.000, 0.000, 31.250, 0.000, 1.528', csv, re.MULTILINE))

    def test_lane_change_clothoid(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'resources/xosc/lane-change_clothoid_based_trajectory.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*lane-change_clothoid_based_trajectory.xosc', log)  is not None)
        self.assertTrue(re.search('^.*Adding clothoid\\(x=0.00 y=0.00 h=0.00 curv=0.01 curvDot=0.00 len=15.00 startTime=0.00 stopTime=0.00\\)', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.*Adding clothoid\\(x=0.00 y=0.00 h=0.00 curv=0.00 curvDot=0.00 len=5.00 startTime=0.00 stopTime=0.00\\)', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.*Adding clothoid\\(x=0.00 y=0.00 h=0.00 curv=-0.01 curvDot=0.00 len=15.00 startTime=0.00 stopTime=0.00\\)', log, re.MULTILINE)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.3.200.* LaneChangeCondition2: true, delay: 0.00, LaneChangeEvent1, COMPLETE / END_TRANSITION == COMPLETE, edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.3.600.* LaneChangeCondition3: true, delay: 0.00, LaneChangeEvent2, COMPLETE / END_TRANSITION == COMPLETE, edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.4.700.* LaneChangeEvent3 runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.7.000.* StopCondition: true, delay: 1.00, 7.0000 < 7.0000, edge: falling', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.7.100.* StopCondition: false, delay: 1.00, 7.1000 < 7.0000, edge: falling', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.8.000.* StopCondition: true', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.8.000.* storyBoard runningState -> stopTransition -> completeState', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^2.000, 0, Car, 77.778, -1.535, 0.000, 0.000, 0.000, 0.000, 13.889, 0.000, 3.967', csv, re.MULTILINE))
        self.assertTrue(re.search('^2.100, 0, Car, 79.167, -1.535, 0.000, 0.000, 0.000, 0.000, 13.889, 0.000, 1.652', csv, re.MULTILINE))
        self.assertTrue(re.search('^2.200, 0, Car, 80.556, -1.525, 0.000, 0.014, 0.000, 0.000, 13.889, 0.030, 5.620', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.200, 0, Car, 94.385, -0.371, 0.000, 0.150, 0.000, 0.000, 13.889, 0.024, 1.320', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.100, 0, Car, 106.775, 1.258, 0.000, 0.081, 0.000, 0.000, 13.889, -0.030, 5.619', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.600, 0, Car, 113.711, 1.576, 0.000, 0.011, 0.000, 0.000, 13.889, -0.030, 0.327', csv, re.MULTILINE))

    def test_action_dynamics(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/test_action_dynamics.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*test_action_dynamics.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('.2.100.* LaneChange1Condition: true, delay: 0.00, 2.1000 > 2.0000, edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('.16.500.* LaneChange2Event complete after 1 execution', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('.21.700.* LaneChange3Event complete after 1 execution', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('.23.100.* LaneOffset1Condition: true, delay: 0.00, 23.1000 > 23.0000, edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('.26.200.* QuitCondition: true, delay: 3.00, LaneOffset1Event, COMPLETE / END_TRANSITION == END_TRANSITION, edge: rising', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('.29.200.* QuitCondition: true', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^2.000, 0, Car, 30.000, 1.535, 0.000, 6.283, 0.000, 0.000, 10.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^2.100, 0, Car, 31.000, 1.535, 0.000, 0.000, 0.000, 0.000, 10.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^2.200, 0, Car, 31.997, 1.454, 0.000, 6.202, 0.000, 0.000, 10.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.400, 0, Car, 65.897, -1.965, 0.000, 6.126, 0.000, 0.000, 5.050', csv, re.MULTILINE))
        self.assertTrue(re.search('^7.000, 0, Car, 68.659, -2.454, 0.000, 6.093, 0.000, 0.000, 4.150', csv, re.MULTILINE))
        self.assertTrue(re.search('^7.100, 0, Car, 69.066, -2.535, 0.000, 0.000, 0.000, 0.000, 4.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^14.400, 0, Car, 98.064, 0.096, 0.000, 0.154, 0.000, 0.000, 4.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^16.400, 0, Car, 105.969, 1.329, 0.000, 0.153, 0.000, 0.000, 4.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^16.500, 0, Car, 106.365, 1.344, 0.000, 6.283, 0.000, 0.000, 4.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^16.600, 0, Car, 106.765, 1.344, 0.000, 6.283, 0.000, 0.000, 4.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^18.000, 0, Car, 112.353, 1.070, 0.000, 6.150, 0.000, 0.000, 4.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^18.100, 0, Car, 112.749, 1.009, 0.000, 6.136, 0.000, 0.000, 4.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^18.200, 0, Car, 113.144, 0.942, 0.000, 6.122, 0.000, 0.000, 4.010', csv, re.MULTILINE))
        self.assertTrue(re.search('^22.500, 0, Car, 138.691, -1.529, 0.000, 6.283, 0.000, 0.000, 7.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^24.800, 0, Car, 154.791, 0.463, 0.000, 0.259, 0.000, 0.000, 7.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^26.000, 0, Car, 163.191, 1.949, 0.000, 0.039, 0.000, 0.000, 7.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^26.100, 0, Car, 163.891, 1.967, 0.000, 0.011, 0.000, 0.000, 7.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^26.200, 0, Car, 164.591, 1.968, 0.000, 6.283, 0.000, 0.000, 7.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^26.300, 0, Car, 165.291, 1.968, 0.000, 6.283, 0.000, 0.000, 7.000', csv, re.MULTILINE))


    def test_route_lane_change(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/route_lane_change.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*route_lane_change.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('.*Added route waypoint 0, 0.00: road_id 2 lane_id -1 s 100.00 \\(scenario\\)', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('.*Added route waypoint 1, 209.10: road_id 15 lane_id -1 s 4.91 \\(intermediate\\)', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('.*Added route waypoint 2, 224.06: road_id 1 lane_id -1 s 5.00 \\(scenario\\)', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('.0.000.* Pos\\(22.11, 6.78, 0.00\\) Rot\\(4.89, 0.00, 0.00\\) roadId 2 laneId -1 s 302.00 offset 0.00 t -1.75', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('.31.600.* LaneChangeCondition6: true$', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('.35.600.* QuitCondition: true, delay: 3.00, LaneChangeEvent6, COMPLETE / END_TRANSITION == END_TRANSITION, edge: rising', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('.38.600.* QuitCondition: true$', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^1.000, 0, Car, 27.454, -1.614, 0.000, 5.835, 0.000, 0.000, 10.000, 0.324, 3.439', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.300, 0, Car, 49.513, 1.797, 0.000, 0.243, 0.000, 0.000, 10.000, 0.000, 0.038', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.400, 0, Car, 49.754, 1.894, 0.000, 0.243, 0.000, 0.000, 10.000, 0.000, 2.895', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.500, 0, Car, 49.754, 1.894, 0.000, 0.243, 0.000, 0.000, 0.000, 0.000, 2.895', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.600, 0, Car, 49.754, 1.894, 0.000, 0.243, 0.000, 0.000, 0.000, 0.000, 2.895', csv, re.MULTILINE))
        self.assertTrue(re.search('^7.100, 0, Car, 27.703, 0.351, 0.000, 5.785, 0.000, 0.000, 10.000, 0.395, 0.645', csv, re.MULTILINE))
        self.assertTrue(re.search('^8.700, 0, Car, 43.158, 2.421, 0.000, 0.232, 0.000, 0.000, 10.000, -0.019, 2.377', csv, re.MULTILINE))
        self.assertTrue(re.search('^14.700, 0, Car, 20.436, -4.114, 0.000, 3.669, 0.000, 0.000, 10.000, -0.344, 2.996', csv, re.MULTILINE))
        self.assertTrue(re.search('^16.800, 0, Car, -0.102, -8.263, 0.000, 3.287, 0.000, 0.000, 10.000, 0.000, 0.164', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.500, 0, Car, 29.889, -28.329, 0.000, 1.936, 0.000, 0.000, 10.000, -0.049, 1.909', csv, re.MULTILINE))
        self.assertTrue(re.search('^23.300, 0, Car, 21.742, 8.758, 0.000, 1.753, 0.000, 0.000, 10.000, -0.000, 3.666', csv, re.MULTILINE))
        self.assertTrue(re.search('^27.800, 0, Car, 16.505, -3.142, 0.000, 3.199, 0.000, 0.000, 10.000, 0.008, 0.291', csv, re.MULTILINE))
        self.assertTrue(re.search('^35.400, 0, Car, 23.812, 1.251, 0.000, 5.235, 0.000, 0.000, 10.000, 0.339, 3.805', csv, re.MULTILINE))
        self.assertTrue(re.search('^38.200, 0, Car, 49.939, 0.249, 0.000, 0.193, 0.000, 0.000, 10.000, 0.000, 2.124', csv, re.MULTILINE))
        self.assertTrue(re.search('^38.300, 0, Car, 50.070, 0.275, 0.000, 0.193, 0.000, 0.000, 10.000, 0.000, 4.981', csv, re.MULTILINE))
        self.assertTrue(re.search('^38.400, 0, Car, 50.070, 0.275, 0.000, 0.193, 0.000, 0.000, 0.000, 0.000, 4.981', csv, re.MULTILINE))


    def test_drop_bike(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'resources/xosc/drop-bike.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*drop-bike.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('.4.400.* drop trigger: true, delay: 0.00, 4.4000 > 4.3000, edge: none', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^4.300, 1, Target, 216.500, -1.535, 0.000, 0.000, 0.000, 0.000, 40.000, 0.000, 2.162', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.300, 2, bike, 215.300, -2.135, 0.200, 1.570, 0.000, 0.000, 40.000, 0.000, 5.588', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.400, 2, bike, 219.300, -2.135, 0.100, 1.570, 0.000, 1.570, 0.000, 0.000, 5.588', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.500, 2, bike, 219.300, -2.135, 0.100, 1.570, 0.000, 1.570, 0.000, 0.000, 5.588', csv, re.MULTILINE))

    def test_speed_over_distance(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/speed_over_distance.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*speed_over_distance.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.10.100.* SpeedChangeCondition2: true, delay: 0.00, distance 0.03 < tolerance \\(1.00\\), edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.26.800.* SpeedChangeCondition3: true, delay: 0.00, distance 0.86 < tolerance \\(1.00\\), edge: none', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^5.000, 0, Car, 32.233, -1.535, 0.000, 0.000, 0.000, 0.000, 10.928', csv, re.MULTILINE))
        self.assertTrue(re.search('^10.100, 0, Car, 100.972, -1.535, 0.000, 0.000, 0.000, 0.000, 13.889', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.700, 0, Car, 180.417, -1.535, 0.000, 0.000, 0.000, 0.000, 2.778', csv, re.MULTILINE))
        self.assertTrue(re.search('^28.000, 0, Car, 204.018, -1.535, 0.000, 0.000, 0.000, 0.000, 3.959', csv, re.MULTILINE))
        self.assertTrue(re.search('^34.800, 0, Car, 301.111, -1.535, 0.000, 0.000, 0.000, 0.000, 22.222', csv, re.MULTILINE))

    def test_collision_condition1(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/test-collision-detection.xosc'), COMMON_ESMINI_ARGS + \
            '--disable_controllers')

        # Explicit collision detection in condition when global collision detection is disabled

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*test-collision-detection.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.5.300.* CollisionTrigger: true, delay: 0.00, 1 collision\\(s\\): Ego and NPC2, edge: none', log, re.MULTILINE)  is not None)
        self.assertFalse(re.search('^.6.300.* Collision between Ego and NPC1', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.6.300.* CollisionTrigger: true, delay: 0.00, 2 collision\\(s\\): Ego and NPC1, Ego and NPC2, edge: none', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()

        self.assertTrue(re.search('^20.000, 0, Ego, 110.000, -0.035, 0.000, 0.000, 0.000, 0.000, 5.000, 0.000, 2.971', csv, re.MULTILINE))
        self.assertTrue(re.search('^20.000, 1, NPC1, 60.000, -1.535, 0.000, 0.000, 0.000, 0.000, 1.000, 0.000, 0.594', csv, re.MULTILINE))
        self.assertTrue(re.search('^20.000, 2, NPC2, 30.000, 1.535, 0.000, 3.142, 0.000, 0.000, 1.000, 0.000, 0.594', csv, re.MULTILINE))

    def test_collision_condition2(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/test-collision-detection.xosc'), COMMON_ESMINI_ARGS + \
            '--disable_controllers --collision')

        # Same as previous, but making use of enabled global collision detection in condition

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*test-collision-detection.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.5.300.* Collision between Ego and NPC2', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.5.300.* CollisionTrigger: true, delay: 0.00, 1 collision\\(s\\): Ego and NPC2, edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.6.300.* Collision between Ego and NPC1', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.6.300.* CollisionTrigger: true, delay: 0.00, 2 collision\\(s\\): Ego and NPC1, Ego and NPC2, edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.7.100.* Collision between Ego and NPC2 dissolved', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^20.000, 0, Ego, 110.000, -0.035, 0.000, 0.000, 0.000, 0.000, 5.000, 0.000, 2.971', csv, re.MULTILINE))
        self.assertTrue(re.search('^20.000, 1, NPC1, 60.000, -1.535, 0.000, 0.000, 0.000, 0.000, 1.000, 0.000, 0.594', csv, re.MULTILINE))
        self.assertTrue(re.search('^20.000, 2, NPC2, 30.000, 1.535, 0.000, 3.142, 0.000, 0.000, 1.000, 0.000, 0.594', csv, re.MULTILINE))

        # osg viewer, which replayer depends on, fails on CI headless mac system
        if sys.platform != "darwin":
            if check_config_bool_true("USE_OSG"):
                log = run_replayer(COMMON_REPLAYER_ARGS + '--collision continue --time_scale 100')
                self.assertTrue(re.search('Collision between Ego \\(id 0\\) and NPC2 \\(id 2\\) at time 5.30.', log, re.MULTILINE)  is not None)
                self.assertTrue(re.search('Relative speed 14.40 km/h', log, re.MULTILINE)  is not None)
                self.assertTrue(re.search('Angle -180.00 degrees \\(ego to target\\)', log, re.MULTILINE)  is not None)
                self.assertTrue(re.search('Collision between Ego \\(id 0\\) and NPC1 \\(id 1\\) at time 6.30.', log, re.MULTILINE)  is not None)
                self.assertTrue(re.search('Relative speed 14.40 km/h', log, re.MULTILINE)  is not None)
                self.assertTrue(re.search('Angle 0.00 degrees \\(ego to target\\)', log, re.MULTILINE)  is not None)
            else:
                print('skipping collision checks due to disabled OSG support and hence missing replayer ', end='', file=sys.stderr)
        else:
            print('skipping collision checks on mac due to replayer graphics dependencies not working on CI macOS image ', end='', file=sys.stderr)

    def test_add_delete_entity(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/add_delete_entity.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*add_delete_entity.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.2.000.* Failed to activate obj Car1. Already active \\(1 instances in active list\\)', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.3.100.* Added entity Car2', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.4.100.* AddBoxEvent complete after 1 execution', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.7.100.* Deleted entity Car2', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.9.100.* Failed to deactivate obj Car2. Already inactive \\(0 in active list\\)', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.10.100.* Deleted entity Car1', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.12.100.* Added entity Car1', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.16.400.* Deleted entity Car1', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.16.500.* QuitCondition: true, delay: 2.00, DeleteCar1Event2-ExpectedToSucceed, COMPLETE / END_TRANSITION == COMPLETE, edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.18.500.* QuitCondition: true', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^3.100, 0, Car1, 70.278, -1.535, 0.000, 0.000, 0.000, 0.000, 19.444', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.100, 1, Car2, 90.000, -1.535, 0.000, 0.000, 0.000, 0.000, 19.444', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.000, 0, Car1, 87.778, -1.535, 0.000, 0.000, 0.000, 0.000, 19.444', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.000, 1, Car2, 107.500, -1.535, 0.000, 0.000, 0.000, 0.000, 19.444', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.100, 0, Car1, 89.722, -1.535, 0.000, 0.000, 0.000, 0.000, 19.444, 0.000, 1.583', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.100, 1, Car2, 109.444, -1.535, 0.000, 0.000, 0.000, 0.000, 19.444, 0.000, 5.290', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.100, 2, Box1, 130.000, -3.910, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.200, 0, Car1, 91.667, -1.535, 0.000, 0.000, 0.000, 0.000, 19.444', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.200, 1, Car2, 111.389, -1.535, 0.000, 0.000, 0.000, 0.000, 19.444', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.200, 2, Box1, 130.000, -3.910, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^7.000, 0, Car1, 146.111, -1.535, 0.000, 0.000, 0.000, 0.000, 19.444', csv, re.MULTILINE))
        self.assertTrue(re.search('^7.000, 1, Car2, 165.833, -1.535, 0.000, 0.000, 0.000, 0.000, 19.444', csv, re.MULTILINE))
        self.assertTrue(re.search('^7.100, 0, Car1, 148.056, -1.535, 0.000, 0.000, 0.000, 0.000, 19.444', csv, re.MULTILINE))
        self.assertTrue(re.search('^15.800, 0, Car1, 498.333, -1.535, 0.000, 0.000, 0.000, 0.000, 19.444', csv, re.MULTILINE))
        self.assertTrue(re.search('^15.900, 0, Car1, 500.000, -1.535, 0.000, 0.000, 0.000, 0.000, 19.444', csv, re.MULTILINE))
        self.assertTrue(re.search('^16.000, 0, Car1, 500.000, -1.535, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^16.100, 0, Car1, 500.000, -1.535, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))

    def test_multi_lane_changes(self):
        # Preserve the sub-0.1 m trigger windows used by this test.
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/multi_lane_changes.xosc'), COMMON_ESMINI_ARGS + '--fixed_timestep 0.01')

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*multi_lane_changes.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.0.010.* act_start: true, delay: 0.00, 0.0100 > 0.0000, edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.1.140.* start_trigger1: true, delay: 0.00, rel_dist: 0.08 < 0.10, edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.3.350.* start_trigger2: true, delay: 0.00, rel_dist: 0.08 < 0.10, edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.6.350.* start_trigger: true, delay: 0.00, cut in act, COMPLETE / END_TRANSITION == END_TRANSITION, edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.7.350.* start_trigger3: true$', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.15.330.* start_trigger6: true, delay: 0.00, HWT: 1.00 > 1.00, edge none', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^5.500, 0, Ego, 109.028, -6.000, 0.000, 0.000, 0.000, 0.000, 15.278', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.560, 1, Target1, 120.051, -6.000, 0.000, 0.000, 0.000, 0.000, 15.278, 0.000, 5.954', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.560, 2, Target2, 129.944, -6.000, 0.000, 0.000, 0.000, 0.000, 15.278, 0.000, 3.937', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.560, 3, Target3, 141.793, -6.000, 0.000, 0.000, 0.000, 0.000, 16.624, 0.000, 5.180', csv, re.MULTILINE))
        self.assertTrue(re.search('^12.200, 0, Ego, 211.389, -6.000, 0.000, 0.000, 0.000, 0.000, 15.278, 0.000, 4.752', csv, re.MULTILINE))
        self.assertTrue(re.search('^12.200, 1, Target1, 247.840, -9.275, 0.000, 0.106, 0.000, 0.000, 22.609, 0.020, 1.403', csv, re.MULTILINE))
        self.assertTrue(re.search('^12.200, 2, Target2, 234.910, -2.055, 0.000, 0.038, 0.000, 0.000, 20.711, -0.034, 3.218', csv, re.MULTILINE))
        self.assertTrue(re.search('^12.200, 3, Target3, 243.594, -6.000, 0.000, 0.000, 0.000, 0.000, 15.278, 0.000, 0.729', csv, re.MULTILINE))
        self.assertTrue(re.search('^20.000, 0, Ego, 330.556, -6.000, 0.000, 0.000, 0.000, 0.000, 15.278, 0.000, 5.936', csv, re.MULTILINE))
        self.assertTrue(re.search('^20.000, 1, Target1, 374.460, -6.000, 0.000, 0.000, 0.000, 0.000, 15.278, 0.000, 5.479', csv, re.MULTILINE))
        self.assertTrue(re.search('^20.000, 2, Target2, 389.874, -6.000, 0.000, 0.000, 0.000, 0.000, 15.278, 0.000, 0.384', csv, re.MULTILINE))
        self.assertTrue(re.search('^20.000, 3, Target3, 362.760, -6.000, 0.000, 0.000, 0.000, 0.000, 15.278, 0.000, 1.913', csv, re.MULTILINE))

    def test_init_cases(self): # MODIFIED EGO_GHOST WHEEL ANGLE ON -1.800 from 0.025 -> 0.000
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/init_test.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*init_test.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.-2.000.* Ego New position:\\n.-2.000.* Pos\\(200.00, -1.53, 0.00\\) '\
            'Rot\\(0.00, 0.00, 0.00\\) roadId 1 laneId -1 s 200.00 offset 0.00 t -1.53', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.-2.000.* OverTaker2 New position:\\n.-2.000.* Pos\\(280.00, -1.53, 0.00\\) '\
            'Rot\\(0.00, 0.00, 0.00\\) roadId 1 laneId -1 s 280.00 offset 0.00 t -1.53', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.-2.000.* Ego_ghost New position:\\n.-2.000.* Pos\\(200.00, -1.53, 0.00\\) '\
            'Rot\\(0.00, 0.00, 0.00\\) roadId 1 laneId -1 s 200.00 offset 0.00 t -1.53', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.-2.000.* Init OverTaker1 LongitudinalAction runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.1.000.* Init OverTaker1 RoutingAction runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^-2.000, 0, Ego, 200.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^-2.000, 1, OverTaker1, 250.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^-2.000, 2, OverTaker2, 280.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^-2.000, 3, Ego_ghost, 200.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^-1.900, 0, Ego, 200.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^-1.900, 1, OverTaker1, 250.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^-1.900, 2, OverTaker2, 280.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^-1.900, 3, Ego_ghost, 200.995, -1.433, 0.000, 0.103, 0.000, 0.000, 10.000, 0.296, 2.857', csv, re.MULTILINE))
        self.assertTrue(re.search('^-1.800, 0, Ego, 200.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^-1.800, 1, OverTaker1, 250.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^-1.800, 2, OverTaker2, 280.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^-1.800, 3, Ego_ghost, 201.990, -1.330, 0.000, 0.103, 0.000, 0.000, 10.000, 0.000, 5.714', csv, re.MULTILINE))

        self.assertTrue(re.search('^-0.500, 0, Ego, 200.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^-0.500, 1, OverTaker1, 250.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^-0.500, 2, OverTaker2, 280.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^-0.500, 3, Ego_ghost, 214.921, 0.000, 0.000, 0.103, 0.000, 0.000, 10.000, 0.000, 5.158', csv, re.MULTILINE))

        self.assertTrue(re.search('^0.000, 0, Ego, 200.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 1, OverTaker1, 250.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 2, OverTaker2, 280.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 3, Ego_ghost, 219.895, 0.512, 0.000, 0.103, 0.000, 0.000, 10.000, 0.000, 0.594', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 0, Ego, 201.000, -1.520, 0.000, 0.020, 0.000, 0.000, 10.000, 0.061, 5.714', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 1, OverTaker1, 251.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 2.857', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 2, OverTaker2, 281.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 2.857', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 3, Ego_ghost, 220.890, 0.614, 0.000, 0.103, 0.000, 0.000, 10.000, 0.000, 3.451', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 0, Ego, 201.999, -1.486, 0.000, 0.038, 0.000, 0.000, 10.000, 0.051, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 1, OverTaker1, 252.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 5.714', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 2, OverTaker2, 282.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 5.714', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 3, Ego_ghost, 221.885, 0.716, 0.000, 0.103, 0.000, 0.000, 10.000, 0.000, 0.025', csv, re.MULTILINE))

    def test_reverse_lane_change(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/reverse_lane_change.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*reverse_lane_change.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.1.100.* reverse_trigger: true, delay: 0.00, 1.1000 > 1.0000, edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.5.100.* lateral_event_trigger: true, delay: 0.00, 5.1000 > 5.0000, edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.5.500.* reverse_event complete after 1 execution', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.8.100.* lateral_event complete after 1 execution', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^2.000, 0, Ego, 276.775, -1.535, 0.000, 0.000, 0.000, 0.000, 11.074, 0.000, 1.103', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.200, 0, Ego, 283.873, -1.535, 0.000, 0.000, 0.000, 0.000, 0.816, 0.000, 2.531', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.300, 0, Ego, 283.854, -1.535, 0.000, 0.000, 0.000, 0.000, -0.183, 0.000, 2.479', csv, re.MULTILINE))
        self.assertTrue(re.search('^7.000, 0, Ego, 242.643, 0.599, 0.000, 6.177, 0.000, 0.000, -13.889, -0.005, -2.447', csv, re.MULTILINE))
        self.assertTrue(re.search('^10.100, 0, Ego, 199.627, 1.535, 0.000, 0.000, 0.000, 0.000, -13.889, -0.000, -6.082', csv, re.MULTILINE))

    def test_ghost_restart(self): # MODIFIED GHOST POSITION AT 1.100 AND EGO POS AT 5.000
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/ghost_restart.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*ghost_restart.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.-0.500.* Pos\\(50.00, -11.50, 0.00\\) Rot\\(0.00, 0.00, 0.00\\) roadId 1 laneId -4 s 50.00 offset 0.00 t -11.50', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.1.000.* Set parameter myparam = true', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.1.100.* new parameter: true, delay: 0.00, myparam true == true, edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.1.100.* new parameter: true$', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.1.100.* Pos\\(61.00, -11.50, 0.00\\) Rot\\(0.00, 0.00, 0.00\\) roadId 1 laneId -4 s 61.00 offset -0.00 t -11.50', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.1.100.* AddedGhostTeleport runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.2.600.* newspeed runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^-0.500, 0, Ego, 50.000, -11.500, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^-0.500, 1, Ego_ghost, 50.000, -11.500, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.000, 1, Ego_ghost, 64.938, -10.800, 0.000, 0.176, 0.000, 0.000, 10.000, 0.000, 4.020', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.000, -1, Ego_ghost_-1, 65.000, -11.500, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 5.158', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.100, 1, Ego_ghost, 65.923, -10.625, 0.000, 0.176, 0.000, 0.000, 10.000, 0.000, 0.594', csv, re.MULTILINE))
        self.assertTrue(re.search('^2.000, 0, Ego, 69.889, -10.219, 0.000, 0.226, 0.000, 0.000, 10.000, 0.026, 3.451', csv, re.MULTILINE))
        self.assertTrue(re.search('^2.000, 1, Ego_ghost, 74.784, -9.050, 0.000, 0.176, 0.000, 0.000, 10.000, 0.000, 1.176', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.000, 0, Ego, 99.638, -8.063, 0.000, 6.277, 0.000, 0.000, 10.000, 0.015, 1.201', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.000, 1, Ego_ghost, 104.691, -8.000, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 5.209', csv, re.MULTILINE))

    def test_ghost_restart2(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/ghost_restart2.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*ghost_restart2.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.-2.000.* Car New position:\\n.-2.000.* Pos\\(20.00, -1.53, 0.00\\) Rot\\(0.00, 0.00, 0.00\\) roadId 1 laneId -1 s 20.00 offset 0.00 t -1.53', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.3.000.* Set parameter myparam = 1', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.3.100.* EventBrake1StartCondition: true, delay: 0.00, myparam 1 == 1, edge: rising', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.3.100.* Car_ghost New position:\\n.3.100.* Pos\\(51.00, -1.53, 0.00\\) Rot\\(0.00, 0.00, 0.00\\) roadId 1 laneId -1 s 51.00 offset -0.00 t -1.54', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.3.100.* AddedGhostTeleport runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.5.100.* BrakeAction1 runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^-2.000, 0, Car, 20.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^-2.000, 1, Car2, 20.000, 1.535, 0.000, 6.283, 0.000, 0.000, 15.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^-2.000, 2, Car_ghost, 20.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))

        self.assertTrue(re.search('^-0.100, 0, Car, 20.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^-0.100, 1, Car2, 20.000, 1.535, 0.000, 6.283, 0.000, 0.000, 15.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^-0.100, 2, Car_ghost, 39.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 4.020', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 0, Car, 20.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 1, Car2, 20.000, 1.535, 0.000, 6.283, 0.000, 0.000, 15.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 2, Car_ghost, 40.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.594', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 0, Car, 21.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 5.714', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 1, Car2, 21.479, 1.535, 0.000, 6.283, 0.000, 0.000, 14.786, 0.000, 4.224', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 2, Car_ghost, 41.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 3.451', csv, re.MULTILINE))

        self.assertTrue(re.search('^3.000, 0, Car, 50.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.607', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.000, 1, Car2, 55.036, 1.535, 0.000, 6.283, 0.000, 0.000, 8.571, 0.000, 5.854', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.000, 2, Car_ghost, 67.286, -1.535, 0.000, 0.000, 0.000, 0.000, 7.286, 0.000, 0.892', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.000, -1, Car_ghost_-1, 70.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 4.627', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.100, 0, Car, 51.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 3.464', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.100, 1, Car2, 55.871, 1.535, 0.000, 6.283, 0.000, 0.000, 8.357, 0.000, 1.959', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.100, 2, Car_ghost, 68.000, -1.535, 0.000, 0.000, 0.000, 0.000, 7.143, 0.000, 2.933', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.000, 0, Car, 65.493, -1.535, 0.000, 6.283, 0.000, 0.000, 6.313, 0.000, 6.119', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.000, 1, Car2, 67.679, 1.535, 0.000, 6.283, 0.000, 0.000, 4.286, 0.000, 4.278', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.000, 2, Car_ghost, 71.969, -1.535, 0.000, 6.283, 0.000, 0.000, 0.308, 0.000, 0.428', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.000, -2, Car_ghost_-2, 78.857, -1.535, 0.000, 0.000, 0.000, 0.000, 4.429, 0.000, 2.537', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.100, 0, Car, 66.109, -1.535, 0.000, 6.283, 0.000, 0.000, 6.168, 0.000, 1.556', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.100, 1, Car2, 68.086, 1.535, 0.000, 6.283, 0.000, 0.000, 4.071, 0.000, 5.441', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.100, 2, Car_ghost, 71.969, -1.535, 0.000, 6.283, 0.000, 0.000, 0.000, 0.000, 0.428', csv, re.MULTILINE))
        self.assertTrue(re.search('^8.100, 0, Car, 67.710, -1.535, 0.000, 6.283, 0.000, 0.000, (-0.000|0.000), 0.000, 4.367', csv, re.MULTILINE))
        self.assertTrue(re.search('^8.100, 1, Car2, 71.750, 1.535, 0.000, 6.283, 0.000, 0.000, 0.000, 0.000, 3.344', csv, re.MULTILINE))
        self.assertTrue(re.search('^8.100, 2, Car_ghost, 71.969, -1.535, 0.000, 6.283, 0.000, 0.000, 0.000, 0.000, 0.428', csv, re.MULTILINE))

    def test_ghost_restart_on_override_deactivation(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/ghost_restart_on_override_deactivation.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*ghost_restart_on_override_deactivation.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.-2.000.* FirstLaneChangeManeuver initState -> startTransition -> runningState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.1.100.* ActivateSteeringAction runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.4.300.* DeactivateSteeringEvent standbyState -> startTransition -> runningState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.4.300.* Trigging ghost restart on OverrideControllerAction inactivating OVERRIDE_STEERING_WHEEL', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.4.300.* ReturnToLaneAction initState -> startTransition -> runningState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.8.100.* StopTrigger: true, delay: 0.00, 8.1000 > 8.0000, edge: none', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^-2.000, 0, Ego, 50.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^-2.000, 1, Ego_ghost, 50.000, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        # Steering overrides now change Ego's path and therefore the restarted ghost's trail.
        self.assertTrue(re.search('^2.700, 0, Ego, 69.845, 9.430, 0.000, 1.728, 0.000, 0.000, 10.000, 0.500, 1.745', csv, re.MULTILINE))
        self.assertTrue(re.search('^2.700, 1, Ego_ghost, 53.985, 14.727, 0.000, 3.837, 0.000, 0.000, 10.000, 0.629, 0.076', csv, re.MULTILINE))
        self.assertTrue(re.search('^2.700, -1, Ego_ghost_-1, 96.726, 1.242, 0.000, 0.171, 0.000, 0.000, 10.000, -0.074, 2.339', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.200, 0, Ego, 58.586, 16.729, 0.000, 3.349, 0.000, 0.000, 10.000, 0.500, 0.619', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.200, 1, Ego_ghost, 50.164, -1.535, 0.000, 3.142, 0.000, 0.000, 10.000, -0.929, 5.234', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.200, -1, Ego_ghost_-1, 111.706, 1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 1.214', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.300, 0, Ego, 57.627, 16.444, 0.000, 3.457, 0.000, 0.000, 10.000, 0.500, 3.477', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.300, 1, Ego_ghost, 49.164, -1.535, 0.000, 3.142, 0.000, 0.000, 10.000, 0.000, 1.808', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.000, 0, Ego, 51.856, 12.611, 0.000, 3.962, 0.000, 0.000, 10.000, 0.212, 4.627', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.000, 1, Ego_ghost, 42.164, -1.535, 0.000, 3.142, 0.000, 0.000, 10.000, 0.000, 2.958', csv, re.MULTILINE))
        self.assertTrue(re.search('^8.100, 0, Ego, 25.761, -1.437, 0.000, 3.205, 0.000, 0.000, 10.000, -0.038, 5.234', csv, re.MULTILINE))
        self.assertTrue(re.search('^8.100, 1, Ego_ghost, 11.164, -1.535, 0.000, 3.142, 0.000, 0.000, 10.000, 0.000, 3.565', csv, re.MULTILINE))

    def test_ghost_restart_multiple_overrides(self):
        log, _, _, _ = run_scenario(
            os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/ghost_restart_multiple_overrides.xosc'),
            COMMON_ESMINI_ARGS)

        self.assertEqual(log.count('Ghost restart, turn back time'), 2)
        self.assertEqual(log.count('Ghost restart done'), 2)
        self.assertEqual(log.count('Trigging ghost restart on OverrideControllerAction'), 2)
        for event in ('ActivateOverrides', 'ReleaseSteering', 'ReleasePedals'):
            self.assertEqual(log.count(f'{event} standbyState -> startTransition -> runningState'), 1)
            self.assertEqual(log.count(f'{event} initState -> startTransition -> runningState'), 1)
            self.assertIn(f'{event} complete after 1 execution', log)
        self.assertNotIn('Reset event', log)
        self.assertIn('9.1000 > 9.0000', log)

    def test_maneuver_groups_x_3(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/maneuver_groups_x_3.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*maneuver_groups_x_3.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.0.100.* MyMG initState -> startTransition -> runningState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.1.400.* MyAction2Trigger: true, delay: 0.00, MyEvent1, COMPLETE / END_TRANSITION == END_TRANSITION, edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.4.000.* MyAction2Trigger: true, delay: 0.00, MyEvent1, COMPLETE / END_TRANSITION == END_TRANSITION, edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.6.600.* MyAction2Trigger: true, delay: 0.00, MyEvent1, COMPLETE / END_TRANSITION == END_TRANSITION, edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.7.900.* MyMG complete after 3 executions', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.8.100.* storyBoard runningState -> stopTransition -> completeState', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^6.100, 0, Target, 70.500, -1.186, 0.000, 0.129, 0.000, 0.000, 5.000, -0.062, 5.461', csv, re.MULTILINE))
        self.assertTrue(re.search('^7.900, 0, Target, 79.500, -1.535, 0.000, 0.000, 0.000, 0.000, 5.000, 0.026, 6.043', csv, re.MULTILINE))
        self.assertTrue(re.search('^8.000, 0, Target, 80.000, -1.535, 0.000, 0.000, 0.000, 0.000, 5.000, 0.000, 1.188', csv, re.MULTILINE))

    def test_speed_profile(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/speed-profile_test.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*speed-profile_test.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.2.000.* EventTrigger1: true, delay: 0.00, 2.0000 >= 2.0000, edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.2.000.* EventTrigger2: true, delay: 0.00, 2.0000 >= 2.0000, edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.2.000.* SpeedProfileAction1 initState -> startTransition -> runningState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.23.400.* SpeedProfile: Can\'t reach.* speed 5.00 on.* time 26.40s.* extend to 26.82s', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.25.400.* SpeedProfile: Can\'t reach.* speed 0.00 on.* time 26.30s.* extend to 27.61s', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.29.700.* SpeedProfile: Can\'t reach.* speed 0.00 on.* time 30.20s.* extend to 34.64s', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.34.700.* StopSimulationCondition: true, delay: 3.00, SpeedProfileAct, COMPLETE / END_TRANSITION == COMPLETE, edge: rising', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.37.700.* StopSimulationCondition: true$', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.37.700.* storyBoard runningState -> stopTransition -> completeState', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^5.900, 0, Car1, 26.542, -1.535, 0.000, 0.000, 0.000, 0.000, 8.762, 0.000, 3.280', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.900, 1, Car2, 29.500, 1.535, 0.000, 0.000, 0.000, 0.000, 9.750, 0.000, 5.449', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 0, Car1, 27.431, -1.535, 0.000, 0.000, 0.000, 0.000, 8.885, 0.000, 5.819', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 1, Car2, 30.500, 1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 2.023', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.100, 0, Car1, 28.328, -1.535, 0.000, 0.000, 0.000, 0.000, 8.979, 0.000, 2.101', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.100, 1, Car2, 31.485, 1.535, 0.000, 0.000, 0.000, 0.000, 9.850, 0.000, 4.837', csv, re.MULTILINE))
        self.assertTrue(re.search('^9.900, 0, Car1, 54.502, -1.535, 0.000, 0.000, 0.000, 0.000, 4.378, 0.000, 1.485', csv, re.MULTILINE))
        self.assertTrue(re.search('^9.900, 1, Car2, 57.800, 1.535, 0.000, 0.000, 0.000, 0.000, 4.150, 0.000, 4.625', csv, re.MULTILINE))
        self.assertTrue(re.search('^10.000, 0, Car1, 54.940, -1.535, 0.000, 0.000, 0.000, 0.000, 4.383, 0.000, 2.737', csv, re.MULTILINE))
        self.assertTrue(re.search('^10.000, 1, Car2, 58.200, 1.535, 0.000, 0.000, 0.000, 0.000, 4.000, 0.000, 5.767', csv, re.MULTILINE))
        self.assertTrue(re.search('^10.100, 0, Car1, 55.383, -1.535, 0.000, 0.000, 0.000, 0.000, 4.428, 0.000, 4.002', csv, re.MULTILINE))
        self.assertTrue(re.search('^10.100, 1, Car2, 58.620, 1.535, 0.000, 0.000, 0.000, 0.000, 4.200, 0.000, 0.684', csv, re.MULTILINE))
        self.assertTrue(re.search('^13.000, 0, Car1, 75.140, -1.535, 0.000, 0.000, 0.000, 0.000, 8.000, 0.000, 3.901', csv, re.MULTILINE))
        self.assertTrue(re.search('^13.000, 1, Car2, 78.400, 1.535, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 4.647', csv, re.MULTILINE))
        self.assertTrue(re.search('^15.500, 0, Car1, 95.142, -1.535, 0.000, 0.000, 0.000, 0.000, 8.020, 0.000, 4.501', csv, re.MULTILINE))
        self.assertTrue(re.search('^15.500, 1, Car2, 81.055, 1.535, 0.000, 0.000, 0.000, 0.000, 2.250, 0.000, 5.950', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.500, 0, Car1, 140.935, -1.535, 0.000, 0.000, 0.000, 0.000, 14.595, 0.000, 3.392', csv, re.MULTILINE))
        self.assertTrue(re.search('^20.300, 0, Car1, 152.833, -1.535, 0.000, 0.000, 0.000, 0.000, 14.995, 0.000, 5.970', csv, re.MULTILINE))
        self.assertTrue(re.search('^20.400, 0, Car1, 154.333, -1.535, 0.000, 0.000, 0.000, 0.000, 15.000, 0.000, 3.973', csv, re.MULTILINE))
        self.assertTrue(re.search('^25.000, 0, Car1, 221.089, -1.535, 0.000, 0.000, 0.000, 0.000, 11.160, 0.000, 6.209', csv, re.MULTILINE))
        self.assertTrue(re.search('^28.500, 0, Car1, 231.675, -1.535, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 5.039', csv, re.MULTILINE))
        self.assertTrue(re.search('^31.200, 0, Car1, 246.065, -1.535, 0.000, 0.000, 0.000, 0.000, 9.125, 0.000, 2.171', csv, re.MULTILINE))
        self.assertTrue(re.search('^34.700, 0, Car1, 262.836, -1.535, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 6.106', csv, re.MULTILINE))
        self.assertTrue(re.search('^34.800, 1, Car2, 244.369, 1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 1.322', csv, re.MULTILINE))

    def test_star(self):
        # star is a synthetic scenario involving permutations of road heading, pitch and relative road position
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/star.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*star.xosc', log)  is not None)

        # Check some scenario events

        self.assertTrue(re.search('^.0.000.* Ego_0_-1 New position:$\\n^.0.000.* Pos\\(45.00, -1.75, 0.00\\) Rot\\(0.00, 0.00, 0.00\\) roadId 0 laneId -1 s 35.00 offset 0.00 t -1.75', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.5.000.* Init Ego_23_1 LateralAction runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()

        self.assertTrue(re.search('^0.000, 0, Ego_0_-1, 45.000, -1.750, 0.000, 3.142, 0.000, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 1, Ego_0_1, 45.000, 1.750, 0.000, 3.142, 0.000, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 2, Ego_1_-1, 45.000, -1.750, -21.459, 3.142, 5.733, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 3, Ego_1_1, 45.000, 1.750, -21.459, 3.142, 5.733, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 4, Ego_2_-1, 45.000, -1.750, 21.459, 3.142, 0.550, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 5, Ego_2_1, 45.000, 1.750, 21.459, 3.142, 0.550, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 6, Ego_3_-1, 33.057, 30.582, 0.000, 3.927, 0.000, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 7, Ego_3_1, 30.582, 33.057, 0.000, 3.927, 0.000, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 8, Ego_4_-1, 33.057, 30.582, -21.459, 3.927, 5.733, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 9, Ego_4_1, 30.582, 33.057, -21.459, 3.927, 5.733, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 10, Ego_5_-1, 33.057, 30.582, 21.459, 3.927, 0.550, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 11, Ego_5_1, 30.582, 33.057, 21.459, 3.927, 0.550, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 12, Ego_6_-1, 1.750, 45.000, 0.000, 4.712, 0.000, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 13, Ego_6_1, -1.750, 45.000, 0.000, 4.712, 0.000, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 14, Ego_7_-1, 1.750, 45.000, -21.459, 4.712, 5.733, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 15, Ego_7_1, -1.750, 45.000, -21.459, 4.712, 5.733, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 16, Ego_8_-1, 1.750, 45.000, 21.459, 4.712, 0.550, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 17, Ego_8_1, -1.750, 45.000, 21.459, 4.712, 0.550, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 18, Ego_9_-1, -30.582, 33.057, 0.000, 5.498, 0.000, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 19, Ego_9_1, -33.057, 30.582, 0.000, 5.498, 0.000, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 20, Ego_10_-1, -30.582, 33.057, -21.459, 5.498, 5.733, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 21, Ego_10_1, -33.057, 30.582, -21.459, 5.498, 5.733, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 22, Ego_11_-1, -30.582, 33.057, 21.459, 5.498, 0.550, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 23, Ego_11_1, -33.057, 30.582, 21.459, 5.498, 0.550, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 24, Ego_12_-1, -45.000, 1.750, 0.000, 0.000, 0.000, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 25, Ego_12_1, -45.000, -1.750, 0.000, 0.000, 0.000, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 26, Ego_13_-1, -45.000, 1.750, -21.459, 0.000, 5.733, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 27, Ego_13_1, -45.000, -1.750, -21.459, 0.000, 5.733, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 28, Ego_14_-1, -45.000, 1.750, 21.459, 0.000, 0.550, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 29, Ego_14_1, -45.000, -1.750, 21.459, 0.000, 0.550, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 30, Ego_15_-1, -33.057, -30.582, 0.000, 0.785, 0.000, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 31, Ego_15_1, -30.582, -33.057, 0.000, 0.785, 0.000, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 32, Ego_16_-1, -33.057, -30.582, -21.459, 0.785, 5.733, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 33, Ego_16_1, -30.582, -33.057, -21.459, 0.785, 5.733, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 34, Ego_17_-1, -33.057, -30.582, 21.459, 0.785, 0.550, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 35, Ego_17_1, -30.582, -33.057, 21.459, 0.785, 0.550, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 36, Ego_18_-1, -1.750, -45.000, 0.000, 1.571, 0.000, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 37, Ego_18_1, 1.750, -45.000, 0.000, 1.571, 0.000, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 38, Ego_19_-1, -1.750, -45.000, -21.459, 1.571, 5.733, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 39, Ego_19_1, 1.750, -45.000, -21.459, 1.571, 5.733, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 40, Ego_20_-1, -1.750, -45.000, 21.459, 1.571, 0.550, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 41, Ego_20_1, 1.750, -45.000, 21.459, 1.571, 0.550, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 42, Ego_21_-1, 30.582, -33.057, 0.000, 2.356, 0.000, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 43, Ego_21_1, 33.057, -30.582, 0.000, 2.356, 0.000, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 44, Ego_22_-1, 30.582, -33.057, -21.459, 2.356, 5.733, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 45, Ego_22_1, 33.057, -30.582, -21.459, 2.356, 5.733, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 46, Ego_23_-1, 30.582, -33.057, 21.459, 2.356, 0.550, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 47, Ego_23_1, 33.057, -30.582, 21.459, 2.356, 0.550, 0.000, 2.000, 0.000, 0.000', csv, re.MULTILINE))

        self.assertTrue(re.search('^1.500, 0, Ego_0_-1, 42.190, -0.700, 0.000, 2.784, 0.000, 0.000, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 1, Ego_0_1, 42.190, 0.700, 0.000, 3.499, 0.000, 0.000, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 2, Ego_1_-1, 42.190, -0.700, -19.736, 2.729, 5.772, 0.211, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 3, Ego_1_1, 42.190, 0.700, -19.736, 3.555, 5.772, 6.072, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 4, Ego_2_-1, 42.190, -0.700, 19.736, 2.729, 0.512, 6.072, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 5, Ego_2_1, 42.190, 0.700, 19.736, 3.555, 0.512, 0.211, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 6, Ego_3_-1, 30.328, 29.338, 0.000, 3.569, 0.000, 0.000, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 7, Ego_3_1, 29.338, 30.328, 0.000, 4.285, 0.000, 0.000, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 8, Ego_4_-1, 30.328, 29.338, -19.736, 3.514, 5.772, 0.211, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 9, Ego_4_1, 29.338, 30.328, -19.736, 4.340, 5.772, 6.072, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 10, Ego_5_-1, 30.328, 29.338, 19.736, 3.514, 0.512, 6.072, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 11, Ego_5_1, 29.338, 30.328, 19.736, 4.340, 0.512, 0.211, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 12, Ego_6_-1, 0.700, 42.190, 0.000, 4.355, 0.000, 0.000, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 13, Ego_6_1, -0.700, 42.190, 0.000, 5.070, 0.000, 0.000, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 14, Ego_7_-1, 0.700, 42.190, -19.736, 4.299, 5.772, 0.211, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 15, Ego_7_1, -0.700, 42.190, -19.736, 5.125, 5.772, 6.072, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 16, Ego_8_-1, 0.700, 42.190, 19.736, 4.299, 0.512, 6.072, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 17, Ego_8_1, -0.700, 42.190, 19.736, 5.125, 0.512, 0.211, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 18, Ego_9_-1, -29.338, 30.328, 0.000, 5.140, 0.000, 0.000, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 19, Ego_9_1, -30.328, 29.338, 0.000, 5.855, 0.000, 0.000, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 20, Ego_10_-1, -29.338, 30.328, -19.736, 5.085, 5.772, 0.211, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 21, Ego_10_1, -30.328, 29.338, -19.736, 5.911, 5.772, 6.072, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 22, Ego_11_-1, -29.338, 30.328, 19.736, 5.085, 0.512, 6.072, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 23, Ego_11_1, -30.328, 29.338, 19.736, 5.911, 0.512, 0.211, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 24, Ego_12_-1, -42.190, 0.700, 0.000, 5.926, 0.000, 0.000, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 25, Ego_12_1, -42.190, -0.700, 0.000, 0.358, 0.000, 0.000, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 26, Ego_13_-1, -42.190, 0.700, -19.736, 5.870, 5.772, 0.211, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 27, Ego_13_1, -42.190, -0.700, -19.736, 0.413, 5.772, 6.072, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 28, Ego_14_-1, -42.190, 0.700, 19.736, 5.870, 0.512, 6.072, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 29, Ego_14_1, -42.190, -0.700, 19.736, 0.413, 0.512, 0.211, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 30, Ego_15_-1, -30.328, -29.338, 0.000, 0.428, 0.000, 0.000, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 31, Ego_15_1, -29.338, -30.328, 0.000, 1.143, 0.000, 0.000, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 32, Ego_16_-1, -30.328, -29.338, -19.736, 0.372, 5.772, 0.211, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 33, Ego_16_1, -29.338, -30.328, -19.736, 1.198, 5.772, 6.072, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 34, Ego_17_-1, -30.328, -29.338, 19.736, 0.372, 0.512, 6.072, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 35, Ego_17_1, -29.338, -30.328, 19.736, 1.198, 0.512, 0.211, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 36, Ego_18_-1, -0.700, -42.190, 0.000, 1.213, 0.000, 0.000, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 37, Ego_18_1, 0.700, -42.190, 0.000, 1.928, 0.000, 0.000, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 38, Ego_19_-1, -0.700, -42.190, -19.736, 1.158, 5.772, 0.211, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 39, Ego_19_1, 0.700, -42.190, -19.736, 1.984, 5.772, 6.072, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 40, Ego_20_-1, -0.700, -42.190, 19.736, 1.158, 0.512, 6.072, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 41, Ego_20_1, 0.700, -42.190, 19.736, 1.984, 0.512, 0.211, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 42, Ego_21_-1, 29.338, -30.328, 0.000, 1.999, 0.000, 0.000, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 43, Ego_21_1, 30.328, -29.338, 0.000, 2.714, 0.000, 0.000, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 44, Ego_22_-1, 29.338, -30.328, -19.736, 1.943, 5.772, 0.211, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 45, Ego_22_1, 30.328, -29.338, -19.736, 2.769, 5.772, 6.072, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 46, Ego_23_-1, 29.338, -30.328, 19.736, 1.943, 0.512, 6.072, 2.000, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 47, Ego_23_1, 30.328, -29.338, 19.736, 2.769, 0.512, 0.211, 2.000, 0.000, 2.288', csv, re.MULTILINE))

        self.assertTrue(re.search('^6.000, 0, Ego_0_-1, 33.633, 1.750, 0.000, 3.142, 0.000, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 1, Ego_0_1, 33.633, -1.750, 0.000, 3.142, 0.000, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 2, Ego_1_-1, 33.633, 1.750, -14.489, 3.142, 5.733, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 3, Ego_1_1, 33.633, -1.750, -14.489, 3.142, 5.733, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 4, Ego_2_-1, 33.633, 1.750, 14.489, 3.142, 0.550, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 5, Ego_2_1, 33.633, -1.750, 14.489, 3.142, 0.550, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 6, Ego_3_-1, 22.544, 25.019, 0.000, 3.927, 0.000, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 7, Ego_3_1, 25.019, 22.544, 0.000, 3.927, 0.000, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 8, Ego_4_-1, 22.544, 25.019, -14.489, 3.927, 5.733, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 9, Ego_4_1, 25.019, 22.544, -14.489, 3.927, 5.733, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 10, Ego_5_-1, 22.544, 25.019, 14.489, 3.927, 0.550, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 11, Ego_5_1, 25.019, 22.544, 14.489, 3.927, 0.550, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 12, Ego_6_-1, -1.750, 33.633, 0.000, 4.712, 0.000, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 13, Ego_6_1, 1.750, 33.633, 0.000, 4.712, 0.000, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 14, Ego_7_-1, -1.750, 33.633, -14.489, 4.712, 5.733, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 15, Ego_7_1, 1.750, 33.633, -14.489, 4.712, 5.733, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 16, Ego_8_-1, -1.750, 33.633, 14.489, 4.712, 0.550, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 17, Ego_8_1, 1.750, 33.633, 14.489, 4.712, 0.550, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 18, Ego_9_-1, -25.019, 22.544, 0.000, 5.498, 0.000, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 19, Ego_9_1, -22.544, 25.019, 0.000, 5.498, 0.000, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 20, Ego_10_-1, -25.019, 22.544, -14.489, 5.498, 5.733, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 21, Ego_10_1, -22.544, 25.019, -14.489, 5.498, 5.733, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 22, Ego_11_-1, -25.019, 22.544, 14.489, 5.498, 0.550, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 23, Ego_11_1, -22.544, 25.019, 14.489, 5.498, 0.550, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 24, Ego_12_-1, -33.633, -1.750, 0.000, 0.000, 0.000, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 25, Ego_12_1, -33.633, 1.750, 0.000, 0.000, 0.000, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 26, Ego_13_-1, -33.633, -1.750, -14.489, 0.000, 5.733, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 27, Ego_13_1, -33.633, 1.750, -14.489, 0.000, 5.733, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 28, Ego_14_-1, -33.633, -1.750, 14.489, 0.000, 0.550, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 29, Ego_14_1, -33.633, 1.750, 14.489, 0.000, 0.550, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 30, Ego_15_-1, -22.544, -25.019, 0.000, 0.785, 0.000, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 31, Ego_15_1, -25.019, -22.544, 0.000, 0.785, 0.000, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 32, Ego_16_-1, -22.544, -25.019, -14.489, 0.785, 5.733, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 33, Ego_16_1, -25.019, -22.544, -14.489, 0.785, 5.733, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 34, Ego_17_-1, -22.544, -25.019, 14.489, 0.785, 0.550, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 35, Ego_17_1, -25.019, -22.544, 14.489, 0.785, 0.550, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 36, Ego_18_-1, 1.750, -33.633, 0.000, 1.571, 0.000, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 37, Ego_18_1, -1.750, -33.633, 0.000, 1.571, 0.000, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 38, Ego_19_-1, 1.750, -33.633, -14.489, 1.571, 5.733, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 39, Ego_19_1, -1.750, -33.633, -14.489, 1.571, 5.733, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 40, Ego_20_-1, 1.750, -33.633, 14.489, 1.571, 0.550, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 41, Ego_20_1, -1.750, -33.633, 14.489, 1.571, 0.550, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 42, Ego_21_-1, 25.019, -22.544, 0.000, 2.356, 0.000, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 43, Ego_21_1, 22.544, -25.019, 0.000, 2.356, 0.000, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 44, Ego_22_-1, 25.019, -22.544, -14.489, 2.356, 5.733, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 45, Ego_22_1, 22.544, -25.019, -14.489, 2.356, 5.733, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 46, Ego_23_-1, 25.019, -22.544, 14.489, 2.356, 0.550, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 47, Ego_23_1, 22.544, -25.019, 14.489, 2.356, 0.550, 0.000, 2.000, 0.000, 2.870', csv, re.MULTILINE))

    def test_star_position_types(self):
        # star_position_types is a synthetic scenario involving further variants of position types
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/star_position_types.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*star_position_types.xosc', log)  is not None)

        # Check some scenario events

        self.assertTrue(re.search('^.0.000.* car_0_-1 New position:$\\n^.0.000.* Pos\\(55.00, -1.75, 0.00\\) Rot\\(3.14, 0.00, 0.00\\) roadId 0 laneId -1 s 45.00 offset 0.00 t -1.75', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.0.400.* event_road_position_rel_heading_0_-1_4 standbyState -> startTransition -> runningState', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()

        self.assertTrue(re.search('^0.000, 0, car_0_-1, 55.000, -1.750, 0.000, 3.142, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 1, car_0_1, 55.000, 1.750, 0.000, 3.142, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 2, car_1_-1, 55.000, -1.750, -27.590, 3.142, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 3, car_1_1, 55.000, 1.750, -27.590, 3.142, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 4, car_2_-1, 55.000, -1.750, 27.590, 3.142, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 5, car_2_1, 55.000, 1.750, 27.590, 3.142, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 6, car_3_-1, 40.128, 37.653, 0.000, 3.927, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 7, car_3_1, 37.653, 40.128, 0.000, 3.927, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 8, car_4_-1, 40.128, 37.653, -27.590, 3.927, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 9, car_4_1, 37.653, 40.128, -27.590, 3.927, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 10, car_5_-1, 40.128, 37.653, 27.590, 3.927, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 11, car_5_1, 37.653, 40.128, 27.590, 3.927, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 12, car_6_-1, 1.750, 55.000, 0.000, 4.712, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 13, car_6_1, -1.750, 55.000, 0.000, 4.712, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 14, car_7_-1, 1.750, 55.000, -27.590, 4.712, 5.733, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 15, car_7_1, -1.750, 55.000, -27.590, 4.712, 5.733, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 16, car_8_-1, 1.750, 55.000, 27.590, 4.712, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 17, car_8_1, -1.750, 55.000, 27.590, 4.712, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 18, car_9_-1, -37.653, 40.128, 0.000, 5.498, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 19, car_9_1, -40.128, 37.653, 0.000, 5.498, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 20, car_10_-1, -37.653, 40.128, -27.590, 5.498, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 21, car_10_1, -40.128, 37.653, -27.590, 5.498, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 22, car_11_-1, -37.653, 40.128, 27.590, 5.498, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 23, car_11_1, -40.128, 37.653, 27.590, 5.498, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 24, car_12_-1, -55.000, 1.750, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 25, car_12_1, -55.000, -1.750, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 26, car_13_-1, -55.000, 1.750, -27.590, 0.000, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 27, car_13_1, -55.000, -1.750, -27.590, 0.000, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 28, car_14_-1, -55.000, 1.750, 27.590, 0.000, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 29, car_14_1, -55.000, -1.750, 27.590, 0.000, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 30, car_15_-1, -40.128, -37.653, 0.000, 0.785, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 31, car_15_1, -37.653, -40.128, 0.000, 0.785, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 32, car_16_-1, -40.128, -37.653, -27.590, 0.785, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 33, car_16_1, -37.653, -40.128, -27.590, 0.785, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 34, car_17_-1, -40.128, -37.653, 27.590, 0.785, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 35, car_17_1, -37.653, -40.128, 27.590, 0.785, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 36, car_18_-1, -1.750, -55.000, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 37, car_18_1, 1.750, -55.000, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 38, car_19_-1, -1.750, -55.000, -27.590, 1.571, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 39, car_19_1, 1.750, -55.000, -27.590, 1.571, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 40, car_20_-1, -1.750, -55.000, 27.590, 1.571, 0.550, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 41, car_20_1, 1.750, -55.000, 27.590, 1.571, 0.550, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 42, car_21_-1, 37.653, -40.128, 0.000, 2.356, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 43, car_21_1, 40.128, -37.653, 0.000, 2.356, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 44, car_22_-1, 37.653, -40.128, -27.590, 2.356, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 45, car_22_1, 40.128, -37.653, -27.590, 2.356, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 46, car_23_-1, 37.653, -40.128, 27.590, 2.356, 0.550, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 47, car_23_1, 40.128, -37.653, 27.590, 2.356, 0.550, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))


        self.assertTrue(re.search('^0.100, 0, car_0_-1, 53.000, -1.750, 0.000, 3.142, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 1, car_0_1, 53.000, 1.750, 0.000, 3.142, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 2, car_1_-1, 53.000, -1.750, -26.364, 3.142, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 3, car_1_1, 53.000, 1.750, -26.364, 3.142, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 4, car_2_-1, 53.000, -1.750, 26.364, 3.142, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 5, car_2_1, 53.000, 1.750, 26.364, 3.142, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 6, car_3_-1, 38.714, 36.239, 0.000, 3.927, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 7, car_3_1, 36.239, 38.714, 0.000, 3.927, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 8, car_4_-1, 38.714, 36.239, -26.364, 3.927, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 9, car_4_1, 36.239, 38.714, -26.364, 3.927, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 10, car_5_-1, 38.714, 36.239, 26.364, 3.927, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 11, car_5_1, 36.239, 38.714, 26.364, 3.927, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 12, car_6_-1, 1.750, 53.000, 0.000, 4.712, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 13, car_6_1, -1.750, 53.000, 0.000, 4.712, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 14, car_7_-1, 1.750, 53.000, -26.364, 4.712, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 15, car_7_1, -1.750, 53.000, -26.364, 4.712, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 16, car_8_-1, 1.750, 53.000, 26.364, 4.712, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 17, car_8_1, -1.750, 53.000, 26.364, 4.712, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 18, car_9_-1, -36.239, 38.714, 0.000, 5.498, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 19, car_9_1, -38.714, 36.239, 0.000, 5.498, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 20, car_10_-1, -36.239, 38.714, -26.364, 5.498, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 21, car_10_1, -38.714, 36.239, -26.364, 5.498, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 22, car_11_-1, -36.239, 38.714, 26.364, 5.498, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 23, car_11_1, -38.714, 36.239, 26.364, 5.498, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 24, car_12_-1, -53.000, 1.750, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 25, car_12_1, -53.000, -1.750, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 26, car_13_-1, -53.000, 1.750, -26.364, 0.000, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 27, car_13_1, -53.000, -1.750, -26.364, 0.000, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 28, car_14_-1, -53.000, 1.750, 26.364, 0.000, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 29, car_14_1, -53.000, -1.750, 26.364, 0.000, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 30, car_15_-1, -38.714, -36.239, 0.000, 0.785, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 31, car_15_1, -36.239, -38.714, 0.000, 0.785, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 32, car_16_-1, -38.714, -36.239, -26.364, 0.785, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 33, car_16_1, -36.239, -38.714, -26.364, 0.785, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 34, car_17_-1, -38.714, -36.239, 26.364, 0.785, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 35, car_17_1, -36.239, -38.714, 26.364, 0.785, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 36, car_18_-1, -1.750, -53.000, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 37, car_18_1, 1.750, -53.000, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 38, car_19_-1, -1.750, -53.000, -26.364, 1.571, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 39, car_19_1, 1.750, -53.000, -26.364, 1.571, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 40, car_20_-1, -1.750, -53.000, 26.364, 1.571, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 41, car_20_1, 1.750, -53.000, 26.364, 1.571, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 42, car_21_-1, 36.239, -38.714, 0.000, 2.356, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 43, car_21_1, 38.714, -36.239, 0.000, 2.356, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 44, car_22_-1, 36.239, -38.714, -26.364, 2.356, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 45, car_22_1, 38.714, -36.239, -26.364, 2.356, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 46, car_23_-1, 36.239, -38.714, 26.364, 2.356, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 47, car_23_1, 38.714, -36.239, 26.364, 2.356, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))

        self.assertTrue(re.search('^0.200, 0, car_0_-1, 51.000, -1.750, 0.000, 3.142, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 1, car_0_1, 51.000, 1.750, 0.000, 3.142, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 2, car_1_-1, 51.000, -1.750, -25.137, 3.142, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 3, car_1_1, 51.000, 1.750, -25.137, 3.142, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 4, car_2_-1, 51.000, -1.750, 25.137, 3.142, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 5, car_2_1, 51.000, 1.750, 25.137, 3.142, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 6, car_3_-1, 37.300, 34.825, 0.000, 3.927, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 7, car_3_1, 34.825, 37.300, 0.000, 3.927, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 8, car_4_-1, 37.300, 34.825, -25.137, 3.927, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 9, car_4_1, 34.825, 37.300, -25.137, 3.927, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 10, car_5_-1, 37.300, 34.825, 25.137, 3.927, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 11, car_5_1, 34.825, 37.300, 25.137, 3.927, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 12, car_6_-1, 1.750, 51.000, 0.000, 4.712, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 13, car_6_1, -1.750, 51.000, 0.000, 4.712, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 14, car_7_-1, 1.750, 51.000, -25.137, 4.712, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 15, car_7_1, -1.750, 51.000, -25.137, 4.712, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 16, car_8_-1, 1.750, 51.000, 25.137, 4.712, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 17, car_8_1, -1.750, 51.000, 25.137, 4.712, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 18, car_9_-1, -34.825, 37.300, 0.000, 5.498, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 19, car_9_1, -37.300, 34.825, 0.000, 5.498, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 20, car_10_-1, -34.825, 37.300, -25.137, 5.498, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 21, car_10_1, -37.300, 34.825, -25.137, 5.498, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 22, car_11_-1, -34.825, 37.300, 25.137, 5.498, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 23, car_11_1, -37.300, 34.825, 25.137, 5.498, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 24, car_12_-1, -51.000, 1.750, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 25, car_12_1, -51.000, -1.750, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 26, car_13_-1, -51.000, 1.750, -25.137, 0.000, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 27, car_13_1, -51.000, -1.750, -25.137, 0.000, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 28, car_14_-1, -51.000, 1.750, 25.137, 0.000, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 29, car_14_1, -51.000, -1.750, 25.137, 0.000, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 30, car_15_-1, -37.300, -34.825, 0.000, 0.785, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 31, car_15_1, -34.825, -37.300, 0.000, 0.785, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 32, car_16_-1, -37.300, -34.825, -25.137, 0.785, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 33, car_16_1, -34.825, -37.300, -25.137, 0.785, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 34, car_17_-1, -37.300, -34.825, 25.137, 0.785, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 35, car_17_1, -34.825, -37.300, 25.137, 0.785, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 36, car_18_-1, -1.750, -51.000, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 37, car_18_1, 1.750, -51.000, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 38, car_19_-1, -1.750, -51.000, -25.137, 1.571, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 39, car_19_1, 1.750, -51.000, -25.137, 1.571, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 40, car_20_-1, -1.750, -51.000, 25.137, 1.571, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 41, car_20_1, 1.750, -51.000, 25.137, 1.571, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 42, car_21_-1, 34.825, -37.300, 0.000, 2.356, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 43, car_21_1, 37.300, -34.825, 0.000, 2.356, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 44, car_22_-1, 34.825, -37.300, -25.137, 2.356, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 45, car_22_1, 37.300, -34.825, -25.137, 2.356, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 46, car_23_-1, 34.825, -37.300, 25.137, 2.356, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.200, 47, car_23_1, 37.300, -34.825, 25.137, 2.356, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))

        self.assertTrue(re.search('^0.300, 0, car_0_-1, 49.000, -1.750, 0.000, 3.142, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 1, car_0_1, 49.000, 1.750, 0.000, 3.142, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 2, car_1_-1, 49.000, -1.750, -23.911, 3.142, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 3, car_1_1, 49.000, 1.750, -23.911, 3.142, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 4, car_2_-1, 49.000, -1.750, 23.911, 3.142, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 5, car_2_1, 49.000, 1.750, 23.911, 3.142, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 6, car_3_-1, 35.886, 33.411, 0.000, 3.927, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 7, car_3_1, 33.411, 35.886, 0.000, 3.927, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 8, car_4_-1, 35.886, 33.411, -23.911, 3.927, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 9, car_4_1, 33.411, 35.886, -23.911, 3.927, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 10, car_5_-1, 35.886, 33.411, 23.911, 3.927, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 11, car_5_1, 33.411, 35.886, 23.911, 3.927, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 12, car_6_-1, 1.750, 49.000, 0.000, 4.712, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 13, car_6_1, -1.750, 49.000, 0.000, 4.712, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 14, car_7_-1, 1.750, 49.000, -23.911, 4.712, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 15, car_7_1, -1.750, 49.000, -23.911, 4.712, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 16, car_8_-1, 1.750, 49.000, 23.911, 4.712, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 17, car_8_1, -1.750, 49.000, 23.911, 4.712, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 18, car_9_-1, -33.411, 35.886, 0.000, 5.498, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 19, car_9_1, -35.886, 33.411, 0.000, 5.498, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 20, car_10_-1, -33.411, 35.886, -23.911, 5.498, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 21, car_10_1, -35.886, 33.411, -23.911, 5.498, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 22, car_11_-1, -33.411, 35.886, 23.911, 5.498, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 23, car_11_1, -35.886, 33.411, 23.911, 5.498, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 24, car_12_-1, -49.000, 1.750, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 25, car_12_1, -49.000, -1.750, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 26, car_13_-1, -49.000, 1.750, -23.911, 0.000, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 27, car_13_1, -49.000, -1.750, -23.911, 0.000, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 28, car_14_-1, -49.000, 1.750, 23.911, 0.000, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 29, car_14_1, -49.000, -1.750, 23.911, 0.000, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 30, car_15_-1, -35.886, -33.411, 0.000, 0.785, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 31, car_15_1, -33.411, -35.886, 0.000, 0.785, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 32, car_16_-1, -35.886, -33.411, -23.911, 0.785, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 33, car_16_1, -33.411, -35.886, -23.911, 0.785, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 34, car_17_-1, -35.886, -33.411, 23.911, 0.785, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 35, car_17_1, -33.411, -35.886, 23.911, 0.785, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 36, car_18_-1, -1.750, -49.000, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 37, car_18_1, 1.750, -49.000, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 38, car_19_-1, -1.750, -49.000, -23.911, 1.571, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 39, car_19_1, 1.750, -49.000, -23.911, 1.571, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 40, car_20_-1, -1.750, -49.000, 23.911, 1.571, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 41, car_20_1, 1.750, -49.000, 23.911, 1.571, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 42, car_21_-1, 33.411, -35.886, 0.000, 2.356, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 43, car_21_1, 35.886, -33.411, 0.000, 2.356, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 44, car_22_-1, 33.411, -35.886, -23.911, 2.356, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 45, car_22_1, 35.886, -33.411, -23.911, 2.356, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 46, car_23_-1, 33.411, -35.886, 23.911, 2.356, 0.550, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.300, 47, car_23_1, 35.886, -33.411, 23.911, 2.356, 0.550, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))

        self.assertTrue(re.search('^0.400, 0, car_0_-1, 47.000, -1.750, 0.000, 3.142, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 1, car_0_1, 47.000, 1.750, 0.000, 3.142, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 2, car_1_-1, 47.000, -1.750, -22.685, 3.142, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 3, car_1_1, 47.000, 1.750, -22.685, 3.142, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 4, car_2_-1, 47.000, -1.750, 22.685, 3.142, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 5, car_2_1, 47.000, 1.750, 22.685, 3.142, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 6, car_3_-1, 34.471, 31.997, 0.000, 3.927, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 7, car_3_1, 31.997, 34.471, 0.000, 3.927, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 8, car_4_-1, 34.471, 31.997, -22.685, 3.927, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 9, car_4_1, 31.997, 34.471, -22.685, 3.927, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 10, car_5_-1, 34.471, 31.997, 22.685, 3.927, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 11, car_5_1, 31.997, 34.471, 22.685, 3.927, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 12, car_6_-1, 1.750, 47.000, 0.000, 4.712, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 13, car_6_1, -1.750, 47.000, 0.000, 4.712, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 14, car_7_-1, 1.750, 47.000, -22.685, 4.712, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 15, car_7_1, -1.750, 47.000, -22.685, 4.712, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 16, car_8_-1, 1.750, 47.000, 22.685, 4.712, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 17, car_8_1, -1.750, 47.000, 22.685, 4.712, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 18, car_9_-1, -31.997, 34.471, 0.000, 5.498, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 19, car_9_1, -34.471, 31.997, 0.000, 5.498, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 20, car_10_-1, -31.997, 34.471, -22.685, 5.498, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 21, car_10_1, -34.471, 31.997, -22.685, 5.498, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 22, car_11_-1, -31.997, 34.471, 22.685, 5.498, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 23, car_11_1, -34.471, 31.997, 22.685, 5.498, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 24, car_12_-1, -47.000, 1.750, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 25, car_12_1, -47.000, -1.750, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 26, car_13_-1, -47.000, 1.750, -22.685, 0.000, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 27, car_13_1, -47.000, -1.750, -22.685, 0.000, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 28, car_14_-1, -47.000, 1.750, 22.685, 0.000, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 29, car_14_1, -47.000, -1.750, 22.685, 0.000, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 30, car_15_-1, -34.471, -31.997, 0.000, 0.785, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 31, car_15_1, -31.997, -34.471, 0.000, 0.785, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 32, car_16_-1, -34.471, -31.997, -22.685, 0.785, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 33, car_16_1, -31.997, -34.471, -22.685, 0.785, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 34, car_17_-1, -34.471, -31.997, 22.685, 0.785, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 35, car_17_1, -31.997, -34.471, 22.685, 0.785, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 36, car_18_-1, -1.750, -47.000, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 37, car_18_1, 1.750, -47.000, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 38, car_19_-1, -1.750, -47.000, -22.685, 1.571, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 39, car_19_1, 1.750, -47.000, -22.685, 1.571, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 40, car_20_-1, -1.750, -47.000, 22.685, 1.571, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 41, car_20_1, 1.750, -47.000, 22.685, 1.571, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 42, car_21_-1, 31.997, -34.471, 0.000, 2.356, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 43, car_21_1, 34.471, -31.997, 0.000, 2.356, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 44, car_22_-1, 31.997, -34.471, -22.685, 2.356, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 45, car_22_1, 34.471, -31.997, -22.685, 2.356, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 46, car_23_-1, 31.997, -34.471, 22.685, 2.356, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.400, 47, car_23_1, 34.471, -31.997, 22.685, 2.356, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))

        self.assertTrue(re.search('^0.500, 0, car_0_-1, 45.000, -1.750, 0.000, 3.142, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 1, car_0_1, 45.000, 1.750, 0.000, 3.142, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 2, car_1_-1, 45.000, -1.750, -21.459, 3.142, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 3, car_1_1, 45.000, 1.750, -21.459, 3.142, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 4, car_2_-1, 45.000, -1.750, 21.459, 3.142, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 5, car_2_1, 45.000, 1.750, 21.459, 3.142, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 6, car_3_-1, 33.057, 30.582, 0.000, 3.927, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 7, car_3_1, 30.582, 33.057, 0.000, 3.927, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 8, car_4_-1, 33.057, 30.582, -21.459, 3.927, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 9, car_4_1, 30.582, 33.057, -21.459, 3.927, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 10, car_5_-1, 33.057, 30.582, 21.459, 3.927, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 11, car_5_1, 30.582, 33.057, 21.459, 3.927, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 12, car_6_-1, 1.750, 45.000, 0.000, 4.712, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 13, car_6_1, -1.750, 45.000, 0.000, 4.712, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 14, car_7_-1, 1.750, 45.000, -21.459, 4.712, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 15, car_7_1, -1.750, 45.000, -21.459, 4.712, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 16, car_8_-1, 1.750, 45.000, 21.459, 4.712, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 17, car_8_1, -1.750, 45.000, 21.459, 4.712, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 18, car_9_-1, -30.582, 33.057, 0.000, 5.498, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 19, car_9_1, -33.057, 30.582, 0.000, 5.498, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 20, car_10_-1, -30.582, 33.057, -21.459, 5.498, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 21, car_10_1, -33.057, 30.582, -21.459, 5.498, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 22, car_11_-1, -30.582, 33.057, 21.459, 5.498, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 23, car_11_1, -33.057, 30.582, 21.459, 5.498, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 24, car_12_-1, -45.000, 1.750, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 25, car_12_1, -45.000, -1.750, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 26, car_13_-1, -45.000, 1.750, -21.459, 0.000, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 27, car_13_1, -45.000, -1.750, -21.459, 0.000, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 28, car_14_-1, -45.000, 1.750, 21.459, 0.000, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 29, car_14_1, -45.000, -1.750, 21.459, 0.000, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 30, car_15_-1, -33.057, -30.582, 0.000, 0.785, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 31, car_15_1, -30.582, -33.057, 0.000, 0.785, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 32, car_16_-1, -33.057, -30.582, -21.459, 0.785, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 33, car_16_1, -30.582, -33.057, -21.459, 0.785, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 34, car_17_-1, -33.057, -30.582, 21.459, 0.785, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 35, car_17_1, -30.582, -33.057, 21.459, 0.785, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 36, car_18_-1, -1.750, -45.000, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 37, car_18_1, 1.750, -45.000, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 38, car_19_-1, -1.750, -45.000, -21.459, 1.571, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 39, car_19_1, 1.750, -45.000, -21.459, 1.571, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 40, car_20_-1, -1.750, -45.000, 21.459, 1.571, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 41, car_20_1, 1.750, -45.000, 21.459, 1.571, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 42, car_21_-1, 30.582, -33.057, 0.000, 2.356, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 43, car_21_1, 33.057, -30.582, 0.000, 2.356, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 44, car_22_-1, 30.582, -33.057, -21.459, 2.356, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 45, car_22_1, 33.057, -30.582, -21.459, 2.356, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 46, car_23_-1, 30.582, -33.057, 21.459, 2.356, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.500, 47, car_23_1, 33.057, -30.582, 21.459, 2.356, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))

        self.assertTrue(re.search('^0.600, 0, car_0_-1, 44.000, -1.750, 0.000, 3.142, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 1, car_0_1, 42.000, 1.750, 0.000, 3.142, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 2, car_1_-1, 44.000, -1.750, -20.846, 3.142, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 3, car_1_1, 42.000, 1.750, -19.619, 3.142, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 4, car_2_-1, 44.000, -1.750, 20.846, 3.142, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 5, car_2_1, 42.000, 1.750, 19.619, 3.142, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 6, car_3_-1, 32.350, 29.875, 0.000, 3.927, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 7, car_3_1, 28.461, 30.936, 0.000, 3.927, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 8, car_4_-1, 32.350, 29.875, -20.846, 3.927, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 9, car_4_1, 28.461, 30.936, -19.619, 3.927, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 10, car_5_-1, 32.350, 29.875, 20.846, 3.927, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 11, car_5_1, 28.461, 30.936, 19.619, 3.927, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 12, car_6_-1, 1.750, 44.000, 0.000, 4.712, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 13, car_6_1, -1.750, 42.000, 0.000, 4.712, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 14, car_7_-1, 1.750, 44.000, -20.846, 4.712, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 15, car_7_1, -1.750, 42.000, -19.619, 4.712, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 16, car_8_-1, 1.750, 44.000, 20.846, 4.712, 0.550, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 17, car_8_1, -1.750, 42.000, 19.619, 4.712, 0.550, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 18, car_9_-1, -29.875, 32.350, 0.000, 5.498, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 19, car_9_1, -30.936, 28.461, 0.000, 5.498, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 20, car_10_-1, -29.875, 32.350, -20.846, 5.498, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 21, car_10_1, -30.936, 28.461, -19.619, 5.498, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 22, car_11_-1, -29.875, 32.350, 20.846, 5.498, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 23, car_11_1, -30.936, 28.461, 19.619, 5.498, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 24, car_12_-1, -44.000, 1.750, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 25, car_12_1, -42.000, -1.750, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 26, car_13_-1, -44.000, 1.750, -20.846, 0.000, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 27, car_13_1, -42.000, -1.750, -19.619, 0.000, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 28, car_14_-1, -44.000, 1.750, 20.846, 0.000, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 29, car_14_1, -42.000, -1.750, 19.619, 0.000, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 30, car_15_-1, -32.350, -29.875, 0.000, 0.785, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 31, car_15_1, -28.461, -30.936, 0.000, 0.785, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 32, car_16_-1, -32.350, -29.875, -20.846, 0.785, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 33, car_16_1, -28.461, -30.936, -19.619, 0.785, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 34, car_17_-1, -32.350, -29.875, 20.846, 0.785, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 35, car_17_1, -28.461, -30.936, 19.619, 0.785, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 36, car_18_-1, -1.750, -44.000, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 37, car_18_1, 1.750, -42.000, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 38, car_19_-1, -1.750, -44.000, -20.846, 1.571, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 39, car_19_1, 1.750, -42.000, -19.619, 1.571, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 40, car_20_-1, -1.750, -44.000, 20.846, 1.571, 0.550, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 41, car_20_1, 1.750, -42.000, 19.619, 1.571, 0.550, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 42, car_21_-1, 29.875, -32.350, 0.000, 2.356, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 43, car_21_1, 30.936, -28.461, 0.000, 2.356, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 44, car_22_-1, 29.875, -32.350, -20.846, 2.356, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 45, car_22_1, 30.936, -28.461, -19.619, 2.356, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 46, car_23_-1, 29.875, -32.350, 20.846, 2.356, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.600, 47, car_23_1, 30.936, -28.461, 19.619, 2.356, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))

        self.assertTrue(re.search('^0.700, 0, car_0_-1, 41.000, 1.750, 0.000, 3.142, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 1, car_0_1, 39.000, -1.750, 0.000, 3.142, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 2, car_1_-1, 41.000, 1.750, -19.006, 3.142, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 3, car_1_1, 39.000, -1.750, -17.780, 3.142, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 4, car_2_-1, 41.000, 1.750, 19.006, 3.142, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 5, car_2_1, 39.000, -1.750, 17.780, 3.142, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 6, car_3_-1, 27.754, 30.229, 0.000, 3.927, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 7, car_3_1, 28.815, 26.340, 0.000, 3.927, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 8, car_4_-1, 27.754, 30.229, -19.006, 3.927, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 9, car_4_1, 28.815, 26.340, -17.780, 3.927, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 10, car_5_-1, 27.754, 30.229, 19.006, 3.927, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 11, car_5_1, 28.815, 26.340, 17.780, 3.927, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 12, car_6_-1, -1.750, 41.000, 0.000, 4.712, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 13, car_6_1, 1.750, 39.000, 0.000, 4.712, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 14, car_7_-1, -1.750, 41.000, -19.006, 4.712, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 15, car_7_1, 1.750, 39.000, -17.780, 4.712, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 16, car_8_-1, -1.750, 41.000, 19.006, 4.712, 0.550, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 17, car_8_1, 1.750, 39.000, 17.780, 4.712, 0.550, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 18, car_9_-1, -30.229, 27.754, 0.000, 5.498, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 19, car_9_1, -26.340, 28.815, 0.000, 5.498, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 20, car_10_-1, -30.229, 27.754, -19.006, 5.498, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 21, car_10_1, -26.340, 28.815, -17.780, 5.498, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 22, car_11_-1, -30.229, 27.754, 19.006, 5.498, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 23, car_11_1, -26.340, 28.815, 17.780, 5.498, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 24, car_12_-1, -41.000, -1.750, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 25, car_12_1, -39.000, 1.750, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 26, car_13_-1, -41.000, -1.750, -19.006, 0.000, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 27, car_13_1, -39.000, 1.750, -17.780, 0.000, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 28, car_14_-1, -41.000, -1.750, 19.006, 0.000, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 29, car_14_1, -39.000, 1.750, 17.780, 0.000, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 30, car_15_-1, -27.754, -30.229, 0.000, 0.785, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 31, car_15_1, -28.815, -26.340, 0.000, 0.785, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 32, car_16_-1, -27.754, -30.229, -19.006, 0.785, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 33, car_16_1, -28.815, -26.340, -17.780, 0.785, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 34, car_17_-1, -27.754, -30.229, 19.006, 0.785, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 35, car_17_1, -28.815, -26.340, 17.780, 0.785, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 36, car_18_-1, 1.750, -41.000, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 37, car_18_1, -1.750, -39.000, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 38, car_19_-1, 1.750, -41.000, -19.006, 1.571, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 39, car_19_1, -1.750, -39.000, -17.780, 1.571, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 40, car_20_-1, 1.750, -41.000, 19.006, 1.571, 0.550, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 41, car_20_1, -1.750, -39.000, 17.780, 1.571, 0.550, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 42, car_21_-1, 30.229, -27.754, 0.000, 2.356, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 43, car_21_1, 26.340, -28.815, 0.000, 2.356, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 44, car_22_-1, 30.229, -27.754, -19.006, 2.356, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 45, car_22_1, 26.340, -28.815, -17.780, 2.356, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 46, car_23_-1, 30.229, -27.754, 19.006, 2.356, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.700, 47, car_23_1, 26.340, -28.815, 17.780, 2.356, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))

        self.assertTrue(re.search('^0.800, 0, car_0_-1, 39.000, 1.750, 0.000, 3.142, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 1, car_0_1, 37.000, -1.750, 0.000, 3.142, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 2, car_1_-1, 39.000, 1.750, -17.780, 3.142, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 3, car_1_1, 37.000, -1.750, -16.554, 3.142, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 4, car_2_-1, 39.000, 1.750, 17.780, 3.142, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 5, car_2_1, 37.000, -1.750, 16.554, 3.142, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 6, car_3_-1, 26.340, 28.815, 0.000, 3.927, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 7, car_3_1, 27.400, 24.926, 0.000, 3.927, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 8, car_4_-1, 26.340, 28.815, -17.780, 3.927, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 9, car_4_1, 27.400, 24.926, -16.554, 3.927, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 10, car_5_-1, 26.340, 28.815, 17.780, 3.927, 0.550, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 11, car_5_1, 27.400, 24.926, 16.554, 3.927, 0.550, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 12, car_6_-1, -1.750, 39.000, 0.000, 4.712, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 13, car_6_1, 1.750, 37.000, 0.000, 4.712, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 14, car_7_-1, -1.750, 39.000, -17.780, 4.712, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 15, car_7_1, 1.750, 37.000, -16.554, 4.712, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 16, car_8_-1, -1.750, 39.000, 17.780, 4.712, 0.550, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 17, car_8_1, 1.750, 37.000, 16.554, 4.712, 0.550, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 18, car_9_-1, -28.815, 26.340, 0.000, 5.498, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 19, car_9_1, -24.926, 27.400, 0.000, 5.498, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 20, car_10_-1, -28.815, 26.340, -17.780, 5.498, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 21, car_10_1, -24.926, 27.400, -16.554, 5.498, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 22, car_11_-1, -28.815, 26.340, 17.780, 5.498, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 23, car_11_1, -24.926, 27.400, 16.554, 5.498, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 24, car_12_-1, -39.000, -1.750, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 25, car_12_1, -37.000, 1.750, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 26, car_13_-1, -39.000, -1.750, -17.780, 0.000, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 27, car_13_1, -37.000, 1.750, -16.554, 0.000, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 28, car_14_-1, -39.000, -1.750, 17.780, 0.000, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 29, car_14_1, -37.000, 1.750, 16.554, 0.000, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 30, car_15_-1, -26.340, -28.815, 0.000, 0.785, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 31, car_15_1, -27.400, -24.926, 0.000, 0.785, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 32, car_16_-1, -26.340, -28.815, -17.780, 0.785, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 33, car_16_1, -27.400, -24.926, -16.554, 0.785, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 34, car_17_-1, -26.340, -28.815, 17.780, 0.785, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 35, car_17_1, -27.400, -24.926, 16.554, 0.785, 0.550, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 36, car_18_-1, 1.750, -39.000, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 37, car_18_1, -1.750, -37.000, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 38, car_19_-1, 1.750, -39.000, -17.780, 1.571, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 39, car_19_1, -1.750, -37.000, -16.554, 1.571, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 40, car_20_-1, 1.750, -39.000, 17.780, 1.571, 0.550, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 41, car_20_1, -1.750, -37.000, 16.554, 1.571, 0.550, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 42, car_21_-1, 28.815, -26.340, 0.000, 2.356, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 43, car_21_1, 24.926, -27.400, 0.000, 2.356, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 44, car_22_-1, 28.815, -26.340, -17.780, 2.356, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 45, car_22_1, 24.926, -27.400, -16.554, 2.356, 5.733, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 46, car_23_-1, 28.815, -26.340, 17.780, 2.356, 0.550, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 47, car_23_1, 24.926, -27.400, 16.554, 2.356, 0.550, (0.000|6.283), 0.000, 0.000, 0.000', csv, re.MULTILINE))

    def test_alks(self):
        # Idea: Run scenario several times with different ALKS safety models
        with open('../resources/xosc/alks_r157_cut_in_quick_brake.xosc') as f:
            xosc_str = f.read()

        args = '--headless --fixed_timestep 0.01 --path ../resources/xodr --path ../resources/xosc/Catalogs/Vehicles'
        models = ["ReferenceDriver", "Regulation", "FSM", "RSS"]
        log = []

        for model in models:
            # Modify controller model name property
            tmp_xosc_str = re.sub('<Property name="model" value=.*/>', '<Property name="model" value=\"' + model + '\"/>', xosc_str)

            if model == "ReferenceDriver":
                tmp_xosc_str = re.sub('<Property name="cruise" value=.*/>', '<Property name="cruise" value=\"' + "false" + '\"/>', tmp_xosc_str)
            else:
                tmp_xosc_str = re.sub('<Property name="cruise" value=.*/>', '<Property name="cruise" value=\"' + "true" + '\"/>', tmp_xosc_str)

            # Save in separate .dat file
            log.append(run_scenario(None, args + ' --record sim_model_' + model + '.dat', tmp_xosc_str)[0])

            # Verify that the scenario was executed as expected
            self.assertTrue(re.search('^.* Loading inline', log[-1], re.MULTILINE)  is not None)
            self.assertTrue(re.search('^.0.000.* Recording data to file sim_', log[-1], re.MULTILINE)  is not None)
            self.assertTrue(re.search('^.0.000.* Controller ALKS_R157SM_Controller active on domains: Longitudinal \\(mask=0x1\\)', log[-1], re.MULTILINE)  is not None)

        # make sure replayer is available, which is not the case when USE_OSG=FALSE has been defined in build configuration
        if check_config_bool_true("USE_OSG"):
            if len(models) > 0:
                with open(STDOUT_FILENAME, "w") as f:
                    if len(models) > 1:
                        # merge dat files (identify by 'sim_model_*')
                        args = [os.path.join(ESMINI_PATH,'bin','replayer'), '--res_path', '../resources', '--dir', '.', '--file', 'sim_model_', '--save_merged', 'sim.dat']
                        process = subprocess.Popen(args, cwd=os.path.dirname(os.path.realpath(__file__)), stdout=f)
                        assert process.wait() == 0
                    else:
                        os.replace('sim_model_' + models[0] + '.dat', 'sim.dat')

            # Check vehicle key positions
            csv = generate_csv()

            self.assertTrue(re.search('^0.000, 0, Ego, 50.000, -1.535, 0.000, 0.000, 0.000, 0.000, 20.000, 0.000, 0.000', csv, re.MULTILINE))
            self.assertTrue(re.search('^0.000, 1, Target, 80.000, 1.535, 0.000, 0.000, 0.000, 0.000, 15.000, 0.000, 0.000', csv, re.MULTILINE))
            self.assertTrue(re.search('^0.000, 100, Ego, 50.000, -1.535, 0.000, 0.000, 0.000, 0.000, 20.000, 0.000, 0.000', csv, re.MULTILINE))
            self.assertTrue(re.search('^0.000, 101, Target, 80.000, 1.535, 0.000, 0.000, 0.000, 0.000, 15.000, 0.000, 0.000', csv, re.MULTILINE))
            self.assertTrue(re.search('^0.000, 200, Ego, 50.000, -1.535, 0.000, 0.000, 0.000, 0.000, 20.000, 0.000, 0.000', csv, re.MULTILINE))
            self.assertTrue(re.search('^0.000, 201, Target, 80.000, 1.535, 0.000, 0.000, 0.000, 0.000, 15.000, 0.000, 0.000', csv, re.MULTILINE))
            self.assertTrue(re.search('^0.000, 300, Ego, 50.000, -1.535, 0.000, 0.000, 0.000, 0.000, 20.000, 0.000, 0.000', csv, re.MULTILINE))
            self.assertTrue(re.search('^0.000, 301, Target, 80.000, 1.535, 0.000, 0.000, 0.000, 0.000, 15.000, 0.000, 0.000', csv, re.MULTILINE))
            self.assertTrue(re.search('^2.840, 0, Ego, 106.800, -1.535, 0.000, 0.000, 0.000, 0.000, 20.000, 0.000, 5.206', csv, re.MULTILINE))
            self.assertTrue(re.search('^2.840, 1, Target, 122.585, 0.991, 0.000, 6.202, 0.000, 0.000, 15.000, -0.015, 2.334', csv, re.MULTILINE))
            self.assertTrue(re.search('^2.840, 100, Ego, 106.800, -1.535, 0.000, 0.000, 0.000, 0.000, 20.000, 0.000, 5.206', csv, re.MULTILINE))
            self.assertTrue(re.search('^2.840, 101, Target, 122.585, 0.991, 0.000, 6.202, 0.000, 0.000, 15.000, -0.015, 2.334', csv, re.MULTILINE))
            self.assertTrue(re.search('^2.840, 200, Ego, 106.800, -1.535, 0.000, 0.000, 0.000, 0.000, 20.000, 0.000, 5.206', csv, re.MULTILINE))
            self.assertTrue(re.search('^2.840, 201, Target, 122.585, 0.991, 0.000, 6.202, 0.000, 0.000, 15.000, -0.015, 2.334', csv, re.MULTILINE))
            self.assertTrue(re.search('^2.840, 300, Ego, 106.800, -1.535, 0.000, 0.000, 0.000, 0.000, 20.000, 0.000, 5.206', csv, re.MULTILINE))
            self.assertTrue(re.search('^2.840, 301, Target, 122.585, 0.991, 0.000, 6.202, 0.000, 0.000, 15.000, -0.015, 2.334', csv, re.MULTILINE))
            self.assertTrue(re.search('^2.850, 0, Ego, 107.000, -1.535, 0.000, 0.000, 0.000, 0.000, 20.000, 0.000, 5.778', csv, re.MULTILINE))
            self.assertTrue(re.search('^2.850, 1, Target, 122.734, 0.978, 0.000, 6.201, 0.000, 0.000, 15.000, -0.015, 2.762', csv, re.MULTILINE))
            self.assertTrue(re.search('^2.850, 1, Target, 122.734, 0.978, 0.000, 6.201, 0.000, 0.000, 15.000, -0.015, 2.762', csv, re.MULTILINE))
            self.assertTrue(re.search('^2.850, 100, Ego, 107.000, -1.535, 0.000, 0.000, 0.000, 0.000, 19.999, 0.000, 5.777', csv, re.MULTILINE))
            self.assertTrue(re.search('^2.850, 101, Target, 122.734, 0.978, 0.000, 6.201, 0.000, 0.000, 15.000, -0.015, 2.762', csv, re.MULTILINE))
            self.assertTrue(re.search('^2.850, 200, Ego, 107.000, -1.535, 0.000, 0.000, 0.000, 0.000, 20.000, 0.000, 5.778', csv, re.MULTILINE))
            self.assertTrue(re.search('^2.850, 201, Target, 122.734, 0.978, 0.000, 6.201, 0.000, 0.000, 15.000, -0.015, 2.762', csv, re.MULTILINE))
            self.assertTrue(re.search('^2.850, 300, Ego, 107.000, -1.535, 0.000, 0.000, 0.000, 0.000, 20.000, 0.000, 5.778', csv, re.MULTILINE))
            self.assertTrue(re.search('^2.850, 301, Target, 122.734, 0.978, 0.000, 6.201, 0.000, 0.000, 15.000, -0.015, 2.762', csv, re.MULTILINE))
            self.assertTrue(re.search('^4.990, 300, Ego, 140.769, -1.535, 0.000, 0.000, 0.000, 0.000, 11.520, 0.000, 1.729', csv, re.MULTILINE))
            self.assertTrue(re.search('^4.990, 301, Target, 152.246, -1.535, 0.000, 6.278, 0.000, 0.000, 9.904, 0.050, 5.588', csv, re.MULTILINE))
            self.assertTrue(re.search('^6.350, 0, Ego, 155.824, -1.535, 0.000, 0.000, 0.000, 0.000, 6.321, 0.000, 0.763', csv, re.MULTILINE))
            self.assertTrue(re.search('^6.350, 1, Target, 160.872, -1.535, 0.000, 0.000, 0.000, 0.000, 2.832, 0.000, 5.098', csv, re.MULTILINE))
            self.assertTrue(re.search('^6.350, 100, Ego, 148.191, -1.535, 0.000, 0.000, 0.000, 0.000, 4.367, 0.000, 4.087', csv, re.MULTILINE))
            self.assertTrue(re.search('^6.350, 101, Target, 160.872, -1.535, 0.000, 0.000, 0.000, 0.000, 2.832, 0.000, 5.098', csv, re.MULTILINE))
            self.assertTrue(re.search('^6.350, 300, Ego, 152.710, -1.535, 0.000, 0.000, 0.000, 0.000, 6.080, 0.000, 4.429', csv, re.MULTILINE))
            self.assertTrue(re.search('^6.350, 301, Target, 160.872, -1.535, 0.000, 0.000, 0.000, 0.000, 2.832, 0.000, 5.098', csv, re.MULTILINE))
            self.assertTrue(re.search('^', csv, re.MULTILINE))
        else:
            print('skipping state checks for various ALKS models due to missing OSG support/replayer ', end='', file=sys.stderr)

    def test_user_defined_action(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/user_defined_action.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*user_defined_action.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.0.000.* Starting UserDefinedAction type: info content: Initialize', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.0.000.* Init CustomCommandAction runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.4.900.* Starting UserDefinedAction type: noop content: Accelerating', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.4.900.* UserEvent runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.7.000.* DecelerateEvent standbyState -> startTransition -> runningState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.9.000.* DecelerateDoneCondition: true, delay: 1.00, DecelerateEvent, COMPLETE / END_TRANSITION == END_TRANSITION, edge: none', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.10.000.* DecelerateDoneCondition: true$', log, re.MULTILINE)  is not None)
        # Check vehicle key positions
        csv = generate_csv()

        self.assertTrue(re.search('4.800, 0, Ego, 57.050, -1.535, 0.000, 0.000, 0.000, 0.000, 19.000, 0.000, 5.326\\n', csv))
        self.assertTrue(re.search('4.900, 0, Ego, 58.994, -1.535, 0.000, 0.000, 0.000, 0.000, 19.444, 0.000, 4.599\\n', csv))
        self.assertTrue(re.search('\\n7.000, 0, Ego, 99.828, -1.535, 0.000, 0.000, 0.000, 0.000, 19.444, 0.000, 1.885', csv))
        self.assertTrue(re.search('\\n7.100, 0, Ego, 101.672, -1.535, 0.000, 0.000, 0.000, 0.000, 18.444, 0.000, 0.871', csv))
        self.assertTrue(re.search('\\n8.900, 0, Ego, 117.772, -1.535, 0.000, 0.000, 0.000, 0.000, 0.444, 0.000, 2.889', csv))
        self.assertTrue(re.search('\\n9.000, 0, Ego, 117.772, -1.535, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 2.889', csv))

    def test_trailer_connect(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'resources/xosc/trailer_connect.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*trailer_connect.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('.2.000.* ReverseTrigger: true, delay: 0.00, 2.0000 >= 1.0000, edge: none', log)  is not None)
        self.assertTrue(re.search('.8.800.* ConnectEvent complete after 1 execution', log)  is not None)
        self.assertTrue(re.search('.14.800.* DisconnectEvent standbyState -> startTransition -> runningState', log)  is not None)
        self.assertTrue(re.search('.17.100.* DisconnectEvent: true, delay: 2.00, ForwardEvent, COMPLETE / END_TRANSITION == END_TRANSITION, edge: rising', log)  is not None)
        self.assertTrue(re.search('.19.100.* DisconnectEvent: true\\n', log)  is not None)

        # Check vehicle key positions
        csv = generate_csv()

        self.assertTrue(re.search('^0.000, 0, Trailer, 1.700, 13.500, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 1, Car, -10.300, 30.200, 0.000, 3.142, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.600, 0, Trailer, 1.700, 13.500, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.600, 1, Car, 0.884, 22.547, 0.000, 1.942, 0.000, 0.000, -4.000, 0.243, -3.444', csv, re.MULTILINE))
        self.assertTrue(re.search('^7.800, 0, Trailer, 1.700, 13.500, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^7.800, 1, Car, 1.699, 17.848, 0.000, 1.571, 0.000, 0.000, 0.000, 0.031, -4.592', csv, re.MULTILINE))
        self.assertTrue(re.search('^9.500, 0, Trailer, 1.700, 13.398, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^9.500, 1, Car, 1.699, 17.848, 0.000, 1.571, 0.000, 0.000, 0.000, 0.031, -4.592', csv, re.MULTILINE))
        self.assertTrue(re.search('^14.600, 0, Trailer, 6.283, 27.049, 0.000, 0.748, 0.000, 0.000, 4.000, 0.000, 5.729', csv, re.MULTILINE))
        self.assertTrue(re.search('^14.600, 1, Car, 9.760, 29.749, 0.000, 0.420, 0.000, 0.000, 4.000, -0.201, 1.138', csv, re.MULTILINE))
        self.assertTrue(re.search('^17.500, 0, Trailer, 6.875, 27.554, 0.000, 0.692, 0.000, 0.000, 0.000, 0.000, 1.732', csv, re.MULTILINE))
        self.assertTrue(re.search('^17.500, 1, Car, 19.550, 30.689, 0.000, 6.083, 0.000, 0.000, 0.000, -0.087, 4.576', csv, re.MULTILINE))

    def test_pedestrian(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'resources/xosc/pedestrian.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*pedestrian.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('.0.700.* ped_walk_event: true, delay: 0.00, traveled_dist: 7.00 >= 6.00, edge: rising', log)  is not None)
        self.assertTrue(re.search('.3.800.* brake_Condition: true, delay: 0.00, TTC: 1.18 < 1.20, edge rising', log)  is not None)
        self.assertTrue(re.search('.14.500.* QuitCondition: true, delay: 0.00, distance 4.87 < tolerance \\(5.00\\), edge: rising', log)  is not None)

        # Check vehicle key positions
        csv = generate_csv()

        self.assertTrue(re.search('^0.000, 0, Ego, 42.984, -71.249, 0.000, 1.776, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 1, pedestrian_adult, 35.692, -23.629, 0.120, 1.798, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.900, 0, Ego, 34.307, -33.282, 0.000, 1.803, 0.000, 0.000, 9.490, -0.001, 4.469', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.900, 1, pedestrian_adult, 34.727, -19.428, 0.120, 1.795, 0.000, 0.000, 1.500, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.100, 1, pedestrian_adult, 34.579, -19.193, 0.120, 2.082, 0.000, 0.000, 1.500, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.200, 1, pedestrian_adult, 34.452, -19.114, 0.120, 2.415, 0.000, 0.000, 1.500, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.300, 1, pedestrian_adult, 34.325, -19.034, 0.120, 2.749, 0.000, 0.000, 1.500, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.400, 1, pedestrian_adult, 34.198, -18.955, 0.120, 3.083, 0.000, 0.000, 1.500, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.500, 1, pedestrian_adult, 34.067, -18.893, 0.120, 3.364, 0.000, 0.000, 1.500, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.200, 1, pedestrian_adult, 33.044, -19.125, 0.120, 3.364, 0.000, 0.000, 1.500, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.300, 1, pedestrian_adult, 32.897, -19.159, 0.120, 3.364, 0.000, 0.000, 1.500, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.600, 0, Ego, 32.406, -25.172, 0.000, 1.799, 0.000, 0.000, 0.820, -0.002, 3.136', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.700, 0, Ego, 32.399, -25.142, 0.000, 1.799, 0.000, 0.000, 0.310, -0.002, 3.225', csv, re.MULTILINE))
        self.assertTrue(re.search('^9.900, 1, pedestrian_adult, 26.169, -20.689, 0.000, 3.363, 0.000, 0.000, 1.500, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^10.000, 1, pedestrian_adult, 26.023, -20.722, 0.000, 3.363, 0.000, 0.000, 1.500, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^11.000, 1, pedestrian_adult, 24.583, -20.923, 0.120, 2.978, 0.000, 0.000, 1.500, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^11.300, 1, pedestrian_adult, 24.202, -20.682, 0.120, 1.981, 0.000, 0.000, 1.500, 0.000, 0.000', csv, re.MULTILINE))

    def test_drive_when_close(self):
        # this test case exercises restarting events within same maneuver. A car will drive only when near another specific one, otherwise stop.

        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'resources/xosc/drive_when_close.xosc'), COMMON_ESMINI_ARGS + "--disable_controllers")

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*drive_when_close.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('.6.000.* DriveCondition: true, delay: 0.00, rel_dist: 29.50 < 30.00, edge: rising', log)  is not None)
        self.assertTrue(re.search('.10.000.* SpeedAction runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.10.000.* StopCondition: true, delay: 0.00, rel_dist: 30.50 > 30.00, edge: rising', log)  is not None)
        self.assertTrue(re.search('.30.000.* DriveCondition: true, delay: 0.00, rel_dist: 29.50 < 30.00, edge: rising', log)  is not None)
        self.assertTrue(re.search('.34.000.* StopCondition: true, delay: 0.00, rel_dist: 30.50 > 30.00, edge: rising', log)  is not None)
        self.assertTrue(re.search('.38.000.* StopEvent runningState -> endTransition -> standbyState', log)  is not None)

        # Check vehicle key positions
        csv = generate_csv()

        self.assertTrue(re.search('^5.000, 0, Ego, 60.500, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 2.617', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.000, 1, Target, 100.000, -1.535, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^9.900, 0, Ego, 109.500, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 4.387', csv, re.MULTILINE))
        self.assertTrue(re.search('^9.900, 1, Target, 139.000, -1.535, 0.000, 0.000, 0.000, 0.000, 19.500, 0.000, 4.614', csv, re.MULTILINE))
        self.assertTrue(re.search('^10.000, 0, Ego, 110.500, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.961', csv, re.MULTILINE))
        self.assertTrue(re.search('^10.000, 1, Target, 141.000, -1.535, 0.000, 0.000, 0.000, 0.000, 20.000, 0.000, 4.046', csv, re.MULTILINE))
        self.assertTrue(re.search('^10.100, 0, Ego, 111.500, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 3.818', csv, re.MULTILINE))
        self.assertTrue(re.search('^10.100, 1, Target, 142.950, -1.535, 0.000, 0.000, 0.000, 0.000, 19.500, 0.000, 3.334', csv, re.MULTILINE))
        self.assertTrue(re.search('^13.900, 0, Ego, 149.500, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 5.575', csv, re.MULTILINE))
        self.assertTrue(re.search('^13.900, 1, Target, 180.000, -1.535, 0.000, 0.000, 0.000, 0.000, 0.500, 0.000, 2.377', csv, re.MULTILINE))
        self.assertTrue(re.search('^14.000, 0, Ego, 150.500, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 2.149', csv, re.MULTILINE))
        self.assertTrue(re.search('^14.000, 1, Target, 180.000, -1.535, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 2.377', csv, re.MULTILINE))
        self.assertTrue(re.search('^14.100, 0, Ego, 151.500, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 5.006', csv, re.MULTILINE))
        self.assertTrue(re.search('^14.100, 1, Target, 180.050, -1.535, 0.000, 0.000, 0.000, 0.000, 0.500, 0.000, 2.520', csv, re.MULTILINE))

    def test_action_injection(self):
        # this test case exercises the action injection mechanism

        log, _, _, _ = run_scenario(esmini_arguments='--osc ../resources/xosc/cut-in.xosc ' + COMMON_ESMINI_ARGS, application='code-examples-bin/action_injection')

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*cut-in.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('.0.100.* CutInActStart: true, delay: 0.00, 0.1000 > 0.0000, edge: none', log)  is not None)
        self.assertTrue(re.search('.2.100.* Adding action LaneOffsetAction', log)  is not None)
        self.assertTrue(re.search('.4.700.* LaneOffsetAction_0 runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.7.100.* Adding action LaneChangeAction_1', log)  is not None)
        self.assertTrue(re.search('.9.600.* Adding action SpeedAction_2', log)  is not None)
        self.assertTrue(re.search('.10.200.* Injected action LaneChangeAction_1 finished', log)  is not None)
        self.assertTrue(re.search('.11.100.* Adding action SpeedAction_3', log)  is not None)
        self.assertTrue(re.search('.11.100.* Action SpeedAction_2 of type SpeedAction already ongoing for Ego, stopping it', log)  is not None)
        self.assertTrue(re.search('.14.900.* SpeedAction_3 runningState -> endTransition -> completeState', log)  is not None)

        # Check vehicle key positions
        csv = generate_csv()

        self.assertTrue(re.search('^5.000, 0, Ego, 9.480, 199.964, -0.348, 1.562, 0.002, 0.000, 30.000, -0.000, 1.315', csv, re.MULTILINE))
        self.assertTrue(re.search('^8.400, 0, Ego, 9.244, 298.946, -0.526, 1.620, 0.002, 0.000, 30.000, 0.003, 3.717', csv, re.MULTILINE))
        self.assertTrue(re.search('^9.500, 0, Ego, 7.679, 331.906, -0.590, 1.604, 0.002, 0.000, 30.000, -0.005, 3.755', csv, re.MULTILINE))
        self.assertTrue(re.search('^9.600, 0, Ego, 7.602, 334.904, -0.596, 1.599, 0.002, 0.000, 30.000, -0.006, 6.043', csv, re.MULTILINE))
        self.assertTrue(re.search('^10.500, 0, Ego, 7.772, 361.831, -0.648, 1.548, 0.002, 0.000, 29.753, -0.000, 1.278', csv, re.MULTILINE))
        self.assertTrue(re.search('^12.500, 0, Ego, 9.130, 413.049, -0.741, 1.540, 0.002, 0.000, 18.760, -0.001, 3.156', csv, re.MULTILINE))
        self.assertTrue(re.search('^12.600, 0, Ego, 9.187, 414.845, -0.744, 1.539, 0.002, 0.000, 17.960, -0.001, 2.004', csv, re.MULTILINE))

    def test_multi_controller(self):
        # this test case exercises assignment and activation of two controllers, partly overlapping in time
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/multi_controller.xosc'), COMMON_ESMINI_ARGS + "--seed 397860069")

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*multi_controller.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('.1.100.* SloppyDriverActivateCondition: true, delay: 0.00, 1.1000 > 1.0000, edge: none', log)  is not None)
        self.assertTrue(re.search('.1.100.* Controller sloppy_driver active on domains: Lateral \\(mask=0x2\\)', log)  is not None)
        self.assertTrue(re.search('.5.100.* InteractiveDriverLateralCondition: true, delay: 0.00, 5.1000 > 5.0000, edge: none', log)  is not None)
        self.assertTrue(re.search('.5.100.* Controller interactive_driver active on domains: Longitudinal \\(mask=0x1\\)', log)  is not None)
        self.assertTrue(re.search('.10.100.* Controller sloppy_driver active on domains: None \\(mask=0x0\\)', log)  is not None)
        self.assertTrue(re.search('.15.100.* Controller interactive_driver active on domains: None \\(mask=0x0\\)', log)  is not None)
        self.assertTrue(re.search('.15.100.* Story runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.20.100.* storyBoard runningState -> stopTransition -> completeState', log)  is not None)

        # Check vehicle key positions
        csv = generate_csv()

        self.assertTrue(re.search('2.500, 0, Ego, 57.500, -1.535, 0.000, 0.000, 0.000, 0.000, 15.000, 0.000, 0.329', csv, re.MULTILINE))
        self.assertTrue(re.search('3.100, 0, Ego, 66.500, -1.890, 0.000, 6.188, 0.000, 0.000, 15.000, -0.055, 0.910', csv, re.MULTILINE))
        self.assertTrue(re.search('5.000, 0, Ego, 95.000, -4.275, 0.000, 0.091, 0.000, 0.000, 15.000, -0.004, 0.657', csv, re.MULTILINE))
        self.assertTrue(re.search('5.100, 0, Ego, 96.500, -4.152, 0.000, 0.082, 0.000, 0.000, 15.000, -0.018, 4.943', csv, re.MULTILINE))
        self.assertTrue(re.search('10.000, 0, Ego, 168.192, -5.113, 0.000, 6.139, 0.000, 0.000, 14.282, 0.043, 2.431', csv, re.MULTILINE))
        self.assertTrue(re.search('10.100, 0, Ego, 169.618, -5.279, 0.000, 0.000, 0.000, 0.000, 14.268, 0.292, 0.224', csv, re.MULTILINE))
        self.assertTrue(re.search('10.200, 0, Ego, 171.044, -5.279, 0.000, 0.000, 0.000, 0.000, 14.254, 0.000, 4.297', csv, re.MULTILINE))
        self.assertTrue(re.search('14.900, 0, Ego, 236.453, -5.279, 0.000, 0.000, 0.000, 0.000, 13.599, 0.000, 2.686', csv, re.MULTILINE))
        self.assertTrue(re.search('15.000, 0, Ego, 237.812, -5.279, 0.000, 0.000, 0.000, 0.000, 13.585, 0.000, 0.284', csv, re.MULTILINE))
        self.assertTrue(re.search('16.000, 0, Ego, 251.384, -5.279, 0.000, 0.000, 0.000, 0.000, 13.572, 0.000, 1.362', csv, re.MULTILINE))

    def test_mixed_control(self):
        # this test case exercises the action injection mechanism

        log, _, _, _ = run_scenario(esmini_arguments='--osc ../EnvironmentSimulator/code-examples/mixed_control/mixed_control.xosc ' + COMMON_ESMINI_ARGS, application='code-examples-bin/mixed_control')

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*mixed_control.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('.14.800.* AccelerateTrigger: true, delay: 0.00, rel_dist: 69.80 < 70.00, edge: rising', log)  is not None)
        self.assertTrue(re.search('.14.800.* AccelerateEvent standbyState -> startTransition -> runningState', log)  is not None)
        self.assertTrue(re.search('.16.200.* ActivateACCTrigger: true, delay: 0.00, rel_dist: 38.95 < 40.00, edge: rising', log)  is not None)
        self.assertTrue(re.search('.16.200.* Controller ACCController active on domains: Longitudinal \\(mask=0x1\\)', log)  is not None)
        self.assertTrue(re.search('.24.100.* Deactivating ctrl ACCController conflicting on domain Longitudinal \\(< osc v1.3\\)', log)  is not None)
        self.assertTrue(re.search('.24.100.* Controller ExternalController active on domains: Longitudinal \\(mask=0x1\\)', log)  is not None)
        self.assertTrue(re.search('.28.100.* ActivateACCControllerAgainEvent standbyState -> startTransition -> runningState', log)  is not None)
        self.assertTrue(re.search('.28.100.* Controller ACCController active on domains: Longitudinal \\(mask=0x1\\)', log)  is not None)
        self.assertTrue(re.search('.49.800.* AccelerateAction runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.61.300.* StandStillCondition: true, delay: 0.00, stand_still duration: 1.00 >= 1.00, edge: none', log)  is not None)

        # Check vehicle key positions
        csv = generate_csv('mixed_control.dat')

        self.assertTrue(re.search('^35.000, 0, Ego, 334.079, 343.127, 14.269, 5.907, 0.031, 0.000, 3.404, -0.038, 3.239', csv, re.MULTILINE))
        self.assertTrue(re.search('^35.000, 1, Target, 344.284, 338.329, 13.847, 5.787, 0.041, 0.000, 3.222, -0.030, 6.132', csv, re.MULTILINE))
        self.assertTrue(re.search('^55.700, 0, Ego, 415.817, 225.261, 10.713, 5.154, 6.278, 0.000, 0.051, 0.015, 6.210', csv, re.MULTILINE))

    def test_repeats_and_relative_speed(self):
        # this test case exercises restarting events and maneuvers to maintain relative speed using SpeedAction without continuous flag.

        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/repeated_relative_speed.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*repeated_relative_speed.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('.5.100.* actor_1_action_accelerate initState -> startTransition -> runningState', log)  is not None)
        self.assertTrue(re.search('.13.200.* event_reach_same_speed completed run 2 \\(of max 100\\)', log)  is not None)
        self.assertTrue(re.search('.24.200.* event_reach_same_speed_trigger2: true, delay: 0.00, relative_speed: -2.50 < -2.00, edge: none', log)  is not None)
        self.assertTrue(re.search('.29.800.* event_reach_same_speed_trigger1: true, delay: 0.00, relative_speed: 3.00 > 2.00, edge: none', log)  is not None)
        self.assertTrue(re.search('.31.400.* actor_1_maneuver_group complete after 3 executions', log)  is not None)

        # Check vehicle key positions
        csv = generate_csv()

        self.assertTrue(re.search('^7.600, 0, ego, 58.500, -1.535, 0.000, 0.000, 0.000, 0.000, 15.000, 0.000, 0.341', csv, re.MULTILINE))
        self.assertTrue(re.search('^7.600, 1, actor_1, 104.250, -1.535, 0.000, 0.000, 0.000, 0.000, 17.500, 0.000, 4.204', csv, re.MULTILINE))
        self.assertTrue(re.search('^26.200, 0, ego, 259.480, -1.535, 0.000, 0.000, 0.000, 0.000, 11.000, 0.000, 2.800', csv, re.MULTILINE))
        self.assertTrue(re.search('^26.200, 1, actor_1, 295.350, -1.535, 0.000, 0.000, 0.000, 0.000, 13.500, 0.000, 3.566', csv, re.MULTILINE))
        self.assertTrue(re.search('^40.100, 0, ego, 358.970, -1.535, 0.000, 0.000, 0.000, 0.000, 1.000, 0.000, 4.314', csv, re.MULTILINE))
        self.assertTrue(re.search('^40.100, 1, actor_1, 385.150, -1.535, 0.000, 0.000, 0.000, 0.000, 1.000, 0.000, 2.527', csv, re.MULTILINE))

    def test_ad_hoc_traffic(self):
        # this test case exercises the action injection mechanism

        log, _, _, _ = run_scenario(esmini_arguments='--headless', application='code-examples-bin/ad_hoc_traffic')

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*ad_hoc_traffic/empty_scenario.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('\n.0.000.* my_manouver_group initState -> startTransition -> runningState', log)  is not None)
        self.assertTrue(re.search('\n.0.000.* Add and activate new object "object_0" \\(id 0\\)', log)  is not None)
        self.assertTrue(re.search('\n.1.500.* Add and activate new object "object_1" \\(id 1\\)', log)  is not None)
        self.assertTrue(re.search('\n.1.500.* Add and activate new object "misc_object_0" \\(id 2\\)', log)  is not None)
        self.assertTrue(re.search('\n.2.900.* Add and activate new object "object_2" \\(id 3\\)', log)  is not None)
        self.assertTrue(re.search('\n.2.900.* Add and activate new object "misc_object_1" \\(id 4\\)', log)  is not None)
        self.assertTrue(re.search('\n.4.400.* Add and activate new object "object_3" \\(id 5\\)', log)  is not None)
        self.assertTrue(re.search('\n.5.800.* Add and activate new object "object_4" \\(id 6\\)', log)  is not None)
        self.assertTrue(re.search('\n.7.200.* Add and activate new object "object_5" \\(id 7\\)', log)  is not None)
        self.assertTrue(re.search('\n.8.700.* Add and activate new object "object_6" \\(id 8\\)', log)  is not None)
        self.assertTrue(re.search('\n.10.100.* Add and activate new object "object_7" \\(id 9\\)', log)  is not None)
        self.assertTrue(re.search('\n.11.600.* Add and activate new object "object_8" \\(id 10\\)', log)  is not None)
        self.assertTrue(re.search('\n.13.000.* Add and activate new object "object_9" \\(id 11\\)', log)  is not None)
        self.assertTrue(re.search('\n.14.400.* Add and activate new object "object_10" \\(id 12\\)', log)  is not None)
        self.assertTrue(re.search('\n.15.900.* Add and activate new object "object_11" \\(id 13\\)', log)  is not None)
        self.assertTrue(re.search('\n.17.300.* Add and activate new object "object_12" \\(id 14\\)', log)  is not None)
        self.assertTrue(re.search('\n.18.800.* Add and activate new object "object_13" \\(id 15\\)', log)  is not None)
        self.assertTrue(re.search('\n.20.200.* Add and activate new object "object_14" \\(id 16\\)', log)  is not None)
        self.assertTrue(re.search('\n.21.600.* Add and activate new object "object_15" \\(id 17\\)', log)  is not None)
        self.assertTrue(re.search('\n.23.100.* Add and activate new object "object_16" \\(id 18\\)', log)  is not None)
        self.assertTrue(re.search('\n.24.500.* Add and activate new object "object_17" \\(id 19\\)', log)  is not None)
        self.assertTrue(re.search('\n.26.000.* Add and activate new object "object_18" \\(id 20\\)', log)  is not None)
        self.assertTrue(re.search('\n.27.400.* Add and activate new object "object_19" \\(id 21\\)', log)  is not None)
        self.assertTrue(re.search('\n.28.800.* Add and activate new object "object_20" \\(id 22\\)', log)  is not None)

        # Check vehicle key positions
        csv = generate_csv("empty_scenario.dat")

        self.assertTrue(re.search('^0.200, 0, object_0, 2.778, -1.500, 0.000, 0.000, 0.000, 0.000, 27.778, 0.000, 3.307', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.500, 0, object_0, 38.889, -1.500, 0.000, 0.000, 0.000, 0.000, 27.778, 0.000, 5.950', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.600, 0, object_0, 41.667, -1.500, 0.000, 0.000, 0.000, 0.000, 27.778, 0.000, 1.320', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.600, 1, object_1, 2.778, -1.500, 0.000, 0.000, 0.000, 0.000, 27.778, 0.000, 1.653', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.700, 0, object_0, 44.444, -1.500, 0.000, 0.000, 0.000, 0.000, 27.778, 0.000, 2.974', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.700, 1, object_1, 5.556, -1.500, 0.000, 0.000, 0.000, 0.000, 27.778, 0.000, 3.307', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.500, 1, object_1, 500.000, -1.500, 0.000, 0.000, 0.000, 0.000, 27.778, 0.000, 2.288', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.500, 2, misc_object_0, 100.000, 5.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.500, 3, object_2, 461.111, -1.500, 0.000, 0.000, 0.000, 0.000, 27.778, 0.000, 4.275', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.500, 4, misc_object_1, 200.000, 5.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.500, 5, object_3, 419.444, -1.500, 0.000, 0.000, 0.000, 0.000, 27.778, 0.000, 4.607', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.500, 6, object_4, 380.556, -1.500, 0.000, 0.000, 0.000, 0.000, 27.778, 0.000, 0.311', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.500, 7, object_5, 341.667, -1.500, 0.000, 0.000, 0.000, 0.000, 27.778, 0.000, 2.297', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.500, 8, object_6, 300.000, -1.500, 0.000, 0.000, 0.000, 0.000, 27.778, 0.000, 2.630', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.500, 9, object_7, 261.111, -1.500, 0.000, 0.000, 0.000, 0.000, 27.778, 0.000, 4.616', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.500, 10, object_8, 219.444, -1.500, 0.000, 0.000, 0.000, 0.000, 27.778, 0.000, 4.949', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.500, 11, object_9, 180.556, -1.500, 0.000, 0.000, 0.000, 0.000, 27.778, 0.000, 0.652', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.500, 12, object_10, 141.667, -1.500, 0.000, 0.000, 0.000, 0.000, 27.778, 0.000, 2.638', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.500, 13, object_11, 100.000, -1.500, 0.000, 0.000, 0.000, 0.000, 27.778, 0.000, 2.971', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.500, 14, object_12, 61.111, -1.500, 0.000, 0.000, 0.000, 0.000, 27.778, 0.000, 4.957', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.500, 15, object_13, 19.444, -1.500, 0.000, 0.000, 0.000, 0.000, 27.778, 0.000, 5.290', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.600, 3, object_2, 463.889, -1.500, 0.000, 0.000, 0.000, 0.000, 27.778, 0.000, 5.928', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.600, 5, object_3, 422.222, -1.500, 0.000, 0.000, 0.000, 0.000, 27.778, 0.000, 6.261', csv, re.MULTILINE))

        if check_config_bool_true("RUN_OSI_TESTS"):
            # Check OSI data, that misc objects are added but appearing only once
            osi_csv = generate_csv_from_osi()
            self.assertTrue(re.search('^1.600000, 15, obj15, 1, MEDIUM_CAR, 2.77.*$\n^1.600000, 16, misc_obj16, 2, 3, 100.0.*$\n^1.700000, 14, obj14, 0, MEDIUM_CAR, 44.44',
                                    osi_csv, re.MULTILINE))
            self.assertTrue(re.search('^3.000000, 17, obj17, 3, MEDIUM_CAR, 2.77.*$\n^3.000000, 18, misc_obj18, 4, 3, 200.0.*$\n^3.100000, 14, obj14, 0, MEDIUM_CAR, 83.33',
                                    osi_csv, re.MULTILINE))
            self.assertTrue(re.search('^3.100000, 15, obj15, 1, MEDIUM_CAR, 44.44.*$\n^3.100000, 17, obj17, 3, MEDIUM_CAR, 5.55',
                                    osi_csv, re.MULTILINE))
        else:
            print("Skipping part of test due to lacking OSI support ", end='', file=sys.stderr)

    def test_rising_edge(self):
        # This test case checks rising condition edge. A car is accelerating from 0 up to 10m/s, then braking to a stop.
        # Stop condition is speed < 1 on rising edge, which happens only after speed reach < 1 after being greater.

        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/rising_edge.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*rising_edge.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('.9.600.* StopTrigger: true, delay: 0.00, speed: 0.80 < 1.00, edge: rising', log)  is not None)

        # Check vehicle key positions
        csv = generate_csv()

        self.assertTrue(re.search('^4.900, 0, Ego, 64.500, -1.535, 0.000, 0.000, 0.000, 0.000, 9.800, 0.000, 0.885', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.000, 0, Ego, 65.500, -1.535, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 3.742', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.100, 0, Ego, 66.480, -1.535, 0.000, 0.000, 0.000, 0.000, 9.800, 0.000, 0.259', csv, re.MULTILINE))
        self.assertTrue(re.search('^9.500, 0, Ego, 89.800, -1.535, 0.000, 0.000, 0.000, 0.000, 1.000, 0.000, 4.056', csv, re.MULTILINE))
        self.assertTrue(re.search('^9.600, 0, Ego, 89.880, -1.535, 0.000, 0.000, 0.000, 0.000, 0.800, 0.000, 4.284', csv, re.MULTILINE))

    def test_traj_heading(self):
        # This test case checks correct handling of driving direction wrt trajectory control point headings, specified or not
        # The scenario contains 11 vehicles and trajectories or various types and configurations, according to table in
        # esmini User guide: https://esmini.github.io/#_trajectory_moving_and_driving_direction

        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/trajectory_heading.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*trajectory_heading.xosc', log)  is not None)
        self.assertTrue(re.search('.9.000.* Init bicycle1 RoutingAction runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.9.000.* Init scooter1 RoutingAction runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.9.000.* Init car_white RoutingAction runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.9.000.* Init car_red RoutingAction runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.9.000.* Init car_blue RoutingAction runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.9.000.* Init car_yellow RoutingAction runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.9.000.* Init van_red RoutingAction runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.9.000.* Init motorbike RoutingAction runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.9.000.* Init car_trailer RoutingAction runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.9.000.* Init semi_tractor RoutingAction runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.9.000.* Init truck_yellow RoutingAction runningState -> endTransition -> completeState', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('.10.100.* StopCondition: true, delay: 0.00, 10.1000 > 10.0000, edge: none', log)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('0.000, 0, bicycle1, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('0.000, 1, scooter1, -15.000, 4.000, 0.000, 3.142, 0.000, 0.000, -10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('0.000, 2, car_white, -30.000, 8.000, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('0.000, 3, car_red, -45.000, 12.000, 0.000, 3.142, 0.000, 0.000, -10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('0.000, 4, car_blue, -60.000, 16.000, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('0.000, 5, car_yellow, -75.000, 20.000, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('0.000, 6, van_red, -60.000, 54.000, 0.000, 2.620, 0.000, 0.000, -10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('0.000, 7, motorbike, -105.000, 28.000, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('0.000, 8, car_trailer, -90.000, 62.000, 0.000, 5.762, 0.000, 0.000, 10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('0.000, 9, semi_tractor, -135.000, 36.000, 0.000, 3.142, 0.000, 0.000, -10.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('0.000, 10, truck_yellow, -150.000, 40.000, 0.000, 3.142, 0.000, 0.000, -10.000, 0.000, 0.000', csv, re.MULTILINE))

        self.assertTrue(re.search('0.100, 0, bicycle1, 1.000, 0.000, 0.000, 0.000, 0.000, 0.000, 10.000, 0.001, 2.857', csv, re.MULTILINE))
        self.assertTrue(re.search('0.100, 1, scooter1, -14.000, 4.000, 0.000, 3.142, 0.000, 0.000, -10.000, -0.000, -2.857', csv, re.MULTILINE))
        self.assertTrue(re.search('0.100, 2, car_white, -29.000, 8.000, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 2.857', csv, re.MULTILINE))
        self.assertTrue(re.search('0.100, 3, car_red, -44.000, 12.000, 0.000, 3.142, 0.000, 0.000, -10.000, 0.000, -2.857', csv, re.MULTILINE))
        self.assertTrue(re.search('0.100, 4, car_blue, -59.000, 16.000, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 2.857', csv, re.MULTILINE))
        self.assertTrue(re.search('0.100, 5, car_yellow, -74.000, 20.000, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 2.857', csv, re.MULTILINE))
        self.assertTrue(re.search('0.100, 6, van_red, -59.134, 53.500, 0.000, 2.620, 0.000, 0.000, -10.000, 0.000, -2.857', csv, re.MULTILINE))
        self.assertTrue(re.search('0.100, 7, motorbike, -104.000, 28.000, 0.000, 0.000, 0.000, 0.000, 10.000, 0.000, 2.857', csv, re.MULTILINE))
        self.assertTrue(re.search('0.100, 8, car_trailer, -89.134, 61.500, 0.000, 5.762, 0.000, 0.000, 10.000, 0.000, 2.857', csv, re.MULTILINE))
        self.assertTrue(re.search('0.100, 9, semi_tractor, -134.000, 36.000, 0.000, 3.142, 0.000, 0.000, -10.000, 0.000, -2.857', csv, re.MULTILINE))
        self.assertTrue(re.search('0.100, 10, truck_yellow, -149.000, 40.000, 0.000, 3.142, 0.000, 0.000, -10.000, 0.000, -2.857', csv, re.MULTILINE))

        self.assertTrue(re.search('5.900, 0, bicycle1, 50.824, 21.537, 0.000, 1.218, 0.000, 0.000, 10.000, 0.110, 5.209', csv, re.MULTILINE))
        self.assertTrue(re.search('5.900, 1, scooter1, 35.824, 25.537, 0.000, 4.360, 0.000, 0.000, -10.000, -0.050, -5.209', csv, re.MULTILINE))
        self.assertTrue(re.search('5.900, 2, car_white, 25.115, 22.500, 0.000, 1.048, 0.000, 0.000, 10.000, 1.001, 5.209', csv, re.MULTILINE))
        self.assertTrue(re.search('5.900, 3, car_red, 10.115, 26.500, 0.000, 4.189, 0.000, 0.000, -10.000, -1.001, -5.209', csv, re.MULTILINE))
        self.assertTrue(re.search('5.900, 4, car_blue, -4.886, 30.500, 0.000, 1.047, 0.000, 0.000, 10.000, 1.001, 5.207', csv, re.MULTILINE))
        self.assertTrue(re.search('5.900, 5, car_yellow, -19.885, 34.500, 0.000, 1.045, 0.000, 0.000, 10.000, 1.002, 5.209', csv, re.MULTILINE))
        self.assertTrue(re.search('5.900, 6, van_red, -59.135, 24.499, 0.000, 0.390, 0.000, 0.000, -10.000, 0.370, -5.209', csv, re.MULTILINE))
        self.assertTrue(re.search('5.900, 7, motorbike, -49.886, 42.500, 0.000, 1.045, 0.000, 0.000, 10.000, 0.956, 5.207', csv, re.MULTILINE))
        self.assertTrue(re.search('5.900, 8, car_trailer, -89.135, 32.499, 0.000, 3.531, 0.000, 0.000, 10.000, 0.000, 5.209', csv, re.MULTILINE))
        self.assertTrue(re.search('5.900, 9, semi_tractor, -79.885, 50.500, 0.000, 4.187, 0.000, 0.000, -10.000, -1.002, -5.209', csv, re.MULTILINE))
        self.assertTrue(re.search('5.900, 10, truck_yellow, -94.886, 54.500, 0.000, 4.187, 0.000, 0.000, -10.000, -1.002, -5.207', csv, re.MULTILINE))

        self.assertTrue(re.search('6.100, 0, bicycle1, 51.435, 23.441, 0.000, 1.302, 0.000, 0.000, 10.000, 0.114, 4.640', csv, re.MULTILINE))
        self.assertTrue(re.search('6.100, 1, scooter1, 36.435, 27.441, 0.000, 4.444, 0.000, 0.000, -10.000, -0.052, -4.640', csv, re.MULTILINE))
        self.assertTrue(re.search('6.100, 2, car_white, 25.113, 23.500, 0.000, 2.095, 0.000, 0.000, 10.000, 1.001, 4.640', csv, re.MULTILINE))
        self.assertTrue(re.search('6.100, 3, car_red, 10.113, 27.500, 0.000, 5.236, 0.000, 0.000, -10.000, -1.001, -4.640', csv, re.MULTILINE))
        self.assertTrue(re.search('6.100, 4, car_blue, -4.886, 31.500, 0.000, 2.094, 0.000, 0.000, 10.000, 1.001, 4.638', csv, re.MULTILINE))
        self.assertTrue(re.search('6.100, 5, car_yellow, -19.887, 35.500, 0.000, 2.095, 0.000, 0.000, 10.000, 1.002, 4.640', csv, re.MULTILINE))
        self.assertTrue(re.search('6.100, 6, van_red, -61.001, 24.000, 0.000, 0.130, 0.000, 0.000, -10.000, 0.370, -4.640', csv, re.MULTILINE))
        self.assertTrue(re.search('6.100, 7, motorbike, -49.886, 43.500, 0.000, 2.095, 0.000, 0.000, 10.000, 0.956, 4.638', csv, re.MULTILINE))
        self.assertTrue(re.search('6.100, 8, car_trailer, -91.001, 32.000, 0.000, 3.271, 0.000, 0.000, 10.000, 0.000, 4.640', csv, re.MULTILINE))
        self.assertTrue(re.search('6.100, 9, semi_tractor, -79.887, 51.500, 0.000, 5.237, 0.000, 0.000, -10.000, -1.002, -4.640', csv, re.MULTILINE))
        self.assertTrue(re.search('6.100, 10, truck_yellow, -94.886, 55.500, 0.000, 5.237, 0.000, 0.000, -10.000, -1.002, -4.638', csv, re.MULTILINE))

        self.assertTrue(re.search('10.000, 0, bicycle1, 40.099, 47.103, 0.000, 2.835, 0.000, 0.000, 0.000, 0.168, 5.815', csv, re.MULTILINE))
        self.assertTrue(re.search('10.000, 1, scooter1, 25.099, 51.103, 0.000, 5.977, 0.000, 0.000, 0.000, -0.077, -5.815', csv, re.MULTILINE))
        self.assertTrue(re.search('10.000, 2, car_white, -0.001, 38.001, 0.000, 2.618, 0.000, 0.000, 0.000, 0.000, 5.815', csv, re.MULTILINE))
        self.assertTrue(re.search('10.000, 3, car_red, -15.001, 42.001, 0.000, 5.760, 0.000, 0.000, 0.000, -0.000, -5.815', csv, re.MULTILINE))
        self.assertTrue(re.search('10.000, 4, car_blue, -30.000, 46.000, 0.000, 2.618, 0.000, 0.000, 0.000, 0.000, 5.812', csv, re.MULTILINE))
        self.assertTrue(re.search('10.000, 5, car_yellow, -45.001, 50.001, 0.000, 2.620, 0.000, 0.000, 0.000, 0.000, 5.815', csv, re.MULTILINE))
        self.assertTrue(re.search('10.000, 6, van_red, -90.000, 24.000, 0.000, 0.000, 0.000, 0.000, 0.000, -0.000, -5.815', csv, re.MULTILINE))
        self.assertTrue(re.search('10.000, 7, motorbike, -75.000, 58.000, 0.000, 2.620, 0.000, 0.000, 0.000, 0.000, 5.812', csv, re.MULTILINE))
        self.assertTrue(re.search('10.000, 8, car_trailer, -120.000, 32.000, 0.000, 3.142, 0.000, 0.000, 0.000, 0.000, 5.815', csv, re.MULTILINE))
        self.assertTrue(re.search('10.000, 9, semi_tractor, -104.999, 65.999, 0.000, 5.762, 0.000, 0.000, 0.000, -0.000, -5.815', csv, re.MULTILINE))
        self.assertTrue(re.search('10.000, 10, truck_yellow, -120.000, 70.000, 0.000, 5.762, 0.000, 0.000, 0.000, -0.000, -5.812', csv, re.MULTILINE))

    def test_traj_speed(self):
        # This test case checks correct handling of driving speed wrt specified speed and trajectory control point headings, specified or not
        # The scenario contains 11 vehicles and trajectories or various types and configurations, according to table in
        # esmini User guide: https://esmini.github.io/#_trajectory_moving_and_driving_direction
        # the speed profile is simply starting at 20 m/s, decelerating linearly to -20, then accelerating to 20 again
        # the heading of the entities is expected to remain aligned to the trajectory according to initial conditions

        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/trajectory_speed.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*trajectory_speed.xosc', log)  is not None)
        self.assertTrue(re.search('.9.000.* Init car_blue RoutingAction runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.9.000.* Init motorbike RoutingAction runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.9.000.* Init truck_yellow RoutingAction runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.13.300.* Init bicycle1 RoutingAction runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.13.300.* Init scooter1 RoutingAction runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.13.300.* Init car_white RoutingAction runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.13.300.* Init car_red RoutingAction runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.13.300.* Init car_yellow RoutingAction runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.13.300.* Init van_red RoutingAction runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.13.300.* Init car_trailer RoutingAction runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.13.300.* Init semi_tractor RoutingAction runningState -> endTransition -> completeState', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('.15.100.* StopCondition: true, delay: 0.00, 15.1000 > 15.0000, edge: none', log)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('0.000, 0, bicycle1, 0.000, 0.000, 0.000, 1.571, 0.000, 0.000, 20.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('0.000, 1, scooter1, -4.000, -15.000, 0.000, 4.712, 0.000, 0.000, -20.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('0.000, 2, car_white, -8.000, -30.000, 0.000, 1.571, 0.000, 0.000, 20.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('0.000, 3, car_red, -12.000, -45.000, 0.000, 4.712, 0.000, 0.000, -20.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('0.000, 4, car_blue, -16.000, -60.000, 0.000, 1.571, 0.000, 0.000, -20.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('0.000, 5, car_yellow, -20.000, -75.000, 0.000, 1.570, 0.000, 0.000, 20.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('0.000, 6, van_red, -54.000, -60.000, 0.000, 4.190, 0.000, 0.000, -20.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('0.000, 7, motorbike, -28.000, -105.000, 0.000, 1.570, 0.000, 0.000, -20.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('0.000, 8, car_trailer, -62.000, -90.000, 0.000, 1.048, 0.000, 0.000, 20.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('0.000, 9, semi_tractor, -36.000, -135.000, 0.000, 4.712, 0.000, 0.000, -20.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('0.000, 10, truck_yellow, -40.000, -150.000, 0.000, 4.712, 0.000, 0.000, -20.000, 0.000, 0.000', csv, re.MULTILINE))

        self.assertTrue(re.search('6.600, 0, bicycle1, -28.038, 52.206, 0.000, 3.080, 0.000, 0.000, 0.200, 0.123, 5.416', csv, re.MULTILINE))
        self.assertTrue(re.search('6.600, 1, scooter1, -32.038, 37.206, 0.000, 6.222, 0.000, 0.000, -0.200, -0.056, -5.416', csv, re.MULTILINE))
        self.assertTrue(re.search('6.600, 2, car_white, -25.835, 21.069, 0.000, 4.189, 0.000, 0.000, 0.200, 0.000, 5.416', csv, re.MULTILINE))
        self.assertTrue(re.search('6.600, 3, car_red, -29.835, 6.069, 0.000, 1.047, 0.000, 0.000, -0.200, (-0.000|0.000), -5.416', csv, re.MULTILINE))
        self.assertTrue(re.search('6.600, 4, car_blue, -34.000, -9.216, 0.000, 4.189, 0.000, 0.000, 10.000, 0.000, 0.074', csv, re.MULTILINE))
        self.assertTrue(re.search('6.600, 5, car_yellow, -37.835, -23.931, 0.000, 4.190, 0.000, 0.000, 0.200, 0.000, 5.416', csv, re.MULTILINE))
        self.assertTrue(re.search('6.600, 6, van_red, -24.000, -65.671, 0.000, 1.570, 0.000, 0.000, -0.200, -0.000, -5.416', csv, re.MULTILINE))
        self.assertTrue(re.search('6.600, 7, motorbike, -46.000, -54.216, 0.000, 4.190, 0.000, 0.000, 10.000, 0.000, 0.074', csv, re.MULTILINE))
        self.assertTrue(re.search('6.600, 8, car_trailer, -32.000, -95.671, 0.000, 4.712, 0.000, 0.000, 0.200, (-0.000|0.000), 5.416', csv, re.MULTILINE))
        self.assertTrue(re.search('6.600, 9, semi_tractor, -53.835, -83.931, 0.000, 1.048, 0.000, 0.000, -0.200, (-0.000|0.000), -5.416', csv, re.MULTILINE))
        self.assertTrue(re.search('6.600, 10, truck_yellow, -58.000, -99.216, 0.000, 1.048, 0.000, 0.000, -10.000, -0.000, -0.074', csv, re.MULTILINE))

        self.assertTrue(re.search('6.700, 0, bicycle1, -28.028, 52.206, 0.000, 3.080, 0.000, 0.000, -0.100, 0.123, 5.388', csv, re.MULTILINE))
        self.assertTrue(re.search('6.700, 1, scooter1, -32.028, 37.206, 0.000, 6.221, 0.000, 0.000, 0.100, -0.056, -5.388', csv, re.MULTILINE))
        self.assertTrue(re.search('6.700, 2, car_white, -25.830, 21.078, 0.000, 4.189, 0.000, 0.000, -0.100, 0.000, 5.388', csv, re.MULTILINE))
        self.assertTrue(re.search('6.700, 3, car_red, -29.830, 6.078, 0.000, 1.047, 0.000, 0.000, 0.100, (-0.000|0.000), -5.388', csv, re.MULTILINE))
        self.assertTrue(re.search('6.700, 4, car_blue, -34.500, -10.082, 0.000, 4.189, 0.000, 0.000, 10.000, 0.000, 2.931', csv, re.MULTILINE))
        self.assertTrue(re.search('6.700, 5, car_yellow, -37.830, -23.922, 0.000, 4.190, 0.000, 0.000, -0.100, 0.000, 5.388', csv, re.MULTILINE))
        self.assertTrue(re.search('6.700, 6, van_red, -24.000, -65.661, 0.000, 1.570, 0.000, 0.000, 0.100, -0.000, -5.388', csv, re.MULTILINE))
        self.assertTrue(re.search('6.700, 7, motorbike, -46.500, -55.082, 0.000, 4.190, 0.000, 0.000, 10.000, 0.000, 2.931', csv, re.MULTILINE))
        self.assertTrue(re.search('6.700, 8, car_trailer, -32.000, -95.661, 0.000, 4.712, 0.000, 0.000, -0.100, (-0.000|0.000), 5.388', csv, re.MULTILINE))
        self.assertTrue(re.search('6.700, 9, semi_tractor, -53.830, -83.922, 0.000, 1.048, 0.000, 0.000, 0.100, (-0.000|0.000), -5.388', csv, re.MULTILINE))
        self.assertTrue(re.search('6.700, 10, truck_yellow, -58.500, -100.082, 0.000, 1.048, 0.000, 0.000, -10.000, -0.000, -2.931', csv, re.MULTILINE))

        self.assertTrue(re.search('13.200, 0, bicycle1, -0.000, 0.660, 0.000, 1.571, 0.000, 0.000, -19.600, 0.003, -4.397', csv, re.MULTILINE))
        self.assertTrue(re.search('13.200, 1, scooter1, -4.000, -14.340, 0.000, 4.713, 0.000, 0.000, 19.600, -0.001, 4.397', csv, re.MULTILINE))
        self.assertTrue(re.search('13.200, 2, car_white, -8.000, -29.340, 0.000, 1.571, 0.000, 0.000, -19.600, -0.000, -4.397', csv, re.MULTILINE))
        self.assertTrue(re.search('13.200, 3, car_red, -12.000, -44.340, 0.000, 4.712, 0.000, 0.000, 19.600, 0.000, 4.397', csv, re.MULTILINE))
        self.assertTrue(re.search('13.200, 4, car_blue, -46.000, -30.000, 0.000, 4.189, 0.000, 0.000, 0.000, 0.000, 5.812', csv, re.MULTILINE))
        self.assertTrue(re.search('13.200, 5, car_yellow, -20.000, -74.340, 0.000, 1.570, 0.000, 0.000, -19.600, -0.000, -4.397', csv, re.MULTILINE))
        self.assertTrue(re.search('13.200, 6, van_red, -53.670, -59.428, 0.000, 4.190, 0.000, 0.000, 19.600, 0.000, 4.397', csv, re.MULTILINE))
        self.assertTrue(re.search('13.200, 7, motorbike, -58.000, -75.000, 0.000, 4.190, 0.000, 0.000, 0.000, 0.000, 5.812', csv, re.MULTILINE))
        self.assertTrue(re.search('13.200, 8, car_trailer, -61.670, -89.428, 0.000, 1.048, 0.000, 0.000, -19.600, (-0.000|0.000), -4.397', csv, re.MULTILINE))
        self.assertTrue(re.search('13.200, 9, semi_tractor, -36.000, -134.340, 0.000, 4.712, 0.000, 0.000, 19.600, 0.000, 4.397', csv, re.MULTILINE))
        self.assertTrue(re.search('13.200, 10, truck_yellow, -70.000, -120.000, 0.000, 1.048, 0.000, 0.000, 0.000, -0.000, -5.812', csv, re.MULTILINE))

        self.assertTrue(re.search('', csv, re.MULTILINE))

    def test_traj_special_cases(self):
        # This test case checks changing speed and heading of vehicles according to trajectory control points
        # The scenario contains 2 vehicles, first will just unrealistically follow a trajectory with an instant 180 degree turn
        # the second will start reversing to 180-degree turning point, then pause for a second, then driving forward.
        # for info on trajectory interpretation, see:
        # esmini User guide: https://esmini.github.io/#_trajectory_moving_and_driving_direction

        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/trajectory_special_cases.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*trajectory_special_cases.xosc', log)  is not None)
        self.assertTrue(re.search('.6.200.* Init car_white RoutingAction runningState -> endTransition -> completeState', log)  is not None)
        self.assertTrue(re.search('.7.200.* Init car_red RoutingAction runningState -> endTransition -> completeState', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('.8.100.* StopCondition: true, delay: 0.00, 8.1000 > 8.0000, edge: none', log)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('0.000, 0, car_white, 0.000, 0.000, 0.000, 3.142, 0.000, 0.000, 8.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('0.000, 1, car_red, -12.000, 15.000, 0.000, 0.000, 0.000, 0.000, -8.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('2.500, 0, car_white, -17.070, -7.072, 0.000, 4.320, 0.000, 0.000, 8.000, 0.529, 0.594', csv, re.MULTILINE))
        self.assertTrue(re.search('2.500, 1, car_red, -29.070, 7.930, 0.000, 1.180, 0.000, 0.000, -7.999, -0.526, -0.590', csv, re.MULTILINE))
        self.assertTrue(re.search('3.900, 0, car_white, -17.070, -15.868, 0.000, 0.944, 0.000, 0.000, 8.000, 1.167, 1.178', csv, re.MULTILINE))
        self.assertTrue(re.search('3.900, 1, car_red, -29.070, -2.070, 0.000, 1.570, 0.000, 0.000, -0.000, (-0.000|0.000), -4.029', csv, re.MULTILINE))
        self.assertTrue(re.search('6.200, 0, car_white, -17.070, 2.532, 0.000, 1.571, 0.000, 0.000, 8.000, 0.000, 3.484', csv, re.MULTILINE))
        self.assertTrue(re.search('6.200, 1, car_red, -29.070, 9.530, 0.000, 1.570, 0.000, 0.000, 8.000, (-0.000|0.000), 1.696', csv, re.MULTILINE))
        self.assertTrue(re.search('8.000, 0, car_white, -17.070, 2.532, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 3.484', csv, re.MULTILINE))
        self.assertTrue(re.search('8.000, 1, car_red, -29.070, 17.530, 0.000, 1.570, 0.000, 0.000, 0.000, (-0.000|0.000), 5.703', csv, re.MULTILINE))

    def test_scenario_not_found(self):
        # This test case checks handling of missing scenario file
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'dummy_folder/dummy_filename.xosc'), COMMON_ESMINI_ARGS, ignoreReturnCode = True)

        # Check some initialization steps
        self.assertTrue(re.search("Couldn't locate OpenSCENARIO file dummy_filename.xosc", log)  is not None)

    def test_lane_change_simple(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'resources/xosc/lane_change_simple.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*lane_change_simple.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.0.100.* CutInActStart: true, delay: 0.00, 0.1000 > 0.0000, edge: risingOrFalling', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.8.500.* Lane change event completed run 1 \\(of max 2\\)', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.35.600.* End Of Road condition: true, delay: 0.00, end_of_road duration: 2.50 >= 2.50, edge: rising', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.43.100.* End Of Road speed event completed run 1 \\(of max 2\\)', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.44.700.* Lane change event complete after 2 executions', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.79.200.* End Of Road speed event complete after 2 executions', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.107.900.* Lane change act runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.119.400.* Act 2 init event completed run 1 \\(of max 2\\)', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.123.400.* Act 2 init event complete after 2 executions', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.175.200.* Act 2 End Of Road teleport event complete after 2 executions', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.183.300.* storyBoard runningState -> stopTransition -> completeState', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^20.000, 0, Ego, 427.438, 1.535, 0.000, 0.000, 0.000, 0.000, 25.000, 0.000, 1.896', csv, re.MULTILINE))
        self.assertTrue(re.search('^43.000, 0, Ego, 101.859, 0.358, 0.000, 0.048, 0.000, 0.000, 24.987, -0.001, 1.808', csv, re.MULTILINE))
        self.assertTrue(re.search('^100.000, 0, Ego, 595.746, 66.205, 0.000, 1.231, 0.000, 0.000, 25.000, 0.029, 4.982', csv, re.MULTILINE))
        self.assertTrue(re.search('^107.000, 0, Ego, 601.535, 200.000, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 1.138', csv, re.MULTILINE))
        self.assertTrue(re.search('^111.000, 0, Ego, 10.000, -1.535, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 1.138', csv, re.MULTILINE))
        self.assertTrue(re.search('^145.300, 0, Ego, 598.465, 197.738, 0.000, 1.571, 0.000, 0.000, 25.000, 0.000, 5.133', csv, re.MULTILINE))
        self.assertTrue(re.search('^145.400, 0, Ego, 10.000, -1.535, 0.000, 0.000, 0.000, 0.000, 25.000, -1.080, 5.993', csv, re.MULTILINE))
        self.assertTrue(re.search('^174.700, 0, Ego, 598.465, 187.740, 0.000, 1.571, 0.000, 0.000, 25.000, 0.000, 0.266', csv, re.MULTILINE))
        self.assertTrue(re.search('^183.300, 0, Ego, 212.500, -1.535, 0.000, 0.000, 0.000, 0.000, 25.000, 0.000, 5.083', csv, re.MULTILINE))

    def test_lat_dist_road_coordinates(self):
        log,  _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/lat_dist_road_test.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*lat_dist_road_test.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.0.900.* RigidLeftLateralDistanceAction runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.1.300.* RigidRightLateralDistanceAction runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.1.900.* RigidLeftOppositeLateralDistanceAction runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.2.100.* RigidRightOppositeLateralDistanceAction runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.4.500.* MaxSpeedContinuousLateralDistanceAction runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.7.900.* Teleport4Event runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.12.900.* Teleport5Action runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.18.000.* MaxSpeedAndAccContinuousLateralDistanceAction runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('0.900, 0, Ego, 100.000, -1.500, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('0.900, 1, Target, 54.500, -0.500, 0.000, 0.000, 0.000, 0.000, 5.000, -1.420, 0.291', csv, re.MULTILINE))
        self.assertTrue(re.search('1.300, 0, Ego, 100.000, -1.500, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('1.300, 1, Target, 56.500, -2.500, 0.000, 0.000, 0.000, 0.000, 5.000, 1.445, 6.005', csv, re.MULTILINE))
        self.assertTrue(re.search('1.900, 0, Ego, 300.000, -1.500, 0.000, 3.140, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('1.900, 1, Target, 59.500, -0.500, 0.000, 0.000, 0.000, 0.000, 5.000, -1.445, 2.010', csv, re.MULTILINE))
        self.assertTrue(re.search('3.000, 0, Ego, 300.000, -1.500, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('3.000, 1, Target, 63.400, -2.900, 0.000, 0.927, 0.000, 0.000, 5.000, 1.481, 5.158', csv, re.MULTILINE))
        self.assertTrue(re.search('4.500, 0, Ego, 300.000, -1.500, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('4.500, 1, Target, 68.700, 1.500, 0.000, 0.000, 0.000, 0.000, 5.000, 0.000, 1.454', csv, re.MULTILINE))
        self.assertTrue(re.search('7.900, 0, Ego, 300.000, -1.500, 0.000, 3.140, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('7.900, 1, Target, 84.968, -3.093, 0.000, 6.100, 0.000, 0.000, 5.000, 0.064, 6.043', csv, re.MULTILINE))
        self.assertTrue(re.search('12.900, 0, Ego, 500.000, 1.500, 0.000, 3.142, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('12.900, 1, Target, 109.460, 1.037, 0.000, 0.063, 0.000, 0.000, 5.000, -0.025, 2.073', csv, re.MULTILINE))
        self.assertTrue(re.search('18.000, 0, Ego, 500.000, 1.500, 0.000, 3.142, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('18.000, 1, Target, 134.687, 4.301, 0.000, 0.028, 0.000, 0.000, 5.000, -0.011, 5.815', csv, re.MULTILINE))
        self.assertTrue(re.search('23.900, 0, Ego, 500.000, 1.500, 0.000, 3.142, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('23.900, 1, Target, 162.954, -1.469, 0.000, 6.277, 0.000, 0.000, 5.000, 0.004, 2.137', csv, re.MULTILINE))

    def test_dual_controllers(self):
        # this test case verify that two controllers can operate in parallel, on separate domains
        # external_ctrl handles lateral motion via the application code in dual_controllers.cpp
        # acc_ctrl handles the longitudinal speed via esmini embedded ACC controller

        log, _, _, _ = run_scenario(esmini_arguments=COMMON_ESMINI_ARGS + " --headless", application='code-examples-bin/dual_controllers')

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*acc_with_external_controller.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('.3.010.* Speed1Condition: true, delay: 0.00, 3.0100 > 3.0000, edge: none', log)  is not None)
        self.assertTrue(re.search('.10.010.* Speed2Condition: true, delay: 0.00, 10.0100 > 10.0000, edge: none', log)  is not None)
        self.assertTrue(re.search('.35.010.* storyBoard runningState -> stopTransition -> completeState', log)  is not None)

        # Check vehicle key positions
        csv = generate_csv()

        self.assertTrue(re.search('^2.000, 0, Ego, 52.719, -0.593, 0.000, 0.082, 0.000, 0.000, 14.682, 0.002, 5.614', csv, re.MULTILINE))
        self.assertTrue(re.search('^2.000, 1, LeadVehicle, 80.000, -1.535, 0.000, 0.000, 0.000, 0.000, 15.000, 0.000, 4.033', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.000, 0, Ego, 84.853, -0.851, 0.000, 6.118, 0.000, 0.000, 15.472, -0.007, 3.677', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.000, 1, LeadVehicle, 107.525, -1.535, 0.000, 0.000, 0.000, 0.000, 10.050, 0.000, 0.994', csv, re.MULTILINE))
        self.assertTrue(re.search('^10.000, 0, Ego, 131.934, -1.764, 0.000, 6.276, 0.000, 0.000, 7.002, 0.000, 0.064', csv, re.MULTILINE))
        self.assertTrue(re.search('^10.000, 1, LeadVehicle, 150.440, -1.535, 0.000, 0.000, 0.000, 0.000, 7.000, 0.000, 4.228', csv, re.MULTILINE))
        self.assertTrue(re.search('^35.010, 0, Ego, 371.772, -3.415, 0.000, 6.276, 0.000, 0.000, 5.021, 0.000, 0.466', csv, re.MULTILINE))
        self.assertTrue(re.search('^35.010, 1, LeadVehicle, 387.300, -1.535, 0.000, 0.000, 0.000, 0.000, 5.000, 0.000, 2.387', csv, re.MULTILINE))

    def test_osi_traffic_command(self):
        if check_config_bool_true("RUN_OSI_TESTS"):
            # this test case verify that OpenSCENARIO XML actions are registered as OSI traffic commands
            log, _, _, stdout = run_scenario(esmini_arguments=COMMON_ESMINI_ARGS + " --headless", application='code-examples-bin/osi-traffic_command')

            # Check some initialization steps
            self.assertTrue(re.search('Loading .*lane_change_simple.xosc', stdout)  is not None)

            # Check some scenario events
            self.assertTrue(re.search('.0.000.* OSI tracefile ground_truth.osi opened', stdout, re.MULTILINE)  is not None)
            self.assertTrue(re.search('.4.500.* Lane change condition: true, delay: 0.00, distance 0.84 < tolerance \\(1.00\\), edge: rising', stdout, re.MULTILINE)  is not None)
            self.assertTrue(re.search('.4.500.* Lane change action initState -> startTransition -> runningState', stdout, re.MULTILINE)  is not None)
            self.assertTrue(re.search('^Lane change action \\(id 2\\) started: objId 0 deltaLane 1 shapeType 3 duration 4.00 distance 0.00', stdout, re.MULTILINE)  is not None)
            self.assertTrue(re.search('.175.200.* End Of Road condition: true', stdout, re.MULTILINE)  is not None)
            self.assertTrue(re.search('.175.200.* Act 2 End Of Road teleport action initState -> startTransition -> runningState', stdout, re.MULTILINE)  is not None)
            self.assertTrue(re.search('^Teleport action \\(id 7\\) started: objId 0 x 10.00 y -1.53 z 0.00 h 0.00 p 0.00 r 0.00', stdout, re.MULTILINE)  is not None)

            # Check vehicle key positions
            csv = generate_csv()

            self.assertTrue(re.search('^35.500, 0, Ego, 598.465, 200.000, 0.000, 1.571, 0.000, 0.000, 0.000, 0.000, 1.416', csv, re.MULTILINE))
            self.assertTrue(re.search('^35.600, 0, Ego, 10.000, -1.535, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 1.416', csv, re.MULTILINE))
        else:
            print("Skipping due to lacking OSI support ", end='', file=sys.stderr)

    def controller_conflict_common(self, osc_version):
        s = 'EnvironmentSimulator/Unittest/xosc/controller_conflict_' + osc_version + '.xosc'
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, s), COMMON_ESMINI_ARGS + "--fixed_timestep 0.05")

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*{}'.format(os.path.basename(s)), log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('.0.000.* Controller .* active on domains: Lateral & Longitudinal \\(mask=0x3\\)', log)  is not None)
        self.assertTrue(re.search('.3.100.* AssignALKSControllerAction initState -> startTransition -> runningState', log)  is not None)
        if (osc_version == '1_1'):
            self.assertTrue(re.search('.3.100.* Deactivating ctrl .* conflicting on domain Longitudinal \\(< osc v1.3\\)', log) is not None)
        else:
            self.assertTrue(re.search('.3.100.* Controller InteractiveController active on domains: None \\(mask=0x0\\)', log)  is not None)
            self.assertTrue(re.search('.3.100.* DeactivateInteractiveController initState -> startTransition -> runningState', log)  is not None)
        self.assertTrue(re.search('.3.100.* Controller  active on domains: Longitudinal \\(mask=0x1\\)', log)  is not None)

        # Check vehicle key positions
        csv = generate_csv()

        self.assertTrue(re.search('^3.050, 0, Ego, 89.338, -1.535, -2.056, 6.283, 0.038, 6.279, 15.696, 0.000, 2.735', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.050, 1, Target, 105.262, 2.406, -2.665, 0.211, 0.036, 0.000, 8.333, 0.021, 3.504', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.100, 0, Ego, 90.122, -1.535, -2.086, 0.111, 0.039, 0.000, 15.680, 0.000, 4.975', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.100, 1, Target, 105.669, 2.494, -2.679, 0.214, 0.036, 0.000, 8.333, 0.021, 4.694', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.950, 0, Ego, 111.763, 3.835, -2.895, 0.332, 0.034, 0.003, 8.280, -0.010, 4.937', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.950, 1, Target, 120.530, 6.568, -3.180, 0.321, 0.029, 0.000, 8.333, 0.021, 4.760', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.450, 0, Ego, 120.453, 6.543, -3.178, 0.320, 0.029, 0.000, 5.416, 0.021, 5.405', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.450, 1, Target, 132.206, 11.020, -3.484, 0.408, 0.020, 0.000, 8.333, 0.021, 2.775', csv, re.MULTILINE))

    def test_controller_conflict_1_1(self):
        # this test case verify behavior of pre OpenSCENARIO v1.3 behavior, activating controller deactivates any previous one regardless of domains
        # since only one controller can be active at a time
        self.controller_conflict_common('1_1')

    def test_controller_conflict_1_3(self):
        # this test case verify behavior OpenSCENARIO v1.3 onward behavior, activating controller deactivates any previous one on conflicting
        # domain only, since multiple controllers can be active at a time - but only one per domain. Deactivating on non conflicting domains
        # needs to be done explicitly.
        self.controller_conflict_common('1_3')

    def test_cut_in_sumo(self):
        if check_config_bool_true("USE_SUMO"):
            log, duration, cpu_time, _ = run_scenario(os.path.join(ESMINI_PATH, 'resources/xosc/cut-in_sumo.xosc'), COMMON_ESMINI_ARGS + "--seed 1 --fixed_timestep 0.5 --log_level debug")

            # Check some initialization steps
            self.assertTrue(re.search('Loading .*cut-in_sumo.xosc', log)  is not None)

            # Check some scenario events
            self.assertTrue(re.search('^.0.000.* SUMO controller: Add vehicle car1 to scenario', log, re.MULTILINE)  is not None)
            self.assertTrue(re.search('^.0.000.* SUMO controller: Add vehicle Ego to SUMO', log, re.MULTILINE)  is not None)
            self.assertTrue(re.search('^.0.000.* SUMO controller: Add vehicle Target1 to SUMO', log, re.MULTILINE)  is not None)
            self.assertTrue(re.search('^.2.500.* SUMO controller: Add vehicle car2 to scenario', log, re.MULTILINE)  is not None)
            self.assertTrue(re.search('^.5.000.* SUMO controller: Add vehicle car3 to scenario', log, re.MULTILINE)  is not None)
            self.assertTrue(re.search('^.7.500.* SUMO controller: Add vehicle car4 to scenario', log, re.MULTILINE)  is not None)
            self.assertTrue(re.search('^.21.000.* first_lane_change standbyState -> startTransition -> runningState', log, re.MULTILINE)  is not None)
            self.assertTrue(re.search('^.40.500.* storyBoard runningState -> stopTransition -> completeState', log, re.MULTILINE)  is not None)

            # Check vehicle key positions
            csv = generate_csv()
            if platform == "win32":
                self.assertTrue(re.search('^22.000, 0, Ego, 8.546, 131.996, -0.209, 1.565, 0.002, 0.000, 17.450, -0.000, 3.649', csv, re.MULTILINE))
                self.assertTrue(re.search('^22.000, 1, Target1, 5.557, 142.501, -0.233, 1.543, 0.002, 6.283, 25.000, -0.005, 2.229', csv, re.MULTILINE))
                self.assertTrue(re.search('^22.000, 2, car1, 13.625, 280.460, -0.490, 1.557, 0.002, 0.000, 14.714, -0.000, 2.952', csv, re.MULTILINE))
                self.assertTrue(re.search('^22.000, 3, bus1, -4.184, 65.851, -0.069, 4.708, 6.281, 0.000, 13.824, 0.000, 3.730', csv, re.MULTILINE))
                self.assertTrue(re.search('^22.000, 4, truck1, -3.681, 162.674, -0.275, 4.706, 6.281, 0.000, 14.036, 0.000, 3.750', csv, re.MULTILINE))
                self.assertTrue(re.search('^22.000, 5, truck1\\+, -3.637, 168.674, -0.288, 4.705, 6.281, 0.000, 14.036, 0.000, 3.750', csv, re.MULTILINE))
                self.assertTrue(re.search('^22.000, 6, truck1\\+\\+, -3.592, 174.674, -0.300, 4.705, 6.281, 0.000, 14.036, 0.000, 3.750', csv, re.MULTILINE))
                self.assertTrue(re.search('^22.000, 7, truck1\\+\\+\\+, -3.539, 181.373, -0.313, 4.704, 6.281, 0.000, 14.036, 0.000, 3.750', csv, re.MULTILINE))
                self.assertTrue(re.search('^22.000, 8, car2, 12.912, 219.385, -0.384, 1.562, 0.001, 0.000, 13.020, 0.000, 3.631', csv, re.MULTILINE))
                self.assertTrue(re.search('^22.000, 9, car3, 12.718, 198.548, -0.346, 1.562, 0.002, 0.000, 13.130, -0.000, 5.773', csv, re.MULTILINE))
                self.assertTrue(re.search('^22.000, 10, car4, 12.522, 174.238, -0.300, 1.563, 0.001, 0.000, 14.167, 0.000, 1.180', csv, re.MULTILINE))

                self.assertTrue(re.search('^27.000, 0, Ego, 9.323, 230.717, -0.402, 1.560, 0.002, 0.000, 20.000, -0.000, 2.977', csv, re.MULTILINE))
                self.assertTrue(re.search('^27.000, 1, Target1, 9.747, 267.397, -0.467, 1.558, 0.002, 0.000, 25.000, -0.000, 1.230', csv, re.MULTILINE))
                self.assertTrue(re.search('^27.000, 2, car1, 14.879, 353.871, -0.632, 1.549, 0.003, 0.000, 14.676, -0.001, 5.422', csv, re.MULTILINE))
                self.assertTrue(re.search('^27.000, 3, bus1, -4.407, 3.571, 0.000, 4.709, 0.000, 0.000, 5.657, 0.000, 0.176', csv, re.MULTILINE))
                self.assertTrue(re.search('^27.000, 4, truck1, -4.070, 92.404, -0.122, 4.708, 6.281, 0.000, 14.044, 0.000, 3.654', csv, re.MULTILINE))
                self.assertTrue(re.search('^27.000, 5, truck1\\+, -4.042, 98.404, -0.133, 4.708, 6.281, 6.283, 14.044, 0.000, 3.654', csv, re.MULTILINE))
                self.assertTrue(re.search('^27.000, 6, truck1\\+\\+, -4.014, 104.404, -0.146, 4.708, 6.281, 6.283, 14.044, 0.000, 3.654', csv, re.MULTILINE))
                self.assertTrue(re.search('^27.000, 7, truck1\\+\\+\\+, -3.980, 111.103, -0.161, 4.707, 6.281, 0.000, 14.044, 0.000, 3.654', csv, re.MULTILINE))
                self.assertTrue(re.search('^27.000, 8, car2, 13.679, 284.356, -0.497, 1.557, 0.003, 0.000, 12.961, 0.000, 0.897', csv, re.MULTILINE))
                self.assertTrue(re.search('^27.000, 9, car3, 12.186, 264.011, -0.459, 1.559, 0.002, 0.000, 13.049, -0.000, 4.132', csv, re.MULTILINE))
                self.assertTrue(re.search('^27.000, 10, car4, 13.147, 242.260, -0.422, 1.560, 0.002, 0.000, 13.214, -0.001, 0.113', csv, re.MULTILINE))

                self.assertTrue(re.search('^33.000, 0, Ego, 11.107, 350.701, -0.627, 1.550, 0.002, 0.000, 20.000, -0.000, 0.259', csv, re.MULTILINE))
                self.assertTrue(re.search('^33.000, 1, Target1, 12.843, 417.357, -0.748, 1.539, 0.002, 0.000, 25.000, -0.001, 2.545', csv, re.MULTILINE))
                self.assertTrue(re.search('^33.000, 2, car1, 17.400, 441.921, -0.785, 1.533, 0.001, 0.000, 14.671, -0.000, 5.901', csv, re.MULTILINE))
                self.assertTrue(re.search('^33.000, 3, bus1, 4.524, 30.613, -0.016, 1.567, 0.001, 0.000, 13.511, -0.000, 1.975', csv, re.MULTILINE))
                self.assertTrue(re.search('^33.000, 4, truck1, -4.384, 10.500, -0.002, 4.709, 6.283, 0.000, 9.282, -0.000, 2.188', csv, re.MULTILINE))
                self.assertTrue(re.search('^33.000, 5, truck1\\+, -4.363, 16.500, -0.005, 4.709, 6.283, 6.283, 9.282, 0.000, 2.188', csv, re.MULTILINE))
                self.assertTrue(re.search('^33.000, 6, truck1\\+\\+, -4.343, 22.500, -0.009, 4.709, 6.282, 0.000, 9.282, 0.000, 2.188', csv, re.MULTILINE))
                self.assertTrue(re.search('^33.000, 7, truck1\\+\\+\\+, -4.319, 29.200, -0.015, 4.709, 6.282, 0.000, 9.282, 0.000, 2.188', csv, re.MULTILINE))
                self.assertTrue(re.search('^33.000, 8, car2, 15.066, 362.298, -0.652, 1.548, 0.002, 0.000, 12.981, 0.000, 3.845', csv, re.MULTILINE))
                self.assertTrue(re.search('^33.000, 9, car3, 13.411, 342.068, -0.612, 1.551, 0.002, 0.000, 12.984, -0.000, 0.912', csv, re.MULTILINE))
                self.assertTrue(re.search('^33.000, 10, car4, 15.074, 321.434, -0.570, 1.545, 0.003, 0.000, 14.479, 0.012, 1.305', csv, re.MULTILINE))

                self.assertTrue(re.search('^40.500, 0, Ego, 16.375, 500.596, -0.841, 1.517, 0.000, 0.000, 20.000, -0.001, 1.574', csv, re.MULTILINE))
                self.assertTrue(re.search('^40.500, 1, Target1, 23.806, 604.508, -0.826, 1.483, 6.283, 0.000, 25.000, -0.001, 4.189', csv, re.MULTILINE))
                self.assertTrue(re.search('^40.500, 2, car1, 23.318, 551.877, -0.840, 1.498, 0.000, 0.000, 14.655, -0.001, 0.066', csv, re.MULTILINE))
                self.assertTrue(re.search('^40.500, 3, bus1, 8.556, 134.490, -0.211, 1.563, 0.002, 0.000, 13.837, 0.001, 3.339', csv, re.MULTILINE))
                self.assertTrue(re.search('^40.500, 4, truck1, 4.563, 40.872, -0.028, 1.567, 0.002, 0.000, 14.088, 0.000, 0.836', csv, re.MULTILINE))
                self.assertTrue(re.search('^40.500, 5, truck1\\+, 4.256, 34.879, -0.021, 1.526, 0.001, 6.283, 14.088, 0.017, 0.836', csv, re.MULTILINE))
                self.assertTrue(re.search('^40.500, 6, truck1\\+\\+, 3.821, 28.897, -0.014, 1.466, 0.001, 6.283, 14.088, 0.045, 0.836', csv, re.MULTILINE))
                self.assertTrue(re.search('^40.500, 7, truck1\\+\\+\\+, 0.915, 22.874, -0.009, 1.111, 0.001, 6.283, 14.088, 0.159, 0.836', csv, re.MULTILINE))
                self.assertTrue(re.search('^40.500, 8, car2, 18.114, 459.688, -0.808, 1.528, 0.001, 0.000, 13.017, -0.001, 5.980', csv, re.MULTILINE))
                self.assertTrue(re.search('^40.500, 9, car3, 13.796, 444.374, -0.788, 1.533, 0.001, 0.000, 13.996, -0.001, 4.321', csv, re.MULTILINE))
                self.assertTrue(re.search('^40.500, 10, car4, 17.319, 433.717, -0.773, 1.573, 0.002, 0.000, 14.677, -0.003, 1.778', csv, re.MULTILINE))

            elif platform == "linux" or platform == "linux2":
                # vehicle models are randomized differently on linux
                self.assertTrue(re.search('^22.000, 0, Ego, 8.546, 131.996, -0.209, 1.565, 0.002, 0.000, 17.450, -0.000, 3.649', csv, re.MULTILINE))
                self.assertTrue(re.search('^22.000, 1, Target1, 5.557, 142.501, -0.233, 1.543, 0.002, 6.283, 25.000, -0.005, 2.229', csv, re.MULTILINE))
                self.assertTrue(re.search('^22.000, 2, car1, 13.630, 280.830, -0.491, 1.557, 0.002, 0.000, 14.714, -0.000, 2.952', csv, re.MULTILINE))
                self.assertTrue(re.search('^22.000, 3, bus1, -4.184, 65.851, -0.069, 4.708, 6.281, 0.000, 13.824, 0.000, 3.730', csv, re.MULTILINE))
                self.assertTrue(re.search('^22.000, 4, truck1, -3.681, 162.674, -0.275, 4.706, 6.281, 0.000, 14.036, 0.000, 3.750', csv, re.MULTILINE))
                self.assertTrue(re.search('^22.000, 5, truck1\\+, -3.637, 168.674, -0.288, 4.705, 6.281, 0.000, 14.036, 0.000, 3.750', csv, re.MULTILINE))
                self.assertTrue(re.search('^22.000, 6, truck1\\+\\+, -3.538, 181.373, -0.313, 4.704, 6.281, 0.000, 14.036, 0.000, 3.750', csv, re.MULTILINE))
                self.assertTrue(re.search('^22.000, 7, car2, 12.912, 219.385, -0.384, 1.562, 0.001, 0.000, 13.020, 0.000, 3.631', csv, re.MULTILINE))
                self.assertTrue(re.search('^22.000, 8, car3, 12.715, 198.178, -0.345, 1.562, 0.002, 0.000, 13.130, -0.000, 5.773', csv, re.MULTILINE))
                self.assertTrue(re.search('^22.000, 9, car4, 12.522, 174.238, -0.300, 1.563, 0.001, 0.000, 14.167, 0.000, 1.180', csv, re.MULTILINE))

                self.assertTrue(re.search('^27.000, 0, Ego, 9.323, 230.717, -0.402, 1.560, 0.002, 0.000, 20.000, -0.000, 2.977', csv, re.MULTILINE))
                self.assertTrue(re.search('^27.000, 1, Target1, 9.747, 267.397, -0.467, 1.558, 0.002, 0.000, 25.000, -0.000, 1.230', csv, re.MULTILINE))
                self.assertTrue(re.search('^27.000, 2, car1, 14.887, 354.241, -0.633, 1.549, 0.003, 0.000, 14.676, -0.001, 5.422', csv, re.MULTILINE))
                self.assertTrue(re.search('^27.000, 3, bus1, -4.407, 3.571, 0.000, 4.709, 0.000, 0.000, 5.657, 0.000, 0.176', csv, re.MULTILINE))
                self.assertTrue(re.search('^27.000, 4, truck1, -4.070, 92.404, -0.122, 4.708, 6.281, 0.000, 14.044, 0.000, 3.654', csv, re.MULTILINE))
                self.assertTrue(re.search('^27.000, 5, truck1\\+, -4.042, 98.404, -0.133, 4.708, 6.281, 6.283, 14.044, 0.000, 3.654', csv, re.MULTILINE))
                self.assertTrue(re.search('^27.000, 6, truck1\\+\\+, -3.980, 111.103, -0.161, 4.707, 6.281, 0.000, 14.044, 0.000, 3.654', csv, re.MULTILINE))
                self.assertTrue(re.search('^27.000, 7, car2, 13.679, 284.356, -0.497, 1.557, 0.003, 0.000, 12.961, 0.000, 0.897', csv, re.MULTILINE))
                self.assertTrue(re.search('^27.000, 8, car3, 12.181, 263.641, -0.458, 1.559, 0.002, 0.000, 13.049, -0.000, 4.132', csv, re.MULTILINE))
                self.assertTrue(re.search('^27.000, 9, car4, 13.147, 242.260, -0.422, 1.560, 0.002, 0.000, 13.214, -0.001, 0.113', csv, re.MULTILINE))

                self.assertTrue(re.search('^33.000, 0, Ego, 11.107, 350.701, -0.627, 1.550, 0.002, 0.000, 20.000, -0.000, 0.259', csv, re.MULTILINE))
                self.assertTrue(re.search('^33.000, 1, Target1, 12.843, 417.357, -0.748, 1.539, 0.002, 0.000, 25.000, -0.001, 2.545', csv, re.MULTILINE))
                self.assertTrue(re.search('^33.000, 2, car1, 17.414, 442.291, -0.785, 1.533, 0.001, 0.000, 14.671, -0.000, 5.901', csv, re.MULTILINE))
                self.assertTrue(re.search('^33.000, 3, bus1, 4.524, 30.613, -0.016, 1.567, 0.001, 0.000, 13.511, -0.000, 1.975', csv, re.MULTILINE))
                self.assertTrue(re.search('^33.000, 4, truck1, -4.384, 10.500, -0.002, 4.709, 6.283, 0.000, 9.282, -0.000, 2.188', csv, re.MULTILINE))
                self.assertTrue(re.search('^33.000, 5, truck1\\+, -4.363, 16.500, -0.005, 4.709, 6.283, 6.283, 9.282, 0.000, 2.188', csv, re.MULTILINE))
                self.assertTrue(re.search('^33.000, 6, truck1\\+\\+, -4.319, 29.200, -0.015, 4.709, 6.282, 0.000, 9.282, 0.000, 2.188', csv, re.MULTILINE))
                self.assertTrue(re.search('^33.000, 7, car2, 15.066, 362.298, -0.652, 1.548, 0.002, 0.000, 12.981, 0.000, 3.845', csv, re.MULTILINE))
                self.assertTrue(re.search('^33.000, 8, car3, 13.403, 341.698, -0.611, 1.551, 0.002, 0.000, 12.984, -0.000, 0.912', csv, re.MULTILINE))
                self.assertTrue(re.search('^33.000, 9, car4, 15.074, 321.434, -0.570, 1.545, 0.003, 0.000, 14.479, 0.012, 1.305', csv, re.MULTILINE))

                self.assertTrue(re.search('^40.500, 0, Ego, 16.375, 500.596, -0.841, 1.517, 0.000, 0.000, 20.000, -0.001, 1.574', csv, re.MULTILINE))
                self.assertTrue(re.search('^40.500, 1, Target1, 23.806, 604.508, -0.826, 1.483, 6.283, 0.000, 25.000, -0.001, 4.189', csv, re.MULTILINE))
                self.assertTrue(re.search('^40.500, 2, car1, 23.345, 552.246, -0.840, 1.498, 0.000, 0.000, 14.655, -0.001, 0.066', csv, re.MULTILINE))
                self.assertTrue(re.search('^40.500, 3, bus1, 8.556, 134.490, -0.211, 1.563, 0.002, 0.000, 13.837, 0.001, 3.339', csv, re.MULTILINE))
                self.assertTrue(re.search('^40.500, 4, truck1, 4.563, 40.872, -0.028, 1.567, 0.002, 0.000, 14.088, 0.000, 0.836', csv, re.MULTILINE))
                self.assertTrue(re.search('^40.500, 5, truck1\\+, 4.256, 34.879, -0.021, 1.526, 0.001, 6.283, 14.088, 0.017, 0.836', csv, re.MULTILINE))
                self.assertTrue(re.search('^40.500, 6, truck1\\+\\+, -0.820, 23.564, -0.010, 1.025, 0.001, 6.283, 14.088, 0.147, 0.836', csv, re.MULTILINE))
                self.assertTrue(re.search('^40.500, 7, car2, 18.114, 459.688, -0.808, 1.528, 0.001, 0.000, 13.017, -0.001, 5.980', csv, re.MULTILINE))
                self.assertTrue(re.search('^40.500, 8, car3, 13.782, 444.005, -0.787, 1.533, 0.001, 0.000, 13.996, -0.001, 4.321', csv, re.MULTILINE))
                self.assertTrue(re.search('^40.500, 9, car4, 17.319, 433.717, -0.773, 1.573, 0.002, 0.000, 14.677, -0.003, 1.778', csv, re.MULTILINE))
        else:
            print("Skipping due to lacking SUMO support ", end='', file=sys.stderr)

    def test_sumo_test(self):
        if check_config_bool_true("USE_SUMO"):
            if self.build_type("Release"):
                log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'resources/xosc/sumo-test.xosc'), COMMON_ESMINI_ARGS + "--seed 2 --fixed_timestep 20.0")

                # Check some initialization steps
                self.assertTrue(re.search('Loading .*sumo-test.xosc', log)  is not None)

                # Check some scenario events
                self.assertTrue(re.search('^.20.000.* SUMO controller: Add vehicle 99 to scenario', log, re.MULTILINE)  is not None)
                self.assertTrue(re.search('^.20.000.* SUMO controller: Remove vehicle Ego from scenario', log, re.MULTILINE)  is not None)
                self.assertTrue(re.search('^.20.000.* SUMO controller: Remove vehicle 17 from scenario', log, re.MULTILINE)  is not None)
                self.assertTrue(re.search('^.620.000.* storyBoard runningState -> stopTransition -> completeState', log, re.MULTILINE)  is not None)

                # Check vehicle key positions
                csv = generate_csv()

                if platform == "win32":
                    self.assertTrue(re.search('^40.000, 1, 0, 229.274, -3.944, 0.000, 5.994, 0.000, 0.000, 0.000, -1.571, 5.414', csv, re.MULTILINE))
                    self.assertTrue(re.search('^40.000, 10, 11, 56.901, -1.290, 0.000, 6.140, 0.000, 0.000, 7.662, 0.028, 2.042', csv, re.MULTILINE))
                    self.assertTrue(re.search('^40.000, 11, 12, 500.705, 233.678, 0.000, 2.646, 0.000, 0.000, 14.540, 0.011, 2.870', csv, re.MULTILINE))
                    self.assertTrue(re.search('^40.000, 48, 49, 531.547, -8.777, 0.000, 1.723, 0.000, 0.000, 0.000, 0.020, 1.945', csv, re.MULTILINE))
                    self.assertTrue(re.search('^40.000, 57, 78, 49.040, 6.309, 0.000, 5.104, 0.000, 0.000, 6.283, 0.009, 2.152', csv, re.MULTILINE))
                    self.assertTrue(re.search('^40.000, 96, 83, 293.298, -233.990, 0.000, 1.892, 0.000, 0.000, 7.907, -0.046, 0.120', csv, re.MULTILINE))
                    self.assertTrue(re.search('^40.000, 100, 99, 527.765, 9.433, 0.000, 4.476, 0.000, 0.000, 8.965, -0.022, 2.911', csv, re.MULTILINE))

                elif platform == "linux" or platform == "linux2":
                    # vehicle models are randomized differently on linux
                    self.assertTrue(re.search('^40.000, 1, 0, 229.628, -4.050, 0.000, 5.994, 0.000, 0.000, 0.000, -1.571, 5.414', csv, re.MULTILINE))
                    self.assertTrue(re.search('^40.000, 10, 11, 56.950, -1.297, 0.000, 6.140, 0.000, 0.000, 7.662, 0.028, 2.042', csv, re.MULTILINE))
                    self.assertTrue(re.search('^40.000, 11, 12, 500.705, 233.678, 0.000, 2.646, 0.000, 0.000, 14.540, 0.011, 2.870', csv, re.MULTILINE))
                    self.assertTrue(re.search('^40.000, 48, 49, 531.603, -9.142, 0.000, 1.723, 0.000, 0.000, 0.000, 0.020, 1.945', csv, re.MULTILINE))
                    self.assertTrue(re.search('^40.000, 57, 78, 49.040, 6.309, 0.000, 5.104, 0.000, 0.000, 6.283, 0.009, 2.152', csv, re.MULTILINE))
                    self.assertTrue(re.search('^40.000, 96, 83, 293.181, -233.639, 0.000, 1.892, 0.000, 0.000, 7.907, -0.046, 0.120', csv, re.MULTILINE))
                    self.assertTrue(re.search('^40.000, 100, 99, 528.016, 10.473, 0.000, 4.476, 0.000, 0.000, 8.965, -0.022, 2.911', csv, re.MULTILINE))
            else:
                print("Skipping large test for non-Release build ", end='', file=sys.stderr)
        else:
            print("Skipping due to lacking SUMO support ", end='', file=sys.stderr)

    def test_lateral_distance_entity(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/lat_dist_entity.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*lat_dist_entity.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.0.000.* FollowPolyLineTrajectoryAction initState -> startTransition -> runningState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.28.100.* Stopping Init Target LateralAction on conflicting Lateral domain\\(s\\)', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.32.000.* FollowNurbsTrajectoryAction initState -> startTransition -> runningState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.65.100.* storyBoard runningState -> stopTransition -> completeState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.*Closing', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^2.000, 0, Ego, 105.000, 100.000, 0.000, 0.000, 0.000, 0.000, 2.500, 0.000, 1.719', csv, re.MULTILINE))
        self.assertTrue(re.search('^2.000, 1, Target, 100.368, 105.946, 0.000, 5.845, 0.000, 0.000, 5.000, 0.458, 3.439', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.000, 0, Ego, 110.000, 100.000, 0.000, 0.000, 0.000, 0.000, 2.500, 0.000, 3.439', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.000, 1, Target, 110.270, 105.016, 0.000, 6.278, 0.000, 0.000, 5.000, 0.008, 0.594', csv, re.MULTILINE))
        self.assertTrue(re.search('^10.000, 0, Ego, 116.464, 103.536, 0.000, 2.356, 0.000, 0.000, 2.500, 0.000, 2.314', csv, re.MULTILINE))
        self.assertTrue(re.search('^10.000, 1, Target, 128.434, 114.618, 0.000, 2.699, 0.000, 0.000, 5.000, 0.537, 4.627', csv, re.MULTILINE))
        self.assertTrue(re.search('^17.000, 0, Ego, 104.090, 115.910, 0.000, 2.356, 0.000, 0.000, 2.500, 0.000, 2.048', csv, re.MULTILINE))
        self.assertTrue(re.search('^17.000, 1, Target, 100.421, 112.521, 0.000, 2.359, 0.000, 0.000, 5.000, -0.003, 4.096', csv, re.MULTILINE))
        self.assertTrue(re.search('^28.000, 0, Ego, 106.867, 99.399, 0.000, 5.034, 0.000, 0.000, 2.500, 0.000, 5.221', csv, re.MULTILINE))
        self.assertTrue(re.search('^28.000, 1, Target, 111.515, 101.226, 0.000, 5.038, 0.000, 0.000, 5.000, -0.005, 4.159', csv, re.MULTILINE))
        self.assertTrue(re.search('^28.500, 0, Ego, 107.262, 98.213, 0.000, 5.034, 0.000, 0.000, 2.500, 0.000, 2.509', csv, re.MULTILINE))
        self.assertTrue(re.search('^28.500, 1, Target, 113.107, 99.429, 0.000, 5.837, 0.000, 0.000, 5.000, 0.873, 5.019', csv, re.MULTILINE))
        self.assertTrue(re.search('^30.000, 0, Ego, 108.448, 94.655, 0.000, 5.034, 0.000, 0.000, 2.500, 0.000, 0.657', csv, re.MULTILINE))
        self.assertTrue(re.search('^30.000, 1, Target, 116.410, 92.882, 0.000, 5.036, 0.000, 0.000, 5.000, -0.005, 1.315', csv, re.MULTILINE))
        self.assertTrue(re.search('^36.000, 0, Ego, 113.981, 80.739, 0.000, 5.238, 0.000, 0.000, 2.500, 0.100, 5.815', csv, re.MULTILINE))
        self.assertTrue(re.search('^36.000, 1, Target, 125.659, 66.082, 0.000, 3.668, 0.000, 0.000, 5.000, -0.566, 5.348', csv, re.MULTILINE))
        self.assertTrue(re.search('^40.000, 0, Ego, 121.040, 73.977, 0.000, 5.985, 0.000, 0.000, 2.500, 0.381, 2.971', csv, re.MULTILINE))
        self.assertTrue(re.search('^40.000, 1, Target, 130.983, 62.401, 0.000, 0.676, 0.000, 0.000, 5.000, 0.256, 5.942', csv, re.MULTILINE))
        self.assertTrue(re.search('^47.300, 0, Ego, 123.078, 83.060, 0.000, 2.584, 0.000, 0.000, 2.500, 0.061, 4.848', csv, re.MULTILINE))
        self.assertTrue(re.search('^47.300, 1, Target, 125.370, 89.894, 0.000, 2.590, 0.000, 0.000, 5.000, 0.049, 3.413', csv, re.MULTILINE))
        self.assertTrue(re.search('^60.000, 0, Ego, 102.245, 104.341, 0.000, 1.434, 0.000, 0.000, 2.500, -0.249, 1.315', csv, re.MULTILINE))
        self.assertTrue(re.search('^60.000, 1, Target, 109.035, 127.836, 0.000, 6.147, 0.000, 0.000, 5.000, -0.126, 2.630', csv, re.MULTILINE))
        self.assertTrue(re.search('^65.100, 0, Ego, 103.797, 109.070, 0.000, 1.109, 0.000, 0.000, 0.000, -0.026, 3.034', csv, re.MULTILINE))
        self.assertTrue(re.search('^65.100, 1, Target, 126.524, 139.057, 0.000, 1.107, 0.000, 0.000, 5.000, -0.025, 0.089', csv, re.MULTILINE))

    def test_refpoint_x_offset(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'resources/xosc/follow_trajectory_by_front_axle.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*follow_trajectory_by_front_axle.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.12.600.* Init Ego RoutingAction runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.18.000.* Closing', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^0.000, 0, Ego, 10.000, -3.000, 0.000, 6.056, 0.000, 0.000, 2.778, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.100, 0, Ego, 10.238, -2.857, 0.000, 6.117, 0.000, 0.000, 2.778, 0.720, 0.794', csv, re.MULTILINE))
        self.assertTrue(re.search('^2.400, 0, Ego, 15.717, 0.430, 0.000, 0.446, 0.000, 0.000, 2.778, 0.094, 0.198', csv, re.MULTILINE))
        self.assertTrue(re.search('^2.500, 0, Ego, 15.955, 0.573, 0.000, 0.454, 0.000, 0.000, 2.778, 0.086, 0.992', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.200, 0, Ego, 20.004, 2.998, 0.000, 0.520, 0.000, 0.000, 2.778, 0.005, 1.917', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.300, 0, Ego, 20.242, 2.855, 0.000, 0.442, 0.000, 0.000, 2.778, -1.011, 2.711', csv, re.MULTILINE))
        self.assertTrue(re.search('^8.400, 0, Ego, 29.993, -2.994, 0.000, 5.771, 0.000, 0.000, 2.778, -0.023, 3.835', csv, re.MULTILINE))
        self.assertTrue(re.search('^8.500, 0, Ego, 29.776, -2.821, 0.000, 5.787, 0.000, 0.000, 2.778, -0.179, 3.041', csv, re.MULTILINE))
        self.assertTrue(re.search('^10.700, 0, Ego, 25.004, 0.997, 0.000, 0.619, 0.000, 0.000, 2.778, -1.253, -1.853', csv, re.MULTILINE))
        self.assertTrue(re.search('^10.800, 0, Ego, 25.272, 1.027, 0.000, 0.578, 0.000, 0.000, 2.778, -0.471, -1.059', csv, re.MULTILINE))
        self.assertTrue(re.search('^12.600, 0, Ego, 30.247, 1.525, 0.000, 0.197, 0.000, 0.000, 2.778, -0.098, 0.660', csv, re.MULTILINE))
        self.assertTrue(re.search('^12.700, 0, Ego, 30.525, 1.525, 0.000, 0.181, 0.000, 0.000, 2.778, -0.181, 1.454', csv, re.MULTILINE))
        self.assertTrue(re.search('^16.000, 0, Ego, 39.691, 1.525, 0.000, 0.010, 0.000, 0.000, 2.778, -0.010, 2.512', csv, re.MULTILINE))

    def test_refpoint_x_offset_non_flat(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/follow_trajectory_by_front_axle_non_flat.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*follow_trajectory_by_front_axle_non_flat.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.9.600.* Init Ego RoutingAction runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.12.000.* Closing', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^0.700, 0, Ego, 93.387, 130.928, 0.558, 2.163, 6.204, 0.318, 13.889, 0.043, 2.645', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.800, 0, Ego, 92.801, 132.123, 0.597, 2.122, 6.226, 0.313, 13.889, -0.094, 0.330', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.900, 0, Ego, 92.791, 133.512, 0.432, 1.957, 6.281, 0.311, 13.889, -0.375, 4.298', csv, re.MULTILINE))
        self.assertTrue(re.search('^1.700, 0, Ego, 91.069, 143.867, -0.260, 1.962, 0.006, 0.235, 13.889, 0.483, 4.628', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.100, 0, Ego, 56.224, 175.733, 0.001, 2.395, 6.280, 0.000, 13.889, -0.000, 1.319', csv, re.MULTILINE))
        self.assertTrue(re.search('^7.300, 0, Ego, 33.667, 196.091, 4.436, 2.477, 6.047, 0.079, 13.889, 0.220, 0.656', csv, re.MULTILINE))
        self.assertTrue(re.search('^7.400, 0, Ego, 32.284, 195.960, 4.757, 2.716, 6.030, 0.025, 13.889, 0.563, 4.624', csv, re.MULTILINE))
        self.assertTrue(re.search('^7.500, 0, Ego, 30.901, 195.828, 5.087, 2.883, 6.024, 6.269, 13.889, 0.377, 2.309', csv, re.MULTILINE))
        self.assertTrue(re.search('^10.300, 0, Ego, -5.729, 197.768, 15.683, 3.185, 6.036, 0.004, 13.889, 0.007, 0.323', csv, re.MULTILINE))

    def test_velodrome(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, './resources/xosc/velodrome.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*velodrome.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.10.600.* \\[info\\] Init Car2 LongitudinalAction runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.11.200.* \\[info\\] Init Car1 LongitudinalAction runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.11.700.* \\[info\\] Init Car3 LongitudinalAction runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.20.700.* ChangeSpeedCondition: true, delay: 0.00, HWT: 0.66 >= 0.65, edge rising', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.32.800.* ChangeLaneStartCondition: true, delay: 0.00, distance 0.23 < tolerance \\(5.00\\), edge: rising', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.46.500.* Closing', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^0.000, 0, Car1, 50.000, -1.500, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 1, Car2, 50.000, -4.500, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 2, Car3, 50.000, -7.500, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^13.700, 0, Car1, 505.246, -1.498, 0.011, 0.001, 6.279, 6.276, 55.556, 0.001, 0.079', csv, re.MULTILINE))
        self.assertTrue(re.search('^13.700, 1, Car2, 497.139, -4.500, 0.000, 0.000, 0.000, 0.000, 52.778, 0.000, 2.053', csv, re.MULTILINE))
        self.assertTrue(re.search('^13.700, 2, Car3, 511.819, -7.475, 0.263, 0.007, 6.240, 6.248, 58.333, 0.003, 6.243', csv, re.MULTILINE))
        self.assertTrue(re.search('^18.000, 0, Car1, 678.809, 120.678, 1.299, 1.506, 0.000, 5.236, 55.556, 0.024, 4.035', csv, re.MULTILINE))
        self.assertTrue(re.search('^18.000, 1, Car2, 676.490, 96.838, 3.897, 1.317, 0.000, 5.236, 52.778, 0.023, 3.298', csv, re.MULTILINE))
        self.assertTrue(re.search('^18.000, 2, Car3, 682.069, 129.807, 6.495, 1.579, 0.000, 5.236, 58.333, 0.022, 0.343', csv, re.MULTILINE))
        self.assertTrue(re.search('^32.500, 0, Car1, -44.957, 257.882, 0.579, 3.225, 6.263, 5.887, 55.556, 0.010, 5.976', csv, re.MULTILINE))
        self.assertTrue(re.search('^32.500, 1, Car2, -25.925, 261.858, 0.684, 3.174, 6.236, 6.130, 57.222, 0.007, 3.569', csv, re.MULTILINE))
        self.assertTrue(re.search('^32.500, 2, Car3, -83.726, 254.970, 5.928, 3.460, 6.236, 5.370, 58.333, 0.014, 4.267', csv, re.MULTILINE))
        self.assertTrue(re.search('^33.000, 0, Car1, -72.412, 253.944, 1.063, 3.351, 6.270, 5.495, 55.556, 0.015, 3.660', csv, re.MULTILINE))
        self.assertTrue(re.search('^33.000, 1, Car2, -54.433, 259.522, 2.274, 3.284, 6.226, 5.752, 57.222, 0.014, 3.634', csv, re.MULTILINE))
        self.assertTrue(re.search('^33.000, 2, Car3, -110.143, 244.265, 6.369, 3.605, 0.011, 5.236, 58.333, 0.022, 5.919', csv, re.MULTILINE))
        self.assertTrue(re.search('^33.300, 0, Car1, -88.481, 249.734, 1.234, 3.447, 6.276, 5.317, 55.556, 0.018, 1.013', csv, re.MULTILINE))
        self.assertTrue(re.search('^33.300, 1, Car2, -71.260, 256.389, 3.124, 3.370, 6.241, 5.515, 57.222, 0.015, 2.416', csv, re.MULTILINE))
        self.assertTrue(re.search('^33.300, 2, Car3, -124.726, 235.481, 5.822, 3.752, 0.035, 5.236, 58.333, 0.024, 5.653', csv, re.MULTILINE))

    def test_angle_condition(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/angle_condition.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*angle_condition.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.3.700.* AngleCondition1: true, delay: 0.00, angle: 0.10 \\(0.10 <= 0.10 <= 0.30\\)', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.7.900.* AngleCondition2: true, delay: 0.00, angle: 0.12 \\(0.05 <= 0.12 <= 0.15\\)', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.10.600.* AngleCondition3: true, delay: 0.00, angle: 5.78 \\(-0.70 <= 5.78 <= -0.50\\)', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.32.900.* Quit: true, delay: 0.00, angle: 0.10 \\(0.10 <= 0.10 <= 0.20\\)', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.32.900.* Closing', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^0.000, 0, Ego, -0.000, -1.535, 0.000, 0.000, 0.000, 0.000, 2.778, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.600, 0, Ego, 9.984, -1.043, 0.000, 0.098, 0.000, 0.000, 2.778, 0.029, 3.439', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.700, 0, Ego, 0.000, -1.500, 0.000, 0.337, 0.000, 0.000, 2.778, 1.198, 4.232', csv, re.MULTILINE))
        self.assertTrue(re.search('^7.800, 0, Ego, 10.779, 1.844, 0.000, 6.247, 0.000, 0.000, 2.778, -0.379, 5.356', csv, re.MULTILINE))
        self.assertTrue(re.search('^7.900, 0, Ego, 11.051, 1.790, 0.000, 0.165, 6.120, 0.000, 2.778, 1.138, 6.150', csv, re.MULTILINE))
        self.assertTrue(re.search('^10.500, 0, Ego, 18.132, 3.150, 1.721, 0.288, 5.806, 0.000, 2.778, 0.116, 1.652', csv, re.MULTILINE))
        self.assertTrue(re.search('^10.600, 0, Ego, 18.390, 3.268, 0.000, 6.223, 0.000, 0.000, 2.778, -1.309, 2.446', csv, re.MULTILINE))
        self.assertTrue(re.search('^14.500, 0, Ego, 29.131, 2.867, 0.000, 0.354, 0.000, 0.000, 2.778, 0.478, 1.982', csv, re.MULTILINE))
        self.assertTrue(re.search('^32.900, 0, Ego, 72.051, 28.470, -0.155, 0.784, 0.010, 0.101, 2.778, 0.030, 3.501', csv, re.MULTILINE))

    def test_orientation_interpolation_with_mixed_pos_modes(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/traj_with_mixed_pos_types.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*traj_with_mixed_pos_types.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.0.000.* Pos\\(105.00, -1.47, -0.44\\) Rot\\(0.00, 0.01, 0.29\\) roadId 1 laneId -1 s 105.00 offset 0.00 t -1.53', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.10.000.* Init Ego RoutingAction runningState -> endTransition -> completeState', log, re.MULTILINE)  is not None)
        self.assertTrue(re.search('^.14.000.* Closing', log, re.MULTILINE)  is not None)

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^0.000, 0, Ego, 330.000, 1.000, 17.920, 0.000, 6.093, 0.000, 5.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^2.000, 0, Ego, 340.000, 1.000, 19.440, 0.000, 6.176, 0.000, 5.000, 0.000, 3.439', csv, re.MULTILINE))
        self.assertTrue(re.search('^2.100, 0, Ego, 340.500, 1.000, 19.718, 0.000, 5.966, 0.000, 5.000, 0.000, 4.867', csv, re.MULTILINE))
        self.assertTrue(re.search('^2.500, 0, Ego, 342.500, 1.000, 20.830, 0.000, 5.776, 0.000, 5.000, 0.000, 4.298', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.000, 0, Ego, 350.000, 1.000, 25.000, 0.000, 6.029, 0.000, 5.000, 0.000, 0.594', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.500, 0, Ego, 352.500, 1.000, 25.000, 0.000, 0.000, 0.000, 5.000, 0.000, 1.454', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.000, 0, Ego, 355.000, 1.000, 25.000, 0.000, 0.000, 0.000, 5.000, 0.000, 2.314', csv, re.MULTILINE))
        self.assertTrue(re.search('^5.900, 0, Ego, 359.500, 1.000, 25.000, 0.000, 0.231, 0.000, 5.000, 0.000, 2.604', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 0, Ego, 360.000, 1.000, 25.000, 0.000, 0.308, 0.000, 5.000, 0.000, 4.033', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.100, 0, Ego, 360.500, 1.000, 24.646, 0.000, 0.616, 0.000, 5.000, 0.000, 5.461', csv, re.MULTILINE))
        self.assertTrue(re.search('^8.000, 0, Ego, 370.000, 1.000, 17.920, 0.000, 0.616, 0.000, 5.000, 0.000, 1.188', csv, re.MULTILINE))
        self.assertTrue(re.search('^8.100, 0, Ego, 370.500, 1.000, 17.823, 0.000, 0.424, 0.000, 5.000, 0.000, 2.617', csv, re.MULTILINE))
        self.assertTrue(re.search('^8.300, 0, Ego, 371.500, 1.000, 17.624, 0.000, 0.277, 0.000, 5.000, 0.000, 5.474', csv, re.MULTILINE))
        self.assertTrue(re.search('^8.500, 0, Ego, 372.500, 1.000, 17.418, 0.000, 0.206, 0.000, 5.000, 0.000, 2.048', csv, re.MULTILINE))
        self.assertTrue(re.search('^14.000, 0, Ego, 400.000, 1.000, 10.000, 0.000, 0.291, 0.000, 5.000, 0.000, 5.221', csv, re.MULTILINE))

    def test_lightstate_action(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/light_test.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*light_test.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.0.200.* Stopping object Car1 Init Car1 AppearanceAction on conflicting light_indicator_left light\\(s\\)', log, re.MULTILINE))
        self.assertTrue(re.search('^.0.200.* Stopping object Car2 Init Car2 AppearanceAction on conflicting light_fog_rear light\\(s\\)', log, re.MULTILINE))
        self.assertTrue(re.search('^.0.200.* Stopping object Car2 Init Car2 AppearanceAction on conflicting light_fog_front light\\(s\\)', log, re.MULTILINE))
        self.assertTrue(re.search('^.0.700.* actionWarningLightsFlashingBlue: Transition completed in 0.50s', log, re.MULTILINE))
        self.assertTrue(re.search('^.0.700.* actionBrakeLightsOff: Transition completed in 0.50s', log, re.MULTILINE))
        self.assertTrue(re.search('^.0.700.* actionHighBeamOnBrightWhite: Transition completed in 0.50s', log, re.MULTILINE))
        self.assertTrue(re.search('^.0.700.* actionLowBeamOnDarkWhite: Transition completed in 0.50s', log, re.MULTILINE))

    def test_follow_road_controller(self):
        log, duration, cpu_time, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/follow_road_controller.xosc'), COMMON_ESMINI_ARGS + "--fixed_timestep 0.05 --vehicle_dynamics 5,8,22")

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*follow_road_controller.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.0.000.* Controller followRoad active on domains: Lateral & Longitudinal \\(mask=0x3\\)', log, re.MULTILINE))
        self.assertTrue(re.search('^.80.000.* Quit: true, delay: 0.00, 80.0000 >= 80.0000, edge: none', log, re.MULTILINE))

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^0.000, 0, Ego, 401.000, -241.875, 0.000, 6.283, 0.000, 0.000, 19.444, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^4.000, 0, Ego, 473.106, -241.723, 0.000, 0.051, 0.000, 0.000, 16.459, 0.062, 4.961', csv, re.MULTILINE))
        self.assertTrue(re.search('^6.000, 0, Ego, 504.012, -231.556, 0.000, 0.578, 0.000, 0.000, 16.459, 0.081, 4.767', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.500, 0, Ego, 528.681, -2.630, 0.000, 2.239, 0.000, 0.000, 13.144, 0.420, 2.965', csv, re.MULTILINE))
        self.assertTrue(re.search('^32.600, 0, Ego, 302.161, 1.826, 0.000, 3.174, 0.000, 0.000, 14.644, 0.096, 0.134', csv, re.MULTILINE))
        self.assertTrue(re.search('^34.400, 0, Ego, 288.292, -13.072, 0.000, 4.672, 0.000, 0.000, 12.044, 0.090, 3.531', csv, re.MULTILINE))
        self.assertTrue(re.search('^36.000, 0, Ego, 288.127, -34.982, 0.000, 4.713, 0.000, 0.000, 15.244, 0.000, 3.302', csv, re.MULTILINE))
        self.assertTrue(re.search('^46.600, 0, Ego, 287.889, -230.148, 0.000, 4.593, 0.000, 0.000, 14.344, -0.251, 1.744', csv, re.MULTILINE))
        self.assertTrue(re.search('^47.700, 0, Ego, 277.187, -237.830, 0.000, 3.203, 0.000, 0.000, 12.944, -0.125, 5.799', csv, re.MULTILINE))
        self.assertTrue(re.search('^80.000, 0, Ego, 188.436, -1.875, 0.000, 0.000, 0.000, 0.000, 19.444, -0.000, 3.357', csv, re.MULTILINE))

    def test_osi2csv(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'resources/cut-in.xosc'), COMMON_ESMINI_ARGS + "--osi_file ground_truth.osi")

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*cut-in.xosc', log)  is not None)

        if check_config_bool_true("RUN_OSI_TESTS"):
            # Check OSI data, that misc objects are added but appearing only once
            osi_csv = generate_csv_from_osi()
            lines = [line.strip() for line in osi_csv.splitlines() if line.strip()]
            expected_cols = len(lines[0].split(","))

            for line_num, line in enumerate(lines, start=1):
                # check nr columns of all rows matches the first row
                num_cols = len(line.split(","))
                self.assertTrue(num_cols == expected_cols, f"csv line {line_num}: Expected {expected_cols} columns, found {num_cols}.")

            # Check exact row values once
            self.assertEqual(lines[132], '0.000000, 166, misc_obj166, 2, 0, 7.887475, 516.040382, -0.571041, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000, -1.630025, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000')
            self.assertEqual(lines[1228], '7.000000, 37, obj37, 1, MEDIUM_CAR, 6.315084, 274.827883, 0.269692, 0.761141, 35.992651, -0.065520, 2.035548, -0.031802, -0.004935, 1.552224, 0.001827, -0.000010, -0.056813, 0.000000, 0.000000, -0.543809, 0.000000, 0.000000, 36.000698, -0.004703, 0.000000')

    def test_lane_layer(self):
        log, _, _, _ = run_scenario(os.path.join(ESMINI_PATH, 'EnvironmentSimulator/Unittest/xosc/roadworks_temporary_lane_layer.xosc'), COMMON_ESMINI_ARGS)

        # Check some initialization steps
        self.assertTrue(re.search('Loading .*roadworks_temporary_lane_layer.xosc', log)  is not None)

        # Check some scenario events
        self.assertTrue(re.search('^.0.000.* Ego New position:\n\\[0.000\\].*Pos\\(-100.00, -4.50, 0.00\\) Rot\\(0.00, 0.00, 0.00\\) roadId 1 laneId -3 s 0.00 offset 0.12 t -4.50', log, re.MULTILINE))
        self.assertTrue(re.search('^.0.000.* Lead New position:\n\\[0.000\\].*Pos\\(-70.00, -4.62, 0.00\\) Rot\\(0.00, 0.00, 0.00\\) roadId 1 laneId -3 s 30.00 offset 0.00 t -4.62', log, re.MULTILINE))
        self.assertTrue(re.search('^.0.000.* temp_layer_vehicle New position:\n\\[0.000\\].*Pos\\(0.00, -6.10, 0.00\\) Rot\\(0.00, 0.00, 0.00\\) roadId 1 laneId -1 s 100.00 offset 0.00 t -6.10', log, re.MULTILINE))
        self.assertTrue(re.search('^.0.000.* permanent_layer_vehicle New position:\n\\[0.000\\].*Pos\\(0.00, -8.38, 0.00\\) Rot\\(0.00, 0.00, 0.00\\) roadId 1 laneId -4 s 100.00 offset 0.00 t -8.38', log, re.MULTILINE))
        self.assertTrue(re.search('^.2.000.* SetLanePosMode cross-layer link: road=1 s=40.00 lane=-3 permanent -> lane=-1 temporary', log, re.MULTILINE))
        self.assertTrue(re.search('^.16.300.*SetLanePosMode cross-layer link: road=1 s=360.80 lane=-1 temporary -> lane=-3 permanent', log, re.MULTILINE))
        self.assertTrue(re.search('^.18.100.*SetLanePosMode cross-layer link: road=1 s=361.84 lane=-2 temporary -> lane=-4 permanent', log, re.MULTILINE))
        self.assertTrue(re.search('^.18.100.*SetLanePosMode cross-layer link: road=1 s=361.84 lane=-2 temporary -> lane=-4 permanent', log, re.MULTILINE))
        self.assertTrue(re.search('^.19.100.*end_of_road: true, delay: 0.00, distance 8.16 < tolerance \\(10.00\\), edge: rising', log, re.MULTILINE))

        # Check vehicle key positions
        csv = generate_csv()
        self.assertTrue(re.search('^0.000, 0, Ego, -100.000, -4.500, 0.000, 0.000, 0.000, 0.000, 20.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 1, Lead, -70.000, -4.625, 0.000, 0.000, 0.000, 0.000, 15.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 2, temp_layer_vehicle, 0.000, -6.100, 0.000, 0.000, 0.000, 0.000, 16.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^0.000, 3, permanent_layer_vehicle, 0.000, -8.375, 0.000, 0.000, 0.000, 0.000, 16.000, 0.000, 0.000', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.000, 0, Ego, -40.000, -5.975, 0.000, (0.000|6.283), 0.000, 0.000, 20.000, 0.054, 1.783', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.000, 1, Lead, -25.000, -4.625, 0.000, 0.000, 0.000, 0.000, 15.000, 0.000, 2.908', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.000, 2, temp_layer_vehicle, 48.000, -6.100, 0.000, 0.000, 0.000, 0.000, 16.000, 0.000, 5.196', csv, re.MULTILINE))
        self.assertTrue(re.search('^3.000, 3, permanent_layer_vehicle, 48.000, -8.375, 0.000, 0.000, 0.000, 0.000, 16.000, 0.000, 5.196', csv, re.MULTILINE))
        self.assertTrue(re.search('^7.000, 0, Ego, 39.868, -9.600, 0.000, 0.000, 0.000, 0.000, 20.000, 0.000, 4.159', csv, re.MULTILINE))
        self.assertTrue(re.search('^7.000, 1, Lead, 34.990, -5.216, 0.000, 6.236, 0.000, 0.000, 15.000, -0.003, 4.690', csv, re.MULTILINE))
        self.assertTrue(re.search('^7.000, 2, temp_layer_vehicle, 112.000, -6.100, 0.000, 0.000, 0.000, 0.000, 16.000, 0.000, 5.841', csv, re.MULTILINE))
        self.assertTrue(re.search('^7.000, 3, permanent_layer_vehicle, 112.000, -8.375, 0.000, 0.000, 0.000, 0.000, 16.000, 0.000, 5.841', csv, re.MULTILINE))
        self.assertTrue(re.search('^11.500, 0, Ego, 129.853, -8.375, 0.000, 0.000, 0.000, 0.000, 20.000, 0.000, 3.692', csv, re.MULTILINE))
        self.assertTrue(re.search('^11.500, 1, Lead, 102.471, -6.100, 0.000, 0.000, 0.000, 0.000, 15.000, 0.000, 2.769', csv, re.MULTILINE))
        self.assertTrue(re.search('^11.500, 2, temp_layer_vehicle, 184.000, -6.100, 0.000, 0.000, 0.000, 0.000, 16.000, 0.000, 4.210', csv, re.MULTILINE))
        self.assertTrue(re.search('^11.500, 3, permanent_layer_vehicle, 184.000, -8.375, 0.000, 0.000, 0.000, 0.000, 16.000, 0.000, 4.210', csv, re.MULTILINE))
        self.assertTrue(re.search('^16.500, 0, Ego, 229.838, -9.600, 0.000, 0.000, 0.000, 0.000, 20.000, 0.000, 0.379', csv, re.MULTILINE))
        self.assertTrue(re.search('^16.500, 1, Lead, 177.471, -6.100, 0.000, 0.000, 0.000, 0.000, 15.000, 0.000, 3.426', csv, re.MULTILINE))
        self.assertTrue(re.search('^16.500, 2, temp_layer_vehicle, 264.000, -4.625, 0.000, 0.000, 0.000, 0.000, 16.000, 0.000, 0.303', csv, re.MULTILINE))
        self.assertTrue(re.search('^16.500, 3, permanent_layer_vehicle, 264.000, -8.375, 0.000, 0.000, 0.000, 0.000, 16.000, 0.000, 0.303', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.100, 0, Ego, 281.838, -8.375, 0.000, 0.000, 0.000, 0.000, 20.000, 0.000, 4.438', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.100, 1, Lead, 216.471, -6.100, 0.000, 0.000, 0.000, 0.000, 15.000, 0.000, 1.757', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.100, 2, temp_layer_vehicle, 300.000, -4.625, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 4.915', csv, re.MULTILINE))
        self.assertTrue(re.search('^19.100, 3, permanent_layer_vehicle, 300.000, -8.375, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 4.915', csv, re.MULTILINE))

    def test_constraints_mode_error(self):
        scenario = os.path.join(ESMINI_PATH, 'resources/xosc/cut-in_parameter_set_stochastic.xosc')
        permutations = get_num_permutations(scenario)
        self.assertEqual(permutations, 5)

        remove_permutation_files(permutations)
        _, _, _, output = run_scenario(scenario, COMMON_ESMINI_ARGS + '--value_constraint_mode error', read_log=False)
        self.assertTrue(re.search('Resampling permutation', output) is not None)

        for i in range(1, permutations + 1):
            basename = f"{i}_of_{permutations}"
            log = read_permutation_log(i, permutations)

            self.assertTrue(re.search('Using parameter distribution file: .*cut-in_parameter_set_stochastic.xosc', log) is not None)
            self.assertTrue(re.search('Loading .*cut-in_environment.xosc', log) is not None)
            self.assertEqual(len(re.findall(f'Parameter permutation {i}/{permutations}', log)), 1)
            # 3 checks below should not be visible in logfile as we are clearing it between resamples
            self.assertTrue(re.search(r'Running simulation after \d+/1000 resamples', log) is not None)
            self.assertTrue(re.search('Value constraint violated for parameter', log) is None)
            self.assertTrue(re.search('Resampling permutation', log) is None)

            if platform == "linux" or platform == "linux2":
                if i == 1:
                    self.assertTrue(re.search(r"Value constraint violated for parameter EgoStartS \(value '52'\)", output) is not None)
                    self.assertTrue(re.search(r"Value constraint violated for parameter EgoStartS \(value '46'\)", output) is not None)
                    self.assertTrue(re.search(r"Value constraint violated for parameter TargetSpeedFactor \(value '1\.967\d+'\)", output) is not None)
                    self.assertTrue(re.search('Resampling permutation 0 after constraint violation', output) is not None)
                    self.assertTrue(re.search('Running simulation after 4/1000 resamples', log) is not None)
                    self.assertTrue(re.search('HostVehicle: car_white', log) is not None)
                    self.assertTrue(re.search('MorningTime: 2025-06-13T06:00:00.000', log) is not None)
                    self.assertTrue(re.search('TargetSpeedFactor: 1.256', log) is not None)
                    self.assertTrue(re.search('EgoStartS: 48', log) is not None)
                    self.assertTrue(re.search('HeadwayTime_LaneChange: 0.432', log) is not None)
                    self.assertTrue(re.search('HeadwayTime_Brake: 0.874', log) is not None)
                    self.assertTrue(re.search('EgoSpeed: 101.737', log) is not None)

                    csv = generate_csv(f"sim_{basename}.dat")
                    # First and last sample of simulation
                    self.assertTrue(re.search('^0.000, 0, Ego, 8.166, 47.970, -0.038, 1.567, 0.001, 0.000, 28.261, 0.000, 0.000', csv, re.MULTILINE))
                    self.assertTrue(re.search('^21.000, 0, Ego, 27.194, 640.897, -0.838, 1.473, 0.001, 0.000, 28.261, -0.001, 5.455', csv, re.MULTILINE))
                    self.assertTrue(re.search('^21.000, 1, OverTaker, 13.251, 429.551, -0.767, 1.536, 0.001, 0.000, 0.000, -0.001, 5.073', csv, re.MULTILINE))
                elif i == 5:
                    self.assertTrue(re.search('Running simulation after 6/1000 resamples', log) is not None)
                    self.assertTrue(re.search('HostVehicle: car_yellow', log) is not None)
                    self.assertTrue(re.search('MorningTime: 2025-06-13T06:00:00.000', log) is not None)
                    self.assertTrue(re.search('TargetSpeedFactor: 1.422', log) is not None)
                    self.assertTrue(re.search('EgoStartS: 48', log) is not None)
                    self.assertTrue(re.search('HeadwayTime_LaneChange: 0.408', log) is not None)
                    self.assertTrue(re.search('HeadwayTime_Brake: 0.843', log) is not None)
                    self.assertTrue(re.search('EgoSpeed: 111.057', log) is not None)

                    csv = generate_csv(f"sim_{basename}.dat")
                    # First and last sample of simulation
                    self.assertTrue(re.search('^0.000, 0, Ego, 8.166, 47.970, -0.038, 1.567, 0.001, 0.000, 30.849, 0.000, 0.000', csv, re.MULTILINE))
                    self.assertTrue(re.search('^20.100, 0, Ego, 29.878, 667.362, -0.874, 1.466, 0.002, 0.000, 30.849, -0.001, 6.057', csv, re.MULTILINE))
                    self.assertTrue(re.search('^20.100, 1, OverTaker, 13.624, 439.914, -0.782, 1.534, 0.001, 0.000, 0.000, -0.001, 2.424', csv, re.MULTILINE))
        remove_permutation_files(permutations)

    def test_constraints_mode_warn(self):
        scenario = os.path.join(ESMINI_PATH, 'resources/xosc/cut-in_parameter_set_stochastic.xosc')
        permutations = get_num_permutations(scenario)
        self.assertEqual(permutations, 5)

        remove_permutation_files(permutations)
        _, _, _, output = run_scenario(scenario, COMMON_ESMINI_ARGS + '--value_constraint_mode warn', read_log=False)

        for i in range(1, permutations + 1):
            basename = f"{i}_of_{permutations}"
            log = read_permutation_log(i, permutations)

            self.assertTrue(re.search('Using parameter distribution file: .*cut-in_parameter_set_stochastic.xosc', log) is not None)
            self.assertTrue(re.search('Loading .*cut-in_environment.xosc', log) is not None)
            self.assertTrue(re.search('Running simulation after 0/1000 resamples', log) is not None)

            if platform == "linux" or platform == "linux2":
                if i == 1:
                    self.assertTrue(re.search(r"Value constraint violated for parameter EgoStartS \(value '52'\), continuing anyway", log) is not None)
                    self.assertTrue(re.search(r"Value constraint violated for parameter TargetSpeedFactor \(value '1\.745\d+'\), continuing anyway", log) is not None)
                    self.assertTrue(re.search('EgoStartS = 52', log) is not None)
                    self.assertTrue(re.search('TargetSpeedFactor = 1.745', log) is not None)
                elif i == 2:
                    self.assertTrue(re.search(r"Value constraint violated for parameter HostVehicle \(value 'car_blue'\), continuing anyway", log) is not None)
                    self.assertTrue(re.search('HostVehicle = car_blue', log) is not None)

        remove_permutation_files(permutations)

    def test_constraints_mode_snap(self):
        scenario = os.path.join(ESMINI_PATH, 'resources/xosc/cut-in_parameter_set_stochastic.xosc')
        permutations = get_num_permutations(scenario)
        self.assertEqual(permutations, 5)

        remove_permutation_files(permutations)
        _, _, _, output = run_scenario(scenario, COMMON_ESMINI_ARGS + '--value_constraint_mode snap', read_log=False)

        capped_value_found = False
        for i in range(1, permutations + 1):
            log = read_permutation_log(i, permutations)

            self.assertTrue(re.search('Using parameter distribution file: .*cut-in_parameter_set_stochastic.xosc', log) is not None)
            self.assertTrue(re.search('Loading .*cut-in_environment.xosc', log) is not None)

            if platform == "linux" or platform == "linux2":
                if i == 1:
                    self.assertTrue(re.search(r"Value constraint violated for parameter EgoStartS, snapped value '52' -> '51\.999'", log) is not None)
                    self.assertTrue(re.search(r"Value constraint violated for parameter TargetSpeedFactor, snapped value '1\.745\d+' -> '1\.5'", log) is not None)
                    self.assertTrue(re.search('EgoStartS = 51.999', log) is not None)
                    self.assertTrue(re.search('TargetSpeedFactor = 1.5', log) is not None)
                elif i == 2:
                    # We have to resample HostVehicle, because there's no obvious 'snap' for 'not car_blue'
                    self.assertTrue(re.search(r"Failed to snap parameter HostVehicle \(value 'car_blue'\)", output) is not None)
                    self.assertTrue(re.search('Resampling permutation 1 after constraint violation', output) is not None)
                    self.assertTrue(re.search('Running simulation after 2/1000 resamples', log) is not None)
                    self.assertTrue(re.search(r"Value constraint violated for parameter MorningTime, snapped value "
                                              r"'2025-06-13T05:00:00\.000\+00:00' -> '2025-06-13T06:00:00\.000\+00:00'", log) is not None)
                    self.assertTrue(re.search('MorningTime = 2025-06-13T06:00:00.000', log) is not None)

        remove_permutation_files(permutations)

    def test_distribution_stochastic(self):
        scenario = os.path.join(ESMINI_PATH, 'resources/xosc/cut-in_parameter_set_stochastic.xosc')
        # Just get number of permutations and make sure they are correct
        permutations = get_num_permutations(scenario)
        self.assertEqual(permutations, 5)

        remove_permutation_files(permutations)
        _, _, _, _ = run_scenario(scenario, COMMON_ESMINI_ARGS, read_log=False)

        for i in range(1, permutations + 1):
            basename = f"{i}_of_{permutations}"
            log = read_permutation_log(i, permutations)

            self.assertTrue(re.search('Using parameter distribution file: .*cut-in_parameter_set_stochastic.xosc', log) is not None)
            self.assertTrue(re.search('Using parameter distribution seed 2', log) is not None)
            if platform == "win32":
                if i == 1:
                    self.assertTrue(re.search('HostVehicle: car_white', log) is not None)
                    self.assertTrue(re.search('MorningTime: 2025-06-13T06:00:00.000\\+00:00', log) is not None)
                    self.assertTrue(re.search('TargetSpeedFactor: 1.256', log) is not None)
                    self.assertTrue(re.search('EgoStartS: 51', log) is not None)
                    self.assertTrue(re.search('HeadwayTime_LaneChange: 0.375', log) is not None)
                    self.assertTrue(re.search('HeadwayTime_Brake: 0.843', log) is not None)
                    self.assertTrue(re.search('EgoSpeed: 103.738', log) is not None)
                    self.assertTrue(re.search('Loaded OpenDRIVE: ../resources/xodr/e6mini.xodr', log) is not None)

                    csv = generate_csv(f"sim_{basename}.dat")
                    # First and last sample of simulation
                    self.assertTrue(re.search('^0.000, 0, Ego, 8.177, 50.970, -0.042, 1.567, 0.002, 0.000, 28.816, 0.000, 0.000', csv, re.MULTILINE))
                    self.assertTrue(re.search('^21.000, 0, Ego, 28.653, 655.496, -0.854, 1.469, 0.001, 0.000, 28.816, -0.001, 1.103', csv, re.MULTILINE))
                    self.assertTrue(re.search('^21.000, 1, OverTaker, 14.068, 451.423, -0.797, 1.531, 0.001, 0.000, 0.000, -0.001, 5.005', csv, re.MULTILINE))
                elif i == 5:
                    self.assertTrue(re.search('HostVehicle: car_white', log) is not None)
                    self.assertTrue(re.search('MorningTime: 2025-06-13T06:00:00.000\\+00:00', log) is not None)
                    self.assertTrue(re.search('TargetSpeedFactor: 1.355', log) is not None)
                    self.assertTrue(re.search('EgoStartS: 47', log) is not None)
                    self.assertTrue(re.search('HeadwayTime_LaneChange: 0.394', log) is not None)
                    self.assertTrue(re.search('HeadwayTime_Brake: 0.626', log) is not None)
                    self.assertTrue(re.search('EgoSpeed: 105.099', log) is not None)
                    self.assertTrue(re.search('Reusing OpenDRIVE: .*e6mini.xodr', log) is not None)

                    csv = generate_csv(f"sim_{basename}.dat")
                    # First and last sample of simulation
                    self.assertTrue(re.search('^0.000, 0, Ego, 8.162, 46.971, -0.036, 1.567, 0.001, 0.000, 29.194, 0.000, 0.000', csv, re.MULTILINE))
                    self.assertTrue(re.search('^19.200, 0, Ego, 24.035, 607.106, -0.826, 1.482, 6.283, 0.000, 29.194, -0.001, 5.594', csv, re.MULTILINE))
                    self.assertTrue(re.search('^19.200, 1, OverTaker, 11.925, 385.685, -0.693, 1.545, 0.002, 0.000, 0.000, -0.001, 4.058', csv, re.MULTILINE))

            elif platform == "linux" or platform == "linux2":
                if i == 1:
                    self.assertTrue(re.search('HostVehicle: car_white', log) is not None)
                    self.assertTrue(re.search('MorningTime: 2025-06-13T06:00:00.000\\+00:00', log) is not None)
                    self.assertTrue(re.search('TargetSpeedFactor: 1.256', log) is not None)
                    self.assertTrue(re.search('EgoStartS: 48', log) is not None)
                    self.assertTrue(re.search('HeadwayTime_LaneChange: 0.432', log) is not None)
                    self.assertTrue(re.search('HeadwayTime_Brake: 0.874', log) is not None)
                    self.assertTrue(re.search('EgoSpeed: 101.737', log) is not None)
                    self.assertTrue(re.search('Loaded OpenDRIVE: .*e6mini.xodr', log) is not None)

                    csv = generate_csv(f"sim_{basename}.dat")
                    # First and last sample of simulation
                    self.assertTrue(re.search('^0.000, 0, Ego, 8.166, 47.970, -0.038, 1.567, 0.001, 0.000, 28.261, 0.000, 0.000', csv, re.MULTILINE))
                    self.assertTrue(re.search('^21.000, 0, Ego, 27.194, 640.897, -0.838, 1.473, 0.001, 0.000, 28.261, -0.001, 5.455', csv, re.MULTILINE))
                    self.assertTrue(re.search('^21.000, 1, OverTaker, 13.251, 429.551, -0.767, 1.536, 0.001, 0.000, 0.000, -0.001, 5.073', csv, re.MULTILINE))
                elif i == 5:
                    self.assertTrue(re.search('HostVehicle: car_yellow', log) is not None)
                    self.assertTrue(re.search('MorningTime: 2025-06-13T06:00:00.000', log) is not None)
                    self.assertTrue(re.search('TargetSpeedFactor: 1.422', log) is not None)
                    self.assertTrue(re.search('EgoStartS: 48', log) is not None)
                    self.assertTrue(re.search('HeadwayTime_LaneChange: 0.408', log) is not None)
                    self.assertTrue(re.search('HeadwayTime_Brake: 0.843', log) is not None)
                    self.assertTrue(re.search('EgoSpeed: 111.057', log) is not None)
                    self.assertTrue(re.search('Reusing OpenDRIVE: .*e6mini.xodr', log) is not None)

                    csv = generate_csv(f"sim_{basename}.dat")
                    # First and last sample of simulation
                    self.assertTrue(re.search('^0.000, 0, Ego, 8.166, 47.970, -0.038, 1.567, 0.001, 0.000, 30.849, 0.000, 0.000', csv, re.MULTILINE))
                    self.assertTrue(re.search('^20.100, 0, Ego, 29.878, 667.362, -0.874, 1.466, 0.002, 0.000, 30.849, -0.001, 6.057', csv, re.MULTILINE))
                    self.assertTrue(re.search('^20.100, 1, OverTaker, 13.624, 439.914, -0.782, 1.534, 0.001, 0.000, 0.000, -0.001, 2.424', csv, re.MULTILINE))
        remove_permutation_files(permutations)

if __name__ == "__main__":
    # execute only if run as a script

    parser = argparse.ArgumentParser()
    parser.add_argument("-t", "--timeout", type=int, default=40, help="timeout per testcase")
    parser.add_argument("testcase", nargs="?", help="run only this testcase")
    args = parser.parse_args()

    print("timeout:", args.timeout, file=sys.stderr)
    set_timeout(args.timeout)

    if args.testcase:
        # Add test case name as argument to run only that test
        # example: smoke_test.py test_follow_ghost
        unittest.main(argv=['ignored', '-v', 'TestSuite.' + args.testcase])
    else:
        unittest.main(argv=[''], verbosity=2)
