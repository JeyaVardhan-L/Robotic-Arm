"""Headless: the whole demo, with a fault injected so that recovery is exercised.

The first reading of the object is 30 mm wrong, so the first grasp closes on
nothing. The task has to notice, go home, look again and then place the object.
"""

import json
import re
import unittest

import launch_testing.actions
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_test_description() -> LaunchDescription:
    demo = PathJoinSubstitution([FindPackageShare("arm_app"), "launch", "demo.launch.py"])
    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(demo),
                launch_arguments={"gui": "false", "fault_offset_m": "0.03"}.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestDemo(unittest.TestCase):
    def test_it_recovers_and_places_the_object(self, proc_output) -> None:  # type: ignore[no-untyped-def]
        proc_output.assertWaitFor("result {", timeout=240.0, stream="stderr")
        output = "".join(event.text.decode() for event in proc_output)
        match = re.search(r"result (\{.*\})", output)
        assert match
        result = json.loads(match.group(1))
        self.assertTrue(result["success"], result["reason"])
        self.assertEqual(result["attempts"], 2)
        self.assertLess(result["place_error_m"], 0.02)
        notes = [note for state, note in result["events"] if state == "recover"]  # type: ignore[union-attr]
        self.assertTrue(notes and notes[0].startswith("nothing between the fingers"), notes)
