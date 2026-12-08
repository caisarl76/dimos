# Copyright 2026 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import math

import numpy as np

from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.robot.unitree.g1.sonic_navigation_mount import base_to_torso, torso_to_mid360


def test_mount_matches_the_hardware_accepted_values() -> None:
    # The values the operator accepted on 222/223 (formerly g1_tf_publisher constants).
    accepted = Transform(
        translation=Vector3(0.0002835, 0.00003, 0.41618),
        rotation=Quaternion.from_euler(Vector3(0.0, 0.04014257279586953, 0.0))
        * Quaternion.from_euler(Vector3(math.pi, 0.0, 0.0)),
    )
    np.testing.assert_allclose(torso_to_mid360().to_matrix(), accepted.to_matrix(), atol=1e-12)
    roll = base_to_torso(0.0, 0.0, 0.0).to_matrix()
    np.testing.assert_allclose(roll[:3, 3], [-0.0039635, 0.0, 0.044], atol=1e-12)
