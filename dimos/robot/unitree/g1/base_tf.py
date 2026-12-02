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

"""The odometry frame -> base_link tf edge, for stacks whose odometry source publishes no tf.

The MuJoCo G1 publishes its base pose only on ``odom``; ``move_to`` reads the robot
pose from tf, the same way it does on the Go2.
"""

from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.tf2_msgs.TFMessage import TFMessage


class G1BaseTf(Module):
    """Republish each ``odom`` pose as the ``<odom frame> -> base_link`` transform."""

    odom: In[PoseStamped]
    tf: Out[TFMessage]

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(Disposable(self.odom.subscribe(self._publish)))

    def _publish(self, pose: PoseStamped) -> None:
        self.tf.publish(TFMessage(Transform.from_pose("base_link", pose)))
