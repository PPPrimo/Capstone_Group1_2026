# !/usr/bin/env python

# Copyright 2026 The HuggingFace Inc. team. All rights reserved.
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

import logging

from lerobot.motors.feetech import OperatingMode
from ..MotorDriver import MotorDriver
from lerobot.utils.decorators import check_if_already_connected

from lerobot.teleoperators import Teleoperator
from .config_leader_arm import LeaderTeleopConfig

logger = logging.getLogger(__name__)


class Leader(MotorDriver, Teleoperator):
    """Generic SO leader base for SO-100/101/10X teleoperators."""

    config_class = LeaderTeleopConfig
    name = "leader"

    def __init__(self, config: LeaderTeleopConfig):
        Teleoperator.__init__(self, config)
        self.config = config
        MotorDriver.__init__(
            self,
            port=config.port,
            calibration=self.calibration,
            num_read_retries=0,
        )

    @property
    def feedback_features(self) -> dict[str, type]:
        return {}

    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        """Start with the arm centered and supported. Mismatches trigger powered motion."""
        super().connect(calibrate=calibrate)

        self.configure()
        logger.info(f"{self} connected.")

    def configure(self) -> None:
        self.bus.disable_torque()
        self.bus.configure_motors()
        for motor in self.bus.motors:
            self.bus.write("Operating_Mode", motor, OperatingMode.POSITION.value)

    def send_feedback(self, feedback: dict[str, float]) -> None:
        # TODO: Implement force feedback
        raise NotImplementedError
