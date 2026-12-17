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

from lerobot.motors import Motor, MotorNormMode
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
        norm = MotorNormMode.DEGREES if config.use_degrees else MotorNormMode.RANGE_M100_100
        motors = {
            name: Motor(index, "sts3215", norm)
            for index, name in enumerate(
                ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"),
                start=1,
            )
        }
        motors["gripper"] = Motor(6, "sts3215", MotorNormMode.RANGE_0_100)
        MotorDriver.__init__(
            self,
            port=config.port,
            motors=motors,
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
