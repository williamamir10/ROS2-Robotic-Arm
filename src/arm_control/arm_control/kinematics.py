import math


class ArmKinematics:
    """
    4-DOF robotic arm:
      q1: Base yaw around Z
      q2: Shoulder pitch around Y
      q3: Elbow pitch around Y
      q4: Wrist pitch around Y

    All dimensions are in meters.
    """

    BASE_HEIGHT = 0.071
    L1 = 0.100
    L2 = 0.128
    L3 = 0.070
    TOOL_LENGTH = 0.110
    @staticmethod
    def quaternion_to_yaw_pitch(qx, qy, qz, qw):
        """
        Extract yaw and pitch from a quaternion.

        The arm supports orientations of the form:
            R = Rz(yaw) * Ry(pitch)

        Returns (yaw, pitch) or None if orientation is unsupported.
        """

        norm = math.sqrt(qx*qx + qy*qy + qz*qz + qw*qw)

        if norm < 1e-9:
            return None

        qx /= norm
        qy /= norm
        qz /= norm
        qw /= norm

        r00 = 1 - 2 * (qy*qy + qz*qz)
        r01 = 2 * (qx*qy - qz*qw)
        r02 = 2 * (qx*qz + qy*qw)

        r10 = 2 * (qx*qy + qz*qw)
        r11 = 1 - 2 * (qx*qx + qz*qz)
        r12 = 2 * (qy*qz - qx*qw)

        r20 = 2 * (qx*qz - qy*qw)
        r21 = 2 * (qy*qz + qx*qw)
        r22 = 1 - 2 * (qx*qx + qy*qy)

        yaw = math.atan2(r10, r00)
        pitch = math.atan2(-r20, math.sqrt(r00*r00 + r10*r10))

        # Reconstruct the supported orientation.
        expected = [
            [math.cos(yaw)*math.cos(pitch), -math.sin(yaw),
             math.cos(yaw)*math.sin(pitch)],
            [math.sin(yaw)*math.cos(pitch), math.cos(yaw),
             math.sin(yaw)*math.sin(pitch)],
            [-math.sin(pitch), 0.0, math.cos(pitch)]
        ]

        actual = [
            [r00, r01, r02],
            [r10, r11, r12],
            [r20, r21, r22]
        ]

        error = max(
            abs(actual[i][j] - expected[i][j])
            for i in range(3)
            for j in range(3)
        )

        if error > 1e-5:
            return None

        return yaw, pitch
    JOINT_LIMITS = [
        (-math.pi / 2, math.pi / 2),
        (-math.pi / 2, math.pi / 2),
        (-math.pi / 2, math.pi / 2),
        (-math.pi / 2, math.pi / 2),
    ]

    @staticmethod
    def forward_kinematics(q):
        q1, q2, q3, q4 = q

        a2 = q2
        a3 = q2 + q3
        a4 = q2 + q3 + q4

        radial = (
            ArmKinematics.L2 * math.cos(a2)
            + ArmKinematics.L3 * math.cos(a3)
            + ArmKinematics.TOOL_LENGTH * math.cos(a4)
        )

        z = (
            ArmKinematics.BASE_HEIGHT
            + ArmKinematics.L1
            - ArmKinematics.L2 * math.sin(a2)
            - ArmKinematics.L3 * math.sin(a3)
            - ArmKinematics.TOOL_LENGTH * math.sin(a4)
        )

        x = radial * math.cos(q1)
        y = radial * math.sin(q1)

        pitch = a4

        return {
            "position": (x, y, z),
            "pitch": pitch
        }

    @staticmethod
    def inverse_kinematics(x, y, z, pitch, current_q=None):
        """
        Solve full reachable pose (XYZ + pitch).

        Returns the closest valid joint solution or None.
        """

        q1 = math.atan2(y, x)
        radial = math.hypot(x, y)

        wrist_r = radial - ArmKinematics.TOOL_LENGTH * math.cos(pitch)

        wrist_z = (
            ArmKinematics.BASE_HEIGHT
            + ArmKinematics.L1
            - z
            - ArmKinematics.TOOL_LENGTH * math.sin(pitch)
        )

        l2 = ArmKinematics.L2
        l3 = ArmKinematics.L3

        cos_q3 = (
            wrist_r ** 2 + wrist_z ** 2 - l2 ** 2 - l3 ** 2
        ) / (2 * l2 * l3)

        if abs(cos_q3) > 1.0:
            return None

        solutions = []

        for sign in (1.0, -1.0):
            sin_q3 = sign * math.sqrt(max(0.0, 1.0 - cos_q3 ** 2))

            q3 = math.atan2(sin_q3, cos_q3)

            q2 = (
                math.atan2(wrist_z, wrist_r)
                - math.atan2(l3 * sin_q3, l2 + l3 * cos_q3)
            )

            q4 = pitch - q2 - q3

            solution = [q1, q2, q3, q4]

            valid = all(
                low <= angle <= high
                for angle, (low, high) in zip(
                    solution, ArmKinematics.JOINT_LIMITS
                )
            )

            if valid:
                solutions.append(solution)

        if not solutions:
            return None

        if current_q is None:
            return solutions[0]

        def distance(solution):
            return sum(
                (a - b) ** 2
                for a, b in zip(solution, current_q)
            )

        return min(solutions, key=distance)
    @staticmethod
    def pose_to_joint_positions(pose, current_q=None):
        """
        Convert geometry_msgs/Pose into valid joint angles.
        Returns joint positions in radians or None.
        """

        x = pose.position.x
        y = pose.position.y
        z = pose.position.z

        orientation = pose.orientation

        result = ArmKinematics.quaternion_to_yaw_pitch(
            orientation.x,
            orientation.y,
            orientation.z,
            orientation.w
        )

        if result is None:
            return None

        yaw, pitch = result

        # Check if target direction matches base yaw.
        target_yaw = math.atan2(y, x)

        yaw_error = math.atan2(
            math.sin(yaw - target_yaw),
            math.cos(yaw - target_yaw)
        )

        if abs(yaw_error) > 1e-4:
            return None

        return ArmKinematics.inverse_kinematics(
            x, y, z, pitch,
            current_q=current_q
        )
