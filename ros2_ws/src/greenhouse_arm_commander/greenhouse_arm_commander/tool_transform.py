"""Upstream rigid tool transform (BT_DESIGN.md section 5, option 1): everything below the arm commander (MoveGroup, IK plugin,
Pilz, JTC) sees only the group tip `tcp`; a request for another tool frame (flange `tool0`, a future sprayer) is converted
with the FULL rotation, because the IK takes the pitch from the orientation.

The static frames are children of wrist_link; their poses are read from the URDF fixed joints (tcp_joint, tool0_joint, ...),
not hand-typed. With X_wrist the pose of wrist_link in the planning frame:
    X_frame = X_wrist * T_w_frame          (T_w_frame = fixed joint origin)
    X_tcp   = X_frame * inv(T_w_frame) * T_w_tcp
    X_flange = X_tcp * inv(T_w_tcp) * T_w_tool0
"""
import numpy as np


def make_T(p, R):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T


def inv_T(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


class ToolTransform:
    def __init__(self, kin, tcp_frame="tcp", flange_frame="tool0"):
        self.kin = kin
        self.tcp_frame, self.flange_frame = tcp_frame, flange_frame
        self._cache = {}

    def T_wrist_frame(self, frame):
        """4x4 pose of a static tool frame in wrist_link, from the joint named '<frame>_joint'."""
        if frame not in self._cache:
            p, R = self.kin.static_frame_in_wrist(f"{frame}_joint")
            self._cache[frame] = make_T(p, R)
        return self._cache[frame]

    def tool_to_tcp(self, X_tool, tool):
        """Pose of the tool frame -> pose of tcp (same planning frame)."""
        if tool == self.tcp_frame:
            return np.array(X_tool, float)
        return X_tool @ inv_T(self.T_wrist_frame(tool)) @ self.T_wrist_frame(self.tcp_frame)

    def tcp_to_tool(self, X_tcp, tool):
        if tool == self.tcp_frame:
            return np.array(X_tcp, float)
        return X_tcp @ inv_T(self.T_wrist_frame(self.tcp_frame)) @ self.T_wrist_frame(tool)

    def tcp_to_flange(self, X_tcp):
        return self.tcp_to_tool(X_tcp, self.flange_frame)

    def flange_to_tcp(self, X_flange):
        return self.tool_to_tcp(X_flange, self.flange_frame)

    def tcp_position_for_tool_position(self, p_tool, R_tcp, tool):
        """TCP position that puts the tool frame origin at p_tool when the TCP has rotation R_tcp (same planning frame):
        X_tool = X_tcp * T_off  =>  p_tcp = p_tool - R_tcp * t_off,  T_off = inv(T_w_tcp) * T_w_tool."""
        t_off = self.tcp_to_tool(np.eye(4), tool)[:3, 3]
        return np.asarray(p_tool, float) - np.asarray(R_tcp, float) @ t_off

    def pitch_of(self, X):
        """Tool pitch (+ = nose down) of a pose whose z axis is the approach direction (convention of ArmKinematics.task)."""
        a = X[:3, 2]
        return float(np.arctan2(-a[2], np.hypot(a[0], a[1])))
