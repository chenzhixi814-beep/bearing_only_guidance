"""Gazebo system that updates the target once per simulation step."""

from gz.math import Pose3d
from gz.sim import Model

from target_drone_trajectory import trajectory


class TargetDroneSystem:
    def configure(self, entity, sdf, ecm, event_mgr):
        self.model = Model(entity)
        self.mode = sdf.get_string('mode')
        self.settings = {
            'start': (sdf.get_double('start_x'), sdf.get_double('start_y'),
                      sdf.get_double('start_z')),
            'center': (sdf.get_double('center_x'), sdf.get_double('center_y')),
            'speed': sdf.get_double('speed'),
            'line_direction': (sdf.get_double('line_dir_x'),
                               sdf.get_double('line_dir_y')),
            'line_length': sdf.get_double('line_length'),
            'circle_radius': sdf.get_double('circle_radius'),
        }
        self.start_time = None
        print(f'[target_drone] Gazebo per-step system configured: {self.mode}', flush=True)

    def pre_update(self, info, ecm):
        if info.paused or self.mode == 'hover':
            return
        sim_time = info.sim_time.total_seconds()
        if self.start_time is None or sim_time < self.start_time:
            self.start_time = sim_time
        pose = trajectory(self.mode, sim_time - self.start_time, **self.settings)
        self.model.set_world_pose_cmd(ecm, Pose3d(pose.x, pose.y, pose.z,
                                                  0, 0, pose.yaw))


def get_system():
    return TargetDroneSystem()
