"""Publish the MuJoCo tabletop and grasp objects as RViz markers."""

import mujoco as mj
import numpy as np
from visualization_msgs.msg import Marker, MarkerArray

OBJECT_GEOMS = {"task_table_geom", "red_cube_geom", "blue_block_geom", "yellow_cylinder_geom"}


class SceneMarkers:
    def __init__(self, node, sim):
        self.sim = sim
        self.publisher = node.create_publisher(MarkerArray, "simulation_scene", 10)
        self.ids = [i for i in range(sim.model.ngeom)
                    if (name := sim.model.geom(i).name) in OBJECT_GEOMS or "_zone_" in name]

    def publish(self, header):
        model, data = self.sim.model, self.sim.data
        mj.mj_kinematics(model, data)
        markers = []
        for geom_id in self.ids:
            geom = model.geom(geom_id)
            marker = Marker(header=header, ns="mujoco_scene", id=geom_id, action=Marker.ADD)
            marker.type = Marker.CYLINDER if geom.type[0] == mj.mjtGeom.mjGEOM_CYLINDER else Marker.CUBE
            size = geom.size
            extents = (size[0], size[0], size[1]) if marker.type == Marker.CYLINDER else size
            marker.scale.x, marker.scale.y, marker.scale.z = (float(2. * axis) for axis in extents)
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = map(float, data.geom_xpos[geom_id])
            quat = np.empty(4)
            mj.mju_mat2Quat(quat, data.geom_xmat[geom_id])
            marker.pose.orientation.w, marker.pose.orientation.x, marker.pose.orientation.y, marker.pose.orientation.z = map(float, quat)
            material = int(geom.matid[0])
            rgba = model.mat_rgba[material] if material >= 0 else geom.rgba
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = map(float, rgba)
            markers.append(marker)
        self.publisher.publish(MarkerArray(markers=markers))
