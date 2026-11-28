"""Add the synchronized simulation scene to the installed Seeed RViz config."""

from pathlib import Path
import sys

import yaml


def write_config(source, output):
    config = yaml.safe_load(source.read_text())
    displays = config["Visualization Manager"]["Displays"]
    for display in displays:
        if display["Class"] == "moveit_rviz_plugin/MotionPlanning":
            display["Enabled"] = True
    displays.append({
        "Class": "rviz_default_plugins/MarkerArray",
        "Enabled": True,
        "Name": "Bàn và vật MuJoCo",
        "Topic": {"Value": "/rebotarm/simulation_scene", "History Policy": "Keep Last",
                  "Depth": 5, "Reliability Policy": "Reliable", "Durability Policy": "Volatile"},
        "Value": True,
    })
    for name, topic, enabled in (
        ("D405 cổ tay", "wrist_camera/color/image_raw", True),
        ("Camera trên cao", "overhead_camera/color/image_raw", True),
        ("Depth D405", "wrist_camera/depth/image_rect_raw", False),
        ("Depth trên cao", "overhead_camera/depth/image_rect_raw", False),
    ):
        displays.append({
            "Class": "rviz_default_plugins/Image",
            "Enabled": enabled,
            "Name": name,
            "Topic": {"Value": f"/rebotarm/{topic}", "History Policy": "Keep Last",
                      "Depth": 2, "Reliability Policy": "Reliable", "Durability Policy": "Volatile"},
            "Value": enabled,
        })
    output.write_text(yaml.safe_dump(config, sort_keys=False, allow_unicode=True))


if __name__ == "__main__":
    write_config(Path(sys.argv[1]), Path(sys.argv[2]))
