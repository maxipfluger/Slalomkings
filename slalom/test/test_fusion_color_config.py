"""Verify that shared color YAML enables Fusion features only when requested."""
from pathlib import Path

import pytest
import rclpy
from slalom.fusion import ConeFusionNode


@pytest.mark.parametrize('config',[None,'farben.yaml','spin-farben.yaml'])
def test_fusion_color_configuration(config):
    args=['test_fusion_config','--ros-args','-p','fused_topic:=/test_fusion_config/cones',
          '-p','scan_topic:=/test_fusion_config/scan','-p','opencv_topic:=/test_fusion_config/camera',
          '-r','/safety_stop:=/test_fusion_config/stop']
    if config:
        args+=['--params-file',str(Path(__file__).resolve().parents[2]/config)]
    rclpy.init(args=args,domain_id=88)
    node=ConeFusionNode()
    try:
        assert node.tracker.visibility_age is bool(config)
        assert node.tracker.publish_rear is bool(config)
    finally:
        node.destroy_node()
        rclpy.shutdown()
