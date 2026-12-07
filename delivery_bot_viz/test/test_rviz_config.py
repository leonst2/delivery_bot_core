import os

import yaml

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'rviz', 'delivery_bot.rviz')


def load():
    with open(CONFIG, encoding='utf-8') as f:
        return yaml.safe_load(f)['Visualization Manager']


def topics(manager):
    out = {}
    for display in manager['Displays']:
        topic = display.get('Topic') or display.get('Description Topic')
        if topic:
            out[topic['Value']] = display
    return out


def test_fixed_frame_is_map():
    assert load()['Global Options']['Fixed Frame'] == 'map'


def test_shows_map_costmaps_scan_points_tf_markers_and_path():
    manager = load()
    shown = topics(manager)
    for topic in ('/map', '/costmap/global', '/costmap/local', '/scan', '/scan/filtered', '/perception/points',
                  '/stereo/points', '/perception/side_points', '/plan', '/particles', '/robot_description',
                  '/viz/planner/search_tree', '/viz/step', '/viz/tracked_obstacles', '/viz/grid_step',
                  '/viz/footprint', '/safety/stop_zone'):
        assert topic in shown, topic
    assert any(d['Class'] == 'rviz_default_plugins/TF' for d in manager['Displays'])


def test_latched_topics_are_subscribed_transient_local():
    shown = topics(load())
    for topic in ('/map', '/costmap/global', '/robot_description', '/plan', '/viz/grid_step', '/viz/footprint',
                  '/viz/planner/search_tree', '/safety/stop_zone'):
        qos = shown[topic].get('Topic') or shown[topic]['Description Topic']
        assert qos['Durability Policy'] == 'Transient Local', topic


def test_no_goal_tool():
    # /goal_pose belongs to the simulation's mission and goal publisher; RViz only sets /initialpose.
    tools = [tool['Class'] for tool in load()['Tools']]
    assert 'rviz_default_plugins/SetGoal' not in tools
    assert 'rviz_default_plugins/SetInitialPose' in tools


def test_pose_covariance_is_drawn_by_the_marker_not_by_rviz():
    # RViz's covariance display would draw the unknown z/roll/pitch variance (1e6) as a huge ellipsoid.
    shown = topics(load())
    assert shown['/pose']['Covariance']['Value'] is False
    assert '/viz/pose_covariance' in shown
