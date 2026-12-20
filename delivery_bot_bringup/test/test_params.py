import os

import yaml

PARAMS_DIR = os.path.join(os.path.dirname(__file__), '..', 'params')
# Sim and robot share common.yaml. Add a key here only if it really is a simulation difference.
ALLOWED_SIM_KEYS = {'use_sim_time'}


def load(name):
    with open(os.path.join(PARAMS_DIR, name)) as params_file:
        return yaml.safe_load(params_file)


def test_sim_overlay_only_holds_simulation_differences():
    for node in load('sim.yaml').values():
        assert set(node['ros__parameters']) <= ALLOWED_SIM_KEYS


def test_sim_overlay_enables_sim_time():
    assert load('sim.yaml')['/**']['ros__parameters']['use_sim_time'] is True


def test_common_params_do_not_set_sim_time():
    for node in load('common.yaml').values():
        assert 'use_sim_time' not in node['ros__parameters']


def test_planner_treats_only_lethal_costmap_cells_as_obstacles():
    assert load('common.yaml')['/planner']['ros__parameters']['occupied_threshold'] == 100


def test_costmap_planner_and_executive_allow_the_same_zones():
    """delivery_bot_core#65: the costmap (fine window) and the planner (coarse map) must forbid the same zones, and the
    executive's step and goal checks (delivery_bot_core#66) too."""
    common = load('common.yaml')
    allowed = common['/planner']['ros__parameters']['zones.allowed']
    assert allowed == common['/costmap']['ros__parameters']['zones.allowed']
    assert allowed == common['/executive']['ros__parameters']['zones.allowed']
    assert allowed == [3, 4, 6, 10]


def test_costmap_and_planner_use_the_same_zone_clearance_band():
    """delivery_bot_core#85: the coarse costs (planner) and the fine window (costmap) get the same band, and far shots
    may not enter it."""
    common = load('common.yaml')
    planner = common['/planner']['ros__parameters']
    costmap = common['/costmap']['ros__parameters']
    for key in ('cost', 'full_distance', 'radius'):
        assert planner[f'coarse.zones.clearance.{key}'] == costmap[f'zones.clearance.{key}']
    assert 0 < costmap['zones.clearance.cost'] < 100
    assert planner['far_shot_max_cost'] <= costmap['zones.clearance.cost']
