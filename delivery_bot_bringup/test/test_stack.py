import pytest

from delivery_bot_bringup.stack import (
    node_parameters,
    NODES,
    OPTIONAL_STAGES,
    select_stages,
    STAGES,
    VIZ_NODE,
    VIZ_PUBLISHERS,
)


def names(stages):
    return [node.name for _, nodes in stages for node in nodes]


def test_node_names_are_unique():
    assert len({node.name for node in NODES}) == len(NODES)


def test_every_node_belongs_to_a_known_stage():
    assert {node.stage for node in NODES} == set(STAGES)


def test_stages_start_in_dependency_order():
    assert [stage for stage, _ in select_stages()] == list(STAGES)


def test_localization_mode_selects_one_node():
    assert 'localization' in names(select_stages('mcl'))
    assert 'ground_truth_localization' not in names(select_stages('mcl'))
    assert 'ground_truth_localization' in names(select_stages('ground_truth'))
    assert 'localization' not in names(select_stages('ground_truth'))


@pytest.mark.parametrize('stage', OPTIONAL_STAGES)
def test_optional_stages_can_be_disabled(stage):
    assert stage not in [name for name, _ in select_stages(disabled_stages=[stage])]


def test_core_stages_can_not_be_disabled():
    with pytest.raises(ValueError):
        select_stages(disabled_stages=['odometry'])


def test_unknown_localization_mode_is_rejected():
    with pytest.raises(ValueError):
        select_stages('slam')


def test_every_node_has_its_own_package():
    for node in NODES:
        assert node.package.startswith('delivery_bot_')
        assert node.package != 'delivery_bot_bringup'


def test_viz_node_is_optional_and_not_a_stage():
    assert VIZ_NODE.name not in {node.name for node in NODES}
    assert VIZ_NODE.package == 'delivery_bot_viz'


def test_viz_turns_on_the_debug_markers_of_planner_and_step_controller():
    shared = ['common.yaml']
    by_name = {node.name: node for node in NODES}
    assert set(VIZ_PUBLISHERS) <= set(by_name)
    for name in VIZ_PUBLISHERS:
        assert node_parameters(by_name[name], shared, viz=True) == ['common.yaml', {'viz': True}]
        assert node_parameters(by_name[name], shared) == ['common.yaml']
    assert node_parameters(by_name['odometry'], shared, viz=True) == ['common.yaml']


def test_mission_manager_starts_with_the_executive_and_is_not_restarted():
    by_name = {node.name: node for node in NODES}
    manager = by_name['mission_manager']
    assert (manager.stage, manager.package, manager.executable) == ('executive', 'delivery_bot_executive',
                                                                    'mission_manager')
    assert not manager.respawn and not by_name['executive'].respawn
    assert 'mission_manager' in names(select_stages())
