"""The nodes of the stack, in start order.

Every component lives in its own package (the executive and the mission manager share delivery_bot_executive).
Until its card lands, the package's executable is a stub that only publishes heartbeats.
"""

from dataclasses import dataclass

STAGES = ('description', 'odometry', 'localization', 'perception', 'mapping', 'planning', 'executive')
OPTIONAL_STAGES = ('perception', 'mapping', 'planning', 'executive')
LOCALIZATION_MODES = ('mcl', 'ground_truth')


@dataclass(frozen=True)
class StackNode:
    name: str
    stage: str
    package: str
    executable: str
    respawn: bool = True  # restart after a crash
    localization_mode: str = ''  # only started in this localization mode


NODES = (
    StackNode('description_publisher', 'description', 'delivery_bot_description_publisher',
              'description_publisher'),  # core#5
    StackNode('odometry', 'odometry', 'delivery_bot_odometry', 'odometry'),  # core#7
    StackNode('localization', 'localization', 'delivery_bot_localization', 'localization',
              localization_mode='mcl'),  # core#8
    StackNode('ground_truth_localization', 'localization', 'delivery_bot_localization', 'localization',
              localization_mode='ground_truth'),  # core#8
    StackNode('scan_filter', 'perception', 'delivery_bot_scan_filter', 'scan_filter'),  # core#9
    StackNode('stereo', 'perception', 'delivery_bot_stereo', 'stereo'),  # core#10
    StackNode('side_vision', 'perception', 'delivery_bot_side_vision', 'side_vision'),  # core#33
    StackNode('tracker', 'perception', 'delivery_bot_tracker', 'tracker'),  # core#11
    StackNode('map_server', 'mapping', 'delivery_bot_map_server', 'map_server'),  # core#12
    StackNode('occupancy', 'mapping', 'delivery_bot_occupancy', 'occupancy'),  # core#13
    StackNode('costmap', 'mapping', 'delivery_bot_costmap', 'costmap'),  # core#14
    StackNode('planner', 'planning', 'delivery_bot_planner', 'planner'),  # core#17
    StackNode('step_controller', 'planning', 'delivery_bot_step_controller', 'step_controller'),  # core#19
    StackNode('safety', 'planning', 'delivery_bot_safety', 'safety'),  # core#20
    # Not restarted: a new executive doesn't know the interrupted mission, so a crash has to stay visible.
    StackNode('executive', 'executive', 'delivery_bot_executive', 'executive', respawn=False),  # core#21
    # Not restarted either: a restarted mission manager would have lost the running mission.
    StackNode('mission_manager', 'executive', 'delivery_bot_executive', 'mission_manager', respawn=False),  # core#22
)


# viz:=true (delivery_bot_core#6): the viz node draws /viz/* markers; these nodes also publish their debug markers.
VIZ_NODE = StackNode('viz', 'viz', 'delivery_bot_viz', 'viz')
VIZ_PUBLISHERS = ('planner', 'step_controller')


def node_parameters(node, params, viz=False):
    """The parameters of `node`: the shared ones, plus viz: true for the debug marker publishers when viz is on."""
    if viz and node.name in VIZ_PUBLISHERS:
        return [*params, {'viz': True}]
    return list(params)


def select_stages(localization='mcl', disabled_stages=()):
    """Return [(stage, nodes)] in start order, without disabled stages and stages that have no node."""
    if localization not in LOCALIZATION_MODES:
        raise ValueError(f'unknown localization mode {localization}')
    unknown = set(disabled_stages) - set(OPTIONAL_STAGES)
    if unknown:
        raise ValueError(f'these stages can not be disabled: {sorted(unknown)}')

    stages = []
    for stage in STAGES:
        nodes = [node for node in NODES
                 if node.stage == stage and node.localization_mode in ('', localization)]
        if stage not in disabled_stages and nodes:
            stages.append((stage, nodes))
    return stages
