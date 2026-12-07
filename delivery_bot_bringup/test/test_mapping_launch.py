import importlib.util
from pathlib import Path

from launch import LaunchContext
import pytest


@pytest.mark.parametrize(('mapping', 'expected_mode', 'enabled'), [
    ('true', 'local', True), ('full', 'full', True), ('false', 'local', False),
])
def test_mapping_launch_modes(monkeypatch, mapping, expected_mode, enabled):
    path = Path(__file__).resolve().parent.parent / 'launch' / 'stack.launch.py'
    spec = importlib.util.spec_from_file_location('stack_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    captured = {}

    def start(stages, _index, params, _viz):
        captured['stages'] = stages
        captured['params'] = params
        return []

    monkeypatch.setattr(module, '_start_stage', start)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda _: '/tmp/bringup')
    context = LaunchContext()
    context.launch_configurations.update({'sim': 'false', 'map': '', 'localization': 'mcl', 'viz': 'false',
                                          'perception': 'true', 'mapping': mapping, 'planning': 'true',
                                          'executive': 'true'})
    module._stack(context)
    assert ('mapping' in [name for name, _ in captured['stages']]) == enabled
    assert captured['params'][-1]['mapping'] == expected_mode
