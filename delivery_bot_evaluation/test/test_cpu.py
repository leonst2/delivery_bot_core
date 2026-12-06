import os

from delivery_bot_evaluation.cpu import cpu_seconds


def fake_process(proc, pid, args, utime, stime, comm='python3 (x)'):
    d = proc / str(pid)
    d.mkdir()
    (d / 'cmdline').write_bytes(b'\0'.join(a.encode() for a in args) + b'\0')
    rest = ['S'] + ['0'] * 10 + [str(utime), str(stime)] + ['0'] * 5
    (d / 'stat').write_text(f'{pid} ({comm}) ' + ' '.join(rest) + '\n')


def test_stack_nodes_are_found_by_executable_and_node_name(tmp_path):
    tick = os.sysconf('SC_CLK_TCK')
    fake_process(tmp_path, 10, ['/ws/install/delivery_bot_planner/lib/delivery_bot_planner/planner', '--ros-args'],
                 2 * tick, tick)
    fake_process(tmp_path, 11, ['/usr/bin/python3', '/ws/install/delivery_bot_localization/lib/'
                                'delivery_bot_localization/localization', '--ros-args', '-r',
                                '__node:=ground_truth_localization'], tick, 0)
    fake_process(tmp_path, 12, ['/usr/bin/bash'], 100 * tick, 0)
    (tmp_path / 'self').mkdir()
    assert cpu_seconds(tmp_path) == {'planner': 3.0, 'ground_truth_localization': 1.0}


def test_without_proc(tmp_path):
    assert cpu_seconds(tmp_path / 'missing') is None
