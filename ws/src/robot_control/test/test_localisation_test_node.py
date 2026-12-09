import pytest
import rclpy
import yaml

from localisation.frames import load_arena_frame
from robot_control.localisation_test import LocalisationTest, wall_grid


def _node(tmp_path, *params):
    args = ['--ros-args', '-p', f'log_dir:={tmp_path}', '-p', 'view_port:=0']
    for p in params:
        args += ['-p', p]
    rclpy.init(args=args)
    return LocalisationTest()


def _close(node):
    node.finish(interrupted=True)
    node.stop()
    node.destroy_node()
    rclpy.shutdown()


# A dry run never creates a /cmd_vel publisher, whatever it computes
def test_dry_run_has_no_cmd_vel_publisher(tmp_path):
    node = _node(tmp_path)
    try:
        assert node.pub is None
        for _ in range(5):
            node.tick()
        assert node.count_publishers('/cmd_vel') == 0
        assert node.state.phase == 'WAITING'
    finally:
        _close(node)


def test_motion_publisher_and_logs(tmp_path):
    node = _node(tmp_path, 'enable_motion:=true', 'stop_after:=staging', 'run_id:=unit')
    try:
        assert node.pub is not None
        node.tick()
    finally:
        _close(node)
    run = tmp_path / 'unit'
    summary = yaml.safe_load((run / 'summary.yaml').read_text())
    assert summary['enable_motion'] and summary['interrupted']
    assert summary['phase'] == 'WAITING' and summary['max_commanded_speed_m_s'] == 0.0
    assert (run / 'ticks.csv').read_text().count('\n') >= 2
    assert 'staging' in (run / 'waypoints.csv').read_text()
    assert [w['name'] for w in yaml.safe_load((run / 'run.yaml').read_text())['route']] == \
        ['start', 'staging']


# The arena walls sent to driver_view lie on the walls
def test_wall_grid_on_walls():
    arena = load_arena_frame()
    grid = wall_grid(arena, res=0.02)
    half = arena.side_length_m / 2.0
    for i, j in grid['occupied']:
        x, y = (i + 0.5) * 0.02, (j + 0.5) * 0.02
        assert min(abs(abs(x) - half), abs(abs(y) - half)) <= 0.02
    assert len(grid['occupied']) == pytest.approx(4 * arena.side_length_m / 0.02, rel=0.05)
