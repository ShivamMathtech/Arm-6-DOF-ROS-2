from pathlib import Path

import yaml


def test_canonical_limits_have_six_complete_joints():
    package = Path(__file__).parents[1]
    limits = yaml.safe_load((package / 'config/joint_limits.yaml').read_text())['joint_limits']
    assert list(limits) == [f'joint_{index}' for index in range(1, 7)]
    for name, values in limits.items():
        assert values['min_position'] < values['max_position'], name
        assert values['max_velocity'] > 0.0, name
        assert values['max_acceleration'] > 0.0, name
        assert values['max_effort'] > 0.0, name


def test_xacro_has_all_joints_and_no_placeholders():
    package = Path(__file__).parents[1]
    text = '\n'.join(path.read_text() for path in (package / 'urdf').rglob('*.xacro'))
    for index in range(1, 7):
        assert f'joint_{index}' in text
    assert ('TO' + 'DO') not in text
