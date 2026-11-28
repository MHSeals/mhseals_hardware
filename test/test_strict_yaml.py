"""Operator YAML is parsed strictly: duplicate/merge/recursive input is refused."""
from mhseals_hardware.configuration import load_config, update_config

import pytest

BAD = {
    'duplicate': 'command_timeout: 0.3\ncommand_timeout: 0.4\n',
    'duplicate-nested': 'controller:\n  kp: [1, 1, 1]\n  kp: [2, 2, 2]\n',
    'duplicate-mux': 'command_mux:\n  ramp: 0.9\n  ramp: 0.8\n',
    'merge': 'command_mux:\n  <<: {ramp: 0.9}\n',
    'recursive': 'command_mux:\n  modes: &x [*x]\n',
    'alias': 'controller:\n  kp: &g [1, 1, 1]\n  ki: *g\n',
    'nan': 'command_timeout: .nan\n',
    'unknown': 'mosfet_lien: 3\n',
    'syntax': 'command_timeout: [\n',
}


@pytest.mark.parametrize('name', BAD)
def test_load_config_refuses_with_value_error(tmp_path, name):
    path = tmp_path / 'hardware.yaml'
    path.write_text(BAD[name])
    with pytest.raises(ValueError):
        load_config(path)
    with pytest.raises(ValueError):
        update_config({'command_timeout': 0.2}, path)
    assert path.read_text() == BAD[name]  # a refused file is never rewritten


def test_duplicate_error_is_located(tmp_path):
    path = tmp_path / 'hardware.yaml'
    path.write_text(BAD['duplicate'])
    with pytest.raises(ValueError, match=r'hardware\.yaml:2: duplicate key.*hardware\.yaml:1'):
        load_config(path)


def test_valid_file_still_loads_and_an_empty_mapping_is_no_overrides(tmp_path):
    path = tmp_path / 'hardware.yaml'
    path.write_text('command_timeout: 1\ncontroller:\n  kp: [1, 1, 1]\n')
    config = load_config(path)
    assert config['command_timeout'] == 1.0 and type(config['command_timeout']) is float
    assert config['controller']['kp'] == [1, 1, 1]
    path.write_text('{}\n')
    assert load_config(path) == load_defaults_merged()


def load_defaults_merged():
    from mhseals_hardware.configuration import _merge_overrides
    return _merge_overrides({})


def test_unknown_key_keeps_wording_and_origin(tmp_path):
    path = tmp_path / 'hardware.yaml'
    path.write_text('no_such_setting: 1\n')
    wording = r'unknown hardware settings: \[.no_such_setting.\] at .*hardware\.yaml'
    with pytest.raises(ValueError, match=wording):
        load_config(path)
