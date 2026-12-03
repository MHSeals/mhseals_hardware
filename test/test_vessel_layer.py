"""load_config's layers: defaults < the vessel profile's thrusters: < the operator file."""

import pytest


from mhseals_hardware import configuration, vessel
from mhseals_hardware.configuration import load_config, load_layers, update_config


def empty(tmp_path):
    """An operator file with no overrides."""
    (tmp_path / 'empty.yaml').write_text('{}\n')   # no operator overrides (an empty file is refused)
    return tmp_path / 'empty.yaml'


@pytest.fixture
def boat(tmp_path, monkeypatch):
    """A fleet profile and a vessel extending it; ``write(thrusters)`` sets the vessel's thrusters: text."""
    (tmp_path / 'roboboat').mkdir()
    (tmp_path / 'roboboat' / 'profile.yaml').write_text('hull: {shape: monohull}\n')
    (tmp_path / 'boat').mkdir()
    (tmp_path / 'boat' / 'network.env').write_text('')
    monkeypatch.setenv('ASTRO_NETWORK_ENV', str(tmp_path / 'boat' / 'network.env'))

    def write(thrusters, before=''):
        (tmp_path / 'boat' / 'profile.yaml').write_text(f'extends: roboboat\n{before}thrusters: {thrusters}\n')
    write('{reversed: [true, false, false, false]}')
    return write


def test_the_vessel_profile_sets_the_reversal(boat, tmp_path):
    config, source, profile = load_layers(empty(tmp_path))
    assert config['reversed'] == [True, False, False, False]
    # The driver's ready line names the layer that won and the profile, from the same read.
    assert source == f'vessel {(tmp_path / "boat").resolve()}' and profile == (tmp_path / 'boat').resolve()


def test_the_operator_file_wins_over_the_vessel(boat, tmp_path):
    operator = tmp_path / 'hardware.yaml'
    operator.write_text('reversed: [false, true, false, false]\n')
    config, source, _ = load_layers(operator)
    assert config['reversed'] == [False, True, False, False]
    assert source == str(operator)   # not the profile underneath


def test_without_a_vessel_env_the_defaults_stand(tmp_path):
    config, source, profile = load_layers(empty(tmp_path))
    assert config['reversed'] == [False] * 4 and source == 'defaults' and profile is None


def test_a_driver_load_warns_once_per_old_key(boat, tmp_path, monkeypatch):
    """The ready line's source comes from load_config's read, so each migration warns once."""
    operator = tmp_path / 'hardware.yaml'
    operator.write_text('pwm_channels: [0, 0, 0, 0]\ncontroller: {odom_topic: /odom/x}\n')
    warnings = []
    monkeypatch.setattr(configuration.log, 'warning', lambda *args: warnings.append(args))
    load_layers(operator)
    assert len(warnings) == 2


def test_a_typo_in_the_vessel_thrusters_fails(boat, tmp_path):
    boat('{reverse: [true, false, false, false]}')
    with pytest.raises(ValueError, match='reverse'):
        load_config(empty(tmp_path))


def test_a_vessel_channel_map_other_than_canonical_fails(boat, tmp_path):
    """The wiring is the pin map's thruster group: a vessel's old permutation refuses, never applies twice."""
    boat('{channel_map: [1, 3, 2, 4]}')
    with pytest.raises(ValueError, match='pin map'):
        load_config(empty(tmp_path))


def test_a_vessel_key_outside_the_wiring_fails(boat, tmp_path):
    boat('{estop_cuts_power: false}')
    with pytest.raises(ValueError, match='estop_cuts_power'):
        load_config(empty(tmp_path))


@pytest.mark.parametrize('before', ['lidar: {model: VLP16\n', 'thrusters: {reversed: [true, false, false, false]}\n'])
def test_an_unreadable_vessel_profile_refuses_instead_of_the_defaults(boat, tmp_path, before):
    """A syntax error elsewhere in the profile, or a duplicate thrusters:, never brings back the defaults."""
    boat('{reversed: [true, false, false, false]}', before)
    with pytest.raises(ValueError):
        load_config(empty(tmp_path))


def test_a_missing_vessel_file_refuses(boat, tmp_path, monkeypatch):
    (tmp_path / 'roboboat' / 'profile.yaml').unlink()
    with pytest.raises(ValueError, match='missing'):
        load_config(empty(tmp_path))
    monkeypatch.setenv('ASTRO_NETWORK_ENV', str(tmp_path / 'nowhere.env'))
    with pytest.raises(ValueError, match='missing'):
        load_config(empty(tmp_path))


def test_a_workspace_without_a_vessel_env_has_no_vessel(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_WS', str(tmp_path))
    assert load_config(empty(tmp_path))['reversed'] == [False] * 4


def test_a_symlinked_env_reads_the_vessel_it_points_at(boat, tmp_path, monkeypatch):
    (tmp_path / 'ws' / 'config').mkdir(parents=True)
    (tmp_path / 'ws' / 'config' / 'boat-network.env').symlink_to(tmp_path / 'boat' / 'network.env')
    monkeypatch.delenv('ASTRO_NETWORK_ENV')
    monkeypatch.setenv('ROS_WS', str(tmp_path / 'ws'))
    assert load_config(empty(tmp_path))['reversed'] == [True, False, False, False]
    assert vessel.directory() == (tmp_path / 'boat').resolve()   # the driver's ready line names the profile


def test_update_config_validates_over_the_vessel_layer(boat, tmp_path):
    update_config({'reverse_thrust_ratio': 0.8}, tmp_path / 'hardware.yaml')
    assert load_config(tmp_path / 'hardware.yaml')['reversed'] == [True, False, False, False]
    with pytest.raises(ValueError):
        update_config({'reversed': [True]}, tmp_path / 'hardware.yaml')


def test_a_vessel_profile_edit_is_seen_by_the_next_load(boat, tmp_path):
    """Bench check step 6 fixes the profile's value; a long-lived process sees it on its next load."""
    assert load_config(empty(tmp_path))['reversed'] == [True, False, False, False]
    boat('{reversed: [false, false, false, true]}')
    assert load_config(empty(tmp_path))['reversed'] == [False, False, False, True]


def test_a_vessel_profile_naming_pins_points_at_the_pin_map(boat, tmp_path):
    boat('{pwm_channels: [0, 1, 0, 0], mosfet_line: 3}')
    with pytest.raises(ValueError, match='pins.yaml'):
        load_config(empty(tmp_path))
