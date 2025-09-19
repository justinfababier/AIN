import pytest
import numpy as np
from unittest.mock import MagicMock
import sys
import os

sys.path.append(r"C:\Users\justi\Files\Documents\AIN\Python_Code")
import DM

@pytest.fixture
def dm_component(monkeypatch):
    """Fixture that returns a DM component with RTMaps mocks patched in."""
    # Patch RTMaps base_component.BaseComponent init
    monkeypatch.setattr(DM, "BaseComponent", object)

    # Patch rtmaps types
    class DummyType:
        def __init__(self):
            self.data = 0.0

    class DummyInput:
        def __init__(self, data=None, buffer_size=0, ts=None):
            self.ioelt = MagicMock()
            self.ioelt.data = data
            self.ioelt.buffer_size = buffer_size
            self.ioelt.ts = ts
            self.ioelt.toi = 0

    class DummyOutput:
        def __init__(self):
            self._last = None
        
        def write(self, value):
            self._last = value

    # Instantiate component
    dm = DM.rtmaps_python()

    # Initialize attributes normally set in Birth()
    dm.vc_ts_prev = None
    dm.d_0_ts_prev = None
    dm.precomputed_velocity_profile = None
    dm.profile_start_time = None
    dm.profile_end_time = None
    dm.scenario_n = None
    dm.dt = 0.1                   # Time step for compute_velocity_profile
    dm.cumulative_delta = 0.0
    dm.engage_signal = 0
    dm.dta_prev = None
    dm.v_c_prev = None            # Needed for validate_inputs

    # Fake inputs/outputs dictionary
    dm.inputs = {
        "activate_ain": DummyInput(1),
        "d_0": DummyInput(100.0),
        "v_c": DummyInput(30.0),  # km/h
        "t_0": DummyInput(1_000_000),
        "g_e_curr": DummyInput(50.0),
        "g_s_next": DummyInput(60.0),
        "g_e_next": DummyInput(80.0),
    }

    dm.outputs = {
        "v_t_kmh": DummyOutput(),
        "v_t_mph": DummyOutput(),
        "scenario_n": DummyOutput(),
        "engage_signal": DummyOutput(),
    }

    # Patch save_profile_to_file to avoid filesystem writes
    monkeypatch.setattr(dm, "save_profile_to_file", lambda *a, **kw: None)

    # Initialize properties
    dm.properties = {
        "a_max": DummyType(),
        "d_max": DummyType(),
        "jerk_max": DummyType(),
        "v_coast": DummyType(),
        "delta_threshold": DummyType(),
        "disengage_signal_threshold": DummyType(),
    }

    dm.properties["a_max"].data = 2.85
    dm.properties["d_max"].data = 2.85
    dm.properties["jerk_max"].data = 4.75
    dm.properties["v_coast"].data = 0.65 * DM.VELOCITY_LIMIT_KMH
    dm.properties["delta_threshold"].data = 1000.0
    dm.properties["disengage_signal_threshold"].data = -40.0

    return dm

def test_unit_conversions(dm_component):
    dm = dm_component
    assert np.isclose(dm.kmph_to_mps(36.0), 10.0)  # 36 km/h == 10 m/s
    assert np.isclose(dm.mps_to_kmph(10.0), 36.0)
    assert np.isclose(dm.kmph_to_mph(16.09344), 10.0, atol=1e-3)
    print(f"test_unit_conversions: kmph_to_mps(36.0) == {dm.kmph_to_mps(36.0)}")
    print(f"test_unit_conversions: mps_to_kmph(10.0) == {dm.mps_to_kmph(10.0)}")
    print(f"test_unit_conversions: kmph_to_mph(16.09344) == {dm.kmph_to_mph(16.09344)}")

def test_validate_inputs_good(dm_component):
    dm = dm_component
    ok = dm.validate_inputs(100.0, 30.0, 1.0, 50.0, 60.0, 80.0)
    assert ok is True
    print(f"test_validate_inputs_good: velocity == {ok}")

def test_validate_inputs_bad_speed(dm_component):
    dm = dm_component
    too_fast = DM.VELOCITY_LIMIT_KMH + 50
    ok = dm.validate_inputs(100.0, too_fast, 1.0, 50.0, 60.0, 80.0)
    assert ok is False
    assert dm.outputs["engage_signal"]._last == 0
    print(f"test_validate_inputs_bad_speed: velocity == {ok}")

def test_compute_velocity_profile_scenario(dm_component):
    dm = dm_component
    # Run compute_velocity_profile with valid data
    profile, t_start, t_end, scen = dm.compute_velocity_profile(t_0=1.0, d_0=200.0, v_c=30.0, g_e_curr=50.0, g_s_next=60.0, g_e_next=80.0)
    assert isinstance(profile, list)
    assert all(isinstance(t, float) and isinstance(v, float) for t, v in profile)
    assert scen in (1, 2, 3, 4)
    print(f"test_compute_velocity_profile_scenario: scen = {scen}")

def test_core_runs_and_outputs(dm_component):
    dm = dm_component
    dm.Birth()  # simulate initialization
    dm.Core()   # should compute and write outputs

    assert dm.outputs["v_t_kmh"]._last is not None
    assert dm.outputs["v_t_mph"]._last is not None
    assert dm.outputs["scenario_n"]._last in (1, 2, 3, 4)
    assert dm.outputs["engage_signal"]._last in (0, 1)
    print(f"test_core_runs_and_outputs: ")