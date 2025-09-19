import pytest
import numpy as np
from unittest.mock import MagicMock
import sys
import os

sys.path.append(r"C:\Users\justi\Files\Documents\AIN\Python_Code")
import GWE

@pytest.fixture
def gwe_component(monkeypatch):
    """Fixture that returns a GWE component with RTMaps mocks patched in."""
    # Patch RTMaps base_component.BaseComponent init
    monkeypatch.setattr(GWE, "BaseComponent", object)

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
    gwe = GWE.rtmaps_python()

    # Initialize attributes set in Birth()
    gwe.last_spat_t_0 = None
    gwe.cached_schedule = None  # tuple (g_s_next, g_e_next, g_e_curr)
    gwe.g_e_curr = None
    gwe.g_s_next = None 
    gwe.g_e_next = None
    gwe.intersection_id_key = None
    gwe.matched_movement = None

    # Fake inputs/outputs dictionary
    gwe.inputs = {
        "t_0": DummyInput(1_000_000),
        "Intersection_1_ID_SPAT": DummyInput(1002.0),
        "Intersection_1_MovementState_1_signalGroup": DummyInput(1.0),
        "Intersection_1_MovementState_1_has_movementEvent": DummyInput(1),
        "Intersection_1_MovementState_1_MovementEvent_eventState": DummyInput("protected-Movement-Allowed"),
        "Intersection_1_MovementState_1_eventStateLen": DummyInput(),
        "Intersection_1_MovementState_1_startTime": DummyInput(0.0),
        "Intersection_1_MovementState_1_minEndTime": DummyInput(82.0),
        "Intersection_1_MovementState_1_MovementEvent_likelyTime": DummyInput(82.0),
        "Intersection_1_MovementState_1_MovementEvent_maxEndTime": DummyInput(82.0),
        "Intersection_1_MovementState_1_MovementEvent_confidence": DummyInput(15.0),
        "Intersection_1_MovementState_1_MovementEvent_nextTime": DummyInput(0.0),
        "Intersection_ID_MAP_matched": DummyInput(1002.0),
        "signalGroup_1_matched": DummyInput(1.0),
    }

    gwe.outputs = {
        "g_e_curr": DummyOutput(),
        "g_s_next": DummyOutput(),
        "g_e_next": DummyOutput(),
        "state": DummyOutput(),
    }

    # Initialize properties
    gwe.properties = {
        # No declared properties for GWE.py
    }

    return gwe

def test_state_name_to_number_valid(gwe_component):
    assert gwe_component.state_name_to_number("stop-And-Remain") == 3.0
    assert gwe_component.state_name_to_number("protected-Movement-Allowed") == 6.0
    assert gwe_component.state_name_to_number(["permissive-clearance"]) == 7.0

def test_state_name_to_number_invalid(gwe_component):
    assert gwe_component.state_name_to_number("not-a-state") == -1.0
    assert gwe_component.state_name_to_number([]) == -1.0
    assert gwe_component.state_name_to_number(123) == -1.0

@pytest.mark.parametrize("state, expected", [
    (2.0, ("red", True)),     # RED
    (8.0, ("yellow", True)),  # YELLOW
    (5.0, ("green", True)),   # GREEN
    (0.0, ("invalid", False)) # Invalid
])

def test_estimate_green_window_from_countdown(gwe_component, state, expected):
    t_0 = 10.0
    countdown = 50
    tick_dur = 0.1
    result = gwe_component.estimate_green_window_from_countdown(
        t_0, state, countdown, tick_duration=tick_dur, next_green_duration=20
    )

    g_s_next, g_e_next, g_e_curr = result

    if expected[1]:  # valid
        assert all(val is not None for val in result)
    
    else:  # invalid
        assert result == (None, None, None)

def test_match_intersection_success(gwe_component):
    assert gwe_component.match_intersection() is True
    assert gwe_component.intersection_id_key == 1

def test_match_signal_group_success(gwe_component):
    gwe_component.intersection_id_key = 1
    assert gwe_component.match_signal_group() is True
    assert gwe_component.matched_movement == 1

def test_core_writes_outputs(gwe_component):
    gwe = gwe_component
    gwe.match_intersection()  # prepare
    gwe.match_signal_group()
    gwe.inputs["t_0"].ioelt = MagicMock()
    gwe.inputs["t_0"].ioelt.data = 10000000  # 10 sec in microseconds

    gwe.Core()

    assert gwe.outputs["state"]._last in (4.0, 5.0, 6.0)
    assert gwe.outputs["g_s_next"]._last is not None
    assert gwe.outputs["g_e_next"]._last is not None
