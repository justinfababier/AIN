import pytest
import numpy as np
from unittest.mock import MagicMock
import sys
import os
from typing import List
from pyproj import Geod

sys.path.append(r"C:\Users\justi\Files\Documents\AIN\Python_Code")
import MM

@pytest.fixture
def mm_component(monkeypatch):
    """Fixture that returns a MM component with RTMaps mocks patched in."""
    # Patch RTMaps base_component.BaseComponent init
    monkeypatch.setattr(MM, "BaseComponent", object)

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
    mm = MM.rtmaps_python()

    # Initialize attributes normally set in Birth()
    mm.lat_inp_ts = None
    mm.lon_inp_ts = None
    mm.matched_id = None
    mm.matched_lane = None
    mm.intersections = None
    mm.gnss_path = None
    mm.gnss_heading = 0.0
    mm.best_lateral_dist = float("inf")
    mm.geod = Geod(ellps="WGS84")
    mm.best_match_prev = None
    mm.matched_time = 0
    mm.t_0_prev = 0.0

    # Fake inputs/outputs dictionary
    mm.inputs = {
        "longitude_gnss": DummyInput(-117.3381457),
        "latitude_gnss": DummyInput(33.9757505),
        "t_0": DummyInput(34567),
        "num_Intersections": DummyInput(1),
        "Intersection_1_ID_MAP": DummyInput(1002.0),
        "Intersection_1_longitude_refPoint": DummyInput(-1173399063),
        "Intersection_1_latitude_refPoint": DummyInput(339756910),
        "Intersection_1_Lane_1_ID": DummyInput(1),
        "Intersection_1_Lane_1_directionalUse": DummyInput(10.0),
        "Intersection_1_Lane_1_num_nodes": DummyInput(4),
        "Intersection_1_Lane_1_signalGroup_1": DummyInput(1),
        "Intersection_1_Lane_1_Node_1_delta_Lon": DummyInput(-1173396957),
        "Intersection_1_Lane_1_Node_1_delta_Lat": DummyInput(339757438),
        "Intersection_1_Lane_1_Node_2_delta_Lon": DummyInput(-1173392196),
        "Intersection_1_Lane_1_Node_2_delta_Lat": DummyInput(339757416),
        "Intersection_1_Lane_1_Node_3_delta_Lon": DummyInput(-1173389018),
        "Intersection_1_Lane_1_Node_3_delta_Lat": DummyInput(339757471),
        "Intersection_1_Lane_1_Node_4_delta_Lon": DummyInput(-1173386457),
        "Intersection_1_Lane_1_Node_4_delta_Lat": DummyInput(339757505),
    }

    mm.outputs = {
        "distance_to_arrival": DummyOutput(),
        "distance_to_stopbar": DummyOutput(),
        "Lane_ID_matched": DummyOutput(),
        "Intersection_ID_MAP_matched": DummyOutput(),
        "signalGroup_1_matched": DummyOutput(),
    }

    # Initialize properties
    mm.properties = {
        "STOPBAR_OFFSET": DummyType(),
        "HEADING_THRESHOLD": DummyType(),
    }

    mm.properties["STOPBAR_OFFSET"].data = 5.25
    mm.properties["HEADING_THRESHOLD"].data = 15.0

    return mm

def test_birth_initializes(mm_component):
    mm = mm_component
    mm.Birth()
    assert mm.gnss_heading == 0.0
    assert mm.gnss_path is None
    assert mm.best_match_prev is None
    assert mm.matched_time == 0

def test_check_latlon_timestamps_valid(mm_component):
    mm = mm_component
    mm.Birth()
    mm.inputs["latitude_gnss"].ioelt.ts = 1000
    mm.inputs["longitude_gnss"].ioelt.ts = 1010  # within sync window
    assert mm.check_latlon_timestamps()
    print(f"test_check_latlon_timestamps_valid: {mm.check_latlon_timestamps()}")

def test_check_latlon_timestamps_out_of_sync(mm_component):
    mm = mm_component
    mm.Birth()
    mm.inputs["latitude_gnss"].ioelt.ts = 0
    mm.inputs["longitude_gnss"].ioelt.ts = 1000000  # too far apart
    assert not mm.check_latlon_timestamps()
    print(f"test_check_latlon_timestamps_out_of_sync: {mm.check_latlon_timestamps()}")

def test_store_lane_data_converts_nodes(mm_component):
    mm = mm_component
    lane_data = mm.store_lane_data(1)
    assert "node_list" in lane_data
    assert lane_data["node_count"] == len(lane_data["node_list"])
    # Values should be scaled down by 1e-7
    lon, lat = lane_data["node_list"][0]
    assert abs(lon) < 200 and abs(lat) < 90  # should look like degrees
    print(f"test_store_lane_data_converts_nodes: lon, lat == {lon, lat}")

def test_split_to_segments(mm_component):
    mm = mm_component
    coords = np.array([[0.0, 0.0], [1.0, 1.0], [2.0, 2.0]])
    segments = mm.split_to_segments(coords)
    assert len(segments) == 2
    assert segments[0].shape == (2, 2)
    print(f"test_split_to_segments: len(segments) == {len(segments)}")
    print(f"test_split_to_segments: segments[0].shape == {segments[0].shape}")

def test_lateral_distance_to_lane(mm_component):
    mm = mm_component
    pt = np.array([-117.3381457, 33.9757505])
    line = np.array([
        [-117.3399, 33.9756],
        [-117.3386, 33.9759],
    ])
    dist = mm.lateral_distance_to_lane(pt, line)
    assert dist >= 0.0
    print(f"test_lateral_distance_to_lane: dist == {dist}")

def test_geodesic_distance(mm_component):
    mm = mm_component
    d = mm.geodesic_distance(-117.338, 33.975, -117.339, 33.976)
    assert d > 0
    print(f"test_geodesic_distance: d == {d}")

def test_lane_score_prioritizes_small_values(mm_component):
    mm = mm_component
    s1 = mm.lane_score(1.0, 5.0)
    s2 = mm.lane_score(4.0, 30.0)
    assert s1 < s2
    print(f"test_lane_score_prioritizes_small_values: {s1} < {s2}")

def test_compute_stopbar_distances_along_lane(mm_component):
    mm = mm_component
    line = np.array([
        [-117.3399, 33.9756],
        [-117.3386, 33.9759],
    ])
    pt = np.array([-117.3390, 33.9757])
    dta, dts = mm.compute_stopbar_distances(line, pt)
    assert isinstance(dta, float)
    assert isinstance(dts, float)
    print(f"test_compute_stopbar_distances_along_lane: dta == {dta}")
    print(f"test_compute_stopbar_distances_along_lane: dts == {dts}")

def test_calculate_distance_to_arrival(mm_component):
    mm = mm_component
    line = np.array([
        [-117.3399, 33.9756],
        [-117.3386, 33.9759],
    ])
    pt = np.array([-117.3390, 33.9757])
    d = mm.calculate_distance_to_arrival(line, pt, 5.0)
    assert isinstance(d, float)
    print(f"isinstance(d, float) == {isinstance(d, float)}")

def test_calculate_threshold_stopbar(mm_component):
    mm = mm_component
    line = np.array([
        [-117.3399, 33.9756],
        [-117.3386, 33.9759],
    ])
    stopbar_pt = mm.calculate_threshold_stopbar(line, 5.0)
    assert stopbar_pt.shape == (2,)
    print(f"test_calculate_threshold_stopbar: stopbar_pt.shape == {stopbar_pt.shape}")

def test_bearing_deg(mm_component):
    mm = mm_component
    h = mm.bearing_deg(-117.338, 33.975, -117.339, 33.976)
    assert 0.0 <= h < 360.0
    print(f"test_bearing_deg: 0.0 <= {h} < 360.0")

def test_heading_filter_accepts_similar_heading(mm_component):
    mm = mm_component
    line = np.array([[-117.3399, 33.9756], [-117.3386, 33.9759]])
    result = mm.lane_heading_filter(line, gnss_heading=90.0, threshold=180.0)
    assert result
    print(f"test_heading_filter_accepts_similar_heading: {result}")
