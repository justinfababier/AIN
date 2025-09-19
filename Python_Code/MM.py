import rtmaps.core as rt
import rtmaps.types
from rtmaps.base_component import BaseComponent
import numpy as np
from typing import List
from pyproj import Geod

# Constants for conversion
VELOCITY_LIMIT_KMH = 88.5139 # Maximum operating speed for AIN, in km/h - Equivalent to 55 MPH

class rtmaps_python(BaseComponent):
    """
    RTMaps component that:
    1) Receives inputs:
       - longitude_gnss: FLOAT64 representing the longitude of the GNSS point (longitude)
       - latitude_gnss: FLOAT64 representing the latitude of the GNSS point (latitude)
       - Intersection_{i}_longitude_refPoint: FLOAT64 representing the intersection reference point (longitude, in 1/10th microdegrees)
       - Intersection_{i}_latitude_refPoint: FLOAT64 representing the intersection reference point (latitude, in 1/10th microdegrees)
       - Intersection_{i}_Lane_{lane_num}_ID: FLOAT64 representing the intersecion lane ID
       - Intersection_{i}_Lane_{lane_num}_directionalUse: FLOAT64 for directional use
       - Intersection_{i}_Lane_{lane_num}_num_nodes: INTEGER64 representing the number of nodes in a lane
       - Intersection_{i}_Lane_{lane_num}_Node_{node_num}_delta_Lon: FLOAT64 representing the longitudinal coordinate of Lane X's start node (longitude, in 1/10th microdegrees)
       - Intersection_{i}_Lane_{lane_num}_Node_{node_num}_delta_Lat: FLOAT64 representing the latitudinal coordinate of Lane X's start node (latitude, in 1/10th microdegrees)
    
    3) Performs heading-based map matching.
    
    4) Outputs the 'distance to arrival' (meters) from the current GNSS point to the end of the matched link.
    """

    def __init__(self):
        BaseComponent.__init__(self)

    def Dynamic(self):
        # Add inputs
        # Vehicle GNSS inputs
        self.add_input("longitude_gnss", rtmaps.types.FLOAT64)
        self.add_input("latitude_gnss", rtmaps.types.FLOAT64)
        self.add_input("t_0", rtmaps.types.INTEGER64)       # Current absolute time (microseconds)

        # Number of intersections
        self.add_input("num_Intersections", rtmaps.types.INTEGER64)

        # Intersection inputs (consider up to 1 intersections)
        self.add_input(f"Intersection_1_ID_MAP", rtmaps.types.FLOAT64)
        self.add_input(f"Intersection_1_longitude_refPoint", rtmaps.types.FLOAT64)
        self.add_input(f"Intersection_1_latitude_refPoint", rtmaps.types.FLOAT64)
        for lane_num in range(1, 7):
            self.add_input(f"Intersection_1_Lane_{lane_num}_ID", rtmaps.types.FLOAT64)
            self.add_input(f"Intersection_1_Lane_{lane_num}_directionalUse", rtmaps.types.FLOAT64)
            self.add_input(f"Intersection_1_Lane_{lane_num}_num_nodes", rtmaps.types.INTEGER64)
            self.add_input(f"Intersection_1_Lane_{lane_num}_signalGroup_1", rtmaps.types.FLOAT64)
            for node_num in range(1, 5):
                self.add_input(f"Intersection_1_Lane_{lane_num}_Node_{node_num}_delta_Lon", rtmaps.types.FLOAT64)
                self.add_input(f"Intersection_1_Lane_{lane_num}_Node_{node_num}_delta_Lat", rtmaps.types.FLOAT64)

        # Outputs
        self.add_output("distance_to_arrival", rtmaps.types.FLOAT64)    # Distance-to-arrival from stopbar (threshold applied) – passed to DM.py
        self.add_output("distance_to_stopbar", rtmaps.types.FLOAT64)    # Distance-to-arrival from MAP-defined stopbar location – debugging purposes only
        self.add_output("Lane_ID_matched", rtmaps.types.FLOAT64)        # Lane ID of matched lane - passed to GWE.py
        self.add_output("Intersection_ID_MAP_matched", rtmaps.types.FLOAT64)    # Intersection ID of the matched intersection – passed to GWE.py
        self.add_output("signalGroup_1_matched", rtmaps.types.FLOAT64)  # Matched signal group (specifically index 1 in MAP) of lane – passed to GWE.py

        # Property
        self.add_property("STOPBAR_OFFSET", (3.75 + 1.5), rtmaps.types.FLOAT64) # Offset of vehicle antenna (~3.75 meters) + 1.5 meters offset to stopbar locations
        self.add_property("HEADING_THRESHOLD", 15.0, rtmaps.types.FLOAT64)      # Heading threshold for headingFilter() 

    def Birth(self):
        self.lat_inp_ts = None
        self.lon_inp_ts = None
        self.matched_id = None
        self.matched_lane = None
        self.intersections = None
        self.gnss_path = None
        self.gnss_heading = 0.0
        self.best_lateral_dist = float("inf")
        self.geod = Geod(ellps="WGS84")
        self.best_match_prev = None
        self.matched_time = 0
        self.t_0_prev = 0.0

    def Core(self):
        # Validate inputs
        if not self.check_latlon_timestamps():  # cap 150 ms window for lat lon ts differences and 300 ms between current and last ts for both inputs
            return

        # Current GNSS point
        latitude_gnss = self.inputs["latitude_gnss"].ioelt.data
        longitude_gnss = self.inputs["longitude_gnss"].ioelt.data
        gnss_point = np.array([longitude_gnss, latitude_gnss])
        t_0 = round(float(self.inputs["t_0"].ioelt.data * 1e-6), 2)
        
        if self.gnss_path is None:
            # Initialize as 2D array with shape (1,2)
            self.gnss_path = np.array([gnss_point])
            self.t_0_prev = t_0
            return
        
        # jump = self.gnss_jumpcheck(gnss_point, t_0)

        # if jump == -1:
        #     print(f"[MM] GNSS is unconsistent → reinit")
        #     self.reinitialize()
        #     return
        
        else:
            # Append in the front as a new row
            self.gnss_path = np.vstack([gnss_point, self.gnss_path])

            # Keep only the 4 most recent rows
            self.gnss_path = self.gnss_path[:4]

        if self.intersections is None:
            self.intersections = {}
            self.store_intersection_data()
            print(self.intersections)
        
        intersection_id = self.inputs["Intersection_1_ID_MAP"].ioelt.data
        if intersection_id not in self.intersections:
            self.store_intersection_data()

        best_match = None
        min_distance = float("inf")
        self.best_lateral_dist = float("inf")
        DISTANCE_THRESHOLD_POS = 100.0
        best_lat = float("inf")  # per-frame
        best_dta = float("inf")  # per-frame
        LATERAL_EPS = 0.25  # meters, tie tolerance; tune 0.15 to 0.5

        if self.matched_lane is not None and self.matched_id is not None:
            # Same intersection and same lane -> still write outputs
            self.best_match_prev['distance_to_arrival'], self.best_match_prev['distance_to_stopbar'] = self.compute_stopbar_distances(self.best_match_prev['lane_list'], gnss_point)
            self.write_outputs(self.best_match_prev)
            if self.best_match_prev['distance_to_stopbar'] < -50.0:
                self.reinitialize()

            return

        if self.matched_lane is None:
            self.matched_id = None
            # Iterate over lanes in intersections
            for intersection_id, data in self.intersections.items():
                for lane in data["lanes"]:
                    node_list = lane["nodes"]["node_list"]

                    # Filter for ingress lanes and valid geometry
                    if lane["directionalUse"] != 10.0 or len(node_list) < 2:
                        continue

                    # Apply heading filter
                    if not self.map_matcher(lane):
                        # Skip lanes that don't align with vehicle heading
                        continue

                    # Create list of nodes
                    line_coords = np.array(node_list)  # shape (N, 2), each row = [lon, lat]

                    try:
                        distance_to_arrival, distance_to_stopbar = self.compute_stopbar_distances(line_coords, gnss_point) 
                    
                    except Exception as e:
                        continue

                    lat = self.lateral_distance_to_lane(gnss_point, line_coords)
                    #print(f"lane  {lane['lane_id']}: lateral_distance: {lat}, dta: {dta} ")

                    if not 0.0 <= distance_to_arrival <= DISTANCE_THRESHOLD_POS:
                        continue

                    if (lat < best_lat - LATERAL_EPS) or (abs(lat - best_lat) <= LATERAL_EPS and distance_to_arrival < best_dta):
                        best_lat = lat
                        best_dta = distance_to_arrival
                        best_match = {
                            "intersection_id": intersection_id,
                            "lane_id": lane["lane_id"],
                            "signalGroup": lane.get("signalGroup", -1.0),
                            "distance_to_arrival": distance_to_arrival, # Used for computation - passed to DM.py
                            "distance_to_stopbar": distance_to_stopbar, # Exists for debugging purposes only
                            "lane_list": line_coords,
                        }

        if best_match is None:
            # No match found
            self.matched_id = None
            self.matched_lane = None
            return  # Keep previous behavior: do not write outputs

        if self.matched_id is None:
            # First-time match
            if self.matched_time == 0:
                self.best_match_prev = best_match
                self.matched_time += 1
                return

            elif self.matched_time < 4:
                if best_match["intersection_id"] == self.best_match_prev["intersection_id"] and best_match["lane_id"] == self.best_match_prev["lane_id"] and best_match["distance_to_arrival"] < self.best_match_prev["distance_to_arrival"]:
                    self.matched_time += 1
                    print(f"Matched with lane {best_match['lane_id']} for the {self.matched_time} time!")
                    self.best_match_prev = best_match
                    return

                else:
                    self.matched_time = 1
                    self.best_match_prev = best_match
                    return

            else:
                self.matched_time = 0                 
                self.matched_id = best_match['intersection_id']
                self.matched_lane = best_match['lane_id']
                print(f"matched_lane: {self.matched_lane}")
                self.write_outputs(best_match)
                return

        # Lane changed within the same intersection TODO:Update later
        if self.matched_lane != self.best_match_prev['lane_id']:
            print(f"[MapMatcher] Lane changed: {best_match['lane_id']} in Intersection {best_match['intersection_id']}")
            self.matched_lane = best_match["lane_id"]
            self.write_outputs(best_match)
            return

    def Death(self):
        print("Passing through Death()")

    def _io_ts(self, inp) -> int:
        """Get timestamp in microseconds from an Input's ioelt (prefers .ts, else .time_us)."""
        io = inp.ioelt
        return round(io.ts)

    def check_latlon_timestamps(self, sync_tol_us: int = 150000, stale_tol_us: int = 300000) -> bool:
        """
        True  -> lat & lon exist, each ts strictly increased vs last within stale_tol_us, and |Δts| <= sync_tol_us
        False -> otherwise (missing, stale, or not close enough)
        """
        # Get inputs safely
        lat_inp = self.inputs["latitude_gnss"]
        lon_inp = self.inputs["longitude_gnss"]
        if lat_inp.ioelt is None or lon_inp.ioelt is None:
            return False

        # Current timestamps
        t_lat = self._io_ts(lat_inp)
        t_lon = self._io_ts(lon_inp)

        # Must be close enough (loose sync window)
        if abs(t_lat - t_lon) > sync_tol_us:
            return False

        # Must be strictly increasing for BOTH signals
        last_lat = self.lat_inp_ts
        last_lon = self.lon_inp_ts
        if (last_lat is not None and t_lat < last_lat) or (last_lon is not None and t_lon < last_lon):
            return False
        
        elif (last_lat is not None and (t_lat - last_lat) > stale_tol_us) or (last_lon is not None and (t_lon - last_lon) > stale_tol_us):
            self.reinitialize()
            return False

        # All good -> update remembered timestamps and allow processing
        self.lat_inp_ts = t_lat
        self.lon_inp_ts = t_lon

        return True

    def write_outputs(self, match):
        """
        Writes the selected intersection and lane information to RTMaps outputs:
        - Matched intersection ID
        - Matched lane ID
        - Matched signal group
        - Distance to arrival (IMPORTANT: THIS IS PASSED TO DM.py)
        - Distance to stopbar (IMPORTANT: DO NOT PASS TO DM.py)
        """
        self.outputs["Intersection_ID_MAP_matched"].write(match["intersection_id"])
        self.outputs["Lane_ID_matched"].write(match["lane_id"])
        self.outputs["signalGroup_1_matched"].write(match["signalGroup"])
        self.outputs["distance_to_arrival"].write(match["distance_to_arrival"])
        self.outputs["distance_to_stopbar"].write(match["distance_to_stopbar"])

    def reinitialize(self):
        print(f"Reinitializing MM !!!")
        self.lat_inp_ts = None
        self.lon_inp_ts = None
        self.matched_id = None
        self.matched_lane = None
        self.gnss_path = None
        self.gnss_heading = 0.0
        self.best_lateral_dist = float("inf")
        self.best_match_prev = None
        self.matched_time = 0

    def gnss_jumpcheck(self, new_pt: np.ndarray, t_0: float) -> float:
        """
        True  -> jump (implied speed > speed limit)
        False -> normal
        Updates last point/time only when NOT a jump.
        """
        # 100 mph -> m/s
        VELOCITY_LIMIT_MPS = VELOCITY_LIMIT_KMH / 3.6  # m/s
        # print(f"t_0: {t_0}, t_0_prev: {self.t_0_prev}")

        dt = float(t_0 - self.t_0_prev)
        if dt <= 0.0:
            # bad/duplicate time; accept and advance
            return 0

        lon0, lat0 = map(float, self.gnss_path[0])
        lon1, lat1 = map(float, new_pt)
        _, _, dist_m = self.geod.inv(lon0, lat0, lon1, lat1)  # WGS84 geodesic
        speed_mps = dist_m / dt
        # print(f"dt: {dt}s, dist_m: {dist_m}, mps = {speed_mps}, limit = {VELOCITY_LIMIT_MPS}")

        delta = VELOCITY_LIMIT_MPS - speed_mps
        if delta >= 0.0:
            self.t_0_prev = t_0
            return 0
        
        else:
            print(f"dt: {dt}s, dist_m: {dist_m}, mps = {speed_mps}, limit = {VELOCITY_LIMIT_MPS}")
            return -1

    def store_intersection_data(self):
        intersection_ID = self.inputs[f"Intersection_1_ID_MAP"].ioelt.data
        latitude_refPoint = self.inputs[f"Intersection_1_latitude_refPoint"].ioelt.data
        longitude_refPoint = self.inputs[f"Intersection_1_longitude_refPoint"].ioelt.data

        intersection_curr = {
            "refPoint": {"lat": latitude_refPoint, "lon": longitude_refPoint},
            "lanes": [],
        }

        lane_num = 1
        while True:
            try:
                lane_id_input = f"Intersection_1_Lane_{lane_num}_ID"

                if self.inputs[lane_id_input].ioelt.data == -1.0:
                    break

                lane_id = self.inputs[lane_id_input].ioelt.data
                lane_data = self.store_lane_data(lane_num)

                # Convert node_list to NumPy array
                lane_data["node_list"] = np.array(lane_data["node_list"])

                # Create segments
                lane_data["segments"] = self.split_to_segments(lane_data["node_list"])
                directional_key = f"Intersection_1_Lane_{lane_num}_directionalUse"
                signal_group_input = f"Intersection_1_Lane_{lane_num}_signalGroup_1"
                signal_group_value = self.inputs[signal_group_input].ioelt.data

                intersection_curr["lanes"].append({
                    "lane_id": lane_id,
                    "directionalUse": self.inputs[directional_key].ioelt.data,
                    "signalGroup": signal_group_value,
                    "nodes": lane_data
                })

                lane_num += 1

            except (KeyError, AttributeError):
                break

        self.intersections[intersection_ID] = intersection_curr
        print(f"[MapMatcher] Stored MAP for Intersection {intersection_ID}")

    def store_lane_data(self, lane_number: int) -> dict:
        """
        Reads all nodes for a given lane of an intersection, converts from 1/10 microdegrees to decimal degrees, and returns them as an ordered list with the node count.
        """
        lane_nodes = []
        node_count = 1

        while True:
            try:
                dx = float(self.inputs[f"Intersection_1_Lane_{lane_number}_Node_{node_count}_delta_Lon"].ioelt.data)
                dy = float(self.inputs[f"Intersection_1_Lane_{lane_number}_Node_{node_count}_delta_Lat"].ioelt.data)
                
                if dx is None or dx == -1 or dy is None or dy == -1:
                    break

                lon = dx * 1.0e-7
                lat = dy * 1.0e-7
                lane_nodes.append((lon, lat))
                node_count += 1

            except (KeyError, AttributeError):
                break

        return {
            "node_count": len(lane_nodes),
            "node_list": lane_nodes
        }
    
    def lane_score(self, lateral_distance: float, heading_diff: float, max_lat=5.0, max_heading = 45.0) -> float:
        """
        Computes a normalized weighted score for a lane:
        - lateral_distance: perpendicular distance from GNSS point to lane (meters)
        - heading_diff: absolute angular difference (degrees) between vehicle heading and lane heading
        Returns a score: smaller is better.
        """
        # Normalize metrics to [0,1]
        lat_norm = min(lateral_distance / max_lat, 1.0)
        heading_norm = min(heading_diff / max_heading, 1.0)

        # Weighted sum
        score = 1.0 * lat_norm + 1.0 * heading_norm
        
        return score
    
    def lateral_distance_to_lane(self, gnss_pt: np.ndarray, lane_coords: np.ndarray) -> float:
        """
        Compute minimum geodesic distance from GNSS point to lane polyline.
        
        Parameters:
            gnss_pt : array-like [lon, lat]
            lane_coords : list of (lon, lat) tuples
        
        Returns:
            float : distance in meters
        """
        min_dist = float("inf")
        lon0, lat0 = gnss_pt

        for i in range(len(lane_coords) - 1):
            lon1, lat1 = lane_coords[i]
            lon2, lat2 = lane_coords[i + 1]

            # Compute forward and back azimuths + distance
            # Project GNSS onto the segment in Euclidean 2D approx for parameter t
            # Approximate using geod.inv distances
            _, _, seg_length = self.geod.inv(lon1, lat1, lon2, lat2)
            _, _, dist1 = self.geod.inv(lon1, lat1, lon0, lat0)
            _, _, dist2 = self.geod.inv(lon2, lat2, lon0, lat0)

            # Law of cosines on sphere approximation:
            # Compute along-track distance t
            if seg_length == 0:
                d = dist1  # degenerate segment

            else:
                # Projection factor t along segment
                t = (dist1**2 + seg_length**2 - dist2**2) / (2 * seg_length**2)
                
                if t < 0:
                    d = dist1  # before start

                elif t > 1:
                    d = dist2  # after end

                else:
                    # Perpendicular distance using Heron’s formula
                    s = (dist1 + dist2 + seg_length) / 2
                    area = np.sqrt(max(s * (s-dist1) * (s-dist2) * (s-seg_length), 0))
                    d = 2 * area / seg_length

            if d < min_dist:
                min_dist = d

        return min_dist

    def geodesic_distance(self, lon1, lat1, lon2, lat2) -> float:
        """
        Returns geodesic distance in meters between two lat/lon points using pyproj.Geod
        """
        _, _, distance = self.geod.inv(lon1, lat1, lon2, lat2)

        return distance

    def compute_stopbar_distances(self, line_coords: np.ndarray, gnss_point: np.ndarray) -> tuple[float, float]:
        """
        Compute the vehicle's distance-to-arrival and distance-to-stopbar relative to a lane polyline.

        This function projects the GNSS position of the ego vehicle onto the lane
        polyline vector and calculates how far the vehicle is from the stopbar,
        accounting for a configured stopbar offset.

        Note: 'distance-to-arrival' will be sent to DM.py; distance_to_stopbar is for debugging purposes only.

        Parameters:
            line_coords : np.ndarray of shape (N,2), lane polyline [(lon, lat), ...]
            gnss_point : np.ndarray of shape (2,) Ego vehicle GNSS position as (lon, lat).

        Returns:
            tuple[float, float] | None
                (distance_to_arrival, distance_to_stopbar), both in meters
                Returns None if invalid lane or vehicle lies before lane start
        """

        start_node = np.array(line_coords[-1])  # Ingress start node
        end_node = np.array(line_coords[0])     # Stopbar end node

        vec_lane = end_node - start_node        # Lane vector
        vec_gnss = gnss_point - start_node      # Ego vehicle vector
        lane_length_squared = np.dot(vec_lane, vec_lane)
        
        if lane_length_squared == 0:
            print("Invalid lane, 1 node")
            return  # Invalid lane, 1 node

        proj = np.dot(vec_lane, vec_gnss) / lane_length_squared

        if proj < 0.0:
            # Before MAP-defined lane
            # Don't conduct any distance computations
            pass

        elif 0.0 <= proj <= 1.0:
            # Along MAP-defined lane
            distance_to_arrival = self.calculate_distance_to_arrival(line_coords, gnss_point, self.properties["STOPBAR_OFFSET"].data)
            distance_to_stopbar = self.calculate_distance_to_arrival(line_coords, gnss_point, 0.0)

        elif proj > 1.0:
            # Past stopbar: negative distance using geodesic direct distance
            stopbar_pt = self.calculate_threshold_stopbar(line_coords, self.properties["STOPBAR_OFFSET"].data)
            dta_direct_distance = self.geodesic_distance(gnss_point[0], gnss_point[1], stopbar_pt[0], stopbar_pt[1])
            dts_direct_distance = self.geodesic_distance(gnss_point[0], gnss_point[1], end_node[0], end_node[1])
            distance_to_arrival = -abs(dta_direct_distance)
            distance_to_stopbar = -abs(dts_direct_distance)

        return distance_to_arrival, distance_to_stopbar

    def calculate_distance_to_arrival(self, line_coords: np.ndarray, current_gnss_point: np.ndarray, STOPBAR_OFFSET: float) -> float:
        """
        Calculate distance-to-arrival to stopbar (with offset applied)

        Parameters:
            line_coords : np.ndarray of shape (N,2), lane polyline [(lon, lat), ...]
            current_gnss_point : dict with 'lon' and 'lat'
            STOPBAR_OFFSET : float, meters

        Returns:
            float : distance to arrival (meters)
        """
        gnss_lat = current_gnss_point[1]
        gnss_lon = current_gnss_point[0]
        stopbar_offset = STOPBAR_OFFSET

        # print(f"{gnss_lat}, {gnss_lon}, {stopbar_offset}")

        # Compute distances along segments and total geodesic lengths
        cumulative_length = 0.0
        min_distance = float("inf")
        distance_along_line_to_projection = 0.0

        # Iterate over each segment in the lane polyline
        for i in range(len(line_coords) - 1):
            lon1, lat1 = line_coords[i]
            lon2, lat2 = line_coords[i + 1]

            # Segment length
            _, _, seg_length = self.geod.inv(lon1, lat1, lon2, lat2)

            # Distance from GNSS to segment endpoints
            _, _, dist1 = self.geod.inv(lon1, lat1, gnss_lon, gnss_lat)
            _, _, dist2 = self.geod.inv(lon2, lat2, gnss_lon, gnss_lat)

            # Projection factor along the segment
            if seg_length == 0:
                t = 0
                d = dist1

            else:
                t = (dist1**2 + seg_length**2 - dist2**2) / (2 * seg_length**2)
                if t < 0:
                    # Projection is exactly at segment start
                    d = dist1

                elif t > 1:
                    # Projection is exactly at segment end
                    d = dist2

                else:
                    # Project is between segment start & segment end
                    # Perpendicular distance using Heron's formula
                    s = (dist1 + dist2 + seg_length) / 2
                    area = np.sqrt(max(s * (s-dist1) * (s-dist2) * (s-seg_length), 0))
                    d = 2 * area / seg_length

            # Update minimum distance and cumulative length
            if d < min_distance:
                min_distance = d
                # distance along line to projection
                distance_along_line_to_projection = cumulative_length + t * seg_length

            cumulative_length += seg_length

        # Apply stopbar offset
        distance_along_line_to_projection -= stopbar_offset

        # Compute direct geodesic distance to stopbar (first node)
        stopbar_lon, stopbar_lat = line_coords[0]
        direct_distance = self.geodesic_distance(gnss_lon, gnss_lat, stopbar_lon, stopbar_lat)

        # If projected point is behind stopbar, return negative direct distance
        if distance_along_line_to_projection <= -stopbar_offset:
            return -abs(direct_distance)

        else:
            return distance_along_line_to_projection

    def calculate_threshold_stopbar(self, line_coords: np.ndarray, STOPBAR_OFFSET: float) -> np.ndarray:
        """
        Compute the stopbar point along the lane with offset applied.

        Parameters:
            line_coords : np.ndarray of shape (N,2), lane polyline [(lon, lat), ...]
            STOPBAR_OFFSET : float, meters from stopbar towards start

        Returns:
            np.ndarray : [lon, lat] coordinates of the stopbar threshold
        """
        remaining_offset = STOPBAR_OFFSET

        # Iterate from stopbar node (first node) along the lane segments
        for i in range(len(line_coords) - 1):
            lon1, lat1 = line_coords[i]
            lon2, lat2 = line_coords[i + 1]

            # Segment length in meters
            _, _, seg_length = self.geod.inv(lon1, lat1, lon2, lat2)

            if seg_length >= remaining_offset:
                # Use geod.fwd to move along azimuth
                az12, _, _ = self.geod.inv(lon1, lat1, lon2, lat2)
                lon_stop, lat_stop, _ = self.geod.fwd(lon1, lat1, az12, remaining_offset)

                return np.array([lon_stop, lat_stop])

            remaining_offset -= seg_length

        # If offset exceeds total length, return last node
        return line_coords[-1]

    def split_to_segments(self, line_coords: np.ndarray) -> list:
        """
        Splits a polyline into individual 2-point segments.
        Each segment is returned as a 2x2 NumPy array: [[lon1, lat1], [lon2, lat2]].

        Parameters:
            line_coords : np.ndarray of shape (N,2), lane polyline [(lon, lat), ...]

        Returns:
            List of np.ndarray, each of shape (2,2)
        """
        segments = []
        for i in range(len(line_coords) - 1):
            segment = np.array([line_coords[i], line_coords[i + 1]])
            segments.append(segment)

        return segments

    def map_matcher(self, road_link: dict) -> bool:
        """
        Checks if the GNSS point aligns with a road link based on heading:
        - Computes vehicle heading from previous to current GNSS point.
        - Tests each lane segment using a +/- 45° heading filter.
        - Updates internal heading and previous point.
        - Returns True if any segment matches the vehicle's heading.
        """
        segments = road_link['nodes']['segments']
        gnss_heading_curr = self.compute_smoothed_heading()

        match_found = any(self.lane_heading_filter(segment, gnss_heading_curr, self.properties["HEADING_THRESHOLD"].data) for segment in segments)

        self.gnss_heading = gnss_heading_curr

        return match_found

    def compute_smoothed_heading(self,
                                 max_pairs: int = 4,
                                 weight_mode: str = "distance",  # "equal" | "distance" | "recency"
                                 ema_alpha: float | None = 0.2) -> float:
        """
        Compute a smoothed heading from self.gnss_path (Nx2, rows [lon, lat], newest first).

        - Uses up to `max_pairs` successive pairs: (pt0->pt1), (pt1->pt2), ...
        - Combines headings with a circular mean using weights per `weight_mode`.
        - If ema_alpha is set, blends result with previous heading.
        - Falls back to self.gnss_heading (or 0.0) if not enough points.
        """
        if len(self.gnss_path) < 2:
            return self.gnss_heading

        K = min(max_pairs, len(self.gnss_path) - 1)
        headings, weights = [], []

        for k in range(K):
            lonA, latA = map(float, self.gnss_path[k])      # newer
            lonB, latB = map(float, self.gnss_path[k + 1])  # older
            h = self.bearing_deg(lonB, latB, lonA, latA)

            if weight_mode == "distance":
                # use distance as weight
                dlon = (lonA - lonB) * (np.pi / 180)
                dlat = (latA - latB) * (np.pi / 180)
                w = float(np.hypot(dlon, dlat))
            
            elif weight_mode == "recency":
                w = float(K - k)
            
            else:
                w = 1.0

            headings.append(h)
            weights.append(w)

        if not headings:
            return self.gnss_heading

        # Circular mean
        sum_x, sum_y = 0.0, 0.0
        for h, w in zip(headings, weights):
            rad = np.radians(h)
            sum_x += w * np.cos(rad)
            sum_y += w * np.sin(rad)

        smoothed = (np.degrees(np.atan2(sum_y, sum_x)) + 360.0) % 360.0

        return smoothed
    
    def lane_heading_filter(self, line_coords: np.ndarray, gnss_heading: float, threshold: float) -> bool:
        """
        Checks if a lane segment's heading aligns with the vehicle's GNSS heading.

        Parameters:
            line_coords : np.ndarray of shape (N,2), lane polyline [(lon, lat), ...]
            gnss_heading : float, vehicle heading in degrees
            threshold : float, max allowed heading difference in degrees

        Returns:
            bool : True if lane heading aligns with GNSS heading
        """
        # Start and end nodes
        lon0, lat0 = line_coords[-1]  # ingress start node
        lon1, lat1 = line_coords[0]   # stopbar end node

        # Compute heading of the lane segment
        link_heading = self.bearing_deg(lon0, lat0, lon1, lat1)

        # Smallest angular difference
        diff = abs(link_heading - gnss_heading)
        diff = min(diff, 360.0 - diff)

        return diff <= threshold

    def bearing_deg(self, lon1: float, lat1: float, lon2: float, lat2: float) -> float:
        """
        Forward azimuth (bearing) from (lon1, lat1) -> (lon2, lat2) in degrees [0, 360).
        Falls back to last known heading if points are identical.
        """
        if np.isclose(lon1, lon2) and np.isclose(lat1, lat2):
            return self.gnss_heading

        az12, _, _ = self.geod.inv(lon1, lat1, lon2, lat2)
        return (az12 + 360) % 360
