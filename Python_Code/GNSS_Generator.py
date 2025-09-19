import rtmaps.core as rt
import rtmaps.types
from rtmaps.base_component import BaseComponent
from pyproj import Geod
import numpy as np

class rtmaps_python(BaseComponent):
    """
    RTMaps component that:
    1) Receives a velocity input (v_c, km/h).
    2) Starts at a given GNSS coordinate.
    3) Moves westward along a constant latitude based on velocity and time step.
    4) Uses pyproj for accurate geographic distance calculations.
    5) Outputs updated longitude/latitude each Core() execution.
    """
    def __init__(self):
        BaseComponent.__init__(self)

    def Dynamic(self):
        # Inputs
        self.add_input("v_c", rtmaps.types.FLOAT64)  # km/h

        # Outputs
        self.add_output("longitude", rtmaps.types.FLOAT64)
        self.add_output("latitude", rtmaps.types.FLOAT64)

        # Properties
        self.add_property("v_c_initial", 48.0, rtmaps.types.FLOAT64)  # default km/h

    def Birth(self):
        # Start coordinate
        self.latitude = 33.9757505
        self.longitude = -117.3381457
        self.v_c = self.properties["v_c_initial"].data  # initial velocity
        self.dt = 0.1  # 10 Hz update

        # Geod object for WGS84 ellipsoid
        self.geod = Geod(ellps="WGS84")

        print("GNSS Generator initialized with pyproj for geodesic stepping.")

    def Core(self):
        # Velocity input handling
        if not self.inputs["v_c"].ioelt:
            v_c = self.v_c
        else:
            v_c = self.inputs["v_c"].ioelt.data
            self.v_c = v_c

        if self.v_c == 0:
            return

        # Convert to m/s
        v_c_ms = v_c * (1.0 / 3.6)

        # Step distance in meters
        step_m = v_c_ms * self.dt

        # Move westward (bearing 270°)
        new_lon, new_lat, _ = self.geod.fwd(self.longitude, self.latitude, 270.0, step_m)

        self.longitude = new_lon
        self.latitude = new_lat  # stays constant in this case

        # Output
        self.write("longitude", self.longitude)
        self.write("latitude", self.latitude)

    def Death(self):
        print("GNSS generator stopped.")