import rtmaps.core as rt
import rtmaps.types
from rtmaps.base_component import BaseComponent  # base class
import numpy as np
import json
import os

# Constants for conversion
VELOCITY_LIMIT_KMH = 88.5139 # Maximum operating speed for AIN, in km/h - Equivalent to 55 MPH

class rtmaps_python(BaseComponent):
    """
    RTMaps component that:
    1) Receives 7 inputs:
        - activate_ain: Flag to activate AIN (1 = active, 0 = inactive).
        - d_0: Route distance to the stop-bar (m).
        - v_c: Current vehicle velocity (km/h).
        - t_0: Current timestamp (micro-s).
        - g_e_curr: End time of the current green phase (s).
        - g_s_next: Start time of the next green phase (s).
        - g_e_next: End time of the next green phase (s).

    2) Computes an optimal target velocity profile such that:
         - Target speed never exceeds 55 mph (88.5 km/h).
         - Vehicle arrives during an available green window when possible.
         - If no feasible green is available, trajectory plans for a safe stop.

    3) Returns the computed trajectory and control signals:
        - v_t_kmh: Target velocity (km/h).
        - v_t_mph: Target velocity (mph).
        - scenario_n: Scenario index (1-4) representing chosen trajectory strategy.
        - engage_signal: ACC engagement flag (1 = engaged, 0 = disengaged).
    """

    def __init__(self):
        BaseComponent.__init__(self)

    def Dynamic(self):
        """
        Declare inputs, outputs, and properties.
        """
        # Inputs:
        self.add_input("activate_ain", rtmaps.types.UINTEGER8) # Flag from driver - 1 is active and 0 is inactive
        self.add_input("d_0", rtmaps.types.FLOAT64)         # Route distance to stop-bar (meters)
        self.add_input("v_c", rtmaps.types.FLOAT64)         # Instantaneous velocity at t_0 (kilometers-per-hour)
        self.add_input("t_0", rtmaps.types.INTEGER64)       # Current absolute time (microseconds)
        self.add_input("g_e_curr", rtmaps.types.FLOAT64)    # Estimated current green window end time
        self.add_input("g_s_next", rtmaps.types.FLOAT64)    # Estimated next green window start time
        self.add_input("g_e_next", rtmaps.types.FLOAT64)    # Estimated next green window end time

        # Output:
        self.add_output("v_t_kmh", rtmaps.types.FLOAT64)    # Recommended target velocity (kilometers-per-hour)
        self.add_output("v_t_mph", rtmaps.types.FLOAT64)    # Recommended target velocity (miles-per-hour)
        self.add_output("scenario_n", rtmaps.types.INTEGER64)  # Scenario result
        self.add_output("engage_signal", rtmaps.types.UINTEGER8) # Flag for ACC - 1 is engaged and 0 is not engaged

        # Properties:
        self.add_property("delta_threshold", 1000.0, rtmaps.types.FLOAT64)  # Maximum cumulative threshold for velocity inaccuries (km/h)
        self.add_property("a_max", (0.95 * 3.0), rtmaps.types.FLOAT64)      # Maximum acceleration (m/s²)
        self.add_property("d_max", (0.95 * 3.0), rtmaps.types.FLOAT64)      # Maximum deceleration (m/s²)
        self.add_property("jerk_max", (0.95 * 5.0), rtmaps.types.FLOAT64)   # Maximum deceleration (m/s³)
        self.add_property("v_coast", (0.65 * VELOCITY_LIMIT_KMH), rtmaps.types.FLOAT64) # km/h as defined
        self.add_property("disengage_signal_threshold", -40.0, rtmaps.types.FLOAT64)    # Route distance to disengage AIN (meters)

    def Birth(self):
        """
        Called once at the beginning of the component lifecycle.
        """
        print("Trajectory Generator Component Initialized.")
        self.vc_ts_prev = None
        self.d_0_ts_prev = None
        self.precomputed_velocity_profile = None
        self.profile_start_time = None
        self.profile_end_time = None
        self.scenario_n = None
        self.dt = 0.1  # 10 Hz update
        self.cumulative_delta = 0.0     # Cumulative error between current vehicle velocity & AIN target velocity
        self.engage_signal = 0          # AIN is initially disengaged
        self.dta_prev = None
        self.v_c_prev = None

    def Core(self):
        """
        Main logic executed when new data is available.
        """
        # Read inputs
        activate_ain = self.inputs["activate_ain"].ioelt.data
        d_0 = self.inputs["d_0"].ioelt.data
        v_c = self.inputs["v_c"].ioelt.data
        t_0 = round(float(self.inputs["t_0"].ioelt.data * 1e-6), 2)
        g_e_curr = self.inputs["g_e_curr"].ioelt.data
        g_s_next = self.inputs["g_s_next"].ioelt.data
        g_e_next = self.inputs["g_e_next"].ioelt.data

        # Check if AIN should be active or not
        if activate_ain == 1:
            # AIN switch is ON
            pass
        
        else:
            # AIN switch is OFF or input is missing
            return

        # Validate inputs
        if self.validate_inputs(d_0, v_c, t_0, g_e_curr, g_s_next, g_e_next) is True:
            # Inputs are valid - Code will proceed
            pass

        else:
            # Inputs are invalid - Return
            return

        # Generate velocity profile lookup table
        if self.precomputed_velocity_profile is None and d_0 >= 1.0 and v_c >= 1.0 :
            (self.precomputed_velocity_profile, 
             self.profile_start_time, 
             self.profile_end_time,
             self.scenario_n) = self.compute_velocity_profile(t_0, d_0, v_c, g_e_curr, g_s_next, g_e_next)

        elif self.precomputed_velocity_profile is None and d_0 < 1.0:
            return

        # Lookup velocity
        print(f"d_0: {d_0}, v_c: {v_c}")
        if t_0 <= self.profile_start_time:
            # Set target velocity to first entry in lookup table
            v_output = self.precomputed_velocity_profile[0][1]

        elif t_0 >= self.profile_end_time:
            # Set target velocity to final entry
            # By this time, AIN should've been disengaged in lookup table
            v_output = self.precomputed_velocity_profile[-1][1]
            self.reset()
            return

        else:
            # Set target velocity to entry at idx in lookup table
            idx = int((t_0 - self.profile_start_time) / self.dt)
            idx = min(idx, len(self.precomputed_velocity_profile) - 1)
            v_output = self.precomputed_velocity_profile[idx][1]

        # Error checking variables
        threshold = self.mps_to_kmph(self.properties["a_max"].data * self.dt)   # km/h
        delta_threshold = self.properties["delta_threshold"].data   # Adjust as needed for SIL/HIL/Competition
        delta = abs(v_output - v_c) # Error between computed target velocity and current velocity

        if delta > threshold:
            self.cumulative_delta += delta
            print(f"Cumulative delta: {self.cumulative_delta}")

        # If error threshold is met, then recompute the velocity profile; ideally, this should never occur
        if self.cumulative_delta > delta_threshold:
            if d_0 >= 1.0 and v_c >= 1.0:   # Only allow recomputation if d_0 and v_c are >= 1.0 meters and 1.0 km/h, respectively
                print(f"Velocity misalignment detected at t_0={t_0}: v_c={v_c:.2f} vs v_profile={v_output:.2f}, delta={self.cumulative_delta:.2f} km/h. Recomputing...")
                print("Cumulative velocity error exceeded. Recomputing profile.")

                (self.precomputed_velocity_profile, 
                self.profile_start_time, 
                self.profile_end_time,
                self.scenario_n) = self.compute_velocity_profile(t_0, d_0, v_c, g_e_curr, g_s_next, g_e_next)

                # Recompute output after new profile
                idx = 0
                v_output = self.precomputed_velocity_profile[idx][1]
                self.cumulative_delta = 0.0

            else:
                # Do nothing
                self.reset()
                return

        # Send flag status to ACC
        if d_0 >= self.properties["disengage_signal_threshold"].data:
            engage_signal = np.uint8(1)   # Tell ACC that AIN is engaged

        else:
            engage_signal = np.uint8(0)   # Tell ACC that AIN is not engaged
            self.cumulative_delta = 0.0   # Reset cumulative_delta to 0.0

        # Write to outputs
        self.outputs["v_t_kmh"].write(v_output)
        self.outputs["v_t_mph"].write(self.kmph_to_mph(v_output))  
        self.outputs["scenario_n"].write(self.scenario_n)
        self.outputs["engage_signal"].write(engage_signal)

    def Death(self):
        """
        Called once at the end of the component lifecycle.
        """
        print("Trajectory Generator Component Terminated.")

    def validate_inputs(self, d_0, v_c, t_0, g_e_curr, g_s_next, g_e_next):
        """
        Validate that all inputs are not None.
        """
        errors = []

        # Required input checks
        if d_0 is None: errors.append("Missing d_0 input")
        if v_c is None: errors.append("Missing v_c input")
        if t_0 is None: errors.append("Missing t_0 input")
        if g_e_curr is None: errors.append("Missing g_e_curr input")
        if g_s_next is None: errors.append("Missing g_s_next input")
        if g_e_next is None: errors.append("Missing g_e_next input")

        # Speed limit check only if v_c is valid
        if v_c is not None and v_c > VELOCITY_LIMIT_KMH:
            # AIN will not engage if the vehicle speed limit is higher than VELOCITY_LIMIT_KMH
            errors.append("Vehicle speed is higher than speed limit!")

        # if not self.check_vc_dta_timestamps():  # Cap 150 ms window for v_c and d_0 ts differences and 300 ms between current and last ts for both inputs
        #    return False

        if self.v_c_prev is not None and abs(self.v_c_prev - v_c) > self.mps_to_kmph(self.properties["a_max"].data):
            print("Velocity jump")
            self.reset()
            self.dta_prev = None
            self.v_c_prev = None 
            return False

        if errors:
            print("ERROR(s): " + "; ".join(errors))
            self.engage_signal = np.uint8(0)
            self.outputs["engage_signal"].write(self.engage_signal)
            return False  # Indicates validation failure

        self.v_c_prev = v_c
        self.dta_prev = d_0
        return True

    def reset(self):
        self.precomputed_velocity_profile = None
        self.profile_start_time = None
        self.profile_end_time = None
        self.scenario_n = None
        self.vc_ts_prev = None
        self.d_0_ts_prev = None
        print("Resetting DM")

    def _io_ts(self, inp) -> int:
        """Get timestamp in microseconds from an Input's ioelt (prefers .ts, else .time_us)."""
        io = inp.ioelt
        return round(io.ts)

    def check_vc_dta_timestamps(self, sync_tol_us: int = 150000, stale_tol_us: int = 300000) -> bool:
        """
        True  -> v_c and d_0 exist, each ts strictly increased vs last within stale_tol_us, and |Δts| <= sync_tol_us
        False -> otherwise (missing, stale, or not close enough)
        """
        # Get inputs safely
        v_c = self.inputs["v_c"]
        d_0 = self.inputs["d_0"]
        if not v_c or not d_0 or v_c.ioelt is None or d_0.ioelt is None:
            return False

        # Current timestamps
        t_v_c = self._io_ts(v_c)
        t_d_0 = self._io_ts(d_0)
        # print(f"t_vc: {t_v_c}, t_d0: {t_d_0}")

        # Must be close enough (loose sync window)
        if abs(t_v_c - t_d_0) > sync_tol_us:
            return False

        # Must be strictly increasing for BOTH signals
        last_v_c = self.vc_ts_prev
        last_d_0 = self.d_0_ts_prev

        if (last_v_c is not None and t_v_c < last_v_c) or (last_d_0 is not None and t_d_0 < last_d_0):
            return False
        elif (last_v_c is not None and (t_v_c - last_v_c) > stale_tol_us) or (last_d_0 is not None and (t_d_0 - last_d_0) > stale_tol_us):
            print("Dta jump")
            self.reset()
            return False
        elif t_v_c == last_v_c and last_d_0 == t_d_0:
            print("Simulation stalled ")
            return False

        # All good -> update remembered timestamps and allow processing
        self.vc_ts_prev = t_v_c
        self.d_0_ts_prev = t_d_0
        return True

    def f(self, t, v_c, v_h, v_d, m, n, t_1, d_0, t_2, t_3) -> float:
        """
        Scenario 2 target velocity calculations (piecewise function).
        """
        if 0.0 <= t <= (np.pi / (2.0 * m)):
            return v_h - v_d * np.cos(m * t)

        elif (np.pi / (2.0 * m)) <= t < t_1:
            return v_h - (m / n) * v_d * np.cos(n * (t + (np.pi / n) - t_1))

        elif t_1 <= t < (d_0 / v_h):
            return v_h + (m / n) * v_d

        elif (d_0 / v_h) <= t < t_2:
            return v_h - (m / n) * v_d * np.cos(n * (t + (3.0 * np.pi / (2.0 * n)) - t_2))

        elif t_2 <= t < t_3:
            return v_h - v_d * np.cos(m * (t - t_3))

        else:
            return v_c

    def g(self, t, v_c, v_h, v_d, m, n, g_s_next, t_1, t_4, t_5) -> float:
        """
        Scenario 3 target velocity function (piecewise function) - Unsimplified version.
        """
        if 0.0 <= t < (np.pi / (2.0 * m)):
            return v_h - v_d * np.cos(m * t)

        elif (np.pi / (2.0 * m)) <= t < t_1:
            return v_h - (v_d) * (m / n) * np.cos(n * (t + (np.pi / n) - t_1))

        elif t_1 <= t < g_s_next:
            return v_h + v_d * (m / n)

        elif g_s_next <= t < t_4:
            return v_h - v_d * (m / n) * np.cos(n * (t + (3.0 * np.pi) / (2.0 * n) - t_4))

        elif t_4 <= t < t_5:
            return v_h - v_d * np.cos(m * (t - t_5))

        else:
            return v_c

    def g_simplified(self, t, v_c, t_arr, g_next_s, t_5, m) -> float:
        """
        Scenario 3 target velocity function (piecewise function) - Simplified version.
        """
        if 0.0 <= t < t_arr:
            return v_c / 2.0 + (v_c / 2.0) * np.cos(m * t)

        elif t_arr <= t < g_next_s:
            return 0.0

        elif g_next_s <= t < t_5:
            return v_c / 2.0 + (v_c / 2.0) * np.cos(m * (t - t_5))

        else:
            return v_c

    def h(self, t, v_c, v_h, v_d, m, n, t_1, d_0, t_2, t_3) -> float:
        """
        Scenario 4 target velocity calculations (piecewise function).
        """
        if 0.0 <= t <= (np.pi / (2.0 * m)):
            return v_h - v_d * np.cos(m * t)

        elif (np.pi / (2.0 * m)) <= t < t_1:
            return v_h - (m / n) * v_d * np.cos(n * (t + (np.pi / n) - t_1))

        elif t_1 <= t < (d_0 / v_h):
            return v_h + (m / n) * v_d

        elif (d_0 / v_h) <= t < t_2:
            return v_h - (m / n) * v_d * np.cos(n * (t + (3.0 * np.pi / (2.0 * n)) - t_2))

        elif t_2 <= t < t_3:
            return v_h - v_d * np.cos(m * (t - t_3))

        else:
            return v_c

    def calculate_scen2_t_arr(self, t_e, t_cr, gamma, t_0) -> float:
        """
        Calculate t_arr for Scenario 2 based on the intersection between [t_e, t_cr] and gamma intervals.
        """
        intersections = []

        for interval in gamma:
            if len(interval) == 2:
                start, end = interval
                overlap_start = max(t_e + t_0, start)
                overlap_end = min(t_cr + t_0, end)

                if overlap_start < overlap_end:
                    intersections.append(overlap_start)

        return min(intersections) if intersections else None

    def calculate_scen4_t_arr(self, t_l, t_cr, gamma, t_0) -> float:
        """
        Calculate t_arr for Scenario 4 based on the intersection between [t_l, t_cr] and gamma intervals.
        """
        intersections = []

        for interval in gamma:
            if len(interval) == 2:
                start, end = interval
                overlap_start = max(t_cr + t_0, start)
                overlap_end = min(t_l + t_0, end)
                print(f"overlap start: {overlap_start}, overlap end: {overlap_end}, start: {start}, end: {end}")
                
                if overlap_start < overlap_end:
                    intersections.append(overlap_start)

        return min(intersections) if intersections else None

    def calculate_m_scen2and4(self, n, d_0, v_h) -> float:
        """
        Compute m for Scenarios 2 and 4.
        """
        pi_over_2 = np.pi / 2.0
        safe_eps = 1.0e-7  # small number to prevent divide by zero

        numerator_part1 = -pi_over_2 * n
        inside_sqrt = (pi_over_2 * n)**2.0 - 4.0 * n**2.0 * ((pi_over_2 - 1.0) - (d_0 / v_h) * n)

        if inside_sqrt < 0.0:
            sqrt_term = 0.0

        else:
            sqrt_term = np.sqrt(inside_sqrt)

        numerator = numerator_part1 - sqrt_term
        denominator = 2.0 * ((pi_over_2 - 1.0) - (d_0 / v_h) * n)

        if abs(denominator) < safe_eps:
            m = 1.0e6

        else:
            m = numerator / denominator

        return m

    def calculate_n_scen2and4(self, a_max, d_max, jerk_max, v_d, v_h, d_0) -> float:
        """
        Compute n for Scenarios 2 and 4.
        """
        valid_n_candidates = []

        if abs(v_d) > 1.0e-6:
            n_acc = a_max / abs(v_d)
            n_dec = d_max / abs(v_d)
            n_jerk = (jerk_max / abs(v_d))**0.5
            valid_n_candidates.extend([n_acc, n_dec, n_jerk])

        if abs(v_h) > 1.0e-6 and abs(d_0) > 1.0e-6:
            n_lower_bound = ((np.pi / 2) - 1) * (v_h / d_0)

        else:
            n_lower_bound = 0.01

        # Final value is the maximum n that is >= n_lower_bound and satisfies all upper bounds
        n = max(min(valid_n_candidates), n_lower_bound)

        return n

    def calculate_m_scen3(self, d_0, v_h) -> float:
        """
        Compute m for Scenario 3.
        """
        m = v_h / d_0 * np.pi
        return m

    def calculate_n_scen3(self, d_0, v_h) -> float:
        """
        Compute n for Scenarios 3.
        """
        n = v_h / d_0 * np.pi
        return n

    def kmph_to_mps(self, v_kmph) -> float:
        """
        Convert velocity to meters-per-second, from kilometers-per-hour.
        """
        return v_kmph * (1.0 / 3.6)

    def mps_to_kmph(self, v_mps) -> float:
        """
        Convert velocity to kilometers-per-hour, from meters-per-second.
        """
        return v_mps * 3.6

    def kmph_to_mph(self, v_kmph) -> float:
        """
        Convert velocity to miles-per-hour, from kilometers-per-hour.
        """
        return v_kmph / 1.609344

    def compute_velocity_profile(self, t_0, d_0, v_c, g_e_curr, g_s_next, g_e_next):
        """
        Computes a velocity profile for the vehicle.
        """
        profile = []
        # Define additional parameters
        a_max = self.properties["a_max"].data       # Maximum acceleration in m/s²
        d_max = self.properties["d_max"].data       # Maximum deceleration in m/s²
        jerk_max = self.properties["jerk_max"].data # Maximum jerk in m/s³
        v_limit = VELOCITY_LIMIT_KMH                # Velocity limit in km/h (35mph) 
        v_coast = self.properties["v_coast"].data   # Coasting velocity in km/h

        # Convert velocity from km/h to m/s for calculations:
        v_c_ms = self.kmph_to_mps(v_c)          # Current velocity in m/s
        v_limit_ms = self.kmph_to_mps(v_limit)  # Velocity limit in m/s
        v_coast_ms = self.kmph_to_mps(v_coast)  # Coasting velocity in mph

        # Small positive number to prevent sqrt of zero/negative
        eps = 1.0e-7

        # Prevent division by zero
        if v_c_ms == 0.0:
            v_c_ms = eps

        # Obtain critical time
        term1p = (2.0 * a_max) / max(v_limit_ms - v_c_ms, eps)
        term2p = np.sqrt((2.0 * jerk_max) / max(v_limit_ms - v_c_ms, eps))
        term1q = (2.0 * a_max) / max(v_c_ms - v_coast_ms, eps)
        term2q = np.sqrt((2.0 * jerk_max) / max(v_c_ms - v_coast_ms, eps))

        # Parameters p and q
        p = min(term1p, term2p)
        q = min(term1q, term2q)

        t_cr = d_0 / v_c_ms  # Cruise time-to-arrival
        t_e = ((d_0 - v_c_ms * np.pi / (2.0 * p)) / v_limit_ms) + (np.pi / (2.0 * p))   # Earliest time-to-arrival
        t_l = ((d_0 - v_c_ms * np.pi / (2.0 * q)) / v_coast_ms) + (np.pi / (2.0 * q))   # Latest time-to-arrival without any stop
        print(f"Calculated d_0={d_0}, t_e={t_e + t_0}, t_l={t_l + t_0}, t_0={t_0}, t_cr={t_cr + t_0}")

        if g_e_curr == -1:
            # Case 1: No current green phase
            gamma_intervals = ((g_s_next, g_e_next),)

        else:
            # Case 2: Current green phase exists
            gamma_intervals = ((t_0, g_e_curr), (g_s_next, g_e_next))

        # Identify scenario
        scenario, scenario_n = self.identify_scenario(t_0, gamma_intervals, t_cr, t_e, t_l)

        if scenario == "Scenario 1":
            """
            Scenario 1 target velocity calculations.
            """
            t_end = t_0 + (100.0 / v_c_ms)
            for t in np.arange(t_0, t_end + self.dt, self.dt):
                v_target = v_c_ms
                if v_target >= v_limit_ms:
                    v_target = v_limit_ms

                v_target_ms = self.mps_to_kmph(v_target)
                profile.append((t, v_target_ms))

        elif scenario == "Scenario 2" or scenario == "Scenario 4":
            """
            Scenario 2 and Scenario 4 target velocity calculations.
            """
            if scenario == "Scenario 2":
                t_arr = self.calculate_scen2_t_arr(t_e, t_cr, gamma_intervals, t_0)

            elif scenario == "Scenario 4":
                t_arr = self.calculate_scen4_t_arr(t_l, t_cr, gamma_intervals, t_0)

            # Target average velocity given average target arrival time, t_arr
            v_h = d_0 / t_arr   # Target average velocity (m/s)
            v_d = v_h - v_c_ms  # Velocity difference (m/s)

            # Parameters 'm' and 'n' for Scenarios 2 and 4
            n = self.calculate_n_scen2and4(a_max, d_max, jerk_max, v_d, v_h, d_0)
            m = self.calculate_m_scen2and4(n, d_0, v_h)

            # Times used for function f(t|v_c, v_h)
            t_1 = (np.pi / (2.0 * m)) + (np.pi / (2.0 * n))
            t_2 = (d_0 / v_h) + (np.pi / (2.0 * n))
            t_3 = (d_0 / v_h) + (np.pi / (2.0 * m)) + (np.pi / (2.0 * n))
            t_end = t_0 + t_3 + self.dt

            for t in np.arange(t_0, t_end, self.dt):
                if scenario == "Scenario 2":
                    v_target = self.f(t - t_0, v_c_ms, v_h, v_d, m, n, t_1, d_0, t_2, t_3)
                    if v_target >= v_limit_ms:
                        v_target = v_limit_ms

                elif scenario == "Scenario 4":
                    v_target = self.h(t - t_0, v_c_ms, v_h, v_d, m, n, t_1, d_0, t_2, t_3)   

                v_target_ms = self.mps_to_kmph(v_target)
                profile.append((t, v_target_ms))

        elif scenario == "Scenario 3":
            """
            Scenario 3 target velocity calculations.
            """
            # Define target acceleration parameters.
            # Assume the target velocity after acceleration is half of v_c_ms.
            # In GlidePath research paper, t_arr is incorrectly set to g_s_next. This was corrected with Professor Wu. Set t_arr to d_0 / v_h.
            v_h = v_c_ms / 2.0
            t_arr = d_0 / v_h

            # Compute acceleration profile parameters for Scenario 3 using helper functions:
            n = self.calculate_n_scen3(d_0, v_h)
            m = self.calculate_m_scen3(d_0, v_h)

            # Define additional timing parameters for the acceleration phase.
            t_1 = (np.pi / (2.0 * m)) + (np.pi / (2.0 * n))
            t_4 = g_s_next + (np.pi / (2.0 * n))
            t_5 = t_4 + (np.pi / (m * 2.0))
            t_end = t_0 + t_5 + self.dt
            v_d = v_h - v_c_ms  # Velocity difference (m/s)

            for t in np.arange(t_0, t_end, self.dt):
                v_target = self.g(t - t_0, v_c_ms, v_h, v_d, m, n, g_s_next - t_0, t_1, t_4, t_5)
                if v_target >= v_limit_ms:
                    v_target = v_limit_ms

                v_target_ms = self.mps_to_kmph(v_target)
                profile.append((t, v_target_ms))

        self.save_profile_to_file(profile, scenario, t_0, g_e_curr, g_s_next, g_e_next, v_c)
        return profile, t_0, t_end, scenario_n

    def identify_scenario(self, t_0, gamma_intervals, t_cr, t_e, t_l):
        """
        Identify the scenario based on the current time, Gamma intervals, and thresholds.
        """
        # Scenario 1: Check if the cruise arrival time t_cr falls within any green windows.
        # If you maintain cruise speed, you will arrive while the light is green.
        print(f"Calculated start={gamma_intervals}")
        for interval in gamma_intervals:
            if len(interval) == 2:
                start, end = interval

                if start <= t_cr + t_0 < end:
                    print("Scenario 1 matched.")
                    return "Scenario 1", 1

        # Scenario 2: Check if the interval [t_e, t_cr] overlaps with any green windows.
        # You could arrive during a green light if you accelerate slightly.
        for interval in gamma_intervals:
            if len(interval) == 2:
                start, end = interval

                # Determine the intersection between [t_e, t_cr] and [start, end]
                if max(t_e + t_0, start) < min(t_cr + t_0, end):
                    print("Scenario 2 matched.")
                    return "Scenario 2", 2

        # Scenario 3: Check if there is no gamma overlap in the interval [t_cr, t_l].
        # Stopping is inevitable.
        overlap_found = False
        for interval in gamma_intervals:
            if len(interval) == 2:
                start, end = interval

                if max(t_cr + t_0, start) < min(t_l + t_0, end):
                    overlap_found = True
                    break

        if not overlap_found:
            print("Scenario 3 matched.")
            return "Scenario 3", 3

        # Default: Scenario 4 if none of the above conditions are met.
        # Possibly useful for Eco-Approach strategies (e.g., creeping forward or brief idling).
        print("Scenario 4 matched.")
        return "Scenario 4", 4

    def save_profile_to_file(self, profile, scenario, t_start, g_e_curr, g_s_next, g_e_next, v_c):
        """
        Save the computed velocity profile and parameters to a JSON file.
        The file is named with scenario, start time, and velocity for easy lookup.
        Used strictly for debugging.
        """
        # Create a directory if not exists
        # TODO: Update the directory below to where the profile should be saved
        save_dir = r"C:\Users\justi\Files\Documents\AIN\velocity_profile"
        os.makedirs(save_dir, exist_ok=True)

        # Format the filename
        filename = os.path.join(save_dir, f"profile_{scenario}_start_{float(t_start)}_vel_{round(v_c, 2)}.json")

        Base_parameter = [{"Current green window end": round(g_e_curr, 2), "Next green window start": round(g_s_next, 2), "Next green window end": round(g_e_next), "Current Velocity:": f"{round(v_c, 2)} km/h"}]

        # Convert the profile into a simple list
        profile_list = [{"time": round(t, 2), "velocity_kmh": round(v, 2)} for (t, v) in profile]

        # Save to JSON
        with open(filename, "w") as f:
            json.dump({
                "parameters": Base_parameter,
                "profile": profile_list
            }, f, indent = 4)

        print(f"[Profile Saved] {filename}")
