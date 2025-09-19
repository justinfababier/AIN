import rtmaps.core as rt
import rtmaps.types
from rtmaps.base_component import BaseComponent  # base class

class rtmaps_python(BaseComponent):
    """
    RTMaps component that estimates available green windows for a vehicle based on
    SPAT (Signal Phase and Timing) messages from connected intersections.

    1) Receives 13 inputs:
        - t_0 (INTEGER64): Current time instant (in microseconds).
        - Intersection_1_ID_SPAT (FLOAT64): ID of the first indexed intersection within the SPAT message.
        - Intersection_1_MovementState_1_signalGroup (FLOAT64): ID of the first indexed signal group within Intersection_1_ID_SPAT.
        - Intersection_1_MovementState_1_has_movementEvent (INTEGER32): Flag (1 if movementEvent exists, 0 otherwise).
        - Intersection_1_MovementState_1_eventState (TEXT_ASCII): Current phase state of the movement (e.g., stop, go, clearance).
        - Intersection_1_MovementState_1_eventStateLen (INTEGER64): Length of the eventState field. (UNUSED)
        - Intersection_1_MovementState_1_MovementEvent_startTime (FLOAT64): Scheduled start time of the current phase in the SPAT reference. (UNUSED)
        - Intersection_1_MovementState_1_MovementEvent_minEndTime (FLOAT64): Earliest possible end time for the current phase. (UNUSED)
        - Intersection_1_MovementState_1_MovementEvent_likelyTime (FLOAT64): Countdown ticks until the next phase change.
        - Intersection_1_MovementState_1_MovementEvent_maxEndTime (FLOAT64): Latest possible end time for the current phase. (UNUSED)
        - Intersection_1_MovementState_1_MovementEvent_confidence (FLOAT64): Confidence level in the predicted timing. (UNUSED)
        - Intersection_1_MovementState_1_MovementEvent_nextTime (FLOAT64): Scheduled start time of the next event after the current phase. (UNUSED)
        - current_state (FLOAT64): Encoded phase value (0-9) mapped from eventState.
        - countdown (FLOAT64): Number of ticks (≈500 per phase) representing time remaining in current state.

    2) Estimates the available green window(s) for the vehicle:
         - If Green at t0:  Γ = [t0, g_e_curr) ∪ [g_s_next, g_e_next)
         - If Yellow or Red at t0:  Γ = [g_s_next, g_e_next)

    3) Returns the estimated intervals as outputs:
         - g_e_curr: End time of the current green (if applicable).
         - g_s_next: Start time of the next green.
         - g_e_next: End time of the next green.
         - state: Encoded numeric phase value (0-9).
    """

    def __init__(self):
        BaseComponent.__init__(self)

    def Dynamic(self):
        """
        Declare inputs, outputs, and properties.
        """
        # Time input
        self.add_input("t_0", rtmaps.types.INTEGER64)

        # Intersection inputs (supporting up to 2 intersections, each with up to 2 movement states)
        for i in range(1, 2):
            self.add_input(f"Intersection_{i}_ID_SPAT", rtmaps.types.FLOAT64)
            self.add_input(f"Intersection_{i}_num_States", rtmaps.types.INTEGER64)
            for m in range(1, 2):  # Movement State 1
                self.add_input(f"Intersection_{i}_MovementState_{m}_signalGroup", rtmaps.types.FLOAT64)
                self.add_input(f"Intersection_{i}_MovementState_{m}_has_movementEvent", rtmaps.types.INTEGER32)
                self.add_input(f"Intersection_{i}_MovementState_{m}_MovementEvent_eventState", rtmaps.types.TEXT_ASCII)
                self.add_input(f"Intersection_{i}_MovementState_{m}_eventStateLen", rtmaps.types.INTEGER64)
                self.add_input(f"Intersection_{i}_MovementState_{m}_startTime", rtmaps.types.FLOAT64)
                self.add_input(f"Intersection_{i}_MovementState_{m}_minEndTime", rtmaps.types.FLOAT64)
                self.add_input(f"Intersection_{i}_MovementState_{m}_MovementEvent_likelyTime", rtmaps.types.FLOAT64)
                self.add_input(f"Intersection_{i}_MovementState_{m}_MovementEvent_maxEndTime", rtmaps.types.FLOAT64)
                self.add_input(f"Intersection_{i}_MovementState_{m}_MovementEvent_confidence", rtmaps.types.FLOAT64)
                self.add_input(f"Intersection_{i}_MovementState_{m}_MovementEvent_nextTime", rtmaps.types.FLOAT64)

        # Matched intersection from MM
        self.add_input("Intersection_ID_MAP_matched", rtmaps.types.FLOAT64)

        # signalGroup_1 ID
        self.add_input("signalGroup_1_matched", rtmaps.types.FLOAT64)

        # Outputs
        self.add_output("g_e_curr", rtmaps.types.FLOAT64)
        self.add_output("g_s_next", rtmaps.types.FLOAT64)
        self.add_output("g_e_next", rtmaps.types.FLOAT64)
        self.add_output("state", rtmaps.types.FLOAT64)

    def Birth(self):
        """
        Called once at the beginning.
        """
        # Cache to hold the schedule computed for the current SPAT message.
        self.last_spat_t_0 = None
        self.cached_schedule = None  # tuple (g_s_next, g_e_next, g_e_curr)
        self.g_e_curr = None
        self.g_s_next = None 
        self.g_e_next = None
        self.intersection_id_key = None
        self.matched_movement = None
        print("Green Window Estimator subsystem initialized.")
        
    def Core(self):
        """
        Called on every cycle (when new data is available).
        """
        # Read the latest data from inputs
        if (self.inputs["Intersection_1_ID_SPAT"].ioelt is None or 
            self.inputs["Intersection_ID_MAP_matched"].ioelt is None):
            return

        if self.intersection_id_key is None:
            # If the intersection IDs don't match, skip processing
            if not self.match_intersection():
                print("No intersection match found.")
                return
            
            # Proceed
            else:
                print(f"Matched intersection found: Intersection_{self.intersection_id_key}")

        if self.matched_movement is None:
            # If the intersection movement state index don't match, skip processing
            if not self.match_signal_group():
                print("No movement state match found.")
                return
            
            # Proceed
            else:
                print(f"Movement state match found!: MovementState_{self.matched_movement}")

        t_0 = round(float(self.inputs["t_0"].ioelt.data * 1e-6), 2)
        current_state_in = self.state_name_to_number(
            self.inputs[f"Intersection_{self.intersection_id_key}_MovementState_{self.matched_movement}_MovementEvent_eventState"].ioelt.data
        )
        countdown = float(self.inputs[f"Intersection_{self.intersection_id_key}_MovementState_{self.matched_movement}_MovementEvent_likelyTime"].ioelt.data)

        if not hasattr(self, "last_cd_tick"):
            self.last_cd_tick = None
            self.last_tick_time = t_0
            self.tick_intervals = []

        if countdown != self.last_cd_tick:
            if self.last_tick_time is not None:
                actual_interval = t_0 - self.last_tick_time
                self.tick_intervals.append(actual_interval)
                if len(self.tick_intervals) > 20:  # keep last 20 intervals
                    self.tick_intervals.pop(0)

            self.last_cd_tick = countdown
            self.last_tick_time = t_0

            # Compute dynamic tick duration (averaged)
            avg_tick_duration = sum(self.tick_intervals) / len(self.tick_intervals) if self.tick_intervals else 0.1
            # Low-pass filter
            if avg_tick_duration < 0.08:
                avg_tick_duration = 0.1

            self.g_s_next, self.g_e_next, self.g_e_curr = self.estimate_green_window_from_countdown(
                t_0, current_state_in, countdown, tick_duration=avg_tick_duration, next_green_duration=500 * avg_tick_duration
            )

        # Safety check: ensure we have valid data
        if (t_0 is None or
            current_state_in is None or
            self.g_e_curr is None or
            self.g_s_next is None or
            self.g_e_next is None):
            print("Missing input data, skipping this cycle.")
            return
        
        self.outputs["g_e_curr"].write(self.g_e_curr)
        self.outputs["g_s_next"].write(self.g_s_next)
        self.outputs["g_e_next"].write(self.g_e_next)
        self.outputs["state"].write(current_state_in)

    def Death(self):
        """
        Called once at the end (cleanup).
        """
        print("Green Window Estimator subsystem terminated.")

    def match_intersection(self):
        """
        Loops through all Intersection_{i}_ID_SPAT inputs and checks
        if any match the Intersection_ID_MAP_matched input.
        Returns True if a match is found, False otherwise.
        """
        if self.inputs["Intersection_ID_MAP_matched"].ioelt is None:
            return False
        
        matched_id = self.inputs["Intersection_ID_MAP_matched"].ioelt.data

        for i in range(1, 2):  # Adjust range for number of intersections
            key = f"Intersection_{i}_ID_SPAT"
            if self.inputs[key].ioelt is None or self.inputs[key].ioelt == -1:
                continue

            if self.inputs[key].ioelt.data == matched_id:
                self.intersection_id_key = i
                return True

        return False
    
    def match_signal_group(self):
        """
        Loops through all Intersection_{self.key}_MovementState_{m}_signalGroup inputs
        and checks if any match the signalGroup_1_matched input.
        If a match is found, store movement index and return True.
        """
        if self.intersection_id_key is None:
            return False  # Must have matched intersection first

        if self.inputs["signalGroup_1_matched"].ioelt is None:
            return False

        matched_signal = self.inputs["signalGroup_1_matched"].ioelt.data

        for m in range(1, 3):  # Movement states
            signal_group_key = f"Intersection_{self.intersection_id_key}_MovementState_{m}_signalGroup"
            if self.inputs[signal_group_key].ioelt is None or self.inputs[signal_group_key].ioelt == -1:
                continue

            if self.inputs[signal_group_key].ioelt.data == matched_signal:
                self.matched_movement = m
                return True

        return False
    
    def estimate_green_window_from_countdown(self, t_0, current_state, countdown_value, tick_duration, next_green_duration):
        """
        Estimate g_s_next, g_e_next and g_e_curr (if applicable) from SPAT countdown values.

        Parameters:
        t_0 (float): current RTMaps/system time in seconds
        current_state (int): current signal state 
        countdown_value (int): current countdown from 500 to 0
        next_green_duration (int): duration of green phase in ticks (default: 50)

        Returns:
        Tuple (g_s_next, g_e_next, g_e_curr)
        - g_s_next: float or None (start of next green)
        - g_e_next: float or None (end of next green)
        - g_e_curr: float or None (end of current green, if applicable)
        """
        # Convert countdown ticks (0.1s per tick) to seconds
        time_until_phase_change = countdown_value * tick_duration
        g_e_curr = -1.0
        #print(f"{t_0} + {time_until_phase_change} = ")
        #print(f"Next green duration: {next_green_duration}")

        if current_state in {2.0, 3.0}:  # RED phase now
            g_s_next = time_until_phase_change
            g_e_next = g_s_next + next_green_duration 

        elif current_state in {7.0, 8.0, 9.0}:  # YELLOW phase now
            red_duration = 50  # 50s of red after yellow
            g_s_next = time_until_phase_change + red_duration
            g_e_next = g_s_next + next_green_duration

        elif current_state in {4.0, 5.0, 6.0}:  # GREEN phase now
            yellow_red_duration = 50 * 2   # 100s of red and yellow after the next green
            g_e_curr = time_until_phase_change
            g_s_next = g_e_curr + yellow_red_duration
            g_e_next = g_s_next + next_green_duration 

        else:
            print("Unknown or unsupported signal state:", current_state)
            return None, None, None

        return g_s_next, g_e_next, g_e_curr  
    
    def state_name_to_number(self, state_name) -> float:
        """
        Converts a MovementPhaseState name (string or single-element list) to its corresponding numeric value.
        """
        state_map = {
            "unavailable": 0.0,
            "dark": 1.0,
            "stop-Then-Proceed": 2.0,
            "stop-And-Remain": 3.0,
            "pre-Movement": 4.0,
            "permissive-Movement-Allowed": 5.0,
            "protected-Movement-Allowed": 6.0,
            "permissive-clearance": 7.0,
            "protected-clearance": 8.0,
            "caution-Conflicting-Traffic": 9.0
        }

        # Handle if state_name is a list
        if isinstance(state_name, list):
            if len(state_name) == 0:
                return -1.0
            state_name = state_name[0]

        # Make sure it’s a string
        if not isinstance(state_name, str):
            return -1.0

        return state_map.get(state_name.strip(), -1.0)
