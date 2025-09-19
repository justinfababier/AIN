import rtmaps.core as rt
import rtmaps.types
from rtmaps.base_component import BaseComponent  # base class
import rtmaps.types
import numpy as np

class rtmaps_python(BaseComponent):
    """
    RTMaps component that:
    1) Receives inputs:
        - MAP
        - SPAT
        - cv2x_radio
    2) Reads if MAP and SPAT message are ready for use, and if C-V2X radio is connected
    3) Outputs a flag 'v2x_status' if all conditions are met:
        - 1 is READY - ON (Solid Light)
        - 0 is NOT READY - ON (Flashing Light)
    """
    
    def __init__(self):
        BaseComponent.__init__(self)
    
    def Dynamic(self):
        # Add inputs
        # self.add_input("t_0", rtmaps.types.INTEGER64)
        self.add_input("MAP", rtmaps.types.UINTEGER8)
        self.add_input("SPAT", rtmaps.types.UINTEGER8)
        self.add_input("cv2x_radio", rtmaps.types.UINTEGER8)
    
        # Add output
        self.add_output("flag", rtmaps.types.UINTEGER8)
        
    def Birth(self):
        """
        Called once at the beginning of the component lifecycle.
        """
        print("Passing through Birth()")

    def Core(self):
        """
        Main logic executed when new data is available.
        """
        map_msg = self.inputs["MAP"].ioelt.data
        spat_msg = self.inputs["SPAT"].ioelt.data
        radio_status = self.inputs["cv2x_radio"].ioelt.data

        self.validate_inputs(map_msg, spat_msg, radio_status)

    def Death(self):
        """
        Called once at the end of the component lifecycle.
        """
        print("Passing through Death()")

    def validate_inputs(self, map_msg, spat_msg, radio_status):
        """
        Validate that all inputs are not None or 0.
        Include all potential faults relating to CAV V2X Status here.
        """
        errors = []

        if map_msg is None: errors.append("Missing MAP message")
        if spat_msg is None: errors.append("Missing SPAT message")
        if radio_status is None or radio_status == 0: errors.append("C-V2X radio is disconnected")

        if errors:
            print("ERROR(S): " + "; ".join(errors))
            self.outputs["flag"].write(np.uint8(0))
        
        else:
            self.outputs["flag"].write(np.uint8(1))