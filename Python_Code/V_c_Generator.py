import rtmaps.core as rt
import rtmaps.types
from rtmaps.base_component import BaseComponent

class rtmaps_python(BaseComponent):
    """
    RTMaps component that:
    1) Updates and outputs a velocity value (v_c) based on the incoming feed data.
    """
    def __init__(self):
        BaseComponent.__init__(self)  # call base class constructor

    def Dynamic(self):
        """
        Declare inputs, outputs, and properties.
        """
        # Inputs:
        self.add_input("feed", rtmaps.types.FLOAT64)

        # Outputs:
        self.add_output("v_c", rtmaps.types.FLOAT64)

        # Properties:
        self.add_property("v_c_initial", 48.0, rtmaps.types.FLOAT64)
        
    def Birth(self):
        """
        Called once at the beginning of the component lifecycle.
        """
        print("V_c_Generator Component Initialized.")
        self.v_c = self.properties["v_c_initial"].data
        self.dt = 0.1  # 10 Hz update

    def Core(self):
        """
        Main logic executed when new data is available.
        """
        # Just copy the input to the output here
        if  hasattr(self.inputs["feed"].ioelt, "data"):
            target = self.inputs["feed"].ioelt.data
            self.v_c = target

        # Update speed
        self.outputs["v_c"].write(self.v_c)

    def Death(self):
        """
        Called once at the end of the component lifecycle.
        """
        print("V_c_Generator Component Terminated.")