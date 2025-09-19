import rtmaps.core as rt
import rtmaps.types
from rtmaps.base_component import BaseComponent

class rtmaps_python(BaseComponent):
    """
    RTMaps component that:
      - Receives one input (either MAP, SPAT, BSM) as an array of UINTEGER8
      - Converts the entire array of bytes to a single hexadecimal string
      - Outputs that string to output
    """
    
    def __init__(self):
        BaseComponent.__init__(self)

    def Dynamic(self):
        # Define inputs as 8-bit unsigned integer arrays.
        self.add_input("payload", rtmaps.types.UINTEGER8)

        # Define outputs as TEXT_ASCII for the hex representation.
        self.add_output("output", rtmaps.types.TEXT_ASCII)

    def Birth(self):
        print("Passing through Birth()")

    def Core(self):
        # Retrieve input’s Ioelt
        message_Ioelt  = self.inputs["payload"].ioelt

        # Convert input’s entire data array into a hex string
        message_hex  = to_hex_string(message_Ioelt)

        # Write out the results
        self.write("output", message_hex)

    def Death(self):
        print("Passing through Death()")

# Helper function to convert an Ioelt's data (array of bytes) into a single hex string
def to_hex_string(ioelt):
    # If the ioelt exists, has a 'data' attribute, and isn't empty:
    if ioelt and hasattr(ioelt, 'data') and ioelt.data.size > 0:
        # Convert each byte in the array to a two-digit hex string, then concatenate
        return ''.join(format(byte, '02x') for byte in ioelt.data)
    return ""