# Vacuum tool state. The command is a std_srvs/SetBool service: true = valve on, false = valve off + release pulse.
std_msgs/Header header
bool valve_on
float32 pressure_kpa    # gauge pressure, 0 = ambient, negative = vacuum
bool gripped            # pressure below the grip threshold
