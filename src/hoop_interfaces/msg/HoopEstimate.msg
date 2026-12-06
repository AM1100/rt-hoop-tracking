string MEASURED=MEASURED
string INVALID=INVALID

# Source image capture time. The position uses frame_id, normally base_link.
std_msgs/Header header
string scene
string status
string reason
# Metres. All components are NaN when status == INVALID.
geometry_msgs/Point position
# Pixel-domain diagnostics. arc_sectors is out of 12.
float32 minor_axis_px
float32 edge_rmse_px
uint8 arc_sectors
# Slant distance reduced using the measured hoop-to-lens height difference.
# Diagnostic only. NaN when the measurement is invalid.
float32 horizontal_range_m
