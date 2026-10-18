flow_calibration_status

flow_bias_validate 5


set flow_hold_enable 0

set flow_rot_comp_enable 0
set flow_rot_x_roll -1080
set flow_rot_x_pitch 0
set flow_rot_y_roll 0
set flow_rot_y_pitch 780
set flow_rot_comp_enable 1

set flow_scale_x 0.000062
set flow_scale_y 0.000062


set flow_hold_enable 1
set flow_hold_kp_x 0.002
set flow_hold_deadband_x 5
set flow_hold_lpf_hz 3
set flow_hold_max_roll_deg 0.5

set flow_hold_kp_y 0.002
set flow_hold_deadband_y 10
set flow_hold_max_pitch_deg 0.5


direct mode
flow_hold_kp_x -0.008
flow_hold_kp_y 0.008
flow_hold_max_roll_deg 1.5
flow_hold_max_pitch_deg 1.5