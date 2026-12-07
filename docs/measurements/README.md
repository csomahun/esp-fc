# Thesis measurements

| Record | Purpose |
| --- | --- |
| [Blackbox A](BTFL_BLACKBOX_LOG_20261030_143830.BBL) | Log used for two CSV sections in the thesis. Its header records a firmware build from October 20, 2026 at 21:16:58. |
| [Blackbox B](BTFL_BLACKBOX_LOG_20261030_162845.BBL) | Log used for seven CSV sections in the thesis. Its header records a firmware build from October 30, 2026 at 16:10:43. |
| [Reference CLI snapshot](BTFL_cli_20261130_091739.txt) | Records `flow_hold_enable 1`, `flow_hold_control_mode 2` and `alt_hold_enable 0`. The public copy omits the Wi-Fi network name and password fields. |
| [FLOW timing results](../analysis/flow-timing-results.json) | Calibration result CAL-05 in the thesis. See the [timing audit](../analysis/FLOW-TIMING-AUDIT.md) and [analysis script](../../tools/analyze_flow_timing.py). |
| [Height input results](../analysis/flow-active-height-inputs.json) | Summary of the four exports used for FL-02. |
| [IMU and FLOW timing results](../analysis/imu-publication-flight-evidence.json) | Evidence from the earlier height-dependent run identified as FL-03. |

The CLI snapshot was saved on November 30. It reports a firmware build from
October 30 at 16:34:10 with the placeholder identifier `0000000`. The Blackbox
headers also use `0000000`. These records establish the reported build times.
An exact mapping to a source commit is unavailable.
