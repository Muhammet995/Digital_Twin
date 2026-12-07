# PLC ↔ Python Interface

Data exchanged between the TIA Portal program and the Python digital twin (`digital_twin.py`).

**Revision:** YYYY-MM-DD, matches `Sorting Automation.zap20` as of this date.

---

## Connection

| Setting | Value |
|---|---|
| IP address |192.168.0.1 |
| Rack / Slot |0/1 |
| PUT/GET access |Allowed |
| Optimized block access (all DBs below) |NOT |
| Byte order |Big endian |

---

## Data types (UDT)

### "coordinate" (12 bytes)

| Relative offset | Name | Type | Unit | Meaning |
|---|---|---|---|---|
| 0.0 | X | Real | m | World X position |
| 4.0 | Y | Real | m | World Y position |
| 8.0 | Z | Real | m | World Z position |

## DB1: Coordinates

| Offset | TIA name | Type | Unit | Written by | Read by | Meaning |
|---|---|---|---|---|---|---|
|0.0|Sbelt_DropOff|`"coordinate"`|m|PLC |Robot |Drop point of shorter box |
|12.0|Lbelt_DropOff|`"coordinate"` |m |PLC |Robot |Drop point of longer box |
|24.0|Box1_Camera_Read|`"coordinate"` |m |Camera |PLC |Measured coordinates of the first box |
|36.0|Box2_Camera_Read|`"coordinate"` |m |Camera |PLC |Measured coordinates of the second box |
|48.0|Taller| `"coordinate"`|m |PLC |Robot |Coordinates of the longer box, determined by comparing camera data |
|60.0|Shorter| `"coordinate"`|m |PLC |Robot |Coordinates of the shorter box, determined by comparing camera data |

## DB2: Mcontrol_IO

| Offset | TIA name | Type | Unit | Written by | Read by | Meaning |
|---|---|---|---|---|---|---|
|0.0 |emergency_status |Bool |- |Motor(drive) |PLC |Emergency status indicator |
|0.1 |reset_button |Bool |- |HMI |PLC |Reset after emergency, requires operator intervention |
|0.2 |start_button |Bool |- |HMI |PLC |Starts the operation of belt motor, not required normally only used for unique cases on field |
|0.3 |stop_button |Bool |- |HMI |PLC |Stops the operation of belt motor, not required normally only used for unique cases on field |
|2.0 |set_speed |Real |m/s |PLC |Motor(drive) |Sets speed reference for motor drive |
|6.0 |run_speed |Real |m/s |Motor(drive) |PLC |Reads operation speed of motor from motor drive  |

## DB6: Sorting_IO

| Offset | TIA name | Type | Unit | Written by | Read by | Meaning |
|---|---|---|---|---|---|---|
|0.0 |Arrived |Bool |- |Camera |PLC |Indicates that the boxes have arrived in ROI |
|0.1 |Data_sent |Bool |- |Camera |PLC |Indicates that coordinate data has sent |
|0.2 |Short_finished |Bool |- |Robot(drive/interface?) |PLC |Shorter box sorted  |
|0.3 |T_finished |Bool |- |Robot(drive/interface?) |PLC |Taller box sorted |
|0.4 |Error_res |Bool |- |Robot(drive/interface?) |PLC |Error in plant(Robot) has solved |
|0.5 |TALL |Bool |- |PLC |Robot(drive/interface?) |Begin sorting of taller box |
|0.6 |SHORT |Bool |- |PLC |Robot(drive/interface?) |Begin sorting of shorter box |
|0.7 |Request |Bool |- |PLC |Camera |Request coordinate data from camera |
|1.0 |ERROR |Bool |- |Robot(drive/interface?) |PLC |An error has occured in plant(robot) |
