; Configuration file for Duet 2 WiFi
; FIRMWARE_NAME: RepRapFirmware for Duet 2 WiFi/Ethernet FIRMWARE_VERSION: 3.6.4 ELECTRONICS: Duet WiFi 1.02 or later
G90                                     ; absolute coordinates
M83                                     ; relative extruder moves
M669 K1                                 ; CoreXY
M92 X80 Y80 Z400 E420                   ; steps per mm
M203 X18000 Y15000 Z900 E3600           ; maximum speeds (mm/min)
M201 X3200 Y2500 Z350 E3000             ; accelerations (mm/s^2)
M566 X600 Y480 Z60 E300 P0              ; maximum instantaneous speed changes (mm/min)
M204 P2400 T3000                        ; printing and travel accelerations (mm/s^2)
M572 D0 S0.04                           ; pressure advance
M207 S1.2 F2400 T1800 Z0.2             ; firmware retraction
M593 P"zvd" F42.5 S0.05                 ; input shaping
