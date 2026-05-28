# antenna-embedded
This is the repository for Astra's Tracking Antenna embedded code. 

On startup, the ESP32 will begin accepting messages over serial.
This can be used plugged into the ESP32 directly or receiving from the lattepanda.

example messages:
`angle,0` is north
`recenter` will also move back to north
`stop` will cease motor movement *and allow it to spin freely*
