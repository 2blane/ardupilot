# Starbound Flight Controller

See [the build notes](../../../../STARBOUND.md) for the current board revision,
serial mapping, firmware installation, and peripheral programming.

The current hardware uses an STM32H743 and an ICM42688 IMU on SPI1. A single
I2C probe at 0x76 automatically selects the Bosch BMP388/BMP390 or TOKMAS
BMP388 (JLC C54582187) driver. SDO is grounded. Each chip uses its own register
map and calibration formula. There is no 0x77 fallback or diagnostic scan.

The screen uses SERIAL2 and ELRS uses SERIAL4. There is no separate Wi-Fi
module or HM-TRP radio. ELRS uses the custom MAVLink2 integration at 460800
baud. The buzzer is disabled. The compasses are IST8310 at I2C address 0x0C
and MMC5983 at 0x30.

Hardware pins are defined in `hwdef.dat` and active parameter defaults in
`defaults.parm`. Other parameter exports are historical snapshots.
