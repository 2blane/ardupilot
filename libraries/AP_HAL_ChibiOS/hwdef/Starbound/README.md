# Starbound Flight Controller

See [the build notes](../../../../STARBOUND.md) for the current board revision,
serial mapping, firmware installation, and peripheral programming.

The current hardware uses an STM32H743, an ICM42688 IMU on SPI1, a TOKMAS BMP388
(JLC C54582187) at I2C address 0x76, and a microSD card. The screen uses SERIAL2 and
ELRS uses SERIAL4. There is no separate Wi-Fi module or HM-TRP radio.

ELRS uses the custom MAVLink2 integration at 460800 baud. The buzzer is disabled.
Hardware pin assignments are defined in `hwdef.dat` and active parameter
defaults in `defaults.parm`. Other parameter exports in this directory are
historical snapshots, not the defaults for the current board.

The TOKMAS part uses a separate driver: it is not register-compatible with the
Bosch BMP388 (C779278). Its ID is 0x11 at register 0x0D. SDO tied to ground
selects address 0x76. This board grounds SDO and probes only 0x76.
