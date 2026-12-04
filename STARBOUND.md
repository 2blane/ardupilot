# Build Notes

Call the following to build and upload the Darwin Firmware API a new version
```
./buildStarboundUpload "New firmware update"
```

## Current board revision

The board has no separate Wi-Fi module or HM-TRP radio. Its serial mapping is:

| ArduPilot port | Hardware | Use |
| --- | --- | --- |
| SERIAL0 | USB OTG1 | Ground station |
| SERIAL1 | USART6 | RTK GPS |
| SERIAL2 | USART3 | Screen |
| SERIAL3 | UART4 | Accessory connection |
| SERIAL4 | USART2 | ELRS (MAVLink2, 460800 baud) |

The custom ELRS communication and peripheral programmer share the same port
constant. Peripheral programming supports only ELRS (target 2) and screen
(target 3); target 1 is retired. Programming no longer depends on Wi-Fi pins.
The peripheral images are read from `/APM/UPDATE/ELRS.BIN` and
`/APM/UPDATE/SCREEN.BIN` after an explicit programming request.

`stm32flash` (see below) installs the flight controller's STM32 firmware. The
onboard peripheral programmer uses the ESP serial loader for ELRS and screen;
these are separate programming paths.

The buzzer is disabled (`NTF_BUZZ_PIN=-1`, `NTF_BUZZ_TYPES=0`). When updating an
already configured controller, also set these saved parameters and verify
`SERIAL4_PROTOCOL=2`, `SERIAL4_BAUD=460`, and `SERIAL4_OPTIONS=0`.

The same firmware supports Bosch BMP388/BMP390 and TOKMAS BMP388 (JLC
C54582187) at I2C address 0x76, selected by the grounded SDO pin. The single
board probe identifies the chip before selecting its matching driver and
calibration formula. Unknown or non-responding parts fail initialization;
there is no address scan or 0x77 fallback.

The temporary USB/SD diagnostic messages, BARO_STARTUP log writer, address
scans and low-level I2C debug hooks have been removed. Normal ArduPilot
logging and startup error reporting are unchanged. Keep BARO_PROBE_EXT=0
and BARO_PRIMARY=0; changing between the supported chips needs no parameter
change. The two compass addresses are IST8310 at 0x0C and MMC5983 at 0x30.

## Mac Build

For mac install it was a nightmare to setup the toolchain to build. Basically though, python had an openssl problem using an old version of 1.1 instead of 3 something.
Then, we had to manually download the tarball for the build components `gcc-arm-none-eabi` and put it in /usr/local -> then update the $PATH so that it found the binaries.
Then, when we ran the ./waf code we had to go through 20 security prompts to allow the code to run. Now we've got it working so it shouldn't be a problem going forward.

1) For build the bootloader
```
./waf distclean ; Tools/scripts/build_bootloaders.py Starbound
```

2) For building the board
```
./waf configure --board Starbound ; ./waf copter
```

3) All in one command
```
./waf distclean ; Tools/scripts/build_bootloaders.py Starbound ; ./waf configure --board Starbound ; ./waf copter ; arm-none-eabi-objcopy -I ihex -O binary build/Starbound/bin/arducopter_with_bl.hex build/Starbound/bin/arducopter_with_bl.bin
```

### Creating an ABIN file for SD-card ArduPilot updates
The Starbound bootloader checks the SD card for this file on startup:
```
/APM/UPDATE/ardupilot.abin
```

Build the normal Starbound Copter firmware:
```
./waf configure --board Starbound
./waf copter
```

The build creates:
```
build/Starbound/bin/arducopter.abin
```

Copy or upload that file to the SD card as:
```
/APM/UPDATE/ardupilot.abin
```

On the next boot, the bootloader verifies and flashes the file, deletes it after a successful update, and appends the result to:
```
/APM/UPDATE/ardupilot-update.log
```

If you need to create the ABIN manually from an existing `.bin`, run:
```
Tools/scripts/make_abin.sh build/Starbound/bin/arducopter.bin build/Starbound/bin/arducopter.abin
```

4) A) Uploading the code over usb with dfu-util
```
dfu-util -a 0 --dfuse-address 0x08000000 -D build/Starbound/bin/arducopter_with_bl.bin -R
```
4) B) Uploading code using STM32 Programmer CLI. Much Faster!
You might need to run STM32_Programmer_CLI -l to get the USB number.
```
STM32_Programmer_CLI -c port=USB1 -e all -d build/Starbound/bin/arducopter_with_bl.hex -v
```

5) If STM32 Programmer is giving read permission errors then do this instead:
```
STM32_Programmer_CLI -c port=USB1 -d build/Starbound/bin/arducopter_with_bl.hex
```
Then you can check it with the following command to see if you get data.
```
STM32_Programmer_CLI -c port=USB1 -r8 0x08000000 64
```

### Installing with stm32flash (alternative to STM32_Programmer_CLI)
You might need to run the following to get the USB
```
ls /dev/tty.*
```
### Installing code:
```
stm32flash -w build/Starbound/bin/arducopter_with_bl.hex -v -g 0x08000000 -R -i rts,dtr,-rts,-rts,-rts,-rts,-rts,-rts,-rts,-rts,-rts,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,dtr,dtr,dtr,dtr,dtr,dtr,dtr,dtr:rts,rts,rts,rts,rts,rts,rts,rts,rts,-dtr,dtr /dev/tty.usbserial-110
```

```
# SETS THE BOOT0 PIN TO 1
stm32flash -w build/Starbound/bin/arducopter_with_bl.hex -v -g 0x08000000 -R -i -rts,-rts,-rts,-rts,-rts,-rts,-rts,-rts,-rts,-rts,-rts,-rts:-rts /dev/tty.usbserial-110
```

```
# SETS THE BOOT0 PIN TO 0
stm32flash -w build/Starbound/bin/arducopter_with_bl.hex -v -g 0x08000000 -R -i rts,rts,rts,rts,rts,rts,rts,rts,rts,rts,rts,rts,rts,rts,rts,rts,rts,rts:rts /dev/tty.usbserial-110
```

```
# SETS THE NRST TO 1
stm32flash -w build/Starbound/bin/arducopter_with_bl.hex -v -g 0x08000000 -R -i dtr,dtr,dtr,dtr,dtr,dtr,dtr,dtr,dtr,dtr,dtr,dtr,dtr,dtr,dtr,dtr,dtr,dtr:dtr /dev/tty.usbserial-110
```

```
# SETS THE NRST TO 0
stm32flash -w build/Starbound/bin/arducopter_with_bl.hex -v -g 0x08000000 -R -i -dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr,-dtr:-dtr /dev/tty.usbserial-110
```

5) Uploading firmware to the cloud for our firmware updater.
```
darwincli firmware upload 2 build/Starbound/bin/arducopter_with_bl.hex "New firmware update"
```

To clean, rebuild the bootloader and Copter firmware, generate the combined
BIN, and upload both update formats in one command:
```sh
./buildStarboundUpload "New firmware update"
```
The description is optional and defaults to `New firmware update`. The script
uploads `arducopter_with_bl.hex` to Darwin firmwareID **2**, then
`arducopter.abin` to firmwareID **12**, using your existing `darwincli` login.
Have `darwincli`, `arm-none-eabi-objcopy`, and `md5sum` on your PATH along with
the normal build toolchain. It stops on failures; if the second upload fails,
the first upload has already been published.

## Docker Build
To build for our drone run the following inside the main directory.

1) Create the docker container
```
docker build . -t ardupilot --build-arg USER_UID=1000 --build-arg USER_GID=1000
```

2) Run docker container
```
docker run --rm -it -v "$(pwd):/ardupilot" -u "1000:1000" ardupilot:latest bash
```

3) You may need to run the following to generate a boot loader for the board
```
./waf distclean
Tools/scripts/build_bootloaders.py Starbound
```

4) Configure which board you are building.
```
./waf configure --build Starbound
```

5) Build out the board
```
./waf copter
```

6) Two part command - if for some reason it says Starbound is invalid board just keeping calling the command it takes a second to be valid... very odd.
```
./waf distclean ; Tools/scripts/build_bootloaders.py Starbound
./waf list_boards ; ./waf configure --board Starbound ; ./waf copter
```

## Custom Build
To make a custom build of Ardupilot for a new board use the following steps:
1) Create a new folder or copy an existing board folder under libraries/AP_HAL_ChibiOS/hwdef
2) Edit the files in that folder for the new board configuration.
3) Add a row for your new board under Tools/AP_Bootloader/board_types.txt
4) Update Tools/scripts/generate_manifest.py adding in your brand and row of data
5) Run the commands above for Build Notes and Docker Build if necessary.
6) The firmware should be created and found under Tools/bootloaders.

# CAN'T SAVE PARAMATERS
We found a line in the parameters file that if in the firmware defaults.parm it won't allow you to save parameters. The line we found was `FORMAT_VERSION,120` and this needs to be removed.

## Managed Wi-Fi update bootstrap

Install the newly built `build/Starbound/bin/arducopter_with_bl.hex` once to
bootstrap the staging command and bootloader recovery support. Managed core
updates subsequently use `arducopter.abin`; screen updates use a compact merged
ESP image at offset zero. Darwin release lookup runs in the screen project's
resolver: core ABIN ID 12, screen v1 ID 5, screen v2 ID 11.

`SHOW_CORE_VER` / `SHOW_SCR_VER` record successful managed release numbers
(0 = unknown); `SHOW_SCR_TYPE` defaults to 2. During screen programming the main
LED breathes blue, then flashes green twice on success. ELRS is not automatically
updated. Full protocol, SD paths, recovery behavior and acceptance checks are in
`../Screen/WIFI_UPDATES.md`.
