# Change Log

**v3.x.x firmware is for ratgdo32 and ratgdo32-disco boards only**

All notable changes to `homekit-ratgdo32` will be documented in this file. This project tries to adhere to [Semantic Versioning](http://semver.org/).

## v3.5.8 (2027-01-??)

**NOTE** If updating from version 3.5.5 you must disable password required setting (if set).  You can re-enable it after update completes.

When first loading the webpage after a update, hold down the shift key to force browser to update its cached pages

### What's Changed

* Security: Add user option to remove potentially sensitive data from mDNS and status JSON broadcasts. See README. https://github.com/ratgdo/homekit-ratgdo32/issues/264
* Bugfix: On ratgdo32 use 64-bit math to convert from milliseconds to Hrs:Mins:Secs to prevent rollover at ~50 days uptime.
* Other: Allow DNS host names of up to 63 characters (changing from RFC 952 rules to RFC 1123 rules)
* Other: On ratgdo32 only, free up unused memory if device does not have a vehicle distance sensor (ie, is not a ratgdo32-dicso device). https://github.com/ratgdo/homekit-ratgdo32/issues/267
* Other: On ratgdo32 only, reduce WiFi dynamic receive buffers from 32 to 16 to free up more heap memory. https://github.com/ratgdo/homekit-ratgdo32/pull/266
* Other: Change internal data structure from unordered_map to array so can be declared as constexpr and not use any runtime heap memory
* Other: ratgdo32 only: reduce log buffer to 12KB (from 16KB), reduce HomeSpan stack to 12KB (from 16KB) and monitor stack usage for main loop and HomeSpan.

### Known Issues

* Out-of-memory crashes are common on both ESP8266 and ESP32 especially if connected to a busy WiFi network with many devices broadcasting mDNS packets.  The ratgdo will reboot and continue working normally.
* ESP32 (ratgdo32) only... Some users may get an error during OTA upload that firmware is too large for the OTA partition. See [README.md](https://github.com/ratgdo/homekit-ratgdo32/blob/main/README.md#upgrade-failures) for work-around.
* Sec+ 1.0 doors with digital wall panel (e.g. 889LM) sometimes do not close after a time-to-close delay. Please watch your door to make sure it closes after TTC delay.
* Sec+ 1.0 doors with "0x37" digital wall panel (e.g. 398LM) not working.  We now detect but will not support them. Recommend replacing with 889LM panel.
* When creating automations in Apple Home, the garage door may show only lock/unlock and not open/close as triggers. This is a bug in Apple Home. Workaround is to use the Eve App to create the automation, it will show both options.
## v3.5.7 (2026-12-14)

**NOTE** If updating from version 3.5.5 you must disable password required setting (if set).  You can re-enable it after update completes.

### What's Changed

* Bugfix: Compare firmware versions numerically not alphabetically, fixes problems if subversion increments from 9 to 10.
* Bugfix: Check for corrupt timezone string and don't send it to browser. https://github.com/ratgdo/homekit-ratgdo32/issues/258
* Bugfix: Need to add a timeout when sending commands to Sec+2.0 door. https://github.com/ratgdo/homekit-ratgdo32/issues/241
* Feature: ratgdo32 only: If network connection drops, automatically attempt to reconnect to WiFi. https://github.com/ratgdo/homekit-ratgdo32/pull/234
* Feature: ratgdo32 only: Report byte-addressable internal heap in status.json. https://github.com/ratgdo/homekit-ratgdo32/pull/235
* Other: Dump values of all config settings at startup (except credentials)
* Other: Update logger code to send logs directly to h/w serial port and check for internal semaphore lock contention. https://github.com/ratgdo/homekit-ratgdo32/pull/218
* Other: ratgdo32 only: Bound stalled ordinary HTTP response connections on ESP32. https://github.com/ratgdo/homekit-ratgdo32/pull/216
* Other: Miscellaneous stability fixes in logger code, OTA update code.
* Other: Update packages Improv-WiFi to v 1.2.7 and OneButton to v2.6.2

## v3.5.6 (2026-11-07)

**NOTE** If updating from version 3.5.5 you must disable password required setting (if set).  You can re-enable it after update completes.

### What's Changed

* Bugfix: Add the autocomplete tags to html that are required for password managers to trigger autofill. https://github.com/ratgdo/homekit-ratgdo32/issues/200
* Bugfix: Firmware OTA update failing when password required, fixed by add X-API-Key HTML header. https://github.com/ratgdo/homekit-ratgdo32/issues/200
* Bugfix: Discrete Open/Close status pins not implemented correctly. https://github.com/ratgdo/homekit-ratgdo32/issues/206
* Bugfix: Parking assist laser not triggered if door has been open longer than 5 minutes. https://github.com/ratgdo/homekit-ratgdo32/issues/203
* Bugfix: Automatic reversal on stop not working as intended. https://github.com/ratgdo/homekit-ratgdo32/pull/213
* Feature: Added a /healthcheck URL so that monitoring tools can easily check if device is alive. https://github.com/ratgdo/homekit-ratgdo32/pull/233

## v3.5.5 (2026-09-21)

### What's Changed

* Feature: Implement our own authentication as workaround for Safari not handling Digest Authentication properly. See https://github.com/ratgdo/homekit-ratgdo32/issues/200
* Feature: Add option to illuminate parking assist laser on door open, suggested by @bmusat, see https://github.com/ratgdo/homekit-ratgdo32/pull/201

## v3.5.4 (2026-09-08)

### What's Changed

* Bugfix: Obstruction status GPIO pin was inverted (did not match documentation), see https://github.com/ratgdo/homekit-ratgdo32/issues/199
* Bugfix: Add support to report door status through GPIO pin, see https://github.com/ratgdo/homekit-ratgdo32/issues/199
* Other: When compiling, create new CRC for HTML files if any file in WWW directory has new commit date. see https://github.com/ratgdo/homekit-ratgdo32/issues/200

## v3.5.3 (2026-09-02)

### What's Changed

* Bugfix: Make sure that the UART RX pin pullup is set correctly, https://github.com/ratgdo/homekit-ratgdo32/issues/192
* Bugfix: Protocol door state should never update when encoder enabled and protocol is dry contact, https://github.com/ratgdo/homekit-ratgdo32/pull/193
* Bugfix: Added additional security precautions around userid and password and require authentication to view logs if authentication enabled
* Bugfix: SSID's getting truncated to 3 characters, fixes https://github.com/ratgdo/homekit-ratgdo32/issues/198
* Other: For Sec+2.0 doors only, query GDO's firmware version and show it at bottom of ratgdo web page
* Other: If rotary encoder enabled report door position to web page and mDNS records

## v3.5.2 (2026-08-21)

### What's Changed

* Feature: RATGDO32 and RATGDO32-DISCO only, add support for rotary encoder for Sec+ doors, https://github.com/ratgdo/homekit-ratgdo32/pull/189
* Bugfix: GDO light not always responding to command from HomeKit / webpage. Should fix https://github.com/ratgdo/homekit-ratgdo32/issues/191
* Other: Add additional conditions to when we send a request for status to Sec+2.0 doors on receipt of an unknown (packet decode errors)
* Other: Disable ratgdo encoder on ESP8266-based boards, will only support on ESP32-based boards
* Other: Changed vehicle distance log messages from Debug to Verbose level
* Other: Updates to json.h to check that we do not overwrite buffer, suggested by @abud86 in https://github.com/ratgdo/homekit-ratgdo32/pull/190
* Other: Only update target lock state if HomeKit requested an update, as suggested by @adub86 in https://github.com/ratgdo/homekit-ratgdo32/pull/190
* Other: Update authentication as suggested by @adub86 in https://github.com/ratgdo/homekit-ratgdo32/pull/190
* Other: Replace special chars with HTML for SSID softAP.cpp, suggested by @abud86 in https://github.com/ratgdo/homekit-ratgdo32/pull/190
* Other: Don't parse HTML when setting device name in web page, suggested by @abud86 in https://github.com/ratgdo/homekit-ratgdo32/pull/190

## v3.5.1 (2026-07-22)

### What's Changed

* Bugfix: Fix false encoder-stopped watchdog trigger from stale timestamp in encoder.cpp, https://github.com/ratgdo/homekit-ratgdo32/pull/184 
* Bugfix: Fix regression that accidentally removed option to remove light switch from HomeKit, https://github.com/ratgdo/homekit-ratgdo/pull/350
* Other: Move more Info-level log messages to Debug-level so that once in stable run mode, Info-level only logs actual activity.

## v3.5.0 (2026-07-12)

### What's Changed

* Feature: Added option to hide light accessory to the ESP8266 build,  https://github.com/ratgdo/homekit-ratgdo/pull/346
* Feature: Added support for the [ratgdo encoder](https://ratcloud.llc/products/ratgdo-encoder)
* Bugfix: ratgdo calibration not working from web page, https://github.com/ratgdo/homekit-ratgdo32/issues/180
* Other: Remove use of std::map for configuration settings, replace with array of structs, to lower memory use.
* Other: Move some Info-level log messages to Debug-level so that once in stable run mode, Info-level only logs actual activity.

## v3.4.6 (2026-06-20)

### What's Changed

* Bugfix: Debounce door open/close commands https://github.com/ratgdo/homekit-ratgdo32/issues/177

## v3.4.5 (2026-06-06)

### What's Changed

* Bugfix: Make setting timezone more robust, (https://github.com/ratgdo/homekit-ratgdo32/issues/158)
* Bugfix: Sec+1.0 don't stop door on open/close request if already opening/closing, https://github.com/ratgdo/homekit-ratgdo32/issues/159
* Bugfix: Web interface light on/off status not updating correctly when light turned on/off from the webpage
* Bugfix: Free-slot scan misses free slots, https://github.com/ratgdo/homekit-ratgdo32/issues/170
* Bugfix: Debounce light on/off and remote lock on/off when two requests come in rapid succession
* Bugfix: Allow user to reverse direction of door from HomeKit while it is opening or closing
* Feature: Add user option for automatic door reversal on stop, https://github.com/ratgdo/homekit-ratgdo/issues/341
* Feature: RATGDO32-DISCO only, add option to disable beeping on time-to-close, https://github.com/ratgdo/homekit-ratgdo32/issues/165
* Feature: RATGDO32 only, add support for Paul's ratgdo encoder, https://github.com/ratgdo/homekit-ratgdo32/pull/175
* Other: ESP32 only, update HomeSpan library to version 2.1.8

## v3.4.4 (2026-02-19)

### What's Changed

* Bugfix: Inform browser whenever IP address is set or changed
* Bugfix: Fix setting keyname mismatch between browser and server (homekitLight / lightHomeKit)
* Feature: Allow user to set NTP server URL
* Other: ESP32 only, update HomeSpan library to version 2.1.7

## v3.4.3 (2026-01-11)

### What's Changed

* Bugfix: (Sec+2.0 only) door not closing if ratgdo thinks it is still opening (rightly or wrongly). https://github.com/ratgdo/homekit-ratgdo32/issues/131
* Bugfix: Escape backslash and double quotes inside JSON strings.  https://github.com/ratgdo/homekit-ratgdo32/issues/134
* Bugfix/feature: (Sec+2.0 only) allow user to select sending TOGGLE command instead of CLOSE. https://github.com/ratgdo/homekit-ratgdo32/issues/131
* Feature: Hardwired Sec+ GPIO Controls Mirror Wall Panel, Optional TTC Bypass. https://github.com/ratgdo/homekit-ratgdo32/pull/136
* Feature: Publish ratgdo and door status over mDNS
* Other: Update settings page visuals to disable/enable options rather than hide/show.

### Known Issues

* ESP32 (ratgdo32) only... Some users may get an error during OTA upload that firmware is too large for the OTA partition. See [README.md](https://github.com/ratgdo/homekit-ratgdo32/blob/main/README.md#upgrade-failures) for work-around.
* Sec+ 1.0 doors with digital wall panel (e.g. 889LM) sometimes do not close after a time-to-close delay. Please watch your door to make sure it closes after TTC delay.
* Sec+ 1.0 doors with "0x37" digital wall panel (e.g. 398LM) not working.  We now detect but will not support them. Recommend replacing with 889LM panel.
* When creating automations in Apple Home the garage door may show only lock/unlock and not open/close as triggers. This is a bug in Apple Home. Workaround is to use the Eve App to create the automation, it will show both options.

## v3.4.2 (2025-12-13)

### What's Changed

* Feature: Query the state of emergency back up battery on boot and every 55 minutes (Sec+2.0 only).
* Feature: User can select whether to create HomeKit accessories for motion sensor and light switch (ratgdo32 only). With thanks to https://github.com/DaveLinger
* Bugfix: If firmware upload error detected before update begins, do not require a reboot.
* Other: Average vehicle distance over larger sample size (now 50) to smooth out spurious readings (ratgdo32-disco only).

## v3.4.1 (2025-11-22)

### What's Changed

* Bugfix: Vehicle departing motion sensor may not trigger correctly (ratgdo32-disco only)
* Bugfix: re-Announce ratgdo mDNS every two minutes, so that we remain visible on network (default TTL is 2 minutes)
* Bugfix: The home icon at top/right of the system logs page was not always returning to ratgdo main page https://github.com/ratgdo/homekit-ratgdo/issues/318
* Feature: Add a [webmanifest](https://developer.mozilla.org/en-US/docs/Web/Progressive_web_apps/Manifest) file and update all browser favorite icons for better visuals
* Feature: Add support for Captive Network Assistant (CNA) so that Apple and Android devices will automatically load WiFi provisioning page when connecting to ratgdo Soft Access Point (Soft AP mode)
* Feature: Add a warning and countdown timer to web page when Sec+2.0 doors have automatic door close (TTC) active
* Other: Display "Off" instead of "0" when settings sliders are set to zero seconds/minutes
* Other: Improved web page design for iPhone and iPad devices
* Other: Attempt to recover from out-of-sync Sec+2.0 rolling code https://github.com/ratgdo/homekit-ratgdo/issues/315
* Other: HomeSpan library updated to version 2.1.6 (ratgdo32 only)
* Other: Various log message cleanup to make debugging easier and reduce log clutter at default Info level

## v3.4.0 (2025-11-01)

### What's Changed

* Bugfix: User selected syslog facility not restored on startup. https://github.com/ratgdo/homekit-ratgdo32/issues/116
* Bugfix: Crash when HomeKit tries to open or close a dry contact door. https://github.com/ratgdo/homekit-ratgdo32/issues/117
* Bugfix: Sec+2.0 only, not handling packet transmit errors during initialization
* Feature: Sec+2.0 only, support garage door automatic close after selected delay, [SEE README](https://github.com/ratgdo/homekit-ratgdo32/blob/main/README.md#automatic-close)
* Feature: Add time-to-close countdown timer to web page
* Other: Allow user to disable triggering motion from Sec+2.0 wall panel motion sensors
* Other: Ratgdo-disco only, update vehicle presence algorithm for no vehicle present to match ESPhome
* Other: Adjust some Info-level log messages to Debug- or Error-level... reduces log clutter at default Info level

## v3.3.9 (2025-10-24)

### What's Changed

* Bugfix: Update function that calculates median door open/close duration. https://github.com/ratgdo/homekit-ratgdo/issues/309
* Bugfix: Do not cancel time-to-close if second door close request received. https://github.com/ratgdo/homekit-ratgdo32/issues/112
* Other: Ratgdo-disco only, update vehicle presence algorithm to match ESPhome https://github.com/ratgdo/esphome-ratgdo/pull/496
* Other: Additional Serial CLI commands for development and debugging to e.g, provision WiFi SSID and password.

## v3.3.8 (2025-10-19)

### What's Changed

* Bugfix: dry contact doors not reporting status correctly on web page. https://github.com/ratgdo/homekit-ratgdo32/issues/109
* Bugfix: Sec+1.0 add timeout when waiting for GDO reply to poll commands https://github.com/ratgdo/homekit-ratgdo32/issues/111
* Other: Save door open/close durations so not reset to unknown on a reboot
* Other: Add timers to check that door starts to open/close and reaches fully opened/closed state in expected time
* Other: Sec+2.0 use MotorOn packet to error correct if we miss notification packet of door opening or closing
* Other: Add serial CLI commands to scan WiFi networks and reset door ID & rolling codes
* Other: Remove known issues list from prior versions in CHANGELOG.md... because they are now repeating

## v3.3.7 (2025-10-12)

### What's Changed

* Bugfix: Sec+2.0 doors not opening or closing. Issue https://github.com/ratgdo/homekit-ratgdo/issues/305

## v3.3.6 (2025-10-12)

### What's Changed

* Bugfix: HomeKit pairing failed with out-of-compliance error. https://github.com/ratgdo/homekit-ratgdo/issues/300
* Bugfix: Web wage status occasionally getting out-of-sync with actual light/lock/door state.
* Bugfix: Door open/close duration calculation not handling cases where door reverses before reaching open/close state.
* Bugfix: Setting syslog port not taking effect until after reboot. https://github.com/ratgdo/homekit-ratgdo/issues/304
* Bugfix: do not attempt to act on Sec+2.0 packet that failed to decode. Issue https://github.com/ratgdo/homekit-ratgdo32/issues/106
* Feature: Change WiFi and MDNS hostname when user changes GDO name. https://github.com/ratgdo/homekit-ratgdo32/issues/93
* Feature: Add clipboard copy icon to IP address and mDNS name.
* Other: Detect (but do not support) 0x37 wall panels like LiftMaster 398LM. https://github.com/ratgdo/homekit-ratgdo32/issues/95
* Other: ESP8266 (original ratgdo) only... suspend GDO communications during HomeKit pairing process.
* Other: ESP8266 (original ratgdo) only... move more constants into PROGMEM and optimize use of system stack.

## v3.3.5 (2025-09-28)

### What's Changed

* Bugfix: Add error handling for a blank SSID... force boot into Soft AP mode, https://github.com/ratgdo/homekit-ratgdo/issues/295
* Bugfix: Buffer overrun that caused Improv setup to fail, https://github.com/ratgdo/homekit-ratgdo/issues/298
* Bugfix: Aog messages that are truncated for exceeding buffer size not null terminated
* Other: Add simple serial console CLI (when HomeSpan CLI disabled) to allow setting debug level, displaying saved logs and request reboot.

## v3.3.4 (2025-09-27)

### What's Changed

* Bugfix: Activity LED blink was not obeying user preferences (e.g. always off). https://github.com/ratgdo/homekit-ratgdo/issues/292
* Bugfix: Ignore implausibly long door opening / closing times. https://github.com/ratgdo/homekit-ratgdo32/issues/98
* Bugfix: Room occupancy state not set on motion (ratgdo32 only). https://github.com/ratgdo/homekit-ratgdo32/issues/96
* Feature: Allow user selection of Syslog facility number (Local0 .. Local7). https://github.com/ratgdo/homekit-ratgdo32/issues/94
* Feature: Add MDNS service for _http._tcp to allow local network name discovery. https://github.com/ratgdo/homekit-ratgdo32/issues/93
* Other: Disable HomeKit and garage door communications during OTA firmware update.
* Other: Miscellaneous stability improvements.

## v3.3.3 (2025-09-20)

### What's Changed

* Bugfix... Date and time on web page now displayed in the time zone of the server (NTP server feature must be enabled).
* Bugfix... Log level was not getting set correctly (should take effect immediately but it required a reboot).
* Bugfix... Park assist laser was not activating on vehicle arrival (since v3.3.0).
* Bugfix... Displaying last reboot log was missing time stamps.
* New Feature... last door open and close date and time is displayed under opening/closing status (NTP server feature must be enabled).
* Other... Add a "home" button to system logs page because iOS and iPad OS 26 have removed the "done" button.

## v3.3.2 (2025-09-14)

### What's Changed

* Other... Add release notes to firmware update dialog.
* Other... Reduce unnecessary network traffic during firmware update

## v3.3.1 (2025-09-13)

### What's Changed

* Bugfix... Updating from GitHub was not finding the firmware download file.

## v3.3.0 (2025-09-13)

Version 3.3.0 is a significant upgrade for ESP32-based ratgdo boards. Almost all source files for the ESP8266 and ESP32 versions of ratgdo have been merged which results in minor changes to the underlying features and function for ESP32 versions. The main benefit is for the original ESP8266-based ratgdo boards.

While source files have been merged there remain significant differences between the two board types, most notably in the library used to communicate with HomeKit which are completely different.

* Before an Over-The-Air (OTA) upgrade it is good to first reboot your current version.

### What's Changed

* Other... Significant source code changes to support move towards single code base for ESP8266 and ESP32
* Other... Change garage door communications from using GDOLIB library to same code as used for ESP8266

## v3.2.1 (2025-07-??)

### What's Changed

* Bugfix: IPv6 support should now be working (updated HomeSpan to release 2.1.3).
* Bugfix: Boot safely when no GDO connected (updates GDOLIB to release 1.2.1).

## v3.2.0 (2025-07-04)

### What's Changed

* Bugfix: Doors without obstruction sensor may not respond to door action CLOSE commands, use TOGGLE instead (Issue #81).

## v3.1.12 (2025-06-15)

### What's Changed

* Bugfix: Sec+ 1.0 doors may not close at end of time-to-close delay (Issue #77).

## v3.1.11 (2025-06-13)

### What's Changed

* Feature: Make IPv6 optional, disabled by default.

## v3.1.10 (2025-06-08)

### What's Changed

* Feature: Enable IPv6 (PR #74) with thanks to https://github.com/apearson

## v3.1.9 (2025-05-11)

### What's Changed

* Bugfix: Hostname not set correctly to comply with RFC952 (Issue #72)
* Bugfix: Door close duration not reported correctly on web page
* Other: Add console CLI command to allow setting debug message log level
* Other: Add console CLI command to facilitate testing moving door to position between 0% and 100%
* Other: Update to use version 2.1.2 of upstream HomeSpan library
  
## v3.1.8 (2025-04-27)

### What's Changed

* Bugfix: show motion status and controls when any motion trigger type is set
* Bugfix: room occupancy and motion reset time not working as expected

### Known Issues

* Still testing... Future updates MAY include breaking changes requiring a flash erase and re-upload.

## v3.1.7 (2025-04-27)

### What's Changed

* Feature: Allow user setting to disable light flashing during time-to-close
* Feature: Add a HomeKit occupancy sensor triggered by motion that is active for user specified duration between 0 and 120 minutes, Requested in issue #45
* Bugfix: Do not run setup function(s) if already run.  Hope that this fixes issue #51
* Bugfix: Obstruction sensor not triggering HomeKit motion, fix issue #65
* Other: Additional error checking and changes to log verbosity for some messages.

### Known Issues

* Still testing... Future updates MAY include breaking changes requiring a flash erase and re-upload.

## v3.1.6 (2025-04-01)

Version 3.1.x include major change to garage door opener (GDO) communications.  This has major benefit in separating out the details of communicating with the garage door from HomeKit and the ratgdo user interface, greatly simplifying our code.

### What's Changed

* Feature: Allow user setting for dry contact debounce timer from 50ms to 1000ms
* Bugfix: HomeKit door status not always correct, reported in issue #57
* Bugfix: Fis time-to-close light flashing to work as intended (flash every 1/2 second)

## v3.1.5 (2025-03-31)

Version 3.1.x include major change to garage door opener (GDO) communications.  This has major benefit in separating out the details of communicating with the garage door from HomeKit and the ratgdo user interface, greatly simplifying our code.

### What's Changed

* Bugfix: Dry contact wall panel button not working, fixes issue #57

### Known Issues

* Still testing... Future updates MAY include breaking changes requiring a flash erase and re-upload.

## v3.1.4 (2025-03-30)

Version 3.1.x include major change to garage door opener (GDO) communications.  This has major benefit in separating out the details of communicating with the garage door from HomeKit and the ratgdo user interface, greatly simplifying our code.

### What's Changed

* Feature: Allow selection between software serial port emulation and hardware UART.  May help with issue #48
* Feature: Add debug terminal command to print out buffered message log
* Bugfix: Default to always use ratgdo's own timer for door time-to-close (TTC) and not the TTC built-in to garage door opener.  Partially fixes issue #50
* Bugfix: Remove user interface setting for built-in time-to-close, also addresses issue #50
* Bugfix: Garage door opening/closing status not reported correctly to HomeKit, fixes issue #53
* Buffix: Sec+ 1.0 garage door was unexpectedly opening on reboot when switching between hardware UART and s/w serial
* Other: Add additional debug and error checking to assist with fixing issue #51

### Known Issues

* Still testing... Future updates MAY include breaking changes requiring a flash erase and re-upload.

## v3.1.0 - v3.1.3 (2025-03-07)

Version 3.1.x include major change to garage door opener (GDO) communications.  This has major benefit in separating out the details of communicating with the garage door from HomeKit and the ratgdo user interface, greatly simplifying our code.

As this is a major change, thorough testing is required.

### What's Changed

* Feature: Updated [HomeSpan](https://github.com/HomeSpan/HomeSpan) to version 2.1.1
* Feature: Use new [library](https://github.com/dkerr64/gdolib) for garage door communications
* Feature: For Sec+2.0 use GDO's built-in Time-to-Close (TTC).  Option on user interface to disable and use ratgdo timer.
* Feature: Add user option to disable HomeKit motion and occupancy accessories for vehicle presence.
* Feature: Add door opening and closing duration to web page (calculated first time door operated after reboot).
* Feature: Added message log level to user interface, defaults to INFO.
* Bugfix: Dry contact should be working now, fixes issue #41
* Other: Replace all our RINFO()/RERROR() message log macros with standard ESP_LOGx() macros.

Note: The built-in TTC feature operates slightly differently than ratgdo's timer.  If you set the TTC to e.g. 20 seconds, then on requesting a door close it will wait, in silence, for 20 seconds then sound its internal beeper and flash the lights for 10 seconds before closing the door... thus 30 seconds before the door closes.  The TTC timer in ratgdo will immediately sound its buzzer and flash lights, and close the door after 20 seconds.

### Known Issues

* Still testing... Future updates MAY include breaking changes requiring a flash erase and re-upload.

## v3.0.7 (2025-02-07)

### What's Changed

* Feature: Report door open/close cycle count and emergency backup battery charging/full status to web page (Sec+2.0 only).
* Bugfix: Problem with time-to-close and Sec+1.0 on doors with digital wall panel, issue #35
* Other: Support logging of ESP_LOGx() messages through our logger facility.

### Known Issues

* Still testing... Future updates MAY include breaking changes requiring a flash erase and re-upload.

## v3.0.6 (2025-01-17)

### What's Changed

* Bugfix: Crash in esp_timer.c possibly related to multi-thread use of Ticker for LED timer (Issue #30).
* Bugfix: Motion sensor status should not show if there is no motion sensor.
* Bugfix: Crash reported at end of time-to-close delay (Issue #32).
* Bugfix: Could not set vehicle threshold above 200cm
* Feature: Set default time-to-close delay to 5 seconds and add warning if user selects lower value (Issue #33).
* Feature: Dynamically create HomeKit QR setup ID, and QR code graphic for pairing.

### Known Issues

* Still testing... Future updates MAY include breaking changes requiring a flash erase and re-upload.

## v3.0.5 (2025-01-05)

### What's Changed

* Feature: Add user setting to enable/disable parking assist laser, and set duration of assist laser.
* Feature: Added support to save and view message log on crash (Issue #2).
* Bugfix: Remove multiple copies of web page content from the firmware binary.
* Bugfix: Use 64-bit integer to handle milliseconds since last boot.
* Bugfix: Handle more possible return codes from vehicle distance sensor.
* Bugfix: Door status incorrectly reported to HomeKit if close requested for already closed door (Issue #28).
* Bugfix: Last door change date/time was not always been set correctly after reboot.
* Bugfix: Activity LED options not correctly shown in web page.
* Bugfix: Activity LED constantly on with Sec+ 1.0 protocol.
* Bugfix: Remove wait for incoming serial packet before starting to detect Sec+ 1.0 digital wall panel.
* Updated copyright statement(s) to include year 2025.

### Known Issues

* Still testing... Future updates MAY include breaking changes requiring a flash erase and re-upload.

## v3.0.4 (2024-12-21)

### What's Changed

* Feature: Add HomeKit light switch and web page button for parking assist laser
* Feature: Change web page separated buttons for on/off, open/close, etc. to single buttons

### Known Issues

* Still testing... Future updates MAY include breaking changes requiring a flash erase and re-upload.

## v3.0.3 (2024-12-19)

### What's Changed

* Bugfix: Soft AP list of available WiFi networks not properly terminated
* Bugfix: Setting static IP address did not set correct subnet mask
* Bugfix: Crash in soft AP because memory buffer was not allocated
* Feature: Add support Improv-based WiFi provisioning
* Feature: Add the 10 minute timeout on soft AP mode
* Feature: Add the check for WiFi connectivity 30 seconds after change to static IP

### Known Issues

* Still testing... Future updates MAY include breaking changes requiring a flash erase and re-upload.

## v3.0.2 (2024-12-16)

### What's Changed

* Feature: Dry contact support, with thanks to @tlhagan
* Feature: Add support for HomeKit Identify characteristic
* Feature: Support for ratgdo32 as well as ratgdo32-disco
* Bugfix: Vehicle distance sensor logic

### Known Issues

* Still testing... Future updates MAY include breaking changes requiring a flash erase and re-upload.

## v3.0.1 (2024-12-11)

### What's Changed

* Feature: Beeps during time-to-close delay
* Feature: Vehicle presence, arriving, departing sensing, and parking assist laser
* Bugfix: Web-based flash installer now working
* Bugfix: OTA update from GitHub now working
* Bugfix: Blue LED was not blinking
* Bugfix: Device name not initialized to default on startup

### Known Issues

* Still testing... Future updates MAY include breaking changes requiring a flash erase and re-upload.

## v3.0.0 (2024-11-30)

### What's Changed

* New release for Ratgdo32 - DISCO

### Known Issues

* THIS IS PRE-RELEASE FIRMWARE for testing purposes. Future updates MAY include breaking changes requiring a flash erase and re-upload.

