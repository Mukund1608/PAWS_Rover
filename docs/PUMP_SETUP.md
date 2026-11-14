WARNING: User confirmed pump directly onGPIO15. Dashboard and backend ON
commands disabled pending a proper driver; Off remains allowed.

# Pump and animal indicator - October21,2026

Classic ESP32 GPIO15 HIGH=ON, LOW=OFF. Connect only a 3.3V-compatible relay or
MOSFET control input; pump has separate appropriate supply and common ground.
Use suitable flyback protection for an inductive pump. GPIO15 is a boot strapping
pin and can be pulled high before setup; add an external pulldown on driver input
and check boot behavior. Firmware output defaultsLOW immediately in setup.
Do not reuse this firmware pump map on S3 (compile-time PWM conflict check).

PUMP,0/1 commands, PUMP,0/1 telemetry. Firmware500ms independent hold lease.
Dashboard accepts pump only inOff with connected ESP, separate browser ownership,
rejects driving while pump held. Browser150ms refresh; release/cancel/blur/hidden
or STOP turns off. Pi500ms lease; firmware500ms fallback. Motor watchdog preserved.
Pump never energized during deployment validation; driver hookup confirmation
was requested and is pending. All flash hashes verified, pump telemetry0,
roverOff.132 local tests pass incl pump ownership,interlocks,lease expiration.

Camera dog/cat detection already active; exposes fresh confidence for both.
Indicator uses35% detector threshold; unavailable if vision stale. Audio independent.
