# bringup-2026-12-09

Program SCV2_Firmware.bin at 0x08000000 with verify. Maximum application size 116 KiB. Preserve flash pages 58-63 (crash journal and calibration). Apply only nSWBOOT0=0, nBOOT0=1, nBOOT1=1 differences; no mass erase. ELF and HEX are matching debug/programming alternatives.

Keep the DC bus off while programming/resetting. See manifest.json, the target profile and SHA256SUMS before programming. These are the exact bench-tested images, published directly without CI or release tags. Telemetry/boot was checked with the DC bus off; this is not robot-load qualification. No device-specific calibration or private run logs are included.
