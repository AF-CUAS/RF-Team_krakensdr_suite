# sik - drone telemetry: SiK radios + MAVLink

Telemetry radios running the SiK firmware (3DR, Holybro, mRo, RFD900; 433 / 868 /
915 MHz) and the MAVLink in them. Every hop inside the VFO's 2.4 MHz is read; the
radios hop over the whole band (902-928 MHz in the US), so roughly a tenth of the
packets are heard at any tuning.

- Air: GFSK (deviation = the air rate, 159 kHz at most), 16 preamble nibbles, sync
  2D D4, net ID (2 bytes), length, data + 2 byte trailer, CRC-16; everything after
  the sync XORed with PN9. Facts from the BSD-licensed SiK firmware's register
  settings and the Si443x data sheet; own code. The whitening was checked by hand
  against two captures of real radios quoted on the web (the ArduPilot forum's: its
  author had set net ID 20 and it reads 20; the MAVLink group's reads net ID 25 and
  then a MAVLink 2 start byte).
- The CRC's exact form (poly 0x8005, tried with both start values) is NOT checked
  against a real radio. It is not needed: a packet counts when it passes or when a
  MAVLink frame in it passes MAVLink's own CRC (mavlink.io; `mav_crc.hpp`: its
  CRC_EXTRA of the ardupilotmega dialect). Without the packet CRC a network counts
  from the third packet on.
- Read: type, autopilot, armed, position, height, speed, heading, status texts.
- Talkers: `Net <id> sys <n>` per MAVLink system, as the aircraft and its ground
  station share a network and a frequency plan. A network with no MAVLink read
  (MAVLink mode off, serial data of another kind) is one talker, both ends mixed.
- Not read: ECC (Golay) mode, encrypted links (nothing is decrypted), Manchester,
  air rates below 16 kbit/s, RFD900x / RFD900ux firmware (another radio chip; untested).

Tests (synthetic only, `tools/sik_gen.py`: 3 transmitters, 5 antennas, overlapping
in time; `decoder --file x.cu8 --channels 5 --uca 0.12`): 64 kbit/s every
packet, 128 kbit/s MAVLink 1 only 88 of 114 (its weak point: not looked into);
bearings 60.0 / 200.0 / 310.0; noise: nothing. The debug-playback entry itself was not
generated (no scipy on the test machine). 13-18 % of
real time on an x86_64 PC. Not heard on the air yet.
