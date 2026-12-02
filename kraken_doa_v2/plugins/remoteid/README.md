# remoteid - drone Remote ID in Bluetooth advertisements

ASTM F3411 Remote ID (the US FAA and EU rules) in Bluetooth 4 legacy advertisements,
1 Mbit/s GFSK on 2402 / 2426 / 2480 MHz. The bare KrakenSDR's tuners end at 1766 MHz:
**this needs the KrakenSDR Wideband**. Tune to one of the three; within 600 kHz of it
the decoder finds the channel itself.

- Read: UAS ID (serial number or registration), type, status, position, altitude,
  height, speed, track, climb; the operator's position and ID; the description. The
  drone and its operator appear on the map; a talker per drone (its ID, until that is
  heard its Bluetooth address).
- Byte layout: the standard's, as in opendroneid-core-c (Apache-2.0; facts only, own
  code). Air: the Bluetooth Core specification.
- Not read: Bluetooth 5 long range (coded PHY), Wi-Fi beacon / NAN Remote ID (many
  drones use only Wi-Fi), DJI DroneID (wider than 2.4 MHz).

Tests (synthetic only, `tools/rid_gen.py`: two drones, 5 antennas): every packet,
bearings 40.0 / 220.0, on the channel and 300 kHz beside it; 21-26 % of real time on
an x86_64 PC. Not heard on the air yet.
