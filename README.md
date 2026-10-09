# AstroidDriverC
Astroid Driver C is an INDI driver to communicate with a telescope mount based on arduino.

Dependencies:
```
sudo apt install build-essential devscripts debhelper fakeroot cdbs software-properties-common cmake
sudo add-apt-repository ppa:mutlaqja/ppa
sudo apt install libindi-dev libnova-dev libz-dev libgsl-dev
```
Installation:
```
mkdir build
cd build
cmake -DCMAKE_INSTALL_PREFIX=/usr -DCMAKE_BUILD_TYPE=Debug ../
make
sudo make install
```

## Satellite tracking

The driver tracks artificial satellites with the standard INDI properties (`SAT_TLE_TEXT`,
`SAT_PASS_WINDOW`, `SAT_TRACKING_STAT`). In KStars, right-click a satellite, then *Mount* →
*Track satellite*.

- `SAT_TLE_TEXT` accepts a TLE (2 lines, or 3 with the name) or a CCSDS OMM (KVN, XML or
  CelesTrak JSON). The format is detected automatically. Orbits are propagated with SGP4/SDP4
  (Vallado's reference code, in `third_party/sgp4`).
- `SAT_PASS_WINDOW` selects the first pass that overlaps the window. If no window is set, or if it
  is over, the driver takes the next pass within 24 h.
- `SAT_SEGMENT`: the mount never flips during a pass. It tracks either from rise to the meridian, or
  from the meridian to set. It moves to the point where the satellite will be, waits for it, then
  tracks it. Tracking stops at the meridian or at set (altitude 0°), and the mount goes back to
  normal tracking.
- During tracking, pulse guiding and manual motions (N/S/E/W) shift the tracked position.
  `SAT_CORRECTION_MODE` sets how they are applied:
  - *HA/DE*: offsets on the mount axes;
  - *Orbit* (for manual motions): W/E puts the clock ahead/behind along the orbit, N/S shifts the
    orbit plane;
  - *HA/DE projected on orbit*: the HA/DE command is split into a clock offset and a plane offset.
    With an autoguider, use this mode or *HA/DE*.
- `SAT_OFFSETS` shows the accumulated offsets, which can also be edited. They are kept from one pass
  to the next for the same object. `SAT_OFFSETS_RESET` clears them.
- `SAT_INFO` shows altitude, azimuth, tracking error, apparent speed, and the time until the
  segment starts and ends.
- Positions include mean atmospheric refraction. They are computed from the system clock: keep it
  synchronised (NTP). The driver warns if the client time (`TIME_UTC`) differs by more than 2 s.
- If the mount stops answering during tracking, the driver stops satellite tracking and sends
  sidereal tracking.
