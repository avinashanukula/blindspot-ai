# Known System & Hardware Limitations

1. **Physical Hardware Integration is `HARDWARE-UNVERIFIED`:**
   All Mode B tests currently use documented V1.03 binary frames, recorded captures, and an injected `FakeSerialPort`. Real-world UART streaming, noise, multipath, and environmental clutter on an actual HLK-LD2451 sensor remain untested until bench hardware arrives.

2. **No Raw RF / ADC / Point-Cloud Access:**
   The HLK-LD2451 runs internal FMCW signal processing on-module and outputs processed target tuples over UART (`angle`, `distance`, `direction`, `speed`, `SNR`). It does **not** expose raw ADC samples, IQ data, beat frequency $f_b$, chirp slope $S$, exact sweep bandwidth $B$ (only `< 200 MHz`), or 3D point clouds.

3. **Integer Quantization in V1.03 UART Frames:**
   In the documented 5-byte target record, distance is reported in integer `1 m` steps, speed in integer `1 km/h` steps, and azimuth angle in `1°` steps (`raw - 0x80`). Sub-metre range precision and sub-km/h speed resolution cannot be obtained directly from single raw frames.

4. **No Checksum in Report Frames:**
   HLK-LD2451 V1.03 report frames (`F4 F3 F2 F1 ... F8 F7 F6 F5`) carry no CRC/checksum byte (`HAS_CHECKSUM = False`). Frame integrity relies on header/tail markers, payload length consistency (`2 + 5*N`), and field-value validation.

5. **Single-Sensor FOV & Elevation Blindness:**
   A single HLK-LD2451 covers horizontal `±15°` and vertical `±7°` with **no elevation angle output**. One side-mounted sensor cannot observe the opposite side of a heavy vehicle, and `zone_configuration.py` marks unobservable zones `UNAVAILABLE`.

6. **Heavy-Vehicle Articulation & Multipath Not Modeled:**
   Tractor-trailer articulation angles, wet-road spray clutter, and metallic trailer multipath reflections are not modeled in the prototype simulator and require empirical field trials.

7. **Not Certified for Safety-Critical Control:**
   This repository is a standalone driver-assistance research prototype. It is **not** ISO 26262 / UNECE R151 certified and must **never** drive braking, steering, or throttle actuators.

