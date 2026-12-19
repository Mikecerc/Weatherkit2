# WeatherKit V2 Base Station

An 800 × 480 LVGL console for a Flint gateway and six simulated Michigan stations. The ESP32-P4 firmware and SDL2 executable compile the same C++ map renderer, lightning solver, mock mesh and three screens. The generated terrain and vector archives ship together in `sim/data/`.

## Run on a PC

On the workstation used for bring-up, launch the built Windows simulator directly from PowerShell.

```powershell
.\build_win\weatherkit.exe
```

Use a C++17 compiler, CMake 3.20+, Git, SDL2 development files, libjpeg-turbo and nlohmann/json. The first simulator configure fetches LVGL 9.5.0. To use a local checkout instead, add `-DFETCHCONTENT_SOURCE_DIR_LVGL=/absolute/path/to/lvgl` to the configure command. The included tile pack works offline.

On Ubuntu or WSL with WSLg, install the prerequisites once.

```sh
sudo apt install build-essential cmake git libsdl2-dev libjpeg-dev nlohmann-json3-dev
```

From this directory, build, test, and launch in one command.

```sh
cmake -S sim -B build_sim -DCMAKE_BUILD_TYPE=Release && cmake --build build_sim --parallel && ctest --test-dir build_sim --output-on-failure && ./build_sim/weatherkit
```

For a native Windows build, use a Visual Studio developer shell with CMake, Git and vcpkg. Run these commands from this project directory in PowerShell.

```powershell
vcpkg install sdl2:x64-windows libjpeg-turbo:x64-windows nlohmann-json:x64-windows
cmake -S sim -B build_msvc -A x64 "-DCMAKE_TOOLCHAIN_FILE=$env:VCPKG_ROOT/scripts/buildsystems/vcpkg.cmake"
cmake --build build_msvc --config Release --parallel
ctest --test-dir build_msvc -C Release --output-on-failure
.\build_msvc\Release\weatherkit.exe
```

The map opens over Flint at 4.5×. Drag to pan and zoom from 1× to 1024× with the mouse wheel, a pinch gesture, or the on-screen buttons. At 1024× the view is about 650 m wide at Kettering University. Tap a station to open its readings directly above the marker. The card follows the station through pan and zoom, flips below it near the upper edge, and hides when the station leaves the viewport. Tap the map background to dismiss the card.

**Map Layers → Contour lines** shows elevation contours on a flat background. **Major roads** adds the statewide highway network. **OpenStreetMap roads** adds local streets and campus paths as you zoom in. Both road layers are off by default. The layers menu also controls cities and landmarks, latitude/longitude gridlines, and lightning uncertainty boundaries. The signal and gear icons open Status and Settings. Tap the active icon again to return to the map. The RF topology switch is in Status.

In **Settings → Simulation**, select **Start simulation** when the base station is using live data. Choose **Place stations**, tap the map to add stations, and select **Done**. Choose **2 sensors** or **3 sensors**, then use the station selectors to assign the stations that report each strike. **Trigger demo strike** uses the simulated storm near Flint. **Place strike** lets you tap a location to test your own station layout. The mock sensors report at distances up to 40 km. With two reports, the map can show two possible locations. Three reports can produce a unique estimate and an uncertainty boundary.

Settings and the RGB palette are saved together in `settings.json` in the process working directory. A positional argument overrides the terrain path, e.g. `./build_sim/weatherkit /path/to/tiles.pak`. The executable can also read `data/tiles.pak` beside it. `--smoke` exercises navigation with simulated pointer events and exits. CTest uses SDL's dummy video driver for that test.

The default pack stores the Michigan overview and higher-resolution terrain from Saginaw through Flint to metro Detroit. It masks out-of-state land and preserves both Michigan peninsulas. The finest regional tiles sample the terrain at roughly 40–46 m per pixel. The renderer interpolates those samples at campus zoom; streets and paths use vector geometry with separate coordinates.

The earlier USGS/OSM survey pair is included in `sim/data/survey/`. To open it from this directory, run:

```powershell
.\build_win\weatherkit.exe sim/data/survey/tiles.pak
```

| Offline map pair | Terrain bytes | Vector bytes | Flash payload |
|---|---:|---:|---:|
| Michigan with southeast regional detail | 5,156,799 | 2,016,058 | 7,172,857 |
| Legacy USGS and OpenStreetMap survey | 291,208 | 1,782,918 | 2,074,126 |

Both variants work offline. Flash the two files from the same directory. For the survey variant, substitute `sim/data/survey/` for `sim/data/` in both partition writes. The OSM database is © OpenStreetMap contributors and is distributed under the Open Database License. [OSM copyright and licensing](https://www.openstreetmap.org/copyright)

## ESP32-P4-Pico

Use an activated ESP-IDF 5.5.5 shell for the locked build. The managed dependencies include the Waveshare ESP32-P4 platform BSP, ST7701, GT911, Espressif LVGL adapter and LVGL 9.5.0. The board has 32 MB flash and 32 MB PSRAM. Read the chip revision printed by esptool and select the matching revision in **Component config → Hardware Settings → Chip revision**. IDF 5.5.5 defaults to v3.1. Earlier engineering samples require a different revision selection. [Waveshare Pico revision guide](https://docs.waveshare.com/ESP32-P4-Pico/FAQ)

```sh
idf.py set-target esp32p4
idf.py menuconfig
idf.py build
```

In **Board Support Package (ESP32-P4) → Display → Select LCD type**, verify **Waveshare 4.3-DSI-TOUCH-A Display**, RGB565 and three panel framebuffers. Confirm 32 MB flash, PSRAM, the custom partition table and 64-byte LVGL draw-buffer alignment. The BSP initializes the 480 × 800 ST7701 panel and GT911 touch device. The public Espressif adapter registers the display with 90° rotation, PSRAM partial draw buffers and the triple-buffer partial mode. The touch input mirrors physical X and swaps axes to match. [Waveshare BSP](https://components.espressif.com/components/waveshare/esp32_p4_platform)

The **LVGL configuration → Rendering Configuration → Use Espressif's PPA accelerator for ESP SoCs** setting (`CONFIG_LV_USE_PPA`) controls LVGL draw acceleration, the adapter drawing acceleration request and the map scaler. Disabling it selects bilinear map scaling. The adapter manages panel rotation separately. The default terrain uses LVGL’s internal LZ4 decoder and a shared 16-level RGB565 lookup table. JPEG archives select the IDF hardware decoder. Both paths feed the same tile cache. Above a 768-pixel scaled tile extent the renderer filters and interpolates just the visible source window across tile boundaries. The firmware routes the brightness slider through the BSP and stores settings in the NVS namespace `weatherkit`.

### Flash the application and terrain

New build directories select the Waveshare **4.3inch DSI LCD** sold for Raspberry Pi (800 × 480, SKU 16239). This uses the single-lane ICN6211 bridge and its I²C touch controller. Use `idf.py -D WK_PI_DSI_LCD=ON build` to update an existing build directory for this panel, or set `WK_PI_DSI_LCD=OFF` for the ST7701 BSP panel described above.

The Raspberry Pi display profile stays on the touch calibration screen until you tap the three `+` targets as they appear. The base station stores the calibration in NVS and opens the map. Drag with one finger to pan, then pinch or use the on-screen `+` and `−` buttons to zoom.

For headless bring-up, turn off **WeatherKit base station → Initialize the local display** in menuconfig. Startup reports display and touch errors over serial. A failed display probe leaves the base station running headless, and a touch initialization error leaves the display running without touch. Keep the simulated radio and GPS option enabled when those modules are absent.

Run these examples in an activated IDF shell. Substitute the actual serial port for `COM7`. Close the monitor before writing the vector partition.

```sh
idf.py -p COM7 flash
python "$IDF_PATH/components/partition_table/parttool.py" --port COM7 write_partition --partition-name map_vectors --input sim/data/vectors.pak
idf.py -p COM7 monitor
```

In PowerShell, use `"$env:IDF_PATH/components/partition_table/parttool.py"`. With the supplied partition layout, the equivalent direct write is:

```sh
python -m esptool --chip esp32p4 --port COM7 write_flash 0x1000000 sim/data/vectors.pak
```

The 2 MiB vector partition starts at `0x1000000`. The contour-only display uses this archive and leaves the legacy raster partition at `0x800000` idle.

## Generate map assets

To restore the measured survey contours into a regional vector archive while preserving its roads and places, install `lz4` and run:

```sh
python tools/gen_vector_map.py --restore-contours sim/data/vectors.pak sim/data/survey/vectors.pak --output sim/data/vectors.pak
```

The result wraps the WKVM v3 data in a WKVZ block. It delta-codes the vertices before lossless LZ4 compression to fit the existing vector partition. Older uncompressed WKVM archives remain readable.

Run the generators from the project directory with Python 3.10+. Download the Michigan OSM extract and the 2024 Census 1:500,000 national state boundary ZIP. The builders write the two offline packs and enforce the flash partition sizes. [Michigan OpenStreetMap extract](https://download.geofabrik.de/north-america/us/michigan.html) · [Census state boundary ZIP](https://www2.census.gov/geo/tiger/GENZ2024/shp/cb_2024_us_state_500k.zip)

```sh
python -m pip install numpy Pillow contourpy pyshp osmium
python tools/gen_map_tiles.py --fetch-usgs --regional-boundary cb_2024_us_state_500k.zip --dem-cache .build/dem --output sim/data/tiles.pak
python tools/gen_vector_map.py --fetch-all --regional --pbf michigan-latest.osm.pbf --dem-cache .build/dem --output sim/data/vectors.pak
```

The regional builder derives hillshade from USGS 3DEP elevations and blends it into the statewide relief at the edge of the detailed area. The default vector pack combines Census highways at the statewide scale with OpenStreetMap streets and paths in southeast Michigan. The shoreline vectors include Great Lakes and connecting channels from GLAHF, simplified to roughly 40 m, plus major inland lakes from Natural Earth. The contours use the statewide elevation grid at about 250 m. [Census Michigan highways](https://www2.census.gov/geo/tiger/TIGER2024/PRISECROADS/tl_2024_26_prisecroads.zip) · [GLAHF high-resolution shorelines](https://services.arcgis.com/uHAHKfH1Z5ye1Oe0/ArcGIS/rest/services/Great_Lakes_High_Resolution_Shorelines_1/FeatureServer) · [Natural Earth lakes](https://www.naturalearthdata.com/downloads/10m-physical-vectors/10m-lakes/)

To refresh the survey pair with measured elevations and OSM transport data, close any simulator using the destination archives and run:

```sh
python tools/gen_map_tiles.py --fetch-usgs --max-zoom 2 --format i4-lz4 --output sim/data/survey/tiles.pak
python tools/gen_vector_map.py --fetch-all --dem-cache .build/dem --output sim/data/survey/vectors.pak
```

The raster generator reprojects USGS shaded relief and applies a charcoal contrast curve. The vector generator downloads a 2560 × 3072 mosaic of float32 USGS 3DEP elevations, masks water, and traces 15 m isolines with marching squares. The shipped regional pack uses the survey archive’s measured 45 m index contours and 15 m intermediate intervals. Index contours appear at 1.5×. **Settings → General → Intermediate contours** adds the finer lines at 3.5× and above. Settings → Theme controls major and minor contour colors. [USGS elevations](https://elevation.nationalmap.gov/arcgis/rest/services/3DEPElevation/ImageServer) · [USGS shaded relief](https://basemap.nationalmap.gov/arcgis/rest/services/USGSShadedReliefOnly/MapServer) · [© OpenStreetMap contributors, ODbL](https://www.openstreetmap.org/copyright)

Use `--fetch-topo` alone for measured contours with bundled roads, or `--fetch-osm` for OSM roads with synthetic contours. To use an existing Michigan OSM extract with measured contours, install `osmium` and pass `--fetch-all --pbf michigan-latest.osm.pbf`. For custom hillshade, export a north-up grayscale EPSG:4326 raster and run `python tools/gen_map_tiles.py --input michigan_terrain.png --bounds 41.6,48.4,-90.5,-82.3`. Add `--format jpeg` for hardware JPEG decoding.

**Archive layout.** WKT1 v3 adds the dense overview depth to the v2 header. The first three levels cover the entire map and higher levels store only available detail tiles. The renderer samples the closest available parent for missing detail tiles. Format 0 is JPEG and format 1 is raw LZ4 over 32,768 packed grayscale bytes, high nibble first. The index lists Z/X/Y in level, row, column order with an absolute offset and length. Each tile begins on a 16-byte boundary. Both platforms accept WKT1 v1 and v2 archives.

WKVM v3 extends v2 with a regional coordinate extent. Compact path kinds 12–14 encode regional roads, local streets, and campus paths. Their visibility thresholds use whole zoom units and their vertices use the regional extent for approximately 2 m coordinate precision. Their bounds use the existing statewide index. Kinds 8–9 encode Great Lakes and inland water, and 10–11 encode index and intermediate contours. Long features are split with shared endpoints to bound local decoding. Both platforms accept WKVM v1 and v2 archives.

## External radio and GPS

### Temporary MAX-M10N UART wiring

The ESP32-P4 configuration enables **WeatherKit base station → Use temporary MAX-M10N UART GPS**. The live gateway displays position from the receiver even with hardware simulation enabled. Turn off the temporary option to use the original GPS selection.

| MAX-M10N module pad | ESP32-P4-Pico GPIO |
| --- | --- |
| 2 TXD | GPIO18, Pico pad 4, UART1 RX |
| 3 RXD | GPIO19, Pico pad 2, UART1 TX |
| 4 TIMEPULSE | GPIO54, Pico pad 1, 1PPS input |
| GND | Common ground |

Use direct jumpers when the GPS I/O is configured for 3.3 V. The driver starts from a factory 9600 baud or already configured 115200 baud link, then uses 115200 baud for binary UBX-NAV-PVT at 10 Hz. It applies the receiver settings in RAM at boot. TIMEPULSE starts at 1 Hz after the receiver has valid GNSS time. The serial console logs the first PPS edge and the first valid position fix.

For this PCB, wire LoRa RXSW to GPIO17 (Pico pad 5). The M10N option selects the PCB's LoRa assignments of MOSI 15, MISO 16, SCLK 14, CS 5, RESET 6, BUSY 3 and DIO1 4. The physical radio driver enables RXSW high for receive and CAD.

### Original SX1262 and MAX-M10S configuration

`WeatherKit base station → Use simulated radio network and GPS` defaults on. Turn it off in menuconfig after wiring both modules. The live gateway reads NAV-PVT and shows a searching or expired fix when position is unavailable. It initializes the SX1262 at 915 MHz and logs the startup self-test. Mesh scheduling and remote station reception are future LoRa-ULP integration work.

Use the GPIO numbers printed on the Pico header. Connect common ground, 3.3 V logic, and external I²C pull-ups appropriate for 400 kHz. All proposed assignments are in `components/bsp_p4/board_pins.hpp`. [Waveshare Pico header diagram](https://docs.waveshare.com/ESP32-P4-Pico#pinout-definition)

| Peripheral | Wiring |
|---|---|
| SX1262 SPI2 | MOSI 17, MISO 16, SCLK 18, CS 19, RESET 14, BUSY 15, DIO1 6 |
| MAX-M10S I²C0 | SDA 4, SCL 5, PPS 3, address 0x42 |
| Radio module internals | DIO2 controls RF switching. DIO3 supplies the TCXO. Confirm the module requires the default 1.8 V before connection. |

PHY operations and GPS polling run in task context. Register ISR-safe callbacks before enabling the application that consumes IRQs. DIO1 wakes the radio task, which reads and clears IRQ flags. The PPS callback receives the monotonic edge timestamp in microseconds. The hardware timing profile is provisional pending bench measurements.

## Extend the application

- **Terrain and overlays.** Implement `wk::IMapLayer` in `components/ui/map.hpp` and register it with `app.map.add(std::make_unique<MyLayer>())`. The draw context provides camera projection, telemetry, mesh, settings, strikes and mode. Order 0 draws terrain, 5 draws shorelines, contours, roads and places, 10–19 is reserved for weather gradients, temporal playback or storm-cell overlays, 20 draws lightning, 30 draws RF topology and 40 draws station markers. A new weather layer can inspect `frame.rf` to control its visibility.
- **LoRa-ULP.** Implement `ITelemetryProvider` and `INetworkStatusProvider` from `components/core/weather.hpp`. Publish snapshots using one monotonic millisecond clock for readings, last-seen times and packets. The live build passes the gateway feed and a separate mock provider to the UI. Subscription callbacks run after publication and outside the provider lock. The UI reads snapshots on its LVGL thread.
- **Geolocation.** `components/core/weather.cpp` groups reports by time and station, uses a local tangent-plane approximation for Michigan, and weights ranges by AS3935 bin spacing. The uncertainty half-width accounts for geometry and residuals. Degenerate geometry yields no unique estimate. The simulator and firmware both use the same solver.
- **Hardware boundaries.** `components/bsp_p4/` owns ESP-IDF headers, partition access, aligned hardware buffers, the display and NVS. `sim/` supplies the matching SDL2, libjpeg, filesystem and JSON adapters. The software bilinear scaler lives in core so the firmware can use the same fallback.

## Verification

The simulator tests decode every stored hillshade tile and exercise vector culling, lightning geometry, UBX checksum and NAV-PVT decoding, and the virtual radio contract. The SDL smoke test exercises both archive pairs, renders from the overview through 1024×, checks the Terrain toggle and campus-scale station-card anchoring, and opens Status and Settings through pointer input. Physical RF timing, GPS/PPS operation and panel interaction require a wired Pico.
