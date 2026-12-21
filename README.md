# fpvcore

fpvcore is the game-independent core of the libfpv FPV drone plugins. It is a C++23 static
library. It contains the code of the SkyrimFPV plugin that does not use a game API. The
Fallout 4 plugin and the Skyrim plugin use it as a git submodule.

fpvcore does not contain hooks, rendering, or game RE. Each game plugin supplies these parts.

## Contents

All headers are in `include/fpvcore/`. The namespace is `fpvcore`.

| Header | Purpose |
|---|---|
| `FpvLoader.h` | Loads `libfpv.dll` at run time and gets its functions. Checks the ABI version. |
| `VersionCore.h` | Reads the libfpv version text and compares it with the header version. |
| `Settings.h` | Reads the settings from the INI file of the plugin. |
| `KeyMap.h` | Gives the libfpv key for each keyboard key code of the game. |
| `KeyGate.h` | Sends flight keys to libfpv. Only a new key press during a flight goes down in libfpv. |
| `FlightMode.h`, `FlightInput.h` | Sets the flight mode (acro, angle, horizon) through the Betaflight AUX2 range. Sets the keyboard switches to a known state at flight start. |
| `InputSource.h` | Rules for the input source of libfpv (radio, gamepad, keyboard, host). |
| `GameControls.h` | Declares the plugin actions "Exit FPV" and "Reset drone" to libfpv. |
| `GamepadGate.h` | Removes the gamepad mapping of the game during a flight and puts it back after. |
| `Coords.h` | Vector and quaternion math. Gives the libfpv coordinate system. |
| `FlightMath.h` | Camera math of the FPV view: FOV, frame time, camera rotation, camera root. |
| `EnvironmentCore.h` | Water drag, water damage, and weather wind for libfpv. |
| `FrameDriver.h` | Runs the flight once per game frame, on the main thread only. |
| `ExitTaskDispatch.h` | Ends a flight from a queued task, safely across sessions. |
| `OverlayCore.h` | Data of the libfpv F8 overlay: draw data copy, snapshots, states, input routing, text, cursor. |
| `OsdCore.h` | When the Betaflight OSD shows, and in which style. |
| `VideoCore.h` | Lens and video feed data of libfpv. |
| `Audio.h` | Plays the audio of libfpv (`fpv_audio_read`) through the Windows audio API (winmm). |
| `Utf8.h` | Gives the UTF-8 text of a path. |

## Game-specific values

fpvcore does not know the values of a game. The consumer supplies them:

| Value | Where | Skyrim example |
|---|---|---|
| Game units per metre | `Coords::System(unitsPerMeter)`, `Environment::WeatherWind(..., unitsPerMeter)` | `1 / 0.0142875` |
| Keyboard key codes | `KeyMap` for `KeyGate` and `SettingsSpec::keys` | `KeyMaps::DirectInputScanCodes()` |
| Overlay keys | `KeyMap::Overlay(code)` | `KeyMaps::DirectInputScanCodes()` |
| FOV reference aspect | `FlightMath::WorldFovFromVertical(fov, aspect)` | `16 / 9` |
| Camera matrix columns | `FlightMath::CameraRotation(forward, up, columns)` | `FlightMath::kGamebryoCameraColumns` |
| Game control names | `GameControls::Names` | `skyrimfpv.exit_fpv`, `skyrimfpv.reset_drone` |
| INI section, default keys, reserved keys, ray layer, libfpv path | `SettingsSpec` | `General`, 199/19/50, Esc and console, 30, `SkyrimFPV/libfpv.dll` |
| INI file | `Settings::LoadFromFile(path, spec)` | `SkyrimFPV.ini` |

fpvcore uses one axis convention: +X east, +Y north, +Z up. A heading of 0 is north. A
positive heading turns clockwise when you look from above. Make sure that your game uses
this convention before you use `Coords.h`.

### Key codes

libfpv wants physical key positions (see `fpv_key` in `libfpv.h`). DirectInput scan codes
are physical positions. Use `KeyMaps::DirectInputScanCodes()` for a game that gives
DirectInput scan codes (Skyrim).

Windows virtual-key codes are not physical positions. They change with the keyboard layout.
For a game that gives virtual-key codes (Fallout 4), convert each code to a scan code first.
Use `MapVirtualKeyW(vk, MAPVK_VK_TO_VSC_EX)`. An extended key `0xE0xx` becomes the DirectInput
code `0x80 | xx`. Then use `KeyMaps::DirectInputScanCodes()`. You can also give your own
`KeyMap`.

### Files

fpvcore writes no files. It does not write the shared files of libfpv in `%APPDATA%\libfpv`.
The settings are in the INI file of the plugin. The plugin gives the path of this file.

## Use fpvcore in a plugin

1. Add fpvcore as a git submodule, for example at `extern/fpvcore`.
2. Add it to your CMake project:

   ```cmake
   # Optional: use the libfpv headers that you already have.
   set(FPVCORE_LIBFPV_INCLUDE_DIR "${CMAKE_SOURCE_DIR}/extern/libfpv/include" CACHE PATH "")
   add_subdirectory(extern/fpvcore)
   target_link_libraries(MyPlugin PRIVATE fpvcore::fpvcore)
   ```

3. Include the headers as `<fpvcore/Name.h>`.
4. Add `simpleini` to the vcpkg manifest of your plugin. fpvcore finds `SimpleIni.h` with
   `find_path`.

The target `fpvcore` gives these compile definitions to its consumers: `LIBFPV_STATIC`,
`NOMINMAX`, `WIN32_LEAN_AND_MEAN`. It links `winmm`. It does not link libfpv: `FpvLoader`
loads `libfpv.dll` at run time.

### Cache variables

| Variable | Default | Purpose |
|---|---|---|
| `FPVCORE_LIBFPV_INCLUDE_DIR` | empty | The folder with `libfpv.h`. Empty: `extern/libfpv/include` (the submodule). |
| `FPVCORE_BUILD_TESTS` | `ON` when fpvcore is the top-level project, else `OFF` | Builds the tests and adds them to CTest. |
| `FPVCORE_LIBFPV_BIN` | empty | The folder with `libfpv.dll` for the libfpv tests. Empty: CTest skips these tests. |

If you set `FPVCORE_LIBFPV_INCLUDE_DIR`, you do not need the libfpv submodule of fpvcore.

## Build and test

Requirements:

- Windows x64, Visual Studio 2022 (MSVC), CMake 3.25 or later.
- vcpkg. Set the environment variable `VCPKG_ROOT` to the vcpkg folder.
- The libfpv submodule (only if you do not set `FPVCORE_LIBFPV_INCLUDE_DIR`):
  `git submodule update --init extern/libfpv`. Do not use `--recursive`.

Commands:

```sh
cmake --preset vs2022 -DFPVCORE_LIBFPV_BIN=<folder with libfpv.dll>
cmake --build --preset release
ctest --preset release
```

The `debug` build preset and the `debug` test preset use the Debug configuration.

The logic tests need no DLL. The libfpv tests load `libfpv.dll` from `FPVCORE_LIBFPV_BIN`.
Use a split build of libfpv. If `FPVCORE_LIBFPV_BIN` is empty, CTest shows these tests as
"Skipped". They never pass without the DLL. If the variable is set and the DLL is not there,
the tests fail.

If the first configure fails with "rename_or_delete ... being used by another process", run
the configure again. If it fails again, add
`-DVCPKG_OVERLAY_PORTS=<VCPKG_ROOT>/ports/simpleini` one time.

## Licence

GPLv3 with the Modding and Linking exceptions. See `LICENSE` and `LICENSE-EXCEPTIONS.md`.
