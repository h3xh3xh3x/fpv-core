# Lessons for game integrations

This file collects the lessons from all libfpv game integrations. Add a lesson when you learn it.
The first part is a copy of the Skyrim port lessons (D:\code\rea\fpv-lessons.md).

# libfpv game integration: lessons from SkyrimFPV

Source project: `D:\code\rea\skyrim-fpv` (public: https://github.com/h3xh3xh3x/Skyrim-fpv, release 0.9.0, 2026-11-25).
Local-only notes there: `.ai/` (handover, backlog, memory) and `docs/` (fpv-flight.md is the full technical reference: hooks, guards, menus, logging). Read `docs/fpv-flight.md` before designing the Fallout 4 equivalents.

## 1. Settled product decisions (carry over unless the user says otherwise)

- Acro default; radio AUX2 selects mode; gamepads fly; device input on; F8 overlay in game.
- libfpv features/settings: tell the user, never work around. Never write `%APPDATA%\libfpv`.
- Pause libfpv while a menu that needs input is open.
- Long range (moving the loaded cell grid with the drone) only becomes default if full detail loads around the drone in test; else simulate radio range to keep the drone in the loaded area. The player must never be moved or damaged.
- FPV view only. Chase view / drone model / hit damage deferred.
- Flight is refused while the player is seated, sleeping or crafting; a save, load, death, world change or main menu ends the flight.
- Release: GPLv3 + CommonLib-style Modding/Linking exceptions; public repo = one squashed commit, only README.md and LICENSE-EXCEPTIONS.md as Markdown, no `.ai/`, no personal paths. Disclose AI assistance on Nexus.

## 2. Architecture that worked

- **Drive the sim from the game's main frame**, on the main thread, after the original frame call returns (Skyrim: ID 36544+0x160 -> 36564). Do not rely on SKSE task queues as a per-frame driver.
- **View = the game's free camera placed at the drone pose.** Write the free-camera state (the game's own update rewrites the camera root each frame), then write again after the player update (ID 36581) for roll. Compute the root transform from the NiCamera's relation to the root.
- **Draw in a D3D11 hook just before Present**, in this order: video/lens pass, then OSD, then libfpv's F8 overlay. Save and restore all D3D state you touch; release every reference a Get* call adds, exactly once.
- **Input hook** in the game's input dispatch: while the F8 overlay is open, the game gets no input.
- **Pure logic in `*Core.h` headers** with a game-free test harness (ctest). Every rule (menu policy, guards, version compare, math) was tested there. Keep doing this; it is also the seam for the game-agnostic core.
- **Game-agnostic core to extract now (decided):** libfpv session/loading, input source, audio, settings parsing, flight math/coords, OSD/video/overlay D3D11 renderers, menu/pause policy, version check, logging setup. Game adapters: hooks, camera/view, raycast/collision/water/wind, menus, HUD, quit/exit guards.

## 3. Hook pattern (use for every hook)

1. Refuse to install unless the exact runtime version is the verified one.
2. Resolve Address Library IDs with a **non-fatal** lookup (we added `IDDB::try_id2offset` to CommonLib; expect to need the same in CommonLibF4).
3. Check the call-site bytes (E8 + expected target, or the expected instruction) before `write_call`.
4. Log one line per hook: on/off, ID+offset, RVA. Off = feature off, never a crash.
5. Size the trampoline with a margin and update the comment when adding calls.

## 4. Engine traps we hit (check each one early in Fallout 4)

- **NaN camera persistence:** reading the camera relation from the game's world transforms (which are our previous write) keeps a NaN forever -> black world, also after the flight. Fix: keep the last good relation, refuse non-finite writes, log the first non-finite node.
- **Crosshair pick crash:** the game's crosshair raycast job sorts hits with an unguarded quicksort; a NaN hit fraction walks off the stack (stack overflow on a job thread). Fix: skip the pick during flight (no HUD, no activate).
- **Menus:** pause only for menus that need input (input context + cursor/modal/menu-context/pauses-game flags), never for always-open mod menus, HUD, cursor or our own overlay.
- **Alt-tab / focus loss:** guard the draw path; never hold plugin locks inside an SEH fault trap; defer log lines out of the draw path.
- **Quit:** end the flight in the game's single shutdown call (Skyrim: ID 36544+0x1AE -> 36551), not in the frame hook (the loop can exit without a frame when unfocused).
- **Exit crashes that are the game's own:** CharGen precache release after the texture DB shutdown (we guard it); NiSourceTexture double release in 77322 and FaceGen teardown after showracemenu (vanilla, intermittent). Always test "quit without our plugin" before blaming the plugin.
- **Long range:** the cell grid follows the player; LOD centre already follows the camera. Unloaded cells = no collision. Pin and god-mode the player if the grid is moved.
- **Water:** stacked water planes made the ray report no hit; skip water in the collision ray and model water separately (slow down, props break).
- **Turtle mode / auto-disarm:** "crash on ground" and disarms were Betaflight behaviour (turtle switch on, auto_disarm_delay). Explain, don't fix.

## 5. Tooling and process

- CommonLib fork with our patches on a named branch, pinned as a submodule (`h3xh3xh3x/CommonLibSSE-NG` @ `skyrimfpv`). For Fallout 4: fork CommonLibF4 the same way. Upstream patches later, in one batch.
- libfpv: submodule pinned to a commit; build with `tools/build_libfpv.py --download --variant split` (never `git submodule update --recursive`: nested SSH URLs and CRLF break the libfpv patches).
- Version check at load: log `[libfpv] version X (built against Y)`; a different version only warns; libfpv itself refuses on missing exports or ABI change.
- `tools/package.py`: one command builds Release and writes a reproducible zip (DLL, INI, libfpv runtime files, licences, README template).
- Crash analysis: Crash Logger + game PDBs in MO2; python capstone/pefile disassembly of the exe works when Ghidra is unavailable. Say "verified" vs "inferred" in every root-cause report.
- Logging: info = startup, hooks, state changes, warnings (~20–40 KB per session); periodic telemetry behind `bVerboseLog` (debug level, flush on debug).
- Worktrees: the main checkout could not build (patched submodule); a dedicated build worktree with deps worked. Copy the subagent's claims against the real diff: one agent reported passing tests with a broken string literal.
- PowerShell `Set-Content` garbles UTF-8 (em-dashes); `git commit -a` with paths fails. Use the Bash tool or explicit encodings.
- Keep `.ai/handover.md` current at each milestone so another agent can continue after a usage limit.

## 6. Fallout 4 starting checklist

1. New repo; add libfpv and a CommonLibF4 fork as submodules; copy the build/package tooling.
2. Extract the game-agnostic core from skyrim-fpv (section 2) into a shared library or a shared submodule; keep the Skyrim build green.
3. RE the Fallout 4 equivalents: main frame call, free camera + roll, Present hook, input dispatch, menu flags, raycast layers, water, wind/weather, crosshair/activation pick, quit shutdown call.
4. Port in the Skyrim story order: flight + keyboard, acro, radio + F8, OSD, lens/video, audio, menus/pause, water/wind, quit/exit guards, release pass.
5. Oblivion Remastered later: UE5 + D3D12; only the core carries over.

## Fallout 4 port

- Address Library on Fallout 4 next-gen (1.10.980+): most CommonLibF4 IDs are old-gen IDs. Outside VR, `IDDB::id2offset` does not require an exact match. A missing ID gives the offset of the next ID, and the plugin calls the wrong function without an error. Use a lookup that requires an exact match (fallout4-fpv patch 0001, `IDDB::try_id2offset`) and keep a table of verified next-gen IDs.
- One early 1.10.980 Address Library bin is not sorted. CommonLibF4 refuses it by its SHA-512. Tell the player to download it again.
- Fallout 4 keyboard events give Windows virtual-key codes. libfpv wants physical keys. Convert with `MapVirtualKeyW(vk, MAPVK_VK_TO_VSC_EX)` (an extended key 0xE0xx is DIK 0x80 | xx) and use `KeyMaps::DirectInputScanCodes()`.
- Fallout 4 has no input event source. Hook `BSInputEventReceiver::PerformInputProcessing`. Disable player controls with a `BSInputEnableManager` layer, not with control-map toggles.
- powerof3's PhotoModeF4 has working next-gen techniques: free-camera roll through `FreeCameraState::GetRotation`, drawing in a `HUDMenu::PostDisplay` hook, one input-enable layer.
- Check which store build the player has. Steam and GOG can have different executables and versions.

## Tooling

- vcpkg on the development machine: the first configure can fail with "rename_or_delete ... being used by another process". Configure once with `-DVCPKG_OVERLAY_PORTS=<vcpkg>/ports/<port>` for the ports that fail.
- `core.autocrlf=true` changes patch files. Use `*.patch -text` in `.gitattributes`, and check out libfpv submodules with `core.autocrlf=false`.

## Consuming fpvcore

- Set `FPVCORE_LIBFPV_INCLUDE_DIR` (CACHE FORCE) before `add_subdirectory`, so only one libfpv copy exists. Tests are off when fpvcore is not the top-level project.
- `MapVirtualKeyW(..., MAPVK_VK_TO_VSC_EX)` can give a 0xE1 prefix (Pause). It has no single scan code: map it to 0. Candidate: move `VirtualKeyToScanCode` (fallout4-fpv `F4Settings.cpp`) into fpvcore.
- The vcpkg `rename_or_delete` failure can hit any port (rsm-mmio, simpleini). The overlay must name the port that failed.
- New worktrees have no submodules. Run `git submodule update --init --reference <main checkout copy>`.
- Working trees here have CRLF while HEAD has LF. Shell heredoc edits with escapes are fragile; use an editor tool and keep the line ends.

## Address Library IDs (Fallout 4 B-3a)

- A valid ID is a weak check: a wrong ID often still lands on real code. Compare two runtimes. Same function bytes at the same ID (ignore rel32 and RIP-relative operands) and similar code-reference counts for globals are strong, cheap evidence.
- Fallout 4: function IDs stay the same across 1.10.980, 1.10.984 and 1.11.240. Many singleton globals and all RTTI entries get new IDs in 1.11.240 (47xxxxx/48xxxxx). Keep one table row per runtime, not one ID per item.
- CommonLibF4 forks that are "NG" at HEAD (libxse, powerof3) now target 1.11.x. Their 47xxxxx global IDs do not exist in the 980 bin. LucaDotGit `IDs.hpp` (OG, NG, AE triples) is the best NG source for globals.
- No public source has NG or AE vtable IDs. Find vtables from RTTI (type descriptor -> Complete Object Locator -> vtable) and keep the RVA as a check value, or read the vtable from the live singleton at run time.
- Default IMenu virtual functions can be shared stubs (`ret 0`), for example HUDMenu::PostDisplay in 980 and 1.11.240. Hook the vtable slot of the class. Never detour the function: that changes every menu.
- Select the bin and the table rows from the exe's VS_FIXEDFILEINFO, and refuse a mismatch. It is easy to check a bin against the wrong exe.
- A check tool that rewrites a table must write through a temporary file and refuse malformed rows. It must never mark rows verified when the bin itself failed a check.
- Mod Organizer 2 keeps the Address Library bin in its mod folder (`<instance>/mods/Address Library/F4SE/Plugins`), not in the game folder.

## libxse/commonlibf4 (Fallout 4 1.11.x)

- libxse has one `REL::ID` per item, for 1.11.x only. It has no runtime selection, and its F4SE flags are for 1.11.137+ layouts only. Multi-runtime support must come from the plugin's own per-runtime ID table.
- libxse `IDDB::offset` (V0, the format F4SE uses) is not an exact match: a missing ID gives the next ID's offset. Patch a `try_offset` into the nested `lib/commonlib-shared`.
- libxse's own `RE::` IDs can be wrong. In 1.11.240, `bhkPickData::GetNiAVObject` is 2277764 in libxse, but the correct ID is 2277763. Hooks take IDs from the verified table.
- libxse builds with plain CMake (no xmake): glob `src/**.cpp`, mirror the public flags (`/EHsc /permissive- /Zc:preprocessor /Zc:enumTypes /Zc:templateScope /fp:contract /fp:except- /bigobj`), the PCHs and the system libraries; vcpkg `spdlog[wchar]`. vcpkg spdlog uses fmt, so format libxse types that have only a `std::formatter` with `std::format` before they go to spdlog.
- Apply configure-time patches before globbing sources, and add each patch to `CMAKE_CONFIGURE_DEPENDS`.
- `REL::GetFileVersion` reads the ProductVersion string (`StringFileInfo\040904B0`), not VS_FIXEDFILEINFO. A test that uses IDDB needs an exe in `<x>/F4SE/Plugins` with that string.
- `REX::FAIL` shows a message box and then terminates. A test that can reach it needs a CTest TIMEOUT.
- F4SE reads `compatibleVersions` only when the plugin is not version independent. With the Address Library and 1.11 layout flags, F4SE for 1.11 loads the plugin on every 1.11 runtime whose bin is installed (without the bin, F4SE refuses it and asks for an update). The plugin's own gate must refuse runtimes it does not support. F4SE for 1.10.x refuses such a plugin.
- One F4SE build per runtime: 0.7.9 = 1.11.240, 0.7.8 = 1.11.221, 0.7.7 = 1.11.191, 0.7.1 = 1.10.980.
- libxse also refuses known-bad bins for 1.11.159 and 1.11.240 by SHA-512.
- GPL: shipping a patched GPL library needs a source offer in the release README. Block packaging while the source URL is a placeholder.
- Git: never use `submodule update --reference` to a worktree's copy and then remove the worktree. The main checkout then has a broken object store. Clone from upstream, or `git submodule absorbgitdirs` first.

## Fallout 4 flight hooks (B-4a)

- Frame site in 1.11.240: `Main::MainLoop` (ID 4484191) + 0xCB is an E8 call to `Main::Update` (ID 2228917). The loop reads `quitGame` (+0x24) right after it. Check the E8 target before `write_call`.
- Fallout 4 gives one input event queue to four receivers (MenuControls, PlayerControls, UI, PlayerCamera+0x38). Decide each event once per frame (InputPass). Relink the list per call with local storage, restore it in all cases, and test the relink game-free.
- All four 1.11.240 `PerformInputProcessing` originals accept a null event head (checked in disassembly). Record such evidence next to the code.
- Hook vtable slots after a run-time check of the RTTI locator (x64 signature, self RVA inside the module, subobject offset, type descriptor of the expected RTTI ID).
- Never call BSTArray functions that allocate or free on game arrays. Move the raw 0x18 header. On restore, treat any non-zero data, capacity or size as "the game rebuilt it".
- D3D state backup must be outside an SEH `__try`: under /EHsc, `__except` does not run destructors. (skyrim-fpv has this gap.)
- If turning player controls back on fails, keep retrying each frame; never drop the held state.

- `MapVirtualKeyW(vk, MAPVK_VK_TO_VSC_EX)` gives numpad scan codes without the 0xE0 prefix for Home/End/PgUp/PgDn/Insert/Delete and the arrows. Map those VKs with an explicit table.
- Fallout 4 runs MenuControls (and PlayerCamera nested in it) on a second thread outside Main::Update. Once-per-frame reads do not deduplicate; decide each plugin key press once by key state (up -> down), thread safe, and change flight state only on the main thread.
- Fallout 4 input receivers run on the main thread and on a job pool whose thread changes every frame, so one event reaches the plugin in different frames. Deduplicate by per-button state (down only on up->down, up only on down->up, stale timeout) and other events by identity, never by frame number. Applies to every key forwarded to libfpv, not only the fly key.

## Fallout 4: the free camera as the FPV view (B-4b)

- In 1.11.240, `FreeCameraState::GetRotation` calls `NiMatrix3::FromEulerAnglesZXY(tmp, yaw [this+0x38], pitch [this+0x34], 0)` and then converts the matrix to a quaternion. Overwrite the matrix after the original call. This gives full control of the rotation, roll included, with no dependency on the Gamebryo angle signs. `FromEulerAnglesZXY` changes the sign of its angles internally.
- `GetTranslation` (vtable slot 0x0D) only copies `FreeCameraState::translation` (+0x28).
- `ToggleFreeCameraMode` takes effect at once. It pushes state 3 and starts the free camera at the position and rotation of the previous state. When you leave the free camera, it pops the state. With `a_freezeTime=false` it writes 0 to a global flag, also when you leave.
- `Main::SetCameraFOV` does not write `PlayerCamera::worldFOV`. It updates a global value that it calculates from the tangent of the angle.
- The 1.11.240 Address Library bin can be in the MO2 mod folder and not in the game folder. If it is, give `verify_ids.py` the `--bin` option.
- Do not name a Python script `dis.py` next to capstone tools. `inspect` imports `dis`, so Python loads the script instead of the standard module.
- The camera matrix is read transposed. In 1.11.240, `FromEulerAnglesZXY(z, x, y)` builds `Ry*Rx*Rz`. The next step, matrix to NiQuaternion at RVA 0x16CD820, reads that matrix transposed. A hook that replaces the matrix must therefore write the camera axes as rows, not as columns. A test that checks only the identity matrix cannot find a transpose error. Always test a non-zero yaw.

## Fallout 4: drone collision through TESObjectCELL::Pick

- The game's pick-time budget can skip a pick and give no warning. If `allowFailedPicks` (bhkPickData +0xDD) is set and the frame's pick time is used up, `PickObject` skips the pick. Clear +0xDC and +0xDD for picks that must not miss.
- `bhkPickData` has no destructor, but `PickObject` keeps a counted reference to the world at +0xC0. Release that reference after every pick, and also after a fault. If you do not, the world leaks.
- A fault inside `PickObject` can leave the world lock held. Turn collision off after the first fault.
- With `customCollideLayers` (+0xC8) set, the filter accepts every body with system group 0. Thus this mask cannot filter statics. Use the world filter with the filter info at +0x0C.
- `GetParentCell()` or `GetbhkWorld` can be null for a frame during a cell attach, a detach or a load. Treat this as "unknown" and not as a world change.
