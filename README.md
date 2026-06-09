PS Eye source plugin for OBS on macOS.

The source appears in OBS as PS Eye Camera.

Requires OBS in /Applications/OBS.app, libusb-1.0, OBS source headers, and simde headers.

cmake -S . -B build -G Xcode -DPSEYE_OBS_SOURCE_DIR=/private/tmp/obs-studio-32.1.2 -DPSEYE_SIMDE_SOURCE_DIR=/private/tmp/simde-master

cmake --build build --config Debug --target pseye-obs

ditto build/Debug/pseye-obs.plugin "$HOME/Library/Application Support/obs-studio/plugins/pseye-obs.plugin"

Restart OBS after installing or rebuilding.

Add a PS Eye Camera source.
