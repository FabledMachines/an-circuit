# Building AN Circuit

1. Clone the MPC Plugin SDK: `git clone https://github.com/inmusic-software/mpc-plugin-builder-sdk`
2. Copy `sdk-patch/mpc_plugin.h` over `framework/mpc_plugin.h`. AN Circuit needs a few extra hooks that the stock file doesn't have.
3. Copy `plugin.json`, `src/` and `skins/` into `plugins/AN Circuit/` inside the SDK.
4. Follow the SDK's `docs/building.md` to set up a toolchain, then run:

       python tools/build.py "plugins/AN Circuit"

The finished folder is `plugins/AN Circuit/build/Fabled Machines - VST - AN Circuit`. The `.xpl` preset files are only in the release downloads; the 128 programs are built into the plugin.
