# AN Circuit

**A playable eight-voice synth for Akai MPC standalone, by Fabled Machines.**

![AN Circuit MAIN page](docs/images/main.png)

AN Circuit is a two-oscillator virtual-analog instrument inspired by late-90s hardware synths. It runs inside the MPC itself, with no computer needed, and has its own touch pages and Q-Link mappings.

## Features

- Two oscillators (sine, triangle, saw, square) with PWM, hard sync, FM, ring mod and noise
- Multimode filter: low pass, band pass, high pass and notch, with drive and its own envelope
- Amp envelope, pitch envelope and a tempo-syncable LFO with five shapes
- Delay, stereo chorus, stereo width and a high-pass filter
- Two scenes per sound, with Scene Morph to blend between them (it can follow the mod wheel)
- 128 built-in programs: bass, leads, pads, plucks, strings, keys, bells, brass, winds and more
- Six touch pages with a 61-key on-screen keyboard, wheels, and envelope, LFO and filter screens

| VCF | VCO | MIX/FM |
|---|---|---|
| ![VCF](docs/images/vcf.png) | ![VCO](docs/images/vco.png) | ![MIX/FM](docs/images/mix-fm.png) |

| VCA | LFO |
|---|---|
| ![VCA](docs/images/vca.png) | ![LFO](docs/images/lfo.png) |

Pictures are drawn on a computer from the plugin's own files. Text may look slightly different on an MPC.

## Download

Get these from the **Releases** page:

| File | For |
|---|---|
| `an-circuit-1.2.28-mpc-64bit.zip` | MPC Live III, MPC XL and later 64-bit models |
| `an-circuit-1.2.28-mpc-32bit.zip` | MPC X, Live, Live II, One, One+, Key 61, Key 37, Force |
| `an-circuit-1.2.28-windows-vst2.zip` | 64-bit Windows hosts that load VST2. Experimental: sound and parameters only, without the pages shown above |

The two MPC downloads contain the same plugin. Only the preset files differ.

## Install on an MPC

You need **MPC OS 3.10.1 or later**.

1. On the MPC, open **Preferences > Enhancements (Beta)** and turn on **Enable Enhancements** and **External Plugin Support**.
2. Unzip the download and copy the folder `Fabled Machines - VST - AN Circuit` into a folder named `VST2 Plugins` at the top level of the MPC's internal drive. Keep the folder name exactly as it is.
3. Restart the MPC.
4. Add a plugin track and choose AN Circuit under External Plugins.

You can also use a USB drive or SD card. The plugin and its 128 built-in programs come with it, but the separate preset files (`.xpl`) are written for the internal drive and may not load from anywhere else.

## Known limits

- The touch controls, screens and `.xpl` presets have been checked on a computer but are still being tested on MPC hardware. Please open an issue with your MPC model and OS version if something doesn't respond.
- The VCF screen shows the filter type. It doesn't follow Cutoff or Resonance.
- Save your work often. Third-party plugins are not supported by inMusic or Akai.

## Build from source

See [BUILDING.md](BUILDING.md).

## Licence and credits

- **Code:** MIT, see [LICENSE](LICENSE).
- **Names, logos and artwork:** not covered by the MIT licence. See [NOTICE.md](NOTICE.md).
- Built with the [MPC Plugin SDK](https://github.com/inmusic-software/mpc-plugin-builder-sdk) by inMusic (MIT).
- The `.xpl` preset layout follows notes from the open-mpc project (MIT, © 2026 sd88me).

AN Circuit is an independent project. It is not affiliated with or endorsed by inMusic, Akai Professional or any other brand mentioned.
