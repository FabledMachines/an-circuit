// SPDX-License-Identifier: MIT
// Two oscillators and ring modulation -> resonant filter -> amp envelope -> master.
// Per voice: a pitch envelope (instant attack, exponential decay) bends both oscillators or Osc2 only.
// After the voices: highpass -> stereo chorus (one modulated delay read twice, triangle LFO) ->
// stereo-offset feedback delay -> pan -> master.
// Scenes: two snapshots of the sound parameters. SCENE 1/2 recall a snapshot, STORE saves
// the current sound into the selected scene, and Scene Morph (or the mod wheel, with Wheel Morph on)
// blends between them by writing the in-between values into the parameters, so the knobs follow.
#include "mpc_plugin.h"
#include <algorithm>
#include <atomic>
#include <cstring>
#include "dsp/math.h"
#include "dsp/oscillator.h"
#include "dsp/svf.h"
#include "dsp/adsr.h"
#include "dsp/lfo.h"
#include "dsp/smoother.h"
#include "dsp/voice.h"
#include "dsp/delay_line.h"
#include "dsp/tempo.h"
#include "dsp/midi_cc.h"

using namespace mpc::dsp;

class ANCircuit : public mpc::Plugin
{
public:
    // [1] One enum entry per parameter, in the order they are added below.
    enum Params
    {
        kVolume, kOsc1Wave, kOsc1Oct, kOsc1Level, kOsc2Wave, kOsc2Oct, kOsc2Semi, kOsc2Detune, kOsc2Level,
        kPulseWidth, kGlide, kBendRange,
        kCutoff, kReso, kFilterMode, kEnvAmount, kDrive, kKeyTrack, kFAttack, kFDecay, kFSustain, kFRelease,
        kAttack, kDecay, kSustain, kRelease, kVelSens,
        kLfoShape, kLfoRate, kLfoSync, kLfoDiv, kLfoPitch, kLfoFilter, kWheelVib,
        kFine1, kPW2, kRing, kFilterVel, kAmpMod, kSync, kFm, kNoise, kDelayTime, kDelayFeedback, kDelayMix, kWidth, kPan, kPWMRate, kPWMDepth, kHighpass, kTouchBend, kTouchMod, kPresetDisplay, kFirstKey,
        kLastKey = kFirstKey + 60,             // touch keys 36..96
        // 1.2.13: appended after the keys so every older parameter keeps its index
        kPitchEnv, kPEnvDecay, kPEnvDest, kChorus, kChorusRate, kChorusDepth,
        // 1.2.14: scenes
        kScene, kSceneMorph, kWheelMorph, kSceneStore,
        kNumParamsTotal
    };

    static mpc::PluginInfo makeInfo()
    {
        mpc::PluginInfo i;
        i.name = "AN Circuit";
        i.vendor = "Fabled Machines";
        i.uniqueId = MPC_FOURCC('T', 'u', 'z', 'e');   // must match "uid" in plugin.json
        i.version = 1228;
        i.isInstrument = true;
        i.numInputs = 0;
        i.numOutputs = 2;
        return i;
    }

    ANCircuit() : mpc::Plugin(makeInfo())
    {
        using namespace mpc;
        const std::vector<std::string> waves = {"Sine", "Triangle", "Saw", "Square"};   // == dsp::Wave order
        addParam(floatParam("vol",      "Master", -40.0f, 6.0f, -8.0f, "dB", 1));
        // OSC page
        addParam(choiceParam("osc1wave", "Osc1 Wave", waves, 2));
        addParam(intParam  ("osc1oct",  "Osc1 Octave", -2, 2, 0));
        addParam(floatParam("osc1lvl",  "Osc1 Level", 0.0f, 100.0f, 100.0f, "%", 0));
        addParam(choiceParam("osc2wave", "Osc2 Wave", waves, 2));
        addParam(intParam  ("osc2oct",  "Osc2 Octave", -2, 2, 0));
        addParam(intParam  ("osc2semi", "Osc2 Semi", -12, 12, 0, "st"));
        addParam(floatParam("osc2det",  "Osc2 Detune", -50.0f, 50.0f, 8.0f, "ct", 0));
        addParam(floatParam("osc2lvl",  "Osc2 Level", 0.0f, 100.0f, 60.0f, "%", 0));
        addParam(floatParam("pw",       "Pulse Width", 5.0f, 95.0f, 50.0f, "%", 0));
        addParam(floatParam("glide",    "Glide", 0.0f, 1000.0f, 0.0f, "ms", 0, 0.5f));
        addParam(intParam  ("bend",     "Bend Range", 0, 24, 2, "st"));
        // FILTER page
        addParam(logParam  ("cutoff",   "Cutoff", 20.0f, 18000.0f, 4000.0f, "Hz", 0));
        addParam(floatParam("reso",     "Resonance", 0.0f, 100.0f, 20.0f, "%", 0));
        addParam(choiceParam("fmode",   "Filter Mode", {"LP", "BP", "HP", "Notch"}, 0));
        addParam(floatParam("envamt",   "Env Amount", -100.0f, 100.0f, 40.0f, "%", 0));
        addParam(floatParam("drive",    "Drive", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(floatParam("keytrk",   "Key Track", 0.0f, 100.0f, 50.0f, "%", 0));
        addParam(logParam  ("fatk",     "Filt Attack", 1.0f, 5000.0f, 5.0f, "ms", 0));
        addParam(logParam  ("fdec",     "Filt Decay", 1.0f, 5000.0f, 300.0f, "ms", 0));
        addParam(floatParam("fsus",     "Filt Sustain", 0.0f, 100.0f, 20.0f, "%", 0));
        addParam(logParam  ("frel",     "Filt Release", 1.0f, 5000.0f, 300.0f, "ms", 0));
        // AMP page
        addParam(logParam  ("atk",      "Amp Attack", 1.0f, 5000.0f, 5.0f, "ms", 0));
        addParam(logParam  ("dec",      "Amp Decay", 1.0f, 5000.0f, 200.0f, "ms", 0));
        addParam(floatParam("sus",      "Amp Sustain", 0.0f, 100.0f, 80.0f, "%", 0));
        addParam(logParam  ("rel",      "Amp Release", 1.0f, 5000.0f, 200.0f, "ms", 0));
        addParam(floatParam("velsens",  "Velocity", 0.0f, 100.0f, 60.0f, "%", 0));
        // LFO page
        addParam(choiceParam("lfoshape", "LFO Shape", LFO::shapeNames(), 0));
        addParam(logParam  ("lforate",  "LFO Rate", 0.05f, 30.0f, 5.0f, "Hz", 2));
        addParam(boolParam ("lfosync",  "LFO Sync", false));
        addParam(choiceParam("lfodiv",  "LFO Div", divisionNames(), kDivisionQuarter));
        addParam(floatParam("lfopitch", "LFO>Pitch", 0.0f, 12.0f, 0.0f, "st", 2, 0.5f));
        addParam(floatParam("lfofilt",  "LFO>Filter", -100.0f, 100.0f, 0.0f, "%", 0));
        addParam(floatParam("wheelvib", "Wheel Vib", 0.0f, 12.0f, 0.5f, "st", 2, 0.5f));

        addParam(floatParam("fine1", "Osc1 Fine", -50, 50, 0, "ct", 0));
        addParam(floatParam("pw2", "Osc2 PW", 5, 95, 50, "%", 0));
        addParam(floatParam("ring", "Ring Mod", 0, 100, 0, "%", 0));
        addParam(floatParam("fvel", "Filter Vel", -100, 100, 0, "%", 0));
        addParam(floatParam("ampmod", "Amp Mod", 0, 100, 0, "%", 0));
        addParam(boolParam("sync", "Hard Sync", false));
        addParam(floatParam("fm", "FM Depth", 0, 100, 0, "%", 0));

        addParam(floatParam("noise", "Noise", 0, 100, 0, "%", 0));
        addParam(logParam("delayms", "Delay Time", 10, 850, 280, "ms", 0));
        addParam(floatParam("delayfb", "Delay Feedback", 0, 75, 28, "%", 0));
        addParam(floatParam("delaymix", "Delay Mix", 0, 55, 0, "%", 0));
        addParam(floatParam("width", "Stereo Width", 0, 100, 0, "%", 0));
        addParam(floatParam("pan", "Pan", -100, 100, 0, "%", 0));
        addParam(logParam("pwmrate", "PWM Rate", 0.05f, 18, 0.6f, "Hz", 2));
        addParam(floatParam("pwmdepth", "PWM Depth", 0, 100, 0, "%", 0));
        addParam(logParam("hpf", "Highpass", 10, 2000, 10, "Hz", 0));

        addParam(floatParam("touchbend", "Pitch Wheel", -100, 100, 0, "%", 0));
        addParam(floatParam("touchmod", "Mod Wheel", 0, 100, 0, "%", 0));
        addParam(intParam("presetdisplay", "Preset Display", 0, 127, 0));   // 1.2.12: 128 programs
        for (int note = firstNote; note <= lastNote; ++note)
        {
            const std::string suffix = std::to_string(note);
            addParam(boolParam(("key" + suffix).c_str(), ("Key " + suffix).c_str(), false));
        }
        // Pitch envelope: semitones added at note-on, decaying to 0 (808 drops, kicks, zaps, brass blips).
        addParam(floatParam("penvamt", "Pitch Env", -48.0f, 48.0f, 0.0f, "st", 1));
        addParam(logParam  ("penvdec", "PEnv Decay", 5.0f, 3000.0f, 150.0f, "ms", 0));
        addParam(choiceParam("penvdest", "PEnv Dest", {"Both", "Osc2"}, 0));   // Osc2 = sync/FM sweeps
        // Stereo chorus: 0 = off. Rate is the triangle LFO; depth is up to +-3.5 ms around 7.5 ms.
        addParam(floatParam("chorus", "Chorus", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(logParam  ("chorusrate", "Chorus Rate", 0.1f, 6.0f, 0.5f, "Hz", 2));
        addParam(floatParam("chorusdepth", "Chorus Depth", 0.0f, 100.0f, 60.0f, "%", 0));
        // Scenes: selected scene (the buttons), morph position, mod wheel drives morph, store (momentary).
        addParam(choiceParam("scene", "Scene", {"Scene 1", "Scene 2"}, 0));
        addParam(floatParam("scenemorph", "Scene Morph", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(boolParam ("wheelmorph", "Wheel Morph", false));
        addParam(boolParam ("scenestore", "Scene Store", false));

        // [2] Built-in programs. Start from the defaults and override a few values. Programs are
        // collected first and added in alphabetical order, so each category stays together.
        std::vector<std::pair<std::string, std::vector<float>>> bank;
        auto program = [this, &bank](const char* name, std::initializer_list<std::pair<int, float>> overrides)
        {
            std::vector<float> v((size_t)numParams());
            for (int i = 0; i < numParams(); ++i) v[(size_t)i] = param(i).def;
            v[kVolume] = -10.0f;
            for (const auto& o : overrides) v[(size_t)o.first] = o.second;
            bank.emplace_back(name, std::move(v));
        };
        // Native virtual-analog voices. Program order follows the alphabetical category sequence.
        struct LibraryVoice {
            const char* name;
            int wave1, wave2, octave2, semi2, fine2, mix2;
            float cutoff;
            int resonance, envelope, attack, decay, sustain, release;
            float lfoRate;
            int pitchMod, filterMod, ampMod, fm, ring;
            bool sync = false;
        };
        const LibraryVoice library[] = {
            // Oscillator waves follow the SDK order: sine, triangle, saw, pulse.
            {"Bass Acid Circuit", 2,3,-1,0,0,22,350,72,56,3,180,52,90,1,0,0,0,0,0},
            {"Bass Dark Sub", 0,1,0,0,2,32,260,12,10,5,240,92,145,1,0,0,0,0,0},
            {"Bass Driven Saw", 2,2,-1,0,8,55,750,43,42,4,280,70,135,1,0,0,0,0,0},
            {"Bass FM Rubber", 1,2,0,0,0,65,900,35,31,3,310,60,170,1,0,0,0,42,0},
            {"Bass Fifth Stack", 2,3,0,-5,5,42,680,28,30,3,240,80,150,1,0,0,0,0,0},
            {"Bass Hollow Pulse", 3,1,-1,0,-4,62,500,38,24,3,210,74,110,1,0,0,0,0,0},
            {"Bass Low Brass", 2,1,0,0,-7,35,540,21,46,35,310,80,165,1,0,0,0,0,0},
            {"Bass Octave Snap", 3,2,1,0,0,24,650,45,62,2,190,52,75,1,0,0,0,0,0},
            {"Bass Sync Bite", 2,2,1,7,6,64,1150,52,50,2,240,67,130,1,0,0,0,0,0,true},
            {"Bass Wobble", 2,3,-1,0,10,54,650,40,18,6,300,87,180,3.2f,0,34,0,0,0},
            {"Bass Voltage Ladder", 2,3,-1,0,6,50,420,58,48,2,260,60,140,1,0,0,0,0,0},

            {"Bells Air Chime", 0,0,2,7,3,38,6200,17,0,3,1200,0,970,2,0,0,6,13,8},
            {"Bells Alloy", 1,0,1,8,9,62,3800,47,23,2,1050,0,760,1,0,0,0,30,30},
            {"Bells Brass Bowl", 0,1,1,3,18,42,3100,39,14,5,1750,0,1100,1,0,0,0,26,12},
            {"Bells Crystal", 0,0,2,0,-5,55,7800,19,0,2,1050,0,870,2,0,0,0,14,27},
            {"Bells Distant Tower", 1,0,1,7,-30,62,1700,35,0,16,2200,0,1380,0.7f,0,0,8,22,18},
            {"Bells Glass Drop", 0,2,2,5,7,16,3100,24,40,2,620,0,560,1,0,0,0,16,10},
            {"Bells Ice Mallet", 1,0,2,0,1,31,4700,20,24,2,590,0,485,1,0,0,0,0,12},
            {"Bells Iron Plate", 0,3,1,11,20,28,3300,49,22,2,1300,0,920,1,0,0,0,41,42},
            {"Bells Octave Celeste", 1,0,1,0,13,51,5300,15,4,4,1100,0,730,1.5f,0,0,12,0,0},
            {"Bells Soft Carillon", 0,1,2,4,-17,34,2800,24,12,4,1550,0,1030,0.9f,0,0,12,19,19},
            {"Bells Prism Strike", 0,1,2,7,12,40,5200,22,10,2,1400,0,1000,1,0,0,0,24,36},

            {"Lead Alloy Sync", 2,2,1,7,0,73,2900,44,19,4,290,85,200,5,0,0,0,0,0,true},
            {"Lead Bright Fifth", 2,3,0,7,6,38,4900,23,22,4,340,91,220,5,0,0,0,0,0},
            {"Lead Circuit Reed", 3,1,0,0,3,53,1800,46,24,10,230,90,180,5.8f,0,0,0,0,0},
            {"Lead Detuned Saw", 2,2,0,0,23,95,6400,18,10,4,260,89,200,4.8f,0,0,0,0,0},
            {"Lead Electric Flute", 0,1,1,0,3,30,2900,32,0,38,370,90,260,5.7f,0,7,8,0,0},
            {"Lead FM Edge", 2,0,1,7,0,69,3900,25,21,4,250,88,165,5,0,0,0,33,5},
            {"Lead Glass Solo", 1,0,1,0,11,58,5000,20,8,10,350,93,300,4,0,0,4,13,0},
            {"Lead Narrow Pulse", 3,3,0,0,-12,37,2800,33,18,3,270,90,155,5,0,0,0,0,0},
            {"Lead Saw Glide", 2,1,0,0,-4,35,3400,29,18,5,380,85,240,5.5f,0,6,0,0,0},
            {"Lead Tri Octave", 1,1,1,0,-6,64,4200,21,4,10,250,94,195,5,0,0,0,0,0},
            {"Lead Photon Ribbon", 2,1,1,0,5,45,3600,30,18,6,300,92,240,5.4f,0,4,0,0,0},

            {"Motion Air Rotor", 1,0,1,7,5,42,1950,30,10,270,730,88,750,4.1f,0,28,42,0,0},
            {"Motion Amber Sweep", 2,2,0,0,-16,65,1250,46,25,450,990,88,880,0.35f,0,54,16,0,0},
            {"Motion Filter Steps", 3,2,0,0,12,47,1500,48,15,25,500,88,550,3,0,53,25,0,0},
            {"Motion FM Tides", 0,2,1,7,2,58,2500,27,7,510,1050,90,970,0.27f,0,42,24,38,0},
            {"Motion Hollow Pump", 3,1,-1,0,-8,53,1200,24,10,55,600,92,540,4,0,14,83,0,0},
            {"Motion Neon Spin", 2,3,1,0,10,45,2100,44,18,105,560,85,490,6,0,36,46,0,0},
            {"Motion Pulse Drift", 3,3,0,0,25,68,1250,33,14,265,820,89,830,0.28f,0,45,31,0,0},
            {"Motion Ring Orbit", 1,3,1,5,-9,36,2850,27,10,310,780,93,750,0.78f,0,31,39,17,68},
            {"Motion Slow Rotor", 2,1,0,7,-12,48,1450,41,12,560,1200,95,1160,0.55f,0,47,49,0,0},
            {"Motion Sync Pulse", 2,2,1,5,-5,74,1950,55,10,40,510,89,520,2.8f,0,42,49,0,0,true},
            {"Motion Granite Pulse", 3,3,-1,0,9,60,700,40,20,20,600,85,500,2.2f,0,48,35,0,0},
            {"Motion Spectral Tides", 1,2,1,7,6,50,2200,36,14,650,1300,92,1200,0.18f,0,55,10,22,15},

            {"Pads Afterglow", 2,1,0,0,-11,72,950,21,28,520,1050,91,1420,0.31f,0,19,0,0,0},
            {"Pads Blue Steel", 2,2,0,0,17,74,1650,34,16,650,1280,90,1520,0.44f,0,21,0,0,0},
            {"Pads Cloud Halo", 1,0,1,7,8,30,3450,13,0,860,1570,95,1860,0.28f,0,13,10,0,0},
            {"Pads Dark Velvet", 3,1,0,0,-13,62,510,15,24,820,1850,94,2050,0.19f,0,18,0,0,0},
            {"Pads Fifth Horizon", 2,1,0,7,10,42,1480,30,19,570,1200,91,1590,0.34f,0,16,0,0,0},
            {"Pads Glass Aurora", 0,1,1,0,-16,53,3700,18,12,910,1510,94,2320,0.42f,0,22,17,12,10},
            {"Pads Lunar PWM", 3,3,0,0,31,63,1020,22,17,640,1570,93,1730,0.22f,0,32,0,0,0},
            {"Pads Midnight Air", 1,0,1,0,7,32,790,34,15,1090,1670,96,2140,0.26f,0,18,9,0,0},
            {"Pads Northern Glow", 2,2,1,0,-19,47,1550,17,25,470,1070,89,1370,0.53f,0,31,0,0,0},
            {"Pads Soft Ensemble", 2,1,0,0,19,87,1170,16,9,380,980,93,1480,0.38f,0,10,0,0,0},
            {"Pads Bowed Horizon", 2,1,0,0,-8,66,1150,18,14,900,1600,94,1900,0.3f,0,14,0,0,0},
            {"Pads Granular Drift", 1,3,1,0,21,52,1900,24,12,1100,1800,95,2400,0.16f,0,26,18,8,12},

            {"Pluck Amber Pick", 3,1,0,0,4,52,980,36,58,3,270,0,150,1,0,0,0,0,0},
            {"Pluck Bright Wire", 2,2,1,0,7,28,1950,51,44,2,240,0,115,1,0,0,0,0,0},
            {"Pluck Carbon", 2,3,-1,0,-3,55,490,48,72,3,225,0,160,1,0,0,0,0,0},
            {"Pluck Dulcimer", 1,0,1,7,8,35,3400,25,13,3,420,0,320,1,0,0,0,8,7},
            {"Pluck FM Pick", 1,2,1,5,-4,42,1600,39,34,3,295,0,195,1,0,0,0,28,13},
            {"Pluck Glass Harp", 0,1,1,0,1,39,4200,18,9,3,540,0,380,1,0,0,0,0,0},
            {"Pluck Hollow Wood", 3,0,0,0,-7,45,830,35,37,2,180,0,125,1,0,0,0,0,0},
            {"Pluck Koto Pulse", 3,1,1,0,-12,38,1430,38,32,3,345,0,250,1,0,0,0,0,0},
            {"Pluck Short Sync", 2,2,1,8,-6,68,1350,46,55,2,175,0,118,1,0,0,0,0,0,true},
            {"Pluck Velvet Pick", 1,0,0,7,4,31,1150,26,14,5,475,0,340,1,0,0,0,0,0},
            {"Pluck Shimmer Plectrum", 1,0,2,0,4,30,3900,20,30,2,480,0,420,1,0,0,0,10,6},

            {"Strings Amber Bow", 2,1,0,0,12,57,1980,20,18,160,740,91,650,4.7f,0,4,9,0,0},
            {"Strings Bass Section", 2,1,-1,0,8,52,1080,17,22,135,670,91,620,4.5f,0,3,6,0,0},
            {"Strings Chamber", 2,2,0,0,-9,65,2650,19,19,115,655,94,690,5.3f,0,3,3,0,0},
            {"Strings Deep Cello", 2,1,-1,0,-5,26,1520,31,16,160,640,89,590,4.9f,0,5,10,0,0},
            {"Strings High Octave", 2,2,1,0,10,51,2400,26,14,170,730,92,760,5.7f,0,4,7,0,0},
            {"Strings Lush Section", 2,2,0,0,22,100,1750,19,20,255,900,91,1050,4.3f,0,4,5,0,0},
            {"Strings Soft Bow", 1,2,0,0,9,38,1300,23,16,195,740,87,860,5.2f,0,4,6,0,0},
            {"Strings Tape Ensemble", 2,2,0,0,-27,70,1250,17,19,225,850,88,930,0.49f,0,10,11,0,0},
            {"Strings Tremolo", 2,1,0,0,10,57,2400,21,17,115,720,89,640,7.2f,0,5,38,0,0},
            {"Strings Viola", 2,3,0,0,6,17,1920,30,10,130,720,92,680,5.1f,0,4,7,0,0},
            {"Strings Glass Ensemble", 2,2,1,0,-14,60,2100,18,16,240,880,92,980,4.9f,0,4,8,0,0},

            {"Synths Analog Brass", 2,2,0,0,-13,67,1100,30,51,75,490,86,380,1,0,0,0,0,0},
            {"Synths Bright Poly", 2,3,0,0,8,55,3200,22,26,12,385,82,290,1,0,0,0,0,0},
            {"Synths Digital Stack", 3,0,1,7,-12,60,4450,31,19,12,430,82,250,1,0,0,0,28,18},
            {"Synths Driven Chord", 2,2,0,7,8,54,1600,33,30,10,330,76,230,1,0,0,0,0,0},
            {"Synths Hollow Poly", 3,1,0,0,-15,69,2200,31,19,14,490,82,350,3,0,9,0,0,0},
            {"Synths Neon Keys", 1,2,1,0,15,38,3300,24,14,8,490,68,290,2.4f,0,6,0,0,0},
            {"Synths Poly Sync", 2,2,1,3,-2,64,2300,37,23,13,355,77,300,1,0,0,0,0,0,true},
            {"Synths Ring Chords", 1,3,0,7,4,28,2800,32,11,18,490,82,380,1,0,0,0,10,49},
            {"Synths Soft Keys", 1,0,0,0,11,57,1400,20,16,16,650,59,450,1.5f,0,0,10,0,0},
            {"Synths Square Stack", 3,3,0,0,21,66,1900,43,22,18,430,84,300,2,0,0,0,0,0},
            {"Synths Prismatic Poly", 2,3,0,7,-10,48,2400,28,26,10,420,70,300,1,0,0,0,12,8},

            {"Wind Air Pipes", 0,1,1,0,3,22,2400,30,5,80,540,91,400,5.4f,0,4,10,0,0},
            {"Wind Alto Reed", 3,1,0,0,2,43,1180,43,12,55,420,92,330,5.3f,0,6,9,0,0},
            {"Wind Bass Clarinet", 3,0,-1,0,-3,34,710,38,8,70,490,95,320,5.2f,0,4,4,0,0},
            {"Wind Bottle Tone", 0,0,1,5,8,19,1340,57,12,42,455,84,370,4.2f,0,10,17,0,0},
            {"Wind Breath Flute", 0,1,1,7,-8,13,1680,31,6,87,550,93,375,5.9f,0,8,12,0,0},
            {"Wind Double Reed", 3,2,0,0,4,19,1140,52,14,55,515,92,325,5.8f,0,5,8,0,0},
            {"Wind English Horn", 2,1,0,0,-3,45,1150,38,21,75,530,91,355,4.9f,0,8,7,0,0},
            {"Wind Hollow Pipe", 1,0,1,0,1,45,1230,49,3,110,610,93,445,5,0,5,10,0,0},
            {"Wind Ocarina", 0,1,0,0,2,16,1430,28,4,65,500,92,330,4.8f,0,4,11,0,0},
            {"Wind Soft Piccolo", 0,1,1,7,4,27,3150,25,5,46,440,94,290,6.3f,0,6,8,0,0},
        };

        for (const auto& v : library)
        {
            const std::string name = v.name;
            const bool pluck = name.find("Pluck ") == 0;
            const bool lead = name.find("Lead ") == 0;
            const bool bass = name.find("Bass ") == 0;
            const float pulseWidth = name == "Lead Narrow Pulse" ? 18.0f : 42.0f;
            const float pulseWidth2 = name == "Pads Lunar PWM" ? 26.0f : 50.0f;
            const float glide = name == "Lead Saw Glide" ? 90.0f : (lead ? 20.0f : 0.0f);
            const int lfoShape = name == "Motion Filter Steps" ? 4 : 0;
            const bool space = name.find("Pads ") == 0 || name.find("Motion ") == 0 ||
                               name.find("Strings ") == 0 || name.find("Bells ") == 0;
            program(v.name, {
                {kDelayMix, space ? 13.0f : 0.0f}, {kWidth, space ? 68.0f : 0.0f},
                {kChorus, name.find("Pads ") == 0 ? 50.0f : name.find("Strings ") == 0 ? 40.0f : name.find("Motion ") == 0 ? 30.0f : 0.0f},
                {kPWMDepth, name == "Pads Lunar PWM" ? 39.0f : 0.0f},
                {kNoise, name.find("Wind ") == 0 ? 5.0f : 0.0f},
                {kOsc1Wave, (float)v.wave1}, {kOsc2Wave, (float)v.wave2},
                {kOsc2Oct, (float)v.octave2}, {kOsc2Semi, (float)v.semi2},
                {kOsc2Detune, (float)v.fine2}, {kOsc2Level, (float)v.mix2},
                {kPulseWidth, pulseWidth}, {kPW2, pulseWidth2}, {kGlide, glide},
                {kCutoff, v.cutoff}, {kReso, (float)v.resonance}, {kEnvAmount, (float)v.envelope},
                {kFAttack, (float)v.attack}, {kFDecay, (float)v.decay},
                {kFSustain, pluck ? 0.0f : 25.0f}, {kFRelease, (float)v.release},
                {kAttack, (float)v.attack}, {kDecay, (float)v.decay},
                {kSustain, (float)v.sustain}, {kRelease, (float)v.release},
                {kLfoShape, (float)lfoShape}, {kLfoRate, v.lfoRate}, {kLfoPitch, (float)v.pitchMod},
                {kLfoFilter, (float)v.filterMod}, {kAmpMod, (float)v.ampMod},
                {kFm, (float)v.fm}, {kRing, (float)v.ring}, {kSync, v.sync ? 1.0f : 0.0f},
                {kDrive, bass ? (name == "Bass Driven Saw" ? 54.0f : 15.0f) : 0.0f},
            });
        }

        // 1.2.12 additions: 28 original voices built from classic subtractive recipes (Reese
        // detune, octave-stacked PWM hoover, brass filter-envelope swells, ring/FM bells and tines,
        // drawbar-style organ). Full overrides, so each one sets exactly what it needs.
        // Waves: 0 sine, 1 triangle, 2 saw, 3 pulse. Filter mode: 0 LP, 1 BP, 2 HP, 3 notch.
        // ---- Bass
        program("Bass Reese", {{kOsc1Wave,2},{kOsc2Wave,2},{kOsc2Detune,14},{kOsc2Level,100},{kCutoff,950},{kReso,12},
            {kEnvAmount,18},{kFDecay,600},{kFSustain,60},{kAttack,3},{kDecay,400},{kSustain,95},{kRelease,140},
            {kDrive,30},{kLfoRate,0.25f},{kLfoFilter,8},{kNoise,3},{kVelSens,30},{kKeyTrack,30}});
        program("Bass Rubber Pluck", {{kOsc1Wave,3},{kPulseWidth,30},{kOsc2Wave,0},{kOsc2Oct,-1},{kOsc2Detune,0},{kOsc2Level,70},
            {kCutoff,260},{kReso,48},{kEnvAmount,62},{kFAttack,1},{kFDecay,170},{kFSustain,0},{kFRelease,120},
            {kAttack,2},{kDecay,380},{kSustain,40},{kRelease,90},{kVelSens,50},{kFilterVel,25},{kDrive,18}});
        program("Bass Sub Glide", {{kPitchEnv,12},{kPEnvDecay,60},{kOsc1Wave,0},{kOsc2Level,0},{kCutoff,900},{kReso,0},{kEnvAmount,0},{kKeyTrack,0},
            {kAttack,2},{kDecay,1600},{kSustain,0},{kRelease,600},{kGlide,70},{kDrive,28},{kVelSens,40},{kBendRange,12}});
        // ---- Brass
        program("Brass Analog Section", {{kPitchEnv,1.5f},{kPEnvDecay,60},{kChorus,25},{kOsc1Wave,2},{kOsc2Wave,2},{kOsc2Detune,9},{kOsc2Level,80},{kCutoff,650},{kReso,10},
            {kEnvAmount,46},{kFAttack,90},{kFDecay,650},{kFSustain,45},{kFRelease,300},{kAttack,15},{kDecay,300},{kSustain,90},
            {kRelease,220},{kFilterVel,30},{kVelSens,55},{kKeyTrack,60},{kWidth,40},{kDelayMix,8},{kDelayTime,240},{kDelayFeedback,20}});
        program("Brass Bright Stab", {{kPitchEnv,2},{kPEnvDecay,40},{kOsc1Wave,2},{kOsc2Wave,2},{kOsc2Detune,12},{kOsc2Level,80},{kCutoff,900},{kReso,12},
            {kEnvAmount,60},{kFAttack,8},{kFDecay,220},{kFSustain,20},{kFRelease,160},{kAttack,4},{kDecay,260},{kSustain,40},
            {kRelease,140},{kDrive,12},{kFilterVel,35},{kVelSens,60},{kKeyTrack,60}});
        program("Brass Soft Horns", {{kOsc1Wave,2},{kOsc2Wave,1},{kOsc2Detune,6},{kOsc2Level,60},{kCutoff,500},{kReso,8},
            {kEnvAmount,35},{kFAttack,180},{kFDecay,900},{kFSustain,55},{kFRelease,400},{kAttack,60},{kDecay,400},{kSustain,90},
            {kRelease,380},{kLfoRate,5.2f},{kLfoPitch,0.08f},{kWidth,50},{kDelayMix,12},{kKeyTrack,60}});
        program("Brass Sync Fanfare", {{kPitchEnv,12},{kPEnvDecay,220},{kPEnvDest,1},{kOsc1Wave,2},{kOsc2Wave,2},{kSync,1},{kOsc2Semi,7},{kOsc2Detune,0},{kOsc2Level,85},
            {kCutoff,1300},{kReso,10},{kEnvAmount,40},{kFAttack,40},{kFDecay,500},{kFSustain,40},{kAttack,10},{kDecay,300},
            {kSustain,85},{kRelease,250},{kDrive,10},{kVelSens,55}});
        // ---- FX
        program("FX Laser Zap", {{kPitchEnv,36},{kPEnvDecay,250},{kOsc1Wave,3},{kOsc2Wave,2},{kOsc2Semi,12},{kOsc2Level,50},{kRing,40},{kFm,35},{kCutoff,120},
            {kReso,85},{kEnvAmount,100},{kFAttack,1},{kFDecay,140},{kFSustain,0},{kFRelease,100},{kAttack,1},{kDecay,260},
            {kSustain,0},{kRelease,150},{kDelayMix,20},{kDelayFeedback,40},{kDelayTime,180},{kWidth,70}});
        program("FX Noise Riser", {{kVolume,0},{kNoise,100},{kOsc1Level,0},{kOsc2Level,0},{kCutoff,180},{kReso,55},{kEnvAmount,85},
            {kKeyTrack,0},{kFAttack,4000},{kFDecay,2000},{kFSustain,100},{kFRelease,1500},{kAttack,1500},{kDecay,500},
            {kSustain,100},{kRelease,1500},{kDelayMix,25},{kDelayFeedback,45},{kWidth,80},{kHighpass,120}});
        program("FX Sci-Fi Drone", {{kVolume,-12},{kOsc1Wave,1},{kOsc2Wave,0},{kOsc2Semi,6},{kOsc2Detune,23},{kOsc2Level,80},{kRing,60},
            {kFm,20},{kCutoff,1400},{kReso,35},{kEnvAmount,0},{kLfoRate,0.12f},{kLfoFilter,45},{kLfoPitch,0.3f},{kAttack,900},
            {kDecay,1000},{kSustain,100},{kRelease,2500},{kDelayMix,30},{kDelayFeedback,55},{kDelayTime,520},{kWidth,90}});
        // ---- Keys
        program("Keys Clav Funk", {{kVolume,-2},{kOsc1Wave,3},{kPulseWidth,18},{kOsc2Wave,3},{kPW2,30},{kOsc2Detune,4},{kOsc2Level,40},
            {kFilterMode,1},{kCutoff,1900},{kReso,38},{kEnvAmount,45},{kFAttack,1},{kFDecay,160},{kFSustain,15},
            {kAttack,1},{kDecay,320},{kSustain,20},{kRelease,60},{kVelSens,75},{kFilterVel,45},{kKeyTrack,70}});
        program("Keys Electric Tine", {{kChorus,35},{kOsc1Wave,0},{kOsc2Wave,0},{kOsc2Oct,2},{kOsc2Detune,0},{kOsc2Level,18},{kFm,22},
            {kCutoff,3500},{kReso,0},{kEnvAmount,20},{kFAttack,1},{kFDecay,700},{kFSustain,30},{kAttack,2},{kDecay,1800},
            {kSustain,30},{kRelease,450},{kVelSens,80},{kFilterVel,40},{kAmpMod,10},{kLfoRate,4.5f},{kWidth,55},{kDelayMix,8}});
        program("Keys House Stab", {{kOsc1Wave,3},{kOsc2Wave,3},{kOsc2Oct,1},{kOsc2Detune,5},{kOsc2Level,70},{kCutoff,2400},
            {kReso,15},{kEnvAmount,25},{kFDecay,260},{kFSustain,10},{kAttack,1},{kDecay,420},{kSustain,15},{kRelease,160},
            {kVelSens,60},{kDelayMix,12},{kDelayTime,330},{kDelayFeedback,25},{kWidth,50}});
        program("Keys Lofi Tines", {{kChorus,40},{kChorusRate,0.3f},{kOsc1Wave,0},{kOsc2Wave,1},{kOsc2Oct,1},{kOsc2Detune,0},{kOsc2Level,25},{kFm,10},
            {kCutoff,1500},{kReso,5},{kEnvAmount,15},{kFDecay,900},{kAttack,4},{kDecay,2200},{kSustain,25},{kRelease,500},
            {kAmpMod,22},{kLfoRate,3.8f},{kNoise,4},{kHighpass,90},{kDrive,15},{kWidth,40},{kDelayMix,10},{kVelSens,70}});
        // ---- Lead
        program("Lead Funk Glide", {{kOsc1Wave,0},{kOsc2Wave,1},{kOsc2Oct,1},{kOsc2Detune,0},{kOsc2Level,25},{kGlide,140},
            {kCutoff,3000},{kEnvAmount,10},{kAttack,10},{kDecay,300},{kSustain,90},{kRelease,300},{kLfoRate,6},
            {kLfoPitch,0.35f},{kBendRange,12},{kDelayMix,12},{kDelayTime,300},{kDelayFeedback,25}});
        program("Lead Rave Hoover", {{kPitchEnv,-7},{kPEnvDecay,180},{kChorus,60},{kChorusRate,0.8f},{kOsc1Wave,3},{kOsc2Wave,3},{kOsc2Oct,-1},{kOsc2Detune,0},{kOsc2Level,90},{kPWMDepth,85},
            {kPWMRate,6.5f},{kGlide,70},{kCutoff,2400},{kReso,15},{kEnvAmount,20},{kDrive,42},{kAttack,3},{kDecay,400},
            {kSustain,85},{kRelease,260},{kLfoRate,5.5f},{kLfoPitch,0.12f},{kWidth,75},{kDelayMix,14},{kDelayTime,210},{kDelayFeedback,30}});
        program("Lead Whistle Sine", {{kOsc1Wave,0},{kOsc2Level,0},{kCutoff,6000},{kReso,0},{kEnvAmount,0},{kGlide,45},
            {kAttack,30},{kDecay,200},{kSustain,95},{kRelease,250},{kLfoRate,5.6f},{kLfoPitch,0.18f},{kNoise,3},
            {kDelayMix,20},{kDelayTime,380},{kDelayFeedback,35},{kWidth,60}});
        // ---- Organ
        program("Organ Drawbar", {{kVolume,-14},{kOsc1Wave,0},{kOsc2Wave,0},{kOsc2Oct,1},{kOsc2Detune,0},{kOsc2Level,70},{kCutoff,7000},
            {kReso,0},{kEnvAmount,0},{kKeyTrack,0},{kAttack,3},{kDecay,100},{kSustain,100},{kRelease,60},{kVelSens,0},
            {kAmpMod,12},{kLfoRate,6.6f},{kWidth,40}});
        program("Organ Gospel Rotary", {{kChorus,30},{kChorusRate,5.5f},{kChorusDepth,35},{kVolume,-14},{kOsc1Wave,0},{kOsc2Wave,1},{kOsc2Oct,1},{kOsc2Semi,7},{kOsc2Detune,0},{kOsc2Level,55},
            {kDrive,25},{kCutoff,5000},{kReso,0},{kEnvAmount,0},{kAttack,3},{kSustain,100},{kRelease,80},{kVelSens,0},
            {kAmpMod,25},{kLfoRate,7},{kLfoPitch,0.04f},{kWidth,70},{kDelayMix,6}});
        // ---- Pads
        program("Pads Choir Ah", {{kOsc1Wave,2},{kOsc2Wave,2},{kOsc2Detune,11},{kOsc2Level,85},{kFilterMode,1},{kCutoff,850},
            {kReso,42},{kEnvAmount,8},{kKeyTrack,40},{kAttack,450},{kDecay,1000},{kSustain,95},{kRelease,1300},{kLfoRate,5},
            {kLfoPitch,0.07f},{kNoise,8},{kWidth,80},{kDelayMix,15},{kDelayFeedback,30},{kDelayTime,360}});
        program("Pads Dark Drone", {{kVolume,-12},{kOsc1Wave,2},{kOsc2Wave,3},{kOsc2Oct,-1},{kOsc2Detune,-9},{kOsc2Level,80},{kCutoff,380},
            {kReso,30},{kEnvAmount,15},{kFAttack,3000},{kFSustain,70},{kAttack,1800},{kDecay,2000},{kSustain,100},{kRelease,3500},
            {kLfoRate,0.08f},{kLfoFilter,22},{kNoise,6},{kWidth,90},{kDelayMix,18},{kDelayFeedback,50},{kDelayTime,610}});
        program("Pads Warm Analog", {{kOsc1Wave,2},{kOsc2Wave,2},{kOsc2Detune,13},{kOsc2Level,90},{kCutoff,900},{kReso,8},
            {kEnvAmount,22},{kFAttack,1200},{kFDecay,2500},{kFSustain,60},{kFRelease,2000},{kAttack,700},{kDecay,1500},
            {kSustain,90},{kRelease,1800},{kLfoRate,0.35f},{kLfoPitch,0.06f},{kLfoFilter,10},{kWidth,85},{kDelayMix,16},
            {kDelayTime,420},{kDelayFeedback,35},{kVelSens,30}});
        // ---- Pluck
        program("Pluck Classic House", {{kOsc1Wave,2},{kOsc2Wave,2},{kOsc2Detune,15},{kOsc2Level,90},{kCutoff,650},{kReso,22},
            {kEnvAmount,55},{kFAttack,1},{kFDecay,210},{kFSustain,0},{kFRelease,200},{kAttack,1},{kDecay,330},{kSustain,0},
            {kRelease,220},{kVelSens,55},{kFilterVel,35},{kWidth,60},{kDelayMix,18},{kDelayTime,375},{kDelayFeedback,35}});
        program("Pluck Lofi Marimba", {{kOsc1Wave,0},{kOsc2Wave,1},{kOsc2Oct,2},{kOsc2Detune,0},{kOsc2Level,15},{kFm,8},
            {kCutoff,2200},{kEnvAmount,20},{kFDecay,150},{kFSustain,0},{kAttack,1},{kDecay,420},{kSustain,0},{kRelease,300},
            {kNoise,3},{kHighpass,80},{kDrive,10},{kVelSens,70}});
        program("Pluck Steel Drum", {{kPitchEnv,3},{kPEnvDecay,30},{kOsc1Wave,0},{kOsc2Wave,0},{kOsc2Oct,1},{kOsc2Semi,4},{kOsc2Detune,0},{kOsc2Level,30},
            {kRing,45},{kCutoff,3500},{kEnvAmount,15},{kFDecay,400},{kFSustain,0},{kAttack,1},{kDecay,900},{kSustain,0},
            {kRelease,600},{kVelSens,65},{kWidth,40},{kDelayMix,10}});
        // ---- Synths
        program("Synths Detuned Stack", {{kChorus,50},{kOsc1Wave,2},{kOsc2Wave,2},{kOsc2Oct,1},{kOsc2Detune,19},{kOsc2Level,75},{kCutoff,2600},
            {kReso,10},{kEnvAmount,15},{kAttack,8},{kDecay,600},{kSustain,85},{kRelease,450},{kWidth,90},{kDelayMix,14},
            {kDelayTime,300},{kDelayFeedback,30},{kLfoRate,0.5f},{kLfoPitch,0.04f}});
        program("Synths Dusty Lofi", {{kOsc1Wave,1},{kOsc2Wave,3},{kOsc2Detune,-14},{kOsc2Level,50},{kPW2,35},{kCutoff,1100},
            {kReso,12},{kEnvAmount,10},{kNoise,10},{kDrive,22},{kHighpass,140},{kAttack,6},{kDecay,700},{kSustain,70},
            {kRelease,500},{kAmpMod,6},{kLfoRate,0.6f},{kLfoPitch,0.08f},{kWidth,40},{kDelayMix,10}});
        program("Synths Poly Stab 80s", {{kChorus,60},{kChorusRate,0.5f},{kOsc1Wave,2},{kOsc2Wave,3},{kOsc2Detune,8},{kOsc2Level,70},{kPW2,40},{kCutoff,1500},
            {kReso,18},{kEnvAmount,35},{kFDecay,320},{kFSustain,25},{kAttack,2},{kDecay,500},{kSustain,55},{kRelease,260},
            {kPWMDepth,25},{kPWMRate,0.9f},{kWidth,65},{kDelayMix,12}});

        // Scene 2 for selected programs: the values that differ from Scene 1 (the program itself).
        // Every other program starts with Scene 2 == Scene 1, ready for STORE.
        struct SceneTwo { const char* name; std::initializer_list<std::pair<int, float>> changes; };
        const SceneTwo sceneTwo[] = {
            {"Bass Reese",           {{kCutoff, 2600}, {kReso, 30}, {kDrive, 60}, {kLfoFilter, 20}}},
            {"Bass Acid Circuit",    {{kCutoff, 1800}, {kReso, 88}, {kEnvAmount, 80}, {kDrive, 40}}},
            {"Bass Sub Glide",       {{kPitchEnv, 24}, {kPEnvDecay, 120}, {kDrive, 55}}},
            {"Brass Analog Section", {{kCutoff, 1600}, {kEnvAmount, 60}, {kChorus, 60}, {kDrive, 20}}},
            {"FX Sci-Fi Drone",      {{kRing, 100}, {kLfoRate, 2.5f}, {kLfoFilter, 70}, {kCutoff, 3000}}},
            {"Keys Electric Tine",   {{kFm, 55}, {kCutoff, 6000}, {kAmpMod, 30}, {kChorus, 70}}},
            {"Lead Rave Hoover",     {{kPWMDepth, 30}, {kCutoff, 5200}, {kPitchEnv, -12}, {kDrive, 65}}},
            {"Lead Detuned Saw",     {{kCutoff, 2000}, {kReso, 45}, {kLfoFilter, 30}, {kDelayMix, 25}}},
            {"Motion Amber Sweep",   {{kCutoff, 3400}, {kLfoRate, 2.0f}, {kLfoFilter, 80}, {kChorus, 70}}},
            {"Pads Warm Analog",     {{kCutoff, 2600}, {kChorus, 85}, {kLfoFilter, 25}, {kDelayMix, 28}}},
            {"Pads Choir Ah",        {{kCutoff, 1400}, {kReso, 55}, {kChorus, 80}}},
            {"Pads Dark Drone",      {{kCutoff, 1500}, {kReso, 45}, {kLfoRate, 0.4f}, {kNoise, 20}}},
            {"Pluck Classic House",  {{kCutoff, 1600}, {kFDecay, 420}, {kReso, 35}, {kDelayMix, 30}}},
            {"Strings Lush Section", {{kCutoff, 3600}, {kChorus, 75}, {kAttack, 60}}},
            {"Synths Poly Stab 80s", {{kCutoff, 3800}, {kEnvAmount, 55}, {kPWMDepth, 60}, {kChorus, 85}}},
            {"Synths Detuned Stack", {{kOsc2Detune, 35}, {kCutoff, 4800}, {kChorus, 90}}},
        };
        std::sort(bank.begin(), bank.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
        programSceneB_.resize(bank.size());
        for (size_t i = 0; i < bank.size(); ++i)
        {
            bank[i].second[kPresetDisplay] = static_cast<float>(i);
            for (const auto& st : sceneTwo)
                if (bank[i].first == st.name)
                {
                    std::vector<float> b = bank[i].second;
                    for (const auto& c : st.changes) b[(size_t)c.first] = c.second;
                    for (int k = 0; k < numParams(); ++k) b[(size_t)k] = param(k).toNormalised(b[(size_t)k]);
                    programSceneB_[i] = std::move(b);
                }
            addProgram(bank[i].first.c_str(), std::move(bank[i].second));
        }

        captureScenes(-1);

    }

    bool formatValue(int index, float plain, std::string& out) override
    {
        if (index != kPresetDisplay) return false;
        out = programName(static_cast<int>(std::lround(plain)));
        return true;
    }

    // ----- scenes -----------------------------------------------------------
    // Program change: Scene 1 = the program; Scene 2 = its stored variation or a copy of Scene 1.
    void programChanged() override { captureScenes(currentProgram()); }

    void beginStateRestore() override { scenesFromState_.store(false, std::memory_order_relaxed); stateRestoreSeen_ = true; }

    void saveExtraState(std::vector<uint8_t>& out) override
    {
        out.push_back('S'); out.push_back('C'); out.push_back(1);   // tag + version
        for (int s = 0; s < 2; ++s)
            for (int k = 0; k < kNumParamsTotal; ++k)
            {
                uint32_t bits; const float v = scene_[s][k].load(std::memory_order_relaxed);
                std::memcpy(&bits, &v, 4);
                for (int b = 0; b < 4; ++b) out.push_back((uint8_t)(bits >> (8 * b)));
            }
    }

    void loadExtraState(const uint8_t* data, size_t size) override
    {
        // Older states may have fewer parameters; read what is there, keep the rest from the live sound.
        if (size < 3 || data[0] != 'S' || data[1] != 'C') return;
        const size_t perScene = (size - 3) / 8;
        for (int s = 0; s < 2; ++s)
            for (int k = 0; k < kNumParamsTotal; ++k)
            {
                float v = getNormalised(k);
                if ((size_t)k < perScene)
                {
                    const uint8_t* q = data + 3 + (size_t)(s * (int)perScene + k) * 4;
                    const uint32_t bits = (uint32_t)q[0] | (uint32_t)q[1] << 8 | (uint32_t)q[2] << 16 | (uint32_t)q[3] << 24;
                    std::memcpy(&v, &bits, 4);
                }
                scene_[s][k].store(v, std::memory_order_relaxed);
            }
        scenesFromState_.store(true, std::memory_order_relaxed);
    }

    // ----- lifecycle --------------------------------------------------------
    void prepare(double sampleRate, int /*maxBlockSize*/) override
    {
        for (auto& v : voices_)
        {
            v.osc1.setSampleRate(sampleRate); v.osc2.setSampleRate(sampleRate);
            v.filter.setSampleRate(sampleRate);
            v.ampEnv.setSampleRate(sampleRate); v.filtEnv.setSampleRate(sampleRate);
        }
        lfo_.setSampleRate(sampleRate);
        pwm_.setSampleRate(sampleRate);
        sampleRate_ = static_cast<float>(sampleRate);
        chorus_.prepare(static_cast<int>(sampleRate * 0.03) + 4);   // 30 ms covers 7.5 +- 3.5 ms
        echo_.prepare(static_cast<int>(sampleRate) + 1);
        delayTime_.setTime(45.0f, sampleRate);
        controllers_.prepare(sampleRate, 10.0f);
        volume_.setTime(10.0f, sampleRate);
        volume_.snap(dbToGain(get(kVolume)));
    }

    void reset() override
    {
        for (auto& v : voices_) { v.ampEnv.reset(); v.filtEnv.reset(); v.filter.reset(); v.note = -1; }
        alloc_.reset();
        lfo_.reset();
        pwm_.reset();
        echo_.reset();
        chorus_.reset();
        chorusPhase_ = 0.0f;
        delayTime_.snap(get(kDelayTime));
        highpassMemory_ = 0.0f;
        noiseState_ = 0x2492db49u;
        controllers_.reset();
        midiBend_ = 0;
        for (int key = 0; key < keyCount; ++key)
        {
            midiHeld_[key] = false;
            lastVisible_[key] = getBool(kFirstKey + key);
            touchHeld_[key] = false;
        }
        volume_.snap(dbToGain(get(kVolume)));
        // A state saved before scenes existed: both scenes start as the restored sound.
        if (restoredWithoutScenes()) captureScenes(-1);
        lastMorph_ = get(kSceneMorph);
        lastScene_ = getInt(kScene);
        lastStore_ = getBool(kSceneStore);
    }

    // ----- audio ------------------------------------------------------------
    void process(mpc::ProcessContext& ctx) override
    {
        updateScenes();
        updateBlockSettings(ctx);
        for (int key = 0; key < keyCount; ++key)
        {
            const bool visible = getBool(kFirstKey + key);
            if (visible == lastVisible_[key]) continue;
            touchHeld_[key] = visible;
            lastVisible_[key] = visible;
            if (!midiHeld_[key])
                handleMidi(visible ? mpc::MidiEvent::noteOn(0, key + firstNote, 100)
                                   : mpc::MidiEvent::noteOff(0, key + firstNote));
        }

        // [4] Split the block at MIDI event offsets so notes start on the right sample.
        int pos = 0;
        for (int e = 0; e < ctx.numMidiEvents; ++e)
        {
            const mpc::MidiEvent& ev = ctx.midi[e];
            if (ev.sampleOffset > pos) { render(ctx, pos, ev.sampleOffset); pos = ev.sampleOffset; }
            handleHostMidi(ev);
        }
        render(ctx, pos, ctx.numFrames);

        // Mono voice mix is in outputs[0]; apply master volume and copy to the right channel.
        float* L = ctx.outputs[0];
        float* R = ctx.numOutputs > 1 ? ctx.outputs[1] : nullptr;
        const float pan = get(kPan) * 0.01f;
        const float width = get(kWidth) * 0.01f;
        const float wet = get(kDelayMix) * 0.01f;
        const float feedback = get(kDelayFeedback) * 0.01f;
        const float hpf = get(kHighpass);
        const float hpCoefficient = 1.0f - std::exp(-kTwoPi * hpf / static_cast<float>(ctx.sampleRate));
        delayTime_.setTarget(get(kDelayTime));
        const float sr = static_cast<float>(ctx.sampleRate);
        const float chorusMix = get(kChorus) * 0.005f;                       // 0..0.5: 50/50 at 100 %
        const float chorusInc = get(kChorusRate) / sr;
        const float chorusBase = 0.0075f * sr;
        const float chorusSwing = get(kChorusDepth) * 0.01f * 0.0035f * sr;
        for (int i = 0; i < ctx.numFrames; ++i)
        {
            const float g = volume_.process();
            highpassMemory_ += hpCoefficient * (L[i] - highpassMemory_);
            const float dry = hpf <= 10.0f ? L[i] : L[i] - highpassMemory_;

            // chorus: two taps of one delay, swept in opposite directions by a triangle LFO
            chorus_.write(dry);
            chorusPhase_ += chorusInc;
            if (chorusPhase_ >= 1.0f) chorusPhase_ -= 1.0f;
            const float tri = 4.0f * std::fabs(chorusPhase_ - 0.5f) - 1.0f;
            float left = dry, right = dry;
            if (chorusMix > 0.0f)
            {
                left  += chorusMix * (chorus_.readLinear(chorusBase + chorusSwing * tri) - dry);
                right += chorusMix * (chorus_.readLinear(chorusBase - chorusSwing * tri) - dry);
            }

            const float delaySamples = delayTime_.process() * sr * 0.001f;
            const float echo = echo_.readLinear(delaySamples);
            const float early = echo_.readLinear(delaySamples * (1.0f - width * 0.27f));
            echo_.write(0.5f * (left + right) + feedback * echo);
            L[i] = g * (left + wet * echo) * (1.0f - std::max(0.0f, pan));
            if (R) R[i] = g * (right + wet * early) * (1.0f + std::min(0.0f, pan));
        }
    }

private:
    // Parameters that belong to a scene: the whole sound, not master volume, wheels, LCD, keys or
    // the scene controls themselves.
    static bool inScene(int k) { return (k >= kOsc1Wave && k <= kHighpass) || (k >= kPitchEnv && k <= kChorusDepth); }

    bool restoredWithoutScenes()
    {
        // set by beginStateRestore(), cleared again by loadExtraState() when scene data was present
        const bool pending = stateRestoreSeen_ && !scenesFromState_.load(std::memory_order_relaxed);
        stateRestoreSeen_ = false;
        return pending;
    }

    // which < 0: both scenes = the live sound. Otherwise program `which` (with its Scene 2 if defined).
    void captureScenes(int which)
    {
        const std::vector<float>* b = (which >= 0 && which < (int)programSceneB_.size() && !programSceneB_[(size_t)which].empty())
                                    ? &programSceneB_[(size_t)which] : nullptr;
        for (int k = 0; k < kNumParamsTotal; ++k)
        {
            const float live = getNormalised(k);
            scene_[0][k].store(live, std::memory_order_relaxed);
            scene_[1][k].store(b ? (*b)[(size_t)k] : live, std::memory_order_relaxed);
        }
    }

    // Runs at the start of every block (audio thread): store, recall, wheel morph, morph.
    void updateScenes()
    {
        int scene = getInt(kScene);
        float morph = get(kSceneMorph);

        const bool store = getBool(kSceneStore);
        if (store && !lastStore_)
        {
            for (int k = 0; k < kNumParamsTotal; ++k)
                if (inScene(k)) scene_[scene][k].store(getNormalised(k), std::memory_order_relaxed);
            set(kSceneMorph, scene ? 100.0f : 0.0f);   // the stored sound is now exactly this scene
            morph = lastMorph_ = scene ? 100.0f : 0.0f;
        }
        lastStore_ = store;

        if (scene != lastScene_)                        // SCENE button: jump to that scene
        {
            morph = scene ? 100.0f : 0.0f;
            set(kSceneMorph, morph);
            lastScene_ = scene;
            lastMorph_ = -1.0f;                         // force the recall below
        }
        else if (getBool(kWheelMorph))                  // mod wheel (hardware or on-screen) drives morph
        {
            const float wheel = 100.0f * std::max(get(kTouchMod) * 0.01f, controllers_.modWheel());
            if (std::fabs(wheel - morph) > 0.2f) { morph = wheel; set(kSceneMorph, morph); }
        }

        if (std::fabs(morph - lastMorph_) > 0.05f)
        {
            const float t = clamp(morph * 0.01f, 0.0f, 1.0f);
            for (int k = 0; k < kNumParamsTotal; ++k)
                if (inScene(k))
                {
                    const float a = scene_[0][k].load(std::memory_order_relaxed);
                    const float b = scene_[1][k].load(std::memory_order_relaxed);
                    if (a != b || lastMorph_ < 0.0f) setNormalised(k, a + (b - a) * t);
                }
            lastMorph_ = morph;
            const int nearest = t >= 0.5f ? 1 : 0;      // keep the buttons lit on the nearer scene
            if (nearest != scene) { set(kScene, (float)nearest); lastScene_ = nearest; }
        }
    }

    std::vector<std::vector<float>> programSceneB_;     // per program, normalised; empty = none
    std::atomic<float> scene_[2][kNumParamsTotal];
    std::atomic<bool> scenesFromState_{false};
    bool stateRestoreSeen_ = false;
    float lastMorph_ = 0.0f;
    int lastScene_ = 0;
    bool lastStore_ = false;

    static constexpr int kNumVoices = 8;
    static constexpr int kChunk = 64;        // [7] max samples rendered per inner loop (fixed scratch size)
    static constexpr int kCtrlInterval = 16; // [5] samples between coefficient updates

    // [3] Everything one note needs.
    struct Voice
    {
        PolyBlepOsc osc1, osc2;
        SVF filter;
        ADSR ampEnv, filtEnv;
        Smoother glide;          // smooths the MIDI note number (so glide is linear in pitch)
        int note = -1;
        float penv = 0.0f;            // pitch envelope, 1 at note-on decaying towards 0
        
        unsigned ctrl = 0;            // control-rate counter
        float velocity = 1.0f, baseHz = 440.0f;
    };

    // Per-block parameter snapshot (read once; parameters are atomics that the UI thread writes).
    struct Settings
    {
        int wave1, wave2, oct1, oct2, semi2, mode;
        float ratio1, ratio2, ring, filterVel, ampMod, fm;
        bool sync;
        float noise, pwmDepth, pw2;
        float penvAmt, penvCoef;      // semitones; per-control-tick decay factor
        bool penvOsc2;
        bool wheelMorph;
        float detune2, lvl1, lvl2, pw, glideMs, cutoff, reso, envAmt, drive, keyTrack, velSens, lfoPitch, lfoFilter, wheelVib;
    } s_{};

    void updateBlockSettings(mpc::ProcessContext& ctx)
    {
        s_.wave1 = getInt(kOsc1Wave); s_.wave2 = getInt(kOsc2Wave);
        s_.oct1 = getInt(kOsc1Oct);   s_.oct2 = getInt(kOsc2Oct); s_.semi2 = getInt(kOsc2Semi);
        s_.detune2 = get(kOsc2Detune); s_.lvl1 = get(kOsc1Level) * 0.01f; s_.lvl2 = get(kOsc2Level) * 0.01f;
        s_.pw = get(kPulseWidth) * 0.01f; s_.glideMs = get(kGlide);
        s_.cutoff = get(kCutoff); s_.reso = get(kReso) * 0.01f; s_.mode = getInt(kFilterMode);
        s_.envAmt = get(kEnvAmount) * 0.01f; s_.drive = get(kDrive) * 0.01f; s_.keyTrack = get(kKeyTrack) * 0.01f;
        s_.velSens = get(kVelSens) * 0.01f;
        s_.lfoPitch = get(kLfoPitch); s_.lfoFilter = get(kLfoFilter) * 0.01f; s_.wheelVib = get(kWheelVib);

        s_.ratio1 = semitonesToRatio(12.0f * s_.oct1) * centsToRatio(get(kFine1));
        s_.ratio2 = semitonesToRatio(12.0f * s_.oct2 + s_.semi2) * centsToRatio(s_.detune2);
        s_.ring = get(kRing) * 0.01f;
        s_.filterVel = get(kFilterVel) * 0.01f;
        s_.ampMod = get(kAmpMod) * 0.01f;
        s_.sync = getBool(kSync);
        s_.noise = get(kNoise) * 0.002f;
        s_.pwmDepth = get(kPWMDepth) * 0.004f;
        s_.pw2 = get(kPW2) * 0.01f;
        pwm_.setFrequency(get(kPWMRate));
        s_.fm = get(kFm) * 0.009f;
        s_.penvAmt = get(kPitchEnv);
        s_.penvOsc2 = getInt(kPEnvDest) == 1;
        s_.wheelMorph = getBool(kWheelMorph);
        // reach ~1 % (-4.6 time constants) after the decay time
        s_.penvCoef = std::exp(-4.6f * kCtrlInterval / std::max(1.0f, get(kPEnvDecay) * 0.001f * static_cast<float>(ctx.sampleRate)));
        alloc_.setBendRange(static_cast<float>(getInt(kBendRange)));
        applyBend();
        touchMod_ = get(kTouchMod) * 0.01f;
        volume_.setTarget(dbToGain(get(kVolume)));

        // [6] LFO: free running in Hz, or locked to the song position when synced and playing.
        lfo_.setShape(getInt(kLfoShape));
        if (getBool(kLfoSync))
        {
            lfo_.setTempoSync(ctx.transport.bpm, divisionBeats(getInt(kLfoDiv)));
            if (ctx.transport.playing && ctx.transport.ppqValid) lfo_.syncToPpq(ctx.transport.ppqPos);
        }
        else lfo_.setFrequency(get(kLfoRate));

        const float fa = get(kFAttack), fd = get(kFDecay), fs = get(kFSustain) * 0.01f, fr = get(kFRelease);
        const float aa = get(kAttack),  ad = get(kDecay),  as = get(kSustain) * 0.01f,  ar = get(kRelease);
        for (auto& v : voices_)
        {
            v.ampEnv.set(aa, ad, as, ar);
            v.filtEnv.set(fa, fd, fs, fr);
            v.glide.setTime(s_.glideMs, ctx.sampleRate);
            v.osc1.setWave(s_.wave1); v.osc2.setWave(s_.wave2);
            v.osc1.setPulseWidth(s_.pw); v.osc2.setPulseWidth(get(kPW2) * 0.01f);
            v.filter.setDrive(1.0f + s_.drive * 9.0f);
        }
    }

    void applyBend()
    {
        alloc_.setPitchBendNormalised(clamp(midiBend_ / 8192.0f + get(kTouchBend) * 0.01f, -1.0f, 1.0f));
    }

    void handleHostMidi(const mpc::MidiEvent& ev)
    {
        if (ev.isAllNotesOff())
        {
            for (int key = 0; key < keyCount; ++key)
            {
                midiHeld_[key] = touchHeld_[key] = lastVisible_[key] = false;
                set(kFirstKey + key, 0);
            }
        }
        if ((ev.isNoteOn() || ev.isNoteOff()) && ev.note() >= firstNote && ev.note() <= lastNote)
        {
            const int key = ev.note() - firstNote;
            if (midiHeld_[key] == ev.isNoteOn()) return;
            midiHeld_[key] = ev.isNoteOn();
            lastVisible_[key] = midiHeld_[key] || touchHeld_[key];
            set(kFirstKey + key, lastVisible_[key] ? 1 : 0);
            if (touchHeld_[key]) return;
        }
        handleMidi(ev);
    }

    void handleMidi(const mpc::MidiEvent& ev)
    {
        if (ev.isNoteOn())
        {
            const int lastNote = alloc_.lastNote();
            const int vi = alloc_.noteOn(ev.note(), ev.velocity());
            Voice& v = voices_[vi];
            const bool wasSounding = v.ampEnv.isActive();
            v.note = ev.note();
            v.velocity = ev.velocity() / 127.0f;
            // Glide from the previous note if glide is on, otherwise jump.
            if (s_.glideMs > 0.0f && lastNote >= 0) { if (!wasSounding) v.glide.snap((float)lastNote); v.glide.setTarget((float)ev.note()); }
            else v.glide.snap((float)ev.note());
            if (!wasSounding) { v.osc1.resetPhase(); v.osc2.resetPhase(0.25f); v.filter.reset(); }
            v.ampEnv.noteOn(); v.filtEnv.noteOn();
            v.penv = 1.0f;
            v.ctrl = 0;   // force a coefficient update on the first sample
        }
        else if (ev.isNoteOff())
        {
            const int vi = alloc_.noteOff(ev.note());
            if (vi >= 0) releaseVoice(vi);
        }
        else if (ev.isAllNotesOff())
        {
            alloc_.allNotesOff([this](int vi) { releaseVoice(vi); });
        }
        else if (ev.isController() && ev.controller() == cc::Sustain)
        {
            controllers_.handle(ev);
            alloc_.setSustain(ev.controllerValue() >= 64, [this](int vi) { releaseVoice(vi); });
        }
        else if (ev.isPitchBend())
        {
            midiBend_ = ev.pitchBend();
            applyBend();
        }
        else controllers_.handle(ev);   // mod wheel, aftertouch, other CCs
    }

    void releaseVoice(int vi) { voices_[vi].ampEnv.noteOff(); voices_[vi].filtEnv.noteOff(); }

    // Render [from, to) of the block for all voices into outputs[0].
    void render(mpc::ProcessContext& ctx, int from, int to)
    {
        float* out = ctx.outputs[0];
        while (from < to)
        {
            const int n = (to - from) < kChunk ? (to - from) : kChunk;
            // Global modulators for this chunk.
            for (int i = 0; i < n; ++i) { controllers_.tick(); lfoBuf_[i] = lfo_.process(); pwmBuf_[i] = pwm_.process(); }
            const float wheel = s_.wheelMorph ? 0.0f : std::max(touchMod_, controllers_.modWheel());   // wheel morphs scenes instead
            const float vib = s_.lfoPitch + s_.wheelVib * wheel;   // semitones of pitch LFO

            for (int vi = 0; vi < kNumVoices; ++vi)
            {
                Voice& v = voices_[vi];
                if (!v.ampEnv.isActive()) continue;
                renderVoice(v, out + from, n, vib);
                if (!v.ampEnv.isActive()) alloc_.voiceFinished(vi);   // release finished: free the slot
            }
            from += n;
        }
    }

    void renderVoice(Voice& v, float* out, int n, float vibSemitones)
    {
        for (int i = 0; i < n; ++i)
        {
            const float fenv = v.filtEnv.process();
            const float aenv = v.ampEnv.process();

            // [5] Control rate: pitch, cutoff and filter coefficients every kCtrlInterval samples.
            if ((v.ctrl++ % kCtrlInterval) == 0)
            {
                const float note = v.glide.value();
                const float lfo = lfoBuf_[i];
                const float bend = s_.penvAmt * v.penv;   // pitch envelope, semitones
                v.penv *= s_.penvCoef;
                const float hz = alloc_.noteToHz(note) * semitonesToRatio(lfo * vibSemitones + (s_.penvOsc2 ? 0.0f : bend));
                const float nyquistGuard = 0.45f * sampleRate_;
                v.osc1.setFrequency(std::min(hz * s_.ratio1, nyquistGuard));
                v.baseHz = std::min(hz * s_.ratio2 * (s_.penvOsc2 && bend != 0.0f ? semitonesToRatio(bend) : 1.0f), nyquistGuard);
                v.osc1.setPulseWidth(s_.pw + s_.pwmDepth * pwmBuf_[i]);
                v.osc2.setPulseWidth(s_.pw2 - s_.pwmDepth * pwmBuf_[i]);

                float octaves = s_.filterVel * (v.velocity - 0.5f) * 4.0f
                              + s_.envAmt * fenv * 8.0f                 // envelope: up to +-8 octaves
                              + s_.lfoFilter * lfo * 4.0f               // LFO: up to +-4 octaves
                              + s_.keyTrack * (note - 60.0f) / 12.0f;   // key tracking around middle C
                v.filter.set(s_.cutoff * std::pow(2.0f, clamp(octaves, -10.0f, 10.0f)), s_.reso);
            }
            // The glide smoother runs per sample so it is accurate even with short glides.
            v.glide.process();

            const float phase = v.osc1.phase();
            const float osc1 = v.osc1.process();
            if (s_.sync && v.osc1.phase() < phase) v.osc2.resetPhase();
            v.osc2.setFrequency(v.baseHz * (1.0f + s_.fm * osc1));
            const float osc2 = v.osc2.process();
            noiseState_ ^= noiseState_ << 13;
            noiseState_ ^= noiseState_ >> 17;
            noiseState_ ^= noiseState_ << 5;
            const float noise = static_cast<float>(noiseState_ >> 8) * (1.0f / 8388608.0f) - 1.0f;
            const float mix = s_.noise * noise + osc1 * s_.lvl1 + osc2 * s_.lvl2 + s_.ring * osc1 * osc2;
            const float filtered = v.filter.process(mix, s_.mode);
            const float tremolo = 1.0f - s_.ampMod * (0.5f - 0.5f * lfoBuf_[i]);
            out[i] += filtered * aenv * lerp(1.0f, v.velocity, s_.velSens) * tremolo * 0.22f;
        }
    }

    Voice voices_[kNumVoices];
    VoiceAllocator<kNumVoices> alloc_;
    LFO lfo_, pwm_;
    DelayLine echo_, chorus_;
    float chorusPhase_ = 0.0f;
    float sampleRate_ = 44100.0f;
    Smoother delayTime_;
    float highpassMemory_ = 0.0f;
    uint32_t noiseState_ = 0x2492db49u;
    float pwmBuf_[kChunk] = {};
    static constexpr int firstNote = 36;
    static constexpr int lastNote = 96;
    static constexpr int keyCount = lastNote - firstNote + 1;
    bool midiHeld_[keyCount] = {};
    bool touchHeld_[keyCount] = {};
    bool lastVisible_[keyCount] = {};
    int midiBend_ = 0;
    float touchMod_ = 0.0f;
    MidiControllers controllers_;
    Smoother volume_;
    float lfoBuf_[kChunk] = {0};
};

MPC_PLUGIN_ENTRY(ANCircuit)
