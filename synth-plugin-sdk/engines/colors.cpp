// Port of Airwindows BussColors4 (Copyright (c) airwindows), converted to float.
// MIT license: synth-plugin-sdk/LICENSE-AIRWINDOWS.txt.
// Fixed to 44.1 kHz, so the sample rate scaling of the original is gone.
#include "bus_common.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace polysynth
{

namespace
{

enum class ColorsParamId : int
{
    BUS_MIXER_PARAM_IDS,
    kColor,
    kInputTrim,
    kOutputTrim,
    kDryWet,
};

constexpr int kConsoleCount = 8;
constexpr int kTaps = 33;
constexpr int kRingSize = 64;
constexpr int kSagSize = 89;
constexpr int kSagStart = 44;

struct Console
{
    const char* name;
    int sagLength;
    float gainDb;
    float outGainDb;
};

constexpr Console kConsoles[kConsoleCount] = {
    { "Dark", 4, -5.2f, -0.3f },  { "Rock", 3, -6.2f, 0.5f }, { "Lush", 5, -2.9f, -0.7f },
    { "Vibe", 8, -1.1f, -0.6f },  { "Holo", 5, -5.1f, -0.2f }, { "Punch", 7, -3.6f, 0.3f },
    { "Steel", 7, -2.3f, 0.1f },  { "Tube", 6, -2.9f, 0.9f },
};

// Convolution taps per console: tap n (1..kTaps) weighs the sample n samples ago by
// base + slope * sag, where sag follows the recent signal level.
constexpr float kBase[kConsoleCount][kTaps] = {
    {
        0.612832889f, -0.240363807f, 0.0910466976f, -0.0237829077f,
        -0.0283281849f, 0.0326879768f, -0.040244642f, 0.0186489007f,
        -0.0163273195f, -0.00318907091f, -0.00208573465f, -0.00907033902f,
        -0.00199458794f, -0.00705979153f, -0.00429488975f, -0.00497724879f,
        -0.00506059306f, -0.00483432223f, -0.00495100421f, -0.00489319521f,
        -0.00489177658f, -0.00487900895f, -0.00486234009f, -0.0048573749f,
        -0.00484106071f, -0.00483219429f, -0.00482013597f, -0.00480949628f,
        -0.00479992056f, -0.00478750758f, -0.00477828651f, -0.00476906544f,
        -0.00475700712f,
    },
    {
        0.678879162f, -0.256710507f, 0.151358399f, -0.11813513f,
        0.0832910435f, -0.0766381746f, 0.0547758615f, -0.0554731474f,
        0.0382294836f, -0.0419938334f, 0.0269579654f, -0.0322871506f,
        0.0184692969f, -0.0252805044f, 0.0120784485f, -0.0189446438f,
        0.00667804408f, -0.0140841805f, 0.00228696509f, -0.0100627789f,
        -0.00132368374f, -0.00676615716f, -0.00426288438f, -0.00408897699f,
        -0.00662040619f, -0.00196101294f, -0.00845620581f, -0.00032595215f,
        -0.00982957737f, 0.000869205738f, -0.0107902087f, 0.00167613606f,
        -0.0113805001f,
    },
    {
        0.206416027f, -0.076018167f, 0.0392976556f, 0.00298333158f,
        -0.00724006282f, 0.0307310896f, -0.0233243469f, 0.0379260687f,
        -0.0243705938f, 0.0341676431f, -0.0176166987f, 0.0253823775f,
        -0.00770737341f, 0.0158070623f, 0.0005511924f, 0.00818552143f,
        0.00661842704f, 0.00362447476f, 0.00957098027f, 0.00193621774f,
        0.0100543303f, 0.00221712429f, 0.00911255639f, 0.00339667169f,
        0.00774096948f, 0.00463907627f, 0.00658222997f, 0.0055034708f,
        0.00588754981f, 0.00590293898f, 0.0055895201f, 0.00598183558f,
        0.0055522393f,
    },
    {
        -0.258679354f, 0.115093673f, -0.0670985358f, 0.0187100636f,
        -0.00794797957f, -0.0195692182f, 0.0168212026f, -0.0340106904f,
        0.0236995027f, -0.0347707118f, 0.0202436972f, -0.0281908773f,
        0.0114794674f, -0.0189477701f, 0.0030137033f, -0.0106714784f,
        -0.00402715398f, -0.00502221703f, -0.00808788533f, -0.00232696589f,
        -0.00943950821f, -0.00193709517f, -0.00899713953f, -0.00280584332f,
        -0.00780381002f, -0.0040037031f, -0.00661527728f, -0.00496545527f,
        -0.00580728821f, -0.00549309985f, -0.00542194778f, -0.00565992081f,
        -0.00532121563f,
    },
    {
        0.591884403f, -0.244397509f, 0.141098761f, -0.100535071f,
        0.0585928788f, -0.0433740689f, 0.0158990068f, -0.0108723485f,
        -0.0084578243f, 0.00662278587f, -0.0200059219f, 0.0132115778f,
        -0.0224995536f, 0.0119649208f, -0.0190591743f, 0.00761909482f,
        -0.0136274478f, 0.00200183123f, -0.00833042637f, -0.00258481175f,
        -0.0045974448f, -0.00534277031f, -0.0027233292f, -0.00637243782f,
        -0.0023300159f, -0.00623296728f, -0.00276177096f, -0.00559184755f,
        -0.00343180144f, -0.00493325429f, -0.00396140828f, -0.0044849788f,
        -0.00425146889f,
    },
    {
        0.0929987061f, -0.119478477f, 0.0907160626f, -0.0856198277f,
        0.0644054922f, -0.0598799181f, 0.0398023314f, -0.0364840263f,
        0.0182686087f, -0.0172396862f, 0.00187588812f, -0.00381796424f,
        -0.00852092214f, 0.00315560292f, -0.0125863091f, 0.00536435649f,
        -0.0127297566f, 0.00403818975f, -0.0104261737f, 0.00126599583f,
        -0.00747876208f, -0.00149873689f, -0.00503221309f, -0.00342998225f,
        -0.00355585978f, -0.00437201793f, -0.00299217874f, -0.00457924652f,
        -0.00298182935f, -0.00438838442f, -0.00323984219f, -0.00407693981f,
        -0.00350435348f,
    },
    {
        -0.235059237f, 0.081884367f, -0.0507579848f, -0.00455811822f,
        -0.000276105214f, -0.0352924628f, 0.0178411159f, -0.043949507f,
        0.0199077078f, -0.0407362957f, 0.0134964857f, -0.0319159025f,
        0.00348795528f, -0.0219849628f, -0.00504771153f, -0.013910757f,
        -0.011427625f, -0.00893541815f, -0.0145970497f, -0.00694755135f,
        -0.0151669563f, -0.00705917318f, -0.0142050121f, -0.00815905657f,
        -0.0127432653f, -0.00937146928f, -0.0114657398f, -0.0102129436f,
        -0.010652171f, -0.010587512f, -0.0102655783f, -0.0106092918f,
        -0.0101453353f,
    },
    {
        -0.206416027f, 0.076018167f, -0.0392976556f, -0.00298333158f,
        0.00724006282f, -0.0307310896f, 0.0233243469f, -0.0379260687f,
        0.0243705938f, -0.0341676431f, 0.0176166987f, -0.0253823775f,
        0.00770737341f, -0.0158070623f, -0.0005511924f, -0.00818552143f,
        -0.00661842704f, -0.00362447476f, -0.00957098027f, -0.00193621774f,
        -0.0100543303f, -0.00221712429f, -0.00911255639f, -0.00339667169f,
        -0.00774096948f, -0.00463907627f, -0.00658222997f, -0.0055034708f,
        -0.00588754981f, -0.00590293898f, -0.0055895201f, -0.00598183558f,
        -0.0055522393f,
    },
};

constexpr float kSlope[kConsoleCount][kTaps] = {
    {
        0.000240114107f, 0.000207895182f, 0.000128296427f, 0.000176736465f,
        0.000135361877f, 0.000150351267f, 0.000150349231f, 0.000145132817f,
        0.000155090891f, 0.000147848121f, 0.000153505208f, 0.000154429642f,
        0.0001559564f, 0.000157300694f, 0.000157436979f, 0.0001601476f,
        0.000161948241f, 0.000163290501f, 0.000162975098f, 0.000164728397f,
        0.000167918759f, 0.000167559939f, 0.000169681573f, 0.000171807133f,
        0.000172510737f, 0.000173216838f, 0.000173921869f, 0.000175690988f,
        0.000177460464f, 0.0001774563f, 0.000179580433f, 0.000181704565f,
        0.000180991446f,
    },
    {
        0.000687875523f, -0.000176917495f, 7.48148037e-05f, -5.19113812e-05f,
        1.87105466e-05f, -2.75135907e-05f, 7.44843213e-06f, -1.02528993e-05f,
        -2.49791561e-06f, 6.73288407e-07f, -7.96704607e-06f, 5.79711817e-06f,
        -9.84017805e-06f, 7.01189792e-06f, -1.52263029e-05f, 1.20545637e-05f,
        -1.34360428e-05f, 1.24644358e-05f, -1.50676405e-05f, 9.70723079e-06f,
        -1.18884724e-05f, 1.20912984e-05f, -1.28683694e-05f, 1.10254257e-05f,
        -1.20632853e-05f, 9.50703615e-06f, -1.2799703e-05f, 9.20518241e-06f,
        -1.17774536e-05f, 9.13758382e-06f, -9.00750154e-06f, 7.32769151e-06f,
        -9.46908207e-06f,
    },
    {
        -0.000789521854f, -0.000227863342f, -0.000545179932f, -0.000330837565f,
        -0.000454836835f, -0.000381900605f, -0.000403472887f, -0.000396736873f,
        -0.000372212105f, -0.000403148508f, -0.000359894843f, -0.000401491191f,
        -0.000354621187f, -0.000375631413f, -0.000354092993f, -0.00036507661f,
        -0.000345505286f, -0.000355530128f, -0.00034091691f, -0.000345545291f,
        -0.000338782232f, -0.000334814101f, -0.000332634252f, -0.00032634428f,
        -0.000325998688f, -0.000321319932f, -0.000320149774f, -0.000315571533f,
        -0.000320413072f, -0.000304578574f, -0.000304480535f, -0.000307150643f,
        -0.000303193679f,
    },
    {
        0.000457556571f, -0.000174942707f, 0.000589131026f, -3.387358e-05f,
        0.000442247847f, 6.71893675e-05f, 0.000328574463f, 0.000136341829f,
        0.000231126858f, 0.000180297922f, 0.000173378134f, 0.000214385387f,
        0.00014424066f, 0.000215491463f, 0.000135274601f, 0.000209606899f,
        0.000144215827f, 0.00019805767f, 0.000160954441f, 0.00018384471f,
        0.000170989873f, 0.000181519959f, 0.000173858351f, 0.000177421642f,
        0.000180025008f, 0.000174716911f, 0.000181373234f, 0.000176818726f,
        0.000181862204f, 0.000177229854f, 0.000184869002f, 0.000180058244f,
        0.000186431896f,
    },
    {
        -8.36146967e-05f, -2.6516784e-05f, -8.40487181e-06f, -1.76810096e-05f,
        -3.61398066e-06f, -7.35941182e-06f, 2.07347388e-06f, -7.32123412e-06f,
        1.33058605e-06f, -4.24594731e-06f, -6.32896879e-06f, -1.42117159e-05f,
        -1.63937127e-06f, -5.35385221e-06f, -1.21672882e-06f, -3.26242895e-06f,
        -3.59274216e-06f, -8.92074528e-07f, -9.46767677e-06f, 8.74293515e-07f,
        4.95197587e-07f, -3.97547847e-06f, -4.00772291e-07f, 1.39419072e-06f,
        -4.20129916e-06f, -1.90106649e-07f, -5.80301901e-06f, -8.05972878e-07f,
        2.43701142e-06f, -3.00985741e-06f, 5.14596818e-07f, -7.44412842e-06f,
        8.23460165e-07f,
    },
    {
        -9.58236237e-05f, 4.5008916e-05f, 5.63949898e-05f, 4.96485561e-05f,
        2.42805214e-05f, -1.01867082e-06f, 3.31243005e-05f, 2.11618638e-05f,
        3.11511003e-05f, 2.45063412e-05f, 2.8382062e-05f, 3.1558155e-05f,
        1.70265116e-05f, 2.54786168e-05f, 4.55531924e-05f, 1.81239366e-05f,
        4.10377531e-05f, 3.76461549e-05f, 3.60521043e-05f, 4.30545867e-05f,
        3.73120702e-05f, 5.0866018e-05f, 3.63608678e-05f, 4.10309118e-05f,
        3.69898215e-05f, 2.72023567e-05f, 4.44695473e-05f, 3.85906578e-05f,
        2.06471093e-05f, 5.22300842e-05f, 3.39798754e-05f, 3.93577244e-05f,
        5.52546394e-05f,
    },
    {
        0.000283128593f, -8.81772135e-05f, 0.000188171666f, -1.922903e-05f,
        0.000132525255f, 2.77298922e-05f, 0.00010230277f, 5.91060713e-05f,
        7.64032834e-05f, 7.71232712e-05f, 5.95913058e-05f, 8.41800058e-05f,
        5.48915632e-05f, 8.47160119e-05f, 5.52506059e-05f, 7.92963073e-05f,
        5.96703674e-05f, 7.53569776e-05f, 5.9691996e-05f, 6.9301271e-05f,
        6.36580007e-05f, 6.4972091e-05f, 6.55565458e-05f, 6.10562253e-05f,
        6.54265286e-05f, 6.05126787e-05f, 6.38151161e-05f, 5.93039786e-05f,
        6.37150544e-05f, 6.04285748e-05f, 6.00777616e-05f, 6.11470301e-05f,
        5.96356793e-05f,
    },
    {
        0.000789521854f, 0.000227863342f, 0.000545179932f, 0.000330837565f,
        0.000454836835f, 0.000381900605f, 0.000403472887f, 0.000396736873f,
        0.000372212105f, 0.000403148508f, 0.000359894843f, 0.000401491191f,
        0.000354621187f, 0.000375631413f, 0.000354092993f, 0.00036507661f,
        0.000345505286f, 0.000355530128f, 0.00034091691f, 0.000345545291f,
        0.000338782232f, 0.000334814101f, 0.000332634252f, 0.00032634428f,
        0.000325998688f, 0.000321319932f, 0.000320149774f, 0.000315571533f,
        0.000320413072f, 0.000304578574f, 0.000304480535f, 0.000307150643f,
        0.000303193679f,
    },
};

} // namespace

/**
 * Console colouring for the bus: drives the signal into a saturation stage, runs it through the
 * impulse response of one of eight consoles whose weights depend on the recent level, then
 * through a second soft saturation.
 */
class ColorsVoice : public bus::BusVoice<ColorsVoice, ColorsParamId>
{
  public:
    void process(const Context& /*ctx*/,
                 std::optional<AudioBufferStereoRef> inputBuffer,
                 AudioBufferStereoRef outputBuffer)
    {
        for (size_t i = 0; i < kAudioBufferSize; ++i)
        {
            if (sagPos < 0 || sagPos > kSagStart)
            {
                sagPos = kSagStart;
            }
            outputBuffer[0][i] = colorize(channels[0], bus::sampleAt(inputBuffer, 0, i));
            outputBuffer[1][i] = colorize(channels[1], bus::sampleAt(inputBuffer, 1, i));
            --sagPos;
        }
        bus::flushOutput(outputBuffer);
    }

    static void createMetadata(const Patch& /*patch*/, Patch::Metadata& metadata)
    {
        using namespace polysynth::sdk;

        auto helper = beginMetadata(metadata);
        bus::addMixerParams(helper);

        helper.addParam(
          *ColorsParamId::kColor,
          {
            .displayName = "Color",
            .defaultValue = 0.0f,
            .minValue = 0.0f,
            .maxValue = kConsoleCount - 1,
            .isEnum = true,
            .valueFormatter =
              [](const Patch& /*patch*/, Patch::paramvalue_t value)
            {
                return std::string(
                  kConsoles[std::clamp(static_cast<int>(value + 0.5f), 0, kConsoleCount - 1)].name);
            },
          },
          [](auto& voice, Patch::optional_paramvalue_t val)
          {
              voice.console = std::clamp(static_cast<int>(*val + 0.5f), 0, kConsoleCount - 1);
              voice.updateGains();
          });

        helper.addParam(
          *ColorsParamId::kInputTrim,
          {
            .displayName = "Input Trim",
            .defaultValue = 0.0f,
            .minValue = -18.0f,
            .maxValue = 18.0f,
            .valueFormatter =
              [](const Patch& /*patch*/, Patch::paramvalue_t value)
            { return fmt::format("{:+.1f} dB", value); },
          },
          [](auto& voice, Patch::optional_paramvalue_t val)
          {
              voice.inputTrimDb = *val;
              voice.updateGains();
          });

        helper.addParam(
          *ColorsParamId::kOutputTrim,
          {
            .displayName = "Output Trim",
            .defaultValue = 0.0f,
            .minValue = -18.0f,
            .maxValue = 18.0f,
            .valueFormatter =
              [](const Patch& /*patch*/, Patch::paramvalue_t value)
            { return fmt::format("{:+.1f} dB", value); },
          },
          [](auto& voice, Patch::optional_paramvalue_t val)
          {
              voice.outputTrimDb = *val;
              voice.updateGains();
          });

        bus::addDryWetParam(helper, *ColorsParamId::kDryWet);

        finishMetadata(
          metadata,
          {
            bus::makeMixerSection(),
            bus::makeFXSection("FX", { *ColorsParamId::kColor, *ColorsParamId::kInputTrim, *ColorsParamId::kOutputTrim, *ColorsParamId::kDryWet }),
          });
    }

  private:
    struct Channel
    {
        std::array<float, kRingSize> ring{};
        std::array<float, kSagSize> sag{};
        int ringPos = 0;
        float slowDynamics = 0.0f;
        float control = 0.0f;
    };

    // The trims are in the original's "dB", which is a 14 based scale
    void updateGains()
    {
        gain = std::pow(10.0f, (kConsoles[console].gainDb + inputTrimDb) / 14.0f);
        outGain = std::pow(10.0f, (kConsoles[console].outGainDb + outputTrimDb + 3.3f) / 14.0f);
    }

    float colorize(Channel& channel, float dry)
    {
        float x = dry * gain;

        float level = std::fabs(x);
        channel.slowDynamics = std::min(channel.slowDynamics * 0.999f + level, 1.5f);
        const float dynamicConv = 2.5f + channel.slowDynamics;

        const float saturated = level > 1.57079633f ? 1.0f : sdk::fastSine(level * (1.0f / 6.2831853f));
        x = x > 0.0f ? saturated : -saturated;

        const int sagLength = kConsoles[console].sagLength;
        channel.sag[sagPos + kSagStart] = channel.sag[sagPos] = std::fabs(x);
        channel.control += channel.sag[sagPos] / sagLength;
        channel.control -= channel.sag[sagPos + sagLength] / sagLength;
        channel.control = std::clamp(channel.control - 0.000001f, 0.0f, 100.0f);
        const float sag = (channel.control / sagLength) * dynamicConv;

        channel.ringPos = (channel.ringPos + 1) & (kRingSize - 1);
        channel.ring[channel.ringPos] = x;
        float y = x;
        const float* base = kBase[console];
        const float* slope = kSlope[console];
        for (int tap = 1; tap <= kTaps; ++tap)
        {
            y += channel.ring[(channel.ringPos - tap) & (kRingSize - 1)] *
                 (base[tap - 1] + slope[tap - 1] * sag);
        }

        const float bend = 1.0f - sdk::fastSine(std::fabs(y) * (1.0f / 6.2831853f) + 0.25f);
        y = y > 0.0f ? y - bend : y + bend;
        y *= outGain;
        return y * wet + dry * (1.0f - wet);
    }

    std::array<Channel, 2> channels;
    // Cycle: 44 -> 0 -> reset to 44 (45 samples per cycle). Writes to both sag[sagPos] and
    // sag[sagPos + 44], using the full 89-entry buffer. The control variable accumulates over
    // the 45-sample cycle, matching the original Airwindows behavior.
    int sagPos = kSagStart;

    int console = 0;
    float inputTrimDb = 0.0f;
    float outputTrimDb = 0.0f;
    float gain = std::pow(10.0f, kConsoles[0].gainDb / 14.0f);
    float outGain = std::pow(10.0f, (kConsoles[0].outGainDb + 3.3f) / 14.0f);
  public:
    float wet = 1.0f; // public: written by bus::addDryWetParam's stateless handler
};

} // namespace polysynth

PSYN_REGISTER_CPP_VOICE(polysynth::ColorsVoice)
