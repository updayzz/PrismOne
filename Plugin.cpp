#include <juce_audio_utils/juce_audio_utils.h>
#include <juce_dsp/juce_dsp.h>
using namespace juce;
using APVTS = AudioProcessorValueTreeState;
using IIR = dsp::IIR::Filter<float>;
using AC = dsp::IIR::ArrayCoefficients<float>;

struct Param { const char* id; const char* name; float lo, hi, def; };
static const Param params[] = {
    {"input","Input",-12,12,0}, {"low","Low",-6,6,0}, {"mid","Mid",-6,6,0}, {"high","High",-6,6,0},
    {"amount","Amount",0,100,35}, {"push","Push",0,100,20}, {"width","Width",50,150,100}, {"ceiling","Ceiling",-6,0,-1}};

class PrismOne : public AudioProcessor {
public:
    APVTS state;
    std::atomic<float> lufs{-70.0f}, reduction{0.0f};

    PrismOne() : AudioProcessor(BusesProperties().withInput("In", AudioChannelSet::stereo())
                                               .withOutput("Out", AudioChannelSet::stereo())),
               state(*this, nullptr, "P", layout()) {}

    static APVTS::ParameterLayout layout() {
        APVTS::ParameterLayout l;
        for (auto& p : params)
            l.add(std::make_unique<AudioParameterFloat>(ParameterID{p.id, 1}, p.name,
                  NormalisableRange<float>(p.lo, p.hi, 0.1f), p.def));
        return l;
    }
    float get(const char* id) const { return state.getRawParameterValue(id)->load(); }

    void prepareToPlay(double sr, int block) override {
        fs = sr; maxBlock = block;
        dsp::ProcessSpec spec{sr, (uint32) block, 2};
        for (auto* f : {&lp1, &hp1, &lp2, &hp2, &ap}) { f->prepare(spec); f->reset(); }
        lp1.setType(dsp::LinkwitzRileyFilterType::lowpass);
        hp1.setType(dsp::LinkwitzRileyFilterType::highpass);
        lp2.setType(dsp::LinkwitzRileyFilterType::lowpass);
        hp2.setType(dsp::LinkwitzRileyFilterType::highpass);
        ap.setType(dsp::LinkwitzRileyFilterType::allpass);
        lp1.setCutoffFrequency(150); hp1.setCutoffFrequency(150);
        for (auto* f : {&lp2, &hp2, &ap}) f->setCutoffFrequency(2500);
        for (auto& c : comp) { c.prepare(spec); c.reset(); }
        updateControls();
        for (int c = 0; c < 2; ++c) {
            *k1[c].coefficients = AC::makeHighShelf(sr, 1682.0f, 0.707f, 1.585f);
            *k2[c].coefficients = AC::makeHighPass(sr, 38.1f, 0.5f);
            for (auto* f : {&eqL[c], &eqM[c], &eqH[c], &k1[c], &k2[c]}) f->reset();
        }
        os.initProcessing((size_t) block); os.reset();
        look = jmax(1, (int) (sr * 0.002));
        for (auto& d : delay) d.assign((size_t) look, 0.0f);
        mins.assign((size_t) look, 1.0f); avg.assign((size_t) look, 1.0f);
        sum = look; rel = 1.0f; pos = 0;
        relCoef = 1.0f - std::exp(-1.0f / (float) (sr * 0.08));
        std::fill(std::begin(blocks), std::end(blocks), 0.0);
        acc = 0; count = 0; bi = 0; filled = 0;
        setLatencySamples(roundToInt(os.getLatencyInSamples()) + look - 1);
    }
    void releaseResources() override {}
    bool isBusesLayoutSupported(const BusesLayout& l) const override {
        return l.getMainInputChannelSet() == AudioChannelSet::stereo()
            && l.getMainOutputChannelSet() == AudioChannelSet::stereo();
    }

    void updateControls() {
        for (int c = 0; c < 2; ++c) {
            *eqL[c].coefficients = AC::makeLowShelf(fs, 100.0f, 0.707f, Decibels::decibelsToGain(get("low")));
            *eqM[c].coefficients = AC::makePeakFilter(fs, 1000.0f, 0.6f, Decibels::decibelsToGain(get("mid")));
            *eqH[c].coefficients = AC::makeHighShelf(fs, 8000.0f, 0.707f, Decibels::decibelsToGain(get("high")));
        }
        const float a = get("amount") / 100.0f;
        const float attack[] = {30, 15, 5}, release[] = {150, 120, 80};
        for (int b = 0; b < 3; ++b) {
            comp[b].setThreshold(-10.0f - 12.0f * a);
            comp[b].setRatio(1.0f + a);
            comp[b].setAttack(attack[b]); comp[b].setRelease(release[b]);
        }
    }

    void processBlock(AudioBuffer<float>& buf, MidiBuffer&) override {
        ScopedNoDenormals noDenormals;
        updateControls();
        for (int start = 0; start < buf.getNumSamples(); start += maxBlock)
            chunk(buf, start, jmin(maxBlock, buf.getNumSamples() - start));
    }

    void chunk(AudioBuffer<float>& buf, int start, int n) {
        const float in = Decibels::decibelsToGain(get("input")), a = get("amount") / 100.0f;
        const float push = get("push") / 100.0f, width = get("width") / 100.0f;
        const float ceil = Decibels::decibelsToGain(get("ceiling"));
        const float makeup = Decibels::decibelsToGain(3.0f * a);
        float* d[2] = {buf.getWritePointer(0, start), buf.getWritePointer(1, start)};

        for (int i = 0; i < n; ++i) {
            float band[3][2];
            for (int c = 0; c < 2; ++c) {
                float x = eqH[c].processSample(eqM[c].processSample(eqL[c].processSample(d[c][i] * in)));
                const float low = ap.processSample(c, lp1.processSample(c, x));
                const float rest = hp1.processSample(c, x);
                const float raw[] = {low, lp2.processSample(c, rest), hp2.processSample(c, rest)};
                for (int b = 0; b < 3; ++b) band[b][c] = comp[b].processSample(c, raw[b]) * makeup;
            }
            for (int b = 1; b < 3; ++b) { // los graves no se ensanchan
                const float m = 0.5f * (band[b][0] + band[b][1]), s = 0.5f * (band[b][0] - band[b][1]) * width;
                band[b][0] = m + s; band[b][1] = m - s;
            }
            for (int c = 0; c < 2; ++c) d[c][i] = band[0][c] + band[1][c] + band[2][c];
        }

        dsp::AudioBlock<float> block(d, 2, (size_t) n);
        auto up = os.processSamplesUp(block);
        for (size_t c = 0; c < 2; ++c) {
            auto* s = up.getChannelPointer(c);
            for (size_t i = 0; i < up.getNumSamples(); ++i)
                s[i] += push * (std::tanh(2.0f * s[i]) / std::tanh(2.0f) - s[i]);
        }
        os.processSamplesDown(block);

        float lowest = 1.0f;
        for (int i = 0; i < n; ++i) {
            const float peak = jmax(std::abs(d[0][i]), std::abs(d[1][i]));
            mins[(size_t) pos] = peak > ceil ? ceil / peak : 1.0f;
            const float m = *std::min_element(mins.begin(), mins.end());
            rel = jmin(m, rel + (1.0f - rel) * relCoef);
            sum += rel - avg[(size_t) pos]; avg[(size_t) pos] = rel;
            const float g = (float) (sum / look);
            lowest = jmin(lowest, g);
            const int next = (pos + 1) % look;
            for (int c = 0; c < 2; ++c) {
                delay[c][(size_t) pos] = d[c][i];
                d[c][i] = jlimit(-ceil, ceil, delay[c][(size_t) next] * g);
                const float k = k2[c].processSample(k1[c].processSample(d[c][i]));
                acc += k * k;
            }
            pos = next;
            if (++count >= (int) (fs * 0.1)) { // LUFS de corto plazo: 3 s
                blocks[bi] = acc / count; bi = (bi + 1) % 30; filled = jmin(30, filled + 1);
                acc = 0; count = 0;
                double total = 0; for (auto v : blocks) total += v;
                lufs = (float) jmax(-70.0, -0.691 + 10.0 * std::log10(total / filled + 1e-12));
            }
        }
        reduction = -Decibels::gainToDecibels(lowest);
    }

    AudioProcessorEditor* createEditor() override;
    bool hasEditor() const override { return true; }
    const String getName() const override { return "PrismOne"; }
    bool acceptsMidi() const override { return false; }
    bool producesMidi() const override { return false; }
    double getTailLengthSeconds() const override { return 0; }
    int getNumPrograms() override { return 1; }
    int getCurrentProgram() override { return 0; }
    void setCurrentProgram(int) override {}
    const String getProgramName(int) override { return {}; }
    void changeProgramName(int, const String&) override {}
    void getStateInformation(MemoryBlock& m) override {
        if (auto xml = state.copyState().createXml()) copyXmlToBinary(*xml, m);
    }
    void setStateInformation(const void* data, int size) override {
        if (auto xml = getXmlFromBinary(data, size)) state.replaceState(ValueTree::fromXml(*xml));
    }
private:
    double fs = 44100, sum = 0, acc = 0, blocks[30] {};
    int maxBlock = 512, look = 96, pos = 0, count = 0, bi = 0, filled = 0;
    float rel = 1, relCoef = 0;
    IIR eqL[2], eqM[2], eqH[2], k1[2], k2[2];
    dsp::LinkwitzRileyFilter<float> lp1, hp1, lp2, hp2, ap;
    dsp::Compressor<float> comp[3];
    dsp::Oversampling<float> os{2, 2, dsp::Oversampling<float>::filterHalfBandPolyphaseIIR, true, true};
    std::vector<float> delay[2], mins, avg;
};

struct PrismLook : LookAndFeel_V4 {
    void drawRotarySlider(Graphics& g, int x, int y, int w, int h, float t, float a0, float a1, Slider& s) override {
        const float r = jmin(w, h) * 0.5f - 7.0f, cx = x + w * 0.5f, cy = y + h * 0.5f;
        const float now = a0 + t * (a1 - a0);
        const auto col = s.findColour(Slider::rotarySliderFillColourId);
        Path track, value;
        track.addCentredArc(cx, cy, r + 3, r + 3, 0, a0, a1, true);
        value.addCentredArc(cx, cy, r + 3, r + 3, 0, a0, now, true);
        g.setColour(Colours::white.withAlpha(0.1f)); g.strokePath(track, PathStrokeType(4));
        g.setColour(col.withAlpha(0.25f)); g.strokePath(value, PathStrokeType(11)); // halo
        g.setColour(col); g.strokePath(value, PathStrokeType(4));
        const float k = r * 0.8f;
        g.setGradientFill(ColourGradient(Colour(0xfff4f2ff), cx - k, cy - k, Colour(0xff4a4763), cx + k, cy + k, false));
        g.fillEllipse(cx - k, cy - k, k * 2, k * 2);
        g.setColour(Colour(0xff15102b));
        g.drawLine({Point<float>(cx, cy).getPointOnCircumference(k * 0.45f, now),
                    Point<float>(cx, cy).getPointOnCircumference(k * 0.9f, now)}, 3.0f);
    }
};

class Editor : public AudioProcessorEditor, private Timer {
public:
    Editor(PrismOne& n) : AudioProcessorEditor(n), proc(n) {
        setLookAndFeel(&look);
        for (int i = 0; i < 8; ++i) {
            auto& k = knobs[i];
            k.setSliderStyle(Slider::RotaryHorizontalVerticalDrag);
            k.setTextBoxStyle(Slider::TextBoxBelow, false, 70, 18);
            k.setColour(Slider::rotarySliderFillColourId, Colour::fromHSV(i / 9.0f, 0.65f, 1.0f, 1.0f));
            k.setColour(Slider::textBoxTextColourId, Colours::white);
            k.setColour(Slider::textBoxOutlineColourId, Colours::transparentBlack);
            addAndMakeVisible(k);
            links[i] = std::make_unique<APVTS::SliderAttachment>(n.state, params[i].id, k);
        }
        setSize(720, 400);
        startTimerHz(30);
    }
    ~Editor() override { setLookAndFeel(nullptr); }
    void resized() override {
        const Rectangle<int> r[] = {{30,90,90,100}, {130,90,90,100}, {30,230,90,100}, {130,230,90,100},
            {275,115,170,190}, {500,90,90,100}, {600,90,90,100}, {550,230,90,100}};
        for (int i = 0; i < 8; ++i) knobs[i].setBounds(r[i]);
    }
    void paint(Graphics& g) override {
        g.setGradientFill(ColourGradient(Colour(0xff2a1656), 0, 0, Colour(0xff081b33), 720, 400, false));
        g.fillAll();
        const float gr = proc.reduction.load();
        const Point<float> c(360, 200);
        for (int i = 0; i < 36; ++i) { // rayos de colores alrededor del cristal
            const float ang = i * MathConstants<float>::twoPi / 36 + phase;
            const float len = 135 + 14 * std::sin(phase * 9 + i) + jmin(gr, 6.0f) * 5;
            Path ray;
            ray.addTriangle(c, c.getPointOnCircumference(len, ang), c.getPointOnCircumference(len, ang + 0.07f));
            g.setColour(Colour::fromHSV(i / 36.0f, 0.7f, 1.0f, 0.2f));
            g.fillPath(ray);
        }
        Path gem;
        gem.addPolygon(c, 6, 118.0f, 0.0f);
        g.setColour(Colour(0xcc120c2b)); g.fillPath(gem);
        g.setColour(Colours::white.withAlpha(0.6f)); g.strokePath(gem, PathStrokeType(1.5f));
        g.setColour(Colours::white);
        g.setFont(30.0f); g.drawText("PrismOne", 30, 18, 250, 36, Justification::left);
        g.drawText(String(proc.lufs.load(), 1) + " LUFS", 440, 18, 250, 36, Justification::right);
        g.setFont(14.0f);
        for (int i = 0; i < 8; ++i)
            g.drawText(params[i].name, knobs[i].getX(), knobs[i].getY() - 18, knobs[i].getWidth(), 16, Justification::centred);
        g.drawText("Limitador: -" + String(gr, 1) + " dB", 260, 352, 200, 16, Justification::centred);
        g.setGradientFill(ColourGradient(Colours::cyan, 210, 0, Colours::magenta, 510, 0, false));
        g.fillRoundedRectangle(210, 375, 300 * jlimit(0.0f, 1.0f, gr / 9.0f), 8, 4);
    }
private:
    void timerCallback() override { phase += 0.004f; repaint(); }
    PrismLook look;
    PrismOne& proc;
    float phase = 0;
    Slider knobs[8];
    std::unique_ptr<APVTS::SliderAttachment> links[8];
};

AudioProcessorEditor* PrismOne::createEditor() { return new Editor(*this); }
AudioProcessor* JUCE_CALLTYPE createPluginFilter() { return new PrismOne(); }
