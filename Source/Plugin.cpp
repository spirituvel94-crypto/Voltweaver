#include <JuceHeader.h>
#include <BinaryData.h>
using juce::var;
constexpr int TS = 2048;
#define PARAMS X(wm1) X(p1) X(l1) X(p2) X(l2) X(r1f) X(r2f) X(cut) X(res) X(mot) X(dec) X(noi) X(bpm) X(gl) X(sm) X(dr) X(dt) X(fb) X(dw) X(vol)

struct State {
  #define X(n) float n = 0;
  PARAMS
  #undef X
  float table[4][TS]{}, seq[3][16]{}, motion[16]{};
  int from[72]{}, to[72]{}, cables = 0, type = 0; bool play = false;
  State() { cut = 900; res = 6; bpm = 160; vol = .6f; l1 = .7f; dec = .15f; dt = .19f; r1f = 3; r2f = 9;
    for (auto& t : table) for (int i = 0; i < TS; ++i) t[i] = std::sin(juce::MathConstants<float>::twoPi * i / TS);
    for (auto& g : seq[1]) g = 1; }
  void read(const var& v) {
    const var p = v["p"];
    #define X(n) if (!p[#n].isVoid()) n = (float) p[#n];
    PARAMS
    #undef X
    for (int l = 0; l < 3; ++l) for (int i = 0; i < 16; ++i) seq[l][i] = (float) v["sq"][l][i];
    for (int i = 0; i < 16; ++i) motion[i] = (float) v["mo"][i];
    for (int o = 0; o < 4; ++o) {
      float peak = 1.0e-6f;
      for (int i = 0; i < TS; ++i) {
        float y = 0;
        for (int h = 1; h < 40; ++h) y += (float) v["tb"][o][h - 1] * std::sin(juce::MathConstants<float>::twoPi * float((h * i) % TS) / TS);
        table[o][i] = y; peak = std::max(peak, std::abs(y));
      }
      for (auto& s : table[o]) s /= peak;
    }
    cables = 0;
    if (auto* a = v["cab"].getArray())
      for (const auto& c : *a) if (cables < 72) {
        from[cables] = juce::jlimit(0, 7, (int) c[0]); to[cables] = juce::jlimit(0, 8, (int) c[1]); ++cables; }
    const juce::String t = v["ft"].toString();
    type = t == "bandpass" ? 1 : t == "highpass" ? 2 : t == "notch" ? 3 : 0;
    play = (bool) v["play"];
  }
};

// Knobs exposed to the host for automation: id, name, min, max, step, default
struct Knob { const char* id; const char* name; float lo, hi, step, def; float State::* field; };
static const Knob knobs[] = {
  {"p1","Tone 1 Pitch",-24,24,1,0,&State::p1}, {"l1","Tone 1 Level",0,1,0,.7f,&State::l1},
  {"p2","Tone 2 Pitch",-24,24,1,12,&State::p2}, {"l2","Tone 2 Level",0,1,0,.25f,&State::l2},
  {"r1f","Wobble Speed",.1f,30,0,3,&State::r1f}, {"r2f","Fast Wobble Speed",.1f,30,0,9,&State::r2f},
  {"cut","Cutoff",60,12000,0,900,&State::cut}, {"res","Resonance",0,24,0,8,&State::res},
  {"mot","Filter Motion",0,1,0,.7f,&State::mot}, {"dec","Decay",.02f,.8f,0,.15f,&State::dec},
  {"noi","Noise",0,1,0,0,&State::noi}, {"bpm","BPM",135,220,1,160,&State::bpm},
  {"gl","Glitch",0,1,0,.2f,&State::gl}, {"sm","Glide",0,.1f,0,.01f,&State::sm},
  {"dr","Drive",0,1,0,.2f,&State::dr}, {"dt","Delay Time",.02f,.6f,0,.19f,&State::dt},
  {"fb","Feedback",0,.85f,0,.35f,&State::fb}, {"dw","Echo",0,1,0,.2f,&State::dw},
  {"vol","Volume",0,1,0,.6f,&State::vol} };
constexpr int NK = int(sizeof(knobs) / sizeof(knobs[0]));

struct Voltweaver : juce::AudioProcessor {
  Voltweaver() : AudioProcessor(BusesProperties().withOutput("Out", juce::AudioChannelSet::stereo(), true)) {
    for (int i = 0; i < NK; ++i) {
      const auto& k = knobs[i];
      addParameter(params[i] = new juce::AudioParameterFloat(juce::ParameterID { k.id, 1 }, k.name,
          juce::NormalisableRange<float>(k.lo, k.hi, k.step), k.def));
    }
    addParameter(sync = new juce::AudioParameterBool(juce::ParameterID { "sync", 1 }, "Host Sync", true));
  }
  juce::AudioParameterFloat* params[NK] {}; juce::AudioParameterBool* sync = nullptr;
  std::atomic<bool> reload { false }; juce::int64 lastTick = std::numeric_limits<juce::int64>::min();
  bool isBusesLayoutSupported(const BusesLayout& l) const override {
    return l.getMainOutputChannelSet() == juce::AudioChannelSet::stereo();
  }
  static void set(juce::RangedAudioParameter& p, float value) {
    const float n = p.convertTo0to1(value);
    if (std::abs(n - p.getValue()) < 1.0e-6f) return;
    p.beginChangeGesture(); p.setValueNotifyingHost(n); p.endChangeGesture();
  }
  void knobFromUi(const var& v) {
    const juce::String id = v["id"].toString();
    if (id == "sync") { set(*sync, (float) v["v"]); return; }
    for (int i = 0; i < NK; ++i) if (id == knobs[i].id) set(*params[i], (float) v["v"]);
  }
  var knobValues() const {
    auto* o = new juce::DynamicObject();
    for (int i = 0; i < NK; ++i) o->setProperty(knobs[i].id, params[i]->get());
    o->setProperty("sync", sync->get() ? 1 : 0);
    return var(o);
  }
  juce::String stateText() { const juce::SpinLock::ScopedLockType l(lock); return json; }
  std::unique_ptr<State> shared = std::make_unique<State>(), s = std::make_unique<State>();
  juce::SpinLock lock; juce::String json; juce::Random rnd;
  std::atomic<int> current { -1 }; float scope[512]{}; int wr = 0, sw = 0;
  double sr = 44100, ph[4]{}; float out[8]{}, ic1 = 0, ic2 = 0;
  float env = 0, vca = 0, f1 = 55, f2 = 110, t1 = 55, t2 = 110, cf = 900, cfT = 900, sh = 0, sq = 0;
  int step = 0, count = 0, notePos = 0, noteLen = 1, notes = 0, held = 0, trans = 0, dpos = 0;
  std::vector<float> delay;

  void apply(const var& v) {
    auto n = std::make_unique<State>(); n->read(v);
    const juce::SpinLock::ScopedLockType l(lock);
    *shared = *n; json = juce::JSON::toString(v, true);
  }
  void prepareToPlay(double rate, int) override {
    sr = rate; lastTick = std::numeric_limits<juce::int64>::min(); delay.assign(size_t(sr), 0.f); dpos = count = step = held = notes = 0; ic1 = ic2 = env = vca = 0;
  }
  void releaseResources() override {}
  static float smooth(double seconds, double rate) { return float(1 - std::exp(-1 / (seconds * rate))); }
  float read(int o, double freq) {
    const float y = s->table[o][int(ph[o] * TS) & (TS - 1)];
    ph[o] += freq / sr; ph[o] -= std::floor(ph[o]);
    return y;
  }

  void processBlock(juce::AudioBuffer<float>& buffer, juce::MidiBuffer& midi) override {
    juce::ScopedNoDenormals noDenormals;
    { const juce::SpinLock::ScopedTryLockType l(lock); if (l.isLocked()) *s = *shared; }
    for (int i = 0; i < NK; ++i) (*s).*(knobs[i].field) = params[i]->get();
    for (const auto meta : midi) {
      const auto m = meta.getMessage();
      if (m.isNoteOn()) { ++held; trans = m.getNoteNumber() - 60; }
      else if (m.isNoteOff()) held = std::max(0, held - 1);
      else if (m.isAllNotesOff() || m.isAllSoundOff()) held = 0;
    }
    double bpm = s->bpm, ppq = 0; bool hostRunning = false, locked = false;
    if (auto* head = getPlayHead())
      if (auto pos = head->getPosition()) {
        hostRunning = pos->getIsPlaying();
        if (hostRunning && pos->getBpm()) bpm = *pos->getBpm();
        if (hostRunning && sync->get() && pos->getPpqPosition()) { ppq = *pos->getPpqPosition(); locked = true; }
      }
    const bool playing = held > 0 || s->play || (hostRunning && sync->get());
    if (playing && !wasPlaying) { step = count = 0; }
    if (!playing) { current = -1; notes = 0; }
    wasPlaying = playing;
    if (!locked) lastTick = std::numeric_limits<juce::int64>::min();

    buffer.clear();
    auto* L = buffer.getWritePointer(0); auto* R = buffer.getWritePointer(1);
    const float att = smooth(.003, sr), glide = smooth(std::max(.002f, s->sm / 3), sr), cs = smooth(.012, sr);
    const float drive = 1 + s->dr * 20;
    for (int i = 0; i < buffer.getNumSamples(); ++i) {
      bool due = false;
      if (locked) { // steps follow the host timeline (four per beat)
        const auto tick = (juce::int64) std::floor((ppq + i * bpm / (60 * sr)) * 4 + 1.0e-6);
        if (tick != lastTick) { lastTick = tick; step = int((tick % 16 + 16) % 16); due = true; }
      } else if (playing && --count <= 0) due = true;
      if (due) {
        const int n = step % 16; const double d = sr * 15 / bpm;
        current = n; count = int(d);
        cfT = juce::jlimit(40.f, 16000.f, s->cut * std::pow(2.f, s->motion[n] * s->mot));
        sq = s->seq[2][n]; sh = rnd.nextFloat() * 2 - 1;
        notes = 0;
        if (s->seq[1][n] > .5f) {
          notes = rnd.nextFloat() < s->gl * .6f ? 2 + rnd.nextInt(3) : 1;
          noteLen = std::max(1, int(d / notes)); notePos = 0;
          const float semi = s->seq[0][n] + trans;
          t1 = 55 * std::pow(2.f, (semi + s->p1) / 12); t2 = 55 * std::pow(2.f, (semi + s->p2) / 12);
        }
        ++step;
      }
      bool gate = false;
      if (notes > 0) {
        gate = notePos < int(noteLen * .6f);
        if (++notePos >= noteLen) { notePos = 0; --notes; }
      }
      const float rel = smooth(std::max(.002, s->dec * (15 / bpm) * 3 / std::max(1, notes)), sr);
      env += ((gate ? 1.f : 0.f) - env) * (gate ? att : rel);
      vca = env * .8f;
      f1 += (t1 - f1) * glide; f2 += (t2 - f2) * glide; cf += (cfT - cf) * cs;

      float in[9]{};
      for (int c = 0; c < s->cables; ++c) in[s->to[c]] += out[s->from[c]];
      out[0] = read(0, f1 + in[0] * 700);
      out[1] = read(1, f2 + in[1] * 1200);
      out[2] = read(2, s->r1f + in[2] * 8);
      out[3] = read(3, s->r2f);
      out[4] = env; out[5] = sh; out[6] = sq; out[7] = rnd.nextFloat() * 2 - 1;

      const float x = out[0] * s->l1 * .5f + out[1] * s->l2 * .5f + out[7] * s->noi * .3f + in[5] * .4f;
      const float fc = juce::jlimit(20.f, float(sr * .42), cf * std::pow(2.f, in[3] * 2.5f));
      const float q = s->res + in[4] * 10;
      const float g = std::tan(juce::MathConstants<float>::pi * fc / float(sr));
      const float k = (s->type == 0 || s->type == 2) ? std::pow(10.f, -q / 20) : 1 / std::max(.3f, q);
      const float hp = (x - (k + g) * ic1 - ic2) / (1 + g * (g + k));
      const float bp = g * hp + ic1, lo = g * bp + ic2;
      ic1 = g * hp + bp; ic2 = g * bp + lo;
      const float filtered = s->type == 0 ? lo : s->type == 1 ? k * bp : s->type == 2 ? hp : lo + hp;

      const float shaped = std::tanh(juce::jlimit(-1.f, 1.f, filtered * vca) * drive) / std::tanh(drive);
      const float amp = shaped * std::max(0.f, 1 + in[8] * .8f);
      const int size = int(delay.size());
      const float dsamp = juce::jlimit(1.f, float(size - 2), float((s->dt + in[6] * .02f) * sr));
      float rp = float(dpos) - dsamp; if (rp < 0) rp += float(size);
      const int a = int(rp); const float fr = rp - a;
      const float echo = delay[size_t(a % size)] * (1 - fr) + delay[size_t((a + 1) % size)] * fr;
      delay[size_t(dpos)] = amp + echo * s->fb; dpos = (dpos + 1) % size;

      const float y = (amp + echo * s->dw) * s->vol;
      const float pan = juce::jlimit(-1.f, 1.f, in[7] * .9f);
      L[i] = std::tanh(y * std::min(1.f, 1 - pan)); R[i] = std::tanh(y * std::min(1.f, 1 + pan));
      if (++sw >= 4) { sw = 0; scope[wr] = L[i]; wr = (wr + 1) % 512; }
    }
  }

  juce::AudioProcessorEditor* createEditor() override;
  bool wasPlaying = false;
  bool hasEditor() const override { return true; }
  const juce::String getName() const override { return "Voltweaver"; }
  bool acceptsMidi() const override { return true; }
  bool producesMidi() const override { return false; }
  double getTailLengthSeconds() const override { return 4; }
  int getNumPrograms() override { return 1; }
  int getCurrentProgram() override { return 0; }
  void setCurrentProgram(int) override {}
  const juce::String getProgramName(int) override { return {}; }
  void changeProgramName(int, const juce::String&) override {}
  void getStateInformation(juce::MemoryBlock& m) override {
    var v = juce::JSON::parse(stateText());
    if (v.getDynamicObject() == nullptr) v = var(new juce::DynamicObject());
    v.getDynamicObject()->setProperty("p", mergedKnobs(v["p"]));
    const auto text = juce::JSON::toString(v, true);
    m.replaceAll(text.toRawUTF8(), text.getNumBytesAsUTF8());
  }
  var mergedKnobs(const var& old) const {
    auto* o = new juce::DynamicObject();
    if (auto* src = old.getDynamicObject()) for (const auto& n : src->getProperties()) o->setProperty(n.name, n.value);
    const var now = knobValues();
    for (const auto& n : now.getDynamicObject()->getProperties()) o->setProperty(n.name, n.value);
    return var(o);
  }
  void setStateInformation(const void* data, int size) override {
    var v = juce::JSON::parse(juce::String::fromUTF8((const char*) data, size));
    auto* o = v.getDynamicObject();
    if (o == nullptr) return;
    const var p = v["p"];
    for (int i = 0; i < NK; ++i) if (!p[knobs[i].id].isVoid()) set(*params[i], (float) p[knobs[i].id]);
    if (!p["sync"].isVoid()) set(*sync, (float) p["sync"]);
    if (!v["sq"].isVoid()) { o->setProperty("play", false); apply(v); reload = true; }
  }
};

struct Editor : juce::AudioProcessorEditor, juce::Timer {
  Voltweaver& proc; juce::WebBrowserComponent web; var sent;
  void restore() {
    const auto text = proc.stateText();
    proc.reload = false;
    web.emitEventIfBrowserIsVisible("restore", var(text));
    sent = proc.knobValues();
    // A brand new instance has no saved patch: let the interface choose the first one.
    if (text.isNotEmpty()) web.emitEventIfBrowserIsVisible("knobs", sent);
  }
  static juce::WebBrowserComponent::Options options(Voltweaver& p, Editor* e) {
    using B = juce::WebBrowserComponent;
    return B::Options()
      .withBackend(B::Options::Backend::webview2)
      .withWinWebView2Options(B::Options::WinWebView2().withUserDataFolder(
          juce::File::getSpecialLocation(juce::File::userApplicationDataDirectory).getChildFile("Voltweaver")))
      .withNativeIntegrationEnabled()
      .withEventListener("state", [&p](const var& v) { p.apply(v); })
      .withEventListener("knob", [&p, e](const var& v) {
          p.knobFromUi(v);
          // Don't echo the interface's own change back to it.
          if (auto* o = e->sent.getDynamicObject()) { const juce::Identifier id(v["id"].toString()); o->setProperty(id, p.knobValues()[id]); }
      })
      .withEventListener("ready", [e](const var&) { e->restore(); })
      .withResourceProvider([](const juce::String&) -> std::optional<B::Resource> {
          auto* d = reinterpret_cast<const std::byte*>(BinaryData::index_html);
          return B::Resource { std::vector<std::byte>(d, d + BinaryData::index_htmlSize), "text/html" };
      });
  }
  explicit Editor(Voltweaver& p) : AudioProcessorEditor(p), proc(p), web(options(p, this)) {
    addAndMakeVisible(web); setResizable(true, true); setResizeLimits(960, 540, 1920, 1080); setSize(1280, 720);
    web.goToURL(juce::WebBrowserComponent::getResourceProviderRoot()); startTimerHz(30);
  }
  void resized() override { web.setBounds(getLocalBounds()); }
  void timerCallback() override {
    if (proc.reload.load()) restore();
    else if (!sent.isVoid()) { // send host automation to the interface
      const var now = proc.knobValues(); auto* changed = new juce::DynamicObject(); var message(changed);
      for (const auto& n : now.getDynamicObject()->getProperties())
        if (sent[n.name] != n.value) changed->setProperty(n.name, n.value);
      if (changed->getProperties().size() > 0) web.emitEventIfBrowserIsVisible("knobs", message);
      sent = now;
    }
    juce::Array<var> wave;
    for (int i = 0; i < 256; ++i) wave.add(proc.scope[(proc.wr + i * 2) % 512]);
    auto* o = new juce::DynamicObject();
    o->setProperty("step", proc.current.load()); o->setProperty("wave", wave);
    web.emitEventIfBrowserIsVisible("tick", var(o));
  }
};
juce::AudioProcessorEditor* Voltweaver::createEditor() { return new Editor(*this); }
juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter() { return new Voltweaver(); }
