// Vcs.so - SAMP Voice Changer (Android) by SANZZLUA
// Cara kerja:
//  1. Hook import slCreateEngine di libsamp.so (GOT patch, tanpa dependensi AML API)
//  2. Tangkap buffer queue recorder OpenSL milik SAMP, proses PCM16 in-place
//     SEBELUM callback SAMP membacanya (latensi ~0, tidak patah-patah)
//  3. Mode TEST: stream AAudio low-latency sendiri (mic -> efek -> speaker)
// Dipanggil dari Lua (ffi) atau otomatis saat dimuat AML (constructor).
#include <jni.h>
#include <dlfcn.h>
#include <link.h>
#include <elf.h>
#include <sys/mman.h>
#include <unistd.h>
#include <string.h>
#include <math.h>
#include <atomic>
#include <vector>
#include <deque>
#include <mutex>
#include <map>
#include <SLES/OpenSLES.h>
#include <SLES/OpenSLES_Android.h>
#include <aaudio/AAudio.h>
#include <android/log.h>

#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, "Vcs", __VA_ARGS__)
#if defined(__LP64__)
#define RSYM ELF64_R_SYM
#else
#define RSYM ELF32_R_SYM
#endif
#define EXPORT extern "C" __attribute__((visibility("default")))

// ---------------------------------------------------------------- DSP
enum { V_NORMAL = 0, V_OMOM = 1, V_BOCIL = 2, V_BOCILCEWE = 3, V_CEWE = 4 };
static const float kRatio[5] = {1.00f, 0.72f, 1.50f, 1.75f, 1.35f};

static std::atomic<int>   gVoice{V_NORMAL};
static std::atomic<bool>  gEnabled{true};
static std::atomic<float> gGain{1.0f};

// Pitch shifter dua-tap delay-line + crossfade (latensi ~ 25ms, kualitas bagus untuk suara)
struct Shifter {
    std::vector<float> line; int mask = 0, w = 0, W = 0;
    float phase = 0.f, lp = 0.f;
    void init(int sr) {
        W = (int)(sr * 0.025f); if (W < 64) W = 64;
        int n = 1; while (n < W * 4) n <<= 1;
        line.assign(n, 0.f); mask = n - 1; w = 0; phase = 0.f;
    }
    inline float tap(float d) const {
        float r = (float)w - d; int i = (int)floorf(r); float f = r - i;
        float a = line[i & mask], b = line[(i + 1) & mask];
        return a + (b - a) * f;
    }
    void process(int16_t* s, int n, float ratio, float gain) {
        if (line.empty()) return;
        const float inc = (1.f - ratio) / (float)W;
        // sedikit low-pass untuk suara om-om, high-shelf lembut untuk suara tinggi
        const float a = ratio < 1.f ? 0.55f : 0.0f;
        for (int k = 0; k < n; k++) {
            float x = s[k] * (1.f / 32768.f);
            line[w & mask] = x; w++;
            phase += inc; if (phase >= 1.f) phase -= 1.f; if (phase < 0.f) phase += 1.f;
            float p2 = phase + 0.5f; if (p2 >= 1.f) p2 -= 1.f;
            float g1 = sinf((float)M_PI * phase), g2 = sinf((float)M_PI * p2);
            float y = tap(phase * W) * g1 + tap(p2 * W) * g2;
            if (a > 0.f) { lp += a * (y - lp); y = lp * 1.25f; }
            y *= gain;
            if (y > 0.98f) y = 0.98f; if (y < -0.98f) y = -0.98f;
            s[k] = (int16_t)(y * 32767.f);
        }
    }
};

// ---------------------------------------------------------------- Hook OpenSL (SAMP recorder)
struct QState { slAndroidSimpleBufferQueueCallback cb = nullptr; void* ctx = nullptr;
                std::deque<std::pair<void*, uint32_t>> pend; Shifter sh; int sr = 16000; };
static std::mutex gMx;
static std::map<void*, QState*> gQ;           // itf -> state
static std::map<void*, int> gObjRate;         // recorder obj -> sampleRate

static SLresult (*o_slCreateEngine)(SLObjectItf*, SLuint32, const SLEngineOption*, SLuint32,
                                    const SLInterfaceID*, const SLboolean*);
static SLresult (*o_ObjGetInterface)(SLObjectItf, const SLInterfaceID, void*);
static SLresult (*o_CreateRecorder)(SLEngineItf, SLObjectItf*, SLDataSource*, SLDataSink*, SLuint32,
                                    const SLInterfaceID*, const SLboolean*);
static SLresult (*o_Enqueue)(SLAndroidSimpleBufferQueueItf, const void*, SLuint32);
static SLresult (*o_RegCb)(SLAndroidSimpleBufferQueueItf, slAndroidSimpleBufferQueueCallback, void*);

static void patchSlot(void** slot, void* nf, void** orig) {
    if (*slot == nf) return;
    long ps = sysconf(_SC_PAGESIZE); uintptr_t pg = (uintptr_t)slot & ~(ps - 1);
    mprotect((void*)pg, ps * 2, PROT_READ | PROT_WRITE);
    if (orig && !*orig) *orig = *slot;
    *slot = nf;
}

static void trampoline(SLAndroidSimpleBufferQueueItf itf, void* ctx) {
    QState* q = (QState*)ctx;
    std::pair<void*, uint32_t> b{nullptr, 0};
    { std::lock_guard<std::mutex> l(gMx);
      if (!q->pend.empty()) { b = q->pend.front(); q->pend.pop_front(); } }
    if (b.first && gEnabled.load() && gVoice.load() != V_NORMAL)
        q->sh.process((int16_t*)b.first, b.second / 2, kRatio[gVoice.load()], gGain.load());
    if (q->cb) q->cb(itf, q->ctx);
}
static SLresult h_Enqueue(SLAndroidSimpleBufferQueueItf itf, const void* buf, SLuint32 sz) {
    { std::lock_guard<std::mutex> l(gMx);
      auto it = gQ.find((void*)itf); if (it != gQ.end()) it->second->pend.push_back({(void*)buf, sz}); }
    return o_Enqueue(itf, buf, sz);
}
static SLresult h_RegCb(SLAndroidSimpleBufferQueueItf itf, slAndroidSimpleBufferQueueCallback cb, void* ctx) {
    std::lock_guard<std::mutex> l(gMx);
    auto it = gQ.find((void*)itf);
    if (it == gQ.end()) return o_RegCb(itf, cb, ctx);   // bukan recorder (player SAMP) -> biarkan
    it->second->cb = cb; it->second->ctx = ctx;
    return o_RegCb(itf, trampoline, it->second);
}
static SLresult h_ObjGetInterface(SLObjectItf self, const SLInterfaceID iid, void* out) {
    SLresult r = o_ObjGetInterface(self, iid, out);
    if (r != SL_RESULT_SUCCESS) return r;
    if (iid == SL_IID_ENGINE) {
        SLEngineItf e = *(SLEngineItf*)out;
        patchSlot((void**)&(*e)->CreateAudioRecorder, (void*)+[](SLEngineItf e, SLObjectItf* o, SLDataSource* s,
            SLDataSink* k, SLuint32 n, const SLInterfaceID* ids, const SLboolean* req) -> SLresult {
                SLresult r = o_CreateRecorder(e, o, s, k, n, ids, req);
                if (r == SL_RESULT_SUCCESS && k && k->pFormat) {
                    SLDataFormat_PCM* f = (SLDataFormat_PCM*)k->pFormat;
                    int sr = f->formatType == SL_DATAFORMAT_PCM ? (int)(f->samplesPerSec / 1000) : 16000;
                    std::lock_guard<std::mutex> l(gMx); gObjRate[(void*)*o] = sr;
                }
                return r; }, (void**)&o_CreateRecorder);
    } else if (iid == SL_IID_ANDROIDSIMPLEBUFFERQUEUE) {
        std::lock_guard<std::mutex> l(gMx);
        auto it = gObjRate.find((void*)self);
        if (it != gObjRate.end()) {                       // hanya recorder
            SLAndroidSimpleBufferQueueItf q = *(SLAndroidSimpleBufferQueueItf*)out;
            QState* st = new QState(); st->sr = it->second; st->sh.init(st->sr);
            gQ[(void*)q] = st;
            patchSlot((void**)&(*q)->Enqueue, (void*)h_Enqueue, (void**)&o_Enqueue);
            patchSlot((void**)&(*q)->RegisterCallback, (void*)h_RegCb, (void**)&o_RegCb);
            LOGI("recorder SAMP tertangkap, rate=%d", st->sr);
        }
    }
    return r;
}
static SLresult h_slCreateEngine(SLObjectItf* e, SLuint32 a, const SLEngineOption* b, SLuint32 c,
                                 const SLInterfaceID* d, const SLboolean* f) {
    SLresult r = o_slCreateEngine(e, a, b, c, d, f);
    if (r == SL_RESULT_SUCCESS) patchSlot((void**)&(**e)->GetInterface, (void*)h_ObjGetInterface, (void**)&o_ObjGetInterface);
    return r;
}

// GOT patch: ganti import "slCreateEngine" di modul yang namanya mengandung `name`
static bool gotHook(const char* name, const char* sym, void* nf, void** orig) {
    struct Ctx { const char* name; const char* sym; void* nf; void** orig; bool ok; } c{name, sym, nf, orig, false};
    dl_iterate_phdr([](dl_phdr_info* i, size_t, void* u) -> int {
        Ctx* c = (Ctx*)u; if (!i->dlpi_name || !strstr(i->dlpi_name, c->name)) return 0;
        for (int p = 0; p < i->dlpi_phnum; p++) {
            if (i->dlpi_phdr[p].p_type != PT_DYNAMIC) continue;
            ElfW(Dyn)* d = (ElfW(Dyn)*)(i->dlpi_addr + i->dlpi_phdr[p].p_vaddr);
            ElfW(Sym)* st = nullptr; const char* str = nullptr; uintptr_t jmp = 0, rel = 0; size_t jsz = 0, rsz = 0;
            auto fix = [&](uintptr_t v) { return v < i->dlpi_addr ? v + i->dlpi_addr : v; };
            for (; d->d_tag != DT_NULL; d++) switch (d->d_tag) {
                case DT_SYMTAB: st = (ElfW(Sym)*)fix(d->d_un.d_ptr); break;
                case DT_STRTAB: str = (const char*)fix(d->d_un.d_ptr); break;
                case DT_JMPREL: jmp = fix(d->d_un.d_ptr); break;
                case DT_PLTRELSZ: jsz = d->d_un.d_val; break;
#if defined(__LP64__)
                case DT_RELA: rel = fix(d->d_un.d_ptr); break; case DT_RELASZ: rsz = d->d_un.d_val; break;
#else
                case DT_REL: rel = fix(d->d_un.d_ptr); break; case DT_RELSZ: rsz = d->d_un.d_val; break;
#endif
            }
            auto scan = [&](uintptr_t tab, size_t sz) {
#if defined(__LP64__)
                typedef ElfW(Rela) R;
#else
                typedef ElfW(Rel) R;
#endif
                for (size_t k = 0; k < sz / sizeof(R); k++) {
                    R* r = (R*)tab + k;
                    if (!strcmp(str + st[RSYM(r->r_info)].st_name, c->sym)) {
                        void** slot = (void**)(i->dlpi_addr + r->r_offset);
                        patchSlot(slot, c->nf, c->orig); c->ok = true;
                    }
                }
            };
            if (jmp) scan(jmp, jsz); if (rel) scan(rel, rsz);
        }
        return 0;
    }, &c);
    return c.ok;
}

// ---------------------------------------------------------------- Mode TEST / dengar suara sendiri (AAudio)
static AAudioStream *gIn = nullptr, *gOut = nullptr;
static const int kRing = 1 << 15;
static int16_t gRing[kRing]; static std::atomic<uint32_t> gR{0}, gW{0};
static Shifter gTestSh; static std::atomic<bool> gTest{false};

static aaudio_data_callback_result_t inCb(AAudioStream*, void*, void* data, int32_t n) {
    int16_t* s = (int16_t*)data; int v = gVoice.load();
    gTestSh.process(s, n, kRatio[v], gGain.load());
    uint32_t w = gW.load(std::memory_order_relaxed);
    for (int i = 0; i < n; i++) gRing[(w + i) & (kRing - 1)] = s[i];
    gW.store(w + n, std::memory_order_release);
    return AAUDIO_CALLBACK_RESULT_CONTINUE;
}
static aaudio_data_callback_result_t outCb(AAudioStream*, void*, void* data, int32_t n) {
    int16_t* o = (int16_t*)data; uint32_t r = gR.load(), w = gW.load(std::memory_order_acquire);
    if (w - r > 4096) r = w - 960;                         // buang backlog -> latensi tetap rendah
    for (int i = 0; i < n; i++) o[i] = (r != w) ? gRing[(r++) & (kRing - 1)] : 0;
    gR.store(r); return AAUDIO_CALLBACK_RESULT_CONTINUE;
}
static AAudioStream* openS(int dir, AAudioStream_dataCallback cb) {
    AAudioStreamBuilder* b; AAudio_createStreamBuilder(&b);
    AAudioStreamBuilder_setDirection(b, dir);
    AAudioStreamBuilder_setFormat(b, AAUDIO_FORMAT_PCM_I16);
    AAudioStreamBuilder_setChannelCount(b, 1);
    AAudioStreamBuilder_setSampleRate(b, 48000);
    AAudioStreamBuilder_setPerformanceMode(b, AAUDIO_PERFORMANCE_MODE_LOW_LATENCY);
    AAudioStreamBuilder_setDataCallback(b, cb, nullptr);
    AAudioStream* s = nullptr; aaudio_result_t r = AAudioStreamBuilder_openStream(b, &s);
    AAudioStreamBuilder_delete(b); return r == AAUDIO_OK ? s : nullptr;
}
static void testStop() {
    gTest = false;
    if (gIn) { AAudioStream_requestStop(gIn); AAudioStream_close(gIn); gIn = nullptr; }
    if (gOut) { AAudioStream_requestStop(gOut); AAudioStream_close(gOut); gOut = nullptr; }
}

// ---------------------------------------------------------------- API (dipakai Lua via ffi)
static bool gInit = false;
EXPORT int  Vcs_Init() {
    if (gInit) return 1;
    bool a = gotHook("libsamp.so", "slCreateEngine", (void*)h_slCreateEngine, (void**)&o_slCreateEngine);
    if (!o_slCreateEngine) o_slCreateEngine = (decltype(o_slCreateEngine))dlsym(RTLD_DEFAULT, "slCreateEngine");
    gInit = a; LOGI("Vcs_Init hook libsamp: %d", (int)a); return a ? 1 : 0;
}
EXPORT void Vcs_SetVoice(int v)  { if (v >= 0 && v <= 4) gVoice = v; }
EXPORT int  Vcs_GetVoice()       { return gVoice.load(); }
EXPORT void Vcs_SetEnabled(int e){ gEnabled = e != 0; }
EXPORT void Vcs_SetGain(float g) { if (g < 0.1f) g = 0.1f; if (g > 3.f) g = 3.f; gGain = g; }
EXPORT int  Vcs_TestStart() {                              // dengar suara sendiri
    if (gTest) return 1;
    gTestSh.init(48000); gR = gW = 0;
    gOut = openS(AAUDIO_DIRECTION_OUTPUT, outCb); gIn = openS(AAUDIO_DIRECTION_INPUT, inCb);
    if (!gIn || !gOut) { testStop(); return 0; }
    AAudioStream_requestStart(gOut); AAudioStream_requestStart(gIn); gTest = true; return 1;
}
EXPORT void Vcs_TestStop()       { testStop(); }
EXPORT int  Vcs_IsTesting()      { return gTest ? 1 : 0; }
EXPORT int  Vcs_IsHooked()       { return gQ.empty() ? 0 : 1; }   // 1 = recorder SAMP sudah tertangkap

// AML entry (dipanggil AML bila ada) + auto init saat .so dimuat
EXPORT void OnModLoad() { Vcs_Init(); }
__attribute__((constructor)) static void ctor() { Vcs_Init(); }
