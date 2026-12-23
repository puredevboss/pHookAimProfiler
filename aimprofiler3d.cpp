// pHook Aim Profiler 3D - by puredevboss
// Do not reproduce, do not resell.
//
// Measures how YOUR hand aims, in a first-person 3D scene, so pHook's human
// aim can move like you. Same three tests as motor-control labs use:
//   1. Flick : targets pop up around you; turn onto them and click.
//   2. Hold  : stay on a target and hold still (tremor and drift).
//   3. Track : follow a moving target (how closely you keep up).
// Everything is measured in view angles (degrees), which is how aim works in
// game, from raw mouse input read at the mouse's own rate (up to 1000/s).
//
// NVIDIA Reflex (Off / On / On + Boost) cuts the delay between your hand and
// the screen, so the reaction times it records are closer to your real ones.
// It is driven through the driver's nvapi64.dll (NVIDIA/nvapi, MIT licence),
// loaded at runtime: on other GPUs the option just reports "not available".
//
// Output: C:\matcha\workspace\phook_aim_profile.txt (pHook's "Mine" style)
// and phook_aim_trials.txt with every flick trial.
//
// Build: see build.bat

#ifndef UNICODE
#define UNICODE
#endif
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <mmsystem.h>
#include <d3d11.h>
#include <dxgi1_5.h>
#include <d3dcompiler.h>
#include <d2d1.h>
#include <dwrite.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

template <class T> static void rel(T*& p) { if (p) { p->Release(); p = nullptr; } }
static const double PI = 3.14159265358979;
static double rad(double d) { return d * PI / 180; }
static double clampd(double v, double a, double b) { return v < a ? a : (v > b ? b : v); }

// ============================================================================
// NVIDIA Reflex through NVAPI (definitions from NVIDIA/nvapi nvapi.h)
// ============================================================================
namespace reflex {
typedef unsigned int NvU32; typedef unsigned char NvU8; typedef unsigned long long NvU64;
struct SleepParams { NvU32 version; NvU8 lowLatency; NvU8 boost; NvU32 minIntervalUs; NvU8 useMarkers; NvU8 minQueue; NvU8 rsvd[30]; };
enum Marker { SIM_START = 0, SIM_END = 1, SUBMIT_START = 2, SUBMIT_END = 3, PRESENT_START = 4, PRESENT_END = 5, INPUT_SAMPLE = 6 };
struct MarkerParams { NvU32 version; NvU64 frameID; Marker type; NvU64 rsvd0; NvU8 rsvd[56]; };
typedef void* (__cdecl* QueryFn)(unsigned int);
typedef int (__cdecl* InitFn)();
typedef int (__cdecl* SetSleepFn)(IUnknown*, SleepParams*);
typedef int (__cdecl* SleepFn)(IUnknown*);
typedef int (__cdecl* MarkFn)(IUnknown*, MarkerParams*);
static SetSleepFn setSleep; static SleepFn sleep; static MarkFn mark;
static bool loaded = false, active = false;
static int mode = 0; // 0 off, 1 on, 2 on + boost
static NvU64 frame = 0;

static bool load() {
    HMODULE dll = LoadLibraryW(L"nvapi64.dll");
    if (!dll) return false;
    auto q = (QueryFn)GetProcAddress(dll, "nvapi_QueryInterface");
    if (!q) return false;
    auto init = (InitFn)q(0x0150e828);          // NvAPI_Initialize
    setSleep = (SetSleepFn)q(0xac1ca9e0);       // NvAPI_D3D_SetSleepMode
    sleep = (SleepFn)q(0x852cd1d2);             // NvAPI_D3D_Sleep
    mark = (MarkFn)q(0xd9984c05);               // NvAPI_D3D_SetLatencyMarker
    loaded = init && setSleep && sleep && mark && init() == 0;
    return loaded;
}
static void apply(IUnknown* dev) {
    active = false;
    if (!loaded) return;
    SleepParams p = {};
    p.version = sizeof(SleepParams) | (1 << 16);
    p.lowLatency = mode >= 1; p.boost = mode == 2; p.useMarkers = 1;
    active = setSleep(dev, &p) == 0 && mode >= 1;
}
static void marker(IUnknown* dev, Marker m) {
    if (!active) return;
    MarkerParams p = {};
    p.version = sizeof(MarkerParams) | (1 << 16);
    p.frameID = frame; p.type = m;
    mark(dev, &p);
}
}

// ============================================================================
// small maths (row vectors, D3D style: v * M)
// ============================================================================
struct V3 { float x, y, z; };
static V3 v3(float x, float y, float z) { return { x, y, z }; }
static V3 operator+(V3 a, V3 b) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
static V3 operator-(V3 a, V3 b) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
static V3 operator*(V3 a, float s) { return { a.x * s, a.y * s, a.z * s }; }
static float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static V3 cross(V3 a, V3 b) { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }
static V3 norm(V3 a) { float l = sqrtf(dot(a, a)); return l > 0 ? a * (1 / l) : a; }
struct M4 { float m[4][4]; };
static M4 mul(const M4& a, const M4& b) {
    M4 r = {};
    for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) for (int k = 0; k < 4; k++) r.m[i][j] += a.m[i][k] * b.m[k][j];
    return r;
}
static M4 srt(V3 s, V3 t) { M4 r = {}; r.m[0][0] = s.x; r.m[1][1] = s.y; r.m[2][2] = s.z; r.m[3][0] = t.x; r.m[3][1] = t.y; r.m[3][2] = t.z; r.m[3][3] = 1; return r; }
static M4 lookTo(V3 eye, V3 dir) {
    V3 z = norm(dir), x = norm(cross(v3(0, 1, 0), z)), y = cross(z, x);
    M4 r = {};
    r.m[0][0] = x.x; r.m[0][1] = y.x; r.m[0][2] = z.x;
    r.m[1][0] = x.y; r.m[1][1] = y.y; r.m[1][2] = z.y;
    r.m[2][0] = x.z; r.m[2][1] = y.z; r.m[2][2] = z.z;
    r.m[3][0] = -dot(x, eye); r.m[3][1] = -dot(y, eye); r.m[3][2] = -dot(z, eye); r.m[3][3] = 1;
    return r;
}
static M4 persp(float fovY, float aspect, float zn, float zf) {
    float ys = 1 / tanf(fovY / 2), xs = ys / aspect;
    M4 r = {};
    r.m[0][0] = xs; r.m[1][1] = ys; r.m[2][2] = zf / (zf - zn); r.m[2][3] = 1; r.m[3][2] = -zn * zf / (zf - zn);
    return r;
}
// view direction for yaw / pitch in degrees (+yaw right, +pitch up)
static V3 dirOf(double yaw, double pitch) {
    return v3((float)(cos(rad(pitch)) * sin(rad(yaw))), (float)sin(rad(pitch)), (float)(cos(rad(pitch)) * cos(rad(yaw))));
}

// ============================================================================
// renderer
// ============================================================================
static HWND g_wnd; static int W, H;
static ID3D11Device* dev; static ID3D11DeviceContext* ctx; static IDXGISwapChain1* swap;
static ID3D11RenderTargetView* rtv; static ID3D11DepthStencilView* dsv;
static ID3D11Texture2D* bbTex, * msaaTex; // 3D draws into a 4x MSAA target, resolved into the back buffer
static UINT msaa = 4;
static ID3D11VertexShader* vs; static ID3D11PixelShader* ps; static ID3D11InputLayout* layout;
static ID3D11Buffer* cbuf; static ID3D11BlendState* blendAlpha; static ID3D11DepthStencilState* depthOn, * depthRead;
static ID3D11RasterizerState* rsBack, * rsNone;
static bool tearing = false;
struct Mesh { ID3D11Buffer* vb = nullptr, * ib = nullptr; UINT count = 0; };
static Mesh sphere, quad;
struct CB { M4 wvp, world; float color[4], eye[4], params[4]; };

static ID2D1Factory* d2f; static ID2D1RenderTarget* d2; static IDWriteFactory* dwf;
static IDWriteTextFormat* fTitle, * fBody, * fSmall, * fMono, * fBig;
static ID2D1SolidColorBrush* brush;

static const char* SHADER = R"(
cbuffer C : register(b0) { row_major float4x4 wvp; row_major float4x4 world; float4 color; float4 eye; float4 params; };
struct VI { float3 p : POSITION; float3 n : NORMAL; };
struct VO { float4 pos : SV_POSITION; float3 wp : TEXCOORD0; float3 n : TEXCOORD1; };
VO vs(VI i) {
    VO o;
    o.pos = mul(float4(i.p, 1), wvp);
    o.wp = mul(float4(i.p, 1), world).xyz;
    o.n = mul(float4(i.n, 0), world).xyz;
    return o;
}
float4 ps(VO i) : SV_TARGET {
    float3 v = normalize(eye.xyz - i.wp);
    if (params.x > 1.5 && params.x < 2.5) { // sky dome: dark gradient with a faint horizon band
        float3 d = -v;
        float h = saturate(d.y * 0.5 + 0.5);
        float3 c = lerp(float3(0.030, 0.032, 0.045), float3(0.008, 0.009, 0.016), h);
        c += exp(-abs(d.y) * 14) * 0.07 * float3(0.22, 0.69, 0.85);
        return float4(c, 1);
    }
    if (params.x > 0.5 && params.x < 1.5) { // floor: anti-aliased grid that fades with distance
        float2 uv = i.wp.xz / 2;
        float2 g = abs(frac(uv - 0.5) - 0.5) / fwidth(uv);
        float ln = 1 - min(min(g.x, g.y), 1);
        float fade = exp(-length(i.wp - eye.xyz) * 0.025);
        float3 c = float3(0.022, 0.024, 0.032) + ln * float3(0.12, 0.40, 0.52) * fade;
        return float4(c, 1);
    }
    float3 n = normalize(i.n);
    if (params.x > 2.5) { // glow halo: a larger shell, bright in the middle, fading to nothing at its edge
        float f = saturate(dot(n, v));
        return float4(color.rgb, pow(f, 2.5) * color.a);
    }
    float3 L = normalize(float3(0.35, 0.85, -0.4));
    float diff = saturate(dot(n, L)) * 0.65 + 0.35;
    float rim = pow(1 - saturate(dot(n, v)), 3);
    float3 c = color.rgb * diff + color.rgb * rim * 1.3 + color.rgb * params.y;
    return float4(c, color.a);
}
)";

static Mesh makeMesh(const std::vector<float>& v, const std::vector<UINT>& idx) {
    Mesh m; m.count = (UINT)idx.size();
    D3D11_BUFFER_DESC bd = { (UINT)(v.size() * 4), D3D11_USAGE_IMMUTABLE, D3D11_BIND_VERTEX_BUFFER };
    D3D11_SUBRESOURCE_DATA sd = { v.data() };
    dev->CreateBuffer(&bd, &sd, &m.vb);
    D3D11_BUFFER_DESC ib = { (UINT)(idx.size() * 4), D3D11_USAGE_IMMUTABLE, D3D11_BIND_INDEX_BUFFER };
    D3D11_SUBRESOURCE_DATA si = { idx.data() };
    dev->CreateBuffer(&ib, &si, &m.ib);
    return m;
}
static Mesh makeSphere(int seg) {
    std::vector<float> v; std::vector<UINT> idx;
    for (int i = 0; i <= seg; i++) for (int j = 0; j <= seg * 2; j++) {
        double th = PI * i / seg, ph = 2 * PI * j / (seg * 2);
        float x = (float)(sin(th) * cos(ph)), y = (float)cos(th), z = (float)(sin(th) * sin(ph));
        v.insert(v.end(), { x, y, z, x, y, z });
    }
    int row = seg * 2 + 1;
    for (int i = 0; i < seg; i++) for (int j = 0; j < seg * 2; j++) {
        UINT a = i * row + j, b = a + row;
        idx.insert(idx.end(), { a, b, a + 1, a + 1, b, b + 1 });
    }
    return makeMesh(v, idx);
}

static bool initD3D() {
    UINT flags = D3D11_CREATE_DEVICE_BGRA_SUPPORT;
    D3D_FEATURE_LEVEL fl = D3D_FEATURE_LEVEL_11_0;
    if (FAILED(D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, flags, &fl, 1, D3D11_SDK_VERSION, &dev, nullptr, &ctx))) return false;
    IDXGIDevice* dd; dev->QueryInterface(__uuidof(IDXGIDevice), (void**)&dd);
    IDXGIAdapter* ad; dd->GetAdapter(&ad);
    IDXGIFactory2* fac; ad->GetParent(__uuidof(IDXGIFactory2), (void**)&fac);
    IDXGIFactory5* f5 = nullptr;
    if (SUCCEEDED(fac->QueryInterface(__uuidof(IDXGIFactory5), (void**)&f5))) {
        BOOL t = FALSE;
        if (SUCCEEDED(f5->CheckFeatureSupport(DXGI_FEATURE_PRESENT_ALLOW_TEARING, &t, sizeof(t)))) tearing = t;
        rel(f5);
    }
    DXGI_SWAP_CHAIN_DESC1 sd = {};
    sd.Width = W; sd.Height = H; sd.Format = DXGI_FORMAT_B8G8R8A8_UNORM; sd.SampleDesc.Count = 1;
    sd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT; sd.BufferCount = 2;
    sd.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;
    sd.Flags = tearing ? DXGI_SWAP_CHAIN_FLAG_ALLOW_TEARING : 0;
    if (FAILED(fac->CreateSwapChainForHwnd(dev, g_wnd, &sd, nullptr, nullptr, &swap))) return false;
    fac->MakeWindowAssociation(g_wnd, DXGI_MWA_NO_ALT_ENTER);
    rel(fac); rel(ad); rel(dd);

    swap->GetBuffer(0, __uuidof(ID3D11Texture2D), (void**)&bbTex);
    UINT q = 0;
    if (FAILED(dev->CheckMultisampleQualityLevels(DXGI_FORMAT_B8G8R8A8_UNORM, msaa, &q)) || q == 0) msaa = 1;
    D3D11_TEXTURE2D_DESC td = {}; td.Width = W; td.Height = H; td.MipLevels = 1; td.ArraySize = 1;
    td.Format = DXGI_FORMAT_B8G8R8A8_UNORM; td.SampleDesc.Count = msaa; td.BindFlags = D3D11_BIND_RENDER_TARGET;
    if (msaa > 1) { dev->CreateTexture2D(&td, nullptr, &msaaTex); dev->CreateRenderTargetView(msaaTex, nullptr, &rtv); }
    else dev->CreateRenderTargetView(bbTex, nullptr, &rtv);
    td.Format = DXGI_FORMAT_D24_UNORM_S8_UINT; td.BindFlags = D3D11_BIND_DEPTH_STENCIL;
    ID3D11Texture2D* dt; dev->CreateTexture2D(&td, nullptr, &dt); dev->CreateDepthStencilView(dt, nullptr, &dsv); rel(dt);

    ID3DBlob* vb, * pb, * err = nullptr;
    if (FAILED(D3DCompile(SHADER, strlen(SHADER), nullptr, nullptr, nullptr, "vs", "vs_5_0", 0, 0, &vb, &err))) return false;
    if (FAILED(D3DCompile(SHADER, strlen(SHADER), nullptr, nullptr, nullptr, "ps", "ps_5_0", 0, 0, &pb, &err))) return false;
    dev->CreateVertexShader(vb->GetBufferPointer(), vb->GetBufferSize(), nullptr, &vs);
    dev->CreatePixelShader(pb->GetBufferPointer(), pb->GetBufferSize(), nullptr, &ps);
    D3D11_INPUT_ELEMENT_DESC ie[] = {
        { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "NORMAL", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 } };
    dev->CreateInputLayout(ie, 2, vb->GetBufferPointer(), vb->GetBufferSize(), &layout);
    rel(vb); rel(pb);
    D3D11_BUFFER_DESC cb = { sizeof(CB), D3D11_USAGE_DEFAULT, D3D11_BIND_CONSTANT_BUFFER };
    dev->CreateBuffer(&cb, nullptr, &cbuf);
    D3D11_BLEND_DESC bd = {}; auto& rt = bd.RenderTarget[0];
    rt.BlendEnable = TRUE; rt.SrcBlend = D3D11_BLEND_SRC_ALPHA; rt.DestBlend = D3D11_BLEND_INV_SRC_ALPHA; rt.BlendOp = D3D11_BLEND_OP_ADD;
    rt.SrcBlendAlpha = D3D11_BLEND_ONE; rt.DestBlendAlpha = D3D11_BLEND_ZERO; rt.BlendOpAlpha = D3D11_BLEND_OP_ADD; rt.RenderTargetWriteMask = 15;
    dev->CreateBlendState(&bd, &blendAlpha);
    D3D11_DEPTH_STENCIL_DESC ds = {}; ds.DepthEnable = TRUE; ds.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL; ds.DepthFunc = D3D11_COMPARISON_LESS;
    dev->CreateDepthStencilState(&ds, &depthOn);
    ds.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO; dev->CreateDepthStencilState(&ds, &depthRead);
    D3D11_RASTERIZER_DESC rs = {}; rs.FillMode = D3D11_FILL_SOLID; rs.CullMode = D3D11_CULL_BACK; rs.DepthClipEnable = TRUE;
    rs.FrontCounterClockwise = TRUE; // sphere winding faces outward this way
    dev->CreateRasterizerState(&rs, &rsBack);
    rs.CullMode = D3D11_CULL_NONE; dev->CreateRasterizerState(&rs, &rsNone);

    sphere = makeSphere(24);
    quad = makeMesh({ -1, 0, -1, 0, 1, 0, 1, 0, -1, 0, 1, 0, 1, 0, 1, 0, 1, 0, -1, 0, 1, 0, 1, 0 }, { 0, 2, 1, 0, 3, 2 });

    // Direct2D / DirectWrite on the swap chain, for the HUD and menus
    D2D1CreateFactory(D2D1_FACTORY_TYPE_SINGLE_THREADED, &d2f);
    IDXGISurface* surf; swap->GetBuffer(0, __uuidof(IDXGISurface), (void**)&surf);
    D2D1_RENDER_TARGET_PROPERTIES rp = D2D1::RenderTargetProperties(D2D1_RENDER_TARGET_TYPE_DEFAULT,
        D2D1::PixelFormat(DXGI_FORMAT_B8G8R8A8_UNORM, D2D1_ALPHA_MODE_PREMULTIPLIED));
    d2f->CreateDxgiSurfaceRenderTarget(surf, &rp, &d2); rel(surf);
    d2->SetTextAntialiasMode(D2D1_TEXT_ANTIALIAS_MODE_GRAYSCALE);
    d2->CreateSolidColorBrush(D2D1::ColorF(1, 1, 1), &brush);
    DWriteCreateFactory(DWRITE_FACTORY_TYPE_SHARED, __uuidof(IDWriteFactory), (IUnknown**)&dwf);
    auto font = [](const wchar_t* face, float size, DWRITE_FONT_WEIGHT w, IDWriteTextFormat** out) {
        dwf->CreateTextFormat(face, nullptr, w, DWRITE_FONT_STYLE_NORMAL, DWRITE_FONT_STRETCH_NORMAL, size, L"en-us", out);
    };
    font(L"Segoe UI", 44, DWRITE_FONT_WEIGHT_BOLD, &fTitle);
    font(L"Segoe UI", 19, DWRITE_FONT_WEIGHT_NORMAL, &fBody);
    font(L"Segoe UI", 15, DWRITE_FONT_WEIGHT_NORMAL, &fSmall);
    font(L"Consolas", 17, DWRITE_FONT_WEIGHT_NORMAL, &fMono);
    font(L"Segoe UI", 64, DWRITE_FONT_WEIGHT_BOLD, &fBig);
    return true;
}

// ============================================================================
// state
// ============================================================================
// ---------------------------------------------------------------------------
// sound: a tiny waveOut mixer playing short synthesized clips (no files)
// ---------------------------------------------------------------------------
namespace snd {
static const int RATE = 48000, BUF = 480, NBUF = 6;   // 10 ms buffers, ~60 ms queued (enough headroom at high fps)
struct Clip { std::vector<float> d; };
struct Voice { const Clip* c; size_t pos; float vol; };
static Clip hit, ping, spawn, beep, go, done, tick, click, miss, lock;
static std::vector<Voice> voices;
static CRITICAL_SECTION cs; static HWAVEOUT wo; static HANDLE ev;
static bool on = true, ok = false;
static int volPct = 25; // master volume, set on the menu
static short bufs[NBUF][BUF]; static WAVEHDR hdr[NBUF];
static Clip tone(double f0, double f1, double dur, double vol, double noise, double attack = 0.002) {
    Clip c; int n = (int)(dur * RATE); c.d.resize(n);
    double ph = 0; unsigned r = 12345;
    for (int i = 0; i < n; i++) {
        double t = (double)i / RATE, k = t / dur, f = f0 + (f1 - f0) * k;
        ph += 2 * PI * f / RATE;
        double env = std::min(1.0, t / attack) * (1 - k) * (1 - k);
        r = r * 1664525u + 1013904223u; double nz = (r >> 8) / 8388608.0 - 1;
        c.d[i] = (float)(vol * env * ((1 - noise) * sin(ph) + noise * nz));
    }
    return c;
}
static Clip muffle(Clip c, double fc) { // two one-pole low-passes: the "through a pillow" part
    double a = 1 - exp(-2 * PI * fc / RATE), y1 = 0, y2 = 0;
    for (auto& v : c.d) { y1 += a * (v - y1); y2 += a * (y1 - y2); v = (float)y2; }
    for (size_t i = 0; i < 96 && i < c.d.size(); i++) c.d[c.d.size() - 1 - i] *= (float)(i / 96.0); // fade the tail
    return c;
}
static Clip layer(Clip a, const Clip& b, double delay) {
    size_t off = (size_t)(delay * RATE);
    if (a.d.size() < off + b.d.size()) a.d.resize(off + b.d.size(), 0);
    for (size_t i = 0; i < b.d.size(); i++) a.d[off + i] += b.d[i];
    return a;
}
static void fill(short* out) {
    float acc[BUF] = {};
    EnterCriticalSection(&cs);
    for (auto& v : voices) {
        size_t n = std::min((size_t)BUF, v.c->d.size() - v.pos);
        for (size_t i = 0; i < n; i++) acc[i] += v.c->d[v.pos + i] * v.vol;
        v.pos += n;
    }
    voices.erase(std::remove_if(voices.begin(), voices.end(), [](const Voice& v) { return v.pos >= v.c->d.size(); }), voices.end());
    LeaveCriticalSection(&cs);
    float g = volPct / 100.0f;
    for (int i = 0; i < BUF; i++) {
        float x = acc[i] * g;
        x = x / (1 + fabsf(x)) * 1.6f;          // soft limit, never hard-clips
        out[i] = (short)(std::max(-1.0f, std::min(1.0f, x)) * 30000);
    }
}
static DWORD WINAPI loop(LPVOID) {
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
    for (;;) {
        WaitForSingleObject(ev, INFINITE);
        for (int b = 0; b < NBUF; b++)
            if (hdr[b].dwFlags & WHDR_DONE) { hdr[b].dwFlags &= ~WHDR_DONE; fill(bufs[b]); waveOutWrite(wo, &hdr[b], sizeof(WAVEHDR)); }
    }
}
static void init() {
    // soft, pillow-muffled sounds: low pitches, rounded attacks, everything low-passed
    hit   = muffle(layer(tone(170, 85, 0.13, 0.55, 0, 0.004), tone(400, 300, 0.05, 0.20, 0.6, 0.003), 0), 700);
    ping  = muffle(tone(392, 392, 0.20, 0.06, 0, 0.012), 900);
    spawn = muffle(tone(300, 340, 0.06, 0.10, 0.1, 0.006), 800);
    beep  = muffle(tone(330, 330, 0.12, 0.24, 0, 0.010), 900);
    go    = muffle(tone(440, 440, 0.18, 0.26, 0, 0.010), 1000);
    done  = muffle(layer(tone(330, 330, 0.18, 0.20, 0, 0.010), tone(440, 440, 0.26, 0.20, 0, 0.010), 0.12), 1000);
    tick  = muffle(tone(600, 600, 0.020, 0.06, 0, 0.004), 900);
    click = muffle(tone(380, 280, 0.035, 0.18, 0.15, 0.004), 800);
    miss  = muffle(tone(120, 85, 0.17, 0.30, 0.1, 0.008), 500);
    lock  = muffle(tone(520, 520, 0.030, 0.07, 0, 0.005), 900);
    InitializeCriticalSection(&cs);
    WAVEFORMATEX wf = { WAVE_FORMAT_PCM, 1, RATE, RATE * 2, 2, 16, 0 };
    ev = CreateEventW(nullptr, FALSE, FALSE, nullptr);
    if (waveOutOpen(&wo, WAVE_MAPPER, &wf, (DWORD_PTR)ev, 0, CALLBACK_EVENT) != MMSYSERR_NOERROR) return;
    for (int b = 0; b < NBUF; b++) {
        hdr[b] = {}; hdr[b].lpData = (LPSTR)bufs[b]; hdr[b].dwBufferLength = BUF * 2;
        memset(bufs[b], 0, sizeof(bufs[b]));
        waveOutPrepareHeader(wo, &hdr[b], sizeof(WAVEHDR));
        waveOutWrite(wo, &hdr[b], sizeof(WAVEHDR));
    }
    ok = true;
    CloseHandle(CreateThread(nullptr, 0, loop, nullptr, 0, nullptr));
}
static void play(const Clip& c, float vol = 1) {
    if (!ok || !on) return;
    EnterCriticalSection(&cs);
    if (voices.size() < 24) voices.push_back({ &c, 0, vol });
    LeaveCriticalSection(&cs);
}
}

static const int FLICKS = 40, HOLDS = 3, TRACKS = 3;
static const double HOLD_SECS = 4.0, TRACK_SECS = 6.0, DIST = 20.0;

struct Sample { double t, x, y, cx, cy; }; // time, yaw deg, pitch deg, raw counts
struct Flick { double appear, ty, tp, r, click = -1, ky = 0, kp = 0; };
struct Run {
    double t0, t1, ty, tp, r; int seed;
    bool ads = false; double dist = 50, adsTime = 0, recTime = 0;
    std::vector<float> px, py; // strafe path, studs, one sample per ms from t0
};
// A Bad Business player strafing. Numbers recorded from 33 live players (Dec 2026):
//   speed peaks 15 (walk/strafe), 21, 40 (sprint) studs/s; jump take-off ~35 studs/s with ~0.56 s airtime
//   (gravity ~125); direction changes median 0.46 s apart (quartiles 0.23 / 0.87).
static double bbAccelT = 0.12, bbJumpV = 35, bbGrav = 125;
static void genStrafe(Run& r, double secs) {
    std::mt19937 g((unsigned)r.seed);
    auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(g); };
    std::normal_distribution<double> gap(log(0.46), 0.95);
    double x = 0, v = 0, y = 0, vy = 0, want = 0, next = 0, spd = 15; int dir = U(0, 1) < 0.5 ? 1 : -1; bool air = false;
    int n = (int)(secs * 1000) + 50;
    r.px.clear(); r.py.clear(); r.px.reserve(n); r.py.reserve(n);
    for (int i = 0; i < n; i++) {
        double t = i * 0.001;
        if (t >= next) {
            double p = U(0, 1);
            if (dir == 0) dir = U(0, 1) < 0.5 ? 1 : -1;
            else if (p < 0.64) dir = -dir;
            else if (p < 0.80) dir = 0;
            if (fabs(x) > 14) dir = x > 0 ? -1 : 1;
            double q = U(0, 1); // hipfire fights see more sprinting; ADS targets mostly walk-strafe
            spd = r.ads ? (q < 0.60 ? 15 : q < 0.85 ? 21 : 40) : (q < 0.45 ? 15 : q < 0.65 ? 21 : 40);
            want = dir * spd; next = t + clampd(exp(gap(g)), 0.15, 2.0);
            if (!air && U(0, 1) < 0.12) { vy = bbJumpV; air = true; }
        }
        double step = std::max(15.0, spd) / bbAccelT * 0.001; v += clampd(want - v, -step, step); x += v * 0.001;
        if (air) { vy -= bbGrav * 0.001; y += vy * 0.001; if (y <= 0) { y = 0; vy = 0; air = false; } }
        r.px.push_back((float)x); r.py.push_back((float)y);
    }
}
static void strafeAng(const Run& r, double tsec, double& ty, double& tp) {
    if (r.px.empty()) { ty = r.ty; tp = r.tp; return; }
    int i = std::max(0, std::min((int)r.px.size() - 1, (int)(tsec * 1000)));
    ty = r.ty + atan2(r.px[i], r.dist) * 180 / PI;
    tp = r.tp + atan2(r.py[i], r.dist) * 180 / PI;
}
struct Particle { V3 p, v; double born, life; float size; };
enum Phase { INTRO, COUNTDOWN, FLICK_WAIT, FLICK_GO, HOLD_SEEK, HOLD_REC, TRACK_LEAD, TRACK_REC, RESULTS };

static double g_freq; static LARGE_INTEGER g_start;
static double yaw = 0, pitch = 0, cntX = 0, cntY = 0;
static double sens = 0.05, fov = 70; // degrees per mouse count, vertical field of view
// Game presets. Bad Business (its CameraScript, mouse InputChanged):
//   radians per count = atan(tan(fov/2) / 2.718) / (32*pi) * 1.14 * (slider/100), with the Roblox
//   camera sensitivity applied on top. Checked in game: slider 100, FOV 115, Roblox 0.2 -> 0.0681 deg/count.
static int gameMode = 1;                 // 0 custom, 1 Bad Business
// ADS: BB zooms the camera to (your FOV x the sight's zoom) and uses the live FOV with the Aim
// Sensitivity slider (Scope Sensitivity on scopes). Checked: zoom 0.6 sight gives FOV 69 at 115, 54 at 90.
static double bbSens = 100, bbAim = 100, bbFov = 90, rbxSens = 1.0, adsZoom = 0.6, curFov = 70;
static bool ads = false;
static bool trackAds = false; // current tracking section: hipfire, then ADS
static int selRow = 1;
static double bbDegAt(double fovDeg, double slider) {
    double v = atan(tan(fovDeg * PI / 360) / 2.718) / (32 * PI) * 1.14 * (slider / 100) * rbxSens;
    return v * 180 / PI;
}
static double bbDegPerCount() { return bbDegAt(bbFov, bbSens); }
static void applyGame() { if (gameMode == 1) { sens = bbDegPerCount(); fov = bbFov; } curFov = fov; }
static std::wstring settingsPath() {
    wchar_t b[MAX_PATH]; GetModuleFileNameW(nullptr, b, MAX_PATH);
    std::wstring p = b; size_t k = p.find_last_of(L"\\/"); if (k != std::wstring::npos) p.resize(k + 1);
    return p + L"phook_aim_settings.txt";
}
static void loadSettings() {
    FILE* f = _wfopen(settingsPath().c_str(), L"r"); if (!f) return;
    char k[64]; double v;
    while (fscanf(f, " %63[^=]=%lf", k, &v) == 2) {
        std::string key = k;
        if (key == "game") gameMode = (int)v; else if (key == "bbSens") bbSens = v;
        else if (key == "bbAim") bbAim = v; else if (key == "adsZoom") adsZoom = v; else if (key == "volume") { snd::volPct = (int)v; snd::on = v > 0; } else if (key == "bbFov") bbFov = v;
        else if (key == "robloxSens") rbxSens = v; else if (key == "sens") sens = v; else if (key == "fov") fov = v;
    }
    fclose(f);
}
static void saveSettings() {
    FILE* f = _wfopen(settingsPath().c_str(), L"w"); if (!f) return;
    fprintf(f, "volume=%d\n", snd::volPct);
    fprintf(f, "game=%d\nbbSens=%.0f\nbbAim=%.0f\nbbFov=%.0f\nadsZoom=%.2f\nrobloxSens=%.2f\nsens=%.5f\nfov=%.0f\n", gameMode, bbSens, bbAim, bbFov, adsZoom, rbxSens, sens, fov);
    fclose(f);
}
static std::vector<Sample> samples;
static std::vector<Flick> flicks;
static std::vector<Run> holds, tracks;
static std::vector<Particle> parts;
static Phase phase = INTRO;
static double phaseAt = 0, nextAt = 0, insideAt = -1, hitFlash = -10, holdBaseYaw = 0;
static std::mt19937 rng(GetTickCount());
static std::wstring resultText, savedPath;
static double fps = 0;
static std::wstring outDir = L"C:\\matcha\\workspace\\"; // falls back to the current folder

static double now() { LARGE_INTEGER c; QueryPerformanceCounter(&c); return (c.QuadPart - g_start.QuadPart) / g_freq; }
static double urand(double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); }
static bool g_selfTest = false; // never touch the real cursor from the self-test
static bool menuPhase(Phase p) { return p == INTRO || p == RESULTS; }
static void setPhase(Phase p) {
    bool was = menuPhase(phase);
    phase = p; phaseAt = now();
    if (!g_selfTest && (was != menuPhase(p) || p == INTRO)) { // cursor only on the menus; hidden and held in place during the tests
        if (menuPhase(p)) { ClipCursor(nullptr); SetCursor(LoadCursor(nullptr, IDC_ARROW)); }
        else {
            int w = GetSystemMetrics(SM_CXSCREEN), h = GetSystemMetrics(SM_CYSCREEN);
            SetCursorPos(w / 2, h / 2); RECT c = { w / 2, h / 2, w / 2 + 1, h / 2 + 1 }; ClipCursor(&c); SetCursor(nullptr);
        }
    }
}
static double angTo(double ty, double tp) { // true angle between the view and a direction, degrees
    double d = dot(dirOf(yaw, pitch), dirOf(ty, tp));
    return acos(clampd(d, -1, 1)) * 180 / PI;
}
static void burst(double ty, double tp, double r) {
    V3 c = dirOf(ty, tp) * (float)DIST;
    double t = now();
    for (int i = 0; i < 22; i++) {
        V3 d = norm(v3((float)urand(-1, 1), (float)urand(-1, 1), (float)urand(-1, 1)));
        parts.push_back({ c, d * (float)urand(4, 11), t, urand(0.35, 0.6), (float)(DIST * tan(rad(r)) * urand(0.12, 0.25)) });
    }
}
static void newFlick() {
    Flick f;
    f.r = urand(0.7, 2.6);
    double a = urand(0, 2 * PI), d = gameMode == 1 ? urand(5, 26) : urand(8, 40); // ADS view is narrower
    f.ty = yaw + cos(a) * d;
    f.tp = clampd(pitch + sin(a) * d, -18, 22); // floor horizon for a 20-unit target is about -31
    f.appear = now();
    flicks.push_back(f);
    setPhase(FLICK_GO);
    snd::play(snd::spawn);
}

// ============================================================================
// analysis (angles in degrees take the place of screen pixels)
// ============================================================================
struct Grid { std::vector<double> x, y, cx, cy; };
static Grid grid(double t0, double t1) {
    Grid g;
    int n = std::max(2, (int)((t1 - t0) * 1000));
    size_t i = std::lower_bound(samples.begin(), samples.end(), t0, [](const Sample& s, double t) { return s.t < t; }) - samples.begin();
    Sample last = i > 0 ? samples[i - 1] : (samples.empty() ? Sample{ 0, yaw, pitch, 0, 0 } : samples[0]);
    for (int k = 0; k < n; k++) {
        double t = t0 + k / 1000.0;
        while (i < samples.size() && samples[i].t <= t) last = samples[i++];
        g.x.push_back(last.x); g.y.push_back(last.y); g.cx.push_back(last.cx); g.cy.push_back(last.cy);
    }
    return g;
}
static std::vector<double> movingAvg(const std::vector<double>& v, int win) {
    std::vector<double> o(v.size());
    int h = win / 2;
    double s = 0; int a = 0, b = -1;
    for (size_t i = 0; i < v.size(); i++) {
        int na = std::max(0, (int)i - h), nb = std::min((int)v.size() - 1, (int)i + h);
        while (b < nb) s += v[++b];
        while (a < na) s -= v[a++];
        o[i] = s / (b - a + 1);
    }
    return o;
}
static double pct(std::vector<double> v, double p) {
    if (v.empty()) return 0;
    std::sort(v.begin(), v.end());
    return v[std::min(v.size() - 1, (size_t)(p * (v.size() - 1) + 0.5))];
}
static double mean(const std::vector<double>& v) { double s = 0; for (double x : v) s += x; return v.empty() ? 0 : s / v.size(); }

struct TrackStats {
    int runs = 0; double pursuit = 0.9, lagMs = 0, onPct = 0, revMs = 0;
    std::wstring line() const {
        if (!runs) return L"not measured";
        wchar_t b[200]; swprintf(b, 200, L"on target %.0f%%   follow %.0f%%   lag %.0f ms   turn react %.0f ms", onPct, pursuit * 100, lagMs, revMs);
        return b;
    }
};
// strafe tracking: how much of the target's speed you match, how far behind you run, how fast you react to a direction change
static TrackStats trackStats(bool adsSec) {
    TrackStats st; double vv = 0, vt = 0; long on = 0, tot = 0;
    const int MAXL = 400; std::vector<double> corr(MAXL + 1, 0);
    std::vector<double> revs;
    for (auto& tr : tracks) {
        if (tr.ads != adsSec || tr.t0 <= 0 || tr.px.empty()) continue;
        if (adsSec && tr.recTime > 0 && tr.adsTime / tr.recTime < 0.7) continue; // not aiming most of the run
        Grid g = grid(tr.t0, tr.t1);
        int N = (int)g.x.size(); if (N < 1000) continue;
        std::vector<double> TY(N), TP(N);
        for (int i = 0; i < N; i++) strafeAng(tr, i / 1000.0, TY[i], TP[i]);
        auto sx = movingAvg(g.x, 31), sy = movingAvg(g.y, 31);
        std::vector<double> tv(N, 0), cv(N, 0);
        for (int i = 10; i + 10 < N; i++) { tv[i] = (TY[i + 10] - TY[i - 10]) / 0.02; cv[i] = (sx[i + 10] - sx[i - 10]) / 0.02; }
        for (int i = 300; i < N; i++) {
            double ex = (g.x[i] - TY[i]) * cos(TP[i] * PI / 180), ey = g.y[i] - TP[i];
            if (hypot(ex, ey) < tr.r) on++;
            tot++;
        }
        // lag: best match of your yaw speed to the target's, normalised per shift
        for (int L = 0; L <= MAXL; L++) {
            double sxy = 0, sxx = 0, syy = 0;
            for (int i = 300; i + L + 10 < N; i += 2) { sxy += tv[i] * cv[i + L]; sxx += tv[i] * tv[i]; syy += cv[i + L] * cv[i + L]; }
            corr[L] += (sxx > 0 && syy > 0) ? sxy / sqrt(sxx * syy) : 0;
        }
        // follow: your speed against the target's, lined up by this run's lag (skip the first 0.3 s lock-on)
        int runLag = 0; { double bestC = -2; for (int L = 0; L <= MAXL; L++) {
            double sxy = 0, sxx = 0, syy = 0;
            for (int i = 300; i + L + 10 < N; i += 4) { sxy += tv[i] * cv[i + L]; sxx += tv[i] * tv[i]; syy += cv[i + L] * cv[i + L]; }
            double c = (sxx > 0 && syy > 0) ? sxy / sqrt(sxx * syy) : 0; if (c > bestC) { bestC = c; runLag = L; } } }
        for (int i = 300; i + runLag + 10 < N; i += 5) {
            int j = i + runLag;
            double tpv = (TP[i + 10] - TP[i - 10]) / 0.02, cpv = (sy[j + 10] - sy[j - 10]) / 0.02;
            vv += cv[j] * tv[i] + cpv * tpv; vt += tv[i] * tv[i] + tpv * tpv;
        }
        // direction changes: time from the target reversing to your crosshair reversing
        for (int i = 340; i + 700 < N; i++) {
            if (!((tv[i - 1] < 0 && tv[i] >= 0) || (tv[i - 1] > 0 && tv[i] <= 0))) continue;
            double before = tv[i - 40], after = tv[i + 80];
            if (before * after >= 0 || std::min(fabs(before), fabs(after)) < 3) continue; // a real reversal, over 3 deg/s each way
            double sg = after > 0 ? 1 : -1;
            for (int j = i; j < i + 700; j++)
                if (cv[j] * sg > 0 && cv[std::min(N - 1, j + 15)] * sg > 0) { revs.push_back(j - i); break; }
            i += 120;
        }
        st.runs++;
    }
    if (!st.runs) return st;
    st.pursuit = vt > 0 ? clampd(vv / vt, 0.4, 1.2) : 0.9;
    st.onPct = tot ? 100.0 * on / tot : 0;
    int best = 0; for (int L = 0; L <= MAXL; L++) if (corr[L] > corr[best]) best = L;
    st.lagMs = best;
    st.revMs = pct(revs, 0.5);
    return st;
}

static void analyse() {
    std::vector<double> react, mt, id, along, curv, pauses, spot;
    int over = 0, used = 0;
    std::wstring path = outDir;
    if (!path.empty() && GetFileAttributesW(path.c_str()) == INVALID_FILE_ATTRIBUTES) path = L"";
    FILE* tf = _wfopen((path + L"phook_aim_trials.txt").c_str(), L"w");
    if (tf) fprintf(tf, "trial,dist_deg,radius_deg,reaction_ms,primary_ms,id_bits,along_err,side_err,curve,pause_ms,hit_offset\n");

    for (size_t n = 0; n < flicks.size(); n++) {
        Flick& f = flicks[n];
        if (f.click < 0) continue;
        Grid g = grid(f.appear, f.click);
        int N = (int)g.x.size();
        if (N < 60) continue;
        std::vector<double> sx = movingAvg(g.x, 9), sy = movingAvg(g.y, 9), sp(N, 0);
        for (int i = 1; i < N - 1; i++) sp[i] = hypot(sx[i + 1] - sx[i - 1], sy[i + 1] - sy[i - 1]) / 2;
        int ipk = (int)(std::max_element(sp.begin(), sp.end()) - sp.begin());
        double peak = sp[ipk];
        if (peak <= 0.002) continue;
        int on = 0; while (on < ipk && sp[on] < 0.08 * peak) on++;
        int end = ipk;
        for (int i = ipk + 1; i < N - 1; i++) {
            end = i;
            if (sp[i] < 0.05 * peak) break;
            if (sp[i] < 0.3 * peak && sp[i] <= sp[i - 1] && sp[i] < sp[i + 1]) break;
        }
        double Sx = sx[on], Sy = sy[on], D = hypot(f.ty - Sx, f.tp - Sy);
        double rt = on;
        if (D < 3 * f.r || rt < 100 || rt > 900) continue;
        double ux = (f.ty - Sx) / D, uy = (f.tp - Sy) / D;
        double Ex = sx[end] - Sx, Ey = sy[end] - Sy;
        double al = (D - (Ex * ux + Ey * uy)) / D; // > 0: first move stopped short
        double sd = (Ex * -uy + Ey * ux) / D;
        double len = hypot(Ex, Ey), cv = 0;
        if (len > 0.05) for (int i = on; i <= end; i++) {
            double d = ((sx[i] - Sx) * -Ey + (sy[i] - Sy) * Ex) / len;
            if (fabs(d) > fabs(cv)) cv = d;
        }
        cv /= std::max(len, 0.05);
        double pause = -1;
        for (int i = end + 1; i < N - 1; i++) if (sp[i] > 0.1 * peak) { pause = i - end; break; }
        double bits = log2(D / (2 * f.r) + 1), off = hypot(f.ky - f.ty, f.kp - f.tp) / f.r;
        react.push_back(rt); mt.push_back((end - on) / 1000.0); id.push_back(bits);
        along.push_back(fabs(al)); curv.push_back(fabs(cv)); spot.push_back(std::min(off, 1.0));
        if (al < 0) over++;
        if (pause > 0 && pause < 400) pauses.push_back(pause);
        used++;
        if (tf) fprintf(tf, "%d,%.2f,%.2f,%.0f,%.0f,%.2f,%.3f,%.3f,%.3f,%.0f,%.2f\n", (int)n + 1, D, f.r, rt, (end - on) * 1.0, bits, al, sd, cv, pause, off);
    }
    if (tf) fclose(tf);

    double fa = 0, fb = 0; // Fitts' law: MT = a + b * ID
    if (mt.size() >= 3) {
        double mx = mean(id), my = mean(mt), sxy = 0, sxx = 0;
        for (size_t i = 0; i < mt.size(); i++) { sxy += (id[i] - mx) * (mt[i] - my); sxx += (id[i] - mx) * (id[i] - mx); }
        fb = sxx > 0 ? sxy / sxx : 0; fa = my - fb * mx;
    }
    // pHook's move time is (0.07 + 0.075 * ID) / speed: best-fit speed
    double num = 0, den = 0;
    for (size_t i = 0; i < mt.size(); i++) { double m0 = 0.07 + 0.075 * id[i]; num += m0 * mt[i]; den += mt[i] * mt[i]; }
    double speed = den > 0 ? clampd(num / den, 0.4, 2.5) : 1.0;

    std::vector<double> trem, drift;
    for (auto& h : holds) {
        Grid g = grid(h.t0, h.t1);
        auto ax = movingAvg(g.cx, 41), ay = movingAvg(g.cy, 41);
        double s = 0; for (size_t i = 0; i < ax.size(); i++) s += (g.cx[i] - ax[i]) * (g.cx[i] - ax[i]) + (g.cy[i] - ay[i]) * (g.cy[i] - ay[i]);
        trem.push_back(sqrt(s / (2 * ax.size())));
        auto lx = movingAvg(g.x, 151), ly = movingAvg(g.y, 151);
        double mx = mean(lx), my = mean(ly), d = 0;
        for (size_t i = 0; i < lx.size(); i++) d += (lx[i] - mx) * (lx[i] - mx) + (ly[i] - my) * (ly[i] - my);
        drift.push_back(sqrt(d / lx.size()) / h.r);
    }
    if (holds.empty())   // no hold test any more: hand tremor from the fast jitter while tracking
        for (auto& tr : tracks) {
            if (tr.t0 <= 0) continue;
            Grid g = grid(tr.t0 + 0.3, tr.t1);
            auto ax = movingAvg(g.cx, 41), ay = movingAvg(g.cy, 41);
            double s2 = 0; for (size_t i = 0; i < ax.size(); i++) s2 += (g.cx[i] - ax[i]) * (g.cx[i] - ax[i]) + (g.cy[i] - ay[i]) * (g.cy[i] - ay[i]);
            if (!ax.empty()) trem.push_back(sqrt(s2 / (2 * ax.size())));
        }
    TrackStats hipT = trackStats(false), adsT = trackStats(true);
    const TrackStats& mainT = adsT.runs ? adsT : hipT;

    double rmin = pct(react, 0.15), rmax = pct(react, 0.85);
    double miss = clampd(mean(along) / 0.0779, 0, 2.5);
    double overP = used ? (double)over / used : 0.3;
    double curve = clampd(mean(curv) / 0.05, 0, 2.5);
    double spotV = clampd(1.5 * mean(spot), 0, 1);
    double tremC = mean(trem) / 0.515;
    double driftV = clampd(mean(drift) / (0.745 * 0.5), 0, 1.5);

    savedPath = path + L"phook_aim_profile.txt";
    FILE* pf = _wfopen(savedPath.c_str(), L"w");
    if (pf) {
        fprintf(pf, "# pHook aim profile, measured by pHook Aim Profiler 3D\n");
        if (gameMode == 1) fprintf(pf, "# game bad business: sensitivity %.0f, aim %.0f, fov %.0f, ads zoom %.2f, roblox %.2f (hip %.5f deg/count)\n", bbSens, bbAim, bbFov, adsZoom, rbxSens, sens);
        fprintf(pf, "# flicks used %d of %d, reflex %s\n", used, (int)flicks.size(), reflex::active ? (reflex::mode == 2 ? "on+boost" : "on") : "off");
        fprintf(pf, "# fitts a=%.3f s, b=%.3f s/bit; correction pause median %.0f ms\n", fa, fb, pct(pauses, 0.5));
        fprintf(pf, "humanReactMin=%.0f\nhumanReactMax=%.0f\nhumanSpeed=%.2f\nhumanMiss=%.2f\nhumanOver=%.2f\n", rmin, rmax, speed, miss, overP);
        fprintf(pf, "humanCurve=%.2f\nhumanSpot=%.2f\nhumanPursuit=%.2f\nhumanTremorCounts=%.2f\n", curve, spotV, clampd(mainT.pursuit, 0.6, 1.0), tremC);
        if (!holds.empty()) fprintf(pf, "humanDrift=%.2f\n", driftV);
        fprintf(pf, "# strafe tracking (ads values drive human aim while aiming; hip values are your unaimed baseline)\n");
        fprintf(pf, "humanTrackLag=%.0f\nhumanReverseReact=%.0f\nhumanOnTarget=%.0f\n", mainT.lagMs, mainT.revMs, mainT.onPct);
        fprintf(pf, "humanPursuitHip=%.2f\nhumanTrackLagHip=%.0f\nhumanReverseReactHip=%.0f\nhumanOnTargetHip=%.0f\n", hipT.pursuit, hipT.lagMs, hipT.revMs, hipT.onPct);
        if (adsT.runs) fprintf(pf, "humanPursuitAds=%.2f\nhumanTrackLagAds=%.0f\nhumanReverseReactAds=%.0f\nhumanOnTargetAds=%.0f\n", adsT.pursuit, adsT.lagMs, adsT.revMs, adsT.onPct);
        fclose(pf);
    }
    wchar_t buf[2048];
    swprintf(buf, 2048,
        L"Flicks used          %d of %d\n"
        L"Reaction             %.0f - %.0f ms   (median %.0f)\n"
        L"Move time            %.0f ms + %.0f ms per bit   ->  speed %.2f\n"
        L"First move error     %.1f%% of the distance   ->  %.2f\n"
        L"Overshoot            %.0f%% of flicks\n"
        L"Path curve           %.1f%% of the distance   ->  %.2f\n"
        L"Correction pause     %.0f ms\n"
        L"Hitbox spread        %.2f\n"
        L"Hand tremor          %.2f mouse counts\n"

        L"ADS tracking         %ls\n"
        L"Hipfire tracking     %ls\n\n"
        L"Saved to %ls",
        used, (int)flicks.size(), rmin, rmax, pct(react, 0.5), fa * 1000, fb * 1000, speed,
        mean(along) * 100, miss, overP * 100, mean(curv) * 100, curve, pct(pauses, 0.5), spotV, tremC,
        adsT.line().c_str(), hipT.line().c_str(), savedPath.c_str());
    resultText = buf;
}

// ============================================================================
// flow
// ============================================================================
static void reset() {
    samples.clear(); flicks.clear(); holds.clear(); tracks.clear(); parts.clear(); trackAds = false;
    yaw = pitch = 0; resultText.clear();
    setPhase(INTRO);
}
static void newTrack();
static void afterFlick(double t) {
    if ((int)flicks.size() >= FLICKS) { snd::play(snd::done); trackAds = gameMode == 1; newTrack(); }
    else { setPhase(FLICK_WAIT); nextAt = t + urand(0.6, 1.4); }
}
static int sectionCount(bool a) { int n = 0; for (auto& r : tracks) if (r.ads == a) n++; return n; }
static void newTrack() {
    static const double hipD[] = { 30, 45, 60 }, adsD[] = { 60, 85, 110 };
    Run r = {}; r.seed = (int)urand(1, 1e6); r.ads = trackAds;
    int k = sectionCount(trackAds) % 3;
    r.dist = (trackAds ? adsD[k] : hipD[k]) * urand(0.9, 1.1);
    r.ty = yaw; r.tp = 0; r.r = atan(1.3 / r.dist) * 180 / PI; r.t0 = -1; r.t1 = -1;
    genStrafe(r, TRACK_SECS);
    tracks.push_back(r);
    setPhase(TRACK_LEAD);
}
static void update() {
    double t = now();
    static double lastU = t; double dtU = t - lastU; lastU = t;
    switch (phase) {
    case COUNTDOWN: {
        static int lastBeep = -1; int c = (int)(t - phaseAt);
        if (t - phaseAt < 0.05) lastBeep = -1;
        if (c != lastBeep && c < 2) { lastBeep = c; snd::play(snd::beep); }
        if (t - phaseAt > 2.0) { setPhase(FLICK_WAIT); nextAt = t + 0.5; snd::play(snd::go); }
        break; }
    case FLICK_WAIT:
        if (gameMode == 1 && !ads) nextAt = std::max(nextAt, t + 0.35); // ADS flicks: targets only come while you aim
        if (t >= nextAt) newFlick();
        break;
    case FLICK_GO: if (t - flicks.back().appear > 4.0) { snd::play(snd::miss); afterFlick(t); } break;
    case HOLD_SEEK: {
        bool in = angTo(holdBaseYaw, 0) < 1.2;
        if (!in) insideAt = -1; else if (insideAt < 0) insideAt = t;
        if (in && t - insideAt > 0.3) { holds.push_back({ t, t + HOLD_SECS, holdBaseYaw, 0, 1.2, 0 }); setPhase(HOLD_REC); snd::play(snd::lock, 2); }
        break; }
    case HOLD_REC:
        if (t >= holds.back().t1) {
            insideAt = -1;
            if ((int)holds.size() >= HOLDS) { snd::play(snd::done); trackAds = false; newTrack(); }
            else setPhase(HOLD_SEEK);
        }
        break;
    case TRACK_LEAD:
        if (trackAds && !ads) phaseAt = t; // the ADS lead-in only counts while you aim
        if (t - phaseAt > 1.6) { Run& r = tracks.back(); r.t0 = t; r.t1 = t + TRACK_SECS; setPhase(TRACK_REC); snd::play(snd::go); }
        break;
    case TRACK_REC: {
        Run& r = tracks.back();
        r.recTime += dtU; if (ads) r.adsTime += dtU;
        if (t >= r.t1) {
            if (sectionCount(trackAds) < TRACKS) newTrack();
            else if (trackAds) { snd::play(snd::done); trackAds = false; newTrack(); }
            else { snd::play(snd::done); setPhase(RESULTS); analyse(); }
        }
        break; }
    default: break;
    }
}
static void onClick(double t) {
    if (phase != FLICK_GO) return;
    if (gameMode == 1 && !ads) return; // ADS flicks only count while aiming
    Flick& f = flicks.back();
    if (angTo(f.ty, f.tp) > f.r) return;
    f.click = t; f.ky = yaw; f.kp = pitch;
    burst(f.ty, f.tp, f.r);
    hitFlash = t;
    snd::play(snd::hit); snd::play(snd::ping);
    afterFlick(t);
}

// ============================================================================
// drawing
// ============================================================================

static M4 viewProj;
static V3 eye = { 0, 0, 0 };
static void draw(const Mesh& m, const M4& world, const float col[4], float mode, float glow) {
    CB c;
    c.wvp = mul(world, viewProj); c.world = world;
    memcpy(c.color, col, 16);
    c.eye[0] = eye.x; c.eye[1] = eye.y; c.eye[2] = eye.z; c.eye[3] = 1;
    c.params[0] = mode; c.params[1] = glow; c.params[2] = (float)now(); c.params[3] = 0;
    ctx->UpdateSubresource(cbuf, 0, nullptr, &c, 0, 0);
    UINT stride = 24, off = 0;
    ctx->IASetVertexBuffers(0, 1, &m.vb, &stride, &off);
    ctx->IASetIndexBuffer(m.ib, DXGI_FORMAT_R32_UINT, 0);
    ctx->DrawIndexed(m.count, 0, 0);
}
struct Halo { V3 p; float s; float c[4]; };
static std::vector<Halo> halos; // drawn after the solid pass, with blending
static void target(double ty, double tp, double r, float scale, const float col[4], float glow) {
    V3 p = dirOf(ty, tp) * (float)DIST;
    float s = (float)(DIST * tan(rad(r))) * scale;
    draw(sphere, srt(v3(s, s, s), p), col, 0, glow);
    halos.push_back({ p, s * 2.2f, { col[0], col[1], col[2], 0.22f + glow * 0.25f } });
}
// screen position of a world point; false when behind the camera
static bool project(V3 p, float& sx, float& sy) {
    const float(*m)[4] = viewProj.m;
    float x = p.x * m[0][0] + p.y * m[1][0] + p.z * m[2][0] + m[3][0];
    float y = p.x * m[0][1] + p.y * m[1][1] + p.z * m[2][1] + m[3][1];
    float w = p.x * m[0][3] + p.y * m[1][3] + p.z * m[2][3] + m[3][3];
    if (w <= 0.01f) return false;
    sx = (x / w * 0.5f + 0.5f) * W; sy = (0.5f - y / w * 0.5f) * H;
    return true;
}
static double easeOutBack(double x) { x = clampd(x, 0, 1); double c = 1.7; return 1 + (c + 1) * pow(x - 1, 3) + c * pow(x - 1, 2); }

static void col(float r, float g, float b, float a = 1) { brush->SetColor(D2D1::ColorF(r, g, b, a)); }
static void text(const std::wstring& s, IDWriteTextFormat* f, float x, float y, float w, float h, DWRITE_TEXT_ALIGNMENT al = DWRITE_TEXT_ALIGNMENT_LEADING) {
    f->SetTextAlignment(al);
    d2->DrawText(s.c_str(), (UINT32)s.size(), f, D2D1::RectF(x, y, x + w, y + h), brush);
}
static void panel(float x, float y, float w, float h) {
    col(0.05f, 0.05f, 0.07f, 0.86f);
    d2->FillRoundedRectangle(D2D1::RoundedRect(D2D1::RectF(x, y, x + w, y + h), 10, 10), brush);
    col(0.22f, 0.69f, 0.85f, 0.9f);
    d2->FillRectangle(D2D1::RectF(x + 18, y, x + w - 18, y + 2), brush);
}
static std::wstring reflexLabel() {
    if (!reflex::loaded) return L"not available (needs an NVIDIA GPU)";
    const wchar_t* m[] = { L"Off", L"On", L"On + Boost" };
    std::wstring s = m[reflex::mode];
    if (reflex::mode && !reflex::active) s += L"  (driver refused)";
    return s;
}

// clickable areas of the menus, rebuilt every frame
struct Hit { float x0, y0, x1, y1; int kind, row, dir; }; // kind 1 row, 2 arrow, 3 start, 4 quit, 5 redo
static std::vector<Hit> hits;
static POINT mouseNow() { POINT p; GetCursorPos(&p); return p; }
static bool over(float x0, float y0, float x1, float y1) { POINT p = mouseNow(); return p.x >= x0 && p.x < x1 && p.y >= y0 && p.y < y1; }
static void button(const wchar_t* label, float x, float y, float w, float h, int kind, bool primary) {
    bool hv = over(x, y, x + w, y + h);
    if (primary) col(0.22f, 0.69f, 0.85f, hv ? 1.0f : 0.85f); else col(1, 1, 1, hv ? 0.14f : 0.07f);
    d2->FillRoundedRectangle(D2D1::RoundedRect(D2D1::RectF(x, y, x + w, y + h), 8, 8), brush);
    if (primary) col(0.02f, 0.03f, 0.05f); else col(0.85f, 0.86f, 0.9f);
    text(label, fBody, x, y + (h - 26) / 2, w, 26, DWRITE_TEXT_ALIGNMENT_CENTER);
    hits.push_back({ x, y, x + w, y + h, kind, 0, 0 });
}
static void adjustRow(int row, int d, bool sh) {
    int rows = gameMode == 1 ? 8 : 5;
    snd::play(snd::click);
    if (row == 0) { gameMode = 1 - gameMode; selRow = 0; }
    else if (row == rows - 2) { snd::volPct = (int)clampd(snd::volPct + d * (sh ? 25 : 5), 0, 100); snd::on = snd::volPct > 0; }
    else if (row == rows - 1) { reflex::mode = (reflex::mode + 3 + d) % 3; reflex::apply(dev); }
    else if (gameMode == 1) {
        if (row == 1) bbSens = clampd(bbSens + d * (sh ? 10 : 1), 1, 500);
        if (row == 2) bbAim = clampd(bbAim + d * (sh ? 10 : 1), 1, 500);
        if (row == 3) bbFov = clampd(bbFov + d * (sh ? 5 : 1), 30, 120);
        if (row == 4) adsZoom = clampd(adsZoom + d * (sh ? 0.05 : 0.01), 0.1, 1.0);
        if (row == 5) rbxSens = clampd(rbxSens + d * (sh ? 0.1 : 0.01), 0.01, 10);
    } else {
        if (row == 1) sens = clampd(d > 0 ? sens * (sh ? 1.25 : 1.05) : sens / (sh ? 1.25 : 1.05), 0.002, 1.0);
        if (row == 2) fov = clampd(fov + d * (sh ? 10 : 5), 50, 120);
    }
    applyGame(); saveSettings();
}
static void reset();

static void render() {
    hits.clear();
    double t = now();
    float bg[4] = { 0.01f, 0.012f, 0.02f, 1 };
    ctx->ClearRenderTargetView(rtv, bg);
    ctx->ClearDepthStencilView(dsv, D3D11_CLEAR_DEPTH, 1, 0);
    D3D11_VIEWPORT vp = { 0, 0, (float)W, (float)H, 0, 1 };
    ctx->RSSetViewports(1, &vp);
    ctx->OMSetRenderTargets(1, &rtv, dsv);
    ctx->IASetInputLayout(layout);
    ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    ctx->VSSetShader(vs, nullptr, 0); ctx->PSSetShader(ps, nullptr, 0);
    ctx->VSSetConstantBuffers(0, 1, &cbuf); ctx->PSSetConstantBuffers(0, 1, &cbuf);

    // idle camera drift in the menus, your mouse during the tests
    bool live = phase != INTRO && phase != RESULTS;
    {   // ADS zoom eases in and out like the game
        static double lastT = t; double dt = std::min(0.05, t - lastT); lastT = t;
        double want = (gameMode == 1 && ads && live) ? bbFov * adsZoom : fov;
        curFov += (want - curFov) * std::min(1.0, dt * 16);
    }
    double vy = live ? yaw : t * 4, vpch = live ? pitch : 3 + sin(t * 0.3) * 2;
    viewProj = mul(lookTo(eye, dirOf(vy, vpch)), persp((float)rad(curFov), (float)W / H, 0.1f, 500));

    ctx->OMSetDepthStencilState(depthOn, 0);
    ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
    float white[4] = { 1, 1, 1, 1 };
    ctx->RSSetState(rsNone);
    draw(sphere, srt(v3(400, 400, 400), eye), white, 2, 0);                  // sky
    draw(quad, srt(v3(600, 1, 600), v3(0, -12, 0)), white, 1, 0);            // floor, low enough that no target can sit under it
    ctx->RSSetState(rsBack);

    float acc[4] = { 0.22f, 0.69f, 0.85f, 1 }, green[4] = { 0.24f, 0.86f, 0.43f, 1 };
    if (phase == FLICK_GO) {
        Flick& f = flicks.back();
        float pop = (float)easeOutBack((t - f.appear) / 0.14);
        float glow = (float)(0.25 + 0.15 * sin(t * 9));
        target(f.ty, f.tp, f.r, pop, acc, glow);
    } else if (phase == HOLD_SEEK || phase == HOLD_REC) {
        bool on = angTo(holdBaseYaw, 0) < 1.2;
        target(holdBaseYaw, 0, 1.2, 1, phase == HOLD_REC ? green : acc, on ? 0.45f : 0.15f);
    } else if ((phase == TRACK_LEAD || phase == TRACK_REC) && !tracks.empty()) {
        const Run& tr = tracks.back();
        double ty, tp; strafeAng(tr, phase == TRACK_REC ? t - tr.t0 : 0, ty, tp);
        bool on = angTo(ty, tp) < tr.r;
        static bool wasOn = false; static double lockAt = 0;
        if (phase == TRACK_REC && on && !wasOn && t - lockAt > 0.25) { snd::play(snd::lock); lockAt = t; }
        wasOn = on;
        target(ty, tp, tr.r, 1, phase == TRACK_REC && on ? green : acc, on ? 0.5f : 0.15f);
    }
    // glow halos and hit particles, blended over the scene
    ctx->OMSetBlendState(blendAlpha, nullptr, 0xffffffff);
    ctx->OMSetDepthStencilState(depthRead, 0);
    ctx->RSSetState(rsBack);
    for (auto& h : halos) draw(sphere, srt(v3(h.s, h.s, h.s), h.p), h.c, 3, 0);
    halos.clear();
    // hit particles: fly out, slow down, shrink and fade
    for (size_t i = 0; i < parts.size();) {
        Particle& p = parts[i];
        double age = (t - p.born) / p.life;
        if (age >= 1) { parts[i] = parts.back(); parts.pop_back(); continue; }
        double s = 1 - exp(-(t - p.born) * 5);
        V3 pos = p.p + p.v * (float)(s * 0.2 * p.life * 5);
        float a = (float)(1 - age), sz = p.size * (float)(1 - age * 0.6);
        float c[4] = { acc[0] + 0.5f * a, acc[1] + 0.25f * a, acc[2] + 0.1f * a, a };
        draw(sphere, srt(v3(sz, sz, sz), pos), c, 0, 1.2f);
        i++;
    }

    if (msaa > 1) ctx->ResolveSubresource(bbTex, 0, msaaTex, 0, DXGI_FORMAT_B8G8R8A8_UNORM);

    // ---- HUD ---------------------------------------------------------------
    d2->BeginDraw();
    // vignette: darkens the corners so the eye stays in the middle
    {
        static ID2D1RadialGradientBrush* vig = nullptr;
        if (!vig) {
            D2D1_GRADIENT_STOP st[3] = { { 0.0f, D2D1::ColorF(0, 0, 0, 0) }, { 0.65f, D2D1::ColorF(0, 0, 0, 0.05f) }, { 1.0f, D2D1::ColorF(0, 0, 0, 0.55f) } };
            ID2D1GradientStopCollection* sc; d2->CreateGradientStopCollection(st, 3, &sc);
            d2->CreateRadialGradientBrush(D2D1::RadialGradientBrushProperties(D2D1::Point2F(W / 2.0f, H / 2.0f), D2D1::Point2F(0, 0), W * 0.62f, H * 0.75f), sc, &vig);
            rel(sc);
        }
        d2->FillRectangle(D2D1::RectF(0, 0, (float)W, (float)H), vig);
    }
    float cx = W / 2.0f, cy = H / 2.0f;
    wchar_t buf[256];
    if (live) {
        // crosshair with a dark outline
        auto line = [&](float x0, float y0, float x1, float y1) {
            col(0, 0, 0, 0.7f); d2->DrawLine(D2D1::Point2F(x0, y0), D2D1::Point2F(x1, y1), brush, 4);
            col(1, 1, 1, 1); d2->DrawLine(D2D1::Point2F(x0, y0), D2D1::Point2F(x1, y1), brush, 2);
        };
        line(cx - 11, cy, cx - 4, cy); line(cx + 4, cy, cx + 11, cy); line(cx, cy - 11, cx, cy - 4); line(cx, cy + 4, cx, cy + 11);
        col(1, 1, 1, 0.9f); d2->FillEllipse(D2D1::Ellipse(D2D1::Point2F(cx, cy), 1.3f, 1.3f), brush);
        // ripple when a target spawns, and an expanding ring where one was hit
        if (phase == FLICK_GO) {
            Flick& f = flicks.back();
            double age = t - f.appear;
            float sx, sy;
            if (age < 0.35 && project(dirOf(f.ty, f.tp) * (float)DIST, sx, sy)) {
                float rr = (float)(tan(rad(f.r)) / tan(rad(curFov) / 2) * H / 2), k = (float)(age / 0.35);
                col(0.22f, 0.69f, 0.85f, 0.8f * (1 - k));
                d2->DrawEllipse(D2D1::Ellipse(D2D1::Point2F(sx, sy), rr * (1 + 2.5f * k), rr * (1 + 2.5f * k)), brush, 2.5f * (1 - k) + 0.5f);
            }
        }
        if (t - hitFlash < 0.3 && !flicks.empty() && flicks.back().click >= 0 || (phase == FLICK_WAIT && t - hitFlash < 0.3)) {
            Flick* hf = nullptr;
            for (auto it = flicks.rbegin(); it != flicks.rend(); ++it) if (it->click >= 0) { hf = &*it; break; }
            float sx, sy;
            if (hf && project(dirOf(hf->ty, hf->tp) * (float)DIST, sx, sy)) {
                float k = (float)((t - hitFlash) / 0.3), rr = (float)(tan(rad(hf->r)) / tan(rad(curFov) / 2) * H / 2);
                col(1, 1, 1, 0.7f * (1 - k));
                d2->DrawEllipse(D2D1::Ellipse(D2D1::Point2F(sx, sy), rr * (1 + 3 * k), rr * (1 + 3 * k)), brush, 2);
            }
        }
        // hit marker
        double hm = t - hitFlash;
        if (hm < 0.18) {
            float a = (float)(1 - hm / 0.18), o = 6 + (float)hm * 40;
            col(1, 1, 1, a);
            d2->DrawLine(D2D1::Point2F(cx - o - 6, cy - o - 6), D2D1::Point2F(cx - o, cy - o), brush, 2);
            d2->DrawLine(D2D1::Point2F(cx + o + 6, cy - o - 6), D2D1::Point2F(cx + o, cy - o), brush, 2);
            d2->DrawLine(D2D1::Point2F(cx - o - 6, cy + o + 6), D2D1::Point2F(cx - o, cy + o), brush, 2);
            d2->DrawLine(D2D1::Point2F(cx + o + 6, cy + o + 6), D2D1::Point2F(cx + o, cy + o), brush, 2);
        }
        // progress ring for hold / track
        double prog = -1;
        if (phase == HOLD_REC) prog = (t - holds.back().t0) / HOLD_SECS;
        if (phase == TRACK_REC) prog = (t - tracks.back().t0) / TRACK_SECS;
        if ((((phase == TRACK_REC || phase == TRACK_LEAD) && trackAds) || ((phase == FLICK_WAIT || phase == FLICK_GO) && gameMode == 1)) && !ads) {
            col(1, 0.45f, 0.4f, 0.95f);
            text(L"Hold right mouse to aim", fBody, 0, cy + 70, (float)W, 30, DWRITE_TEXT_ALIGNMENT_CENTER);
        }
        if (prog >= 0) {
            ID2D1PathGeometry* g; d2f->CreatePathGeometry(&g);
            ID2D1GeometrySink* sk; g->Open(&sk);
            float r = 26; double a1 = -PI / 2 + 2 * PI * clampd(prog, 0, 0.9999);
            sk->BeginFigure(D2D1::Point2F(cx, cy - r), D2D1_FIGURE_BEGIN_HOLLOW);
            sk->AddArc(D2D1::ArcSegment(D2D1::Point2F(cx + r * (float)cos(a1), cy + r * (float)sin(a1)), D2D1::SizeF(r, r), 0,
                D2D1_SWEEP_DIRECTION_CLOCKWISE, prog > 0.5 ? D2D1_ARC_SIZE_LARGE : D2D1_ARC_SIZE_SMALL));
            sk->EndFigure(D2D1_FIGURE_END_OPEN); sk->Close(); rel(sk);
            col(0.24f, 0.86f, 0.43f, 0.9f); d2->DrawGeometry(g, brush, 3); rel(g);
        }
        // top bar: test name, progress bar
        const wchar_t* name = L""; int n = 0, total = 1;
        if (phase == FLICK_WAIT || phase == FLICK_GO) { name = gameMode == 1 ? L"ADS FLICKS" : L"FLICKS"; n = (int)flicks.size(); total = FLICKS; }
        if (phase == HOLD_SEEK || phase == HOLD_REC) { name = phase == HOLD_REC ? L"HOLD STILL" : L"HOLD  -  aim at the target"; n = (int)holds.size(); total = HOLDS; }
        if (phase == TRACK_LEAD || phase == TRACK_REC) {
            if (trackAds) name = phase == TRACK_REC ? L"ADS TRACKING" : L"ADS TRACKING  -  aim at the target";
            else name = phase == TRACK_REC ? L"HIPFIRE TRACKING" : L"HIPFIRE TRACKING  -  get ready";
            n = sectionCount(trackAds) - 1; total = TRACKS;
        }
        if (phase == COUNTDOWN) {
            int c = 2 - (int)(t - phaseAt);
            double fr = (t - phaseAt) - (int)(t - phaseAt);
            col(1, 1, 1, (float)(1 - fr));
            swprintf(buf, 256, L"%d", c);
            text(buf, fBig, 0, cy - 140, (float)W, 90, DWRITE_TEXT_ALIGNMENT_CENTER);
        } else {
            col(0.85f, 0.86f, 0.9f, 0.9f);
            text(name, fBody, 0, 26, (float)W, 30, DWRITE_TEXT_ALIGNMENT_CENTER);
            float bw = 240, bx = cx - bw / 2;
            col(1, 1, 1, 0.12f); d2->FillRoundedRectangle(D2D1::RoundedRect(D2D1::RectF(bx, 60, bx + bw, 64), 2, 2), brush);
            col(0.22f, 0.69f, 0.85f, 1); d2->FillRoundedRectangle(D2D1::RoundedRect(D2D1::RectF(bx, 60, bx + bw * n / total, 64), 2, 2), brush);
        }
    }
    if (phase == INTRO) {
        float pw = 780, ph = 754, px = cx - pw / 2, py = cy - ph / 2;
        panel(px, py, pw, ph);
        col(0.22f, 0.69f, 0.85f); text(L"pHook", fTitle, px + 36, py + 28, 200, 60);
        col(1, 1, 1); text(L"Aim Profiler", fTitle, px + 182, py + 28, 400, 60);
        col(0.78f, 0.79f, 0.84f);
        text(L"Measures how your hand aims so pHook's human aim can move like you.\n\n"
             L"1   ADS flicks: hold right mouse, flick onto each target and click it. 40 targets.\n"
             L"2   ADS tracking: stay on a strafing player while aiming. 3 times, 6 seconds.\n"
             L"3   Hipfire tracking: the same without aiming, your natural baseline. 3 times.\n"
             L"(Custom mode skips ADS: plain flicks, then hipfire tracking.)\n\n"
             L"Use the mouse you play with and aim the way you normally do.",
             fBody, px + 36, py + 100, pw - 72, 240);
        float sy = py + 340;
        int ri = 0;
        auto row = [&](const wchar_t* k, const std::wstring& v, bool editable = true) {
            float x0 = px + 24, x1 = px + pw - 24, y0 = sy - 4, y1 = sy + 28;
            bool sel = editable && ri == selRow, hv = editable && over(x0, y0, x1, y1);
            if (sel || hv) { col(0.22f, 0.69f, 0.85f, sel ? 0.13f : 0.06f); d2->FillRoundedRectangle(D2D1::RoundedRect(D2D1::RectF(x0, y0, x1, y1), 6, 6), brush); }
            col(0.55f, 0.56f, 0.62f); text(k, fBody, px + 36, sy, 220, 26);
            col(1, 1, 1); text(v, fBody, px + 250, sy, 330, 26);
            if (editable) {
                float ax = x1 - 92;
                for (int s2 = 0; s2 < 2; s2++) {
                    float bx = ax + s2 * 46;
                    bool ah = over(bx, y0, bx + 40, y1);
                    col(0.22f, 0.69f, 0.85f, ah ? 1.0f : (sel || hv) ? 0.75f : 0.3f);
                    text(s2 ? L"\x25B6" : L"\x25C0", fBody, bx, sy, 40, 26, DWRITE_TEXT_ALIGNMENT_CENTER);
                    hits.push_back({ bx, y0, bx + 40, y1, 2, ri, s2 ? 1 : -1 });
                }
                hits.push_back({ x0, y0, x1, y1, 1, ri, 0 });
                ri++;
            }
            sy += 34;
        };
        row(L"Game", gameMode == 1 ? L"Bad Business" : L"Custom");
        if (gameMode == 1) {
            swprintf(buf, 256, L"%.0f", bbSens); row(L"Sensitivity", buf);
            swprintf(buf, 256, L"%.0f", bbAim); row(L"Aim sensitivity", buf);
            swprintf(buf, 256, L"%.0f", bbFov); row(L"Field of view", buf);
            swprintf(buf, 256, L"x%.2f   (aims at FOV %.0f)", adsZoom, bbFov * adsZoom); row(L"Sight zoom", buf);
            swprintf(buf, 256, L"%.2f", rbxSens); row(L"Roblox sensitivity", buf);
        } else {
            swprintf(buf, 256, L"%.3f deg/count", sens); row(L"Sensitivity", buf);
            swprintf(buf, 256, L"%.0f degrees", fov); row(L"Field of view", buf);
        }
        swprintf(buf, 256, snd::volPct ? L"%d%%" : L"Off", snd::volPct); row(L"Sound volume", buf);
        row(L"NVIDIA Reflex", reflexLabel());
        if (gameMode == 1) {
            swprintf(buf, 256, L"hip %.4f   ADS %.4f deg/count", sens, bbDegAt(bbFov * adsZoom, bbAim)); row(L"Result", buf, false);
        }
        col(0.55f, 0.56f, 0.62f);
        button(L"Start", cx - 170, py + ph - 70, 200, 44, 3, true);
        button(L"Quit", cx + 46, py + ph - 70, 124, 44, 4, false);
        col(0.45f, 0.46f, 0.52f);
        text(L"Click arrows or scroll on a row to change it  \x00B7  Shift for bigger steps  \x00B7  Right mouse aims during the test",
             fSmall, px, py + ph - 20, pw, 20, DWRITE_TEXT_ALIGNMENT_CENTER);
    }
    if (phase == RESULTS) {
        float pw = 820, ph = 560, px = cx - pw / 2, py = cy - ph / 2;
        panel(px, py, pw, ph);
        col(0.22f, 0.69f, 0.85f); text(L"Your aim", fTitle, px + 36, py + 26, 400, 60);
        col(0.9f, 0.9f, 0.94f); text(resultText, fMono, px + 36, py + 100, pw - 72, 360);
        col(0.55f, 0.56f, 0.62f);
        text(L"In pHook pick Aim > Human > Style > Mine.", fBody, px, py + ph - 116, pw, 30, DWRITE_TEXT_ALIGNMENT_CENTER);
        button(L"Run again", cx - 170, py + ph - 72, 200, 44, 5, true);
        button(L"Quit", cx + 46, py + ph - 72, 124, 44, 4, false);
    }
    // fps / reflex corner
    swprintf(buf, 256, L"%.0f fps   Reflex %ls", fps, reflex::active ? (reflex::mode == 2 ? L"On + Boost" : L"On") : L"Off");
    col(0.5f, 0.5f, 0.56f, 0.9f); text(buf, fSmall, (float)W - 320, 14, 300, 20, DWRITE_TEXT_ALIGNMENT_TRAILING);
    d2->EndDraw();
}

// ============================================================================
// window and loop
// ============================================================================
static LRESULT CALLBACK proc(HWND h, UINT m, WPARAM w, LPARAM l) {
    switch (m) {
    case WM_INPUT: {
        RAWINPUT ri; UINT sz = sizeof(ri);
        if (GetRawInputData((HRAWINPUT)l, RID_INPUT, &ri, &sz, sizeof(RAWINPUTHEADER)) == (UINT)-1) break;
        if (ri.header.dwType != RIM_TYPEMOUSE) break;
        double t = now();
        auto& ms = ri.data.mouse;
        if (!(ms.usFlags & MOUSE_MOVE_ABSOLUTE) && (ms.lLastX || ms.lLastY)) {
            cntX += ms.lLastX; cntY += ms.lLastY;
            if (phase != INTRO && phase != RESULTS) {
                double s = gameMode == 1 ? bbDegAt(curFov, ads ? bbAim : bbSens) : sens; // BB reads the live FOV
                yaw += ms.lLastX * s;
                pitch = clampd(pitch - ms.lLastY * s, -89, 89);
                samples.push_back({ t, yaw, pitch, cntX, cntY });
            }
        }
        if (ms.usButtonFlags & RI_MOUSE_LEFT_BUTTON_DOWN) onClick(t);
        if (ms.usButtonFlags & RI_MOUSE_RIGHT_BUTTON_DOWN) ads = true;
        if (ms.usButtonFlags & RI_MOUSE_RIGHT_BUTTON_UP) ads = false;
        break; }
    case WM_KEYDOWN:
        if (w == VK_ESCAPE) PostQuitMessage(0);
        if (phase == INTRO) {
            bool sh = GetKeyState(VK_SHIFT) < 0;
            int rows = gameMode == 1 ? 8 : 5;
            if (w == VK_UP) selRow = (selRow + rows - 1) % rows;
            if (w == VK_DOWN) selRow = (selRow + 1) % rows;
            int d = w == VK_RIGHT ? 1 : w == VK_LEFT ? -1 : 0;
            if (w == 'G') adjustRow(0, 1, sh);
            if (d) adjustRow(selRow, d, sh);
            if (w == 'R') { reflex::mode = (reflex::mode + 1) % 3; reflex::apply(dev); }
            if (w == VK_SPACE) setPhase(COUNTDOWN);
        } else if (phase == RESULTS && w == VK_RETURN) reset();
        return 0;
    case WM_LBUTTONDOWN:
    case WM_MOUSEWHEEL: {
        if (!menuPhase(phase)) break;
        POINT p = mouseNow();
        bool sh = GetKeyState(VK_SHIFT) < 0;
        int wheel = m == WM_MOUSEWHEEL ? (GET_WHEEL_DELTA_WPARAM(w) > 0 ? 1 : -1) : 0;
        for (const Hit& ht : hits) {
            if (p.x < ht.x0 || p.x >= ht.x1 || p.y < ht.y0 || p.y >= ht.y1) continue;
            if (wheel) { if (ht.kind == 1 && phase == INTRO) { selRow = ht.row; adjustRow(ht.row, wheel, sh); } else continue; }
            else if (ht.kind == 2 && phase == INTRO) { selRow = ht.row; adjustRow(ht.row, ht.dir, sh); }
            else if (ht.kind == 1 && phase == INTRO) { selRow = ht.row; if (ht.row == 0) adjustRow(0, 1, sh); }
            else if (ht.kind == 3 && phase == INTRO) setPhase(COUNTDOWN);
            else if (ht.kind == 4) PostQuitMessage(0);
            else if (ht.kind == 5 && phase == RESULTS) reset();
            break; // first hit wins (arrows are added before their row)
        }
        return 0; }
    case WM_SETCURSOR: SetCursor(menuPhase(phase) ? LoadCursor(nullptr, IDC_ARROW) : nullptr); return TRUE;
    case WM_DESTROY: PostQuitMessage(0); return 0;
    }
    return DefWindowProcW(h, m, w, l);
}

// saves the back buffer as a .bmp (self-test only), to check the look
static void shot(int id) {
    D3D11_TEXTURE2D_DESC d; bbTex->GetDesc(&d);
    d.Usage = D3D11_USAGE_STAGING; d.BindFlags = 0; d.CPUAccessFlags = D3D11_CPU_ACCESS_READ; d.MiscFlags = 0;
    ID3D11Texture2D* st; if (FAILED(dev->CreateTexture2D(&d, nullptr, &st))) return;
    ctx->CopyResource(st, bbTex);
    D3D11_MAPPED_SUBRESOURCE m;
    if (SUCCEEDED(ctx->Map(st, 0, D3D11_MAP_READ, 0, &m))) {
        wchar_t name[64]; swprintf(name, 64, L"shot_%d.bmp", id);
        FILE* f = _wfopen(name, L"wb");
        if (f) {
            BITMAPFILEHEADER fh = {}; BITMAPINFOHEADER ih = {};
            ih.biSize = sizeof(ih); ih.biWidth = W; ih.biHeight = -H; ih.biPlanes = 1; ih.biBitCount = 32;
            fh.bfType = 0x4D42; fh.bfOffBits = sizeof(fh) + sizeof(ih); fh.bfSize = fh.bfOffBits + W * H * 4;
            fwrite(&fh, sizeof(fh), 1, f); fwrite(&ih, sizeof(ih), 1, f);
            for (int y = 0; y < H; y++) fwrite((char*)m.pData + y * m.RowPitch, 4, W, f);
            fclose(f);
        }
        ctx->Unmap(st, 0);
    }
    rel(st);
}

// --selftest: hidden window, renders every screen and fake test data, then
// writes aimprofiler_selftest.txt next to the exe. Used to check a build.
static int selfTest() {
    FILE* o = _wfopen(L"aimprofiler_selftest.txt", L"w");
    if (o) fprintf(o, "bb preset: hip %.6f (game 0.068055), ads x0.6 %.6f (game 0.032183), fov 80 %.6f (game 0.039497), fov 27 %.6f (game 0.011431)\n", sens, bbDegAt(bbFov * 0.6, bbAim), bbDegAt(80, 100), bbDegAt(27, 100));
    if (!o) return 1;
    outDir = L""; // never touch the real profile
    fprintf(o, "d3d ok, tearing %d\n", (int)tearing);
    fprintf(o, "reflex loaded %d\n", (int)reflex::load());
    for (int m = 1; m <= 2; m++) { reflex::mode = m; reflex::apply(dev); fprintf(o, "reflex mode %d active %d\n", m, (int)reflex::active); }
    // fake session: smooth flicks with a short first move, then hold and track
    double t = 1;
    for (int k = 0; k < 12; k++) {
        double dy = k % 2 ? -20 : 20, dp = k % 3 ? 5 : -5;
        Flick f; f.appear = t; f.ty = yaw + dy; f.tp = pitch + dp; f.r = 1.5;
        double y0 = yaw, p0 = pitch;
        for (int ms = 0; ms < 600; ms++) {
            double s = clampd((ms - 200) / 250.0, 0, 1), m = s * s * s * (10 + s * (-15 + 6 * s));
            double c = clampd((ms - 500) / 80.0, 0, 1);
            yaw = y0 + dy * (0.93 * m + 0.07 * c); pitch = p0 + dp * (0.93 * m + 0.07 * c);
            cntX += 1; samples.push_back({ t + ms / 1000.0, yaw, pitch, cntX, cntY });
        }
        f.click = t + 0.6; f.ky = yaw; f.kp = pitch; flicks.push_back(f);
        t += 1.5;
    }
    // fake strafe tracking: hip follows 120 ms behind at 95% speed, ADS 90 ms behind at 90%
    for (int sec = 0; sec < 2; sec++)
        for (int k = 0; k < 2; k++) {
            Run r = {}; r.seed = 77 + k + sec * 10; r.ads = sec == 1; r.dist = sec ? 85 : 45; r.ty = yaw; r.tp = 0;
            r.r = atan(1.3 / r.dist) * 180 / PI; genStrafe(r, TRACK_SECS);
            r.t0 = t; r.t1 = t + TRACK_SECS; r.recTime = r.adsTime = TRACK_SECS;
            double lag = sec ? 0.09 : 0.12, gain = sec ? 0.90 : 0.95, y0 = yaw;
            for (int ms = 0; ms < (int)(TRACK_SECS * 1000); ms++) {
                double ty, tp; strafeAng(r, ms / 1000.0 - lag, ty, tp);
                samples.push_back({ t + ms / 1000.0, y0 + (ty - y0) * gain, tp, cntX + 2 * sin(ms * 0.06), cntY });
            }
            tracks.push_back(r); t += TRACK_SECS + 1;
        }
    analyse();
    fwprintf(o, L"%ls\n", resultText.c_str());
    Phase all[] = { INTRO, COUNTDOWN, FLICK_GO, TRACK_REC, RESULTS };
    double t0 = now(); int frames = 0;
    for (Phase p : all) {
        phase = p; phaseAt = now();
        if (p == FLICK_GO) { burst(flicks.back().ty, flicks.back().tp, 1.5); hitFlash = now(); }
        if (p == TRACK_REC) tracks.back().t0 = now();
        if (p == FLICK_GO) { Flick f = flicks.back(); f.ty = yaw + 6; f.tp = pitch + 2; f.click = -1; f.appear = now() - 0.05; flicks.push_back(f); }
        for (int i = 0; i < 60; i++) {
            reflex::frame++;
            if (reflex::active) reflex::sleep(dev);
            render();
            if (i == 20) shot(p);
            HRESULT hr = swap->Present(0, tearing ? DXGI_PRESENT_ALLOW_TEARING : 0);
            if (FAILED(hr)) fprintf(o, "present failed %08lx\n", (unsigned long)hr);
            frames++;
        }
    }
    fprintf(o, "rendered %d frames, %.0f fps\n", frames, frames / (now() - t0));
    fclose(o);
    return 0;
}

int WINAPI wWinMain(HINSTANCE inst, HINSTANCE, PWSTR cmd, int) {
    SetProcessDPIAware();
    timeBeginPeriod(1);
    LARGE_INTEGER f; QueryPerformanceFrequency(&f); g_freq = (double)f.QuadPart; QueryPerformanceCounter(&g_start);
    W = GetSystemMetrics(SM_CXSCREEN); H = GetSystemMetrics(SM_CYSCREEN);

    WNDCLASSW wc = {}; wc.lpfnWndProc = proc; wc.hInstance = inst; wc.lpszClassName = L"pHookAimProfiler3D";
    RegisterClassW(&wc);
    bool test = cmd && wcsstr(cmd, L"--selftest");
    g_wnd = CreateWindowExW(0, wc.lpszClassName, L"pHook Aim Profiler", WS_POPUP | (test ? 0 : WS_VISIBLE), 0, 0, W, H, nullptr, nullptr, inst, nullptr);
    if (!initD3D()) {
        if (test) { FILE* o = _wfopen(L"aimprofiler_selftest.txt", L"w"); if (o) { fprintf(o, "d3d init failed\n"); fclose(o); } return 1; }
        MessageBoxW(g_wnd, L"Could not start Direct3D 11.", L"pHook Aim Profiler", MB_ICONERROR); return 1;
    }
    if (test) { g_selfTest = true; gameMode = 1; bbSens = 100; bbFov = 115; rbxSens = 0.2; applyGame(); return selfTest(); }
    RAWINPUTDEVICE rid = { 0x01, 0x02, 0, g_wnd };
    RegisterRawInputDevices(&rid, 1, sizeof(rid));
    if (reflex::load()) { reflex::mode = 1; reflex::apply(dev); }
    loadSettings(); applyGame();
    snd::init();
    reset();

    MSG msg; double fpsAt = now(); int frames = 0;
    for (;;) {
        // Reflex: wait here so input is read as late as possible before the frame
        reflex::frame++;
        if (reflex::active) reflex::sleep(dev);
        reflex::marker(dev, reflex::SIM_START);
        while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) { ClipCursor(nullptr); timeEndPeriod(1); return 0; }
            TranslateMessage(&msg); DispatchMessageW(&msg);
        }
        reflex::marker(dev, reflex::INPUT_SAMPLE);
        update();
        reflex::marker(dev, reflex::SIM_END);
        reflex::marker(dev, reflex::SUBMIT_START);
        render();
        reflex::marker(dev, reflex::SUBMIT_END);
        reflex::marker(dev, reflex::PRESENT_START);
        swap->Present(0, tearing ? DXGI_PRESENT_ALLOW_TEARING : 0);
        reflex::marker(dev, reflex::PRESENT_END);
        frames++;
        if (now() - fpsAt >= 0.5) { fps = frames / (now() - fpsAt); frames = 0; fpsAt = now(); }
    }
}
