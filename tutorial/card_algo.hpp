// card_algo.hpp
//
// Algoritam za prepoznavanje poker karte (rank + suit) – FUNKCIONALNI MODEL.
//
// Pravila ovog fajla (važna za kasnije profinjavanje u SystemC-u):
//   * nema čitanja sa diska i nema stb biblioteke (to radi samo main.cpp)
//   * nema new/malloc, nema STL kontejnera u algoritmu (samo statički baferi)
//   * jedina ulazna tačka je recognizeCard()
//
// Poređenje sa originalnom verzijom – šta je ispravljeno:
//   1. findLargestComponent: ranije je vraćao tačke ZADNJE obrađene regije
//      (regionBuf se prepisivao). Sada se tokom BFS-a prati samo ono što je
//      potrebno (broj piksela, bounding box, 4 ugla) i čuva se NAJVEĆA regija.
//      Usput nestaju tri bafera od po ~134 MB.
//   2. Uglovi: tr i bl su bili zamijenjeni, pa je warp bio ogledalski okrenut
//      i morao se "popravljati" horizontalnim flipom. Sada su uglovi tačni,
//      a flip je izbačen.
//   3. Šabloni se ne čitaju iz matchera (ranije: stbi_load pri svakom pozivu);
//      dobijaju se kroz TemplateSet. Nedostajući šablon više ne "nestaje"
//      tiho, nego se to javlja pri učitavanju (main.cpp).
//   4. Bounding box simbola: širina/visina sada uključuju i zadnji piksel (+1).
//   5. rankMatcher i matchSuit imali su isti kod – sada je jedna funkcija
//      matchSymbol().
//   6. binarizeRaw: za slike sa 2 kanala (siva + alfa) više se alfa ne računa
//      kao zelena komponenta.
//
// DODATO (verzija sa checkpoint-ima):
//   * DebugHooks – opcioni "kuke" (function pointeri). Ako se proslijedi nullptr,
//     algoritam radi identicno kao prije i nema nikakvog dodatnog troska.
//     - hooks->image : poziva se sa medjurezultatom (slika) u svakom koraku
//     - hooks->mark  : poziva se na kraju svake faze (za mjerenje vremena)
//   * Header i dalje NE zna za disk ni za stb – snimanje radi main.cpp.
#pragma once

#include <algorithm>
#include <array>
#include <climits>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

// ─── Konstante ───────────────────────────────────────────────────────────────

constexpr int MAX_W = 4096;
constexpr int MAX_H = 4096;
constexpr int MAX_PIXELS = MAX_W * MAX_H;   // najveća ulazna slika

constexpr int CARD_W = 200, CARD_H = 300;   // veličina izravnate karte
constexpr int CORNER_W = 33, CORNER_H = 90; // gornji lijevi ugao karte
constexpr int SYM_MAX = 200 * 200;          // najveći isječak simbola
constexpr int TPL_MAX = 300 * 300;          // najveći šablon

constexpr int NUM_RANKS = 13;
constexpr int NUM_SUITS = 4;

constexpr int THRESH_CARD   = 120; // binarizacija cijele slike
constexpr int THRESH_CORNER = 100; // binarizacija ugla karte
constexpr int THRESH_SYMBOL = 120; // binarizacija rank/suit isječaka
constexpr int MIN_CARD_PIXELS = 100;

// Margina (u pikselima) oko simbola prije poređenja sa šablonom. Ako su tvoji
// šabloni "tijesno" izrezani oko simbola, probaj SYMBOL_PAD = 0.
#ifndef SYMBOL_PAD
#define SYMBOL_PAD 2
#endif

// Pomak (u pikselima izravnate karte) od kojeg počinje izrezivanje ugla.
// 0 = isto ponašanje kao original. Ako na debug slikama step05/step07 vidiš
// isprekidanu tamnu liniju uz gornju/lijevu ivicu (rub karte uhvaćen warpom),
// kompajliraj sa -DCORNER_MARGIN=3 – inače taj rub upadne u bounding box simbola
// i pokvari podjelu rank/suit.
#ifndef CORNER_MARGIN
#define CORNER_MARGIN 0
#endif

// ─── Tipovi ──────────────────────────────────────────────────────────────────

struct Point2f { float x, y; };

// Rezultat BFS-a: sve što treba za uglove karte i za bounding box simbola.
struct Component {
    int count = 0;
    int minX = 0, maxX = 0, minY = 0, maxY = 0;
    Point2f tl{}, tr{}, br{}, bl{};
};

struct Template {
    int id = -1;
    int w = 0, h = 0;
    uint8_t bin[TPL_MAX];   // binarizovan šablon: simbol = 255
};

struct TemplateSet {
    Template ranks[NUM_RANKS]; // id 1..13 (two..ace)
    Template suits[NUM_SUITS]; // id 0..3 (hearts, diamonds, clubs, spades)
};

enum Status {
    OK = 0,
    ERR_IMAGE_SIZE,
    ERR_NO_CARD,
    ERR_NO_SYMBOL,
    ERR_NO_MATCH
};

struct CardResult {
    int rank = -1;
    int suit = -1;
    float rankScore = 1.0f; // udio različitih piksela (manje = bolje)
    float suitScore = 1.0f;
};


// ─── Debug / profiling kuke ──────────────────────────────────────────────────

typedef void (*DebugImageFn)(const char* name, const uint8_t* data,
                             int w, int h, int channels, void* user);
typedef void (*DebugMarkFn)(const char* stage, void* user);

struct DebugHooks {
    DebugImageFn image = nullptr;
    DebugMarkFn  mark  = nullptr;
    void*        user  = nullptr;
};

inline bool dbgWantsImages(const DebugHooks* d) { return d && d->image; }
inline void dbgImage(const DebugHooks* d, const char* name, const uint8_t* data,
                     int w, int h, int ch) {
    if (d && d->image) d->image(name, data, w, h, ch, d->user);
}
inline void dbgMark(const DebugHooks* d, const char* stage) {
    if (d && d->mark) d->mark(stage, d->user);
}

// ─── Pomoćne funkcije ────────────────────────────────────────────────────────

inline float ptDist(Point2f a, Point2f b) {
    return std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y));
}

// RGB (3 bajta/piksel) -> 1 kanal. dst mora imati w*h bajtova.
inline void toGrayscale(const uint8_t* src, uint8_t* dst, int w, int h) {
    int n = w * h;
    for (int i = 0; i < n; ++i) {
        dst[i] = static_cast<uint8_t>(
            0.299f * src[i * 3] + 0.587f * src[i * 3 + 1] + 0.114f * src[i * 3 + 2]);
    }
}

// In-place: piksel > threshold -> 255, inače 0.
inline void binarize(uint8_t* data, int n, int threshold) {
    for (int i = 0; i < n; ++i) data[i] = (data[i] > threshold) ? 255 : 0;
}

// Isto, ali upisuje u poseban bafer.
inline void binarizeTo(const uint8_t* src, uint8_t* dst, int n, int threshold) {
    for (int i = 0; i < n; ++i) dst[i] = (src[i] > threshold) ? 255 : 0;
}

// Slika sa ch kanala (1, 2, 3 ili 4) -> binarni 1-kanalni bafer.
inline void binarizeRaw(const uint8_t* src, uint8_t* dst, int w, int h, int ch,
                        int threshold = 120) {
    int n = w * h;
    for (int i = 0; i < n; ++i) {
        float g;
        if (ch < 3) g = src[i * ch];   // siva (ili siva + alfa)
        else        g = src[i * ch + 0] * 0.30f + src[i * ch + 1] * 0.59f + src[i * ch + 2] * 0.11f;
        dst[i] = (g > threshold) ? 255 : 0;
    }
}

// ─── BFS: bijele komponente ─────────────────────────────────────────────────
//
// Za svaku komponentu prati se samo brojač, bounding box i 4 ekstremne tačke
// (min/max od x+y i x-y), pa nije potrebno pamtiti listu tačaka.
// findComponents čuva najviše maxOut NAJVEĆIH komponenti (redoslijed nije
// sortiran). Vraća broj sačuvanih komponenti u nOut.
// Nije re-entrant (statički baferi).

inline void findComponents(const uint8_t* binary, int w, int h,
                           Component* out, int maxOut, int& nOut) {
    nOut = 0;
    const int n = w * h;
    if (w <= 0 || h <= 0 || n > MAX_PIXELS || maxOut <= 0) return;

    static uint8_t visited[MAX_PIXELS];
    static int queue[MAX_PIXELS];
    std::memset(visited, 0, n);

    for (int start = 0; start < n; ++start) {
        if (binary[start] != 255 || visited[start]) continue;

        Component cur;
        cur.minX = INT_MAX; cur.minY = INT_MAX;
        cur.maxX = INT_MIN; cur.maxY = INT_MIN;
        int minS = INT_MAX, maxS = INT_MIN, minD = INT_MAX, maxD = INT_MIN;

        int head = 0, tail = 0;
        queue[tail++] = start;
        visited[start] = 1;

        while (head < tail) {
            int idx = queue[head++];
            int x = idx % w, y = idx / w;
            ++cur.count;
            cur.minX = std::min(cur.minX, x); cur.maxX = std::max(cur.maxX, x);
            cur.minY = std::min(cur.minY, y); cur.maxY = std::max(cur.maxY, y);

            int s = x + y, d = x - y;
            if (s < minS) { minS = s; cur.tl = {(float)x, (float)y}; } // gore-lijevo
            if (s > maxS) { maxS = s; cur.br = {(float)x, (float)y}; } // dole-desno
            if (d > maxD) { maxD = d; cur.tr = {(float)x, (float)y}; } // gore-desno
            if (d < minD) { minD = d; cur.bl = {(float)x, (float)y}; } // dole-lijevo

            if (x + 1 < w) { int ni = idx + 1; if (binary[ni] == 255 && !visited[ni]) { visited[ni] = 1; queue[tail++] = ni; } }
            if (x > 0)     { int ni = idx - 1; if (binary[ni] == 255 && !visited[ni]) { visited[ni] = 1; queue[tail++] = ni; } }
            if (y + 1 < h) { int ni = idx + w; if (binary[ni] == 255 && !visited[ni]) { visited[ni] = 1; queue[tail++] = ni; } }
            if (y > 0)     { int ni = idx - w; if (binary[ni] == 255 && !visited[ni]) { visited[ni] = 1; queue[tail++] = ni; } }
        }

        if (nOut < maxOut) {
            out[nOut++] = cur;
        } else {
            // zamijeni najmanju sačuvanu ako je nova veća
            int smallest = 0;
            for (int i = 1; i < nOut; ++i)
                if (out[i].count < out[smallest].count) smallest = i;
            if (cur.count > out[smallest].count) out[smallest] = cur;
        }
    }
}

// Najveća komponenta (karta u cijeloj slici). false ako je nema.
inline bool findLargestComponent(const uint8_t* binary, int w, int h, Component& best) {
    int n = 0;
    findComponents(binary, w, h, &best, 1, n);
    if (n == 0) best = Component{};
    return n > 0 && best.count > 0;
}

// ─── Uglovi karte u redoslijedu za warp ──────────────────────────────────────
//
// Povratni redoslijed je uvijek u smjeru kazaljke na satu: [0]->[1] je gornja
// ivica izravnate (uspravne) karte. Ako je karta na slici položena (šira nego
// viša), redoslijed se rotira za 90°. Kako karta ima indeks i gore-lijevo i
// dole-desno (rotiran za 180°), svejedno u koju stranu je rotirana.

inline std::array<Point2f, 4> orderCorners(const Component& c) {
    float avgW = (ptDist(c.tl, c.tr) + ptDist(c.bl, c.br)) / 2.0f;
    float avgH = (ptDist(c.tl, c.bl) + ptDist(c.tr, c.br)) / 2.0f;
    if (avgW > avgH) return {c.bl, c.tl, c.tr, c.br};
    return {c.tl, c.tr, c.br, c.bl};
}

// ─── (samo debug) crtanje detektovanih uglova preko originalne slike ─────────
//
// Boje: [0] crveno = gore-lijevo UPRAVNE karte (odavde se reze ugao sa simbolom),
//       [1] zeleno, [2] plavo, [3] zuto (u smjeru kazaljke na satu).

inline void dbgDisc(uint8_t* img, int w, int h, Point2f p, int r, const uint8_t* col) {
    for (int dy = -r; dy <= r; ++dy)
        for (int dx = -r; dx <= r; ++dx) {
            if (dx * dx + dy * dy > r * r) continue;
            int x = (int)p.x + dx, y = (int)p.y + dy;
            if (x < 0 || y < 0 || x >= w || y >= h) continue;
            for (int c = 0; c < 3; ++c) img[(y * w + x) * 3 + c] = col[c];
        }
}

inline void dbgLine(uint8_t* img, int w, int h, Point2f a, Point2f b, int r, const uint8_t* col) {
    int steps = (int)ptDist(a, b) + 1;
    for (int i = 0; i <= steps; ++i) {
        float t = (float)i / steps;
        dbgDisc(img, w, h, {a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)}, r, col);
    }
}

inline void dbgCornersOverlay(const uint8_t* rgb, int w, int h,
                              const std::array<Point2f, 4>& c, const DebugHooks* dbg) {
    if (!dbgWantsImages(dbg)) return;
    static uint8_t overlay[MAX_PIXELS * 3];
    std::memcpy(overlay, rgb, (size_t)w * h * 3);
    static const uint8_t cols[4][3] = {{255, 0, 0}, {0, 255, 0}, {0, 128, 255}, {255, 220, 0}};
    static const uint8_t magenta[3] = {255, 0, 255};
    const int r = std::max(2, std::max(w, h) / 400);
    for (int i = 0; i < 4; ++i) dbgLine(overlay, w, h, c[i], c[(i + 1) % 4], r / 2 + 1, magenta);
    for (int i = 0; i < 4; ++i) dbgDisc(overlay, w, h, c[i], r * 3, cols[i]);
    dbgImage(dbg, "step03_corners_overlay", overlay, w, h, 3);
}

// ─── Izravnavanje karte (bilinearno preslikavanje četverougla) ───────────────
//
// dst mora imati dstW*dstH*3 bajtova. Napomena: ovo NIJE potpuna perspektivna
// transformacija (homografija), ali je dovoljno za blago nagnute karte.

inline void warpImage(const uint8_t* src, int srcW, int srcH,
                      const std::array<Point2f, 4>& c,
                      uint8_t* dst, int dstW, int dstH) {
    for (int y = 0; y < dstH; ++y) {
        float v = y / (float)(dstH - 1);
        for (int x = 0; x < dstW; ++x) {
            float u = x / (float)(dstW - 1);
            Point2f top    = {(1 - u) * c[0].x + u * c[1].x, (1 - u) * c[0].y + u * c[1].y};
            Point2f bottom = {(1 - u) * c[3].x + u * c[2].x, (1 - u) * c[3].y + u * c[2].y};
            Point2f p      = {(1 - v) * top.x + v * bottom.x, (1 - v) * top.y + v * bottom.y};
            int px = std::clamp((int)p.x, 0, srcW - 1);
            int py = std::clamp((int)p.y, 0, srcH - 1);
            for (int ch = 0; ch < 3; ++ch)
                dst[(y * dstW + x) * 3 + ch] = src[(py * srcW + px) * 3 + ch];
        }
    }
}

// ─── Isječci ─────────────────────────────────────────────────────────────────

inline void cropTopLeft(const uint8_t* src, int srcW, uint8_t* dst, int cW, int cH,
                        int x0 = 0, int y0 = 0) {
    for (int y = 0; y < cH; ++y)
        for (int x = 0; x < cW; ++x)
            for (int c = 0; c < 3; ++c)
                dst[(y * cW + x) * 3 + c] = src[((y + y0) * srcW + (x + x0)) * 3 + c];
}

// Gornjih 60% -> rank, donjih 40% -> suit. rankBuf i suitBuf: w*h*3 (worst-case).
inline void splitSymbol(const uint8_t* src, int w, int h,
                        uint8_t* rankBuf, int& rankH,
                        uint8_t* suitBuf, int& suitH) {
    int mid = static_cast<int>(h * 0.60f);
    rankH = mid;
    suitH = h - mid;
    for (int y = 0; y < rankH; ++y)
        for (int x = 0; x < w; ++x)
            for (int c = 0; c < 3; ++c)
                rankBuf[(y * w + x) * 3 + c] = src[(y * w + x) * 3 + c];
    for (int y = 0; y < suitH; ++y)
        for (int x = 0; x < w; ++x)
            for (int c = 0; c < 3; ++c)
                suitBuf[(y * w + x) * 3 + c] = src[((y + mid) * w + x) * 3 + c];
}

// ─── Poređenje simbola sa šablonima ──────────────────────────────────────────
//
// bin: binarizovan 1-kanalni isječak (simbol je CRN = 0).
// Vraća id najboljeg šablona ili -1; score = udio različitih piksela [0,1].
//
// Napomena: za rank "10" na karti su dvije odvojene cifre ("1" i "0"), a šablon
// za desetku je samo cifra "0" (0.jpg). Zato se za rank (rightmostGlyph = true)
// ne uzima najveća komponenta, nego KRAJNJA DESNA značajna komponenta (barem
// 30% piksela najveće), čime se izbjegavaju sitne mrlje desno od simbola.
// Za suit (rightmostGlyph = false) uzima se najveća komponenta.

inline int matchSymbol(const uint8_t* bin, int w, int h,
                       const Template* tpls, int nTpl, float& score,
                       bool rightmostGlyph = false,
                       const DebugHooks* dbg = nullptr, const char* tag = "sym") {
    score = 1.0f;
    if (w <= 0 || h <= 0 || w * h > SYM_MAX) return -1;

    static uint8_t inverted[SYM_MAX];
    static uint8_t cropped[SYM_MAX];
    static uint8_t resized[TPL_MAX];
    static uint8_t bestResized[TPL_MAX];   // samo za debug
    static uint8_t diffBuf[TPL_MAX];       // samo za debug

    const bool wantDbg = dbgWantsImages(dbg);
    char name[64];
    auto emit = [&](const char* step, const char* what, const uint8_t* d, int ww, int hh) {
        std::snprintf(name, sizeof(name), "%s_%s_%s", step, tag, what);
        dbgImage(dbg, name, d, ww, hh, 1);
    };

    // crni simbol -> bijeli
    const int n = w * h;
    for (int i = 0; i < n; ++i) inverted[i] = 255 - bin[i];
    if (wantDbg) emit("step10", "inverted", inverted, w, h);

    Component comps[8];
    int nComps = 0;
    findComponents(inverted, w, h, comps, 8, nComps);
    if (nComps == 0) return -1;

    int pick = 0;                       // najveća
    for (int i = 1; i < nComps; ++i)
        if (comps[i].count > comps[pick].count) pick = i;
    if (rightmostGlyph) {
        const int minCount = comps[pick].count * 3 / 10;   // 30% najveće
        int best = pick;
        for (int i = 0; i < nComps; ++i)
            if (comps[i].count >= minCount &&
                comps[i].minX + comps[i].maxX > comps[best].minX + comps[best].maxX)
                best = i;
        pick = best;
    }
    const Component& comp = comps[pick];

    const int pad = SYMBOL_PAD;
    int minX = std::max(0, comp.minX - pad);
    int minY = std::max(0, comp.minY - pad);
    int maxX = std::min(w - 1, comp.maxX + pad);
    int maxY = std::min(h - 1, comp.maxY + pad);
    const int cW = maxX - minX + 1, cH = maxY - minY + 1;

    for (int y = 0; y < cH; ++y)
        for (int x = 0; x < cW; ++x)
            cropped[y * cW + x] = inverted[(minY + y) * w + (minX + x)];
    if (wantDbg) emit("step11", "glyph", cropped, cW, cH);

    int bestId = -1, minDiff = INT_MAX, bestArea = 1;
    const Template* bestTpl = nullptr;
    for (int t = 0; t < nTpl; ++t) {
        const Template& tp = tpls[t];
        if (tp.w <= 0 || tp.h <= 0) continue;

        // nearest-neighbor: isječak -> dimenzije šablona
        const float xR = (float)cW / tp.w, yR = (float)cH / tp.h;
        for (int y = 0; y < tp.h; ++y)
            for (int x = 0; x < tp.w; ++x)
                resized[y * tp.w + x] = cropped[(int)(y * yR) * cW + (int)(x * xR)];

        int diff = 0;
        const int area = tp.w * tp.h;
        for (int i = 0; i < area; ++i)
            if (resized[i] != tp.bin[i]) ++diff;

        if (diff < minDiff) {
            minDiff = diff; bestId = tp.id; bestArea = area; bestTpl = &tp;
            if (wantDbg) std::memcpy(bestResized, resized, area);
        }
    }
    if (bestId != -1) score = (float)minDiff / (float)bestArea;

    if (wantDbg && bestTpl) {
        for (int i = 0; i < bestArea; ++i)
            diffBuf[i] = (bestResized[i] != bestTpl->bin[i]) ? 255 : 0;
        emit("step12", "best_resized", bestResized, bestTpl->w, bestTpl->h);  // isjecak u dimenzijama sablona
        emit("step12", "best_template", bestTpl->bin, bestTpl->w, bestTpl->h); // pobjednicki sablon
        emit("step13", "diff", diffBuf, bestTpl->w, bestTpl->h);               // bijelo = razlika
    }
    return bestId;
}

// ─── Imena ───────────────────────────────────────────────────────────────────

inline const char* rankName(int r) {
    static const char* names[] = {"unknown", "two", "three", "four", "five", "six", "seven",
                                  "eight", "nine", "ten", "jack", "queen", "king", "ace"};
    return (r >= 0 && r <= 13) ? names[r] : "unknown";
}

inline const char* suitName(int s) {
    static const char* names[] = {"hearts", "diamonds", "clubs", "spades"};
    return (s >= 0 && s < 4) ? names[s] : "unknown";
}

inline const char* statusText(Status s) {
    switch (s) {
        case OK:             return "ok";
        case ERR_IMAGE_SIZE: return "neispravna ili prevelika slika";
        case ERR_NO_CARD:    return "karta nije pronadjena na slici";
        case ERR_NO_SYMBOL:  return "simbol u uglu karte nije pronadjen";
        case ERR_NO_MATCH:   return "nijedan sablon ne odgovara";
    }
    return "?";
}

// ─── Jedina ulazna tačka algoritma ───────────────────────────────────────────
//
//   rgb – RGB slika, 3 bajta/piksel, širine w i visine h
//   tpl – šabloni (učitani unaprijed)
//   out – rezultat (rank 1..13, suit 0..3)

inline Status recognizeCard(const uint8_t* rgb, int w, int h,
                            const TemplateSet& tpl, CardResult& out,
                            const DebugHooks* dbg = nullptr) {
    out = CardResult{};
    if (!rgb || w <= 0 || h <= 0 || w * h > MAX_PIXELS) return ERR_IMAGE_SIZE;

    // [1] grayscale + binarizacija cijele slike
    static uint8_t grayBuf[MAX_PIXELS];
    static uint8_t binaryBuf[MAX_PIXELS];
    toGrayscale(rgb, grayBuf, w, h);
    binarizeTo(grayBuf, binaryBuf, w * h, THRESH_CARD);
    dbgImage(dbg, "step01_gray", grayBuf, w, h, 1);
    dbgImage(dbg, "step02_binary", binaryBuf, w, h, 1);
    dbgMark(dbg, "1 grayscale + binarizacija (cijela slika)");

    // [2] najveća bijela komponenta = karta; uglovi
    Component card;
    if (!findLargestComponent(binaryBuf, w, h, card) || card.count < MIN_CARD_PIXELS)
        return ERR_NO_CARD;
    auto corners = orderCorners(card);
    dbgMark(dbg, "2 BFS (najveca komponenta) + uglovi");
    dbgCornersOverlay(rgb, w, h, corners, dbg);

    // [3] izravnavanje karte na 200x300
    static uint8_t warped[CARD_W * CARD_H * 3];
    warpImage(rgb, w, h, corners, warped, CARD_W, CARD_H);
    dbgImage(dbg, "step04_warped", warped, CARD_W, CARD_H, 3);
    dbgMark(dbg, "3 warp 200x300");

    // [4] gornji lijevi ugao 33x90
    static uint8_t cornerBuf[CORNER_W * CORNER_H * 3];
    cropTopLeft(warped, CARD_W, cornerBuf, CORNER_W, CORNER_H, CORNER_MARGIN, CORNER_MARGIN);
    dbgImage(dbg, "step05_corner_crop", cornerBuf, CORNER_W, CORNER_H, 3);
    dbgMark(dbg, "4 crop ugla 33x90");

    // [5] grayscale + binarizacija ugla
    static uint8_t grayCorner[CORNER_W * CORNER_H];
    static uint8_t binCorner[CORNER_W * CORNER_H];
    toGrayscale(cornerBuf, grayCorner, CORNER_W, CORNER_H);
    binarizeTo(grayCorner, binCorner, CORNER_W * CORNER_H, THRESH_CORNER);
    dbgImage(dbg, "step06_corner_binary", binCorner, CORNER_W, CORNER_H, 1);
    dbgMark(dbg, "5 gray + binarizacija ugla");

    // [6] okvir oko crnih piksela (rank + suit zajedno)
    int minX = CORNER_W, maxX = -1, minY = CORNER_H, maxY = -1;
    for (int y = 0; y < CORNER_H; ++y)
        for (int x = 0; x < CORNER_W; ++x)
            if (binCorner[y * CORNER_W + x] == 0) {
                minX = std::min(minX, x); maxX = std::max(maxX, x);
                minY = std::min(minY, y); maxY = std::max(maxY, y);
            }
    if (maxX < 0) return ERR_NO_SYMBOL;
    const int symW = maxX - minX + 1, symH = maxY - minY + 1;
    if (symH < 2) return ERR_NO_SYMBOL;

    static uint8_t symBuf[CORNER_W * CORNER_H * 3];
    for (int y = 0; y < symH; ++y)
        for (int x = 0; x < symW; ++x)
            for (int c = 0; c < 3; ++c)
                symBuf[(y * symW + x) * 3 + c] =
                    cornerBuf[((minY + y) * CORNER_W + (minX + x)) * 3 + c];
    dbgImage(dbg, "step07_symbol_crop", symBuf, symW, symH, 3);
    dbgMark(dbg, "6 bounding box simbola + kopiranje");

    // [7] podjela na rank (gore) i suit (dolje)
    static uint8_t rankRGB[CORNER_W * CORNER_H * 3];
    static uint8_t suitRGB[CORNER_W * CORNER_H * 3];
    int rankH = 0, suitH = 0;
    splitSymbol(symBuf, symW, symH, rankRGB, rankH, suitRGB, suitH);
    dbgImage(dbg, "step08_rank_rgb", rankRGB, symW, rankH, 3);
    dbgImage(dbg, "step08_suit_rgb", suitRGB, symW, suitH, 3);
    dbgMark(dbg, "7 split rank/suit");

    // [8] grayscale + binarizacija isječaka
    static uint8_t rankBin[CORNER_W * CORNER_H];
    static uint8_t suitBin[CORNER_W * CORNER_H];
    toGrayscale(rankRGB, rankBin, symW, rankH);
    toGrayscale(suitRGB, suitBin, symW, suitH);
    binarize(rankBin, symW * rankH, THRESH_SYMBOL);
    binarize(suitBin, symW * suitH, THRESH_SYMBOL);
    dbgImage(dbg, "step09_rank_binary", rankBin, symW, rankH, 1);
    dbgImage(dbg, "step09_suit_binary", suitBin, symW, suitH, 1);
    dbgMark(dbg, "8 gray + binarizacija rank/suit");

    // [9] poređenje sa šablonima (unutra se snimaju step10..step13)
    int rank = matchSymbol(rankBin, symW, rankH, tpl.ranks, NUM_RANKS, out.rankScore, true, dbg, "rank");
    dbgMark(dbg, "9a matcher: rank (13 sablona)");
    int suit = matchSymbol(suitBin, symW, suitH, tpl.suits, NUM_SUITS, out.suitScore, false, dbg, "suit");
    dbgMark(dbg, "9b matcher: suit (4 sablona)");
    if (rank == -1 || suit == -1) return ERR_NO_MATCH;

    out.rank = rank;
    out.suit = suit;
    return OK;
}
