#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"

#include <iostream>
#include <cmath>
#include <queue>
#include <array>
#include <algorithm>
#include <string>
#include <climits>

// ─── Tipovi ──────────────────────────────────────────────────────────────────

struct Point2f { float x, y; };

// ─── Pomoćne funkcije ─────────────────────────────────────────────────────────

static float ptDist(Point2f a, Point2f b) {
    return std::sqrt((a.x-b.x)*(a.x-b.x) + (a.y-b.y)*(a.y-b.y));
}

// ─── Grayscale (in-place nad RGB bufferom → zasebni gray buffer) ──────────────
//
// Arhitekturni zahtev §3: modifikujemo direktno prosleđeni izlazni bafer.
// Potpis: void toGrayscale(const uint8_t* src, uint8_t* dst, int w, int h)
//   src – RGB piksel niz (3 bajta/piksel)
//   dst – izlazni 1-kanalni bafer (mora biti alociran: w*h bajtova)

void toGrayscale(const uint8_t* src, uint8_t* dst, int w, int h) {
    int n = w * h;
    for (int i = 0; i < n; ++i) {
        dst[i] = static_cast<uint8_t>(
            0.299f * src[i*3] + 0.587f * src[i*3+1] + 0.114f * src[i*3+2]);
    }
}

// ─── Binarizacija (in-place) ──────────────────────────────────────────────────
//
// Potpis: void binarize(uint8_t* data, int n, int threshold)
//   Menja data direktno; pikseli > threshold → 255, ostali → 0.

void binarize(uint8_t* data, int n, int threshold) {
    for (int i = 0; i < n; ++i)
        data[i] = (data[i] > threshold) ? 255 : 0;
}

// Varijanta koja ne menja ulaz već upisuje u izlazni bafer
void binarizeTo(const uint8_t* src, uint8_t* dst, int n, int threshold) {
    for (int i = 0; i < n; ++i)
        dst[i] = (src[i] > threshold) ? 255 : 0;
}

// Binarizacija multi-channel (template slike) → 1-kanal u dst
void binarizeRaw(const uint8_t* src, uint8_t* dst, int w, int h, int ch, int threshold = 120) {
    int n = w * h;
    for (int i = 0; i < n; ++i) {
        uint8_t g = 0;
        if (ch == 1) {
            g = src[i];
        } else {
            g = static_cast<uint8_t>(
                src[i*ch+0] * 0.30f +
                (ch > 1 ? src[i*ch+1] * 0.59f : 0.0f) +
                (ch > 2 ? src[i*ch+2] * 0.11f : 0.0f));
        }
        dst[i] = (g > threshold) ? 255 : 0;
    }
}

// ─── BFS: najveća bela komponenta ────────────────────────────────────────────
//
// Potpis: void findLargestComponent(const uint8_t* binary, int w, int h,
//                                   Point2f* outBuf, int& outCount)
// outBuf mora biti alociran na w*h Point2f (worst-case).

void findLargestComponent(const uint8_t* binary, int w, int h,
                          Point2f* outBuf, int& outCount) {
    // visited bafer - statički da ne troši heap u petlji
    static bool visited[4096 * 4096]; // max rezolucija
    int n = w * h;
    std::fill(visited, visited + n, false);

    // BFS red – koristimo statički niz umesto std::queue<Point2f>
    static Point2f bfsQueue[4096 * 4096];

    Point2f* bestBuf   = nullptr;
    int      bestCount = 0;
    static   Point2f regionBuf[4096 * 4096];

    const int dx[4] = {1,-1,0,0}, dy[4] = {0,0,1,-1};

    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            int idx = y * w + x;
            if (binary[idx] != 255 || visited[idx]) continue;

            // BFS
            int qHead = 0, qTail = 0;
            int regCount = 0;
            bfsQueue[qTail++] = {(float)x, (float)y};
            visited[idx] = true;

            while (qHead < qTail) {
                Point2f p = bfsQueue[qHead++];
                regionBuf[regCount++] = p;
                for (int d = 0; d < 4; ++d) {
                    int nx = (int)p.x + dx[d];
                    int ny = (int)p.y + dy[d];
                    if (nx >= 0 && ny >= 0 && nx < w && ny < h) {
                        int nidx = ny * w + nx;
                        if (binary[nidx] == 255 && !visited[nidx]) {
                            visited[nidx] = true;
                            bfsQueue[qTail++] = {(float)nx, (float)ny};
                        }
                    }
                }
            }

            if (regCount > bestCount) {
                bestCount = regCount;
                bestBuf   = regionBuf; // pointer na statički bafer – važi dok ne zovemo opet
            }
        }
    }

    // Kopiraj rezultat u outBuf
    outCount = bestCount;
    if (bestCount > 0 && outBuf != regionBuf)
        std::copy(bestBuf, bestBuf + bestCount, outBuf);
}

// ─── Pronalaženje uglova ──────────────────────────────────────────────────────

std::array<Point2f,4> findCorners(const Point2f* pts, int n) {
    Point2f tl=pts[0], tr=pts[0], br=pts[0], bl=pts[0];
    float minSum=1e9f, maxSum=-1e9f, minDiff=1e9f, maxDiff=-1e9f;
    for (int i = 0; i < n; ++i) {
        float s = pts[i].x + pts[i].y;
        float d = pts[i].x - pts[i].y;
        if (s < minSum) { minSum=s; tl=pts[i]; }
        if (s > maxSum) { maxSum=s; br=pts[i]; }
        if (d < minDiff){ minDiff=d; tr=pts[i]; }
        if (d > maxDiff){ maxDiff=d; bl=pts[i]; }
    }
    float avgW = (ptDist(tl,tr) + ptDist(bl,br)) / 2.0f;
    float avgH = (ptDist(tl,bl) + ptDist(tr,br)) / 2.0f;
    if (avgW > avgH) return {bl, tl, tr, br};
    return {tl, tr, br, bl};
}

// ─── Perspektivno izravnavanje (warp) ────────────────────────────────────────
//
// Potpis: void warpImage(const uint8_t* src, int srcW, int srcH,
//                        const std::array<Point2f,4>& corners,
//                        uint8_t* dst, int dstW, int dstH)
// dst mora biti alociran: dstW * dstH * 3 bajtova.

void warpImage(const uint8_t* src, int srcW, int srcH,
               const std::array<Point2f,4>& corners,
               uint8_t* dst, int dstW, int dstH) {
    for (int y = 0; y < dstH; ++y) {
        float v = y / (float)(dstH-1);
        for (int x = 0; x < dstW; ++x) {
            float u = x / (float)(dstW-1);
            Point2f top    = {(1-u)*corners[0].x + u*corners[1].x,
                              (1-u)*corners[0].y + u*corners[1].y};
            Point2f bottom = {(1-u)*corners[3].x + u*corners[2].x,
                              (1-u)*corners[3].y + u*corners[2].y};
            Point2f p      = {(1-v)*top.x + v*bottom.x,
                              (1-v)*top.y + v*bottom.y};
            int px = std::clamp((int)p.x, 0, srcW-1);
            int py = std::clamp((int)p.y, 0, srcH-1);
            for (int c = 0; c < 3; ++c)
                dst[(y*dstW+x)*3+c] = src[(py*srcW+px)*3+c];
        }
    }
    // Flip horizontally (in-place)
    for (int y = 0; y < dstH; ++y) {
        for (int x = 0; x < dstW/2; ++x) {
            int l = (y*dstW+x)*3, r = (y*dstW+(dstW-1-x))*3;
            for (int c = 0; c < 3; ++c) std::swap(dst[l+c], dst[r+c]);
        }
    }
}

// ─── Crop gornjeg levog ugla (pointer-based, bez fajla) ──────────────────────
//
// Potpis: void cropTopLeft(const uint8_t* src, int srcW,
//                          uint8_t* dst, int cW, int cH)
// dst mora biti alociran: cW * cH * 3 bajtova.

void cropTopLeft(const uint8_t* src, int srcW,
                 uint8_t* dst, int cW, int cH) {
    for (int y = 0; y < cH; ++y)
        for (int x = 0; x < cW; ++x)
            for (int c = 0; c < 3; ++c)
                dst[(y*cW+x)*3+c] = src[(y*srcW+x)*3+c];
}

// ─── Split simbola u rank/suit (pointer-based) ────────────────────────────────
//
// Potpis:
//   void splitSymbol(const uint8_t* src, int w, int h,
//                    uint8_t* rankBuf, int& rankH,
//                    uint8_t* suitBuf, int& suitH)
// rankBuf i suitBuf moraju biti alocirani na w*h*3 (worst-case).
// Posle poziva rankH i suitH sadrže stvarnu visinu odgovarajućeg isečka.

void splitSymbol(const uint8_t* src, int w, int h,
                 uint8_t* rankBuf, int& rankH,
                 uint8_t* suitBuf, int& suitH) {
    int mid = static_cast<int>(h * 0.60f);
    rankH   = mid;
    suitH   = h - mid;

    // Gornji deo → rank
    for (int y = 0; y < mid; ++y)
        for (int x = 0; x < w; ++x)
            for (int c = 0; c < 3; ++c)
                rankBuf[(y*w+x)*3+c] = src[(y*w+x)*3+c];

    // Donji deo → suit
    for (int y = 0; y < suitH; ++y)
        for (int x = 0; x < w; ++x)
            for (int c = 0; c < 3; ++c)
                suitBuf[(y*w+x)*3+c] = src[((y+mid)*w+x)*3+c];
}

// ─── Stringovi za ispis ───────────────────────────────────────────────────────

static const char* rankName(int r) {
    static const char* names[] = {
        "unknown","two","three","four","five","six","seven",
        "eight","nine","ten","jack","queen","king","ace"
    };
    return (r >= 0 && r <= 13) ? names[r] : "unknown";
}

static const char* suitName(int s) {
    static const char* names[] = {"hearts","diamonds","clubs","spades"};
    return (s >= 0 && s < 4) ? names[s] : "unknown";
}

// ─── Rank matcher ─────────────────────────────────────────────────────────────
//
// Potpis: int rankMatcher(const uint8_t* grayData, int w, int h)
//   grayData – 1-kanalni grayscale (već binarizovan)

int rankMatcher(const uint8_t* grayData, int w, int h) {
    static const struct { const char* file; int rank; } templates[] = {
        {"Card_Imgs/Ranks/2.jpg",     1}, {"Card_Imgs/Ranks/3.jpg",     2},
        {"Card_Imgs/Ranks/4.jpg",     3}, {"Card_Imgs/Ranks/5.jpg",     4},
        {"Card_Imgs/Ranks/6.jpg",     5}, {"Card_Imgs/Ranks/7.jpg",     6},
        {"Card_Imgs/Ranks/8.jpg",     7}, {"Card_Imgs/Ranks/9.jpg",     8},
        {"Card_Imgs/Ranks/0.jpg",     9}, {"Card_Imgs/Ranks/jack.jpg", 10},
        {"Card_Imgs/Ranks/queen.jpg",11}, {"Card_Imgs/Ranks/king.jpg", 12},
        {"Card_Imgs/Ranks/ace.jpg",  13}
    };
    const int NT = 13;

    int bestMatch = -1, minDiff = INT_MAX;

    // Invertuj (crni simboli → beli) direktno u privremeni stack bafer
    // Max rank crop ≈ 33×54 piksela – sigurno ispod 4 KB
    static uint8_t inverted[200 * 200]; // gornja granica za rank crop
    int n = w * h;
    for (int i = 0; i < n; ++i) inverted[i] = 255 - grayData[i];

    // Nađi najveću komponentu
    static Point2f compBuf[200 * 200];
    int compCount = 0;
    findLargestComponent(inverted, w, h, compBuf, compCount);
    if (compCount == 0) return -1;

    float minX=(float)w, maxX=0, minY=(float)h, maxY=0;
    for (int i = 0; i < compCount; ++i) {
        minX = std::min(minX, compBuf[i].x); maxX = std::max(maxX, compBuf[i].x);
        minY = std::min(minY, compBuf[i].y); maxY = std::max(maxY, compBuf[i].y);
    }
    const int pad = 2;
    minX = std::max(0.0f, minX-pad); minY = std::max(0.0f, minY-pad);
    maxX = std::min((float)w-1, maxX+pad); maxY = std::min((float)h-1, maxY+pad);

    int cW = (int)(maxX-minX), cH = (int)(maxY-minY);
    static uint8_t cropped[200 * 200];
    for (int y = 0; y < cH; ++y)
        for (int x = 0; x < cW; ++x)
            cropped[y*cW+x] = inverted[(int)(minY+y)*w + (int)(minX+x)];

    for (int t = 0; t < NT; ++t) {
        int tW, tH, tC;
        uint8_t* tplRaw = stbi_load(templates[t].file, &tW, &tH, &tC, 0);
        if (!tplRaw) continue;

        // Resize cropped → template dimenzije (nearest-neighbor, bez alokacije)
        static uint8_t resized[300 * 300];
        float xR = (float)cW/tW, yR = (float)cH/tH;
        for (int y = 0; y < tH; ++y)
            for (int x = 0; x < tW; ++x)
                resized[y*tW+x] = cropped[(int)(y*yR)*cW + (int)(x*xR)];

        // Binarizuj template u statički bafer
        static uint8_t tplBin[300 * 300];
        binarizeRaw(tplRaw, tplBin, tW, tH, tC);
        stbi_image_free(tplRaw);

        int diff = 0;
        for (int i = 0; i < tW*tH; ++i)
            if (resized[i] != tplBin[i]) ++diff;

        if (diff < minDiff) { minDiff = diff; bestMatch = templates[t].rank; }
    }
    return bestMatch;
}

// ─── Suit matcher ─────────────────────────────────────────────────────────────
//
// Isti obrazac kao rankMatcher.

int matchSuit(const uint8_t* grayData, int w, int h) {
    static const struct { const char* file; int suit; } templates[] = {
        {"Card_Imgs/Suits/hearts.jpg",   0},
        {"Card_Imgs/Suits/diamonds.jpg", 1},
        {"Card_Imgs/Suits/clubs.jpg",    2},
        {"Card_Imgs/Suits/spades.jpg",   3}
    };
    const int NT = 4;

    int bestMatch = -1, minDiff = INT_MAX;

    static uint8_t inverted[200 * 200];
    int n = w * h;
    for (int i = 0; i < n; ++i) inverted[i] = 255 - grayData[i];

    static Point2f compBuf[200 * 200];
    int compCount = 0;
    findLargestComponent(inverted, w, h, compBuf, compCount);
    if (compCount == 0) return -1;

    float minX=(float)w, maxX=0, minY=(float)h, maxY=0;
    for (int i = 0; i < compCount; ++i) {
        minX = std::min(minX, compBuf[i].x); maxX = std::max(maxX, compBuf[i].x);
        minY = std::min(minY, compBuf[i].y); maxY = std::max(maxY, compBuf[i].y);
    }
    const int pad = 2;
    minX = std::max(0.0f, minX-pad); minY = std::max(0.0f, minY-pad);
    maxX = std::min((float)w-1, maxX+pad); maxY = std::min((float)h-1, maxY+pad);

    int cW = (int)(maxX-minX), cH = (int)(maxY-minY);
    static uint8_t cropped[200 * 200];
    for (int y = 0; y < cH; ++y)
        for (int x = 0; x < cW; ++x)
            cropped[y*cW+x] = inverted[(int)(minY+y)*w + (int)(minX+x)];

    for (int t = 0; t < NT; ++t) {
        int tW, tH, tC;
        uint8_t* tplRaw = stbi_load(templates[t].file, &tW, &tH, &tC, 0);
        if (!tplRaw) continue;

        static uint8_t resized[300 * 300];
        float xR = (float)cW/tW, yR = (float)cH/tH;
        for (int y = 0; y < tH; ++y)
            for (int x = 0; x < tW; ++x)
                resized[y*tW+x] = cropped[(int)(y*yR)*cW + (int)(x*xR)];

        static uint8_t tplBin[300 * 300];
        binarizeRaw(tplRaw, tplBin, tW, tH, tC);
        stbi_image_free(tplRaw);

        int diff = 0;
        for (int i = 0; i < tW*tH; ++i)
            if (resized[i] != tplBin[i]) ++diff;

        if (diff < minDiff) { minDiff = diff; bestMatch = templates[t].suit; }
    }
    return bestMatch;
}

// ─── main ─────────────────────────────────────────────────────────────────────

int main() {
    // ── [1] JEDINO čitanje sa diska ──────────────────────────────────────────
    int width, height, channels;
    uint8_t* image = stbi_load("karta.jpeg", &width, &height, &channels, 3);
    if (!image) return 1;

    // ── [2] Grayscale → u zasebni heap bafer (w*h) ───────────────────────────
    // Ne menjamo originalni RGB image jer nam treba za warp.
    static uint8_t grayBuf[4096 * 4096]; // statički, bez new/malloc
    toGrayscale(image, grayBuf, width, height);

    // ── [3] Binarizacija (in-place nad grayBuf) ──────────────────────────────
    static uint8_t binaryBuf[4096 * 4096];
    binarizeTo(grayBuf, binaryBuf, width * height, 120);

    // ── [4] Najveća komponenta (karta) ───────────────────────────────────────
    static Point2f compBuf[4096 * 4096];
    int compCount = 0;
    findLargestComponent(binaryBuf, width, height, compBuf, compCount);
    if (compCount < 100) { stbi_image_free(image); return 1; }

    // ── [5] Uglovi ────────────────────────────────────────────────────────────
    auto corners = findCorners(compBuf, compCount);

    // ── [6] Warp (200×300 RGB) ────────────────────────────────────────────────
    static uint8_t warpedBuf[200 * 300 * 3];
    warpImage(image, width, height, corners, warpedBuf, 200, 300);
    // Originalna RGB slika više nije potrebna
    stbi_image_free(image);

    // ── [7] Crop gornjeg levog ugla (33×90 RGB) ───────────────────────────────
    const int CW = 33, CH = 90;
    static uint8_t cornerBuf[CW * CH * 3];
    cropTopLeft(warpedBuf, 200, cornerBuf, CW, CH);

    // ── [8] Grayscale corner (in-place: RGB → gray u zasebni bafer) ──────────
    static uint8_t grayCorner[CW * CH];
    toGrayscale(cornerBuf, grayCorner, CW, CH);

    // ── [9] Binarizacija corner-a ─────────────────────────────────────────────
    static uint8_t binCorner[CW * CH];
    binarizeTo(grayCorner, binCorner, CW * CH, 100);

    // ── [10] Crop simbola (okvir oko crnih piksela) ───────────────────────────
    float minX=(float)CW, maxX=0, minY=(float)CH, maxY=0;
    bool found = false;
    for (int y = 0; y < CH; ++y) {
        for (int x = 0; x < CW; ++x) {
            if (binCorner[y*CW+x] == 0) { // crni piksel = simbol/broj
                minX = std::min(minX,(float)x); maxX = std::max(maxX,(float)x);
                minY = std::min(minY,(float)y); maxY = std::max(maxY,(float)y);
                found = true;
            }
        }
    }
    if (!found) return 1;

    int symW = (int)(maxX-minX+1), symH = (int)(maxY-minY+1);
    static uint8_t symBuf[CW * CH * 3];
    for (int y = 0; y < symH; ++y)
        for (int x = 0; x < symW; ++x)
            for (int c = 0; c < 3; ++c)
                symBuf[(y*symW+x)*3+c] =
                    cornerBuf[((int)minY+y)*CW*3 + ((int)minX+x)*3+c];

    // ── [11] Split: rank (gornji 60%) i suit (donji 40%) ─────────────────────
    static uint8_t rankRGB[CW * CH * 3];
    static uint8_t suitRGB[CW * CH * 3];
    int rankH = 0, suitH = 0;
    splitSymbol(symBuf, symW, symH, rankRGB, rankH, suitRGB, suitH);

    // ── [12] Grayscale + binarizacija rank i suit isečaka ────────────────────
    static uint8_t rankGray[CW * CH];
    static uint8_t suitGray[CW * CH];
    toGrayscale(rankRGB, rankGray, symW, rankH);
    toGrayscale(suitRGB, suitGray, symW, suitH);
    binarize(rankGray, symW * rankH, 120);
    binarize(suitGray, symW * suitH, 120);

    // ── [13] Matching ─────────────────────────────────────────────────────────
    int rank = rankMatcher(rankGray, symW, rankH);
    int suit = matchSuit (suitGray, symW, suitH);

    // ── [14] JEDINI ispis ─────────────────────────────────────────────────────
    if (rank != -1 && suit != -1)
        std::cout << rankName(rank) << " " << suitName(suit) << "\n";

    return 0;
}
