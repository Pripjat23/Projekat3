// main.cpp
//
// "Testbench" strana: čita sliku i šablone sa diska, snima međurezultate
// (checkpoint-e), mjeri vrijeme po fazama i ispisuje rezultat.
// Sav algoritam je u card_algo.hpp.
//
// Prevođenje:   g++ -std=c++17 -O2 main.cpp -o card
// (potrebni su stb_image.h i stb_image_write.h u istom folderu)
//
// Pokretanje:
//   ./card                      -> obrađuje karta.jpeg, snima debug_steps/*.png
//   ./card a.jpg b.jpg ...      -> više slika; debug ide u debug_steps/<ime_slike>/
//   CARD_VERBOSE=1 ./card x.jpg -> dodatno ispisuje score-ove (manje = bolje)
//   CARD_DEBUG=0   ./card x.jpg -> NE snima debug slike
//   CARD_PROFILE=1 ./card x.jpg -> profil: prosjek vremena po fazama (10 ponavljanja)
//
// Šabloni se očekuju u: Card_Imgs/Ranks/*.jpg i Card_Imgs/Suits/*.jpg
//
// Zašto PNG a ne JPG za debug? JPG je "lossy" – oko ivica binarnih slika pravi
// sive artefakte pa ne bi vidio tačno ono što algoritam vidi. PNG je bez gubitaka.
// (Ako baš želiš JPG: zamijeni stbi_write_png sa stbi_write_jpg(path,w,h,ch,data,95).)

#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"

#include "card_algo.hpp"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;

// ─── Učitavanje šablona (jednom, na početku) ─────────────────────────────────

static bool loadTemplate(const char* path, int id, Template& t) {
    int w, h, ch;
    uint8_t* raw = stbi_load(path, &w, &h, &ch, 0);
    if (!raw) {
        std::fprintf(stderr, "Ne mogu da ucitam sablon: %s\n", path);
        return false;
    }
    if (w * h > TPL_MAX) {
        std::fprintf(stderr, "Sablon je prevelik (%dx%d): %s\n", w, h, path);
        stbi_image_free(raw);
        return false;
    }
    t.id = id;
    t.w = w;
    t.h = h;
    binarizeRaw(raw, t.bin, w, h, ch);
    stbi_image_free(raw);
    return true;
}

static bool loadTemplates(const char* dir, TemplateSet& set) {
    // redoslijed odgovara id-evima 1..13 (two..ace); "0" je desetka (vidi matchSymbol)
    static const char* rankFiles[NUM_RANKS] = {
        "2", "3", "4", "5", "6", "7", "8", "9", "0", "jack", "queen", "king", "ace"};
    static const char* suitFiles[NUM_SUITS] = {"hearts", "diamonds", "clubs", "spades"};

    char path[512];
    for (int i = 0; i < NUM_RANKS; ++i) {
        std::snprintf(path, sizeof(path), "%s/Ranks/%s.jpg", dir, rankFiles[i]);
        if (!loadTemplate(path, i + 1, set.ranks[i])) return false;
    }
    for (int i = 0; i < NUM_SUITS; ++i) {
        std::snprintf(path, sizeof(path), "%s/Suits/%s.jpg", dir, suitFiles[i]);
        if (!loadTemplate(path, i, set.suits[i])) return false;
    }
    return true;
}

// ─── Debug kontekst: snimanje slika + štoperica po fazama ────────────────────

struct DebugCtx {
    bool        saveImages = false;
    std::string dir;                 // folder za debug slike

    struct Stage { std::string name; double ms = 0.0; };
    std::vector<Stage> stages;       // redoslijed faza = redoslijed prvog javljanja
    Clock::time_point last;          // trenutak zadnje oznake
};

static double toMs(Clock::duration d) {
    return std::chrono::duration<double, std::milli>(d).count();
}

// Poziva se iz algoritma sa međurezultatom. Sitne slike (ugao, simboli) se
// uvećaju nearest-neighbor-om da bi se nešto vidjelo. Vrijeme snimanja se NE
// računa u profil (štoperica se "pauzira").
static void onImage(const char* name, const uint8_t* data, int w, int h, int ch, void* user) {
    auto* c = static_cast<DebugCtx*>(user);
    if (!c->saveImages) return;
    const auto t0 = Clock::now();

    const int s = std::max(1, 300 / std::max(w, h));
    std::vector<uint8_t> up;
    const uint8_t* out = data;
    int ow = w, oh = h;
    if (s > 1) {
        ow = w * s; oh = h * s;
        up.resize((size_t)ow * oh * ch);
        for (int y = 0; y < oh; ++y)
            for (int x = 0; x < ow; ++x)
                for (int k = 0; k < ch; ++k)
                    up[((size_t)y * ow + x) * ch + k] = data[((y / s) * w + (x / s)) * ch + k];
        out = up.data();
    }

    const std::string path = c->dir + "/" + name + ".png";
    if (!stbi_write_png(path.c_str(), ow, oh, ch, out, ow * ch))
        std::fprintf(stderr, "Ne mogu da snimim %s\n", path.c_str());

    c->last += Clock::now() - t0;   // pauza štoperice
}

// Poziva se na kraju svake faze: dodaje proteklo vrijeme toj fazi.
static void onMark(const char* stage, void* user) {
    auto* c = static_cast<DebugCtx*>(user);
    const auto now = Clock::now();
    const double ms = toMs(now - c->last);
    c->last = now;

    for (auto& s : c->stages)
        if (s.name == stage) { s.ms += ms; return; }
    c->stages.push_back({stage, ms});
}

// Profil: 1 zagrijavanje (page-fault-ovi velikih statičkih bafera) + N mjerenja.
static void runProfile(const uint8_t* image, int w, int h, const TemplateSet& tpl) {
    const int N = 10;
    CardResult res;
    recognizeCard(image, w, h, tpl, res);   // zagrijavanje, bez kuka

    DebugCtx ctx;                            // saveImages = false
    DebugHooks hooks;
    hooks.mark = onMark;
    hooks.image = nullptr;
    hooks.user = &ctx;

    const auto tAll = Clock::now();
    for (int i = 0; i < N; ++i) {
        ctx.last = Clock::now();
        recognizeCard(image, w, h, tpl, res, &hooks);
    }
    const double totalMs = toMs(Clock::now() - tAll) / N;

    double sum = 0;
    for (auto& s : ctx.stages) sum += s.ms / N;

    std::printf("\nProfil (%dx%d, prosjek od %d ponavljanja):\n", w, h, N);
    std::printf("  %-44s %9s %7s\n", "faza", "ms", "udio");
    for (auto& s : ctx.stages) {
        const double ms = s.ms / N;
        const int bars = (int)(40.0 * ms / (sum > 0 ? sum : 1));
        std::printf("  %-44s %9.3f %6.1f%%  %s\n", s.name.c_str(), ms,
                    100.0 * ms / (sum > 0 ? sum : 1), std::string(bars, '#').c_str());
    }
    std::printf("  %-44s %9.3f\n", "UKUPNO (recognizeCard)", totalMs);
    std::printf("  (ucitavanje JPEG-a sa diska nije uracunato – to nije dio algoritma)\n");
}

// ─── main ────────────────────────────────────────────────────────────────────

int main(int argc, char** argv) {
    static TemplateSet templates;
    if (!loadTemplates("Card_Imgs", templates)) return 2;

    const char* envDbg = std::getenv("CARD_DEBUG");
    const bool profile = std::getenv("CARD_PROFILE") != nullptr;
    const bool dump    = !profile && !(envDbg && std::strcmp(envDbg, "0") == 0);

    const int nImages = (argc > 1) ? argc - 1 : 1;
    int failures = 0;

    for (int i = 0; i < nImages; ++i) {
        const char* path = (argc > 1) ? argv[i + 1] : "karta.jpeg";

        int w, h, ch;
        uint8_t* image = stbi_load(path, &w, &h, &ch, 3); // uvijek RGB
        if (!image) {
            std::fprintf(stderr, "%s: ne mogu da ucitam sliku\n", path);
            ++failures;
            continue;
        }

        if (profile) {
            runProfile(image, w, h, templates);
            stbi_image_free(image);
            continue;
        }

        // folder za debug slike: jedna slika -> debug_steps/, više -> debug_steps/<ime>/
        DebugCtx ctx;
        ctx.saveImages = dump;
        ctx.dir = "debug_steps";
        if (nImages > 1) ctx.dir += "/" + fs::path(path).stem().string();
        if (dump) fs::create_directories(ctx.dir);

        DebugHooks hooks;
        hooks.image = onImage;
        hooks.user = &ctx;

        CardResult res;
        Status st = recognizeCard(image, w, h, templates, res, dump ? &hooks : nullptr);
        stbi_image_free(image);

        if (st != OK) {
            std::fprintf(stderr, "%s: %s\n", path, statusText(st));
            if (dump) std::fprintf(stderr, "  (debug slike do mjesta greske su u %s/)\n", ctx.dir.c_str());
            ++failures;
            continue;
        }

        if (nImages > 1) std::printf("%s: ", path);
        std::printf("%s %s", rankName(res.rank), suitName(res.suit));
        if (std::getenv("CARD_VERBOSE"))
            std::printf("   (rank score %.3f, suit score %.3f)", res.rankScore, res.suitScore);
        std::printf("\n");
        if (dump) std::printf("  debug slike: %s/\n", ctx.dir.c_str());
    }
    return failures ? 1 : 0;
}
