# Projekat3 – Algoritam za Prepoznavanje Igraćih Karata

Ovaj projekat predstavlja sistem za računarsku obradu slike i automatsko prepoznavanje igraćih karata (broja/znaka i boje) primjenom tehnika konverzije u sivu skalu, binarizacije, BFS pretrage povezanih komponenti, perspektivnog izravnavanja (warp) i korelacijskog poređenja sa šablonima (template matching).

---

## 📁 Struktura Projekta

Projekat je podeljen u dvije glavne cjeline: **`dev/`** (produkciono i funkcionalno okruženje) i **`tutorial/`** (edukativni materijali i debug alatke).

```text
Projekat3/
│
├── dev/                        # Produkciono i funkcionalno okruženje
│   ├── main.cpp                # Glavni ulazni program
│   ├── card_algo.hpp           # Glavna logika i algoritam obrade
│   ├── Card_Imgs/              # Šabloni za prepoznavanje (Ranks/ i Suits/)
│   ├── tests/                  # Skup od 15 test slika
│   ├── tests1/                 # Dodatni skup test slika
│   ├── run_tests.sh            # Skripta za testiranje tačnosti
│   ├── stb_image.h             # STB biblioteka za učitavanje slika
│   ├── stb_image_write.h       # STB biblioteka za snimanje slika
│   └── stb-master/             # Prateći STB resursi
│
└── tutorial/                   # Edukativni resursi i okruženje sa checkpoint-ima
    ├── main.cpp                # Izvorna verzija sa ugrađenim checkpoint-ima
    ├── card_algo.hpp           # Algoritam prilagođen generisanju međukoraka
    ├── dev_guide.pdf           # Detaljna dokumentacija i tehničko uputstvo
    ├── debug_steps/            # Folder u kom se čuvaju generisani međukoraci
    ├── Card_Imgs/              # Šabloni za prepoznavanje
    ├── karta.jpeg              # Testna slika za demo rad
    ├── stb_image.h             # STB biblioteka za učitavanje slika
    ├── stb_image_write.h       # STB biblioteka za snimanje slika
    └── stb-master/             # Prateći STB resursi
```

---

## 🚀 Uputstvo za Pokretanje (`dev` okruženje)

Sva izvođenja i testiranja vrše se unutar `dev` foldera.

### 1. Pozicioniranje u direktorijum
```bash
cd dev
```

### 2. Kompajliranje koda
Kod se prevodi pomoću C++17 standarda uz `-O2` nivo optimizacije:
```bash
g++ -std=c++17 -O2 main.cpp -o card
```

### 3. Pokretanje nad pojedinačnom slikom
Nakon uspešnog prevođenja, izvršni fajl `card` se pokreće prosleđivanjem putanje do željene slike kao argumenta:
```bash
./card karta.jpeg
```

*Primer za sliku iz test foldera:*
```bash
./card tests/ace_spades.jpeg
```

---

## 🧪 Automatsko Testiranje (`run_tests.sh`)

Testna skripta pokreće algoritam nad svim slikama u `tests/` folderu, upoređuje dobijeni izlaz sa očekivanim rezultatom iz imena fajla i izračunava procenat tačnosti.

### Preduslovi za testiranje:
1. U `dev` folderu mora postojati direktorijum `tests/` sa test slikama.
2. Program mora biti prethodno kompajliran pod imenom **`card`**.

### Pokretanje testova:
Dodelite dozvolu za izvršavanje skripti (potrebno uraditi samo jednom):
```bash
chmod +x run_tests.sh
```

Pokrenite testiranje prosleđivanjem naziva test foldera:
```bash
./run_tests.sh tests
```

---

## 📚 Edukativni Materijali (`tutorial` okruženje)

Folder `tutorial` je namenjen za detaljno razumevanje rada samog algoritma:

* **Checkpoint-i (`debug_steps/`):** Kod u `tutorial` folderu automatski snima međurezultate na disk (grayscale, binarizacija, warp, crop) u `debug_steps/` direktorijum, što omogućava vizuelni uvid u svaku fazu obrade slike.
* **Propratna dokumentacija (`dev_guide.pdf`):** Unutar PDF fajla nalazi se detaljna analiza algoritma, objašnjenja funkcija i teorijska osnova obrade slike, što je idealno za odbranu projekta i analizu za hardversku akceleraciju.