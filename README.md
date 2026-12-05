# Drift 3D

Bozii drift-i 3D, ki bo C++ va OpenGL navishta shudaast. Baroi Windows.

![Drift 3D](screenshot.png)

## Chī tavr bozī kunem

1. Dar bolo tugmai sabzi **Code**-ro paxsh kuned, bad **Download ZIP**.
2. ZIP-ro kushoed (Extract All).
3. `Drift3D.exe`-ro du bor klik kuned.

Papkai `models` bояд dar pahlui `Drift3D.exe` boshad, dar on modelhoi moshinho hastand.

Agar Windows "Windows protected your PC" nishon dihad, **More info**, bad **Run anyway**-ro paxsh kuned. Ин barnoma imzo nadorad, baroi hamin Windows ogohī medihad.

## Idorakunī

| Tugma | Kor |
|---|---|
| W / ↑ | Gaz |
| S / ↓ | Tormoz / aqib raftan |
| A D / ← → | Rul |
| Space | Tormozi dastī (drift) |
| V | Ivazi moshin (8 moshin) |
| C | Ivazi kamera |
| F | Free drift / trassa |
| R | Az nav sar kardan |
| Esc | Baromadan |

**Drift:** suroatro bардоред, pesh az gardish rulro gardonda Space-ro kutoh paxsh kuned, bad bo gaz va rul moshinro pahluī nigoh doreд. Har qadar drift dartar boshad, zarbkunanda (x1 to x5) kalon meshavad.

## Kompil kardan (ixtiyorī)

Bo MinGW (g++):

```
g++ -std=c++17 -O2 Drift3D.cpp -o Drift3D.exe -mwindows -static -lopengl32 -lglu32 -lgdi32 -lwinmm
```

## Modelho

Modelhoi moshin az [Kenney Car Kit](https://kenney.nl/assets/car-kit) (litsenziyai CC0) giriftа shudaand.
