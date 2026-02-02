# LichtFeld-Studio "RealityScan" Extension

Questa estensione mira ad aggiungere il supporto per il formato RealityScan/RealityCapture CSV + PLY a LichtFeld-Studio.
Particolare attenzione è stata data alla conversione in formato transforms.json (compatibile NeRF/NerfStudio) e alla compatibilità del sistema di coordinate (da Y-up a Z-up, axis flipping).


## Formattazione di riferimento del file CSV da importare

| Colonna   | Required | Descrizione                             |
| --------- | -------- | --------------------------------------- |
| `#name`   | Si       | Nome del file immagine                  |
| `x`       | Si       | Posizione X della camera                |
| `y`       | Si       | Posizione Y della camera                |
| `alt`     | Si       | Posizione Z della camera (altitudine)   |
| `heading` | Si       | Rotazione di yaw (gradi)                |
| `pitch`   | Si       | Rotazione di pitch (gradi)              |
| `roll`    | Si       | Rotazione di roll (gradi)               |
| `f`       | Si       | Lunghezza focale (equivalente 35mm)     |
| `px`      | No       | Offset X del punto principale           |
| `py`      | No       | Offset Y del punto principale           |
| `k1-k4`   | No       | Coefficienti di distorsione radiale     |
| `t1-t2`   | No       | Coefficienti di distorsione tangenziale |



## Acknowledgments

- [LichtFeld-Studio](https://github.com/MrNeRF/LichtFeld-Studio) by MrNeRF
- [RealityScan](https://www.capturingreality.com/realityscan) by Epic Games
- [nerfstudio](https://github.com/nerfstudio-project/nerfstudio)
