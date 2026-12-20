## Global (G5, 10 pasang)

| Metode | Run | Berhasil | J median | J IQR | Panjang median (m) | t_search median (s) | t_PSO median (s) | t_global median (s) | t_global p95 (s) | Fail-safe | Ekspansi median |
|---|---|---|---|---|---|---|---|---|---|---|---|
| B0 | 10 | 10/10 | 0,625 | 0,616–0,632 | 103,0 | 0,23 | 0,0 | 1,7 | 3,0 | 0 | 270 |
| B3 | 30 | 30/30 | 0,202 | 0,200–0,204 | 101,6 | 0,23 | 10,4 | 13,2 | 26,2 | 0 | 270 |
| P | 30 | 30/30 | 0,202 | 0,201–0,204 | 101,6 | 0,19 | 18,6 | 20,6 | 40,7 | 0 | 270 |

Penurunan J metode P terhadap B0 per rute: rata-rata 67,3%, rentang 65,1–69,3%.

## Perencanaan ulang lokal

| Uji | Instans | OK | HOLD | t_rep median (s) | t_rep p95 (s) | t_rep maks (s) | p95 ≤ t_bud 1 s |
|---|---|---|---|---|---|---|---|
| jalan lurus RP0 | 15 | 15/15 | 0 | 0,234 | 0,366 | 0,386 | ya |
| jalan lurus RP1 | 15 | 15/15 | 0 | 0,882 | 1,106 | 1,284 | tidak |
| jalan lurus RP2 | 15 | 15/15 | 0 | 0,785 | 0,856 | 0,858 | ya |
| kampus RP2 | 15 | 14/15 | 1 | 0,714 | 1,689 | 3,008 | tidak |
