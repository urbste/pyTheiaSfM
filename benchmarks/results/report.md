AMD Ryzen 7 6800HS Creator Edition, 8 threads, governor `powersave`, images 3200 px, intrinsics fixed, 3 repetition(s), 13 ETH3D scene(s).

## Same features, matches, inliers and intrinsics (mapping only)

Over 13 scene(s): mean AUC (a failure counts as 0), summed median times, largest peak RSS. Times are omitted for a tool that failed a whole scene.

| tool | registered | AUC@1° | AUC@3° | AUC@5° | read s | convert s | two-view s | mapping s | peak RSS MB | failed runs |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 454/454 | 82.8 | 89.6 | 91.4 | 0.13 | 4.58 | 0.83 | 9.08 | 465 | 0/39 |
| pytheia-incremental | 450/454 | 85.7 | 93.2 | 95.0 | 0.14 | 4.60 | 0.82 | 67.08 | 474 | 0/39 |
| colmap-global | 454/454 | 85.4 | 91.8 | 93.3 | 0.62 | 0.78 | – | 149.04 | 1107 | 0/39 |
| colmap-incremental | 448/454 | 85.7 | 92.8 | 94.5 | 0.62 | 0.77 | – | 183.44 | 560 | 0/39 |
| openmvg-global | 450/454 | 85.2 | 92.0 | 93.7 | – | 3.30 | 5.00 | 26.96 | 341 | 1/39 |
| openmvg-incremental | 450/454 | 85.8 | 93.3 | 95.0 | – | 3.27 | 5.00 | 53.07 | 294 | 0/39 |

- COLMAP/GLOMAP use the two-view geometries verified by the COLMAP front end (not timed); the global mapper decomposes relative poses from them.
- pyTheia estimates relative poses again from the shared inliers (column "two-view", part of its mapping time).
- OpenMVG-rs receives the verified inliers as putative matches and verifies them again (column "two-view", part of its mapping time, includes reading).
- All tools build their own tracks. PoSDK is not included (see README).

<details><summary>courtyard</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 38/38 | 91.7 | 97.2 | 98.3 | 0.033 | 3.6 | 34371 | 3.60 | 1.14 (1.08–1.16) | 239 |
| pytheia-incremental | 38/38 | 91.7 | 97.2 | 98.3 | 0.032 | 3.6 | 34373 | 3.60 | 5.96 (5.74–6.20) | 240 |
| colmap-global | 38/38 | 91.5 | 97.2 | 98.3 | 0.033 | 3.6 | 24553 | 4.88 | 14.36 (13.70–15.59) | 605 |
| colmap-incremental | 38/38 | 90.6 | 96.9 | 98.1 | 0.028 | 3.8 | 24840 | 4.85 | 15.37 (15.33–15.88) | 252 |
| openmvg-global | 38/38 | 91.7 | 97.2 | 98.3 | 0.026 | 3.6 | 40159 | 3.53 | 2.59 (2.53–2.61) | 128 |
| openmvg-incremental | 38/38 | 91.9 | 97.3 | 98.4 | 0.026 | 3.4 | 40216 | 3.53 | 4.32 (4.11–4.43) | 118 |

</details>

<details><summary>delivery_area</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 44/44 | 92.9 | 97.6 | 98.6 | 0.040 | 2.5 | 45950 | 3.19 | 0.65 (0.64–0.69) | 293 |
| pytheia-incremental | 44/44 | 92.9 | 97.6 | 98.6 | 0.041 | 2.5 | 45950 | 3.19 | 5.69 (5.67–5.77) | 302 |
| colmap-global | 44/44 | 92.7 | 97.6 | 98.5 | 0.041 | 2.7 | 29162 | 4.19 | 14.38 (14.14–15.16) | 644 |
| colmap-incremental | 44/44 | 92.7 | 97.6 | 98.5 | 0.039 | 2.9 | 29430 | 4.17 | 15.91 (15.79–15.93) | 263 |
| openmvg-global | 44/44 | 93.2 | 97.7 | 98.6 | 0.035 | 2.7 | 52435 | 3.08 | 2.51 (2.50–2.58) | 138 |
| openmvg-incremental | 44/44 | 93.0 | 97.7 | 98.6 | 0.034 | 2.7 | 52434 | 3.08 | 4.97 (4.83–5.00) | 138 |

</details>

<details><summary>electro</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 45/45 | 85.6 | 92.0 | 93.4 | 0.024 | 1.5 | 20559 | 3.32 | 0.64 (0.45–0.65) | 252 |
| pytheia-incremental | 43/45 | 82.8 | 88.2 | 89.4 | 0.024 | 1.4 | 20486 | 3.32 | 3.66 (3.57–3.71) | 255 |
| colmap-global | 45/45 | 87.1 | 92.6 | 93.7 | 0.021 | 1.6 | 17261 | 4.07 | 8.66 (8.39–8.90) | 584 |
| colmap-incremental | 41/45 | 76.3 | 80.6 | 81.4 | 0.030 | 1.5 | 16556 | 4.08 | 8.40 (8.18–8.49) | 227 |
| openmvg-global | 45/45 | 86.4 | 93.3 | 95.4 | 0.031 | 1.6 | 25726 | 3.21 | 1.80 (1.73–1.96) | 99 |
| openmvg-incremental | 45/45 | 86.5 | 92.4 | 93.6 | 0.029 | 1.5 | 25736 | 3.21 | 2.78 (2.75–2.82) | 98 |

</details>

<details><summary>facade</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 76/76 | 90.0 | 96.7 | 98.0 | 0.030 | 3.8 | 62078 | 5.12 | 2.44 (2.22–2.51) | 465 |
| pytheia-incremental | 76/76 | 90.1 | 96.7 | 98.0 | 0.032 | 3.8 | 62088 | 5.12 | 22.66 (22.45–22.83) | 474 |
| colmap-global | 76/76 | 74.9 | 78.9 | 79.7 | 0.036 | 4.2 | 63056 | 6.47 | 57.46 (56.99–59.10) | 1107 |
| colmap-incremental | 76/76 | 89.3 | 96.4 | 97.8 | 0.033 | 4.3 | 65265 | 6.42 | 74.37 (74.20–75.56) | 560 |
| openmvg-global | 76/76 | 90.1 | 96.7 | 98.0 | 0.036 | 4.1 | 81066 | 4.99 | 8.53 (8.44–8.54) | 341 |
| openmvg-incremental | 76/76 | 90.1 | 96.7 | 98.0 | 0.037 | 3.9 | 81513 | 4.99 | 20.72 (20.61–20.90) | 294 |

</details>

<details><summary>kicker</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 31/31 | 87.5 | 92.2 | 94.3 | 0.021 | 0.8 | 17406 | 3.34 | 0.54 (0.52–0.66) | 185 |
| pytheia-incremental | 30/31 | 87.6 | 91.5 | 92.3 | 0.023 | 0.8 | 17400 | 3.34 | 3.18 (3.09–3.20) | 189 |
| colmap-global | 31/31 | 88.7 | 91.9 | 92.6 | 0.029 | 1.0 | 11123 | 4.56 | 5.60 (5.59–5.62) | 514 |
| colmap-incremental | 30/31 | 86.1 | 91.0 | 92.0 | 0.023 | 1.3 | 11764 | 4.44 | 8.55 (8.00–9.48) | 195 |
| openmvg-global | 30/31 | 87.9 | 91.6 | 92.4 | 0.022 | 0.9 | 20447 | 3.24 | 1.38 (1.25–1.73) | 78 |
| openmvg-incremental | 30/31 | 88.2 | 91.7 | 92.4 | 0.025 | 1.0 | 20478 | 3.25 | 2.22 (2.21–2.22) | 84 |

</details>

<details><summary>meadow</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 15/15 | 14.3 | 21.3 | 25.6 | 1.200 | 163.1 | 1543 | 2.33 | 0.09 (0.09–0.09) | 109 |
| pytheia-incremental | 14/15 | 53.8 | 73.2 | 78.1 | 0.085 | 4.9 | 1720 | 2.54 | 0.47 (0.46–0.50) | 111 |
| colmap-global | 15/15 | 67.6 | 79.8 | 82.9 | 0.048 | 3.8 | 779 | 3.45 | 0.46 (0.45–0.49) | 288 |
| colmap-incremental | 14/15 | 65.6 | 78.0 | 81.5 | 0.051 | 5.5 | 735 | 3.44 | 1.23 (1.16–1.37) | 140 |
| openmvg-global (1/3 failed) | 12/15 | 44.9 | 53.1 | 56.7 | 0.112 | 6.8 | 1770 | 2.52 | 0.14 (0.14–0.15) | 82 |
| openmvg-incremental | 15/15 | 69.8 | 88.8 | 93.3 | 0.087 | 5.3 | 2184 | 2.46 | 0.29 (0.29–0.31) | 81 |

</details>

<details><summary>office</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 26/26 | 60.4 | 82.4 | 88.8 | 0.066 | 1.2 | 13288 | 2.75 | 0.33 (0.33–0.35) | 129 |
| pytheia-incremental | 26/26 | 60.6 | 82.4 | 88.8 | 0.066 | 1.2 | 13288 | 2.75 | 1.93 (1.92–1.98) | 134 |
| colmap-global | 26/26 | 61.8 | 82.7 | 88.9 | 0.060 | 1.2 | 6557 | 3.76 | 2.73 (2.51–3.34) | 393 |
| colmap-incremental | 26/26 | 59.9 | 81.8 | 88.2 | 0.078 | 1.2 | 6614 | 3.74 | 3.72 (3.71–4.07) | 158 |
| openmvg-global | 26/26 | 60.1 | 82.1 | 88.4 | 0.073 | 1.1 | 14004 | 2.73 | 0.58 (0.56–0.58) | 83 |
| openmvg-incremental | 26/26 | 60.8 | 82.2 | 88.5 | 0.076 | 1.1 | 14006 | 2.73 | 1.17 (1.16–1.19) | 82 |

</details>

<details><summary>pipes</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 14/14 | 88.2 | 96.1 | 97.6 | 0.198 | 0.7 | 7246 | 2.53 | 0.16 (0.15–0.17) | 114 |
| pytheia-incremental | 14/14 | 88.2 | 96.1 | 97.6 | 0.198 | 0.7 | 7246 | 2.53 | 0.73 (0.72–0.85) | 116 |
| colmap-global | 14/14 | 90.9 | 97.0 | 98.2 | 0.134 | 0.7 | 2719 | 3.66 | 0.93 (0.91–1.03) | 291 |
| colmap-incremental | 14/14 | 89.9 | 96.6 | 98.0 | 0.156 | 0.8 | 2776 | 3.63 | 1.50 (1.47–1.50) | 140 |
| openmvg-global | 14/14 | 87.5 | 95.8 | 97.5 | 0.220 | 0.6 | 7681 | 2.52 | 0.35 (0.29–0.37) | 82 |
| openmvg-incremental | 14/14 | 88.3 | 96.1 | 97.7 | 0.230 | 0.5 | 7686 | 2.52 | 0.54 (0.54–0.57) | 82 |

</details>

<details><summary>playground</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 38/38 | 91.6 | 97.2 | 98.3 | 0.033 | 1.2 | 14050 | 3.17 | 0.32 (0.30–0.32) | 200 |
| pytheia-incremental | 38/38 | 91.7 | 97.2 | 98.3 | 0.033 | 1.2 | 14051 | 3.17 | 2.53 (2.53–2.57) | 202 |
| colmap-global | 38/38 | 91.0 | 97.0 | 98.2 | 0.045 | 1.2 | 9830 | 4.23 | 5.29 (5.29–5.68) | 490 |
| colmap-incremental | 38/38 | 90.7 | 96.9 | 98.1 | 0.046 | 1.3 | 9815 | 4.19 | 6.67 (6.28–11.38) | 197 |
| openmvg-global | 38/38 | 91.5 | 97.1 | 98.3 | 0.036 | 1.3 | 17789 | 3.07 | 1.20 (1.19–1.21) | 82 |
| openmvg-incremental | 38/38 | 91.4 | 97.1 | 98.3 | 0.029 | 1.3 | 17782 | 3.07 | 2.20 (2.19–2.20) | 82 |

</details>

<details><summary>relief</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 31/31 | 94.7 | 98.2 | 98.9 | 0.031 | 0.8 | 35569 | 4.15 | 1.06 (1.02–1.07) | 244 |
| pytheia-incremental | 31/31 | 94.7 | 98.2 | 98.9 | 0.031 | 0.8 | 35570 | 4.15 | 6.94 (6.93–6.95) | 251 |
| colmap-global | 31/31 | 82.5 | 85.7 | 86.4 | 0.027 | 0.7 | 23732 | 5.64 | 15.95 (14.55–16.07) | 654 |
| colmap-incremental | 31/31 | 94.6 | 98.2 | 98.9 | 0.029 | 0.8 | 24200 | 5.62 | 18.43 (18.15–19.04) | 267 |
| openmvg-global | 31/31 | 94.9 | 98.3 | 99.0 | 0.031 | 0.7 | 37765 | 4.08 | 2.43 (2.37–2.49) | 129 |
| openmvg-incremental | 29/31 | 82.4 | 85.7 | 86.3 | 0.028 | 0.9 | 34586 | 4.24 | 4.47 (4.45–4.58) | 116 |

</details>

<details><summary>relief_2</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 31/31 | 94.3 | 98.1 | 98.9 | 0.035 | 0.9 | 40512 | 3.40 | 0.95 (0.92–1.02) | 250 |
| pytheia-incremental | 31/31 | 94.3 | 98.1 | 98.9 | 0.035 | 0.9 | 40506 | 3.40 | 7.54 (7.53–7.77) | 248 |
| colmap-global | 31/31 | 94.7 | 98.2 | 98.9 | 0.023 | 0.9 | 23501 | 4.72 | 12.93 (12.02–12.98) | 593 |
| colmap-incremental | 31/31 | 94.3 | 98.1 | 98.9 | 0.030 | 0.9 | 23637 | 4.70 | 15.56 (15.34–15.61) | 252 |
| openmvg-global | 31/31 | 94.1 | 98.0 | 98.8 | 0.032 | 1.0 | 43017 | 3.36 | 2.54 (2.30–2.55) | 119 |
| openmvg-incremental | 30/31 | 88.1 | 91.7 | 92.4 | 0.026 | 1.0 | 42212 | 3.35 | 4.52 (4.13–4.77) | 117 |

</details>

<details><summary>terrace</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 23/23 | 93.6 | 97.9 | 98.7 | 0.038 | 1.5 | 16202 | 2.96 | 0.25 (0.24–0.26) | 164 |
| pytheia-incremental | 23/23 | 93.7 | 97.9 | 98.7 | 0.038 | 1.6 | 16202 | 2.96 | 1.69 (1.66–1.69) | 170 |
| colmap-global | 23/23 | 93.9 | 98.0 | 98.8 | 0.039 | 1.4 | 8980 | 3.98 | 3.42 (3.21–3.43) | 357 |
| colmap-incremental | 23/23 | 93.3 | 97.8 | 98.7 | 0.042 | 1.5 | 9096 | 3.95 | 4.29 (4.19–4.36) | 175 |
| openmvg-global | 23/23 | 93.3 | 97.8 | 98.7 | 0.037 | 1.7 | 17765 | 2.90 | 0.91 (0.90–0.92) | 81 |
| openmvg-incremental | 23/23 | 93.4 | 97.8 | 98.7 | 0.035 | 1.5 | 17776 | 2.90 | 1.51 (1.50–1.52) | 82 |

</details>

<details><summary>terrains</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 42/42 | 91.9 | 97.2 | 98.3 | 0.036 | 1.0 | 33742 | 2.82 | 0.52 (0.47–0.57) | 255 |
| pytheia-incremental | 42/42 | 91.9 | 97.2 | 98.3 | 0.036 | 1.0 | 33741 | 2.82 | 4.12 (3.98–4.30) | 254 |
| colmap-global | 42/42 | 92.3 | 97.4 | 98.4 | 0.032 | 0.9 | 15813 | 4.04 | 6.87 (6.57–6.90) | 559 |
| colmap-incremental | 42/42 | 91.1 | 97.0 | 98.2 | 0.039 | 1.0 | 15925 | 4.01 | 9.44 (9.28–9.45) | 222 |
| openmvg-global | 42/42 | 91.5 | 97.1 | 98.3 | 0.037 | 1.0 | 35423 | 2.81 | 1.99 (1.61–2.06) | 102 |
| openmvg-incremental | 42/42 | 91.8 | 97.2 | 98.3 | 0.036 | 1.0 | 35418 | 2.80 | 3.36 (3.35–3.39) | 97 |

</details>

