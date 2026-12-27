AMD Ryzen 7 6800HS Creator Edition, 8 threads, governor `powersave`, images 3200 px, intrinsics fixed, 3 repetition(s), 13 ETH3D scene(s).

## Same features, matches, inliers and intrinsics (mapping only)

Over 13 scene(s): mean AUC (a failure counts as 0), summed median times, largest peak RSS. Times are omitted for a tool that failed a whole scene.

| tool | registered | AUC@1° | AUC@3° | AUC@5° | read s | convert s | two-view s | mapping s | peak RSS MB | failed runs |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 453/454 | 85.5 | 93.2 | 95.3 | 0.12 | 0.50 | 0.98 | 4.84 | 321 | 0/39 |
| pytheia-incremental | 452/454 | 86.6 | 94.4 | 96.2 | 0.14 | 0.51 | 0.98 | 9.08 | 320 | 0/39 |
| colmap-global | 454/454 | 85.4 | 91.8 | 93.3 | 0.63 | 0.82 | – | 150.14 | 1107 | 0/39 |
| colmap-incremental | 448/454 | 85.7 | 92.8 | 94.5 | 0.62 | 0.86 | – | 185.00 | 562 | 0/39 |
| openmvg-global | 450/454 | 85.2 | 92.0 | 93.7 | – | 3.34 | 4.98 | 26.85 | 341 | 1/39 |
| openmvg-incremental | 450/454 | 85.8 | 93.3 | 95.0 | – | 3.29 | 5.00 | 53.44 | 294 | 0/39 |

- COLMAP/GLOMAP use the two-view geometries verified by the COLMAP front end (not timed); the global mapper decomposes relative poses from them.
- pyTheia estimates relative poses again from the shared inliers (column "two-view", part of its mapping time).
- OpenMVG-rs receives the verified inliers as putative matches and verifies them again (column "two-view", part of its mapping time, includes reading).
- All tools build their own tracks. PoSDK is not included (see README).

<details><summary>courtyard</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 38/38 | 91.8 | 97.3 | 98.4 | 0.033 | 3.5 | 34371 | 3.60 | 0.59 (0.58–0.62) | 163 |
| pytheia-incremental | 38/38 | 91.7 | 97.2 | 98.3 | 0.033 | 3.6 | 34372 | 3.60 | 0.86 (0.86–0.87) | 165 |
| colmap-global | 38/38 | 91.5 | 97.2 | 98.3 | 0.033 | 3.5 | 24553 | 4.88 | 14.74 (14.26–15.54) | 609 |
| colmap-incremental | 38/38 | 90.6 | 96.9 | 98.1 | 0.029 | 3.8 | 24841 | 4.85 | 15.56 (15.37–15.94) | 252 |
| openmvg-global | 38/38 | 91.7 | 97.2 | 98.3 | 0.026 | 3.6 | 40159 | 3.53 | 2.61 (2.52–2.65) | 129 |
| openmvg-incremental | 38/38 | 91.9 | 97.3 | 98.4 | 0.026 | 3.4 | 40216 | 3.53 | 4.37 (4.15–4.40) | 121 |

</details>

<details><summary>delivery_area</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 44/44 | 92.9 | 97.6 | 98.6 | 0.040 | 2.5 | 45954 | 3.19 | 0.42 (0.42–0.46) | 173 |
| pytheia-incremental | 44/44 | 92.9 | 97.6 | 98.6 | 0.039 | 2.6 | 45958 | 3.19 | 0.80 (0.80–0.81) | 176 |
| colmap-global | 44/44 | 92.7 | 97.6 | 98.5 | 0.041 | 2.7 | 29162 | 4.19 | 14.30 (13.86–15.18) | 666 |
| colmap-incremental | 44/44 | 92.7 | 97.6 | 98.5 | 0.039 | 2.9 | 29430 | 4.17 | 15.92 (15.81–16.31) | 262 |
| openmvg-global | 44/44 | 93.2 | 97.7 | 98.6 | 0.035 | 2.7 | 52435 | 3.08 | 2.51 (2.48–2.56) | 141 |
| openmvg-incremental | 44/44 | 93.0 | 97.7 | 98.6 | 0.034 | 2.7 | 52434 | 3.08 | 5.02 (4.88–5.10) | 134 |

</details>

<details><summary>electro</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 44/45 | 85.3 | 91.9 | 93.3 | 0.024 | 1.5 | 20569 | 3.32 | 0.25 (0.25–0.26) | 143 |
| pytheia-incremental | 44/45 | 86.1 | 92.2 | 93.5 | 0.025 | 1.4 | 20612 | 3.32 | 0.52 (0.48–0.52) | 144 |
| colmap-global | 45/45 | 87.1 | 92.6 | 93.7 | 0.021 | 1.6 | 17261 | 4.07 | 8.57 (8.49–8.61) | 573 |
| colmap-incremental | 41/45 | 76.4 | 80.6 | 81.4 | 0.030 | 1.5 | 16556 | 4.08 | 8.43 (8.30–8.64) | 226 |
| openmvg-global | 45/45 | 86.4 | 93.3 | 95.4 | 0.031 | 1.6 | 25726 | 3.21 | 1.76 (1.73–1.97) | 99 |
| openmvg-incremental | 45/45 | 86.5 | 92.4 | 93.6 | 0.029 | 1.5 | 25736 | 3.21 | 2.78 (2.73–2.79) | 98 |

</details>

<details><summary>facade</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 76/76 | 90.1 | 96.7 | 98.0 | 0.031 | 3.8 | 62044 | 5.12 | 1.61 (1.59–1.65) | 321 |
| pytheia-incremental | 76/76 | 90.1 | 96.7 | 98.0 | 0.032 | 3.8 | 62086 | 5.12 | 3.30 (3.24–3.33) | 320 |
| colmap-global | 76/76 | 74.9 | 78.9 | 79.7 | 0.036 | 4.2 | 63053 | 6.47 | 59.08 (50.17–61.10) | 1107 |
| colmap-incremental | 76/76 | 89.3 | 96.4 | 97.8 | 0.033 | 4.3 | 65262 | 6.42 | 75.24 (74.66–75.43) | 562 |
| openmvg-global | 76/76 | 90.1 | 96.7 | 98.0 | 0.036 | 4.1 | 81066 | 4.99 | 8.54 (8.47–8.61) | 341 |
| openmvg-incremental | 76/76 | 90.1 | 96.7 | 98.0 | 0.037 | 3.9 | 81513 | 4.99 | 20.83 (20.76–20.97) | 294 |

</details>

<details><summary>kicker</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 31/31 | 87.3 | 91.9 | 94.1 | 0.021 | 0.8 | 17398 | 3.34 | 0.25 (0.24–0.26) | 119 |
| pytheia-incremental | 30/31 | 87.4 | 91.5 | 92.3 | 0.022 | 0.8 | 17398 | 3.34 | 0.43 (0.42–0.43) | 120 |
| colmap-global | 31/31 | 88.7 | 91.9 | 92.6 | 0.029 | 1.0 | 11123 | 4.56 | 5.61 (5.60–5.68) | 514 |
| colmap-incremental | 30/31 | 86.1 | 91.0 | 92.0 | 0.023 | 1.3 | 11761 | 4.44 | 8.57 (8.11–8.65) | 198 |
| openmvg-global | 30/31 | 87.9 | 91.6 | 92.4 | 0.022 | 0.9 | 20447 | 3.24 | 1.37 (1.25–1.74) | 78 |
| openmvg-incremental | 30/31 | 88.2 | 91.7 | 92.4 | 0.025 | 1.0 | 20478 | 3.25 | 2.24 (2.22–2.27) | 84 |

</details>

<details><summary>meadow</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 15/15 | 50.3 | 69.9 | 77.4 | 0.039 | 6.8 | 1622 | 2.50 | 0.06 (0.06–0.07) | 81 |
| pytheia-incremental | 15/15 | 62.9 | 85.2 | 90.6 | 0.093 | 7.0 | 1723 | 2.54 | 0.07 (0.07–0.07) | 79 |
| colmap-global | 15/15 | 67.6 | 79.8 | 82.9 | 0.048 | 3.8 | 779 | 3.45 | 0.47 (0.46–0.50) | 288 |
| colmap-incremental | 14/15 | 65.6 | 78.0 | 81.5 | 0.051 | 5.5 | 735 | 3.44 | 1.21 (1.15–1.38) | 140 |
| openmvg-global (1/3 failed) | 12/15 | 44.9 | 53.1 | 56.7 | 0.112 | 6.8 | 1770 | 2.52 | 0.14 (0.13–0.15) | 82 |
| openmvg-incremental | 15/15 | 69.8 | 88.8 | 93.3 | 0.087 | 5.3 | 2184 | 2.46 | 0.30 (0.29–0.31) | 81 |

</details>

<details><summary>office</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 26/26 | 59.7 | 82.2 | 88.7 | 0.068 | 1.2 | 13262 | 2.75 | 0.13 (0.13–0.14) | 99 |
| pytheia-incremental | 26/26 | 60.5 | 82.4 | 88.8 | 0.066 | 1.2 | 13287 | 2.75 | 0.21 (0.20–0.21) | 102 |
| colmap-global | 26/26 | 61.8 | 82.7 | 88.9 | 0.060 | 1.2 | 6557 | 3.76 | 2.69 (2.54–3.36) | 391 |
| colmap-incremental | 26/26 | 59.9 | 81.9 | 88.3 | 0.078 | 1.2 | 6614 | 3.74 | 3.67 (3.63–3.73) | 158 |
| openmvg-global | 26/26 | 60.1 | 82.1 | 88.4 | 0.073 | 1.1 | 14004 | 2.73 | 0.59 (0.57–0.59) | 83 |
| openmvg-incremental | 26/26 | 60.8 | 82.2 | 88.5 | 0.076 | 1.1 | 14006 | 2.73 | 1.18 (1.15–1.19) | 82 |

</details>

<details><summary>pipes</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 14/14 | 88.2 | 96.1 | 97.6 | 0.198 | 0.7 | 7246 | 2.53 | 0.06 (0.06–0.07) | 87 |
| pytheia-incremental | 14/14 | 88.2 | 96.1 | 97.6 | 0.198 | 0.7 | 7244 | 2.53 | 0.10 (0.09–0.11) | 88 |
| colmap-global | 14/14 | 90.9 | 97.0 | 98.2 | 0.134 | 0.7 | 2719 | 3.66 | 0.97 (0.93–1.05) | 291 |
| colmap-incremental | 14/14 | 89.8 | 96.6 | 98.0 | 0.155 | 0.9 | 2776 | 3.63 | 1.50 (1.49–1.54) | 142 |
| openmvg-global | 14/14 | 87.5 | 95.8 | 97.5 | 0.220 | 0.6 | 7681 | 2.52 | 0.35 (0.30–0.35) | 82 |
| openmvg-incremental | 14/14 | 88.3 | 96.1 | 97.7 | 0.230 | 0.5 | 7686 | 2.52 | 0.55 (0.53–0.56) | 82 |

</details>

<details><summary>playground</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 38/38 | 91.7 | 97.2 | 98.3 | 0.033 | 1.1 | 14044 | 3.17 | 0.18 (0.18–0.20) | 122 |
| pytheia-incremental | 38/38 | 91.7 | 97.2 | 98.3 | 0.033 | 1.2 | 14052 | 3.17 | 0.34 (0.33–0.34) | 123 |
| colmap-global | 38/38 | 91.0 | 97.0 | 98.2 | 0.045 | 1.2 | 9830 | 4.23 | 5.27 (5.19–5.77) | 471 |
| colmap-incremental | 38/38 | 90.5 | 96.8 | 98.1 | 0.051 | 1.2 | 9816 | 4.19 | 6.74 (6.67–8.10) | 195 |
| openmvg-global | 38/38 | 91.5 | 97.1 | 98.3 | 0.036 | 1.3 | 17789 | 3.07 | 1.21 (1.21–1.22) | 82 |
| openmvg-incremental | 38/38 | 91.4 | 97.1 | 98.3 | 0.029 | 1.3 | 17782 | 3.07 | 2.21 (2.20–2.22) | 82 |

</details>

<details><summary>relief</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 31/31 | 94.7 | 98.2 | 98.9 | 0.031 | 0.8 | 35569 | 4.15 | 0.39 (0.38–0.42) | 175 |
| pytheia-incremental | 31/31 | 94.7 | 98.2 | 98.9 | 0.031 | 0.8 | 35569 | 4.15 | 0.84 (0.84–0.84) | 178 |
| colmap-global | 31/31 | 82.5 | 85.7 | 86.4 | 0.027 | 0.7 | 23732 | 5.64 | 15.66 (14.39–16.39) | 651 |
| colmap-incremental | 31/31 | 94.6 | 98.2 | 98.9 | 0.029 | 0.8 | 24200 | 5.62 | 18.61 (18.47–18.76) | 267 |
| openmvg-global | 31/31 | 94.9 | 98.3 | 99.0 | 0.031 | 0.7 | 37765 | 4.08 | 2.43 (2.37–2.51) | 128 |
| openmvg-incremental | 29/31 | 82.4 | 85.7 | 86.3 | 0.028 | 0.9 | 34586 | 4.24 | 4.50 (4.49–4.50) | 113 |

</details>

<details><summary>relief_2</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 31/31 | 94.3 | 98.1 | 98.9 | 0.035 | 0.9 | 40505 | 3.40 | 0.43 (0.43–0.50) | 171 |
| pytheia-incremental | 31/31 | 94.3 | 98.1 | 98.9 | 0.035 | 0.9 | 40505 | 3.40 | 0.76 (0.75–0.76) | 173 |
| colmap-global | 31/31 | 94.7 | 98.2 | 98.9 | 0.023 | 0.9 | 23501 | 4.72 | 12.57 (12.15–12.80) | 613 |
| colmap-incremental | 31/31 | 94.3 | 98.1 | 98.9 | 0.030 | 0.9 | 23637 | 4.70 | 15.76 (15.46–15.87) | 251 |
| openmvg-global | 31/31 | 94.1 | 98.0 | 98.8 | 0.032 | 1.0 | 43017 | 3.36 | 2.51 (2.32–2.60) | 126 |
| openmvg-incremental | 30/31 | 88.1 | 91.7 | 92.4 | 0.026 | 1.0 | 42212 | 3.35 | 4.55 (4.16–4.79) | 117 |

</details>

<details><summary>terrace</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 23/23 | 93.7 | 97.9 | 98.7 | 0.038 | 1.6 | 16202 | 2.96 | 0.14 (0.14–0.14) | 109 |
| pytheia-incremental | 23/23 | 93.7 | 97.9 | 98.7 | 0.038 | 1.6 | 16201 | 2.96 | 0.27 (0.25–0.27) | 110 |
| colmap-global | 23/23 | 93.9 | 98.0 | 98.8 | 0.039 | 1.4 | 8980 | 3.98 | 3.39 (3.20–3.44) | 376 |
| colmap-incremental | 23/23 | 93.3 | 97.8 | 98.7 | 0.042 | 1.5 | 9096 | 3.95 | 4.37 (4.24–4.38) | 176 |
| openmvg-global | 23/23 | 93.3 | 97.8 | 98.7 | 0.037 | 1.7 | 17765 | 2.90 | 0.93 (0.90–0.94) | 81 |
| openmvg-incremental | 23/23 | 93.4 | 97.8 | 98.7 | 0.035 | 1.5 | 17776 | 2.90 | 1.54 (1.54–1.55) | 82 |

</details>

<details><summary>terrains</summary>

| tool | registered | AUC@1° | AUC@3° | AUC@5° | med. rot. ° | med. centre mm | points | track len. | mapping s (min–max) | peak RSS MB |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| pytheia-global | 42/42 | 91.9 | 97.2 | 98.3 | 0.036 | 1.0 | 33742 | 2.82 | 0.31 (0.31–0.34) | 140 |
| pytheia-incremental | 42/42 | 91.9 | 97.2 | 98.3 | 0.036 | 1.0 | 33739 | 2.82 | 0.59 (0.58–0.59) | 144 |
| colmap-global | 42/42 | 92.3 | 97.4 | 98.4 | 0.032 | 0.9 | 15813 | 4.04 | 6.83 (6.48–6.90) | 539 |
| colmap-incremental | 42/42 | 91.1 | 97.0 | 98.2 | 0.039 | 1.0 | 15923 | 4.01 | 9.41 (9.38–9.59) | 221 |
| openmvg-global | 42/42 | 91.5 | 97.1 | 98.3 | 0.037 | 1.0 | 35423 | 2.81 | 1.90 (1.63–2.01) | 105 |
| openmvg-incremental | 42/42 | 91.8 | 97.2 | 98.3 | 0.036 | 1.0 | 35418 | 2.80 | 3.37 (3.36–3.38) | 100 |

</details>

