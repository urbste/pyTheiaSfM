# Bundle adjustment benchmarks on a phone

Tools for measuring the native bundle adjusters on ARM64 (and x86-64).

| File | What it does |
| --- | --- |
| `projection_bench.cc` | Time per observation of the SIMD projection kernels against the scalar code. |
| `ba_phone_bench.cc` | Synthetic scenes for every camera model and adjuster; prints times, costs and a hash of the result. |
| `sfm_replay.cc` | A whole SfM pipeline on the observations of a video reconstruction, with the time of every stage. |
| `build.sh` | Compiles one of the programs against the libraries of a CMake build folder. |
| `phone_run.sh` | One run on a phone over adb, under a lock, waiting while the phone is throttled. |
| `phone_series.sh` | Series with the SIMD kernels on and off, alternating. |
| `summarize.py` | Medians of a log of `phone_series.sh`. |

The kernels of the bundle adjusters are switched off by the environment variable
`THEIA_DISABLE_NEON_BA=1` on ARM64 and `THEIA_DISABLE_AVX2_BA=1` on x86-64,
read once per process. On and off can therefore be compared with one binary.

For Android, configure a build folder with the NDK toolchain file
(`arm64-v8a`), build the program with `build.sh`, strip it and push it to the
folder given by `PHONE_DIR`. Pin the runs to the large cores with `taskset`;
on a phone with one X4 and five A720 cores the mask `3f0` was used. Link time
optimization needs several GB of memory per link.

Logs go to `results/`, which git ignores. Do not commit the data of real
recordings or logs made from them.
