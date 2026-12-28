# LS-IMP

## Build

From the `LS-IMP` directory on Linux, use GNU Make, a C++17 compiler, and the Boost headers.

```bash
make LS-IMP
```

## Run

```bash
./build/LS-IMP 13001.mps output 60
```

Replace `13001.mps` with the path to your MPS file. Results are saved in `output/`. The last argument sets the time limit in seconds.

By default, LS-IMP uses `dynamic_resume` with 32 threads and a solution pool of size 100.
