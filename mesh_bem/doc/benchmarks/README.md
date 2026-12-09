# Benchmarks

Scaling study of the 3D eddy current solver: conducting sphere (radius a, a/δ = 10) in a uniform
field, icosphere levels 1–5, full BEM (E–ψ formulation) and surface impedance BC (SIBC), dense LU
and H-matrix + GMRES, 1–4 threads. Driver: `mesh_bem/src/scaling_study/run_study.py`, raw data:
`scaling.csv` (last run of a configuration wins in the plots), the state before the profiling fixes
in `scaling_before_profiling_fixes.csv`. Measured in a 4-core cloud container (noisy; to be
repeated on a Ryzen 9 3950X).

![time and memory](scaling_time_memory.png)
![accuracy](scaling_accuracy.png)
![threads](scaling_threads.png)

## Profiling fixes (H-matrix path)

Profile with `MESH_BEM_PROFILE=1 ./build/nob/release/mesh_bem_scaling_study full hmatrix 4` (time and peak RSS
per step).

| H-matrix + GMRES, 4 threads | before | after |
|---|---|---|
| full BEM, level 4 (10 242 unknowns) | 150 s, 4.7 GB | 37 s, 0.89 GB |
| SIBC, level 4 | 34 s, 1.27 GB | 10 s, 0.65 GB |
| SIBC, level 5 (40 962 unknowns) | 221 s, 5.3 GB | 57 s, 2.6 GB |
| full BEM, level 5 | did not fit | 214 s, 4.2 GB |

(For comparison, dense LU at level 4: full 129 s / 7.9 GB, SIBC 38 s / 2.7 GB.) Accuracy (dipole
moment and losses vs the analytic solution) is unchanged; GMRES iterations 27 → 28 (full),
32 → 36 (SIBC).

What was found and changed, in order of impact:

1. **ACA tolerance relative to each block** gave ranks ≈ 23 for far blocks of the damped kernel
   e^{-Im k r}/r, whose entries are negligible. Now the tolerance is relative to the whole matrix
   (ε × RMS of the near-field entries × √(mn)), recompression may return rank 0, and blocks whose
   kernel decayed below ε/100 over the cluster distance are skipped.
2. **The ILU preconditioner** peaked at 4× the near-field memory (Eigen's ILUT builds A, Aᵀ and
   A+Aᵀ for the ordering). Now only inadmissible blocks form the near field and entries below
   10⁻³ √(|a_ii a_jj|) are dropped first: 14 % of the entries remain, same iteration count.
3. **K′ was assembled separately** although it is Kᵀ in the Galerkin sense: the H-matrix of K is
   now applied transposed.
4. **The hypersingular W** (P1 × P1) is assembled as Σ_d C_dᵀ V₀ C_d with the P0 single layer
   (4× faster: no P1 halo cells, one integral per cell pair).
5. With small ranks, **η = 3** and entry-wise ACA from 32 rows on (was η = 2, 96) shrink the
   near field.

Remaining cost at level 4 (full BEM): EFIE + MFIE near field ≈ 22 s of 37 s. Next candidates:
evaluate EFIE and MFIE in one pass (same kernel values), distance-adaptive quadrature orders
(`QuadOptions::mid = 3` saves 15 % at unchanged results here, needs a convergence study first),
the W-via-V₀ trick for the transmission solver, and a GPU near field (see the manual).

Strong scaling (H-matrix, level 4): full BEM 137 s → 37 s on 1 → 4 threads (3.7×), SIBC 29.5 s →
10 s (2.9×; GMRES and ILU are less parallel).

## Ryzen 9 3950X (16 cores, 32 threads)

The same study on the desktop: `MESH_BEM_STUDY_TAG=3950x MESH_BEM_STUDY_THREADS=16 python3
mesh_bem/src/scaling_study/run_study.py run --phase desktop` (sizes at 16 threads, threads 1–32 at levels 3
and 4). Raw data `scaling_3950x.csv`, plots `scaling_3950x_*.png`.

![time and memory](scaling_3950x_time_memory.png)
![threads](scaling_3950x_threads.png)

| 16 threads | assembly | solve | total | peak memory |
|---|---|---|---|---|
| full BEM, H-matrix, level 4 (10 242 unknowns) | 8.3 s | 3.1 s | 11.4 s | 0.90 GB |
| full BEM, dense LU, level 4 | 17.2 s | 44.7 s | 61.9 s | 7.9 GB |
| SIBC, H-matrix, level 4 | 1.6 s | 2.6 s | 4.2 s | 0.65 GB |
| full BEM, H-matrix, level 5 (40 962 unknowns) | 40.8 s | 20.4 s | 61.2 s | 4.3 GB |
| SIBC, H-matrix, level 5 | 7.3 s | 15.3 s | 22.6 s | 2.6 GB |

Assembly scales almost linearly with the cores: full BEM, H-matrix, level 4 takes 113 s / 57 s / 31 s /
15.7 s / 8.3 s on 1 / 2 / 4 / 8 / 16 threads (13.7× on 16 cores) and 6.3 s with SMT (32 threads,
18×). The solve (GMRES with the ILU preconditioner, ≈ 3 s at level 4) hardly scales, so the total
saturates at 16 threads (10.3× for full BEM, 5.9× for SIBC at level 4); at level 5 the solve is a third
of the total.

## GPU offload (RX 9070 XT, GTX 1080 Ti)

Separated and touching cell pairs of the near field (H-matrix) and of dense assembly run on the GPU
(see the manual, "GPU acceleration"). Measured with `scaling_study` in three modes: `cpu`
(`MESH_BEM_GPU=0`), `gpu` (default, double precision), `gpu-fp32far` (`MESH_BEM_GPU_FP32_FAR=1`: kernel and
form in single precision for pairs of the far rule). Results (errors, GMRES iterations) agree in all
printed digits. Raw data: `gpu_3950x_rx9070xt.csv`, `gpu_phenom_gtx1080ti.csv`.

**Desktop: Ryzen 9 3950X (32 threads) + RX 9070 XT (HIP, ROCm 7)**

| | cpu | gpu | gpu-fp32far |
|---|---|---|---|
| full BEM, H-matrix, level 5: assembly / total | 31.2 / 52.5 s | 25.9 / 47.2 s | 24.2 / 45.2 s |
| full BEM, H-matrix, level 4: assembly / total | 6.3 / 10.2 s | 5.2 / 8.6 s | 4.7 / 8.5 s |
| full BEM, dense LU, level 4: assembly | 12.9 s | 11.5 s | 8.2 s |
| SIBC, H-matrix, level 4: assembly | 1.24 s | 1.53 s | 1.44 s |

**Test machine: Athlon II X3 450 (3 threads) + GTX 1080 Ti (CUDA 12.9, `sm_61`)**

| | cpu | gpu | gpu-fp32far |
|---|---|---|---|
| full BEM, H-matrix, level 4: assembly / total | 118.6 / 126.7 s | 43.5 / 51.6 s | 43.2 / 51.4 s |
| full BEM, H-matrix, level 3: assembly | 23.4 s | 3.9 s | 3.8 s |
| full BEM, dense LU, level 3: assembly | 26.7 s | 2.2 s | 2.1 s |
| SIBC, H-matrix, level 4: assembly | 23.2 s | 9.4 s | 9.4 s |

With a slow CPU the near field moves almost entirely to the GPU (dense assembly 12× faster); what is
left of the H-matrix assembly is ACA on the CPU. Next to 16 Zen 2 cores the gain is smaller: both
consumer cards are slow in FP64 (the RX 9070 XT reaches ≈ 0.8·10⁹ complex kernel evaluations per
second, about as fast as the 32 CPU threads), so only the far rule in FP32 is much faster (EFIE far
pairs 0.23 s → 0.04 s); the cheap SIBC operators (P0 / P1 Laplace and Helmholtz) are slightly slower
on the GPU than on 32 threads. Kernel times per rule: `MESH_BEM_GPU_TIMING=1`.
