# P1.4-C depth quality study — parameter table (wall_test)

Metrics: geomq.evaluate_map (final version, all maps re-evaluated).  thick_* = median over planar 20 cm patches (1 mm bins); plane0_* = dominant wall plane (1 cm grid, +-15 cm band); waviness = std of 20 cm patch offsets; retention = coverage of raw-valid depth (8x8 px cells, 40 frames); split = even/odd-frame sub-map distance; curv = surface variation at 3 cm.  All runs: P1.3 vio_jumpfix trajectory, no depth ICP, no colour.

### Stage 1 — voxel x fixed truncation (P1.3 flying-pixel rule, const weights, minW 3)

| run | stage | config | points | thick_mad_mm | thick_p90_mm | thick_fwhm_mm | bimodal_frac | plane0_mad_mm | plane0_p90_mm | plane0_waviness_mm | plane0_area_m2 | retention | split_med_mm | split_p90_mm | curv_p50 | curv_p99 | corner_rms_mm | fuse_s | gpu_mib |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| **P1.3 map.ply** | ref | frozen P1.3 output | 116813 | 13.4 | 20.3 | 8.9 | 0.633 | 69.7 | 87.9 | 14.3 | 3.2 | 0.970 | 9.5 | 15.7 | 0.224 | 0.301 | – | – | – |
| **P1.3 mesh.ply** | ref | frozen P1.3 output | 16484 | 3.1 | 8.4 | 6.3 | 0.070 | 25.3 | 41.4 | 18.7 | 2.6 | 0.850 | – | – | 0.005 | 0.195 | – | – | – |
| p13_like_v20_t08_w2 | s1 | v20mm τ=0.08 w=const minW2.0 z∈[0.25,3.0] fly=span | 19038 | 4.7 | 9.4 | 6.4 | 0.122 | 37.7 | 74.8 | 30.4 | 3.1 | 0.858 | 6.8 | 26.1 | 0.007 | 0.213 | – | 16.6 | 1946.0 |
| v5_t03 | s1 | v5mm τ=0.03 w=const minW3.0 z∈[0.25,3.0] fly=span | 968917 | 6.3 | 14.0 | 10.1 | 0.039 | 48.6 | 105.5 | 30.0 | 4.0 | 0.940 | 6.3 | 23.6 | 0.127 | 0.278 | – | 23.4 | 2778.0 |
| v5_t06 | s1 | v5mm τ=0.06 w=const minW3.0 z∈[0.25,3.0] fly=span | 718149 | 5.5 | 10.2 | 10.1 | 0.027 | 65.6 | 109.7 | 41.2 | 2.5 | 0.949 | 5.5 | 21.0 | 0.109 | 0.274 | – | 24.1 | 3290.0 |
| v5_t10 | s1 | v5mm τ=0.1 w=const minW3.0 z∈[0.25,3.0] fly=span | 503191 | 4.6 | 8.6 | 9.2 | 0.007 | 61.0 | 107.6 | 39.4 | 2.5 | 0.928 | 5.4 | 19.2 | 0.072 | 0.265 | – | 28.1 | 6618.0 |
| v5_t15 | s1 | v5mm τ=0.15 w=const minW3.0 z∈[0.25,3.0] fly=span | 439403 | 5.6 | 10.4 | 10.6 | 0.008 | 54.4 | 99.0 | 38.9 | 2.9 | 0.930 | 5.1 | 18.2 | 0.072 | 0.262 | – | 25.4 | 6618.0 |
| v10_t03 | s1 | v10mm τ=0.03 w=const minW3.0 z∈[0.25,3.0] fly=span | 124387 | 4.7 | 10.3 | 7.0 | 0.053 | 31.8 | 75.1 | 28.9 | 4.0 | 0.865 | 8.3 | 27.4 | 0.082 | 0.271 | – | 16.9 | 6618.0 |
| v10_t06 | s1 | v10mm τ=0.06 w=const minW3.0 z∈[0.25,3.0] fly=span | 108986 | 4.5 | 10.1 | 6.9 | 0.089 | 41.5 | 100.9 | 34.8 | 3.8 | 0.913 | 6.9 | 24.1 | 0.050 | 0.258 | – | 17.4 | 6618.0 |
| v10_t10 | s1 | v10mm τ=0.1 w=const minW3.0 z∈[0.25,3.0] fly=span | 88835 | 5.1 | 9.6 | 7.2 | 0.066 | 46.5 | 96.9 | 37.3 | 3.4 | 0.925 | 5.4 | 21.1 | 0.021 | 0.242 | – | 18.7 | 6650.0 |
| v10_t15 | s1 | v10mm τ=0.15 w=const minW3.0 z∈[0.25,3.0] fly=span | 80080 | 5.0 | 9.8 | 8.1 | 0.017 | 47.4 | 83.9 | 38.0 | 3.2 | 0.928 | 4.9 | 19.9 | 0.017 | 0.240 | – | 19.1 | 6650.0 |
| v20_t03 | s1 | v20mm τ=0.03 w=const minW3.0 z∈[0.25,3.0] fly=span | 19847 | 4.1 | 6.3 | 7.3 | 0.123 | 27.8 | 58.6 | 24.1 | 3.4 | 0.799 | 9.5 | 30.7 | 0.014 | 0.233 | – | 15.6 | 6650.0 |
| v20_t06 | s1 | v20mm τ=0.06 w=const minW3.0 z∈[0.25,3.0] fly=span | 19426 | 4.4 | 13.6 | 6.4 | 0.132 | 26.7 | 76.7 | 27.4 | 3.1 | 0.852 | 7.3 | 25.9 | 0.009 | 0.221 | – | 13.7 | 6650.0 |
| v20_t10 | s1 | v20mm τ=0.1 w=const minW3.0 z∈[0.25,3.0] fly=span | 17724 | 4.3 | 9.2 | 6.6 | 0.098 | 38.9 | 77.4 | 31.9 | 3.0 | 0.858 | 5.7 | 21.6 | 0.005 | 0.208 | – | 13.3 | 6682.0 |
| v20_t15 | s1 | v20mm τ=0.15 w=const minW3.0 z∈[0.25,3.0] fly=span | 16684 | 4.4 | 8.1 | 6.5 | 0.098 | 43.1 | 68.8 | 32.5 | 2.7 | 0.860 | 4.8 | 20.9 | 0.005 | 0.200 | – | 13.1 | 6682.0 |

### Stage 2 — truncation adaptivity / weights / min_weight / depth cap (base v10 tau 0.15)

| run | stage | config | points | thick_mad_mm | thick_p90_mm | thick_fwhm_mm | bimodal_frac | plane0_mad_mm | plane0_p90_mm | plane0_waviness_mm | plane0_area_m2 | retention | split_med_mm | split_p90_mm | curv_p50 | curv_p99 | corner_rms_mm | fuse_s | gpu_mib |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| s2_ref | s2 | v10mm τ=0.15 w=const minW3.0 z∈[0.25,3.0] fly=span | 80080 | 5.0 | 9.8 | 8.1 | 0.017 | 47.4 | 83.9 | 38.0 | 3.2 | 0.928 | 4.9 | 19.9 | 0.017 | 0.241 | – | 14.1 | 2298.0 |
| adapt_k2 | s2 | v10mm τ=clip(2.0·0.04z²,0.03,0.15) w=const minW3.0 z∈[0.25,3.0] fly=span | 66847 | 4.3 | 8.6 | 7.3 | 0.000 | 15.9 | 52.6 | 27.4 | 3.7 | 0.862 | 5.5 | 19.4 | 0.009 | 0.230 | – | 11.5 | 2330.0 |
| adapt_k3 | s2 | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const minW3.0 z∈[0.25,3.0] fly=span | 69181 | 3.4 | 7.1 | 6.4 | 0.000 | 22.0 | 64.5 | 27.9 | 3.6 | 0.886 | 5.2 | 20.4 | 0.009 | 0.232 | – | 10.0 | 2330.0 |
| adapt_k3_min05 | s2 | v10mm τ=clip(3.0·0.04z²,0.05,0.15) w=const minW3.0 z∈[0.25,3.0] fly=span | 70246 | 3.4 | 7.1 | 6.2 | 0.008 | 22.4 | 66.3 | 28.0 | 3.7 | 0.886 | 5.2 | 20.9 | 0.010 | 0.234 | – | 9.4 | 2330.0 |
| w_sigma | s2 | v10mm τ=0.15 w=sigma minW3.0 z∈[0.25,3.0] fly=span | 89506 | 6.2 | 11.3 | 9.6 | 0.065 | 59.4 | 89.7 | 39.6 | 2.5 | 0.954 | 5.8 | 23.3 | 0.031 | 0.249 | – | 9.8 | 2330.0 |
| w_border40 | s2 | v10mm τ=0.15 w=const border40 minW3.0 z∈[0.25,3.0] fly=span | 61082 | 4.2 | 7.5 | 7.8 | 0.009 | 39.1 | 62.1 | 35.0 | 3.2 | 0.923 | 4.6 | 18.7 | 0.006 | 0.218 | – | 8.9 | 2330.0 |
| w_border80 | s2 | v10mm τ=0.15 w=const border80 minW3.0 z∈[0.25,3.0] fly=span | 59057 | 3.5 | 6.9 | 7.4 | 0.009 | 36.1 | 59.2 | 33.4 | 3.3 | 0.919 | 4.3 | 17.8 | 0.006 | 0.217 | – | 8.9 | 2330.0 |
| w_sigma_border40 | s2 | v10mm τ=0.15 w=sigma border40 minW3.0 z∈[0.25,3.0] fly=span | 70997 | 5.5 | 8.9 | 9.5 | 0.030 | 55.1 | 84.4 | 39.6 | 2.5 | 0.950 | 5.5 | 21.2 | 0.015 | 0.243 | – | 9.1 | 2330.0 |
| w_angle | s2 | v10mm τ=0.15 w=const angle minW3.0 z∈[0.25,3.0] fly=span | 80751 | 6.0 | 11.1 | 9.3 | 0.052 | 44.5 | 79.3 | 36.2 | 3.2 | 0.927 | 4.8 | 17.0 | 0.022 | 0.242 | – | 21.0 | 2330.0 |
| w_cap50 | s2 | v10mm τ=0.15 w=const cap50.0 minW3.0 z∈[0.25,3.0] fly=span | 88652 | 6.1 | 11.0 | 9.6 | 0.009 | 49.9 | 76.4 | 37.9 | 2.9 | 0.957 | 6.2 | 20.9 | 0.033 | 0.244 | – | 14.9 | 2330.0 |
| minw_1 | s2 | v10mm τ=0.15 w=const minW1.0 z∈[0.25,3.0] fly=span | 87667 | 4.9 | 10.0 | 8.2 | 0.041 | 50.2 | 84.5 | 38.3 | 3.1 | 0.929 | 5.5 | 27.6 | 0.023 | 0.247 | – | 16.5 | 2330.0 |
| minw_5 | s2 | v10mm τ=0.15 w=const minW5.0 z∈[0.25,3.0] fly=span | 74923 | 5.0 | 9.9 | 7.5 | 0.027 | 46.4 | 84.7 | 37.5 | 3.1 | 0.927 | 4.7 | 17.7 | 0.014 | 0.233 | – | 16.5 | 2330.0 |
| minw_10 | s2 | v10mm τ=0.15 w=const minW10.0 z∈[0.25,3.0] fly=span | 67715 | 4.7 | 7.3 | 7.3 | 0.034 | 44.0 | 73.1 | 35.0 | 3.3 | 0.925 | 4.2 | 14.7 | 0.009 | 0.224 | – | 16.3 | 2330.0 |
| dmax_1p2 | s2 | v10mm τ=0.15 w=const minW3.0 z∈[0.25,1.2] fly=span | 78137 | 4.9 | 9.7 | 7.9 | 0.027 | 44.3 | 87.1 | 37.6 | 3.1 | 0.928 | 4.9 | 20.7 | 0.020 | 0.241 | – | 11.5 | 2330.0 |
| dmax_2 | s2 | v10mm τ=0.15 w=const minW3.0 z∈[0.25,2.0] fly=span | 80080 | 5.0 | 9.8 | 8.1 | 0.017 | 47.4 | 83.9 | 38.0 | 3.2 | 0.928 | 4.9 | 19.9 | 0.018 | 0.239 | – | 6.3 | 2330.0 |

### Stage 3 — depth pre-filters and image-position weighting (base: v10, adaptive tau, border80, minW5)

| run | stage | config | points | thick_mad_mm | thick_p90_mm | thick_fwhm_mm | bimodal_frac | plane0_mad_mm | plane0_p90_mm | plane0_waviness_mm | plane0_area_m2 | retention | split_med_mm | split_p90_mm | curv_p50 | curv_p99 | corner_rms_mm | fuse_s | gpu_mib |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| s3_ref | s3 | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 minW5.0 z∈[0.25,3.0] fly=span | 47926 | 2.3 | 4.2 | 5.9 | 0.000 | 15.8 | 37.6 | 22.4 | 3.4 | 0.873 | 4.0 | 14.1 | 0.002 | 0.134 | – | 13.9 | 2266.0 |
| fly_none | s3 | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 minW5.0 z∈[0.25,3.0] fly=none | 47909 | 2.3 | 4.4 | 5.7 | 0.000 | 15.7 | 36.9 | 21.3 | 3.4 | 0.873 | 4.0 | 14.1 | 0.002 | 0.139 | – | 16.6 | 2330.0 |
| fly_mixed | s3 | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 minW5.0 z∈[0.25,3.0] fly=mixed | 47905 | 2.3 | 4.1 | 5.7 | 0.000 | 15.7 | 36.9 | 21.3 | 3.4 | 0.873 | 4.0 | 14.1 | 0.002 | 0.138 | – | 16.7 | 2330.0 |
| border8 | s3 | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 minW5.0 z∈[0.25,3.0] fly=span crop8 | 46030 | 2.2 | 3.8 | 5.4 | 0.010 | 14.9 | 37.0 | 23.4 | 3.3 | 0.867 | 3.9 | 14.0 | 0.002 | 0.137 | – | 18.6 | 2330.0 |
| border24 | s3 | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 minW5.0 z∈[0.25,3.0] fly=span crop24 | 43984 | 2.2 | 3.7 | 5.4 | 0.021 | 14.4 | 42.1 | 21.4 | 3.1 | 0.850 | 3.8 | 13.8 | 0.002 | 0.155 | – | 20.6 | 2330.0 |
| median3 | s3 | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 minW5.0 z∈[0.25,3.0] fly=span median3 | 47751 | 2.4 | 4.7 | 5.8 | 0.009 | 15.7 | 37.6 | 22.4 | 3.4 | 0.872 | 4.0 | 14.3 | 0.002 | 0.138 | – | 22.5 | 2330.0 |
| median5 | s3 | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 minW5.0 z∈[0.25,3.0] fly=span median5 | 47538 | 2.5 | 4.5 | 5.8 | 0.009 | 16.0 | 37.7 | 22.2 | 3.4 | 0.872 | 3.9 | 14.3 | 0.002 | 0.135 | – | 25.3 | 2330.0 |
| bilat_d7 | s3 | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 minW5.0 z∈[0.25,3.0] fly=span bilateral | 47664 | 2.4 | 4.3 | 5.7 | 0.000 | 15.9 | 37.7 | 22.3 | 3.4 | 0.873 | 3.9 | 14.2 | 0.002 | 0.138 | – | 24.0 | 2330.0 |
| bilat_d15 | s3 | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 minW5.0 z∈[0.25,3.0] fly=span bilateral | 47200 | 2.3 | 4.3 | 5.7 | 0.000 | 15.8 | 38.2 | 22.5 | 3.4 | 0.873 | 3.9 | 14.1 | 0.002 | 0.129 | – | 11.8 | 2330.0 |
| jbf_ir | s3 | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 minW5.0 z∈[0.25,3.0] fly=span jbf_ir | 47982 | 2.5 | 4.2 | 5.9 | 0.000 | 15.8 | 37.4 | 21.2 | 3.4 | 0.873 | 3.9 | 13.9 | 0.002 | 0.147 | – | 9.7 | 2394.0 |
| grazing75 | s3 | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 minW5.0 z∈[0.25,3.0] fly=span graze75.0 | 47927 | 2.4 | 3.9 | 5.6 | 0.000 | 15.3 | 37.7 | 22.1 | 3.3 | 0.871 | 4.0 | 13.6 | 0.003 | 0.146 | – | 16.2 | 2394.0 |
| temporal1 | s3 | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 minW5.0 z∈[0.25,3.0] fly=span temporal1/1 | 53354 | 3.2 | 5.5 | 7.6 | 0.000 | 15.9 | 38.1 | 20.1 | 3.1 | 0.863 | 3.1 | 9.7 | 0.012 | 0.221 | – | 29.2 | 2394.0 |
| temporal2 | s3 | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 minW5.0 z∈[0.25,3.0] fly=span temporal2/2 | 55718 | 3.8 | 6.6 | 7.5 | 0.011 | 16.5 | 44.3 | 20.4 | 2.9 | 0.853 | 5.3 | 15.5 | 0.024 | 0.246 | 22.3 | 48.6 | 2394.0 |
| temporal2_avg | s3 | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 minW5.0 z∈[0.25,3.0] fly=span temporal2/1avg | 53024 | 2.9 | 5.1 | 6.7 | 0.000 | 15.9 | 40.1 | 22.4 | 3.2 | 0.869 | 3.9 | 12.2 | 0.009 | 0.202 | – | 49.3 | 2394.0 |
| radial06 | s3 | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 radial0.6 minW5.0 z∈[0.25,3.0] fly=span | 36521 | 1.9 | 3.1 | 5.0 | 0.011 | 12.5 | 27.7 | 18.7 | 2.9 | 0.837 | 3.3 | 9.4 | 0.001 | 0.060 | – | 6.2 | 2394.0 |
| radial09 | s3 | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 radial0.9 minW5.0 z∈[0.25,3.0] fly=span | 42154 | 2.0 | 3.7 | 5.2 | 0.000 | 14.0 | 34.1 | 20.3 | 3.2 | 0.862 | 3.6 | 11.5 | 0.002 | 0.096 | – | 6.3 | 2394.0 |
| crop64 | s3 | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 minW5.0 z∈[0.25,3.0] fly=span crop64 | 37155 | 3.0 | 5.7 | 6.4 | 0.012 | 13.0 | 39.8 | 18.5 | 2.5 | 0.778 | 3.7 | 14.0 | 0.003 | 0.186 | – | 5.6 | 2394.0 |
| crop96 | s3 | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 minW5.0 z∈[0.25,3.0] fly=span crop96 | 28478 | 2.8 | 5.0 | 5.7 | 0.017 | 11.0 | 36.7 | 14.6 | 1.9 | 0.649 | 3.5 | 11.6 | 0.004 | 0.191 | – | 5.3 | 2394.0 |
| dmin_0p45 | s3 | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 minW5.0 z∈[0.45,3.0] fly=span | 47930 | 2.3 | 4.2 | 5.9 | 0.000 | 15.7 | 37.5 | 22.5 | 3.4 | 0.873 | 4.0 | 14.1 | 0.002 | 0.136 | – | 6.2 | 2394.0 |
| dmin_0p6 | s3 | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 minW5.0 z∈[0.6,3.0] fly=span | 47932 | 2.3 | 4.2 | 5.9 | 0.000 | 15.8 | 37.6 | 22.4 | 3.4 | 0.872 | 4.0 | 14.1 | 0.002 | 0.133 | – | 6.2 | 2394.0 |

### Cross-validation — scale_test

| run | stage | config | points | thick_mad_mm | thick_p90_mm | thick_fwhm_mm | bimodal_frac | plane0_mad_mm | plane0_p90_mm | plane0_waviness_mm | plane0_area_m2 | retention | split_med_mm | split_p90_mm | curv_p50 | curv_p99 | corner_rms_mm | fuse_s | gpu_mib |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| **P1.3 map.ply** | ref | frozen P1.3 output | 874856 | 15.6 | 23.8 | 9.1 | 0.582 | 68.2 | 88.4 | 21.7 | 7.6 | 0.963 | – | – | 0.208 | 0.297 | – | – | – |
| **P1.3 mesh.ply** | ref | frozen P1.3 output | 281299 | 7.8 | 15.0 | 8.8 | 0.171 | 48.9 | 79.3 | 20.2 | 4.3 | 0.934 | – | – | 0.025 | 0.239 | 23.2 | – | – |
| p13_like_v20_t08_w2 | custom | v20mm τ=0.08 w=const minW2.0 z∈[0.25,3.0] fly=span | 341820 | 8.4 | 15.9 | 8.7 | 0.189 | 74.4 | 120.8 | 40.0 | 5.6 | 0.947 | 9.0 | 34.2 | 0.036 | 0.245 | – | 8.5 | 2522.0 |
| v10_fixed_t15 | custom | v10mm τ=0.15 w=const minW3.0 z∈[0.25,3.0] fly=span | 1331065 | 6.6 | 12.2 | 10.2 | 0.046 | 73.9 | 120.1 | 40.9 | 6.1 | 0.995 | 5.5 | 25.8 | 0.047 | 0.267 | – | 18.1 | 7578.0 |
| rec_border80 | custom | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 minW5.0 z∈[0.25,3.0] fly=mixed | 1025671 | 5.9 | 11.4 | 9.8 | 0.037 | 19.5 | 63.9 | 27.2 | 10.2 | 0.980 | 4.3 | 18.8 | 0.022 | 0.257 | – | 20.6 | 7578.0 |
| rec_radial09 | custom | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 radial0.9 minW5.0 z∈[0.25,3.0] fly=mixed | 925343 | 5.9 | 11.2 | 9.8 | 0.036 | 18.8 | 64.1 | 28.6 | 9.9 | 0.958 | 4.0 | 16.3 | 0.018 | 0.251 | 21.2 | 16.8 | 7578.0 |
| rec_radial06 | custom | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 radial0.6 minW5.0 z∈[0.25,3.0] fly=mixed | 819367 | 5.6 | 10.8 | 9.4 | 0.027 | 18.9 | 64.2 | 28.0 | 9.5 | 0.905 | 3.7 | 14.0 | 0.015 | 0.246 | 20.5 | 16.7 | 7578.0 |

### Cross-validation — room_loop (every 2nd depth frame)

| run | stage | config | points | thick_mad_mm | thick_p90_mm | thick_fwhm_mm | bimodal_frac | plane0_mad_mm | plane0_p90_mm | plane0_waviness_mm | plane0_area_m2 | retention | split_med_mm | split_p90_mm | curv_p50 | curv_p99 | corner_rms_mm | fuse_s | gpu_mib |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| **P1.3 map.ply** | ref | frozen P1.3 output | 6458370 | 16.1 | 25.7 | 8.4 | 0.651 | 40.8 | 74.5 | – | 0.068 | 0.991 | – | – | 0.177 | 0.292 | – | – | – |
| **P1.3 mesh.ply** | ref | frozen P1.3 output | 2183945 | 8.5 | 16.2 | 9.2 | 0.198 | 46.3 | 79.0 | 14.9 | 1.0 | 0.905 | – | – | 0.048 | 0.247 | – | – | – |
| p13_like_v20_t08_w2 | custom | v20mm τ=0.08 w=const minW2.0 z∈[0.25,3.0] fly=span | 882209 | 7.9 | 15.8 | 8.4 | 0.205 | 40.5 | 92.0 | 28.2 | 10.1 | 0.633 | 13.3 | 49.7 | 0.045 | 0.248 | – | 7.2 | 2522.0 |
| v10_fixed_t15 | custom | v10mm τ=0.15 w=const minW3.0 z∈[0.25,3.0] fly=span | 1445968 | 6.5 | 12.2 | 9.0 | 0.092 | 54.9 | 99.1 | 32.2 | 5.7 | 0.642 | 9.8 | 40.7 | 0.037 | 0.255 | 21.9 | 8.5 | 6522.0 |
| rec_border80 | custom | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 minW5.0 z∈[0.25,3.0] fly=mixed | 959967 | 5.4 | 10.2 | 8.3 | 0.081 | 76.9 | 122.4 | 36.0 | 3.8 | 0.604 | 7.0 | 27.3 | 0.016 | 0.242 | – | 11.2 | 6202.0 |
| rec_radial09 | custom | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 radial0.9 minW5.0 z∈[0.25,3.0] fly=mixed | 818868 | 5.0 | 9.7 | 8.0 | 0.077 | 75.5 | 122.5 | 35.7 | 4.0 | 0.582 | 6.3 | 24.0 | 0.012 | 0.240 | – | 11.2 | 6202.0 |
| rec_radial06 | custom | v10mm τ=clip(3.0·0.04z²,0.03,0.15) w=const border80 radial0.6 minW5.0 z∈[0.25,3.0] fly=mixed | 674009 | 5.1 | 9.7 | 7.9 | 0.061 | 83.2 | 124.4 | 37.6 | 3.1 | 0.545 | 5.9 | 21.8 | 0.010 | 0.235 | 24.8 | 12.4 | 6202.0 |

### Failed / rejected experiments

* **per-pixel depth undistortion (deg-4 polynomial in u,v; multiplicative or disparity-offset)** — wall_test holdout (2nd half frames) per-frame plane MAD 38.6 -> 25.5 mm, BUT room_loop planar frames 11.3 -> 23.6..27.8 mm. _rejected: the wall_test bowl is a textureless-stereo artefact of that scene, not a sensor-fixed distortion_
* **sigma(z)-based per-pixel weights (w = (sigma(1m)/sigma(z))^2, hf model 0.5 mm + 1.2 mm z^2)** — wall_test worse on every metric (local MAD 5.0 -> 6.2 mm, plane0 MAD 47 -> 59 mm, split p90 19.9 -> 23.3 mm). _rejected: on this sensor the near-range (0.45-0.6 m) low-frequency error is LARGER (temporal pair MAD 100 mm at 0.47 m), so up-weighting near depth hurts_
* **spatial pre-filters (median3/5, bilateral in disparity d7/d15, joint bilateral guided by IR)** — all within +-0.2 mm local MAD and +-0.5 mm split-half of the unfiltered reference; median/bilateral slightly worse. _no benefit: pixel noise is ~1.3 mm, error is dominated by low-frequency (cm-scale) bias which 3-15 px kernels cannot touch; TSDF averaging already removes pixel noise_
* **temporal consistency filter (neighbour frames warped by VIO, keep if confirmed)** — temporal1: split p90 14.1 -> 9.7 mm but pixel retention 54 %, local MAD 2.3 -> 3.2 mm; temporal2: worse; temporal2_avg: split p90 12.2, retention 70 %, 3.5x slower. _not recommended as default (drops half of the pixels; ghost reduction is better obtained by radial weighting at no pixel loss)_
* **hard image-border crops 24/64/96 px** — plane flatness improves but coverage retention falls to 0.85/0.78/0.65. _replaced by soft weighting (border ramp + radial Gaussian) which keeps coverage_
* **5 mm voxels** — 4-10x points but noisier surface (curv p50 0.07-0.12 vs 0.02), plane MAD 40-56 mm, GPU 3-6.6 GB. _not worth it: depth error (cm) >> 5 mm; 10 mm is the sweet spot, 20 mm quantises the surface (local MAD ~10 mm)_
* **small fixed truncation (3 cm)** — 20 mm voxels: bimodal 32 %, retention 0.80; truncation below the ~3-4 cm per-frame bias splits the surface. _use adaptive tau = clip(3 * 0.04 z^2, 3 cm, 15 cm)_
