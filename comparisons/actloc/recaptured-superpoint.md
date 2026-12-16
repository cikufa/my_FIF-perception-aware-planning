# SUPERPOINT · recaptured route metrics

These are the archived fixed-center and R1 Mid joint-FIF batches. Each row covers 100 requested poses. Values are displayed to six significant digits. Rates are fractions of requests. Translation is in meters and rotation and steps are in degrees. The four success columns require both errors below their thresholds. Success-only means use the 5 m / 10° subset. RMSE and p95 below summarize the finite values in the archived query ledger.

## r1_a30 · localization and motion

| route | method | total | registered | failed | failure_rate | mean_translation_m | mean_rotation_deg | over_1m_rate | over_10deg_rate | success_0.1m_1deg | success_0.25m_2deg | success_0.5m_5deg | success_5m_10deg | success_mean_translation_m | success_mean_rotation_deg | mean_step_deg | max_step_deg |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| warehouse_mid | optimized_depthmap | 100 | 100 | 0 | 0 | 0.0179992 | 0.0903673 | 0 | 0 | 1 | 1 | 1 | 1 | 0.0179992 | 0.0903673 | 2.4137 | 53.4307 |
| warehouse_mid | optimized_none | 100 | 100 | 0 | 0 | 0.0213308 | 0.0970887 | 0 | 0 | 0.99 | 1 | 1 | 1 | 0.0213308 | 0.0970887 | 1.52297 | 53.8909 |
| warehouse_mid | actloc | 100 | 100 | 0 | 0 | 265.516 | 17.0512 | 0.28 | 0.17 | 0.69 | 0.71 | 0.72 | 0.72 | 0.0279232 | 0.13567 | 3.47021 | 71.8639 |
| warehouse_mid | actloc_single | 100 | 100 | 0 | 0 | 1410.6 | 40.3852 | 0.37 | 0.3 | 0.62 | 0.63 | 0.63 | 0.63 | 0.0151565 | 0.0833046 | 12.675 | 152.009 |
| warehouse_top | optimized_depthmap | 100 | 100 | 0 | 0 | 342.555 | 40.5169 | 0.33 | 0.34 | 0.63 | 0.64 | 0.66 | 0.66 | 0.0312172 | 0.190075 | 4.14779 | 48.0343 |
| warehouse_top | optimized_none | 100 | 100 | 0 | 0 | 85.849 | 38.9295 | 0.33 | 0.33 | 0.64 | 0.67 | 0.67 | 0.67 | 0.0274223 | 0.145524 | 2.46758 | 26.6484 |
| warehouse_top | actloc | 100 | 100 | 0 | 0 | 242.405 | 39.593 | 0.34 | 0.32 | 0.61 | 0.64 | 0.66 | 0.68 | 0.0707929 | 0.422678 | 9.15634 | 140 |
| warehouse_top | actloc_single | 100 | 100 | 0 | 0 | 962.441 | 47.2879 | 0.39 | 0.36 | 0.56 | 0.59 | 0.6 | 0.64 | 0.0996849 | 0.533088 | 16.8851 | 180 |
| warehouse_diagonal | optimized_depthmap | 100 | 100 | 0 | 0 | 1.43347 | 1.33239 | 0.01 | 0.01 | 0.99 | 0.99 | 0.99 | 0.99 | 0.018716 | 0.113492 | 4.50799 | 64.432 |
| warehouse_diagonal | optimized_none | 100 | 100 | 0 | 0 | 1.55348 | 1.3361 | 0.01 | 0.01 | 0.97 | 0.99 | 0.99 | 0.99 | 0.0209914 | 0.135649 | 3.25002 | 47.4338 |
| warehouse_diagonal | actloc | 100 | 100 | 0 | 0 | 961.273 | 21.5311 | 0.19 | 0.18 | 0.74 | 0.81 | 0.81 | 0.81 | 0.0336767 | 0.25131 | 9.39465 | 136.042 |
| warehouse_diagonal | actloc_single | 100 | 100 | 0 | 0 | 604.562 | 17.1377 | 0.15 | 0.14 | 0.76 | 0.85 | 0.85 | 0.85 | 0.0379946 | 0.261149 | 14.4087 | 140 |
| warehouse_bottom | optimized_depthmap | 100 | 100 | 0 | 0 | 0.0151855 | 0.0898503 | 0 | 0 | 0.99 | 1 | 1 | 1 | 0.0151855 | 0.0898503 | 4.11082 | 77.8126 |
| warehouse_bottom | optimized_none | 100 | 100 | 0 | 0 | 0.0116609 | 0.0634868 | 0 | 0 | 1 | 1 | 1 | 1 | 0.0116609 | 0.0634868 | 2.3497 | 68.7319 |
| warehouse_bottom | actloc | 100 | 100 | 0 | 0 | 2.66184e+12 | 32.5847 | 0.34 | 0.26 | 0.66 | 0.66 | 0.66 | 0.66 | 0.0304481 | 0.224016 | 4.13926 | 100 |
| warehouse_bottom | actloc_single | 100 | 100 | 0 | 0 | 559.364 | 35.9199 | 0.33 | 0.28 | 0.63 | 0.66 | 0.67 | 0.67 | 0.0345992 | 0.219422 | 10.7174 | 160 |
| warehouse_left | optimized_depthmap | 100 | 100 | 0 | 0 | 66.0411 | 2.55972 | 0.02 | 0.02 | 0.98 | 0.98 | 0.98 | 0.98 | 0.0219081 | 0.101562 | 4.85697 | 38.4281 |
| warehouse_left | optimized_none | 100 | 100 | 0 | 0 | 139.692 | 12.0251 | 0.11 | 0.11 | 0.88 | 0.88 | 0.88 | 0.89 | 0.0477502 | 0.196513 | 2.47883 | 40.5344 |
| warehouse_left | actloc | 100 | 100 | 0 | 0 | 549.817 | 22.7999 | 0.29 | 0.22 | 0.71 | 0.71 | 0.71 | 0.72 | 0.0369158 | 0.132214 | 10.3768 | 140 |
| warehouse_left | actloc_single | 100 | 100 | 0 | 0 | 834.575 | 29.0795 | 0.26 | 0.32 | 0.63 | 0.64 | 0.64 | 0.64 | 0.0271557 | 0.112551 | 16.6713 | 140 |
| warehouse_right | optimized_depthmap | 100 | 100 | 0 | 0 | 223.312 | 5.23219 | 0.05 | 0.05 | 0.69 | 0.83 | 0.93 | 0.95 | 0.0228874 | 0.90439 | 3.06892 | 76.4973 |
| warehouse_right | optimized_none | 100 | 100 | 0 | 0 | 407.991 | 1.35652 | 0.03 | 0.03 | 0.95 | 0.96 | 0.97 | 0.97 | 0.028267 | 0.185539 | 2.26038 | 74.3868 |
| warehouse_right | actloc | 100 | 100 | 0 | 0 | 509.3 | 21.1872 | 0.2 | 0.2 | 0.77 | 0.77 | 0.77 | 0.77 | 0.0190486 | 0.103365 | 6.59561 | 118.024 |
| warehouse_right | actloc_single | 100 | 100 | 0 | 0 | 647.244 | 32.6479 | 0.29 | 0.29 | 0.68 | 0.69 | 0.69 | 0.69 | 0.0219957 | 0.12863 | 18.5006 | 140 |
| warehouse_side | optimized_depthmap | 100 | 100 | 0 | 0 | 510.424 | 13.0755 | 0.08 | 0.17 | 0.76 | 0.77 | 0.82 | 0.83 | 0.0261753 | 0.467951 | 5.45981 | 52.0816 |
| warehouse_side | optimized_none | 100 | 100 | 0 | 0 | 693.896 | 33.895 | 0.24 | 0.24 | 0.72 | 0.75 | 0.76 | 0.76 | 0.0263431 | 0.211463 | 3.91102 | 67.5797 |
| warehouse_side | actloc | 100 | 100 | 0 | 0 | 662.498 | 18.7316 | 0.11 | 0.12 | 0.88 | 0.88 | 0.88 | 0.88 | 0.0352819 | 0.177486 | 4.091 | 135.463 |
| warehouse_side | actloc_single | 100 | 100 | 0 | 0 | 1030.69 | 18.7033 | 0.12 | 0.11 | 0.86 | 0.88 | 0.88 | 0.88 | 0.0337449 | 0.179501 | 9.67429 | 160 |
| warehouse_mid | fif_gp_det | 100 | 100 | 0 | 0 | 1133.72 | 21.0896 | 0.2 | 0.16 | 0.79 | 0.8 | 0.8 | 0.8 | 0.0215845 | 0.130845 | 4.52757 | 8.54196 |
| warehouse_mid | fif_gp_det_pitch | 100 | 100 | 0 | 0 | 274.228 | 11.2793 | 0.07 | 0.07 | 0.93 | 0.93 | 0.93 | 0.93 | 0.0215845 | 0.117225 | 2.46469 | 7.8872 |

### r1_a30 · audit and finite errors

| Route | Policy | Distinct PNG | Estimates | Outside 5 m/10° | Median m | Median ° | Max m | Max ° | RMSE m | p95 m | RMSE ° | p95 ° | Mean separation m | Max separation m |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| warehouse_mid | optimized_depthmap | 100 | 100 | 0 | 0.0137168 | 0.0826112 | 0.0658217 | 0.30264 | 0.0231029 | 0.0511156 | 0.103654 | 0.175654 | — | — |
| warehouse_mid | optimized_none | 100 | 100 | 0 | 0.0136498 | 0.082238 | 0.154869 | 0.365859 | 0.0308408 | 0.0633389 | 0.115188 | 0.207297 | — | — |
| warehouse_mid | actloc | 100 | 100 | 28 | 0.0255653 | 0.104392 | 5180.55 | 179.855 | 855.544 | 1679.65 | 48.2645 | 175.42 | — | — |
| warehouse_mid | actloc_single | 100 | 100 | 37 | 0.0218887 | 0.108569 | 50879.8 | 179.823 | 5922.98 | 4538.5 | 79.3123 | 179.333 | — | — |
| warehouse_top | optimized_depthmap | 100 | 100 | 34 | 0.0357129 | 0.225729 | 15017.5 | 173.767 | 1673.17 | 1136.08 | 73.7647 | 158.76 | — | — |
| warehouse_top | optimized_none | 100 | 100 | 33 | 0.0411987 | 0.146781 | 3467.05 | 179.885 | 403.366 | 106.209 | 70.4279 | 154.118 | — | — |
| warehouse_top | actloc | 100 | 100 | 32 | 0.0245817 | 0.23796 | 14000.2 | 179.036 | 1488.38 | 180.85 | 73.5918 | 168.651 | — | — |
| warehouse_top | actloc_single | 100 | 100 | 36 | 0.0320735 | 0.256807 | 37473 | 176.463 | 4312.97 | 4107.02 | 81.2537 | 169.879 | — | — |
| warehouse_diagonal | optimized_depthmap | 100 | 100 | 1 | 0.0154093 | 0.084639 | 141.494 | 122.003 | 14.1494 | 0.0554593 | 12.2013 | 0.355605 | — | — |
| warehouse_diagonal | optimized_none | 100 | 100 | 1 | 0.0154164 | 0.0894811 | 153.269 | 120.181 | 15.327 | 0.0652678 | 12.0198 | 0.4101 | — | — |
| warehouse_diagonal | actloc | 100 | 100 | 19 | 0.027754 | 0.227203 | 12283.3 | 167.447 | 2717.25 | 7971.94 | 51.6692 | 131.392 | — | — |
| warehouse_diagonal | actloc_single | 100 | 100 | 15 | 0.0305982 | 0.257155 | 21608.7 | 174.11 | 2605.34 | 2863.1 | 46.7138 | 121.434 | — | — |
| warehouse_bottom | optimized_depthmap | 100 | 100 | 0 | 0.0117982 | 0.0657469 | 0.0616157 | 1.20694 | 0.0195304 | 0.0423743 | 0.151255 | 0.189553 | — | — |
| warehouse_bottom | optimized_none | 100 | 100 | 0 | 0.0103252 | 0.0571503 | 0.0434019 | 0.220383 | 0.0132317 | 0.0231474 | 0.0725479 | 0.127182 | — | — |
| warehouse_bottom | actloc | 100 | 100 | 34 | 0.0377207 | 0.332138 | 2.66184e+14 | 179.75 | 2.66184e+13 | 4213.23 | 66.9476 | 166.553 | — | — |
| warehouse_bottom | actloc_single | 100 | 100 | 33 | 0.032655 | 0.325663 | 11349.1 | 178.694 | 1782.94 | 3245.32 | 71.3093 | 165.639 | — | — |
| warehouse_left | optimized_depthmap | 100 | 100 | 2 | 0.0195204 | 0.0856098 | 6573.94 | 159.022 | 657.4 | 0.0519594 | 18.1268 | 0.245897 | — | — |
| warehouse_left | optimized_none | 100 | 100 | 11 | 0.0282545 | 0.0930276 | 11228.1 | 179.317 | 1150.41 | 30.9716 | 38.564 | 94.4262 | — | — |
| warehouse_left | actloc | 100 | 100 | 28 | 0.0238003 | 0.0998901 | 10460 | 179.517 | 1618.4 | 3240.81 | 54.4063 | 160.495 | — | — |
| warehouse_left | actloc_single | 100 | 100 | 36 | 0.0267051 | 0.143524 | 20126.5 | 179.813 | 2866.95 | 5424.05 | 59.5464 | 159.218 | — | — |
| warehouse_right | optimized_depthmap | 100 | 100 | 5 | 0.0199884 | 0.24768 | 9173.11 | 151.936 | 1194.32 | 81.9186 | 22.4754 | 6.71608 | — | — |
| warehouse_right | optimized_none | 100 | 100 | 3 | 0.0242999 | 0.128151 | 27358.6 | 71.4616 | 2980.21 | 0.0740297 | 7.91616 | 0.396382 | — | — |
| warehouse_right | actloc | 100 | 100 | 23 | 0.0156491 | 0.121616 | 12808.9 | 179.186 | 2105.04 | 1750.28 | 52.6927 | 152.162 | — | — |
| warehouse_right | actloc_single | 100 | 100 | 31 | 0.0246819 | 0.149856 | 10707.8 | 173.719 | 1827.26 | 3722.75 | 65.3846 | 159.445 | — | — |
| warehouse_side | optimized_depthmap | 100 | 100 | 17 | 0.0215766 | 0.147978 | 32074.8 | 179.646 | 3351.34 | 1079.93 | 38.9914 | 116.344 | — | — |
| warehouse_side | optimized_none | 100 | 100 | 24 | 0.0291546 | 0.137605 | 15376.1 | 179.971 | 2378.27 | 3050.33 | 71.4289 | 179.666 | — | — |
| warehouse_side | actloc | 100 | 100 | 12 | 0.0337101 | 0.174535 | 38396.5 | 178.923 | 3962.93 | 2779.3 | 55.1588 | 172.583 | — | — |
| warehouse_side | actloc_single | 100 | 100 | 12 | 0.032356 | 0.177163 | 34634 | 179.802 | 5235.79 | 3597.36 | 56.0481 | 173.566 | — | — |
| warehouse_mid | fif_gp_det | 100 | 100 | 20 | 0.0205074 | 0.134932 | 47275.2 | 179.343 | 5243.14 | 6090.66 | 54.8621 | 152.767 | 1.02937 | 3.44012 |
| warehouse_mid | fif_gp_det_pitch | 100 | 100 | 7 | 0.0171017 | 0.0954644 | 7317.51 | 178.877 | 1166.44 | 2248.94 | 42.3495 | 144.429 | 0.879138 | 1.9175 |

### r1_a30 · planning times for the archived paths

| Route | Policy | Scene/model s | Preprocess + inference s | Pointing s | Prefilter ms | Optimize ms | Measured total ms | Empty crops | Retained points |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| warehouse_mid | optimized_depthmap | — | — | — | 45.3364 | 39.2388 | 84.5752 | — | — |
| warehouse_mid | optimized_none | — | — | — | 0 | 221.544 | 221.544 | — | — |
| warehouse_mid | actloc | 0.244475 | 4.648 | 4.65144 | — | — | — | 0 | 3687 |
| warehouse_mid | actloc_single | 0.245475 | 4.38859 | 4.39208 | — | — | — | 0 | 3687 |
| warehouse_top | optimized_depthmap | — | — | — | 43.4708 | 37.8841 | 81.355 | — | — |
| warehouse_top | optimized_none | — | — | — | 0 | 220.671 | 220.671 | — | — |
| warehouse_top | actloc | 0.244475 | 5.36589 | 5.36882 | — | — | — | 0 | 3687 |
| warehouse_top | actloc_single | 0.245475 | 5.04423 | 5.04712 | — | — | — | 0 | 3687 |
| warehouse_diagonal | optimized_depthmap | — | — | — | 44.222 | 36.8549 | 81.0769 | — | — |
| warehouse_diagonal | optimized_none | — | — | — | 0 | 209.616 | 209.616 | — | — |
| warehouse_diagonal | actloc | 0.244475 | 4.14004 | 4.14293 | — | — | — | 4 | 3687 |
| warehouse_diagonal | actloc_single | 0.245475 | 4.07599 | 4.07931 | — | — | — | 4 | 3687 |
| warehouse_bottom | optimized_depthmap | — | — | — | 43.8205 | 35.1554 | 78.9759 | — | — |
| warehouse_bottom | optimized_none | — | — | — | 0 | 208.43 | 208.43 | — | — |
| warehouse_bottom | actloc | 0.244475 | 4.18812 | 4.19109 | — | — | — | 4 | 3687 |
| warehouse_bottom | actloc_single | 0.245475 | 4.5637 | 4.56745 | — | — | — | 4 | 3687 |
| warehouse_left | optimized_depthmap | — | — | — | 40.4184 | 29.3402 | 69.7586 | — | — |
| warehouse_left | optimized_none | — | — | — | 0 | 207.769 | 207.769 | — | — |
| warehouse_left | actloc | 0.244475 | 4.17572 | 4.1786 | — | — | — | 0 | 3687 |
| warehouse_left | actloc_single | 0.245475 | 6.89062 | 6.89384 | — | — | — | 0 | 3687 |
| warehouse_right | optimized_depthmap | — | — | — | 44.0117 | 42.6934 | 86.7051 | — | — |
| warehouse_right | optimized_none | — | — | — | 0 | 208.145 | 208.145 | — | — |
| warehouse_right | actloc | 0.244475 | 4.31872 | 4.32211 | — | — | — | 0 | 3687 |
| warehouse_right | actloc_single | 0.245475 | 9.17474 | 9.18646 | — | — | — | 0 | 3687 |
| warehouse_side | optimized_depthmap | — | — | — | 37.1727 | 24.1007 | 61.2733 | — | — |
| warehouse_side | optimized_none | — | — | — | 0 | 207.945 | 207.945 | — | — |
| warehouse_side | actloc | 0.244475 | 3.35535 | 3.35823 | — | — | — | 16 | 3687 |
| warehouse_side | actloc_single | 0.245475 | 7.65723 | 7.66004 | — | — | — | 16 | 3687 |

## r2_a20 · localization and motion

| route | method | total | registered | failed | failure_rate | mean_translation_m | mean_rotation_deg | over_1m_rate | over_10deg_rate | success_0.1m_1deg | success_0.25m_2deg | success_0.5m_5deg | success_5m_10deg | success_mean_translation_m | success_mean_rotation_deg | mean_step_deg | max_step_deg |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| warehouse_mid | optimized_depthmap | 100 | 100 | 0 | 0 | 1110.24 | 9.62925 | 0.1 | 0.1 | 0.9 | 0.9 | 0.9 | 0.9 | 0.0194788 | 0.0904092 | 3.68084 | 54.5448 |
| warehouse_mid | optimized_none | 100 | 100 | 0 | 0 | 273.782 | 1.36192 | 0.01 | 0.01 | 0.99 | 0.99 | 0.99 | 0.99 | 0.0169755 | 0.0846987 | 1.26439 | 44.9965 |
| warehouse_mid | actloc | 100 | 100 | 0 | 0 | 1602.96 | 28.7038 | 0.38 | 0.3 | 0.62 | 0.62 | 0.62 | 0.62 | 0.00972454 | 0.0803244 | 4.9047 | 74.3171 |
| warehouse_mid | actloc_single | 100 | 100 | 0 | 0 | 1853.62 | 29.9405 | 0.39 | 0.34 | 0.61 | 0.61 | 0.61 | 0.61 | 0.0112682 | 0.0777226 | 13.8073 | 152.009 |
| warehouse_top | optimized_depthmap | 100 | 100 | 0 | 0 | 351.528 | 19.3842 | 0.16 | 0.16 | 0.71 | 0.79 | 0.82 | 0.84 | 0.0603085 | 0.229704 | 3.36352 | 47.8714 |
| warehouse_top | optimized_none | 100 | 100 | 0 | 0 | 1401.29 | 41.0998 | 0.31 | 0.31 | 0.6 | 0.66 | 0.68 | 0.69 | 0.0509872 | 0.333762 | 2.27787 | 16.3765 |
| warehouse_top | actloc | 100 | 100 | 0 | 0 | 953.219 | 16.3838 | 0.18 | 0.18 | 0.77 | 0.79 | 0.81 | 0.82 | 0.0347051 | 0.24099 | 9.68792 | 140 |
| warehouse_top | actloc_single | 100 | 100 | 0 | 0 | 392.318 | 15.8934 | 0.13 | 0.12 | 0.8 | 0.82 | 0.85 | 0.88 | 0.0566335 | 0.334362 | 12.9531 | 180 |
| warehouse_diagonal | optimized_depthmap | 100 | 100 | 0 | 0 | 15.3798 | 1.86235 | 0.01 | 0.01 | 0.99 | 0.99 | 0.99 | 0.99 | 0.014702 | 0.0796252 | 4.2171 | 38.5195 |
| warehouse_diagonal | optimized_none | 100 | 100 | 0 | 0 | 4.81614 | 1.51179 | 0.01 | 0.01 | 0.99 | 0.99 | 0.99 | 0.99 | 0.0165855 | 0.0958881 | 2.21538 | 36.1044 |
| warehouse_diagonal | actloc | 100 | 100 | 0 | 0 | 1268.24 | 38.0426 | 0.29 | 0.28 | 0.68 | 0.71 | 0.71 | 0.71 | 0.0213605 | 0.164548 | 7.81867 | 124.018 |
| warehouse_diagonal | actloc_single | 100 | 100 | 0 | 0 | 2984.3 | 28.1573 | 0.22 | 0.22 | 0.75 | 0.78 | 0.78 | 0.78 | 0.0206338 | 0.143132 | 18.9363 | 140 |
| warehouse_bottom | optimized_depthmap | 100 | 100 | 0 | 0 | 1582.39 | 9.99761 | 0.07 | 0.07 | 0.93 | 0.93 | 0.93 | 0.93 | 0.0106246 | 0.0628552 | 2.90967 | 41.9041 |
| warehouse_bottom | optimized_none | 100 | 100 | 0 | 0 | 0.00996317 | 0.0485303 | 0 | 0 | 1 | 1 | 1 | 1 | 0.00996317 | 0.0485303 | 2.22401 | 44.7255 |
| warehouse_bottom | actloc | 100 | 100 | 0 | 0 | 336.035 | 11.2169 | 0.17 | 0.09 | 0.83 | 0.83 | 0.83 | 0.83 | 0.022193 | 0.168074 | 3.22357 | 108.937 |
| warehouse_bottom | actloc_single | 100 | 100 | 0 | 0 | 2686.1 | 24.9949 | 0.21 | 0.17 | 0.79 | 0.79 | 0.79 | 0.79 | 0.0219773 | 0.169146 | 12.4642 | 160 |
| warehouse_left | optimized_depthmap | 100 | 100 | 0 | 0 | 0.0177781 | 2.34031 | 0 | 0.07 | 0.67 | 0.73 | 0.89 | 0.93 | 0.0175966 | 1.13081 | 3.43334 | 36.2802 |
| warehouse_left | optimized_none | 100 | 100 | 0 | 0 | 72.5756 | 3.32465 | 0.01 | 0.05 | 0.76 | 0.84 | 0.95 | 0.95 | 0.0176854 | 0.579094 | 2.14515 | 41.0184 |
| warehouse_left | actloc | 100 | 100 | 0 | 0 | 5152.55 | 34.2951 | 0.38 | 0.43 | 0.57 | 0.57 | 0.57 | 0.57 | 0.0145096 | 0.0734426 | 9.22335 | 108.937 |
| warehouse_left | actloc_single | 100 | 100 | 0 | 0 | 1804.07 | 28.3371 | 0.32 | 0.34 | 0.64 | 0.64 | 0.64 | 0.64 | 0.0209537 | 0.0912788 | 15.4112 | 140 |
| warehouse_right | optimized_depthmap | 100 | 100 | 0 | 0 | 23.8023 | 1.30822 | 0.01 | 0.02 | 0.83 | 0.9 | 0.95 | 0.98 | 0.015431 | 0.623703 | 2.94687 | 59.0232 |
| warehouse_right | optimized_none | 100 | 100 | 0 | 0 | 289.526 | 1.13216 | 0.01 | 0.01 | 0.85 | 0.96 | 0.99 | 0.99 | 0.0178237 | 0.341968 | 1.75239 | 52.9607 |
| warehouse_right | actloc | 100 | 100 | 0 | 0 | 1622.05 | 14.0507 | 0.25 | 0.24 | 0.75 | 0.75 | 0.75 | 0.75 | 0.010586 | 0.0688 | 9.04042 | 140 |
| warehouse_right | actloc_single | 100 | 100 | 0 | 0 | 3402.48 | 29.4036 | 0.27 | 0.3 | 0.68 | 0.68 | 0.68 | 0.68 | 0.0123434 | 0.0874215 | 17.3354 | 152.009 |
| warehouse_side | optimized_depthmap | 100 | 100 | 0 | 0 | 10.4525 | 2.82605 | 0.02 | 0.02 | 0.96 | 0.98 | 0.98 | 0.98 | 0.0342999 | 0.139023 | 3.00496 | 46.0509 |
| warehouse_side | optimized_none | 100 | 100 | 0 | 0 | 1794.3 | 26.3851 | 0.19 | 0.19 | 0.8 | 0.81 | 0.81 | 0.81 | 0.024897 | 0.106411 | 2.73621 | 74.7062 |
| warehouse_side | actloc | 100 | 100 | 0 | 0 | 10298.7 | 48.989 | 0.4 | 0.4 | 0.6 | 0.6 | 0.6 | 0.6 | 0.0266103 | 0.168902 | 2.70773 | 92.0836 |
| warehouse_side | actloc_single | 100 | 100 | 0 | 0 | 8854.85 | 44.8774 | 0.35 | 0.35 | 0.65 | 0.65 | 0.65 | 0.65 | 0.0239078 | 0.158345 | 3.84363 | 92.0836 |

### r2_a20 · audit and finite errors

| Route | Policy | Distinct PNG | Estimates | Outside 5 m/10° | Median m | Median ° | Max m | Max ° | RMSE m | p95 m | RMSE ° | p95 ° | Mean separation m | Max separation m |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| warehouse_mid | optimized_depthmap | 100 | 100 | 10 | 0.0182359 | 0.0691608 | 33522.3 | 171.323 | 4628.2 | 6191.22 | 33.3616 | 73.1379 | — | — |
| warehouse_mid | optimized_none | 100 | 100 | 1 | 0.014608 | 0.0669928 | 27376.5 | 127.807 | 2737.65 | 0.0419085 | 12.7811 | 0.219339 | — | — |
| warehouse_mid | actloc | 100 | 100 | 38 | 0.0150748 | 0.0969089 | 20669.4 | 173.694 | 3889.06 | 10771.6 | 60.3283 | 155.251 | — | — |
| warehouse_mid | actloc_single | 100 | 100 | 39 | 0.0222578 | 0.0989321 | 12529.7 | 179.904 | 3891.68 | 10675.8 | 60.1608 | 154.071 | — | — |
| warehouse_top | optimized_depthmap | 100 | 100 | 16 | 0.0179409 | 0.113141 | 9363.4 | 176.927 | 1437.45 | 1723.87 | 51.0058 | 155.499 | — | — |
| warehouse_top | optimized_none | 100 | 100 | 31 | 0.0365072 | 0.189608 | 74954.5 | 179.6 | 7897.36 | 3770 | 75.9362 | 167.666 | — | — |
| warehouse_top | actloc | 100 | 100 | 18 | 0.0160661 | 0.166194 | 19012.2 | 169.891 | 3514.73 | 5969.21 | 44.1716 | 134.797 | — | — |
| warehouse_top | actloc_single | 100 | 100 | 12 | 0.0141975 | 0.139439 | 8955.21 | 174.536 | 1454.63 | 2953.25 | 47.3166 | 147.33 | — | — |
| warehouse_diagonal | optimized_depthmap | 100 | 100 | 1 | 0.0112851 | 0.0703848 | 1536.53 | 178.352 | 153.653 | 0.0387613 | 17.8354 | 0.178477 | — | — |
| warehouse_diagonal | optimized_none | 100 | 100 | 1 | 0.0118349 | 0.0634913 | 479.972 | 141.686 | 47.9972 | 0.0441592 | 14.1692 | 0.293332 | — | — |
| warehouse_diagonal | actloc | 100 | 100 | 29 | 0.0241776 | 0.217612 | 21293 | 178.797 | 3834.93 | 7131.64 | 74.6028 | 163.368 | — | — |
| warehouse_diagonal | actloc_single | 100 | 100 | 22 | 0.0194559 | 0.109038 | 151257 | 178.93 | 16822.3 | 5411.98 | 62.2017 | 156.791 | — | — |
| warehouse_bottom | optimized_depthmap | 100 | 100 | 7 | 0.00968809 | 0.0592591 | 79712 | 174.687 | 9852.42 | 757.553 | 39.0481 | 141.577 | — | — |
| warehouse_bottom | optimized_none | 100 | 100 | 0 | 0.00888881 | 0.0446675 | 0.0292135 | 0.12493 | 0.0111298 | 0.0193569 | 0.0543534 | 0.0944132 | — | — |
| warehouse_bottom | actloc | 100 | 100 | 17 | 0.0222856 | 0.150337 | 19333.2 | 158.019 | 2083.53 | 561.378 | 37.5575 | 100.456 | — | — |
| warehouse_bottom | actloc_single | 100 | 100 | 21 | 0.0250432 | 0.147568 | 114199 | 178.998 | 13727.6 | 7512.54 | 61.627 | 169.202 | — | — |
| warehouse_left | optimized_depthmap | 100 | 100 | 7 | 0.0172851 | 0.288152 | 0.0458082 | 33.9389 | 0.0199238 | 0.03514 | 5.72946 | 11.9298 | — | — |
| warehouse_left | optimized_none | 100 | 100 | 5 | 0.0157411 | 0.21179 | 7255.83 | 158.802 | 725.583 | 0.0388493 | 17.1335 | 3.22714 | — | — |
| warehouse_left | actloc | 100 | 100 | 43 | 0.0220503 | 0.108728 | 94092.2 | 179.038 | 14544.6 | 32695.1 | 61.1443 | 152.179 | — | — |
| warehouse_left | actloc_single | 100 | 100 | 36 | 0.0265074 | 0.114136 | 31216.3 | 166.383 | 5041.97 | 6823.69 | 55.5243 | 152.389 | — | — |
| warehouse_right | optimized_depthmap | 100 | 100 | 2 | 0.0133951 | 0.0706777 | 2378.71 | 59.2006 | 237.871 | 0.0379098 | 6.21987 | 4.98285 | — | — |
| warehouse_right | optimized_none | 100 | 100 | 1 | 0.0152169 | 0.0811905 | 28950.9 | 79.3607 | 2895.09 | 0.0450841 | 7.96331 | 1.76482 | — | — |
| warehouse_right | actloc | 100 | 100 | 25 | 0.0108078 | 0.0794443 | 39346.1 | 142.527 | 5207.27 | 8621.23 | 32.4553 | 92.2266 | — | — |
| warehouse_right | actloc_single | 100 | 100 | 32 | 0.0119087 | 0.11014 | 226124 | 169.463 | 22860.5 | 7143.96 | 59.593 | 148.229 | — | — |
| warehouse_side | optimized_depthmap | 100 | 100 | 2 | 0.0252101 | 0.0968421 | 995.23 | 179.619 | 99.6323 | 0.0910864 | 20.0628 | 0.415674 | — | — |
| warehouse_side | optimized_none | 100 | 100 | 19 | 0.025084 | 0.0895625 | 110091 | 179.822 | 11314.5 | 3906.55 | 62.0005 | 165.84 | — | — |
| warehouse_side | actloc | 100 | 100 | 40 | 0.038278 | 0.236907 | 215339 | 177.422 | 33121.1 | 53332.2 | 81.4578 | 168.108 | — | — |
| warehouse_side | actloc_single | 100 | 100 | 35 | 0.0327515 | 0.192243 | 244196 | 176.464 | 31893 | 50813.3 | 78.9515 | 171.601 | — | — |

### r2_a20 · planning times for the archived paths

| Route | Policy | Scene/model s | Preprocess + inference s | Pointing s | Prefilter ms | Optimize ms | Measured total ms | Empty crops | Retained points |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| warehouse_mid | optimized_depthmap | — | — | — | 121.725 | 76.3757 | 198.101 | — | — |
| warehouse_mid | optimized_none | — | — | — | 0 | 595.554 | 595.554 | — | — |
| warehouse_mid | actloc | 0.30673 | 4.81096 | 4.81432 | — | — | — | 0 | 3757 |
| warehouse_mid | actloc_single | 0.322116 | 5.88227 | 5.88607 | — | — | — | 0 | 3757 |
| warehouse_top | optimized_depthmap | — | — | — | 136.554 | 92.7146 | 229.268 | — | — |
| warehouse_top | optimized_none | — | — | — | 0 | 594.115 | 594.115 | — | — |
| warehouse_top | actloc | 0.30673 | 8.35876 | 8.36171 | — | — | — | 0 | 3757 |
| warehouse_top | actloc_single | 0.322116 | 7.66836 | 7.67129 | — | — | — | 0 | 3757 |
| warehouse_diagonal | optimized_depthmap | — | — | — | 118.146 | 78.2827 | 196.429 | — | — |
| warehouse_diagonal | optimized_none | — | — | — | 0 | 598.762 | 598.762 | — | — |
| warehouse_diagonal | actloc | 0.30673 | 7.95519 | 7.959 | — | — | — | 2 | 3757 |
| warehouse_diagonal | actloc_single | 0.322116 | 7.33359 | 7.33658 | — | — | — | 2 | 3757 |
| warehouse_bottom | optimized_depthmap | — | — | — | 117.644 | 81.5634 | 199.207 | — | — |
| warehouse_bottom | optimized_none | — | — | — | 0 | 659.159 | 659.159 | — | — |
| warehouse_bottom | actloc | 0.30673 | 8.24448 | 8.24745 | — | — | — | 3 | 3757 |
| warehouse_bottom | actloc_single | 0.322116 | 6.78198 | 6.78489 | — | — | — | 3 | 3757 |
| warehouse_left | optimized_depthmap | — | — | — | 110.658 | 74.4849 | 185.143 | — | — |
| warehouse_left | optimized_none | — | — | — | 0 | 603.698 | 603.698 | — | — |
| warehouse_left | actloc | 0.30673 | 7.35332 | 7.35633 | — | — | — | 0 | 3757 |
| warehouse_left | actloc_single | 0.322116 | 4.63672 | 4.64037 | — | — | — | 0 | 3757 |
| warehouse_right | optimized_depthmap | — | — | — | 116.97 | 72.3694 | 189.34 | — | — |
| warehouse_right | optimized_none | — | — | — | 0 | 599.662 | 599.662 | — | — |
| warehouse_right | actloc | 0.30673 | 7.88401 | 7.88699 | — | — | — | 0 | 3757 |
| warehouse_right | actloc_single | 0.322116 | 4.85577 | 4.85934 | — | — | — | 0 | 3757 |
| warehouse_side | optimized_depthmap | — | — | — | 103.416 | 48.8461 | 152.262 | — | — |
| warehouse_side | optimized_none | — | — | — | 0 | 597.521 | 597.521 | — | — |
| warehouse_side | actloc | 0.30673 | 6.79246 | 6.79566 | — | — | — | 4 | 3757 |
| warehouse_side | actloc_single | 0.322116 | 4.86221 | 4.8658 | — | — | — | 4 | 3757 |
