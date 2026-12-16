# ActLoc Multi and Single · PIVOT comparison

## Comparison design

| Comparison with PIVOT | Inputs and planning pipeline | Shared stages and isolated change | Output, evidence and reporting decision |
|---|---|---|---|
| ActLoc Multi / Single · actloc, upstream 8614dc4 | Planner landmark xyz, RGB and errors plus 444 mapping poses. Filter, crop and score 108 directions with the HM3D checkpoint. Select with penalty 0.02 or 0. Empty crops hold the prior direction. | Shared centers, timestamps, frontend and localization map. The grid, motion prior, available cues and access to route lookahead differ from PIVOT. | Grid scores, point counts, chosen cells, poses and localization. Report transfer by map and frontend, capture sensitivity and empty-crop counts. Camera budget and timing boundaries need review. |

The native-policy transfer comparison uses the released HM3D checkpoint on seven frozen warehouse camera paths, R1 and R2. In each SIFT or SuperPoint condition, the policies share camera centers, timestamps, calibration, renderer, reference and localizer. ActLoc consumes landmark xyz, RGB, reprojection errors and mapping camera poses. It filters and crops points, predicts scores for 108 directions and selects a cell with penalty 0.02 (Multi) or 0 (Single). The wrapper holds the previous direction on an empty crop. PIVOT uses continuous rotations, neighborhood continuity and optional FIF depth filtering. Both SIFT maps come from the release. SuperPoint maps are triangulated at the 444 reference poses. [ActLoc paper](https://proceedings.mlr.press/v305/li25b.html) · Implementation, parameters and outputs

Review R2-22 and R10-3a.1/3a.3/5. This tests zero-shot warehouse transfer. Lookahead, intrinsic motion limits, available map cues and empty-crop behavior differ. Report per-front-end outcomes and original/recapture sensitivity. R1 SIFT Mid pilot ActLoc recorded 0.455 s scene/model load, 3.801 s combined preprocessing/inference and 3.808 s pointing; the comparable PIVOT file records 11.372 ms prefilter, 9.637 ms optimization and 21.009 ms measured total. These timers have different scopes. A matched end-to-end cost and independent full-pipeline stage breakdown remain open. Pilot stage records

## Archived localization

Rates use every request. Mean errors use registered poses, including finite outliers. Results below use the recapture archive. The original pass is retained for sensitivity analysis.

| Front end | Map | Policy | Requests | Failed | Mean m | Mean ° | Pass <5 m and <10° |
|---|---|---|---:|---:|---:|---:|---:|
| superpoint | r1_a30 | optimized_depthmap | 700 | 0 (0.0%) | 163.4 | 8.9853 | 91.6% |
| superpoint | r1_a30 | optimized_none | 700 | 0 (0.0%) | 189.86 | 12.529 | 89.7% |
| superpoint | r1_a30 | actloc | 700 | 0 (0.0%) | 3.8026e+11 | 24.783 | 74.9% |
| superpoint | r1_a30 | actloc_single | 700 | 0 (0.0%) | 864.21 | 31.594 | 71.4% |
| sift | r1_a30 | optimized_depthmap | 700 | 272 (38.9%) | 0.043997 | 0.29832 | 61.1% |
| sift | r1_a30 | optimized_none | 700 | 280 (40.0%) | 0.047407 | 0.31663 | 60.0% |
| sift | r1_a30 | actloc | 700 | 374 (53.4%) | 0.26796 | 1.5209 | 45.4% |
| sift | r1_a30 | actloc_single | 700 | 393 (56.1%) | 0.25749 | 2.122 | 42.4% |
| superpoint | r2_a20 | optimized_depthmap | 700 | 0 (0.0%) | 441.97 | 6.764 | 93.6% |
| superpoint | r2_a20 | optimized_none | 700 | 0 (0.0%) | 548.04 | 10.695 | 91.7% |
| superpoint | r2_a20 | actloc | 700 | 0 (0.0%) | 3033.4 | 27.383 | 70.0% |
| superpoint | r2_a20 | actloc_single | 700 | 0 (0.0%) | 3139.7 | 28.801 | 71.9% |
| sift | r2_a20 | optimized_depthmap | 700 | 120 (17.1%) | 0.27907 | 1.2882 | 79.6% |
| sift | r2_a20 | optimized_none | 700 | 149 (21.3%) | 0.1585 | 1.355 | 76.6% |
| sift | r2_a20 | actloc | 700 | 274 (39.1%) | 0.29499 | 1.8105 | 59.3% |
| sift | r2_a20 | actloc_single | 700 | 237 (33.9%) | 0.36841 | 1.7026 | 63.6% |

## Original · all seven routes pooled

| features | dataset | routes | subset | method | total | registered | failed | failure_rate | mean_translation_m | mean_rotation_deg | over_1m_rate | over_10deg_rate | success_0.1m_1deg | success_0.25m_2deg | success_0.5m_5deg | success_5m_10deg | success_mean_translation_m | success_mean_rotation_deg |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| superpoint | r1_a30 | 7 | all | optimized_depthmap | 700 | 634 | 66 | 0.0942857 | 180.409 | 9.91204 | 0.07 | 0.0842857 | 0.768571 | 0.792857 | 0.817143 | 0.821429 | 0.0222222 | 0.297478 |
| superpoint | r1_a30 | 7 | all | optimized_none | 700 | 585 | 115 | 0.164286 | 227.156 | 14.9037 | 0.101429 | 0.101429 | 0.715714 | 0.73 | 0.732857 | 0.734286 | 0.0280719 | 0.157919 |
| superpoint | r1_a30 | 7 | all | actloc | 700 | 692 | 8 | 0.0114286 | 3.8466e+11 | 24.8172 | 0.248571 | 0.208571 | 0.712857 | 0.73 | 0.734286 | 0.738571 | 0.0361485 | 0.205373 |
| superpoint | r1_a30 | 7 | all | actloc_single | 700 | 672 | 28 | 0.04 | 891.886 | 32.6926 | 0.271429 | 0.255714 | 0.64 | 0.667143 | 0.67 | 0.675714 | 0.0387329 | 0.222404 |
| sift | r1_a30 | 7 | all | optimized_depthmap | 700 | 319 | 381 | 0.544286 | 0.0403329 | 0.31976 | 0.00142857 | 0 | 0.432857 | 0.445714 | 0.452857 | 0.455714 | 0.0403329 | 0.31976 |
| sift | r1_a30 | 7 | all | optimized_none | 700 | 360 | 340 | 0.485714 | 0.0384132 | 0.32219 | 0 | 0 | 0.481429 | 0.502857 | 0.511429 | 0.514286 | 0.0384132 | 0.32219 |
| sift | r1_a30 | 7 | all | actloc | 700 | 290 | 410 | 0.585714 | 0.201254 | 1.44706 | 0.0114286 | 0.01 | 0.288571 | 0.322857 | 0.382857 | 0.404286 | 0.115198 | 0.912524 |
| sift | r1_a30 | 7 | all | actloc_single | 700 | 278 | 422 | 0.602857 | 0.275854 | 2.3203 | 0.00571429 | 0.0142857 | 0.274286 | 0.314286 | 0.374286 | 0.382857 | 0.0829652 | 0.84723 |
| superpoint | r2_a20 | 7 | all | optimized_depthmap | 700 | 580 | 120 | 0.171429 | 533.254 | 7.91391 | 0.05 | 0.0614286 | 0.688571 | 0.72 | 0.754286 | 0.767143 | 0.025137 | 0.395905 |
| superpoint | r2_a20 | 7 | all | optimized_none | 700 | 580 | 120 | 0.171429 | 655.179 | 12.2727 | 0.0728571 | 0.0785714 | 0.688571 | 0.725714 | 0.748571 | 0.75 | 0.0222141 | 0.25837 |
| superpoint | r2_a20 | 7 | all | actloc | 700 | 692 | 8 | 0.0114286 | 3068.46 | 27.6984 | 0.292857 | 0.274286 | 0.677143 | 0.684286 | 0.687143 | 0.688571 | 0.0206082 | 0.142983 |
| superpoint | r2_a20 | 7 | all | actloc_single | 700 | 628 | 72 | 0.102857 | 3189.36 | 28.5728 | 0.25 | 0.242857 | 0.621429 | 0.627143 | 0.631429 | 0.635714 | 0.0262687 | 0.170955 |
| sift | r2_a20 | 7 | all | optimized_depthmap | 700 | 483 | 217 | 0.31 | 0.285494 | 1.41553 | 0.0285714 | 0.03 | 0.595714 | 0.638571 | 0.654286 | 0.66 | 0.0323 | 0.28559 |
| sift | r2_a20 | 7 | all | optimized_none | 700 | 408 | 292 | 0.417143 | 0.204868 | 1.78919 | 0.0157143 | 0.0214286 | 0.501429 | 0.548571 | 0.557143 | 0.561429 | 0.0357883 | 0.289374 |
| sift | r2_a20 | 7 | all | actloc | 700 | 407 | 293 | 0.418571 | 0.0959715 | 0.955597 | 0.00857143 | 0.0114286 | 0.481429 | 0.528571 | 0.561429 | 0.57 | 0.0590309 | 0.425962 |
| sift | r2_a20 | 7 | all | actloc_single | 700 | 415 | 285 | 0.407143 | 0.40584 | 1.88015 | 0.0142857 | 0.0242857 | 0.49 | 0.538571 | 0.564286 | 0.567143 | 0.0433979 | 0.391638 |

## Recaptured · all seven routes pooled

| features | dataset | routes | subset | method | total | registered | failed | failure_rate | mean_translation_m | mean_rotation_deg | over_1m_rate | over_10deg_rate | success_0.1m_1deg | success_0.25m_2deg | success_0.5m_5deg | success_5m_10deg | success_mean_translation_m | success_mean_rotation_deg |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| superpoint | r1_a30 | 7 | all | optimized_depthmap | 700 | 700 | 0 | 0 | 163.4 | 8.98528 | 0.07 | 0.0842857 | 0.862857 | 0.887143 | 0.911429 | 0.915714 | 0.0214127 | 0.27537 |
| superpoint | r1_a30 | 7 | all | optimized_none | 700 | 700 | 0 | 0 | 189.859 | 12.529 | 0.102857 | 0.102857 | 0.878571 | 0.892857 | 0.895714 | 0.897143 | 0.0258095 | 0.144578 |
| superpoint | r1_a30 | 7 | all | actloc | 700 | 700 | 0 | 0 | 3.80264e+11 | 24.7827 | 0.25 | 0.21 | 0.722857 | 0.74 | 0.744286 | 0.748571 | 0.0358612 | 0.203719 |
| superpoint | r1_a30 | 7 | all | actloc_single | 700 | 700 | 0 | 0 | 864.212 | 31.5945 | 0.272857 | 0.257143 | 0.677143 | 0.705714 | 0.708571 | 0.714286 | 0.0382152 | 0.216279 |
| sift | r1_a30 | 7 | all | optimized_depthmap | 700 | 428 | 272 | 0.388571 | 0.0439966 | 0.298321 | 0.00142857 | 0 | 0.568571 | 0.597143 | 0.607143 | 0.611429 | 0.0439966 | 0.298321 |
| sift | r1_a30 | 7 | all | optimized_none | 700 | 420 | 280 | 0.4 | 0.0474067 | 0.316629 | 0 | 0 | 0.555714 | 0.578571 | 0.588571 | 0.6 | 0.0474067 | 0.316629 |
| sift | r1_a30 | 7 | all | actloc | 700 | 326 | 374 | 0.534286 | 0.267963 | 1.5209 | 0.0128571 | 0.0114286 | 0.332857 | 0.371429 | 0.432857 | 0.454286 | 0.106628 | 0.845804 |
| sift | r1_a30 | 7 | all | actloc_single | 700 | 307 | 393 | 0.561429 | 0.257488 | 2.12195 | 0.00571429 | 0.0142857 | 0.304286 | 0.352857 | 0.414286 | 0.424286 | 0.0828153 | 0.786033 |
| superpoint | r2_a20 | 7 | all | optimized_depthmap | 700 | 700 | 0 | 0 | 441.972 | 6.76399 | 0.0528571 | 0.0642857 | 0.855714 | 0.888571 | 0.922857 | 0.935714 | 0.0240805 | 0.337516 |
| superpoint | r2_a20 | 7 | all | optimized_none | 700 | 700 | 0 | 0 | 548.044 | 10.6948 | 0.0771429 | 0.0828571 | 0.855714 | 0.892857 | 0.915714 | 0.917143 | 0.0207138 | 0.223129 |
| superpoint | r2_a20 | 7 | all | actloc | 700 | 700 | 0 | 0 | 3033.39 | 27.3831 | 0.292857 | 0.274286 | 0.688571 | 0.695714 | 0.698571 | 0.7 | 0.0204591 | 0.142561 |
| superpoint | r2_a20 | 7 | all | actloc_single | 700 | 700 | 0 | 0 | 3139.68 | 28.8006 | 0.27 | 0.262857 | 0.702857 | 0.71 | 0.714286 | 0.718571 | 0.0253502 | 0.160578 |
| sift | r2_a20 | 7 | all | optimized_depthmap | 700 | 580 | 120 | 0.171429 | 0.279067 | 1.28816 | 0.0314286 | 0.0328571 | 0.721429 | 0.772857 | 0.79 | 0.795714 | 0.0335432 | 0.260866 |
| sift | r2_a20 | 7 | all | optimized_none | 700 | 551 | 149 | 0.212857 | 0.158499 | 1.35504 | 0.0157143 | 0.0214286 | 0.701429 | 0.751429 | 0.761429 | 0.765714 | 0.03323 | 0.243217 |
| sift | r2_a20 | 7 | all | actloc | 700 | 426 | 274 | 0.391429 | 0.294989 | 1.81046 | 0.0128571 | 0.0157143 | 0.5 | 0.551429 | 0.584286 | 0.592857 | 0.0593169 | 0.418654 |
| sift | r2_a20 | 7 | all | actloc_single | 700 | 463 | 237 | 0.338571 | 0.368413 | 1.70258 | 0.0142857 | 0.0242857 | 0.552857 | 0.605714 | 0.632857 | 0.635714 | 0.0435524 | 0.367442 |


## Pilot sanity evidence

On r1_a30, PIVOT localized more queries. ActLoc had smaller average errors on the 45 positions with a model prediction and two registered estimates. Neighboring camera poses are strongly correlated. This single trajectory gives no estimate of variation across routes.

| r1_a30, warehouse_mid | Registered | Below 0.1 m and 1° | Below 5 m and 10° | Mean over registered poses | Mean below 5 m and 10° |
|---|---:|---:|---:|---:|---:|
| PIVOT | 57/100 | 54/100 | 57/100 | 0.0314 m, 0.189° | 0.0314 m, 0.189° |
| ActLoc with hold | 52/100 | 45/100 | 51/100 | 0.2829 m, 1.017° | 0.0431 m, 0.247° |

Both registered 49 positions. Eight registered only for PIVOT, three only for ActLoc and 40 for neither. At sample 55 the crop was empty and ActLoc held the previous view. COLMAP returned a pose with 12.51 m and 40.27° error. This counts as registered in the PIVOT convention and unsuccessful under ActLoc's planning threshold. It explains most of the gap in the unconditional registered means.

| r1_a30 subset | PIVOT | ActLoc |
|---|---:|---:|
| Registered on 90 nonempty crops | 53/90 | 48/90 |
| Registered on 10 empty crops | 4/10 | 4/10 |
| Below 5 m and 10° on 10 empty crops | 4/10 | 3/10 |
| Mean on 45 jointly registered nonempty crops | 0.0222 m, 0.188° | 0.0166 m, 0.172° |

All r1 metrics · Paired r1 queries

The r2_a20 smoke test sampled indices 0, 24, 49, 74 and 99 after full-sequence planning. Both methods registered three images. Only indices 49 and 74 registered for both methods. PIVOT also registered 24, and ActLoc also registered 99. All six estimates passed the tightest threshold. The five sampled positions had nonempty crops. Summary · Pairs

## Run evidence on the VM

| Run | Path relative to the existing FIF checkout |
| --- | --- |
| matrix | act_map_exp/trace_actloc/matrix |
| r1-mid | act_map_exp/trace_actloc/r1_a30-mid |
| r2-mid | act_map_exp/trace_actloc/r2_a20-mid |
| r2-smoke | act_map_exp/trace_actloc/r2_a20-smoke |
| recaptured | act_map_exp/trace_actloc/matrix/recovery |
