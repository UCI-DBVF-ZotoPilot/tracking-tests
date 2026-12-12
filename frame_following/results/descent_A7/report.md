# Frame following: descent_A7

40 frames, t 0.00-6.00 s, height 10.0 -> 2.0 m, 128 spp, rings `0.055:0.075,0.095:0.125,0.130:0.148@k7`, true ID k = 7. A found centre more than 10 px from truth counts as wrong.

| run | found / frames | wrong | centre error median / max px | modes | ms median (ROI) | ID frames accepted (wrong) | vote final | vote right from frame | longest gap |
|---|---|---|---|---|---|---|---|---|---|
| tracker | 40 / 40 | 0 | 0.25 / 0.46 | {'full': 38, 'roi': 2} | 136.9 (1.4) | 40 (0) | 7 | 0 | 0 |
| tracker_cv | 40 / 40 | 0 | 0.25 / 0.46 | {'full': 21, 'roi': 19} | 136.3 (3.5) | 40 (0) | 7 | 0 | 0 |
| per_frame | 40 / 40 | 0 | 0.25 / 0.46 | {'full': 40} | 168.8 (None) | 40 (0) | 7 | 0 | 0 |

![contact sheet](contact_sheet.png)
