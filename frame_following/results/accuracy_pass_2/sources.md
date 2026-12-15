# Accuracy pass 2: reading list

Found by web search on 2026-12-14. "Tried" means measured on our four rendered sequences (`report.md`).
Accuracy figures quoted from a source are the authors' own claims, not re-measured by us, unless the
entry says so.

## Circle / ring centre: eccentricity and parallax

| source | idea worth taking | tried? result |
|---|---|---|
| Liebold & Maas, *Eccentricity correction methods for circular targets in perspective projection*, ISPRS Archives XLVIII-2-W7 (2024). [pdf](https://isprs-archives.copernicus.org/articles/XLVIII-2-W7-2024/65/2024/isprs-archives-XLVIII-2-W7-2024-65-2024.pdf) | The imaged ellipse's centre is not the image of the circle's centre ("eccentricity"). Corrections can be applied to the observations or inside the model, and one variant also estimates the radius. | **Measured, not needed.** We projected every physical edge exactly. Eccentricity is ≤ 0.10 px on all 601 frames (max 0.098 px, low down; `analyse` in report.md), against our 0.15 px median error. Near nadir it is negligible. |
| Wang, Chern & Alexa, *Center of circle after perspective transformation*, arXiv:1902.04541 (2019). [pdf](https://arxiv.org/pdf/1902.04541.pdf) | Two concentric circles fix the projected centre in closed form (an eigenproblem), which one ellipse cannot. | **Not used.** It assumes coplanar circles. Our rings lie on a 24° cone, 3.8 cm apart in height, so the concentric-pair constraint is violated by parallax, not by eccentricity (see the next row). |
| *Unbiased estimator of circle centres under lens distortion* (moments of conics), arXiv:2403.04583 (2024). [html](https://arxiv.org/html/2403.04583v2) | Eccentricity corrections break under lens distortion. Use a closed form built from conic moments. | **Not needed.** Refitting in undistorted px gave the same centre error as the raw fit (detector_eval, 214 poses: median 0.25 vs 0.27 px after fix 1). Distortion is mild (k1 0.04) and the marker is small. |
| Shen et al., *Quasi-eccentricity error modeling and compensation in vision metrology*, Meas. Sci. Technol. 29 045006 (2018). [abstract](https://ui.adsabs.harvard.edu/abs/2018MeScT..29d5006S/abstract) | Distortion plus perspective gives a "quasi-eccentricity", corrected iteratively. | Not needed, for the same reason. |
| **Our finding (no paper):** parallax between rings at different heights | On the funnel cone, the painted edges sit at z 0.39-0.43 m (mesh profile). Off nadir each edge's centre is offset by f·d·Δz/D², up to 2.0 px from the axis point at 2.5 m (max 2.02 px over 601 frames, rim/hole edges). Which edges the group holds changes with height, so the median wanders: this is the "wave". | **Prototyped (`proto_parallax.py`), not shipped.** A per-edge correction from labels gives 0.03 px on exact ellipses. On real fits it made results worse (0.15 → 0.26 px median), because residual edge biases stop cancelling. Dropping the rim and floor edges instead helps below 4 m (p95 0.27 → 0.15 px) but hurts at 10 m. Both need ring labelling in the detector, which is a design decision. |

## Ring fiducials

| source | idea worth taking | tried? result |
|---|---|---|
| Calvet, Gurdjos, Griwodz & Gasparini, *Detection and accurate localization of circular fiducials under highly challenging conditions* (CCTag), CVPR 2016. [pdf](https://openaccess.thecvf.com/content_cvpr_2016/papers/Calvet_Detection_and_Accurate_CVPR_2016_paper.pdf), [code](https://github.com/poparteu/CCTag) | Concentric rings, located through the image-of-the-centre constraint, plus a final refinement that maximises gradient agreement along the rings rather than trusting the thresholded contours. Robust to motion blur. | **Adopted in part:** fix 1 refits each ring on gradient-maximum points (median 0.245 → 0.151 px). CCTag's projective centre constraint assumes coplanar rings, as Wang et al. does, so it was not used. |
| Krajník et al., *A practical multirobot localization system* (WhyCon), J. Intell. Robot. Syst. (2014). [pdf](https://robotica.dc.uba.ar/public/papers/krajnik2014.pdf); Lightbody et al., *WhyCode* (SAC 2017). [pdf](https://core.ac.uk/download/77000108.pdf) | A black-white annulus found by flood fill from the last known position (an O(ROI) tracker), with sub-pixel centres from the segment's moments, and the ID coded as a binary necklace on the ring. | **Already equivalent:** our ROI tracker. A moment-based centre over a whole filled band would average both edges of a band, cancelling the inner/outer bias we still see. Not tried: it needs a band segmentation. Listed as next step 2 in `report.md`. |
| Bergamasco et al., *RUNE-Tag* (CVPR 2011; TPAMI 2016). [pdf](https://cvg.cit.tum.de/_media/spezial/bib/bergamasco-pami16.pdf) | Many small dots on concentric rings, giving redundant point correspondences and occlusion resilience. Pose from PnP on refined dot centres. | Not tried: it would change the payload design. Relevant if partial occlusion by the drone's shadow (known miss at 7-10 m) becomes a priority. |
| Springer & Kyas, *Autonomous drone landing with fiducial markers and a gimbal-mounted camera* (AprilTag vs WhyCode), arXiv:2203.10180 (2022). [pdf](https://arxiv.org/pdf/2203.10180v2) | A real-flight comparison. The circular marker's orientation ambiguity matters for pose; position from both families is accurate. | Context only. Our marker's yaw comes from the ID sectors' phase. |

## Drone precision landing on markers: accuracy vs altitude

| source | idea worth taking | tried? |
|---|---|---|
| *Double-layered nested ArUco marker with IMU-fused altitude*, Drones 9(1) 57 (2025). [link](https://mdpi.com/2504-446X/9/1/57) | Nested markers keep detection from high to low altitude; fusing IMU and vision altitude improves touchdown. | Context. Our rings already nest (5 edges, a 2-150 px range). |
| Long-duration autonomous rotorcraft with AprilTag bundles, arXiv:1908.06381. [pdf](https://arxiv.org/pdf/1908.06381) | Real-flight tag position error ~0.32 m at 4 m approach, < 0.1 m at the end of the descent. Error grows with distance. | Context. Our twin gives 0.15 px ≈ 0.6 mm at 4 m, three orders of magnitude below that. The gap is exactly what the trust metric warns about: real flights add attitude, timing and calibration error. |
| Precision landing on a moving platform outdoors, arXiv:2209.14436. [pdf](https://arxiv.org/pdf/2209.14436) | Outdoor lighting and motion dominate the marker error budget. | Context for the trust gaps (exposure, shadow). |

## Sub-pixel edges and ellipse fitting

| source | idea worth taking | tried? result |
|---|---|---|
| Grompone von Gioi & Randall, *A sub-pixel edge detector: an implementation of the Canny/Devernay algorithm*, IPOL 7 (2017) 347-372. [article](https://www.ipol.im/pub/art/2017/216/article.pdf) | A gradient-maximum point along the gradient direction, with a parabolic peak over 3 samples. Devernay's correction removes the staircase bias of the maximum. | **Adopted (fix 1):** gradient maximum along the ellipse normal, with a parabolic peak. Inner-edge residuals went from +0.17 to about 0 px. |
| Trujillo-Pino et al., *Accurate subpixel edge location based on partial area effect*, Image Vis. Comput. 31 (2013) 72-90. [pdf](https://accedacris.ulpgc.es/bitstream/10553/43474/1/accurate_subpixel_edge_location.pdf) | An edge model that integrates pixel areas and estimates position, curvature and contrast. It handles *closely spaced edges*, which is our remaining problem (2 cm bands are 1.9 px at 10 m). | **Not tried (time).** Best candidate for the outer-edge residual (−0.2 to −0.46 px). CPU cost is moderate. |
| Ouellet & Hébert, *Precise ellipse estimation without contour point extraction*, Mach. Vis. Appl. 21 (2009). Cited from memory: link not checked. | Fit the dual conic directly to the image gradients in the ring's neighbourhood, with no edge points and so no threshold or peak bias. Reported as more accurate than point-based fits on blurred small ellipses. | **Not tried.** It is a direct replacement for fix 1's point refit. Next step 1 in `report.md`. |
| Kanatani et al., *Hyper-renormalization* / KCR bound (2012-2016). [pdf](https://iim.cs.tut.ac.jp/member/kanatani/papers/echyper.pdf) | `cv2.fitEllipse` (algebraic) is biased at high noise; hyper-renormalization or ML reaches the KCR bound. | **Not needed:** our points are low-noise (sub-pixel peaks, 96 samples). The algebraic-fit bias is far below the edge-model bias above. |
| Rockett, *The accuracy of sub-pixel localisation in the Canny edge detector*, BMVC 1999. [pdf](https://bmva-archive.org.uk/bmvc/1999/papers/39.pdf) | Gradient-peak localisation has a sampling bias that depends on sub-pixel phase and edge orientation. | **Checked:** no correlation between the error and the true centre's pixel phase (|r| ≤ 0.05 on 601 frames). |

## High-rate ROI tracking

| source | idea worth taking | tried? |
|---|---|---|
| Ishii & Ishikawa, 1 ms target tracking (J. RSJ 17(2), 1999); Senoo et al., *High-speed vision and its applications* (J. Robot. Mechatron. 26(3), 2014). [link](https://www.jstage.jst.go.jp/article/jrobomech/26/3/26_287/_article/-char/en) | At high frame rate the inter-frame motion is small, so a small ROI plus a moment or centroid update is enough. Full search only on loss. | Our tracker is this already. The refit adds about 0.4 ms per ROI frame (2.16 → 2.57 ms median on the laptop). That keeps the Orin Nano estimate (4-6x slower) at about 10-15 ms in Python, so C++ is still needed for 100 FPS, as before. |

## Sim-to-real trust of synthetic camera data

| source | idea worth taking | used in the trust metric |
|---|---|---|
| Elmquist, Serban & Negrut, *A performance-based methodology to assess the sim-to-real gap for camera simulation*, arXiv:2208.01022 (2022). [pdf](https://arxiv.org/pdf/2208.01022.pdf) | Judge a camera simulator by the **task algorithm's output difference** between sim and real, not by pixel similarity. Intra-domain baselines (sim vs sim, real vs real) give the expected spread. | **Yes:** the metric is detector-level: centre error, detection, ID and continuity, not image similarity. Without real footage we can't compute sim-vs-real; we compute the **sim-vs-perturbed-sim** spread over each gap's plausible range as the bound. |
| Chen & Negrut, *Instance Performance Difference: a metric to measure the sim-to-real gap in camera simulation*, arXiv:2411.07375 (2024). [pdf](https://arxiv.org/pdf/2411.07375) | A per-instance difference in the algorithm's output (not a dataset average). | **Yes:** the per-frame, per-height-band bounds. |
| Elmquist et al., *Camera simulation for robot simulation: how important are various camera model components?*, arXiv:2211.08599 (2022). [pdf](https://arxiv.org/pdf/2211.08599) | Ablate camera-model components (distortion, ISP, auto-exposure, noise) and rank them by the change in the task metric. | **Yes:** that is exactly the perturbation harness, one gap at a time. |
| SA-fidelity / task-specific fidelity (Chalmers) and SADGE (2026), [hf](https://huggingface.co/papers/2605.22467.md) | Fidelity is task-specific; appearance metrics (SSIM, LPIPS) correlate only loosely with task performance. | Supports not using an image-similarity score. |
| Eversberg & Lambrecht, PBR realism levels vs detector performance (2021). [pmc](https://pmc.ncbi.nlm.nih.gov/articles/PMC8659618) | More physical realism helps only for the factors the task is sensitive to. | Supports weighting each gap by measured sensitivity. |
