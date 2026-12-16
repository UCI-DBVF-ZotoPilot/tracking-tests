% validation_07 Part 1, set a: the ORIGINAL setup, i.e. sim2real commit 5f185b2 (2026-12-08) checked out
% as a worktree (%USERPROFILE%\projects\dbvf_studies\sim2real_orig_e76f256), run with that commit's
% own code: 61 wavelengths per ray (build_nir_s2r via its config/sim2real.local.json), 61-band camera
% stage, old EXR reader, optics stage with the 0.3 % magnification, no lint cache, spp >= 80 GPU rule.
% It has no attitude columns, so only the 6 nadir poses. PYTHONPATH points at the worktree's python/
% (identical to the main checkout's since 5f185b2) so scenes land in the worktree's work/.
% Stop between frames: sim2real_orig_e76f256\work\STOP_SWEEP (the worktree's own).
cd([getenv('USERPROFILE') '\projects\dbvf_studies\sim2real_orig_e76f256']);
startup_sim2real;
tt = [getenv('USERPROFILE') '\projects\dbvf_studies\tracking_tests\frame_following'];
tS = tic;
csv = getenv('VAL_ORIG_CSV'); if isempty(csv), csv = 'val_nadir6.csv'; end   % smoke: val_nadir1.csv
s2r.renderPayloadPoses(fullfile(tt, 'results', 'validation_07', 'data', csv), ...
    fullfile(tt, 'renders', 'validation_07', 'a_orig_e76f256'), ...
    'Rings', '0.055:0.075,0.095:0.125,0.130:0.148@k7', 'Floor', '0.010:0.025', 'KeepExr', true);
fprintf('[val] set a done in %.1f s\n', toc(tS));
