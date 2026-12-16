% validation_07 Part 1 renders on the CURRENT sim2real (run from matlab -batch, see run_val.ps1).
%   b   : current pipeline (K16 exe, mono stage, 128 spp), all 10 poses
%   c   : high-sample reference, same pipeline at 1024 spp, all 10 poses
%   a1  : original SETTINGS on the current code for the 4 tilted poses (61 wavelengths per ray via
%         build_nir_s2r, 61-band camera stage), because the original commit 5f185b2 cannot tilt
% The pure original (commit 5f185b2, nadir poses) is val_render_orig.m in a worktree.
% Every render goes through s2r.renderLocal's gates. Stop between frames: sim2real/work/STOP_SWEEP.
cd([getenv('USERPROFILE') '\projects\dbvf_studies\sim2real']);
startup_sim2real;                             % renderPayloadPoses runs s2r.isetInit (no workspace clear)
tt = [getenv('USERPROFILE') '\projects\dbvf_studies\tracking_tests\frame_following'];
dataDir = fullfile(tt, 'results', 'validation_07', 'data');
out = fullfile(tt, 'renders', 'validation_07');
common = {'Rings', '0.055:0.075,0.095:0.125,0.130:0.148@k7', 'Floor', '0.010:0.025', 'KeepExr', true};
which = getenv('VAL_SETS'); if isempty(which), which = 'b,c,a1'; end
sets = strsplit(which, ',');
k16 = [getenv('USERPROFILE') '\projects\pbrt-v4-cu129\build_nir_k16\pbrt.exe'];
s61 = [getenv('USERPROFILE') '\projects\pbrt-v4-cu129\build_nir_s2r\pbrt.exe'];
for s = sets
    tS = tic;
    switch s{1}
        case 'b'
            setenv('PBRT_EXE', k16); setenv('S2R_LINT_LAMBDA_PER_RAY', getenv('VAL_KMODEL'));
            s2r.renderPayloadPoses(fullfile(dataDir, 'val10.csv'), fullfile(out, 'b_current'), common{:});
        case 'c'
            setenv('PBRT_EXE', k16); setenv('S2R_LINT_LAMBDA_PER_RAY', getenv('VAL_KMODEL'));
            s2r.renderPayloadPoses(fullfile(dataDir, 'val10.csv'), fullfile(out, 'c_ref1024'), common{:}, 'Spp', 1024);
        case {'cap327680', 'cap524288', 'cap1048576', 'cap1179648'}
            % Part 2 speed pass: queue cap (wavefront passes) vs s/frame and measured VRAM / host commit,
            % 3 poses (10, 4, 2 m nadir), K16, 128 spp, K16 lint model
            setenv('PBRT_EXE', k16); setenv('S2R_LINT_LAMBDA_PER_RAY', getenv('VAL_KMODEL'));
            setenv('PBRT_MAX_SAMPLES', s{1}(4:end));
            s2r.renderPayloadPoses(fullfile(dataDir, 'val_cap3.csv'), fullfile(out, s{1}), common{:});
        case 'spp64'
            % Part 2 speed pass: 64 spp (speed-up plan item 7) on all 10 poses, scored against c like b
            setenv('PBRT_EXE', k16); setenv('S2R_LINT_LAMBDA_PER_RAY', getenv('VAL_KMODEL'));
            s2r.renderPayloadPoses(fullfile(dataDir, 'val10.csv'), fullfile(out, 'b_spp64'), common{:}, 'Spp', 64);
        case 'a1'
            setenv('PBRT_EXE', s61); setenv('S2R_LINT_LAMBDA_PER_RAY', '');   % default model for 61 wavelengths
            s2r.renderPayloadPoses(fullfile(dataDir, 'val_tilt4.csv'), fullfile(out, 'a1_origsettings_tilt'), common{:}, 'Mono', false);
    end
    fprintf('[val] set %s done in %.1f s\n', s{1}, toc(tS));
end
