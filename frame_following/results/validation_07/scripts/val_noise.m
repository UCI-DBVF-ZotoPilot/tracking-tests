% validation_07: separate render differences from sensor noise. CPU only, no pbrt.
% For every kept radiance.exr under renders/validation_07/<set>/fNNNN (sets a, a1, b, c, b_spp64):
%   1. S = s2r.readMonoEXR(exr, pose radiance_scale)  -> fNNNN/mono.mat (also used by val_analyze.py pixels)
%   2. the CURRENT camera stage (s2r.twinRender 'mono' via monoIn, so no pbrt and no EXR re-read) with
%      sensor-noise seeds 1..NSEED and a FIXED exposure: the c reference's exposure_s for that pose, so
%      every set sees the same exposure and the same noise draws; only the render differs.
%      -> renders/validation_07/noise/<set>/fNNNN/sK/{2_sensor_dn.png,3_mjpeg.png}
% The original commit's 0.3 % magnification is NOT applied here (current optics): this isolates the render
% (61 vs 16 wavelengths per ray, spp); the magnification is scored separately on the as-rendered frames.
cd([getenv('USERPROFILE') '\projects\dbvf_studies\sim2real']); startup_sim2real; s2r.isetInit();
root = [getenv('USERPROFILE') '\projects\dbvf_studies\tracking_tests\frame_following\renders\validation_07'];
sets = {'c_ref1024', 'b_current', 'a_orig_e76f256', 'a1_origsettings_tilt', 'b_spp64'};
NSEED = 6;
% small-scale proof: VAL_NOISE_SETS='c_ref1024', VAL_NOISE_FRAMES='f0000', VAL_NOISE_NSEED='2'
if ~isempty(getenv('VAL_NOISE_SETS')), sets = strsplit(getenv('VAL_NOISE_SETS'), ','); end
if ~isempty(getenv('VAL_NOISE_NSEED')), NSEED = str2double(getenv('VAL_NOISE_NSEED')); end
onlyFr = getenv('VAL_NOISE_FRAMES');
p = s2r.paths(); g = s2r.payloadGeometry();
thisR = piRead(fullfile(p.scenes, 'payload_grass', 'payload_grass.pbrt'), 'exporter', 'Copy');
W = 1280; H = 800;
for si = 1:numel(sets)
    fr = dir(fullfile(root, sets{si}, 'f*'));
    for k = 1:numel(fr)
        d = fullfile(fr(k).folder, fr(k).name);
        exr = fullfile(d, 'radiance.exr');
        if ~isfile(exr), continue; end
        if ~isempty(onlyFr) && ~any(strcmp(fr(k).name, strsplit(onlyFr, ','))), continue; end
        pose = jsondecode(fileread(fullfile(d, 'pose.json')));
        cpose = jsondecode(fileread(fullfile(root, 'c_ref1024', fr(k).name, 'pose.json')));
        mf = fullfile(d, 'mono.mat');
        if isfile(mf)
            M = load(mf); S = double(M.S); bandW = M.bandW; wave = M.wave;
        else
            [S, bandW, wave] = s2r.readMonoEXR(exr, pose.radiance_scale);
            S = single(S); save(mf, 'S', 'bandW', 'wave', '-v7'); S = double(S);
        end
        cam = pose.camera_from_m(:)'; to = pose.camera_to_m(:)'; up = pose.camera_up(:)';
        dvec = (to - cam) / cam(3);
        dist = (cam(3) - (g.ring_z_m + g.lift_on_grass_m)) / -dvec(3);
        thisR.set('from', cam); thisR.set('to', to); thisR.set('up', up);
        for s = 1:NSEED
            o = fullfile(root, 'noise', sets{si}, fr(k).name, sprintf('s%d', s));
            if isfile(fullfile(o, '3_mjpeg.png')), continue; end
            rng(s);
            s2r.twinRender(thisR, o, 'W', W, 'H', H, 'spp', 128, 'meanLuminance', -1, ...
                'radianceScale', pose.radiance_scale, 'mono', true, 'distance_m', dist, ...
                'exposure_s', cpose.exposure_s, 'monoIn', struct('S', S, 'bandW', bandW, 'wave', wave));
            s2r.mjpegStage(fullfile(o, '2_sensor_dn.png'));
        end
        fprintf('[noise] %s %s done\n', sets{si}, fr(k).name);
    end
end
