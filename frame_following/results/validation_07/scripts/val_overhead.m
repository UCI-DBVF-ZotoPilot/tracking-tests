% validation_07 speed pass: time the per-frame MATLAB steps around pbrt that renderPayloadPoses repeats
% for every frame (piRead of the scene, piWrite of the recipe, camera stage from a kept EXR, mjpeg stage).
% CPU only, no pbrt. piWrite goes to a scratch output folder, not the render folder.
cd([getenv('USERPROFILE') '\projects\dbvf_studies\sim2real']); startup_sim2real; s2r.isetInit();
p = s2r.paths();
src = fullfile(p.scenes, 'payload_grass', 'payload_grass.pbrt');
scratch = fullfile(piRootPath, 'local', 'val07_timing', 'payload_grass.pbrt');
fr = [getenv('USERPROFILE') '\projects\dbvf_studies\tracking_tests\frame_following\renders\validation_07\b_current\f0003'];
N = 3; t = struct('piRead', [], 'piWrite', [], 'camera', [], 'mjpeg', []);
pose = jsondecode(fileread(fullfile(fr, 'pose.json')));
M = load(fullfile(fr, 'mono.mat'));
out = fullfile(tempdir, 'val07_overhead');
for k = 1:N
    a = tic; thisR = piRead(src, 'exporter', 'Copy'); t.piRead(k) = toc(a);
    thisR.set('outputfile', scratch);
    thisR.set('from', pose.camera_from_m(:)'); thisR.set('to', pose.camera_to_m(:)'); thisR.set('up', pose.camera_up(:)');
    a = tic; piWrite(thisR); t.piWrite(k) = toc(a);
    a = tic;
    s2r.twinRender(thisR, out, 'W', 1280, 'H', 800, 'spp', 128, 'meanLuminance', -1, ...
        'radianceScale', pose.radiance_scale, 'mono', true, 'distance_m', pose.height_m - 0.435, ...
        'exposure_s', pose.exposure_s, 'monoIn', struct('S', double(M.S), 'bandW', M.bandW, 'wave', M.wave));
    t.camera(k) = toc(a);
    a = tic; s2r.mjpegStage(fullfile(out, '2_sensor_dn.png')); t.mjpeg(k) = toc(a);
end
fn = fieldnames(t);
for i = 1:numel(fn), fprintf('[overhead] %s: %s s\n', fn{i}, mat2str(t.(fn{i}), 3)); end
fid = fopen([getenv('USERPROFILE') '\projects\dbvf_studies\tracking_tests\frame_following\results\validation_07\data\overhead.json'], 'w');
fprintf(fid, '%s', jsonencode(t)); fclose(fid);
rmdir(fullfile(piRootPath, 'local', 'val07_timing'), 's');
