% validation_07: the OV9281's QE-weighted signal of every kept radiance EXR, for the pixel comparison
% (val_analyze.py). S = s2r.readMonoEXR(radiance.exr, pose radiance_scale): the same signal the mono
% camera stage starts from (sum_b photons_b x QE_b x band width), on the 1344 x 840 overscan grid.
% Writes fNNNN/mono.mat (S, single) next to each radiance.exr. CPU only, no pbrt.
cd([getenv('USERPROFILE') '\projects\dbvf_studies\sim2real']); startup_sim2real; s2r.isetInit();
root = [getenv('USERPROFILE') '\projects\dbvf_studies\tracking_tests\frame_following\renders\validation_07'];
exrs = dir(fullfile(root, '**', 'radiance.exr'));
for i = 1:numel(exrs)
    d = exrs(i).folder; out = fullfile(d, 'mono.mat');
    if isfile(out), continue; end
    pose = jsondecode(fileread(fullfile(d, 'pose.json')));
    S = single(s2r.readMonoEXR(fullfile(d, 'radiance.exr'), pose.radiance_scale)); %#ok<NASGU>
    save(out, 'S', '-v7');
    fprintf('[mono] %s\n', out);
end
