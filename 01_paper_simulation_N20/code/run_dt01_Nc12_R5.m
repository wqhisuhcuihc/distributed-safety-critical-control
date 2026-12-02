function result = run_dt01_Nc12_R5(Time,make_video)
%RUN_DT01_NC12_R5 Run the N=20 paper scenario with dt=0.001.

    if nargin < 1 || isempty(Time), Time = 120; end
    if nargin < 2 || isempty(make_video), make_video = false; end
    base_folder = fileparts(mfilename('fullpath'));
    out_dir = fullfile(base_folder,'results');
    if exist(out_dir,'dir') ~= 7, mkdir(out_dir); end

    result = multiagent_main_TAC_N20_cross_v3(Time,false,make_video);
    result_file = fullfile(out_dir,'TAC_N20_dt001_Nc12_final_result.mat');
    save(result_file,'result','-v7.3');

    export_curve_figures(result,fullfile(base_folder,'figures'));
    export_trajectory_snapshots( ...
        result_file, ...
        [],fullfile(base_folder,'trajectory_snapshots'),'off');

    fid = fopen(fullfile(out_dir,'summary.txt'),'w');
    fprintf(fid,'tag=%s\n',result.tag);
    fprintf(fid,'N=%d\nNc=%d\nD0=%.12g\nD=%.12g\nR=%.12g\n', ...
        result.N,result.Nc,result.D0,result.D,result.R);
    fprintf(fid,'alpha=%.12g\nv_bar=%.12g\nv_check=%.12g\n', ...
        result.alpha,result.v_bar,result.v_check);
    fprintf(fid,'M=%d\ndt=%.12g\ne_design=%.12g\n', ...
        result.M,result.dt,result.e_design);
    fprintf(fid,'initial_minimum=%.12g\nminimum_distance=%.12g\n', ...
        result.initial_minimum,result.minimum_distance);
    fprintf(fid,'e_returned=%.12g\nn_max=%d\nn_max_time=%.12g\n', ...
        result.e_returned,result.n_max,result.n_max_time);
    fprintf(fid,'safe=%d\npassed_error=%d\n', ...
        result.safe,result.passed_error);
    fclose(fid);
end
