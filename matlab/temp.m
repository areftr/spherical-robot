% % 
% show_vis = true;
% if showvis_all
%     visconfig = utils.assign_bool_fields(true, visconfig);
% end
spherical_robot.plot_results(visconfig)

% spherical_robot.animate(simdata_ode)

% valtarget_list =[
%     "Cntc_SimscapeVsAnalytic"
%     "Dyn_SimscapeVsAnalytic"
%     "Cntc_OdeVsAnalytic"
%     "Dyn_OdeVsAnalytic"
%     "Simulators"
% ]; 
% valtarget_list =[
%     "Cntc_SimscapeVsAnalytic"
%     "Kin_SimscapeVsAnalytic"
%     "CtrlKin_SimscapeVsAnalytic"
%     "Dyn_SimscapeVsAnalytic"
%     "Cntc_OdeVsAnalytic"
%     "Kin_OdeVsAnalytic"
%     "CtrlKin_OdeVsAnalytic"
%     "Dyn_OdeVsAnalytic"
%     "Simulators"
% ]; 
% % 
% valdata = spherical_robot.evaluate(valtarget_list);

