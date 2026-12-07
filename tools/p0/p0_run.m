% P0: TP_manual_vrx scripted check drive (Gazebo must be fresh and released)
d = tp_course(fullfile('60-텀프로젝트', 'TP_manual'));
cd(d);
fprintf('pwd = %s\n', pwd);
try
    prof = getpref('ROS_Toolbox', 'ROS_NetworkAddress_Profiles');
    fprintf('Simulink ROS profile DomainID = %d\n', double(prof{1}.DomainID));
catch e
    fprintf('ROS profile read failed: %s\n', e.message);
end
TP_manual_check('vrx');
