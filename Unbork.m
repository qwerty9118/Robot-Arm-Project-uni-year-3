

function [configSoln] = Unbork()
%Unbork Sets robot to home position


% Sets up the domain node every time the command is run.
envDomainNode = ros2node("/env_domain_node")


% Subscribe to joint_states, create publisher
sub_js = ros2subscriber(envDomainNode,'/joint_states');
pub = ros2publisher(envDomainNode,"/joint_demands", "sensor_msgs/JointState");

% Subscribe to num_points, create publisher
pubNum = ros2publisher(envDomainNode,"/num_points", "std_msgs/Int16");
msgNum = ros2message(pubNum);

% mover6 = importrobot('CPMOVER6.urdf');


% % get current joint angles
% currentConfig = mover6.homeConfiguration;
% pos = receive(sub_js).position';
% currentConfig(1).JointPosition = pos(1);
% currentConfig(2).JointPosition = pos(2);
% currentConfig(3).JointPosition = pos(3);
% currentConfig(4).JointPosition = pos(4);
% currentConfig(5).JointPosition = pos(5);
% currentConfig(6).JointPosition = pos(6);

% % get current XYZABC
% currentTform=getTransform(mover6,currentConfig,'link6','base_link');
% currentTrans=tform2trvec(currentTform);
% currentRot=tform2eul(currentTform);

% Publish number of points in line
msgNum.data = int16(1);
send(pubNum, msgNum);

% % make a line of num points
% transLine = [linspace(currentTrans(1), X, 1)' linspace(currentTrans(2), Y, 1)' linspace(currentTrans(3), Z, 1)'];
% rotLine = [linspace(currentRot(1), A, 1)' linspace(currentRot(2), B, 1)' linspace(currentRot(3), C, 1)'];
% 
% % ik.SolverParameters
% weights = [0.25 0.25 0.25 1 1 1];
% ik = inverseKinematics('RigidBodyTree', mover6);
% 
% 
% Tform = trvec2tform(transLine(1,:)) * eul2tform(rotLine(1,:));
% configSoln = ik('link6', Tform, weights, mover6.homeConfiguration);

position = [0 0 0 0 0 0]


msg = ros2message(pub);

% msg.Name = [configSoln(1).JointName, configSoln(2).JointName, configSoln(3).JointName, configSoln(4).JointName, configSoln(5).JointName, configSoln(6).JointName];
msg.position = position;

% showdetails(msg)

send(pub, msg);



end






