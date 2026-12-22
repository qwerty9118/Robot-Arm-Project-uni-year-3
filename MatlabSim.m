% function [configSoln] = CartesianMover6(X,Y,Z,A,B,C,node,num)
% CartesianMover6 Summary of this function goes here
	% Detailed explanation goes here

% Subscribe to joint_states, create publisher
% sub_js = ros2subscriber(node,'/joint_states');
% pub = ros2publisher(node,"/joint_demands", "sensor_msgs/JointState");

X = -0.2;	% Forward and back (X direction of base point)
Y = 0.1;		% Left and right (Y direction of base point)
Z = 0.4425;	% Up and down (Z direction of base point)
A = 0;		% Rotation about base point's X
B = pi;	% Rotation about base point's Y
C = pi;		% Rotation about base point's Z

num = 4;

mover6 = importrobot('CPMOVER6.urdf');

% Publish number of points in line
% pubNum = ros2publisher(node,"/num_points", "std_msgs/Int16");
% msgNum = ros2message(pubNum);
% msgNum.data = int16(num);
% send(pubNum, msgNum);


% get current joint angles
currentConfig = mover6.homeConfiguration;
% pos = receive(sub_js).position';
% currentConfig(1).JointPosition = pos(1);
% currentConfig(2).JointPosition = pos(2);
% currentConfig(3).JointPosition = pos(3);
% currentConfig(4).JointPosition = pos(4);
% currentConfig(5).JointPosition = pos(5);
% currentConfig(6).JointPosition = pos(6);

%get current XYZABC
currentTform=getTransform(mover6,currentConfig,'link6','base_link');
currentTrans=tform2trvec(currentTform);
currentRot=tform2eul(currentTform);

%make a line of num points
transLine = [linspace(currentTrans(1), X, num)' linspace(currentTrans(2), Y, num)' linspace(currentTrans(3), Z, num)'];
rotLine = [linspace(currentRot(1), A, num)' linspace(currentRot(2), B, num)' linspace(currentRot(3), C, num)'];

%ik.SolverParameters
weights = [0.25 0.25 0.25 1 1 1];
initialGuess = currentConfig;%mover6.homeConfiguration;
ik = inverseKinematics('RigidBodyTree', mover6);

Tform = trvec2tform(transLine(1,:)) * eul2tform(rotLine(1,:));

configSoln = ik('link6', Tform, weights, currentConfig);

nextGuess = configSoln;

% configSoln(1).JointPosition

% position = [configSoln(1).JointPosition  configSoln(2).JointPosition  ...
%     configSoln(3).JointPosition  configSoln(4).JointPosition  ...
%     configSoln(5).JointPosition  configSoln(6).JointPosition]

% currentConfig(1).JointPosition = position(1);
% currentConfig(2).JointPosition = position(2);
% currentConfig(3).JointPosition = position(3);
% currentConfig(4).JointPosition = position(4);
% currentConfig(5).JointPosition = position(5);
% currentConfig(6).JointPosition = position(6);


% Check to see if close to a singularity

% Method 1:
% Multiply by jacobian to make it not go to infinity (or something)
% Or just avoid that point by moving the desired point up a bit (or something)

% Method 2:
% Check which type of singularity (?)
% Lock one of the joints to remove a degree of freedom
% Calculate inverse kinematics using one less degree of freedom (using a model with one of the joints locked, I think?)


% show(mover6, currentConfig)

% nextGuess = initialGuess;
% nextGuess = mover6.homeConfiguration;

for i = 1:num
	
    currentGuess = nextGuess;
	
    Tform = trvec2tform(transLine(i,:)) * eul2tform(rotLine(i,:));
    configSoln = ik('link6', Tform, weights, currentGuess);
	
    nextGuess = configSoln;
	
    position = [configSoln(1).JointPosition  configSoln(2).JointPosition  ...
        configSoln(3).JointPosition  configSoln(4).JointPosition  ...
        configSoln(5).JointPosition  configSoln(6).JointPosition];
	
	currentConfig(1).JointPosition = position(1);
	currentConfig(2).JointPosition = position(2);
	currentConfig(3).JointPosition = position(3);
	currentConfig(4).JointPosition = position(4);
	currentConfig(5).JointPosition = position(5);
	currentConfig(6).JointPosition = position(6);
	%mover6.
	
	
	geoJacob = geometricJacobian(mover6, currentConfig, "link6");
	singularValues = svd(geoJacob);
	if singularValues(6) <= 0.005
		
	end
	
	
	show(mover6, currentConfig);
	
	
    % msg = ros2message(pub);
	
    % msg.Name = [configSoln(1).JointName, configSoln(2).JointName, configSoln(3).JointName, configSoln(4).JointName, configSoln(5).JointName, configSoln(6).JointName];
    % msg.position = position;
	
    % showdetails(msg)
	
    % send(pub, msg);
	
    pause(0.5)
	
	
end



%end






