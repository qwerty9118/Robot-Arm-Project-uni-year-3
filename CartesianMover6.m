

function [configSoln] = CartesianMover6(X,Y,Z,A,B,C,node)
%CartesianMover6 Summary of this function goes here
%   Detailed explanation goes here

% Set the distance between points (controls how many points are created)
num2 = 6;


% Subscribe to joint_states, create publisher
sub_js = ros2subscriber(node,'/joint_states');
pub = ros2publisher(node,"/joint_demands", "sensor_msgs/JointState");

% Subscribe to num_points, create publisher
pubNum = ros2publisher(node,"/num_points", "std_msgs/Int16");
msgNum = ros2message(pubNum);

mover6 = importrobot('CPMOVER6.urdf');


%get current joint angles
currentConfig = mover6.homeConfiguration;
pos = receive(sub_js).position';
currentConfig(1).JointPosition = pos(1);
currentConfig(2).JointPosition = pos(2);
currentConfig(3).JointPosition = pos(3);
currentConfig(4).JointPosition = pos(4);
currentConfig(5).JointPosition = pos(5);
currentConfig(6).JointPosition = pos(6);

%get current XYZABC
currentTform=getTransform(mover6,currentConfig,'link6','base_link');
currentTrans=tform2trvec(currentTform);
currentRot=tform2eul(currentTform);

matA = [currentTrans(1), currentTrans(2), currentTrans(3)];
matB = [X, Y, Z];

diffCM = norm(matA - matB)*100

num = floor(diffCM/num2) +1

% Publish number of points in line
msgNum.data = int16(num);
send(pubNum, msgNum);

%fix the number >:(
num = num + 1;

%make a line of num points
transLine = [linspace(currentTrans(1), X, num)' linspace(currentTrans(2), Y, num)' linspace(currentTrans(3), Z, num)'];
rotLine = [linspace(currentRot(1), A, num)' linspace(currentRot(2), B, num)' linspace(currentRot(3), C, num)'];

%ik.SolverParameters
weights = [0.25 0.25 0.25 1 1 1];
initialGuess = currentConfig;%mover6.homeConfiguration;
ik = inverseKinematics('RigidBodyTree', mover6);

% nextGuess = initialGuess;
nextGuess = mover6.homeConfiguration;

for i = 2:num
    
    currentGuess = nextGuess;
    
    Tform = trvec2tform(transLine(i,:)) * eul2tform(rotLine(i,:));
    configSoln = ik('link6', Tform, weights, currentGuess);
    
    nextGuess = configSoln;
    
    position = [configSoln(1).JointPosition  configSoln(2).JointPosition  ...
				configSoln(3).JointPosition  configSoln(4).JointPosition  ...
				configSoln(5).JointPosition  configSoln(6).JointPosition]
	
	
	
	tooCloseToPi = any(abs(position) > 2.6);
    
	if tooCloseToPi
		
		disp("Bork has run :(");
		
		configSoln = currentGuess;
		
		% nextGuess = configSoln;
		nextGuess = mover6.homeConfiguration;
    	
    	position = [configSoln(1).JointPosition  configSoln(2).JointPosition  ...
					configSoln(3).JointPosition  configSoln(4).JointPosition  ...
					configSoln(5).JointPosition  configSoln(6).JointPosition]
		
	end
	
	
    msg = ros2message(pub);
    
    % msg.Name = [configSoln(1).JointName, configSoln(2).JointName, configSoln(3).JointName, configSoln(4).JointName, configSoln(5).JointName, configSoln(6).JointName];
    msg.position = position;
    
    %showdetails(msg)
    
    send(pub, msg);
    
    pause(0.05)
    
    
end



end






