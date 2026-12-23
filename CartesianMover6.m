

function [configSoln] = CartesianMover6(X,Y,Z,A,B,C)
% CartesianMover6 - Function to move the end effector to the given position and rotation.
%   This function takes in 
	
	
	% Sets up the domain node every time the command is run.
	envDomainNode = ros2node("/env_domain_node")
	
	
	% Set the distance between points (controls how many points are created)
	num2 = 6;
	
	
	% Subscribe to joint_states, create publisher
	sub_js = ros2subscriber(envDomainNode,'/joint_states');
	pub = ros2publisher(envDomainNode,"/joint_demands", "sensor_msgs/JointState");
	
	% Subscribe to num_points, create publisher
	pubNum = ros2publisher(envDomainNode,"/num_points", "std_msgs/Int16");
	msgNum = ros2message(pubNum);
	
	% Import the mover6 urdf
	mover6 = importrobot('CPMOVER6.urdf');
	
	
	% get current joint angles (extract them from the current position of the robot, recieved as a different datatype.)
	currentConfig = mover6.homeConfiguration;
	pos = receive(sub_js).position';
	currentConfig(1).JointPosition = pos(1);
	currentConfig(2).JointPosition = pos(2);
	currentConfig(3).JointPosition = pos(3);
	currentConfig(4).JointPosition = pos(4);
	currentConfig(5).JointPosition = pos(5);
	currentConfig(6).JointPosition = pos(6);
	
	% get current XYZABC
	currentTform=getTransform(mover6,currentConfig,'link6','base_link');
	currentTrans=tform2trvec(currentTform);
	currentRot=tform2eul(currentTform);
	
	% Calculate the distance between the current position and the desired position, and calculate the number of points for that distance.
	matA = [currentTrans(1), currentTrans(2), currentTrans(3)];
	matB = [X, Y, Z];
	
	diffCM = norm(matA - matB)*100
	
	num = floor(diffCM/num2) +1
	
	% Publish number of points in line
	msgNum.data = int16(num);
	send(pubNum, msgNum);
	
	% fix the number >:(
	num = num + 1;
	
	% make a line of points from the starting position to the end position, of size "num".
	transLine = [linspace(currentTrans(1), X, num)' linspace(currentTrans(2), Y, num)' linspace(currentTrans(3), Z, num)'];
	rotLine = [linspace(currentRot(1), A, num)' linspace(currentRot(2), B, num)' linspace(currentRot(3), C, num)'];
	
	% Set the weights and the initial guess of the solver, and initialize the solver.
	% ik.SolverParameters
	weights = [0.25 0.25 0.25 1 1 1];
	initialGuess = currentConfig;%mover6.homeConfiguration;
	ik = inverseKinematics('RigidBodyTree', mover6);
	
	% nextGuess = initialGuess;
	nextGuess = mover6.homeConfiguration;
	
	% Go through each point in the line and solve the inverse kinematics for each point.
	for i = 2:num
    	
		% Set the current guess to be the next point along.
    	currentGuess = nextGuess;
    	
		% Solve the inverse kinematics for the current desired point.
    	Tform = trvec2tform(transLine(i,:)) * eul2tform(rotLine(i,:));
    	configSoln = ik('link6', Tform, weights, currentGuess);
    	
		% Set the next guess to be the solution of the current point.
    	nextGuess = configSoln;
    	
		% Construct the message to send to C++ with all of the angles of the joints.
    	position = [configSoln(1).JointPosition  configSoln(2).JointPosition  ...
					configSoln(3).JointPosition  configSoln(4).JointPosition  ...
					configSoln(5).JointPosition  configSoln(6).JointPosition]
		
		
		
		% Check to see if any of the current position signal is telling the
		% motors to go to pi (which would be the motor clipping into itself)
		% and sends the previous (valid) point instead.
		% This stops the ik solver sending broken messages.
		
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
		
		
		% Construct and send the message.
		
    	msg = ros2message(pub);
		
    	% msg.Name = [configSoln(1).JointName, configSoln(2).JointName, configSoln(3).JointName, configSoln(4).JointName, configSoln(5).JointName, configSoln(6).JointName];
    	msg.position = position;
    	
    	%showdetails(msg)
    	
    	send(pub, msg);
    	
		
		% Pause to give C++ time to get the sent signal.
    	pause(0.05)
    	
    	
	end
	
	
	
end






