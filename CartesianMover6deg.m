

function [configSoln] = CartesianMover6deg(X,Y,Z,A,B,C)
	
	% Sets up the domain node every time the command is run.
	
	Arad = deg2rad(A);
	Brad = deg2rad(B);
	Crad = deg2rad(C);
	
	configSoln = CartesianMover6(X,Y,Z,Arad,Brad,Crad);
	
end

