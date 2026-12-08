close all

mover6 = importrobot('CPMOVER6.urdf');

randConfig = mover6.randomConfiguration;
tform = getTransform(mover6,randConfig,'link6','base_link');

show(mover6, randConfig)

ik = inverseKinematics('RigidBodyTree', mover6);

ik.SolverParameters

weights = [0.25 0.25 0.25 1 1 1];

initialGuess = mover6.randomConfiguration;
[configSoln,solnInfo] = ik('link6', tform, weights, initialGuess)

figure;

show(mover6, configSoln)