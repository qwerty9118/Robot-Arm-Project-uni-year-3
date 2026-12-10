

mover6 = importrobot('CPMOVER6.urdf');
goalTform=getTransform(mover6,mover6.homeConfiguration,'link6','base_link');
goalTrans=tform2trvec(goalTform);
goalRot=tform2eul(goalTform);



%CartesianMover6(goalTrans(1), goalTrans(2), goalTrans(3), goalRot(1), goalRot(2), goalRot(3), envDomainNode, 10)

CartesianMover6(0.65, 0, 0.4425, 0, 1.5708, 0,envDomainNode, 10)


