robot = rigidBodyTree;

%joint 1
body1 = rigidBody('body1');
joint1 = rigidBodyJoint('joint1','revolute');
joint1.HomePosition = pi/4;
tform1 = trvec2tform([0.25, 0.25, 0]);
setFixedTransform(joint1,tform1)
body1.Joint = joint1;
addBody(robot, body1, 'base')

%joint 2
body2 = rigidBody('body2');
joint2 = rigidBodyJoint('joint2','revolute');
joint2.HomePosition = pi/6;
tform2 = trvec2tform([1, 0, 0]);
setFixedTransform(joint2,tform2)
body2.Joint = joint2;
addBody(robot, body2, 'body1')

%joint 3
body3 = rigidBody('body3');
joint3 = rigidBodyJoint('joint3','revolute');
joint3.HomePosition = 0;
tform3 = trvec2tform([0.6, -0.1, 0])*rotm2tform(rotz(-90));
setFixedTransform(joint3,tform3)
body3.Joint = joint3;
addBody(robot, body3, 'body2')

%joint 4
body4 = rigidBody('body4');
joint4 = rigidBodyJoint('joint4','revolute');
joint4.HomePosition = pi/4;
tform4 = trvec2tform([1, 0, 0]);
setFixedTransform(joint4,tform4)
body4.Joint = joint4;
addBody(robot, body4, 'body3')

robot.show
config = homeConfiguration(robot);
tf = getTransform(robot,config,'body4','body1')

