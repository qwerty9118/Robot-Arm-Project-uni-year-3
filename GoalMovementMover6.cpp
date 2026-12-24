// Copyright 2016 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Skink, Henby, qwerty9118

#include <chrono>
#include <memory>
#include <thread>
#include <functional>
#include <control_msgs/msg/joint_jog.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include <std_msgs/msg/int16.hpp>
#include <sstream>
#include <vector>
#include <array>
//#include <string>
using std::placeholders::_1;
using namespace std::chrono_literals;

/* This example creates a subclass of Node and uses std::bind() to register a
 * member function as a callback from the timer. */


class GoalMovementMover6 : public rclcpp::Node
{
public:
	GoalMovementMover6()
	: Node("GoalMovementMover6"), count_(0) {
		//RCLCPP_INFO(this->get_logger(),"Constructor");
		cb_group_=this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
		tm_group_=this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
		rclcpp::SubscriptionOptions options;
		options.callback_group=cb_group_;
		publisherJointPosition_ = this->create_publisher<control_msgs::msg::JointJog>("/JointJog", 10);
		subscriptionJointPosition_ = this->create_subscription<sensor_msgs::msg::JointState>("/joint_states", 10, std::bind(&GoalMovementMover6::topic_jointStatesCallback, this, _1),options);
		subscriptionJointDemand_ = this->create_subscription<sensor_msgs::msg::JointState>("/joint_demands", 10, std::bind(&GoalMovementMover6::topic_jointDemandsCallback, this, _1),options);
		subscriptionNumPoints_ = this->create_subscription<std_msgs::msg::Int16>("/num_points", 10, std::bind(&GoalMovementMover6::topic_numPointsCallback, this, _1),options);
		timer_ = this->create_wall_timer(4000ms, std::bind(&GoalMovementMover6::timer_callback, this),tm_group_);
		
	}
protected:

private:
	void timer_callback() {
		move_my_robot();
	}
	
	// Recieves and stores the number of points that Matlab will send over.
	void topic_numPointsCallback(const std_msgs::msg::Int16::SharedPtr msg) 
	{
		num_points = msg->data;
		RCLCPP_INFO(this->get_logger(),"Number of points: %i", num_points);
	}
	
	void topic_jointStatesCallback(const sensor_msgs::msg::JointState::SharedPtr msg) 
	{
		//std::cout << "Number of points in line: " << num_points;
		//std::cout << " " << point_stack.size() << std::flush;
		int i=0;
		for(std::vector<double>::const_iterator it = msg->position.begin(); it != msg->position.end(); ++it) {
			if(i==0) {
				joint1_angle=*it;
			}
			if(i==1) {
				joint2_angle=*it;
			}
			if(i==2) {
				joint3_angle=*it;
			}
			if(i==3) {
				joint4_angle=*it;
			}
			if(i==4) {
				joint5_angle=*it;
			}
			if(i==5) {
				joint6_angle=*it;
			}
			i++;
		}
		known_states=true;
		//RCLCPP_INFO(this->get_logger(),"Received State %f\t%f\t%f\t%f\t%f\t%f", joint1_angle, joint2_angle, joint3_angle, joint4_angle, joint5_angle, joint6_angle);
	}
	
	void topic_jointDemandsCallback(const sensor_msgs::msg::JointState::SharedPtr msg) 
	{
		
		std::array<float, 6> new_point;
		
		
		// If we get new points, reset all variables to default.
		
		if (point_stack.size() == 0) {
			endReached = false;
		}
		
		if ((int) point_stack.size() >= num_points) {
			
			current_point_i = 0;
			
			point_stack = {};
			
			endReached = false;
			
		}
		
		// Record a new point, joint angle by joint angle.
		int i = 0;
		for(std::vector<double>::const_iterator it = msg->position.begin(); it != msg->position.end(); ++it) {
			if(i>=0 && i <= 5) {
				new_point[i] = *it;
			}
			i++;
		}
		
		// Push the new joint to the point_stack.
		point_stack.push_back(new_point);
		
		RCLCPP_INFO(this->get_logger(),"%i\t%f", (int) point_stack.size(),new_point[1]);
		
		desired_states=true;
		//RCLCPP_INFO(this->get_logger(),"Received State %f\t%f\t%f\t%f\t%f\t%f", joint1_angle, joint2_angle, joint3_angle, joint4_angle, joint5_angle, joint6_angle);
	}
	
	void send_msg(float vel, std::string joint) {
		auto msg_start = control_msgs::msg::JointJog();
		std::stringstream ss;
		ss << joint;
		msg_start.joint_names.push_back(ss.str());
		msg_start.velocities.push_back(vel);
		publisherJointPosition_->publish(msg_start);
	}
	
	void move_my_robot() {
		//RCLCPP_INFO(this->get_logger(),"move_my_robot");
		rclcpp::Rate loop_rate(20);  
		while(known_states==false && desired_states==false) {
			if(known_states==false){
				RCLCPP_INFO(this->get_logger(),"Waiting for known states...");
			}
			if(desired_states == false) {
				RCLCPP_INFO(this->get_logger(),"Waiting for desired states...");
			}
			loop_rate.sleep();
		}
		
		
		// Main part of the code
		
		
		
		if(known_states && desired_states) {
			
			// Initialize variables to default and/or current values.
			
			//int i = 0;
			current_point_i = reset_points;
			
			currentPoint = point_stack[current_point_i];
			jointdemand_1 = currentPoint[0];
			jointdemand_2 = currentPoint[1];
			jointdemand_3 = currentPoint[2];
			jointdemand_4 = currentPoint[3];
			jointdemand_5 = currentPoint[4];
			jointdemand_6 = currentPoint[5];
			
			timeout_num = 0;
			
			reached_point_1 = false;
			reached_point_2 = false;
			reached_point_3 = false;
			reached_point_4 = false;
			reached_point_5 = false;
			reached_point_6 = false;
			
			start_angle1 = joint1_angle;
			start_angle2 = joint2_angle;
			start_angle3 = joint3_angle;
			start_angle4 = joint4_angle;
			start_angle5 = joint5_angle;
			start_angle6 = joint6_angle;
			
			
			// THIS MAKES THE JOINTS STOP IF THEY HAVE REACHED EACH POINT
			bool stop_joints = false;
			
			
			// Main while loop
			while(!exitProgram) {
				
				// RCLCPP_INFO(this->get_logger(),"Current joint angles: %f, %f, %f, %f, %f, %f", joint1_angle, joint2_angle, joint3_angle, joint4_angle, joint5_angle, joint6_angle);
				
				// This makes sure that the code stops if it has run longer than it should.
				if (timeout_num > 200000) {
					
					// If the code has taken too long, try and head straight for the endpoint to try and avoid stopping in a broken state.
					if (timeout_num_2 == false) {
						
						RCLCPP_INFO(this->get_logger(),"Took too long, heading for endpoint.");
						
						reached_point_1 = true;
						reached_point_2 = true;
						reached_point_3 = true;
						reached_point_4 = true;
						reached_point_5 = true;
						reached_point_6 = true;
						
						current_point_i = num_points - 2;
						
						timeout_num_2 = true;
						
						timeout_num = 150000;
						
					}
					
					// If the robot can't reach a non-broken state, stop everything.
					else if (timeout_num_2 == true) {
						
						RCLCPP_INFO(this->get_logger(),"Robot took too long or is broken, exited program. YAY!");
						
						send_msg(0,"joint1");
						send_msg(0,"joint2");
						send_msg(0,"joint3");
						send_msg(0,"joint4");
						send_msg(0,"joint5");
						send_msg(0,"joint6");
						
						exitProgram = true;
						//rclcpp::shutdown();
						exit(0);
						
					}
					
				}
				timeout_num++;
				
				//RCLCPP_INFO(this->get_logger(),"START - point: %i", current_point_i);
				
				
				
				
				
				
				// Find the distance from the current angle to the desired angle for each motor.
				
				distance1 = abs(jointdemand_1-joint1_angle);
				distance2 = abs(jointdemand_2-joint2_angle);
				distance3 = abs(jointdemand_3-joint3_angle);
				distance4 = abs(jointdemand_4-joint4_angle);
				distance5 = abs(jointdemand_5-joint5_angle);
				distance6 = abs(jointdemand_6-joint6_angle);
				// -359/359
				// -1
				
				// Get fastest motor speed so that at least one motor is moving at max speed at all times.
				max_dist = distance1;
				
				if (distance2 > max_dist) {
					max_dist = distance2;
				}
				if (distance3 > max_dist) {
					max_dist = distance3;
				}
				if (distance4 > max_dist) {
					max_dist = distance4;
				}
				if (distance5 > max_dist) {
					max_dist = distance5;
				}
				if (distance6 > max_dist) {
					max_dist = distance6;
				}
				
				// Get speeds for each motor.
				speed1 = distance1/max_dist;
				speed2 = distance2/max_dist;
				speed3 = distance3/max_dist;
				speed4 = distance4/max_dist;
				speed5 = distance5/max_dist;
				speed6 = distance6/max_dist;
				
				
				
				// For each joint:
				// Calculates how far through the number of points the current_point_i is, in percent.
				// Calculates how far through the current point the current joint is.
				// Adds them together, to use when setting each motor's proportional speed.
				
				displacement1 = ((double)current_point_i/num_points)*100.0 + std::min(1.0, std::max(0.0, 1.0 - (jointdemand_1 - joint1_angle)/(jointdemand_1-start_angle1)))*(100.0/num_points);
				displacement2 = ((double)current_point_i/num_points)*100.0 + std::min(1.0, std::max(0.0, 1.0 - (jointdemand_2 - joint2_angle)/(jointdemand_2-start_angle2)))*(100.0/num_points);
				displacement3 = ((double)current_point_i/num_points)*100.0 + std::min(1.0, std::max(0.0, 1.0 - (jointdemand_3 - joint3_angle)/(jointdemand_3-start_angle3)))*(100.0/num_points);
				displacement4 = ((double)current_point_i/num_points)*100.0 + std::min(1.0, std::max(0.0, 1.0 - (jointdemand_4 - joint4_angle)/(jointdemand_4-start_angle4)))*(100.0/num_points);
				displacement5 = ((double)current_point_i/num_points)*100.0 + std::min(1.0, std::max(0.0, 1.0 - (jointdemand_5 - joint5_angle)/(jointdemand_5-start_angle5)))*(100.0/num_points);
				displacement6 = ((double)current_point_i/num_points)*100.0 + std::min(1.0, std::max(0.0, 1.0 - (jointdemand_6 - joint6_angle)/(jointdemand_6-start_angle6)))*(100.0/num_points);
				
				
				
				disp_speed_1 = (getSpeed(displacement1)*1 + prev_disp_speed_1*4) / 5;
				prev_disp_speed_1 = disp_speed_1;
				
				disp_speed_2 = (getSpeed(displacement2)*1 + prev_disp_speed_2*4) / 5;
				prev_disp_speed_2 = disp_speed_2;
				
				disp_speed_3 = (getSpeed(displacement3)*1 + prev_disp_speed_3*4) / 5;
				prev_disp_speed_3 = disp_speed_3;
				
				disp_speed_4 = (getSpeed(displacement4)*1 + prev_disp_speed_4*4) / 5;
				prev_disp_speed_4 = disp_speed_4;
				
				disp_speed_5 = (getSpeed(displacement5)*1 + prev_disp_speed_5*4) / 5;
				prev_disp_speed_5 = disp_speed_5;
				
				disp_speed_6 = (getSpeed(displacement6)*1 + prev_disp_speed_6*4) / 5;
				prev_disp_speed_6 = disp_speed_6;
				
				
				
				// if(timeout_num % 400 == 0){
					// RCLCPP_INFO(this->get_logger(),"Current point: %i     Amount through: %f", current_point_i, 1.0 - (jointdemand_1-joint1_angle)/(jointdemand_1-start_angle1));
					// RCLCPP_INFO(this->get_logger(),"jointdemand_1: %f    joint1_angle: %f    start_angle1: %f", jointdemand_1, joint1_angle, start_angle1);
					// RCLCPP_INFO(this->get_logger(),"displacement3: %f", displacement3);
					RCLCPP_INFO(this->get_logger(),"disp_speed_3: %f", disp_speed_3);
				// }
				
				
				
				if(endReached == false) {
					
					// Send messages to all motors to direct them towards the desired angles.
					// If a motor has reached its desired angle, it sets it's reached_point variable to true,
					// so that the code knows they have all gotten to their desired angle at some point
					// (and therefore must be at least close to their desired angle when moving to the next position)
					// Also stops the joints when they reach their desired positions when on the last point,
					// or when a setting (stop_joints) is enabled.
					
					if(abs(jointdemand_1-joint1_angle)>0.03) {
						send_msg(overide*disp_speed_1*speed1*(jointdemand_1-joint1_angle)/abs(jointdemand_1-joint1_angle), "joint1");
					}
					if(abs(jointdemand_1-joint1_angle)<0.03) {
						if(stop_joints || current_point_i == num_points - 1) {
							send_msg(0,"joint1");
						}
						// RCLCPP_INFO(this->get_logger(),"Reached point, #1");
						reached_point_1 = true;
					}
					
					if(abs(jointdemand_2-joint2_angle)>0.03) {
						send_msg(overide*disp_speed_2*speed2*(jointdemand_2-joint2_angle)/abs(jointdemand_2-joint2_angle), "joint2");
					}
					if(abs(jointdemand_2-joint2_angle)<0.03) {
						if(stop_joints || current_point_i == num_points - 1) {
							send_msg(0,"joint2");
						}
						// RCLCPP_INFO(this->get_logger(),"Reached point, #2");
						reached_point_2 = true;
					}
					
					if(abs(jointdemand_3-joint3_angle)>0.03) {
						send_msg(overide*disp_speed_3*speed3*(jointdemand_3-joint3_angle)/abs(jointdemand_3-joint3_angle), "joint3");
					}
					if(abs(jointdemand_3-joint3_angle)<0.03) {
						if(stop_joints || current_point_i == num_points - 1) {
							send_msg(0,"joint3");
						}
						// RCLCPP_INFO(this->get_logger(),"Reached point, #3");
						reached_point_3 = true;
					}
					
					if(abs(jointdemand_4-joint4_angle)>0.03) {
						send_msg(overide*disp_speed_4*speed4*(jointdemand_4-joint4_angle)/abs(jointdemand_4-joint4_angle), "joint4");
					}
					if(abs(jointdemand_4-joint4_angle)<0.03) {
						if(stop_joints || current_point_i == num_points - 1) {
							send_msg(0,"joint4");
						}
						// RCLCPP_INFO(this->get_logger(),"Reached point, #4");
						reached_point_4 = true;
					}
					
					if(abs(jointdemand_5-joint5_angle)>0.03) {
						send_msg(overide*disp_speed_5*speed5*(jointdemand_5-joint5_angle)/abs(jointdemand_5-joint5_angle), "joint5");
					}
					if(abs(jointdemand_5-joint5_angle)<0.03) {
						if(stop_joints || current_point_i == num_points - 1) {
							send_msg(0,"joint5");
						}
						// RCLCPP_INFO(this->get_logger(),"Reached point, #5");
						reached_point_5 = true;
					}
					
					if(abs(jointdemand_6-joint6_angle)>0.03) {
						send_msg(overide*disp_speed_6*speed6*(jointdemand_6-joint6_angle)/abs(jointdemand_6-joint6_angle), "joint6");
					}
					if(abs(jointdemand_6-joint6_angle)<0.03) {
						if(stop_joints || current_point_i == num_points - 1) {
							send_msg(0,"joint6");
						}
						// RCLCPP_INFO(this->get_logger(),"Reached point, #6");
						reached_point_6 = true;
					}
					
				}
				
				
				// If all motors have reached their desired angles, then go to the next point.
				
				if ((reached_point_1 && reached_point_2 && reached_point_3 && reached_point_4 && reached_point_5 && reached_point_6) == true) {
					
					RCLCPP_INFO(this->get_logger(),"Reached point: %i", current_point_i+1);
					
					// Stop the motors if stop_joints is enabled.
					if (stop_joints) {
						send_msg(0.0,"joint1");
						send_msg(0.0,"joint2");
						send_msg(0.0,"joint3");
						send_msg(0.0,"joint4");
						send_msg(0.0,"joint5");
						send_msg(0.0,"joint6");
						std::this_thread::sleep_for(3s);
					}
					
					// Next point (if it exists)
					if(current_point_i < (int) point_stack.size()) {
						current_point_i++;
					}
					
					
					// Reset the reached_point detection variables.
					reached_point_1 = false;
					reached_point_2 = false;
					reached_point_3 = false;
					reached_point_4 = false;
					reached_point_5 = false;
					reached_point_6 = false;
					
					// Reset the start_angle variables.
					start_angle1 = joint1_angle;
					start_angle2 = joint2_angle;
					start_angle3 = joint3_angle;
					start_angle4 = joint4_angle;
					start_angle5 = joint5_angle;
					start_angle6 = joint6_angle;
					
					// Check to see if we have reached the end of the list of points.
					if(current_point_i >= num_points) {
						
						// Just exit the program if we have reached the last point.
						
						RCLCPP_INFO(this->get_logger(),"END - final point reached");
						
						current_point_i = reset_points;
						endReached = true;
						
						if (!stop_joints) {
							send_msg(0.0,"joint1");
							send_msg(0.0,"joint2");
							send_msg(0.0,"joint3");
							send_msg(0.0,"joint4");
							send_msg(0.0,"joint5");
							send_msg(0.0,"joint6");
						}
						
						exitProgram = true;
						//rclcpp::shutdown();
						exit(0);
					}
					
					// If we have not reached the last point, get the new joint demands of the next point.
					currentPoint = point_stack[current_point_i];
					jointdemand_1 = currentPoint[0];
					jointdemand_2 = currentPoint[1];
					jointdemand_3 = currentPoint[2];
					jointdemand_4 = currentPoint[3];
					jointdemand_5 = currentPoint[4];
					jointdemand_6 = currentPoint[5];
					
				}
			}
			RCLCPP_INFO(this->get_logger(),"PROGRAM HAS BEEN EXITED!");
			loop_rate.sleep();
		}
	}
	
	
	double getSpeed(double location) {
		
		double speed = 0.25;
		
		if (location > 99.9) {
			location = 99.9;
		}
		else if (location < 1) {
			location = 1;
		}
		
		if (location < 30) {
			speed = (1.0/30.0) * location;
		}
		else if (location < 68) {
			speed = 1.0;
		}
		else if (location < 98) {
			speed = (1.0/30.0) * (98 - location);
		}
		else if (location < 100) {
			speed = 0.3/20;
		}
		
		if (speed < 0.5/20.0) {
			speed = 0.5/20.0;
		}
		
		// RCLCPP_INFO(this->get_logger(),"Speed: %f", speed);
		// RCLCPP_INFO(this->get_logger(),"Location: %f", location);
		
		return speed;
		
	}
	
	
	
	
	// Setup variables
	bool known_states = false;
	bool desired_states = false;
	int num_points = 0;
	int reset_points = 0;
	bool endReached = true;
	int current_point_i = 0;
	double overide = 0.25;
	bool exitProgram = false;
	int timeout_num = 0;
	bool timeout_num_2 = false;
	
	bool reached_point_1 = false, reached_point_2 = false, reached_point_3 = false, reached_point_4 = false, reached_point_5 = false, reached_point_6 = false;
	
	double max_dist;
	double distance1, distance2, distance3, distance4, distance5, distance6;
	double speed1, speed2, speed3, speed4, speed5, speed6;
	double displacement1, displacement2, displacement3, displacement4, displacement5, displacement6;
	double start_angle1, start_angle2, start_angle3, start_angle4, start_angle5, start_angle6;
	double disp_speed_1, disp_speed_2, disp_speed_3, disp_speed_4, disp_speed_5, disp_speed_6;
	double prev_disp_speed_1 = 0.1, prev_disp_speed_2 = 0.1, prev_disp_speed_3 = 0.1, prev_disp_speed_4 = 0.1, prev_disp_speed_5 = 0.1, prev_disp_speed_6 = 0.1;
	
	
	std::vector< std::array<float, 6> > point_stack = {};
	std::array<float, 6> currentPoint;
	
	float joint1_angle, joint2_angle, joint3_angle, joint4_angle, joint5_angle, joint6_angle; 
	float jointdemand_1, jointdemand_2, jointdemand_3, jointdemand_4, jointdemand_5, jointdemand_6; 
	rclcpp::CallbackGroup::SharedPtr cb_group_;
	rclcpp::CallbackGroup::SharedPtr tm_group_;
	rclcpp::TimerBase::SharedPtr timer_;
	rclcpp::Publisher<control_msgs::msg::JointJog>::SharedPtr publisherJointPosition_;  
	rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscriptionJointPosition_;
	rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscriptionJointDemand_;
	rclcpp::Subscription<std_msgs::msg::Int16>::SharedPtr subscriptionNumPoints_;
	unsigned long long state=0;
	size_t count_;
};

int main(int argc, char * argv[])
{
	rclcpp::init(argc, argv);
	//auto node = rclcpp::Node::make_shared("GoalMovementMover6");
	auto node = std::make_shared<GoalMovementMover6>();
	rclcpp::executors::MultiThreadedExecutor executor;
	executor.add_node(node);
	executor.spin();
	//rclcpp::spin(std::make_shared<GoalMovementMover6>());
	rclcpp::shutdown();
	return 0;
}
