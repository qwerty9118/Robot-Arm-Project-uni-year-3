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
	
	void topic_numPointsCallback(const std_msgs::msg::Int16::SharedPtr msg) 
	{
		num_points = msg->data;
		RCLCPP_INFO(this->get_logger(),"Number of points: %i", num_points);
		
		if (num_points > 1) {
			reset_points = 1;
		}
		else {
			reset_points = 0;
		}
		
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
		
		if (point_stack.size() == 0) {
			endReached = false;
		}
		
		if ((int) point_stack.size() >= num_points) {
			
			current_point_i = 0;
			
			point_stack = {};
			
			endReached = false;
			
		}
		
		
		int i = 0;
		for(std::vector<double>::const_iterator it = msg->position.begin(); it != msg->position.end(); ++it) {
			if(i>=0 && i <= 5) {
				new_point[i] = *it;
			}
			i++;
		}
		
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
		// jointdemand_1=0.2;
		// jointdemand_2=0.2;
		// jointdemand_3=0.2;
		// jointdemand_4=0.2;
		// jointdemand_5=0.2;
		// jointdemand_6=0.2;
		
		
		
		
		if(known_states && desired_states) {
			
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
			
			while(!exitProgram) {
				
				RCLCPP_INFO(this->get_logger(),"Current joint angles: %f, %f, %f, %f, %f, %f", joint1_angle, joint2_angle, joint3_angle, joint4_angle, joint5_angle, joint6_angle);
				
				if (timeout_num > 200000) {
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
				timeout_num++;
				
				//RCLCPP_INFO(this->get_logger(),"START - point: %i", current_point_i);
				
				
				
				
				
				
				
				
				double distance1 = abs(jointdemand_1-joint1_angle);
				double distance2 = abs(jointdemand_2-joint2_angle);
				double distance3 = abs(jointdemand_3-joint3_angle);
				// TEMP
				double distance4 = abs(jointdemand_4-joint4_angle);
				double distance5 = abs(jointdemand_5-joint5_angle);
				double distance6 = abs(jointdemand_6-joint6_angle);
				// -359/359
				// -1
				
				// Get fastest motor speed, divide by that instead of 360 later.
				
				double max_dist = distance1;
				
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
				
				
				double speed1 = distance1/max_dist;
				double speed2 = distance2/max_dist;
				double speed3 = distance3/max_dist;
				double speed4 = distance4/max_dist;
				double speed5 = distance5/max_dist;
				double speed6 = distance6/max_dist;
				
				// TEMP
				// double speed4 = 1;
				// double speed5 = 1;
				// double speed6 = 1;
				
				
				
				// TEMP
				// jointdemand_4 = point_stack[point_stack.size()-1][3];
				// jointdemand_5 = point_stack[point_stack.size()-1][4];
				// jointdemand_6 = point_stack[point_stack.size()-1][5];
				
				
				
				
				
				
				if(endReached == false) {
					if(abs(jointdemand_1-joint1_angle)>0.03) {
						// send_msg(overide*0.25*(jointdemand_1-joint1_angle)/abs(jointdemand_1-joint1_angle), "joint1");
						send_msg(overide*speed1*(jointdemand_1-joint1_angle)/abs(jointdemand_1-joint1_angle), "joint1");
					}
					if(abs(jointdemand_1-joint1_angle)<0.03) {
						//send_msg(0,"joint1");
						// RCLCPP_INFO(this->get_logger(),"Reached point, #1");
						reached_point_1 = true;
					}
					
					if(abs(jointdemand_2-joint2_angle)>0.03) {
						// send_msg(overide*0.25*(jointdemand_2-joint2_angle)/abs(jointdemand_2-joint2_angle), "joint2");
						send_msg(overide*speed2*(jointdemand_2-joint2_angle)/abs(jointdemand_2-joint2_angle), "joint2");
					}
					if(abs(jointdemand_2-joint2_angle)<0.03) {
						//send_msg(0,"joint2");
						// RCLCPP_INFO(this->get_logger(),"Reached point, #2");
						reached_point_2 = true;
					}
					
					if(abs(jointdemand_3-joint3_angle)>0.03) {
						// send_msg(overide*0.25*(jointdemand_3-joint3_angle)/abs(jointdemand_3-joint3_angle), "joint3");
						send_msg(overide*speed3*(jointdemand_3-joint3_angle)/abs(jointdemand_3-joint3_angle), "joint3");
					}
					if(abs(jointdemand_3-joint3_angle)<0.03) {
						//send_msg(0,"joint3");
						// RCLCPP_INFO(this->get_logger(),"Reached point, #3");
						reached_point_3 = true;
					}
					
					if(abs(jointdemand_4-joint4_angle)>0.03) {
						// send_msg(overide*0.25*(jointdemand_4-joint4_angle)/abs(jointdemand_4-joint4_angle), "joint4");
						send_msg(overide*speed4*(jointdemand_4-joint4_angle)/abs(jointdemand_4-joint4_angle), "joint4");
					}
					if(abs(jointdemand_4-joint4_angle)<0.03) {
						// TEMP
						// send_msg(0,"joint4");
						// RCLCPP_INFO(this->get_logger(),"Reached point, #4");
						reached_point_4 = true;
					}
					
					if(abs(jointdemand_5-joint5_angle)>0.03) {
						// send_msg(overide*0.1*(jointdemand_5-joint5_angle)/abs(jointdemand_5-joint5_angle), "joint5");
						send_msg(overide*speed5*(jointdemand_5-joint5_angle)/abs(jointdemand_5-joint5_angle), "joint5");
					}
					if(abs(jointdemand_5-joint5_angle)<0.03) {
						// TEMP
						// send_msg(0,"joint5");
						// RCLCPP_INFO(this->get_logger(),"Reached point, #5");
						reached_point_5 = true;
					}
					
					if(abs(jointdemand_6-joint6_angle)>0.03) {
						// send_msg(overide*0.1*(jointdemand_6-joint6_angle)/abs(jointdemand_6-joint6_angle), "joint6");
						send_msg(overide*speed6*(jointdemand_6-joint6_angle)/abs(jointdemand_6-joint6_angle), "joint6");
					}
					if(abs(jointdemand_6-joint6_angle)<0.03) {
						// TEMP
						// send_msg(0,"joint6");
						// RCLCPP_INFO(this->get_logger(),"Reached point, #6");
						reached_point_6 = true;
					}
				}
				
				// TEMP
				if ((reached_point_1 && reached_point_2 && reached_point_3 && reached_point_4 && reached_point_5 && reached_point_6) == true) {
				// if ((reached_point_1 && reached_point_2 && reached_point_3) == true) {
					
					RCLCPP_INFO(this->get_logger(),"Reached point: %i", current_point_i);
					
					send_msg(0.0,"joint1");
					send_msg(0.0,"joint2");
					send_msg(0.0,"joint3");
					// TEMP
					send_msg(0.0,"joint4");
					send_msg(0.0,"joint5");
					send_msg(0.0,"joint6");
					
					//std::this_thread::sleep_for(2s);
					
					
					current_point_i++;
					//exitProgram = true;
					//rclcpp::shutdown();
					//exit(0);
					
					
					reached_point_1 = false;
					reached_point_2 = false;
					reached_point_3 = false;
					reached_point_4 = false;
					reached_point_5 = false;
					reached_point_6 = false;
					
					
					if(current_point_i > num_points - 1) {
						current_point_i = reset_points;
						endReached = true;
						
						
						
						// TEMP
						// bool notReached456 = true;
						// while (notReached456) {
							
						// 	if (timeout_num > 200000) {
						// 		RCLCPP_INFO(this->get_logger(),"Robot took too long or is broken, exited program. YAY!");
								
						// 		send_msg(0,"joint1");
						// 		send_msg(0,"joint2");
						// 		send_msg(0,"joint3");
						// 		send_msg(0,"joint4");
						// 		send_msg(0,"joint5");
						// 		send_msg(0,"joint6");
								
						// 		exitProgram = true;
						// 		//rclcpp::shutdown();
						// 		exit(0);
						// 	}
						// 	timeout_num++;
							
							
						// 	if ((reached_point_4 && reached_point_5 && reached_point_6) == true) {
								
						// 		notReached456 = false;
								
						// 	}
							
							
						// 	if(abs(jointdemand_4-joint4_angle)>0.03) {
						// 		// send_msg(overide*0.25*(jointdemand_4-joint4_angle)/abs(jointdemand_4-joint4_angle), "joint4");
						// 		send_msg(overide*speed4*(jointdemand_4-joint4_angle)/abs(jointdemand_4-joint4_angle), "joint4");
						// 	}
						// 	if(abs(jointdemand_4-joint4_angle)<0.03) {
						// 		// TEMP
						// 		send_msg(0,"joint4");
						// 		// RCLCPP_INFO(this->get_logger(),"Reached point, #4");
						// 		reached_point_4 = true;
						// 	}
							
						// 	if(abs(jointdemand_5-joint5_angle)>0.03) {
						// 		// send_msg(overide*0.1*(jointdemand_5-joint5_angle)/abs(jointdemand_5-joint5_angle), "joint5");
						// 		send_msg(overide*speed5*(jointdemand_5-joint5_angle)/abs(jointdemand_5-joint5_angle), "joint5");
						// 	}
						// 	if(abs(jointdemand_5-joint5_angle)<0.03) {
						// 		// TEMP
						// 		send_msg(0,"joint5");
						// 		// RCLCPP_INFO(this->get_logger(),"Reached point, #5");
						// 		reached_point_5 = true;
						// 	}
							
						// 	if(abs(jointdemand_6-joint6_angle)>0.03) {
						// 		// send_msg(overide*0.1*(jointdemand_6-joint6_angle)/abs(jointdemand_6-joint6_angle), "joint6");
						// 		send_msg(overide*speed6*(jointdemand_6-joint6_angle)/abs(jointdemand_6-joint6_angle), "joint6");
						// 	}
						// 	if(abs(jointdemand_6-joint6_angle)<0.03) {
						// 		// TEMP
						// 		send_msg(0,"joint6");
						// 		// RCLCPP_INFO(this->get_logger(),"Reached point, #6");
						// 		reached_point_6 = true;
						// 	}
						// }
						
						
						
						
						RCLCPP_INFO(this->get_logger(),"END - point reached: %i", current_point_i);
						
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
	bool known_states = false;
	bool desired_states = false;
	int num_points = 0;
	int reset_points = 0;
	bool endReached = true;
	int current_point_i = 0;
	double overide = 0.25;
	bool exitProgram = false;
	int timeout_num = 0;
	
	bool reached_point_1 = false, reached_point_2 = false, reached_point_3 = false, reached_point_4 = false, reached_point_5 = false, reached_point_6 = false;
	
	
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
